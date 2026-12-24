#include "spldsl/modem.hpp"
#include "spldsl/phy_dsss.hpp"
#include "spldsl/phy_fsk.hpp"
#include "spldsl/phy_manchester.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl {

namespace {
size_t rx_window_for_tier(PhyTier tier) {
    switch (tier) {
        case PhyTier::Tier3_Manchester: return 2880; // 90.0 ms @ 32 kHz (fits full 34-byte frame = 2704 samples + margin)
        case PhyTier::Tier2_Fsk4:       return 3720; // 116.25 ms @ 32 kHz (fits 21-byte voice/text frame = 3552 samples + margin)
        case PhyTier::Tier1_Dsss:       return 4608; // 144.0 ms @ 32 kHz (fits 11-byte survival frame = 4170 samples + margin)
    }
    return 2880;
}
} // namespace

Modem::Modem(ILineHal& line_hal, IBleHal& ble_hal, IClockHal& clock_hal, const ModemConfig& cfg)
    : line_hal_(line_hal), ble_hal_(ble_hal), clock_hal_(clock_hal), mac_(cfg) {
    rx_adc_buf_.resize(kMaxBurstSamples);
    rx_float_buf_.resize(kMaxBurstSamples);
    line_hal_.set_rx_window_samples(rx_window_for_tier(cfg.active_tier));
    line_hal_.set_line_high_z();
}

void Modem::set_config(const ModemConfig& cfg) {
    if (cfg.active_tier != mac_.active_tier() || cfg.role != mac_.config().role) {
        stats_.rx_bitrate_bps = stats_.tx_bitrate_bps = 0;
        stats_.rtt_ms = 0;
        stats_.link_state = LinkState::Idle;
        stats_.active_tier = cfg.active_tier;
    }
    mac_.set_config(cfg);
    line_hal_.set_rx_window_samples(rx_window_for_tier(cfg.active_tier));
    awaiting_reply_ = false;
    next_master_tx_us_ = 0;
}

void Modem::on_ble_tx_write(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;
    auto type = static_cast<BleMsgType>(data[0]);
    switch (type) {
        case BleMsgType::Text: {
            if (len >= 4) {
                uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
                mac_.enqueue_text(seq, data + 3, len - 3);
            }
            break;
        }
        case BleMsgType::Voice: {
            if (len >= 4) {
                uint8_t codec_mode = data[1];
                uint8_t seq = data[2];
                mac_.enqueue_voice(codec_mode, seq, data + 3, len - 3);
            }
            break;
        }
        case BleMsgType::Config: {
            if (len >= 3) {
                ModemConfig cfg = mac_.config();
                if (data[1] >= 1 && data[1] <= 3) {
                    cfg.active_tier = static_cast<PhyTier>(data[1]);
                }
                // Role 0 (Auto) preserves the node's configured Master/Slave role.
                if (data[2] == 1 || data[2] == 2) {
                    cfg.role = static_cast<NodeRole>(data[2]);
                }
                if (cfg.active_tier != mac_.active_tier() || cfg.role != mac_.config().role) set_config(cfg);
            }
            break;
        }
        default:
            break;
    }
}

size_t Modem::transmit_burst() {
    uint64_t now_us = clock_hal_.now_us();
    PhyTier tx_tier = PhyTier::Tier3_Manchester;
    std::vector<uint8_t> mac_frame = mac_.build_tx_frame(now_us, tx_tier);

    std::vector<uint8_t> waveform;
    switch (tx_tier) {
        case PhyTier::Tier3_Manchester:
            waveform = PhyManchester::modulate(mac_frame.data(), mac_frame.size());
            break;
        case PhyTier::Tier2_Fsk4:
            waveform = PhyFsk4::modulate(mac_frame.data(), mac_frame.size());
            break;
        case PhyTier::Tier1_Dsss:
            waveform = PhyDsss::modulate(mac_frame.data(), mac_frame.size());
            break;
    }

    if (waveform.empty()) return 0;
    bool sent = line_hal_.transmit_digital(waveform.data(), waveform.size());
    line_hal_.set_line_high_z();

    last_tx_us_ = clock_hal_.now_us();
    stats_.active_tier = tx_tier;
    stats_.tx_bitrate_bps = tier_raw_bitrate(tx_tier);
    stats_.tx_frames_total = mac_.tx_frames_total();
    return sent ? waveform.size() : 0;
}

bool Modem::process_rx_adc(const uint16_t* adc_samples, size_t count) {
    if (!adc_samples || count < 64) return false;
    if (count > rx_float_buf_.size()) rx_float_buf_.resize(count);

    uint64_t now_us = clock_hal_.now_us();

    // 1. Analyze raw wire waveform (mV peak-to-peak, DC offset, rise time, noise floor).
    LineMetrics lm = analyze_line_waveform(adc_samples, count);
    stats_.dc_offset_mv = lm.dc_offset_mv;
    stats_.signal_vpp_mv = lm.signal_vpp_mv;
    stats_.rc_rise_time_us = lm.rc_rise_time_us;
    stats_.noise_floor_db = lm.noise_floor_db;

    // 2. DC-block and normalize ADC samples into [-1, +1].
    float dc_mv = 1650.0f;
    dc_blocker_.process_block(adc_samples, rx_float_buf_.data(), count, dc_mv);

    // 3. Populate oscilloscope snapshot (64 evenly spaced samples from active burst).
    size_t step = std::max<size_t>(1, count / kScopeSamples);
    for (size_t i = 0; i < kScopeSamples; ++i) {
        size_t idx = std::min(i * step, count - 1);
        float centered_v = (static_cast<float>(adc_samples[idx]) - 2048.0f) / 2048.0f;
        stats_.scope[i] = static_cast<int8_t>(std::clamp(centered_v * 127.0f, -127.0f, 127.0f));
    }

    // 4. Compute 32-bin live spectrum FFT (0..16 kHz).
    compute_spectrum_32(rx_float_buf_.data(), count, stats_.spectrum);

    // High-frequency slope gate: rejects 50/60 Hz floating mains hum (~2 counts/sample)
    // in <0.05 ms while passing any real digital burst (even attenuated on a 500m fence).
    uint32_t sum_abs_diff = 0;
    for (size_t i = 1; i < count; ++i) {
        int32_t d = static_cast<int32_t>(adc_samples[i]) - static_cast<int32_t>(adc_samples[i - 1]);
        sum_abs_diff += static_cast<uint32_t>(d < 0 ? -d : d);
    }
    float avg_slope_counts = static_cast<float>(sum_abs_diff) / static_cast<float>(count - 1);
    if (lm.signal_vpp_mv < 120.0f || avg_slope_counts < 8.0f) {
        publish_stats_if_due(now_us);
        return false;
    }

    // 5. Strictly demodulate on the manually selected PHY tier (no auto-negotiation).
    PhyTier selected = mac_.active_tier();
    PhyRxResult best;
    switch (selected) {
        case PhyTier::Tier3_Manchester:
            best = PhyManchester::demodulate(rx_float_buf_.data(), count, line_hal_.max_sync_offset());
            break;
        case PhyTier::Tier2_Fsk4:
            best = PhyFsk4::demodulate(rx_float_buf_.data(), count, line_hal_.max_sync_offset());
            break;
        case PhyTier::Tier1_Dsss:
            best = PhyDsss::demodulate(rx_float_buf_.data(), count, line_hal_.max_sync_offset());
            break;
    }

    if (!best.valid) {
        mac_.on_rx_failure(now_us);
        stats_.link_state = mac_.link_state();
        stats_.crc_errors_total = mac_.crc_errors_total();
        publish_stats_if_due(now_us);
        return false;
    }

    // 6. Deliver valid MAC frame & forward decoded Text / ACK / Voice to BLE.
    bool accepted = mac_.on_rx_frame(
        best.payload.data(), best.payload.size(), best.tier, best.snr_db, now_us,
        [this](uint16_t seq, const uint8_t* txt, size_t tlen) {
            auto pkt = make_ble_text_packet(seq, txt, tlen);
            ble_hal_.send_rx_notification(pkt.data(), pkt.size());
        },
        [this](uint16_t seq) {
            auto pkt = make_ble_text_ack_packet(seq);
            ble_hal_.send_rx_notification(pkt.data(), pkt.size());
        },
        [this](uint8_t mode, uint8_t seq, const uint8_t* vdata, size_t vlen) {
            auto pkt = make_ble_voice_packet(mode, seq, vdata, vlen);
            ble_hal_.send_rx_notification(pkt.data(), pkt.size());
        });

    stats_.link_state = mac_.link_state();
    stats_.active_tier = best.tier;
    stats_.rx_bitrate_bps = tier_raw_bitrate(best.tier);
    stats_.snr_db = best.snr_db;
    stats_.clock_drift_ppm = best.clock_drift_ppm;
    stats_.fec_corrected_total += best.fec_corrected;
    stats_.rx_frames_total = mac_.rx_frames_total();
    stats_.crc_errors_total = mac_.crc_errors_total();
    stats_.rtt_ms = mac_.rtt_ms();
    std::memcpy(stats_.eye_or_diag, best.eye_or_diag, kEyeSamples);

    publish_stats_if_due(now_us);
    return accepted;
}

void Modem::tick() {
    uint64_t now_us = clock_hal_.now_us();
    mac_.check_timeout(now_us);

    bool is_master = (mac_.config().role != NodeRole::Slave);

    // Drain any new ADC samples.
    size_t n = line_hal_.receive_adc(rx_adc_buf_.data(), rx_adc_buf_.size());
    if (n >= 400) {
        bool ok = process_rx_adc(rx_adc_buf_.data(), n);
        if (ok) {
            if (!is_master) {
                // Slave replies immediately in its synchronous TDD turn!
                transmit_burst();
            } else {
                // Master received Slave's reply cleanly -> phase-lock next Master TX 2 ms later
                // (HAL transmit_digital enforces the 6 ms TDD turnaround guard).
                awaiting_reply_ = false;
                next_master_tx_us_ = clock_hal_.now_us() + 2000;
            }
        }
    }

    // Master initiates bursts either immediately on phase-locked reply, or after a timeout retry.
    if (is_master) {
        uint64_t now_after_rx = clock_hal_.now_us();
        uint32_t timeout_us = (mac_.link_state() == LinkState::Idle || mac_.link_state() == LinkState::Dialing)
                                  ? std::max<uint32_t>(360000, mac_.config().tdd_slot_us)
                                  : mac_.config().tdd_slot_us;
        bool due_sync = (!awaiting_reply_ && now_after_rx >= next_master_tx_us_);
        bool due_timeout = (awaiting_reply_ && now_after_rx >= last_tx_us_ && (now_after_rx - last_tx_us_) >= timeout_us);
        if ((due_sync || due_timeout) && !line_hal_.capture_in_progress()) {
            transmit_burst();
            awaiting_reply_ = true;
        }
    }

    publish_stats_if_due(clock_hal_.now_us());
}

void Modem::publish_stats_if_due(uint64_t now_us) {
    if ((now_us - last_stats_us_) >= mac_.config().stats_interval_us) {
        last_stats_us_ = now_us;
        stats_.link_state = mac_.link_state();
        stats_.active_tier = mac_.active_tier();
        auto bytes = serialize_stats(stats_);
        ble_hal_.send_stats_notification(bytes.data(), bytes.size());
    }
}

} // namespace spldsl

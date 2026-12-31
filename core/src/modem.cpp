#include "spldsl/modem.hpp"
#include "spldsl/phy_css.hpp"
#include "spldsl/phy_dmt.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl {

Modem::Modem(ILineHal& line_hal, IBleHal& ble_hal, IClockHal& clock_hal, const ModemConfig& cfg)
    : line_hal_(line_hal), ble_hal_(ble_hal), clock_hal_(clock_hal), mac_(cfg) {
    line_hal_.set_rx_window_samples(kMaxBurstSamples);
    line_hal_.set_line_high_z();
}

void Modem::set_config(const ModemConfig& cfg) {
    // A live timing or telemetry change must not abort RX or steal the peer's turn.
    if (mac_.set_config(cfg)) reset_line();
}

void Modem::retrain() {
    mac_.retrain();
    reset_line();
}

void Modem::reset_line() {
    line_hal_.set_line_high_z();
    sync_stats_from_mac();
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
                uint8_t action = data[1];
                ModemConfig cfg = mac_.config();
                if (action == 2 && len >= cfgpkt::kVoicePolicy + 1) {
                    // Full DSL line configuration update; offsets are shared with
                    // SerialConsole::action_apply_config() via spldsl::cfgpkt.
                    if (data[cfgpkt::kRole] == 1 || data[cfgpkt::kRole] == 2) {
                        cfg.role = static_cast<NodeRole>(data[cfgpkt::kRole]);
                    }
                    cfg.admin_up = (data[cfgpkt::kAdminUp] != 0);
                    cfg.snr_margin_db = std::min<uint8_t>(data[cfgpkt::kSnrMarginDb], 12);
                    uint8_t mb = data[cfgpkt::kMaxModBits];
                    if (mb == 1 || mb == 2 || mb == 4 || mb == 6) cfg.max_mod_bits = mb;
                    cfg.sra_enabled = (data[cfgpkt::kSraEnabled] != 0);
                    uint32_t mask = static_cast<uint32_t>(data[cfgpkt::kToneMask]) |
                                    (static_cast<uint32_t>(data[cfgpkt::kToneMask + 1]) << 8) |
                                    (static_cast<uint32_t>(data[cfgpkt::kToneMask + 2]) << 16) |
                                    (static_cast<uint32_t>(data[cfgpkt::kToneMask + 3]) << 24);
                    cfg.tone_mask = mask & kDefaultToneMask;
                    uint16_t tdd_ms = static_cast<uint16_t>(data[cfgpkt::kTddSlotMs]) |
                                      (static_cast<uint16_t>(data[cfgpkt::kTddSlotMs + 1]) << 8);
                    uint16_t st_ms = static_cast<uint16_t>(data[cfgpkt::kStatsIntervalMs]) |
                                     (static_cast<uint16_t>(data[cfgpkt::kStatsIntervalMs + 1]) << 8);
                    cfg.tdd_slot_us = static_cast<uint32_t>(std::clamp<uint16_t>(tdd_ms, 50, 500)) * 1000u;
                    cfg.stats_interval_us = static_cast<uint32_t>(std::clamp<uint16_t>(st_ms, 100, 2000)) * 1000u;
                    if (len >= cfgpkt::kPhyMode + 1 &&
                        data[cfgpkt::kPhyMode] <= static_cast<uint8_t>(PhyMode::Css)) {
                        cfg.phy_mode = static_cast<PhyMode>(data[cfgpkt::kPhyMode]);
                    }
                    if (len >= cfgpkt::kVoicePolicy + 1 &&
                        data[cfgpkt::kVoicePolicy] <= static_cast<uint8_t>(VoiceCodecPolicy::Codec2_450)) {
                        cfg.voice_codec_policy = static_cast<VoiceCodecPolicy>(data[cfgpkt::kVoicePolicy]);
                    }
                    if (len >= cfgpkt::kOperatingMode + 1 &&
                        data[cfgpkt::kOperatingMode] <= static_cast<uint8_t>(OperatingMode::Auto)) {
                        cfg.operating_mode = static_cast<OperatingMode>(data[cfgpkt::kOperatingMode]);
                        if (cfg.operating_mode == OperatingMode::Css) cfg.phy_mode = PhyMode::Css;
                        else if (cfg.operating_mode == OperatingMode::Spldsl) cfg.phy_mode = PhyMode::Dmt;
                    }
                    set_config(cfg);
                } else if (action <= 1) {
                    if (data[2] == 1 || data[2] == 2) {
                        cfg.role = static_cast<NodeRole>(data[2]);
                    }
                    if (cfg.role != mac_.config().role) {
                        set_config(cfg);
                    } else if (action == 1) {
                        retrain();
                    }
                }
            }
            break;
        }
        case BleMsgType::Ping: {
            if (len >= 2) {
                uint8_t id = data[1];
                uint16_t seq = static_cast<uint16_t>(0x0180u | (id & 0x7Fu));
                uint8_t pay[5] = {0x05u, 'P', 'I', 'N', id};
                pending_ping_active_ = true;
                pending_ping_seq_ = seq;
                pending_ping_id_ = id;
                mac_.enqueue_text(seq, pay, sizeof(pay));
            }
            break;
        }
        case BleMsgType::SpeedTest: {
            if (len >= 2) {
                uint64_t now_us = clock_hal_.now_us();
                if (data[1] == 1) {
                    mac_.start_speedtest(now_us);
                } else {
                    mac_.stop_speedtest(now_us, SpeedTestState::Stopped);
                }
                auto st = mac_.speedtest_status(now_us);
                last_reported_st_state_ = st.state;
                size_t n = make_ble_speedtest_packet(st.state, st.elapsed_ms, st.bytes_acked, st.bps,
                                                     st.rx_bytes, st.rx_bps, st.phase,
                                                     host_pkt_buf_, sizeof(host_pkt_buf_));
                if (n > 0) ble_hal_.send_rx_notification(host_pkt_buf_, n);
            }
            break;
        }
        default:
            break;
    }
}

void Modem::sync_stats_from_mac() {
    stats_.link_state = mac_.link_state();
    stats_.phy_mode = mac_.phy_mode();
    stats_.tx_frames_total = mac_.tx_frames_total();
    stats_.rx_frames_total = mac_.rx_frames_total();
    stats_.crc_errors_total = mac_.crc_errors_total();
    stats_.rtt_ms = mac_.rtt_ms();
    stats_.active_voice_codec = mac_.active_voice_codec();
    stats_.voice_codec_policy = mac_.active_voice_codec_policy();

    if (stats_.link_state == LinkState::Idle) {
        stats_.signal_vpp_mv = stats_.dc_offset_mv = stats_.noise_floor_db = 0;
        stats_.rc_rise_time_us = stats_.clock_drift_ppm = stats_.snr_db = 0;
        stats_.attenuation_db = stats_.preamble_noise_mv = 0;
        std::memset(stats_.scope, 0, sizeof(stats_.scope));
        std::memset(stats_.spectrum, 0, sizeof(stats_.spectrum));
        stats_.tx_bitrate_bps = 0;
        stats_.rx_bitrate_bps = 0;
        stats_.active_tones = 0;
        stats_.max_mod_bits = 0;
        stats_.rtt_ms = 0;
        std::memset(stats_.snr_per_tone, 0, sizeof(stats_.snr_per_tone));
        std::memset(stats_.bits_per_tone, 0, sizeof(stats_.bits_per_tone));
        return;
    }

    if (stats_.phy_mode == PhyMode::Css) {
        stats_.active_tones = 0;
        stats_.max_mod_bits = 0;
        stats_.tx_bitrate_bps = PhyCss::kRawBitrateBps;
        stats_.rx_bitrate_bps = PhyCss::kRawBitrateBps;
        std::memset(stats_.snr_per_tone, 0, sizeof(stats_.snr_per_tone));
        std::memset(stats_.bits_per_tone, 0, sizeof(stats_.bits_per_tone));
        return;
    }

    const uint8_t* rx_b = mac_.rx_bits_per_tone();
    const uint8_t* tx_b = mac_.tx_bits_per_tone();
    uint8_t active = 0;
    uint8_t max_b = 0;
    for (size_t k = 0; k < kDmtNumTones; ++k) {
        stats_.bits_per_tone[k] = rx_b[k];
        if (rx_b[k] > 0) {
            ++active;
            if (rx_b[k] > max_b) max_b = rx_b[k];
        }
    }
    stats_.active_tones = active;
    stats_.max_mod_bits = max_b;
    if (stats_.link_state == LinkState::Showtime) {
        stats_.tx_bitrate_bps = dmt_raw_bitrate(tx_b);
        stats_.rx_bitrate_bps = dmt_raw_bitrate(rx_b);
    } else {
        uint8_t robust[kDmtNumTones];
        PhyDmt::make_robust_profile(robust);
        uint32_t rb = dmt_raw_bitrate(robust);
        stats_.tx_bitrate_bps = rb;
        stats_.rx_bitrate_bps = rb;
    }
}

size_t Modem::transmit_burst() {
    uint64_t now_us = clock_hal_.now_us();
    bool use_bitload = false;
    size_t frame_len = mac_.build_tx_frame(now_us, use_bitload,
                                           phy_ws_.tx.mac_frame, sizeof(phy_ws_.tx.mac_frame));

    size_t sent_samples = 0;
    if (mac_.phy_mode() == PhyMode::Css) {
        sent_samples = PhyCss::modulate_and_transmit(
            phy_ws_.tx.mac_frame, frame_len, line_hal_, phy_ws_);
    } else {
        sent_samples = PhyDmt::modulate_and_transmit(
            phy_ws_.tx.mac_frame, frame_len, mac_.tx_bits_per_tone(), use_bitload, line_hal_, phy_ws_);
    }
    line_hal_.set_line_high_z();

    last_tx_us_ = clock_hal_.now_us();
    last_tx_dur_us_ = static_cast<uint32_t>(last_tx_us_ - now_us);
    sync_stats_from_mac();
    return sent_samples;
}

bool Modem::process_rx_adc(const uint16_t* adc_samples, size_t count) {
    if (!adc_samples || count < PhyDmt::kPreambleSamples + 2 * kDmtSymLen) return false;
    if (count > kMaxBurstSamples) count = kMaxBurstSamples;

    uint64_t now_us = clock_hal_.now_us();
    const bool stats_due = (now_us - last_waveform_us_) >= mac_.config().stats_interval_us || stats_.signal_vpp_mv == 0.0f;

    // 1. Fast integer Vpp + slope gate (rejects floating 50/60 Hz hum).
    uint16_t min_v = 4095, max_v = 0;
    uint32_t sum_abs_diff = 0;
    for (size_t i = 0; i < count; ++i) {
        uint16_t v = adc_samples[i];
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        if (i > 0) {
            int32_t d = static_cast<int32_t>(v) - static_cast<int32_t>(adc_samples[i - 1]);
            sum_abs_diff += static_cast<uint32_t>(d < 0 ? -d : d);
        }
    }
    const bool is_master = (mac_.config().role != NodeRole::Slave);
    const bool slave_auto_phy = !is_master &&
                                (mac_.config().operating_mode == OperatingMode::Auto ||
                                 mac_.config().operating_mode == OperatingMode::Glite);
    const bool css_possible = (mac_.phy_mode() == PhyMode::Css) ||
                              (slave_auto_phy && mac_.link_state() != LinkState::Showtime);
    const uint32_t min_vpp = css_possible ? 32u : 100u;
    const uint32_t min_slope = css_possible ? 2u : 4u;
    if (static_cast<uint32_t>(max_v - min_v) < min_vpp || sum_abs_diff < (count - 1) * min_slope) {
        publish_stats_if_due(now_us);
        return false;
    }

    // 2. Capture raw ADC waveform metrics & scope BEFORE in-place ADC-to-Q12 conversion.
    if (stats_due) {
        last_waveform_us_ = now_us;
        LineMetrics lm = analyze_line_waveform(adc_samples, count);
        stats_.dc_offset_mv = lm.dc_offset_mv;
        stats_.signal_vpp_mv = lm.signal_vpp_mv;
        stats_.rc_rise_time_us = lm.rc_rise_time_us;
        stats_.noise_floor_db = lm.noise_floor_db;

        size_t step = std::max<size_t>(1, count / kScopeSamples);
        for (size_t i = 0; i < kScopeSamples; ++i) {
            size_t idx = std::min(i * step, count - 1);
            int32_t centered = ((static_cast<int32_t>(adc_samples[idx]) - 2048) * 127) >> 11;
            stats_.scope[i] = static_cast<int8_t>(std::clamp<int32_t>(centered, -127, 127));
        }
    }

    // 3. Pure-integer DC-block directly into Q12 [-4095..+4095] (in-place when aliasing rx_buf_.adc).
    float dc_mv = 1650.0f;
    dc_blocker_.process_block_q12(adc_samples, rx_buf_.q12, count, dc_mv);

    // 4. Spectrum update from Q12 samples when stats are due.
    if (stats_due) {
        float spec_win[64];
        size_t start = (count > 64) ? (count / 3) : 0;
        if (start + 64 > count) start = (count >= 64) ? (count - 64) : 0;
        for (size_t i = 0; i < 64; ++i) {
            spec_win[i] = (start + i < count) ? (static_cast<float>(rx_buf_.q12[start + i]) * (1.0f / 2048.0f)) : 0.0f;
        }
        compute_spectrum_32(spec_win, 64, stats_.spectrum);
    }

    // 5. Demodulate burst in fixed-point Q12 using active PHY (Slave detects DMT or CSS).
    uint64_t demod_t0 = clock_hal_.now_us();
    const PhyMode cur_phy = mac_.phy_mode();

    bool rx_valid = false;
    PhyMode rx_phy = cur_phy;
    uint8_t fail_stage = 0;
    const uint8_t* rx_payload = nullptr;
    size_t rx_payload_len = 0;
    float rx_snr_db = 0.0f;
    float rx_atten_db = 0.0f;
    float rx_noise_mv = 0.0f;
    float rx_drift_ppm = 0.0f;
    uint32_t rx_fec_corr = 0;
    float rx_snr_per_tone[kDmtNumTones] = {};
    uint8_t rx_snr_per_tone_q2[kDmtNumTones] = {};
    uint8_t rx_spectrum[kSpectrumBins] = {};
    bool have_dmt_spectrum = false;
    const float* snr_tone_ptr = nullptr;

    auto try_dmt = [&]() {
        DmtRxView res = PhyDmt::demodulate_q12(rx_buf_.q12, count,
                                               mac_.rx_bits_per_tone(), phy_ws_,
                                               line_hal_.max_sync_offset());
        if (res.valid) {
            rx_valid = true;
            rx_phy = PhyMode::Dmt;
            rx_payload = res.payload;
            rx_payload_len = res.payload_len;
            rx_snr_db = res.snr_db;
            rx_atten_db = res.attenuation_db;
            rx_noise_mv = res.preamble_noise_mv;
            rx_drift_ppm = res.clock_drift_ppm;
            rx_fec_corr = res.fec_corrected;
            std::memcpy(rx_snr_per_tone, res.snr_per_tone_db, sizeof(rx_snr_per_tone));
            std::memcpy(rx_snr_per_tone_q2, res.snr_per_tone_q2, sizeof(rx_snr_per_tone_q2));
            std::memcpy(rx_spectrum, res.spectrum, sizeof(rx_spectrum));
            have_dmt_spectrum = true;
            snr_tone_ptr = rx_snr_per_tone;
            return true;
        }
        fail_stage = res.fail_stage;
        return false;
    };

    auto try_css = [&]() {
        CssRxView res = PhyCss::demodulate_q12(rx_buf_.q12, count,
                                               phy_ws_, line_hal_.max_sync_offset());
        if (res.valid) {
            rx_valid = true;
            rx_phy = PhyMode::Css;
            rx_payload = res.payload;
            rx_payload_len = res.payload_len;
            rx_snr_db = res.snr_db;
            rx_atten_db = res.attenuation_db;
            rx_noise_mv = res.preamble_noise_mv;
            rx_drift_ppm = 0.0f;
            rx_fec_corr = res.fec_corrected;
            snr_tone_ptr = nullptr;
            return true;
        }
        fail_stage = res.fail_stage;
        return false;
    };

    const bool css_first = cur_phy == PhyMode::Css;
    const bool decoded = css_first ? try_css() : try_dmt();
    if (!decoded && slave_auto_phy &&
        (fail_stage <= 2 || mac_.link_state() == LinkState::Idle ||
         mac_.link_state() == LinkState::Dialing)) {
        // An unsuccessful probe must not replace the active decoder's CRC
        // or truncation diagnosis with the other PHY's expected no-sync.
        // Skip the full alternate-PHY scan when the active PHY already synced in Showtime/Training.
        const uint8_t primary_failure = fail_stage;
        const bool alternate = css_first ? try_dmt() : try_css();
        const bool dial = alternate && rx_payload_len &&
                          (rx_payload[0] & 0x07u) == static_cast<uint8_t>(MacFrameType::Dial);
        if (!alternate || (!dial && mac_.link_state() != LinkState::Idle &&
                           mac_.link_state() != LinkState::Dialing)) {
            rx_valid = false;
            fail_stage = primary_failure;
        }
    }

    last_demod_us_ = static_cast<uint32_t>(clock_hal_.now_us() - demod_t0);

    if (!rx_valid) {
        if (fail_stage < 7) ++fail_stages_[fail_stage];
        mac_.on_rx_failure(now_us);
        sync_stats_from_mac();
        publish_stats_if_due(now_us);
        return false;
    }

    if (!is_master && rx_phy != mac_.phy_mode()) {
        mac_.set_phy_mode(rx_phy);
    }

    // 6. Deliver valid MAC frame & forward decoded Text / ACK / Voice to BLE (zero heap alloc).
    bool accepted = mac_.on_rx_frame(
        rx_payload, rx_payload_len, snr_tone_ptr, now_us,
        [this](uint16_t seq, const uint8_t* txt, size_t tlen) {
            // Internal TDD ping probe: ARQ ACK handles the echo reply; never show as chat text.
            if (tlen == 5 && txt[0] == 0x05u && txt[1] == 'P' && txt[2] == 'I' && txt[3] == 'N') {
                return;
            }
            size_t n = make_ble_text_packet(seq, txt, tlen, host_pkt_buf_, sizeof(host_pkt_buf_));
            if (n > 0) ble_hal_.send_rx_notification(host_pkt_buf_, n);
        },
        [this](uint16_t seq) {
            if (pending_ping_active_ && seq == pending_ping_seq_) {
                pending_ping_active_ = false;
                uint8_t pkt[2] = {static_cast<uint8_t>(BleMsgType::Ping), pending_ping_id_};
                ble_hal_.send_rx_notification(pkt, sizeof(pkt));
                return;
            }
            size_t n = make_ble_text_ack_packet(seq, host_pkt_buf_, sizeof(host_pkt_buf_));
            if (n > 0) ble_hal_.send_rx_notification(host_pkt_buf_, n);
        },
        [this](uint8_t mode, uint8_t seq, const uint8_t* vdata, size_t vlen) {
            size_t n = make_ble_voice_packet(mode, seq, vdata, vlen, host_pkt_buf_, sizeof(host_pkt_buf_));
            if (n > 0) ble_hal_.send_rx_notification(host_pkt_buf_, n);
        });

    stats_.snr_db = rx_snr_db;
    stats_.attenuation_db = rx_atten_db;
    stats_.preamble_noise_mv = rx_noise_mv;
    stats_.clock_drift_ppm = rx_drift_ppm;
    stats_.fec_corrected_total += rx_fec_corr;
    if (rx_phy == PhyMode::Dmt) {
        std::memcpy(stats_.snr_per_tone, rx_snr_per_tone_q2, kDmtNumTones);
        if (have_dmt_spectrum) {
            std::memcpy(stats_.spectrum, rx_spectrum, sizeof(stats_.spectrum));
        }
    } else {
        std::memset(stats_.snr_per_tone, 0, kDmtNumTones);
    }
    sync_stats_from_mac();

    publish_stats_if_due(now_us);
    return accepted;
}

void Modem::tick() {
    uint64_t now_us = clock_hal_.now_us();
    if (!mac_.config().admin_up) {
        // reset_line() has stopped DMA. Polling a receiver here would re-arm it.
        publish_stats_if_due(now_us);
        return;
    }
    mac_.check_timeout(now_us);
    if (stats_.link_state != mac_.link_state()) sync_stats_from_mac();

    bool is_master = (mac_.config().role != NodeRole::Slave);
    bool rx_ok = false;
    {
        // Streaming DMT RX: incrementally DC-block and demodulate symbols as ADC DMA fills RAM,
        // hiding FFT/eq/pilot/soft-demap underneath wire airtime.
        bool stream_handled = false;
        if (mac_.phy_mode() == PhyMode::Dmt && line_hal_.capture_in_progress()) {
            const size_t avail = std::min<size_t>(line_hal_.rx_available_samples(), kMaxBurstSamples);
            if (avail > stream_read_pos_ && !stream_rx_.failed()) {
                uint16_t chunk[256];
                while (stream_read_pos_ < avail) {
                    size_t want = std::min<size_t>(256u, avail - stream_read_pos_);
                    size_t got = line_hal_.read_rx_samples(stream_read_pos_, chunk, want);
                    if (got == 0) break;
                    if (!stream_dc_init_) {
                        uint32_t sum = 0;
                        for (size_t i = 0; i < got; ++i) sum += chunk[i];
                        stream_dc_px_ = static_cast<int32_t>(sum / static_cast<uint32_t>(got));
                        stream_dc_py_ = 0;
                        stream_dc_init_ = true;
                    }
                    int32_t px = stream_dc_px_;
                    int32_t py = stream_dc_py_;
                    for (size_t i = 0; i < got; ++i) {
                        int32_t x = static_cast<int32_t>(chunk[i]);
                        int32_t y = (x - px) + ((py * 31) >> 5);
                        px = x;
                        py = y;
                        if (y > 4095) y = 4095;
                        else if (y < -4095) y = -4095;
                        rx_buf_.q12[stream_read_pos_ + i] = static_cast<int16_t>(y);
                    }
                    stream_dc_px_ = px;
                    stream_dc_py_ = py;
                    stream_read_pos_ += got;
                }
            }
            if (!stream_rx_.active() && !stream_rx_.failed() && stream_read_pos_ > 0) {
                stream_rx_.begin(rx_buf_.q12, stream_read_pos_,
                                 mac_.rx_bits_per_tone(), line_hal_.max_sync_offset());
            }
            if (stream_rx_.state() == DmtStreamRx::State::Data) {
                stream_rx_.step_symbols(rx_buf_.q12, stream_read_pos_, phy_ws_, 4);
            }
            if (stream_rx_.ready() && avail >= stream_rx_.expected_end_sample()) {
                stream_handled = true;
                const uint64_t rx_now = clock_hal_.now_us();
                const uint32_t stats_interval_us = mac_.config().stats_interval_us;
                if (last_waveform_us_ == 0 || (rx_now - last_waveform_us_) >= stats_interval_us) {
                    last_waveform_us_ = rx_now;
                    uint16_t wf_buf[256];
                    const size_t wf_n = line_hal_.read_rx_samples(0, wf_buf, 256);
                    if (wf_n >= 64) {
                        LineMetrics lm = analyze_line_waveform(wf_buf, wf_n);
                        stats_.dc_offset_mv = lm.dc_offset_mv;
                        stats_.signal_vpp_mv = lm.signal_vpp_mv;
                        stats_.rc_rise_time_us = lm.rc_rise_time_us;
                        stats_.noise_floor_db = lm.noise_floor_db;
                        size_t step = std::max<size_t>(1, wf_n / kScopeSamples);
                        for (size_t i = 0; i < kScopeSamples; ++i) {
                            size_t idx = std::min(i * step, wf_n - 1);
                            int32_t centered = ((static_cast<int32_t>(wf_buf[idx]) - 2048) * 127) >> 11;
                            stats_.scope[i] = static_cast<int8_t>(std::clamp<int32_t>(centered, -127, 127));
                        }
                    }
                }
                line_hal_.finish_rx_capture();
                const uint64_t fin_t0 = clock_hal_.now_us();
                DmtRxView res = stream_rx_.finalize(phy_ws_);
                last_demod_us_ = static_cast<uint32_t>(clock_hal_.now_us() - fin_t0);
                stream_read_pos_ = 0;
                stream_dc_init_ = false;
                stream_rx_.reset();

                if (res.valid) {
                    bool accepted = mac_.on_rx_frame(
                        res.payload, res.payload_len, res.snr_per_tone_db, rx_now,
                        [this](uint16_t seq, const uint8_t* txt, size_t tlen) {
                            size_t pn = make_ble_text_packet(seq, txt, tlen, host_pkt_buf_, sizeof(host_pkt_buf_));
                            if (pn > 0) ble_hal_.send_rx_notification(host_pkt_buf_, pn);
                        },
                        [this](uint16_t seq) {
                            size_t pn = make_ble_text_ack_packet(seq, host_pkt_buf_, sizeof(host_pkt_buf_));
                            if (pn > 0) ble_hal_.send_rx_notification(host_pkt_buf_, pn);
                        },
                        [this](uint8_t mode, uint8_t seq, const uint8_t* vdata, size_t vlen) {
                            size_t pn = make_ble_voice_packet(mode, seq, vdata, vlen, host_pkt_buf_, sizeof(host_pkt_buf_));
                            if (pn > 0) ble_hal_.send_rx_notification(host_pkt_buf_, pn);
                        });
                    stats_.snr_db = res.snr_db;
                    stats_.attenuation_db = res.attenuation_db;
                    stats_.preamble_noise_mv = res.preamble_noise_mv;
                    stats_.clock_drift_ppm = res.clock_drift_ppm;
                    stats_.fec_corrected_total += res.fec_corrected;
                    std::memcpy(stats_.snr_per_tone, res.snr_per_tone_q2, kDmtNumTones);
                    std::memcpy(stats_.spectrum, res.spectrum, sizeof(stats_.spectrum));
                    sync_stats_from_mac();
                    publish_stats_if_due(rx_now);
                    rx_ok = accepted;
                } else {
                    if (res.fail_stage < 7) ++fail_stages_[res.fail_stage];
                    mac_.on_rx_failure(clock_hal_.now_us());
                    sync_stats_from_mac();
                    publish_stats_if_due(clock_hal_.now_us());
                }
            }
        }
        if (!stream_handled) {
            // Drain any new ADC samples.
            size_t n = line_hal_.receive_adc(rx_buf_.adc, kMaxBurstSamples);
            if (n >= PhyDmt::kPreambleSamples + 2 * kDmtSymLen) {
                stream_read_pos_ = 0;
                stream_dc_init_ = false;
                stream_rx_.reset();
                rx_ok = process_rx_adc(rx_buf_.adc, n);
            } else if (!line_hal_.capture_in_progress()) {
                stream_read_pos_ = 0;
                stream_dc_init_ = false;
                stream_rx_.reset();
            }
        }
    }

    if (rx_ok) {
        if (!is_master) {
            // Slave replies immediately in its synchronous TDD turn!
            transmit_burst();
        } else {
            // Master received Slave's reply cleanly.
            // Space out sounding bursts (~25 ms) so 32 sounding steps span ~1.5 s across many
            // 50/60 Hz mains cycles & intermittent noise; keep fast turnaround in Showtime/verify.
            awaiting_reply_ = false;
            uint32_t pace_us = 250u;
            if (mac_.phy_mode() == PhyMode::Dmt &&
                mac_.link_state() == LinkState::Training &&
                mac_.train_step() < MacTdd::kBitloadStep) {
                pace_us = 25000u;
            }
            next_master_tx_us_ = clock_hal_.now_us() + pace_us;
        }
    }

    // Master initiates bursts either immediately on phase-locked reply, or after a dynamic timeout retry.
    if (is_master) {
        uint64_t now_after_rx = clock_hal_.now_us();
        uint32_t timeout_us = mac_.config().tdd_slot_us;
        if (mac_.link_state() == LinkState::Idle || mac_.link_state() == LinkState::Dialing) {
            timeout_us = std::max<uint32_t>(200000, timeout_us);
        } else if (mac_.link_state() == LinkState::Training) {
            timeout_us = std::min<uint32_t>(120000, timeout_us);
        } else if (mac_.phy_mode() == PhyMode::Css) {
            const uint32_t dyn = 3000u * mac_.rtt_ms() + 25000u;
            timeout_us = std::max(timeout_us, std::clamp<uint32_t>(dyn, 80000u, 150000u));
        } else {
            // Dynamic Showtime retry timeout (~65..100 ms instead of 180 ms) cuts CRC-loss stalls ~2-3x.
            const uint32_t dyn = 3000u * mac_.rtt_ms() + 25000u;
            timeout_us = std::min(timeout_us, std::clamp<uint32_t>(dyn, 65000u, 100000u));
        }
        bool due_sync = (!awaiting_reply_ && now_after_rx >= next_master_tx_us_);
        bool due_timeout = (awaiting_reply_ && now_after_rx >= last_tx_us_ &&
                            (now_after_rx - last_tx_us_) >= timeout_us);
        if ((due_sync || due_timeout) && !line_hal_.capture_in_progress()) {
            if (due_timeout) mac_.on_reply_timeout();
            transmit_burst();
            awaiting_reply_ = true;
        }
    }

    publish_stats_if_due(clock_hal_.now_us());
}

void Modem::publish_stats_if_due(uint64_t now_us) {
    auto st = mac_.speedtest_status(now_us);
    bool st_transition = (st.state != last_reported_st_state_);
    if ((now_us - last_stats_us_) >= mac_.config().stats_interval_us) {
        last_stats_us_ = now_us;
        sync_stats_from_mac();
        stats_.tx_duration_us = last_tx_dur_us_;
        stats_.demod_us = last_demod_us_;
        size_t sn = serialize_stats(stats_, host_pkt_buf_, sizeof(host_pkt_buf_));
        if (sn > 0) ble_hal_.send_stats_notification(host_pkt_buf_, sn);
        if (st.state == SpeedTestState::Running || st_transition) {
            last_reported_st_state_ = st.state;
            size_t pn = make_ble_speedtest_packet(st.state, st.elapsed_ms, st.bytes_acked, st.bps,
                                                  st.rx_bytes, st.rx_bps, st.phase,
                                                  host_pkt_buf_, sizeof(host_pkt_buf_));
            if (pn > 0) ble_hal_.send_rx_notification(host_pkt_buf_, pn);
        }
    } else if (st_transition) {
        last_reported_st_state_ = st.state;
        size_t pn = make_ble_speedtest_packet(st.state, st.elapsed_ms, st.bytes_acked, st.bps,
                                              st.rx_bytes, st.rx_bps, st.phase,
                                              host_pkt_buf_, sizeof(host_pkt_buf_));
        if (pn > 0) ble_hal_.send_rx_notification(host_pkt_buf_, pn);
    }
}

} // namespace spldsl

#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_css.hpp"
#include "spldsl/phy_digital.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl {

namespace {

// 7-byte over-the-wire MAC header:
// [0]: bits 0..2 = MacFrameType, bit 3 = has_text_ack, bit 4 = has_voice, bit 5 = has_text, bit 6 = more_frags
// [1]: session_id
// [2]: ping_id
// [3]: echo_ping_id
// [4..5]: ack_seq if has_text_ack, otherwise optional Slave [tone, new_bits] request
// [6]: train_step (during Training) or reserved (during Dial/Data)
constexpr size_t kMacHeaderBytes = 7;
// [backoff_margin:u8][10B packed bitload][profile:(max_bits<<4)|margin][tone_mask:u32 LE][voice:(policy<<4)|active]
constexpr size_t kBitloadPayloadBytes = 1 + PhyDmt::kPackedBitloadBytes + 6;
constexpr size_t kCodec2_450PackedBytes = 5; // Two 18-bit (40 ms) Codec2 450 bps frames = 36 bits = 5 bytes (80 ms)
constexpr size_t kVerifyTargetBytes = 160;   // Bit-loaded PRBS verification payload (exercises multi-symbol PAPR + SCO)
constexpr uint8_t kDefaultSnrMarginDb = 2;   // Baseline SPLDSL SNR margin (dB) above nominal AWGN thresholds
constexpr uint8_t kMaxVerifyAttempts = 2;    // Failed bit-loaded verify attempts before +3 dB margin backoff
constexpr uint8_t kMaxMarginBackoffDb = 12;  // Maximum automatic SNR margin backoff during Training
constexpr uint64_t kLinkTimeoutUs = 2500000; // 2.5 s without valid RX -> drop back to Offline
constexpr uint64_t kArqRetryUs = 65000;      // 65 ms ARQ retry interval

size_t count_data_tones_in_mask(uint32_t mask) {
    size_t c = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (PhyDmt::is_data_tone(k) && ((mask >> k) & 1u)) ++c;
    }
    return c;
}

uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint8_t verify_pattern_byte(uint8_t step, size_t idx) {
    return static_cast<uint8_t>((step * 37u + idx * 73u + 19u) & 0xFFu);
}

} // namespace

MacTdd::MacTdd(const ModemConfig& cfg) : cfg_(cfg) {
    reset_to_dialing();
}

void MacTdd::reset_to_dialing() {
    link_state_ = LinkState::Idle; // Displays "Offline" until a peer responds
    train_step_ = 0;
    unanswered_dials_ = 0;
    if (cfg_.role != NodeRole::Slave) {
        phy_mode_ = cfg_.phy_mode;
    } else {
        phy_mode_ = PhyMode::Dmt;
    }
    last_rx_text_seq_ = 0xFFFF;
    rx_text_seq_ = 0xFFFF;
    rx_text_next_frag_ = 0;
    rx_text_len_ = 0;
    eth_tx_.active = false;
    eth_tx_.len = 0;
    eth_tx_.offset = 0;
    eth_tx_.last_chunk_len = 0;
    eth_tx_.retries = 0;
    rx_eth_active_ = false;
    rx_eth_len_ = 0;
    rx_eth_next_frag_ = 0;
    has_last_delivered_eth_ = false;
    last_delivered_eth_pkt_id_ = 0;
    has_pending_eth_ack_ = false;
    has_pending_text_ack_ = false;
    pending_st_ack_seq_ = 0;
    st_in_flight_seq_ = 0;
    st_in_flight_len_ = 0;
    st_last_rx_seq_ = 0;
    peer_requests_st_rx_ = false;
    peer_snr_margin_db_ = cfg_.snr_margin_db;
    peer_max_mod_bits_ = cfg_.max_mod_bits;
    peer_tone_mask_ = cfg_.tone_mask;
    active_voice_codec_ = VoiceCodec::None;
    peer_voice_codec_ = VoiceCodec::None;
    peer_voice_policy_ = cfg_.voice_codec_policy;
    last_codec_change_us_ = 0;
    if (st_state_ == SpeedTestState::Running) {
        st_state_ = SpeedTestState::LinkLost;
        st_end_us_ = last_rx_valid_us_;
    }
    last_rx_valid_us_ = 0;
    rtt_ms_ = 0;
    last_ping_sent_us_ = 0;
    voice_queue_.clear();

    PhyDmt::make_robust_profile(tx_bits_);
    PhyDmt::make_robust_profile(rx_bits_);
    std::memcpy(pending_rx_bits_, rx_bits_, sizeof(pending_rx_bits_));
    std::memset(snr_hist_, 0, sizeof(snr_hist_));
    std::memset(showtime_snr_ema_, 0, sizeof(showtime_snr_ema_));
    snr_samples_ = 0;
    train_margin_db_ = 0;
    verify_attempts_ = 0;
    showtime_rx_since_swap_ = 0;
    showtime_crc_streak_ = 0;
    bit_swap_pending_ = false;
    pending_bitswap_ack_ = false;
    bit_swap_seq_ = 0;
    missed_replies_ = 0;
    peer_requests_swap_ = false;

    // The peer also discards partial reassembly when starting a session.
    if (!text_queue_.empty()) {
        auto& pt = text_queue_.front();
        pt.offset = pt.last_chunk_len = 0;
        pt.deferred = false;
        pt.frag_idx = pt.retries = 0;
        pt.last_sent_us = 0;
    }
    if (cfg_.role != NodeRole::Slave) {
        ++session_id_;
        if (session_id_ == 0) session_id_ = 1;
    }
}

void MacTdd::retrain() {
    reset_to_dialing();
}

void MacTdd::set_phy_mode(PhyMode mode) {
    if (cfg_.role == NodeRole::Slave) {
        phy_mode_ = mode;
    } else {
        phy_mode_ = cfg_.phy_mode;
    }
}

bool MacTdd::set_config(const ModemConfig& cfg) {
    bool needs_retrain = (cfg.role != cfg_.role) ||
                         (cfg.admin_up != cfg_.admin_up) ||
                         (cfg.snr_margin_db != cfg_.snr_margin_db) ||
                         (cfg.max_mod_bits != cfg_.max_mod_bits) ||
                         (cfg.tone_mask != cfg_.tone_mask) ||
                         (cfg.phy_mode != cfg_.phy_mode);
    bool voice_changed = (cfg.voice_codec_policy != cfg_.voice_codec_policy);
    cfg_ = cfg;
    if (needs_retrain) {
        reset_to_dialing();
    } else if (voice_changed && cfg_.role != NodeRole::Slave && link_state_ == LinkState::Showtime) {
        bool changed = update_active_voice_codec(last_rx_valid_us_, false);
        if (changed && phy_mode_ == PhyMode::Dmt && !bit_swap_pending_) {
            std::memcpy(pending_rx_bits_, rx_bits_, kDmtNumTones);
            bit_swap_pending_ = true;
            ++bit_swap_seq_;
        }
    }
    return needs_retrain;
}

void MacTdd::enqueue_text(uint16_t seq, const uint8_t* data, size_t len) {
    if (!data || !len || len > kMaxTextPayload) return;

    PendingText& pt = text_queue_.push_back_slot();
    pt = PendingText{};
    pt.seq = seq & 0x01FFu;
    std::memcpy(pt.data, data, len);
    pt.len = static_cast<uint8_t>(len);
}

bool MacTdd::enqueue_eth(const uint8_t* frame, size_t len) {
    if (!frame || len < 14 || len > kMaxEthFrameBytes || eth_tx_.active) return false;
    eth_tx_.active = true;
    if (++next_eth_pkt_id_ == 0) next_eth_pkt_id_ = 1;
    eth_tx_.pkt_id = next_eth_pkt_id_;
    eth_tx_.frag_idx = 0;
    eth_tx_.retries = 0;
    eth_tx_.len = static_cast<uint16_t>(len);
    eth_tx_.offset = 0;
    eth_tx_.last_chunk_len = 0;
    eth_tx_.last_sent_us = 0;
    std::memcpy(eth_tx_.data, frame, len);
    return true;
}

void MacTdd::enqueue_voice(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len) {
    if (!data || !len || len > kMaxVoicePayload) return;

    VoicePacket& vp = voice_queue_.push_back_slot();
    vp.codec_mode = codec_mode;
    vp.seq = seq;
    vp.len = static_cast<uint16_t>(len);
    std::memcpy(vp.data, data, len);
}

void MacTdd::accumulate_sounding(const float snr_per_tone_db[kDmtNumTones]) {
    if (!snr_per_tone_db || snr_samples_ >= kSoundingSteps) return;
    for (size_t k = 0; k < kDmtNumTones; ++k) {
        float db = std::clamp(snr_per_tone_db[k], 0.0f, 45.0f);
        snr_hist_[snr_samples_][k] = static_cast<uint8_t>(std::lround(db * 4.0f));
    }
    ++snr_samples_;
}

void MacTdd::finalize_rx_bit_loading() {
    float avg_snr[kDmtNumTones] = {};
    if (snr_samples_ > 0) {
        const size_t n = snr_samples_;
        // Trim worst 12.5% (single-burst ADC/impulse glitches) and best 12.5% (lucky preamble
        // noise cancellations), then average linear Noise-to-Signal Ratio (N/S) over the middle 75%.
        const size_t trim = n / 8;
        const size_t lo = trim;
        const size_t hi = (n > 2 * trim) ? (n - trim) : n;
        const float inv = 1.0f / static_cast<float>(hi - lo);
        const float margin = static_cast<float>(active_snr_margin_db() + train_margin_db_);
        const uint8_t max_mod = active_max_mod_bits();
        const uint32_t mask = active_tone_mask();
        uint8_t col[kSoundingSteps];
        for (size_t k = 0; k < kDmtNumTones; ++k) {
            for (size_t i = 0; i < n; ++i) col[i] = snr_hist_[i][k];
            std::sort(col, col + n);
            float nsr_sum = 0.0f;
            for (size_t i = lo; i < hi; ++i) {
                float db = static_cast<float>(col[i]) * 0.25f;
                nsr_sum += std::pow(10.0f, -0.1f * db);
            }
            float mean_nsr = std::max(nsr_sum * inv, 1e-5f);
            float snr_db = -10.0f * std::log10(mean_nsr);
            showtime_snr_ema_[k] = std::clamp(snr_db, 0.0f, 45.0f);
            avg_snr[k] = ((mask >> k) & 1u) ? std::clamp(snr_db - margin, 0.0f, 45.0f) : -100.0f;
        }
        PhyDmt::compute_bit_loading(avg_snr, rx_bits_);
        // Enforce authoritative max modulation cap and tone mask.
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (!PhyDmt::is_data_tone(k)) continue;
            if (((mask >> k) & 1u) == 0u) {
                rx_bits_[k] = 0;
            } else if (rx_bits_[k] > max_mod) {
                rx_bits_[k] = max_mod;
            }
        }
    } else {
        PhyDmt::make_robust_profile(rx_bits_);
    }
}

bool MacTdd::propose_bit_swap_rx(uint8_t out_bits[kDmtNumTones], bool emergency) {
    if (emergency && train_margin_db_ < kMaxMarginBackoffDb) {
        train_margin_db_ = static_cast<uint8_t>(std::min<uint8_t>(train_margin_db_ + 3u, kMaxMarginBackoffDb));
    }
    const float margin = static_cast<float>(active_snr_margin_db() + train_margin_db_);
    const uint8_t max_mod = active_max_mod_bits();
    const uint32_t mask = active_tone_mask();
    float eff_snr[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        eff_snr[k] = ((mask >> k) & 1u) ? std::clamp(showtime_snr_ema_[k] - margin, 0.0f, 45.0f) : -100.0f;
    }
    uint8_t ideal[kDmtNumTones] = {};
    PhyDmt::compute_bit_loading(eff_snr, ideal);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (!PhyDmt::is_data_tone(k)) continue;
        if (((mask >> k) & 1u) == 0u) {
            ideal[k] = 0;
        } else if (ideal[k] > max_mod) {
            ideal[k] = max_mod;
        }
    }

    if (emergency) {
        // The last valid SNR can be stale during sustained loss. Step down
        // even if the old estimate still indicates a clean line.
        constexpr uint8_t lower[] = {0, 1, 1, 2, 2, 4, 4};
        for (size_t k = 0; k < kDmtNumTones; ++k)
            out_bits[k] = std::min(ideal[k], lower[rx_bits_[k]]);
    } else {
        // Hysteresis: require +2.5 dB extra headroom to upgrade a tone, or -1.5 dB below threshold to downgrade.
        std::memcpy(out_bits, rx_bits_, kDmtNumTones);
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (!PhyDmt::is_data_tone(k)) continue;
            uint8_t cur = rx_bits_[k];
            uint8_t tgt = ideal[k];
            if (tgt > cur && eff_snr[k] >= PhyDmt::kSnrThresholdDb[tgt] + 2.5f) {
                out_bits[k] = tgt;
            } else if (tgt < cur && eff_snr[k] < PhyDmt::kSnrThresholdDb[cur] - 1.5f) {
                out_bits[k] = tgt;
            }
        }
    }
    // Hysteresis can suppress new tones while old ones are disabled.
    if (dmt_raw_bitrate(out_bits) < (8u * kSampleRateHz) / kDmtSymLen) {
        std::memcpy(out_bits, ideal, kDmtNumTones);
    }
    return std::memcmp(out_bits, rx_bits_, kDmtNumTones) != 0;
}

VoiceCodec MacTdd::select_auto_voice_codec(uint64_t now_us, bool crc_stress) const {
    if (phy_mode_ == PhyMode::Digital) {
        return VoiceCodec::Opus48;
    }
    if (phy_mode_ == PhyMode::Css) {
        return VoiceCodec::Codec2_450;
    }

    const uint32_t min_raw_bps = std::min(dmt_raw_bitrate(tx_bits_), dmt_raw_bitrate(rx_bits_));
    // Raw DMT bitrate thresholds (bps) for each tier (index 0 = Opus48 .. 5 = Codec2_450).
    constexpr uint32_t kThresholds[6] = {260000u, 130000u, 65000u, 35000u, 18000u, 0u};
    constexpr VoiceCodec kTiers[6] = {
        VoiceCodec::Opus48,
        VoiceCodec::Opus24,
        VoiceCodec::Opus12,
        VoiceCodec::Opus6,
        VoiceCodec::Codec2_2400,
        VoiceCodec::Codec2_450,
    };

    size_t ideal_idx = 5;
    for (size_t i = 0; i < 6; ++i) {
        if (min_raw_bps >= kThresholds[i]) {
            ideal_idx = i;
            break;
        }
    }

    // Immediate selection on initial Showtime entry.
    if (active_voice_codec_ == VoiceCodec::None) {
        return kTiers[ideal_idx];
    }

    size_t cur_idx = 5;
    for (size_t i = 0; i < 6; ++i) {
        if (kTiers[i] == active_voice_codec_) {
            cur_idx = i;
            break;
        }
    }

    // Fast downgrade on CRC stress or when raw bitrate falls below current tier threshold.
    if (crc_stress && cur_idx < 5) {
        return kTiers[cur_idx + 1];
    }
    if (ideal_idx > cur_idx) {
        return kTiers[ideal_idx];
    }

    // Hysteresis on upgrade: require +20% bitrate headroom and 5 s dwell time.
    if (ideal_idx < cur_idx && now_us >= last_codec_change_us_ &&
        (now_us - last_codec_change_us_) >= 5000000ULL) {
        size_t next_idx = cur_idx - 1;
        while (next_idx > ideal_idx &&
               min_raw_bps >= (kThresholds[next_idx - 1] * 6u) / 5u) {
            --next_idx;
        }
        if (min_raw_bps >= (kThresholds[next_idx] * 6u) / 5u) {
            return kTiers[next_idx];
        }
    }

    return active_voice_codec_;
}

bool MacTdd::update_active_voice_codec(uint64_t now_us, bool crc_stress) {
    if (link_state_ != LinkState::Showtime) {
        bool changed = (active_voice_codec_ != VoiceCodec::None);
        active_voice_codec_ = VoiceCodec::None;
        return changed;
    }

    VoiceCodec target = VoiceCodec::None;
    if (cfg_.role == NodeRole::Slave) {
        if (phy_mode_ == PhyMode::Digital) {
            target = (peer_voice_policy_ == VoiceCodecPolicy::Auto)
                         ? VoiceCodec::Opus48
                         : static_cast<VoiceCodec>(peer_voice_policy_);
        } else if (phy_mode_ == PhyMode::Css) {
            target = (peer_voice_policy_ == VoiceCodecPolicy::Auto)
                         ? VoiceCodec::Codec2_450
                         : static_cast<VoiceCodec>(peer_voice_policy_);
        } else {
            target = (peer_voice_codec_ != VoiceCodec::None)
                         ? peer_voice_codec_
                         : VoiceCodec::Codec2_450;
        }
    } else if (cfg_.voice_codec_policy != VoiceCodecPolicy::Auto) {
        target = static_cast<VoiceCodec>(cfg_.voice_codec_policy);
    } else {
        target = select_auto_voice_codec(now_us, crc_stress);
    }

    if (target != active_voice_codec_) {
        active_voice_codec_ = target;
        last_codec_change_us_ = now_us;
        return true;
    }
    return false;
}

void MacTdd::start_speedtest(uint64_t now_us) {
    if (link_state_ != LinkState::Showtime) {
        st_state_ = SpeedTestState::LinkLost;
        st_start_us_ = st_end_us_ = now_us;
        st_bytes_acked_ = 0;
        st_rx_bytes_ = 0;
        return;
    }
    st_state_ = SpeedTestState::Running;
    st_start_us_ = now_us;
    st_end_us_ = 0;
    st_bytes_acked_ = 0;
    st_rx_bytes_ = 0;
    st_in_flight_seq_ = 0;
    st_in_flight_len_ = 0;
    st_last_rx_seq_ = 0;
}

void MacTdd::stop_speedtest(uint64_t now_us, SpeedTestState reason) {
    if (st_state_ != SpeedTestState::Running) return;
    st_state_ = reason;
    st_end_us_ = now_us;
    st_in_flight_seq_ = 0;
    st_in_flight_len_ = 0;
}

SpeedTestStatus MacTdd::speedtest_status(uint64_t now_us) {
    if (st_state_ == SpeedTestState::Running && now_us >= st_start_us_ + kSpeedTestDurationUs) {
        st_end_us_ = st_start_us_ + kSpeedTestDurationUs;
        st_state_ = (st_bytes_acked_ || st_rx_bytes_) ? SpeedTestState::Complete : SpeedTestState::NoAcks;
        st_in_flight_seq_ = 0;
        st_in_flight_len_ = 0;
    }
    SpeedTestStatus out;
    out.state = st_state_;
    uint64_t end_t = (st_state_ == SpeedTestState::Running) ? now_us : st_end_us_;
    uint64_t elapsed_us = (end_t > st_start_us_) ? (end_t - st_start_us_) : 0;
    if (elapsed_us > kSpeedTestDurationUs) elapsed_us = kSpeedTestDurationUs;
    out.elapsed_ms = static_cast<uint16_t>(elapsed_us / 1000);
    out.bytes_acked = st_bytes_acked_;
    out.rx_bytes = st_rx_bytes_;
    uint64_t tx_us = std::min(elapsed_us, kSpeedTestPhaseUs);
    uint64_t rx_us = (elapsed_us > kSpeedTestPhaseUs) ? (elapsed_us - kSpeedTestPhaseUs) : 0;
    out.bps = (tx_us > 0)
                  ? static_cast<uint32_t>((static_cast<uint64_t>(st_bytes_acked_) * 8000000ULL) / tx_us)
                  : 0;
    out.rx_bps = (rx_us > 0)
                     ? static_cast<uint32_t>((static_cast<uint64_t>(st_rx_bytes_) * 8000000ULL) / rx_us)
                     : 0;
    out.phase = (elapsed_us >= kSpeedTestPhaseUs) ? 1u : 0u;
    return out;
}

void MacTdd::check_timeout(uint64_t now_us) {
    if (st_state_ == SpeedTestState::Running && now_us >= st_start_us_ + kSpeedTestDurationUs) {
        st_end_us_ = st_start_us_ + kSpeedTestDurationUs;
        st_state_ = (st_bytes_acked_ || st_rx_bytes_) ? SpeedTestState::Complete : SpeedTestState::NoAcks;
    }
    if (link_state_ != LinkState::Idle &&
        (link_state_ != LinkState::Dialing || cfg_.role == NodeRole::Slave) &&
        now_us >= last_rx_valid_us_ &&
        (now_us - last_rx_valid_us_) > kLinkTimeoutUs) {
        if (st_state_ == SpeedTestState::Running) {
            st_state_ = SpeedTestState::LinkLost;
            st_end_us_ = now_us;
        }
        reset_to_dialing();
    }
}

size_t MacTdd::build_tx_frame(uint64_t now_us, bool& out_use_bitload, uint8_t* out_buf, size_t max_len) {
    if (!out_buf || max_len < kMacHeaderBytes) return 0;
    check_timeout(now_us);

    const bool is_master = (cfg_.role != NodeRole::Slave);
    const bool is_dmt = (phy_mode_ == PhyMode::Dmt);
    const bool is_css = (phy_mode_ == PhyMode::Css);

    // If bit-loaded verification fails repeatedly on Master, add +3 dB SNR margin and
    // drop back to robust BPSK kBitloadStep so both ends renegotiate conservatively.
    // Skip backoff if both directions are already at the minimum 8-tone BPSK floor.
    if (is_dmt && is_master && link_state_ == LinkState::Training && train_step_ > kBitloadStep) {
        size_t max_bps = std::max(dmt_raw_bitrate(rx_bits_), dmt_raw_bitrate(tx_bits_));
        if (verify_attempts_ >= kMaxVerifyAttempts && train_margin_db_ < kMaxMarginBackoffDb &&
            max_bps > (8u * kSampleRateHz) / kDmtSymLen) {
            train_margin_db_ = static_cast<uint8_t>(std::min<uint8_t>(train_margin_db_ + 3u, kMaxMarginBackoffDb));
            train_step_ = kBitloadStep;
            verify_attempts_ = 0;
            finalize_rx_bit_loading();
        } else {
            ++verify_attempts_;
        }
    }

    // Showtime Seamless Rate Adaptation (SRA / Bit-Swap):
    // Master initiates an atomic 1-RTT BitSwap in robust BPSK if CRC errors spike or EMA SNR shifts.
    if (is_dmt && cfg_.sra_enabled && is_master && link_state_ == LinkState::Showtime && !bit_swap_pending_) {
        const bool emergency = showtime_crc_streak_ >= 3;
        // A missing reply may mean the Slave cannot decode our current TX profile.
        // Poll it in robust BPSK even when our own RX profile is unchanged.
        const bool poll = missed_replies_ >= 3 || peer_requests_swap_;
        if (emergency || poll || showtime_rx_since_swap_ >= 48) {
            bool bits_changed = propose_bit_swap_rx(pending_rx_bits_, emergency);
            bool codec_changed = update_active_voice_codec(now_us, emergency);
            if (bits_changed || codec_changed || poll) {
                if (!bits_changed) std::memcpy(pending_rx_bits_, rx_bits_, kDmtNumTones);
                bit_swap_pending_ = true;
                ++bit_swap_seq_;
            }
            peer_requests_swap_ = false;
            showtime_rx_since_swap_ = 0;
            showtime_crc_streak_ = 0;
        }
    }
    if (!is_dmt && is_master && link_state_ == LinkState::Showtime) {
        update_active_voice_codec(now_us, showtime_crc_streak_ >= 3);
    }

    const bool sending_bitswap = is_dmt && (link_state_ == LinkState::Showtime) &&
                                 ((is_master && bit_swap_pending_) || (!is_master && pending_bitswap_ack_));

    const bool text_due = !text_queue_.empty() &&
                          (text_queue_.front().last_chunk_len == 0 ||
                           (now_us - text_queue_.front().last_sent_us) >= kArqRetryUs);
    const bool sending_eth = (link_state_ == LinkState::Showtime) && !sending_bitswap &&
                             !text_due && voice_queue_.empty() &&
                             st_state_ != SpeedTestState::Running && !peer_requests_st_rx_ &&
                             (eth_tx_.active || has_pending_eth_ack_);

    out_use_bitload = is_dmt &&
                      ((link_state_ == LinkState::Showtime && !sending_bitswap) ||
                       (link_state_ == LinkState::Training && train_step_ > kBitloadStep));

    MacFrameType ftype = MacFrameType::Data;
    if (link_state_ == LinkState::Idle || link_state_ == LinkState::Dialing) {
        if (is_master) {
            ftype = MacFrameType::Dial;
            if (unanswered_dials_ < 3) {
                link_state_ = LinkState::Dialing;
                ++unanswered_dials_;
            } else {
                // No peer responding -> report Offline while still probing quietly.
                link_state_ = LinkState::Idle;
            }
        } else {
            ftype = MacFrameType::DialAck;
        }
    } else if (link_state_ == LinkState::Training) {
        ftype = is_master ? MacFrameType::Train : MacFrameType::TrainAck;
    } else if (sending_bitswap) {
        ftype = is_master ? MacFrameType::BitSwap : MacFrameType::BitSwapAck;
    } else if (sending_eth) {
        ftype = MacFrameType::EthData;
    } else {
        ftype = MacFrameType::Data;
    }

    std::memset(out_buf, 0, kMacHeaderBytes);
    size_t frame_len = kMacHeaderBytes;
    const size_t frame_cap = std::min(max_len, kMaxFrameBytes);
    auto push_byte = [&](uint8_t b) {
        if (frame_len < frame_cap) out_buf[frame_len++] = b;
    };
    auto push_bytes = [&](const uint8_t* src, size_t n) {
        if (frame_len + n <= frame_cap) {
            std::memcpy(out_buf + frame_len, src, n);
            frame_len += n;
        }
    };
    uint8_t flags = static_cast<uint8_t>(ftype) & 0x07u;

    ++ping_id_;
    last_ping_sent_us_ = now_us;
    out_buf[1] = session_id_;
    out_buf[2] = ping_id_;
    out_buf[3] = last_rx_ping_id_;
    if (link_state_ == LinkState::Training) {
        out_buf[6] = train_step_;
    } else if (sending_bitswap) {
        out_buf[6] = bit_swap_seq_;
    } else {
        out_buf[6] = pending_st_ack_seq_;
        pending_st_ack_seq_ = 0;
    }

    // On kBitloadStep or Showtime BitSwap, append [backoff_margin][10B bitload][profile][4B tone_mask] in robust BPSK.
    auto append_bitload_profile = [&](const uint8_t bits[kDmtNumTones]) {
        uint8_t packed[PhyDmt::kPackedBitloadBytes];
        PhyDmt::pack_bit_loading(bits, packed);
        push_byte(train_margin_db_);
        push_bytes(packed, PhyDmt::kPackedBitloadBytes);
        uint8_t prof = static_cast<uint8_t>((active_snr_margin_db() & 0x0Fu) |
                                            ((active_max_mod_bits() & 0x07u) << 4));
        uint32_t mask = active_tone_mask();
        push_byte(prof);
        push_byte(static_cast<uint8_t>(mask & 0xFFu));
        push_byte(static_cast<uint8_t>((mask >> 8) & 0xFFu));
        push_byte(static_cast<uint8_t>((mask >> 16) & 0xFFu));
        push_byte(static_cast<uint8_t>((mask >> 24) & 0xFFu));
        uint8_t vc = (cfg_.role != NodeRole::Slave && cfg_.voice_codec_policy != VoiceCodecPolicy::Auto)
                         ? static_cast<uint8_t>(cfg_.voice_codec_policy)
                         : static_cast<uint8_t>(active_voice_codec_);
        uint8_t vp = static_cast<uint8_t>(active_voice_codec_policy());
        push_byte(static_cast<uint8_t>((vc & 0x0Fu) | ((vp & 0x0Fu) << 4)));
    };
    if (is_dmt && link_state_ == LinkState::Training && train_step_ == kBitloadStep) {
        append_bitload_profile(rx_bits_);
    } else if (sending_bitswap) {
        append_bitload_profile(is_master ? pending_rx_bits_ : rx_bits_);
        if (!is_master) pending_bitswap_ack_ = false;
    } else if (is_dmt && link_state_ == LinkState::Training && train_step_ > kBitloadStep) {
        // Bit-loaded PRBS verification burst: target ~24 OFDM symbols (~7.5 ms) so high-SNR
        // 16/64-QAM lines test ~160B bursts while extreme low-SNR BPSK lines test ~16B bursts.
        size_t bits_per_sym = 0;
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (PhyDmt::is_data_tone(k)) bits_per_sym += tx_bits_[k];
        }
        // Verification frames fit the short-frame rate-1/2 code.
        const size_t approx_info_bytes = bits_per_sym * 24u / 16u;
        size_t vlen = std::clamp<size_t>(approx_info_bytes, 16u, kVerifyTargetBytes);
        while (vlen > 16 &&
               PhyDmt::estimate_burst_samples(kMacHeaderBytes + vlen, tx_bits_, true) >
                   (kMaxBurstSamples - 400)) {
            vlen = (vlen > 24) ? (vlen - 16) : 16;
        }
        if (kMacHeaderBytes + vlen > frame_cap) vlen = frame_cap - kMacHeaderBytes;
        for (size_t i = 0; i < vlen; ++i) {
            push_byte(verify_pattern_byte(train_step_, i));
        }
    }

    // Showtime L2 Ethernet frame (fragmented stop-and-wait ARQ over current PHY budget).
    if (sending_eth) {
        size_t max_payload = kMacHeaderBytes;
        if (phy_mode_ == PhyMode::Digital) {
            max_payload = std::min(frame_cap, PhyDigital::kMaxPayloadBytes);
        } else {
            size_t hi = is_css ? std::min(frame_cap, PhyCss::kMaxPayloadBytes) : frame_cap;
            while (max_payload < hi) {
                size_t mid = (max_payload + hi + 1) / 2;
                size_t est = is_css ? PhyCss::estimate_burst_samples(mid)
                                    : PhyDmt::estimate_burst_samples(mid, tx_bits_, true);
                if (est > 0 && est <= kMaxBurstSamples - 400)
                    max_payload = mid;
                else
                    hi = mid - 1;
            }
        }

        if (has_pending_text_ack_) {
            flags |= 0x08u;
            out_buf[4] = static_cast<uint8_t>(pending_text_ack_seq_ & 0xFFu);
            out_buf[5] = static_cast<uint8_t>((pending_text_ack_seq_ >> 8) & 0xFFu);
            has_pending_text_ack_ = false;
        } else if (is_dmt && cfg_.sra_enabled && !is_master && showtime_rx_since_swap_ >= 48) {
            uint8_t proposed[kDmtNumTones];
            if (propose_bit_swap_rx(proposed, false)) {
                for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                    if (proposed[k] == rx_bits_[k]) continue;
                    out_buf[4] = static_cast<uint8_t>(k);
                    out_buf[5] = proposed[k];
                    break;
                }
            } else {
                showtime_rx_since_swap_ = 0;
            }
        }

        if (has_pending_eth_ack_ && frame_len + 2 <= max_payload) {
            flags |= 0x10u;
            push_byte(pending_eth_ack_pkt_id_);
            push_byte(pending_eth_ack_frag_idx_);
            has_pending_eth_ack_ = false;
        }

        if (eth_tx_.active) {
            bool due = (eth_tx_.last_chunk_len == 0) || ((now_us - eth_tx_.last_sent_us) >= kArqRetryUs);
            if (due && eth_tx_.retries >= 4) {
                eth_tx_.active = false;
                eth_tx_.last_chunk_len = 0;
                eth_tx_.retries = 0;
                ++eth_drops_total_;
            } else if (due) {
                size_t avail = (max_payload > frame_len + 4) ? (max_payload - frame_len - 4) : 0;
                size_t remaining = (eth_tx_.offset < eth_tx_.len) ? (eth_tx_.len - eth_tx_.offset) : 0;
                size_t chunk_len = std::min(avail, remaining);
                if (eth_tx_.last_chunk_len > 0 && eth_tx_.last_chunk_len <= avail &&
                    eth_tx_.last_chunk_len <= remaining) {
                    chunk_len = eth_tx_.last_chunk_len;
                }
                if (chunk_len > 0) {
                    bool more_frags = (eth_tx_.offset + chunk_len) < eth_tx_.len;
                    flags |= 0x20u;
                    if (more_frags) flags |= 0x40u;
                    push_byte(eth_tx_.pkt_id);
                    push_byte(eth_tx_.frag_idx);
                    push_byte(static_cast<uint8_t>(chunk_len & 0xFFu));
                    push_byte(static_cast<uint8_t>((chunk_len >> 8) & 0xFFu));
                    push_bytes(eth_tx_.data + eth_tx_.offset, chunk_len);
                    eth_tx_.last_chunk_len = static_cast<uint16_t>(chunk_len);
                    eth_tx_.last_sent_us = now_us;
                    ++eth_tx_.retries;
                }
            }
        }
    }

    // Only multiplex Voice & ARQ Text once we have reached Showtime (and not sending a BitSwap or EthData frame)!
    if (link_state_ == LinkState::Showtime && !sending_bitswap && !sending_eth) {
        // Reserve room for the wake chirp, trigger offset and quiet tail. Compute
        // one budget for all three streams, including their subheaders.
        size_t max_payload = kMacHeaderBytes;
        if (phy_mode_ == PhyMode::Digital) {
            max_payload = std::min(frame_cap, PhyDigital::kMaxPayloadBytes);
        } else {
            size_t hi = is_css ? std::min(frame_cap, PhyCss::kMaxPayloadBytes) : frame_cap;
            while (max_payload < hi) {
                size_t mid = (max_payload + hi + 1) / 2;
                size_t est = is_css ? PhyCss::estimate_burst_samples(mid)
                                    : PhyDmt::estimate_burst_samples(mid, tx_bits_, true);
                if (est > 0 && est <= kMaxBurstSamples - 400)
                    max_payload = mid;
                else
                    hi = mid - 1;
            }
        }
        size_t voice_limit = max_payload;
        if (!text_queue_.empty()) {
            const auto& pt = text_queue_.front();
            if (pt.deferred) {
                voice_limit = kMacHeaderBytes; // Guarantee text makes progress on the next turn
            } else if (pt.last_chunk_len && now_us - pt.last_sent_us >= kArqRetryUs) {
                voice_limit = max_payload >= 3 + pt.last_chunk_len
                                  ? max_payload - 3 - pt.last_chunk_len : kMacHeaderBytes;
            }
        }

        if (has_pending_text_ack_) {
            flags |= 0x08u;
            out_buf[4] = static_cast<uint8_t>(pending_text_ack_seq_ & 0xFFu);
            out_buf[5] = static_cast<uint8_t>((pending_text_ack_seq_ >> 8) & 0xFFu);
            has_pending_text_ack_ = false;
        } else if (is_dmt && cfg_.sra_enabled && !is_master && showtime_rx_since_swap_ >= 48) {
            // Carry the first changed tone as a hint. The robust exchange
            // commits both complete tables, so losing this hint is harmless.
            uint8_t proposed[kDmtNumTones];
            if (propose_bit_swap_rx(proposed, false)) {
                for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                    if (proposed[k] == rx_bits_[k]) continue;
                    out_buf[4] = static_cast<uint8_t>(k);
                    out_buf[5] = proposed[k];
                    break;
                }
            } else {
                showtime_rx_since_swap_ = 0;
            }
        }

        // Priority 1: Voice frame.
        // - Opus (modes 1..4): coalesce with 1B length prefix per frame.
        // - Codec2 2400 (mode 5): raw concatenated 6B frames.
        // - Codec2 450 (mode 6): fixed 5B payload; in CSS mode use compact 2B subheader [mode][seq].
        if (!voice_queue_.empty()) {
            // A single real-time packet that no longer fits after a downshift
            // cannot be split across bursts. Do not block subsequent audio.
            while (!voice_queue_.empty()) {
                const auto& v = voice_queue_.front();
                const bool compact_css = is_css && v.codec_mode == static_cast<uint8_t>(VoiceCodec::Codec2_450) &&
                                         v.len == kCodec2_450PackedBytes;
                const size_t hdr_len = compact_css ? 2u : 3u;
                const size_t need = v.len + (is_opus_codec(v.codec_mode) ? 1u : 0u);
                if (need <= kMaxVoicePayload && kMacHeaderBytes + hdr_len + need <= max_payload) break;
                voice_queue_.pop_front();
                ++voice_drops_total_;
            }
        }
        if (!voice_queue_.empty()) {
            const VoicePacket& first = voice_queue_.front();
            const bool first_compact_css = is_css &&
                                           first.codec_mode == static_cast<uint8_t>(VoiceCodec::Codec2_450) &&
                                           first.len == kCodec2_450PackedBytes;
            const size_t hdr_len = first_compact_css ? 2u : 3u;
            const bool opus_mode = is_opus_codec(first.codec_mode);
            const size_t first_need = opus_mode ? (1u + first.len) : first.len;
            if (frame_len + hdr_len + first_need <= voice_limit && first_need <= kMaxVoicePayload) {
                flags |= 0x10u;
                uint8_t mode = first.codec_mode;
                uint8_t seq = first.seq;
                push_byte(mode);
                push_byte(seq);
                size_t len_pos = 0;
                if (!first_compact_css) {
                    len_pos = frame_len;
                    push_byte(0); // Filled below
                }

                size_t packed_len = 0;
                while (!voice_queue_.empty()) {
                    const VoicePacket& vp = voice_queue_.front();
                    if (packed_len > 0 && (first_compact_css || vp.codec_mode != mode)) break;
                    const size_t need = opus_mode ? (1u + vp.len) : vp.len;
                    if (frame_len + need > voice_limit) break;
                    if (packed_len + need > kMaxVoicePayload) break;
                    if (opus_mode) {
                        push_byte(static_cast<uint8_t>(vp.len));
                    }
                    push_bytes(vp.data, vp.len);
                    packed_len += need;
                    ++voice_tx_frames_total_;
                    voice_queue_.pop_front();
                    if (first_compact_css) break;
                }
                if (!first_compact_css) {
                    out_buf[len_pos] = static_cast<uint8_t>(packed_len);
                }
            }
        }

        // Priority 2: Reliable ARQ Text message (with automatic fragmentation).
        bool sent_arq_slot = false;
        if (!text_queue_.empty()) {
            PendingText& pt = text_queue_.front();
            bool due = (pt.last_chunk_len == 0) || ((now_us - pt.last_sent_us) >= kArqRetryUs);
            if (due && pt.retries > 12) {
                text_queue_.pop_front();
            } else if (due) {
                size_t avail = (max_payload > frame_len + 3) ? (max_payload - frame_len - 3) : 0;
                size_t remaining = (pt.offset < pt.len) ? (pt.len - pt.offset) : 0;
                size_t chunk_len = std::min(avail, remaining);
                if (pt.last_chunk_len && pt.last_chunk_len < remaining) {
                    chunk_len = avail >= pt.last_chunk_len ? pt.last_chunk_len : 0;
                } else if (chunk_len < remaining) {
                    chunk_len = std::min<size_t>(chunk_len, 48);
                }
                pt.deferred = chunk_len == 0;
                if (chunk_len > 0) {
                    bool more_frags = (pt.offset + chunk_len) < pt.len;
                    uint16_t wire_seq = static_cast<uint16_t>((pt.seq & 0x01FFu) |
                                                              ((static_cast<uint16_t>(pt.frag_idx) & 0x3Fu) << 10));
                    flags |= 0x20u;
                    if (more_frags) flags |= 0x40u;
                    push_byte(static_cast<uint8_t>(wire_seq & 0xFFu));
                    push_byte(static_cast<uint8_t>((wire_seq >> 8) & 0xFFu));
                    push_byte(static_cast<uint8_t>(chunk_len));
                    push_bytes(pt.data + pt.offset, chunk_len);
                    pt.last_chunk_len = chunk_len;
                    pt.last_sent_us = now_us;
                    ++pt.retries;
                    sent_arq_slot = true;
                }
            }
        }
        (void)sent_arq_slot;
        // Priority 3: Pico-to-Pico bidirectional wire speedtest (Phase 1: TX bulk, Phase 2: RX request).
        if (st_state_ == SpeedTestState::Running) {
            uint64_t elapsed = (now_us > st_start_us_) ? (now_us - st_start_us_) : 0;
            if (elapsed < kSpeedTestPhaseUs) {
                if (frame_len + 4 <= max_payload) {
                    size_t st_len = max_payload - frame_len - 3;
                    if (++st_seq_ == 0) st_seq_ = 1;
                    flags |= 0x80u;
                    push_byte(st_seq_);
                    push_byte(static_cast<uint8_t>(st_len & 0xFFu));
                    push_byte(static_cast<uint8_t>((st_len >> 8) & 0xFFu));
                    for (size_t i = 0; i < st_len; ++i) {
                        push_byte(static_cast<uint8_t>((st_seq_ + i * 73u) & 0xFFu));
                    }
                    st_in_flight_seq_ = st_seq_;
                    st_in_flight_len_ = static_cast<uint16_t>(st_len);
                }
            } else if (frame_len + 3 <= max_payload) {
                // Phase 2 (RX): send zero-length speedtest request so peer replies with a full bulk burst.
                if (++st_seq_ == 0) st_seq_ = 1;
                flags |= 0x80u;
                push_byte(st_seq_);
                push_byte(0);
                push_byte(0);
            }
        } else if (peer_requests_st_rx_) {
            peer_requests_st_rx_ = false;
            if (frame_len + 4 <= max_payload) {
                size_t st_len = max_payload - frame_len - 3;
                if (++st_seq_ == 0) st_seq_ = 1;
                flags |= 0x80u;
                push_byte(st_seq_);
                push_byte(static_cast<uint8_t>(st_len & 0xFFu));
                push_byte(static_cast<uint8_t>((st_len >> 8) & 0xFFu));
                for (size_t i = 0; i < st_len; ++i) {
                    push_byte(static_cast<uint8_t>((st_seq_ + i * 73u) & 0xFFu));
                }
            }
        }
    }

    out_buf[0] = flags;
    ++tx_frames_total_;
    return frame_len;
}

std::vector<uint8_t> MacTdd::build_tx_frame(uint64_t now_us, bool& out_use_bitload) {
    std::vector<uint8_t> frame(kMaxFrameBytes);
    size_t n = build_tx_frame(now_us, out_use_bitload, frame.data(), frame.size());
    frame.resize(n);
    return frame;
}

bool MacTdd::on_rx_frame(const uint8_t* frame, size_t len, const float snr_per_tone_db[kDmtNumTones],
                         uint64_t now_us,
                         const std::function<void(uint16_t seq, const uint8_t*, size_t)>& on_text,
                         const std::function<void(uint16_t seq)>& on_text_ack,
                         const std::function<void(uint8_t mode, uint8_t seq, const uint8_t*, size_t)>& on_voice,
                         const std::function<void(const uint8_t*, size_t)>& on_eth) {
    if (!frame || len < kMacHeaderBytes || len > kMaxFrameBytes) return false;

    const uint8_t flags = frame[0];
    const auto ftype = static_cast<MacFrameType>(flags & 0x07u);
    const uint8_t rx_session = frame[1];
    const bool is_master = (cfg_.role != NodeRole::Slave);
    const bool is_dmt = (phy_mode_ == PhyMode::Dmt);
    const bool is_css = (phy_mode_ == PhyMode::Css);
    const uint8_t max_train_steps = is_dmt ? kTrainingSteps
                                           : (is_css ? kCssTrainingSteps : kDigitalTrainingSteps);

    // Validate framing before mutating state.
    if (ftype == MacFrameType::Dial || ftype == MacFrameType::DialAck) {
        if (len != kMacHeaderBytes || (flags & 0xF8u)) return false;
    } else if (ftype == MacFrameType::Train || ftype == MacFrameType::TrainAck) {
        if (flags & 0xF8u) return false;
        uint8_t step = frame[6];
        if (!is_dmt) {
            if (step >= max_train_steps || len != kMacHeaderBytes) return false;
        } else {
            if (step >= kTrainingSteps) return false;
            if (step < kSoundingSteps) {
                if (len != kMacHeaderBytes) return false;
            } else if (step == kBitloadStep) {
                if (len != kMacHeaderBytes + kBitloadPayloadBytes) return false;
            } else {
                if (len < kMacHeaderBytes + 16) return false;
                for (size_t i = 0; i < len - kMacHeaderBytes; ++i) {
                    if (frame[kMacHeaderBytes + i] != verify_pattern_byte(step, i)) return false;
                }
            }
        }
    } else if (ftype == MacFrameType::BitSwap || ftype == MacFrameType::BitSwapAck) {
        if (!is_dmt || (flags & 0xF8u) || len != kMacHeaderBytes + kBitloadPayloadBytes) return false;
    } else if (ftype == MacFrameType::EthData) {
        if ((flags & 0x80u) || ((flags & 0x40u) && !(flags & 0x20u))) return false;
        size_t end = kMacHeaderBytes;
        if (flags & 0x10u) {
            if (end + 2 > len) return false;
            end += 2;
        }
        if (flags & 0x20u) {
            if (end + 4 > len) return false;
            size_t frag_len = static_cast<size_t>(frame[end + 2]) |
                              (static_cast<size_t>(frame[end + 3]) << 8);
            if (frag_len == 0 || frag_len > kMaxEthFrameBytes) return false;
            end += 4 + frag_len;
            if (end > len) return false;
        }
        if (end != len) return false;
    } else if (ftype == MacFrameType::Data) {
        if ((flags & 0x40u) && !(flags & 0x20u)) return false;
        size_t end = kMacHeaderBytes;
        if (flags & 0x10u) {
            if (is_css && end + 2 <= len &&
                frame[end] == static_cast<uint8_t>(VoiceCodec::Codec2_450)) {
                end += 2 + kCodec2_450PackedBytes;
                if (end > len) return false;
            } else {
                if (end + 3 > len || !frame[end + 2]) return false;
                end += 3 + frame[end + 2];
                if (end > len) return false;
            }
        }
        if (flags & 0x20u) {
            if (end + 3 > len || !frame[end + 2]) return false;
            end += 3 + frame[end + 2];
            if (end > len) return false;
        }
        if (flags & 0x80u) {
            if (end + 3 > len) return false;
            size_t st_len = static_cast<size_t>(frame[end + 1]) |
                            (static_cast<size_t>(frame[end + 2]) << 8);
            end += 3 + st_len;
            if (end > len) return false;
        }
        if (end != len) return false;
    } else {
        return false;
    }

    // Reject invalid tone codes, padding, profile settings, and profiles below the minimum
    // budget before a control frame can change either direction.
    if (ftype == MacFrameType::BitSwap || ftype == MacFrameType::BitSwapAck ||
        ((ftype == MacFrameType::Train || ftype == MacFrameType::TrainAck) && frame[6] == kBitloadStep)) {
        uint8_t bits[kDmtNumTones], packed[PhyDmt::kPackedBitloadBytes];
        const auto* table = frame + kMacHeaderBytes + 1;
        PhyDmt::unpack_bit_loading(table, bits);
        PhyDmt::pack_bit_loading(bits, packed);
        if (std::memcmp(packed, table, sizeof(packed)) ||
            dmt_raw_bitrate(bits) < 8 * kSampleRateHz / kDmtSymLen) return false;
        uint8_t prof = frame[kMacHeaderBytes + 1 + PhyDmt::kPackedBitloadBytes];
        uint8_t prof_margin = prof & 0x0Fu;
        uint8_t prof_max_mod = (prof >> 4) & 0x07u;
        uint32_t prof_mask = read_u32_le(frame + kMacHeaderBytes + 2 + PhyDmt::kPackedBitloadBytes);
        if (prof_margin > 12 ||
            !(prof_max_mod == 1 || prof_max_mod == 2 || prof_max_mod == 4 || prof_max_mod == 6) ||
            (prof_mask & ~kDefaultToneMask) != 0u ||
            count_data_tones_in_mask(prof_mask) < 8) {
            return false;
        }
        uint8_t voice_byte = frame[kMacHeaderBytes + 6 + PhyDmt::kPackedBitloadBytes];
        uint8_t vc = voice_byte & 0x0Fu;
        uint8_t vp = (voice_byte >> 4) & 0x0Fu;
        if (vc > static_cast<uint8_t>(VoiceCodec::Codec2_450) ||
            vp > static_cast<uint8_t>(VoiceCodecPolicy::Codec2_450)) {
            return false;
        }
    }

    if (!is_master && ftype == MacFrameType::Dial) {
        if (rx_session != session_id_ || link_state_ != LinkState::Dialing) {
            PhyMode detected = phy_mode_;
            reset_to_dialing();
            phy_mode_ = detected;
        }
        session_id_ = rx_session;
        link_state_ = LinkState::Dialing;
    } else if (rx_session != session_id_) {
        return false;
    } else if (is_master && ftype == MacFrameType::DialAck &&
               (link_state_ == LinkState::Idle || link_state_ == LinkState::Dialing)) {
        unanswered_dials_ = 0;
        link_state_ = LinkState::Training;
        train_step_ = 0;
        train_margin_db_ = 0;
        verify_attempts_ = 0;
        std::memset(snr_hist_, 0, sizeof(snr_hist_));
        snr_samples_ = 0;
    } else if (!is_master && ftype == MacFrameType::Train &&
               (link_state_ == LinkState::Dialing || link_state_ == LinkState::Training)) {
        uint8_t step = frame[6];
        if (step >= max_train_steps) return false;
        if (link_state_ == LinkState::Dialing && step != 0) return false;
        // Allow stepping back to kBitloadStep if Master triggers a margin backoff during verification.
        bool backoff_renegotiate = (is_dmt && link_state_ == LinkState::Training &&
                                    step == kBitloadStep && train_step_ >= kBitloadStep);
        if (link_state_ == LinkState::Training && !backoff_renegotiate &&
            step != train_step_ && step != train_step_ + 1) {
            return false;
        }

        if (link_state_ == LinkState::Dialing) {
            std::memset(snr_hist_, 0, sizeof(snr_hist_));
            snr_samples_ = 0;
            train_margin_db_ = 0;
        }
        if (is_dmt && step < kSoundingSteps && (link_state_ == LinkState::Dialing || step > train_step_ || snr_samples_ == 0)) {
            accumulate_sounding(snr_per_tone_db);
        }
        if (is_dmt && step == kBitloadStep) {
            if (snr_samples_ == 0) accumulate_sounding(snr_per_tone_db);
            train_margin_db_ = std::min<uint8_t>(frame[kMacHeaderBytes], kMaxMarginBackoffDb);
            uint8_t prof = frame[kMacHeaderBytes + 1 + PhyDmt::kPackedBitloadBytes];
            peer_snr_margin_db_ = prof & 0x0Fu;
            peer_max_mod_bits_ = (prof >> 4) & 0x07u;
            peer_tone_mask_ = read_u32_le(frame + kMacHeaderBytes + 2 + PhyDmt::kPackedBitloadBytes);
            uint8_t vb = frame[kMacHeaderBytes + 6 + PhyDmt::kPackedBitloadBytes];
            peer_voice_codec_ = static_cast<VoiceCodec>(vb & 0x0Fu);
            peer_voice_policy_ = static_cast<VoiceCodecPolicy>((vb >> 4) & 0x0Fu);
            finalize_rx_bit_loading();
            PhyDmt::unpack_bit_loading(frame + kMacHeaderBytes + 1, tx_bits_);
        }
        train_step_ = step;
        link_state_ = LinkState::Training;
    } else if (is_master && ftype == MacFrameType::TrainAck &&
               link_state_ == LinkState::Training && frame[6] == train_step_) {
        if (!is_dmt) {
            ++train_step_;
            if (train_step_ >= max_train_steps) {
                link_state_ = LinkState::Showtime;
                update_active_voice_codec(now_us, false);
            }
        } else if (train_step_ < kSoundingSteps) {
            accumulate_sounding(snr_per_tone_db);
            ++train_step_;
            if (train_step_ == kBitloadStep) {
                finalize_rx_bit_loading();
            }
        } else if (train_step_ == kBitloadStep) {
            PhyDmt::unpack_bit_loading(frame + kMacHeaderBytes + 1, tx_bits_);
            ++train_step_;
            verify_attempts_ = 0;
        } else {
            verify_attempts_ = 0;
            ++train_step_;
            if (train_step_ >= kTrainingSteps) {
                link_state_ = LinkState::Showtime;
                update_active_voice_codec(now_us, false);
            }
        }
    } else if (is_dmt && !is_master && ftype == MacFrameType::BitSwap &&
               (link_state_ == LinkState::Showtime ||
                (link_state_ == LinkState::Training && train_step_ == kTrainingSteps - 1))) {
        if (frame[6] == static_cast<uint8_t>(bit_swap_seq_ + 1)) {
            link_state_ = LinkState::Showtime;
            uint8_t prof = frame[kMacHeaderBytes + 1 + PhyDmt::kPackedBitloadBytes];
            peer_snr_margin_db_ = prof & 0x0Fu;
            peer_max_mod_bits_ = (prof >> 4) & 0x07u;
            peer_tone_mask_ = read_u32_le(frame + kMacHeaderBytes + 2 + PhyDmt::kPackedBitloadBytes);
            uint8_t vb = frame[kMacHeaderBytes + 6 + PhyDmt::kPackedBitloadBytes];
            peer_voice_codec_ = static_cast<VoiceCodec>(vb & 0x0Fu);
            peer_voice_policy_ = static_cast<VoiceCodecPolicy>((vb >> 4) & 0x0Fu);
            update_active_voice_codec(now_us, false);
            PhyDmt::unpack_bit_loading(frame + kMacHeaderBytes + 1, tx_bits_);
            uint8_t new_rx[kDmtNumTones];
            if (propose_bit_swap_rx(new_rx, showtime_crc_streak_ >= 3)) {
                std::memcpy(rx_bits_, new_rx, kDmtNumTones);
            }
            showtime_rx_since_swap_ = 0;
            showtime_crc_streak_ = 0;
            bit_swap_seq_ = frame[6];
        } else if (frame[6] != bit_swap_seq_ || link_state_ != LinkState::Showtime) {
            return false;
        }
        // Lost ACKs replay the same profile without applying margin twice.
        pending_bitswap_ack_ = true;
    } else if (is_dmt && is_master && ftype == MacFrameType::BitSwapAck &&
               link_state_ == LinkState::Showtime && bit_swap_pending_ && frame[6] == bit_swap_seq_) {
        std::memcpy(rx_bits_, pending_rx_bits_, kDmtNumTones);
        PhyDmt::unpack_bit_loading(frame + kMacHeaderBytes + 1, tx_bits_);
        bit_swap_pending_ = false;
        showtime_rx_since_swap_ = 0;
        showtime_crc_streak_ = 0;
    } else if ((ftype == MacFrameType::Data || ftype == MacFrameType::EthData) && !bit_swap_pending_ &&
               (link_state_ == LinkState::Showtime ||
                (!is_master && link_state_ == LinkState::Training &&
                 train_step_ == (max_train_steps - 1)))) {
        link_state_ = LinkState::Showtime;
        if (!is_master) update_active_voice_codec(now_us, false);
        if (is_dmt && is_master && !(flags & 0x08u) && PhyDmt::is_data_tone(frame[4]) &&
            frame[5] != tx_bits_[frame[4]]) peer_requests_swap_ = true;
        showtime_crc_streak_ = 0;
        if (is_dmt && snr_per_tone_db) {
            for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                float db = std::clamp(snr_per_tone_db[k], 0.0f, 45.0f);
                showtime_snr_ema_[k] += (db - showtime_snr_ema_[k]) * 0.0625f;
            }
            if (showtime_rx_since_swap_ < 65535u) ++showtime_rx_since_swap_;
        }
    } else {
        return false;
    }

    last_rx_valid_us_ = now_us;
    ++rx_frames_total_;

    missed_replies_ = 0;

    // Ping/RTT tracking.
    last_rx_ping_id_ = frame[2];
    uint8_t echoed_ping = frame[3];
    if (echoed_ping == ping_id_ && last_ping_sent_us_ > 0 && now_us >= last_ping_sent_us_) {
        uint64_t rtt_us = now_us - last_ping_sent_us_;
        rtt_ms_ = static_cast<uint16_t>(std::min<uint64_t>(rtt_us / 1000, 9999));
    }

    if (ftype != MacFrameType::Data && ftype != MacFrameType::EthData) return true;

    // --- Showtime EthData Demux ---
    if (ftype == MacFrameType::EthData) {
        if (flags & 0x08u) {
            uint16_t ack_seq = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
            if (!text_queue_.empty()) {
                PendingText& pt = text_queue_.front();
                uint16_t expected_wire_seq = static_cast<uint16_t>((pt.seq & 0x01FFu) |
                                                                   ((static_cast<uint16_t>(pt.frag_idx) & 0x3Fu) << 10));
                if (ack_seq == expected_wire_seq && pt.last_chunk_len > 0) {
                    pt.offset += pt.last_chunk_len;
                    pt.last_chunk_len = 0;
                    ++pt.frag_idx;
                    pt.last_sent_us = 0;
                    pt.retries = 0;
                    if (pt.offset >= pt.len) {
                        uint16_t orig_seq = pt.seq;
                        text_queue_.pop_front();
                        if (on_text_ack) on_text_ack(orig_seq);
                    }
                }
            }
        }
        size_t pos = kMacHeaderBytes;
        if ((flags & 0x10u) && pos + 2 <= len) {
            uint8_t ack_pkt_id = frame[pos++];
            uint8_t ack_frag_idx = frame[pos++];
            if (eth_tx_.active && ack_pkt_id == eth_tx_.pkt_id && ack_frag_idx == eth_tx_.frag_idx &&
                eth_tx_.last_chunk_len > 0) {
                eth_tx_.offset = static_cast<uint16_t>(eth_tx_.offset + eth_tx_.last_chunk_len);
                eth_tx_.last_chunk_len = 0;
                ++eth_tx_.frag_idx;
                eth_tx_.last_sent_us = 0;
                eth_tx_.retries = 0;
                if (eth_tx_.offset >= eth_tx_.len) {
                    eth_tx_.active = false;
                    ++eth_tx_frames_total_;
                    eth_tx_bytes_total_ += eth_tx_.len;
                }
            }
        }
        if ((flags & 0x20u) && pos + 4 <= len) {
            uint8_t pkt_id = frame[pos++];
            uint8_t frag_idx = frame[pos++];
            uint16_t frag_len = static_cast<uint16_t>(frame[pos]) |
                                (static_cast<uint16_t>(frame[pos + 1]) << 8);
            pos += 2;
            if (pos + frag_len <= len) {
                bool more_frags = (flags & 0x40u) != 0;
                has_pending_eth_ack_ = true;
                pending_eth_ack_pkt_id_ = pkt_id;
                pending_eth_ack_frag_idx_ = frag_idx;

                bool dup_completed = has_last_delivered_eth_ &&
                                     pkt_id == last_delivered_eth_pkt_id_ &&
                                     (frag_idx == 0 || !rx_eth_active_);
                if (!dup_completed) {
                    if (frag_idx == 0) {
                        if (!(rx_eth_active_ && rx_eth_pkt_id_ == pkt_id && rx_eth_next_frag_ > 0)) {
                            rx_eth_active_ = true;
                            rx_eth_pkt_id_ = pkt_id;
                            rx_eth_len_ = 0;
                            rx_eth_next_frag_ = 0;
                        }
                    }
                    if (rx_eth_active_ && rx_eth_pkt_id_ == pkt_id && frag_idx == rx_eth_next_frag_) {
                        if (static_cast<size_t>(rx_eth_len_) + frag_len <= kMaxEthFrameBytes) {
                            std::memcpy(rx_eth_buf_ + rx_eth_len_, frame + pos, frag_len);
                            rx_eth_len_ = static_cast<uint16_t>(rx_eth_len_ + frag_len);
                            ++rx_eth_next_frag_;
                            if (!more_frags) {
                                rx_eth_active_ = false;
                                has_last_delivered_eth_ = true;
                                last_delivered_eth_pkt_id_ = pkt_id;
                                ++eth_rx_frames_total_;
                                eth_rx_bytes_total_ += rx_eth_len_;
                                if (on_eth) on_eth(rx_eth_buf_, rx_eth_len_);
                            }
                        } else {
                            rx_eth_active_ = false;
                            rx_eth_len_ = 0;
                            rx_eth_next_frag_ = 0;
                        }
                    }
                }
            }
        }
        return true;
    }

    // --- Showtime Data Demux ---
    if (frame[6] != 0 && st_state_ == SpeedTestState::Running && frame[6] == st_in_flight_seq_) {
        if (now_us <= st_start_us_ + kSpeedTestPhaseUs + 500000ULL) {
            st_bytes_acked_ += st_in_flight_len_;
        }
        st_in_flight_seq_ = 0;
        st_in_flight_len_ = 0;
    }

    if (flags & 0x08u) {
        uint16_t ack_seq = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
        if (!(ack_seq & 0x0200u) && !text_queue_.empty()) {
            PendingText& pt = text_queue_.front();
            uint16_t expected_wire_seq = static_cast<uint16_t>((pt.seq & 0x01FFu) |
                                                               ((static_cast<uint16_t>(pt.frag_idx) & 0x3Fu) << 10));
            if (ack_seq == expected_wire_seq && pt.last_chunk_len > 0) {
                pt.offset += pt.last_chunk_len;
                pt.last_chunk_len = 0;
                ++pt.frag_idx;
                pt.last_sent_us = 0;
                pt.retries = 0;
                if (pt.offset >= pt.len) {
                    uint16_t orig_seq = pt.seq;
                    text_queue_.pop_front();
                    if (on_text_ack) on_text_ack(orig_seq);
                }
            }
        }
    }

    size_t pos = kMacHeaderBytes;

    if (flags & 0x10u) {
        if (is_css && pos + 2 <= len &&
            frame[pos] == static_cast<uint8_t>(VoiceCodec::Codec2_450)) {
            uint8_t codec_mode = frame[pos++];
            uint8_t vseq = frame[pos++];
            if (pos + kCodec2_450PackedBytes <= len) {
                ++voice_rx_frames_total_;
                if (on_voice) on_voice(codec_mode, vseq, frame + pos, kCodec2_450PackedBytes);
                pos += kCodec2_450PackedBytes;
            }
        } else if (pos + 3 <= len) {
            uint8_t codec_mode = frame[pos++];
            uint8_t vseq = frame[pos++];
            uint8_t vlen = frame[pos++];
            if (pos + vlen <= len) {
                ++voice_rx_frames_total_;
                if (on_voice) on_voice(codec_mode, vseq, frame + pos, vlen);
                pos += vlen;
            }
        }
    }

    if ((flags & 0x20u) && pos + 3 <= len) {
        uint16_t wire_seq = static_cast<uint16_t>(frame[pos]) | (static_cast<uint16_t>(frame[pos + 1]) << 8);
        pos += 2;
        uint8_t tlen = frame[pos++];
        if (pos + tlen <= len) {
            bool more_frags = (flags & 0x40u) != 0;
            uint16_t msg_seq = wire_seq & 0x03FFu;
            uint8_t frag_idx = static_cast<uint8_t>((wire_seq >> 10) & 0x3Fu);

            if (!(msg_seq & 0x0200u)) {
                const bool completed = msg_seq == last_rx_text_seq_ && rx_text_len_ == 0;
                const bool duplicate = msg_seq == rx_text_seq_ && frag_idx < rx_text_next_frag_;
                if (!completed && !duplicate) {
                    if (frag_idx == 0) {
                        rx_text_seq_ = msg_seq;
                        rx_text_next_frag_ = 0;
                        rx_text_len_ = 0;
                    }
                    if (msg_seq != rx_text_seq_ || frag_idx != rx_text_next_frag_ ||
                        rx_text_len_ + tlen + more_frags > kMaxTextPayload) {
                        return true;
                    }
                    std::memcpy(rx_text_buf_ + rx_text_len_, frame + pos, tlen);
                    rx_text_len_ += tlen;
                    ++rx_text_next_frag_;
                    if (!more_frags) {
                        last_rx_text_seq_ = msg_seq;
                        if (on_text) on_text(msg_seq, rx_text_buf_, rx_text_len_);
                        rx_text_len_ = 0;
                        rx_text_next_frag_ = 0;
                    }
                }
            }
            has_pending_text_ack_ = true;
            pending_text_ack_seq_ = wire_seq;
            pos += tlen;
        }
    }

    if ((flags & 0x80u) && pos + 3 <= len) {
        uint8_t rx_st_seq = frame[pos++];
        size_t rx_st_len = static_cast<size_t>(frame[pos]) |
                           (static_cast<size_t>(frame[pos + 1]) << 8);
        pos += 2;
        if (rx_st_len == 0) {
            peer_requests_st_rx_ = true;
        } else if (pos + rx_st_len <= len) {
            pending_st_ack_seq_ = rx_st_seq;
            if (st_state_ == SpeedTestState::Running &&
                now_us >= st_start_us_ + kSpeedTestPhaseUs &&
                now_us <= st_start_us_ + kSpeedTestDurationUs &&
                rx_st_seq != st_last_rx_seq_) {
                st_last_rx_seq_ = rx_st_seq;
                st_rx_bytes_ += static_cast<uint32_t>(rx_st_len);
            }
            pos += rx_st_len;
        }
    }
    return true;
}

void MacTdd::on_reply_timeout() {
    if (link_state_ == LinkState::Showtime && missed_replies_ < 3) ++missed_replies_;
}

void MacTdd::on_rx_failure(uint64_t now_us) {
    ++crc_errors_total_;
    if (link_state_ == LinkState::Showtime && showtime_crc_streak_ < 255u) {
        ++showtime_crc_streak_;
    }
    check_timeout(now_us);
}

} // namespace spldsl

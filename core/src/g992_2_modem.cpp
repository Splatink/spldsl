#include "spldsl/g992_2_modem.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
namespace spldsl::g992 {

namespace {

// Initialization state durations (in DMT symbols @ 4058.8235 sym/s; 100 syms ~= 24.6 ms).
// Sized to be fast enough for responsive bench sync & simulation while honoring ITU-T G.992.2 structure.
constexpr uint32_t kQuiet2Syms   = 32;   // ~8 ms quiet settle
constexpr uint32_t kPilot1Syms   = 64;   // ~16 ms C-PILOT1
constexpr uint32_t kReverb1Syms  = 128;  // ~32 ms REVERB1 (trains FDEC + initial FEQ)
constexpr uint32_t kSegueSyms    = 10;   // Exact ITU-T G.992.2: 10 symbols of 180-deg inverted REVERB
constexpr uint32_t kMedleySyms   = 512;  // Exact ITU-T G.992.2: 512 symbols (~126 ms) wideband PRBS SNR estimation
constexpr uint32_t kMaxInitSyms  = 4096; // Timeout (~1.0 s per state)

// SNR thresholds (dB) for ITU-T G.992.2 QAM bit-loading (2..8 bits) before adding target margin.
// Derived from QAM gap (~9.8 dB at 1e-7 BER, minus ~3 dB RS coding gain -> ~7 dB gap).
uint8_t snr_to_bits(float snr_db, uint8_t target_margin_db, uint8_t max_bits) {
    float eff = snr_db - static_cast<float>(target_margin_db);
    // Approximate SNR required for b-bit QAM with RS FEC:
    // b=2 (4-QAM): 8 dB, b=3: 11 dB, b=4 (16-QAM): 14.5 dB, b=5: 17.5 dB,
    // b=6 (64-QAM): 20.5 dB, b=7: 23.5 dB, b=8 (256-QAM): 26.5 dB.
    static constexpr float kThresh[9] = {
        0.0f, 0.0f, 8.0f, 11.0f, 14.5f, 17.5f, 20.5f, 23.5f, 26.5f
    };
    uint8_t best = 0;
    uint8_t cap = std::min<uint8_t>(max_bits, kMaxToneBits);
    for (uint8_t b = kMinToneBits; b <= cap; ++b) {
        if (eff >= kThresh[b]) best = b;
    }
    return best;
}

} // namespace

const char* init_state_name(InitState s) {
    switch (s) {
        case InitState::Offline:        return "Offline";
        case InitState::G994_Handshake: return "G.994.1 Handshake";
        case InitState::Quiet2:         return "QUIET2";
        case InitState::Pilot1:         return "C-PILOT1";
        case InitState::Reverb1:        return "REVERB1";
        case InitState::Segue1:         return "SEGUE1";
        case InitState::Rates1:         return "RATES1";
        case InitState::Msg1:           return "MSG1";
        case InitState::Medley:         return "MEDLEY";
        case InitState::Segue2:         return "SEGUE2";
        case InitState::Rates2:         return "RATES2";
        case InitState::Msg2:           return "MSG2";
        case InitState::BitsAndGains:   return "B&G";
        case InitState::Segue3:         return "SEGUE3";
        case InitState::Showtime:       return "Showtime";
        default:                        return "Unknown";
    }
}

void G992Modem::init(const G992Config& cfg, HostRxCallback rx_cb, void* rx_user) {
    cfg_ = cfg;
    rx_cb_ = rx_cb;
    rx_user_ = rx_user;
    build_reverb_patterns();
    reset();
}

void G992Modem::set_config(const G992Config& cfg) {
    bool role_changed = cfg.medley_cache != cfg_.medley_cache ||
                        cfg.medley_capacity != cfg_.medley_capacity ||
                        (cfg.rx_414k != cfg_.rx_414k) || (cfg.is_atu_c != cfg_.is_atu_c) ||
                        (cfg.admin_up != cfg_.admin_up);
    // The target SNR margin, bits-per-tone cap and RS parity are only signalled and applied
    // during G.992.2 initialization (MSG1 / RATES / B&G), so a change takes effect on the
    // next retrain. Reset immediately instead of silently keeping the old profile until
    // some unrelated event retrains the line; the CLI announces the retrain.
    bool profile_changed = (cfg.target_snr_margin_db != cfg_.target_snr_margin_db) ||
                           (cfg.max_bits_per_tone != cfg_.max_bits_per_tone) ||
                           (cfg.rs_parity_bytes != cfg_.rs_parity_bytes);
    cfg_ = cfg;
    if (role_changed || profile_changed) {
        build_reverb_patterns();
        reset();
    }
}

void G992Modem::build_reverb_patterns() {
    std::memset(reverb_tx_, 0, sizeof(reverb_tx_));
    std::memset(reverb_rx_, 0, sizeof(reverb_rx_));

    // ITU-T G.992.2 Section 10.2: REVERB assigns 4-QAM points from the 9-bit PRBS (x^9 + x^4 + 1)
    // to every tone index 0..N/2-1, keeping only active band tones non-zero.
    InitPrbs9 training;
    for (auto& point : medley_pattern_) point = training.next_4qam();

    InitPrbs9 prbs_ds;
    prbs_ds.reset();
    ComplexF ds_pat[kDsNumTones] = {};
    for (size_t k = 0; k < kDsNumTones; ++k) {
        ComplexF pt = prbs_ds.next_4qam();
        if (k >= kDsFirstTone && k <= kDsLastTone) ds_pat[k] = pt;
    }

    InitPrbs9 prbs_us;
    prbs_us.reset();
    ComplexF us_pat[kUsNumTones] = {};
    for (size_t k = 0; k < kUsNumTones; ++k) {
        ComplexF pt = prbs_us.next_4qam();
        if (k >= kUsFirstTone && k <= kUsLastTone) us_pat[k] = pt;
    }

    if (cfg_.is_atu_c) {
        std::memcpy(reverb_tx_, ds_pat, sizeof(ds_pat));
        std::memcpy(reverb_rx_, us_pat, sizeof(us_pat));
    } else {
        std::memcpy(reverb_tx_, us_pat, sizeof(us_pat));
        std::memcpy(reverb_rx_, ds_pat, sizeof(ds_pat));
    }
    // Build one period at the receiver sample rate, outside the real-time loop.
    if (cfg_.rx_414k) {
        for (size_t k = 0; k < kRx414NumTones; ++k) {
            float angle = 6.283185307f * k / kRx414FftN;
            sample_phase_[k] = {std::cos(angle), std::sin(angle)};
        }
        ComplexF active[kDsNumTones] = {};
        for (size_t k = cfg_.is_atu_c ? kRx414DsFirstTone : kUsFirstTone; k <= (cfg_.is_atu_c ? kRx414DsLastTone : kRx414UsLastTone); ++k)
            active[k] = reverb_tx_[k];
        if (cfg_.is_atu_c)
            real_ifft_256(active, reverb_wave_ + kDsCp, 112000.0f);
        else
            real_ifft_64(active, reverb_wave_ + kUsCp, 28000.0f);
        size_t body = cfg_.is_atu_c ? kDsFftN : kUsFftN;
        size_t cp = cfg_.is_atu_c ? kDsCp : kUsCp;
        std::memcpy(reverb_wave_, reverb_wave_ + body, cp * sizeof(int16_t));
        const size_t first = cfg_.is_atu_c ? kRx414DsFirstTone : kUsFirstTone;
        const size_t last = cfg_.is_atu_c ? kRx414DsLastTone : kRx414UsLastTone;
        cached_medley_ = cfg_.medley_cache && cfg_.medley_capacity >= 511 * body;
        if (cached_medley_) {
            // Cache only the IFFT bodies. Copy the cyclic prefix at transmission.
            for (size_t i = 0; i < 511; ++i) {
                for (size_t k = first; k <= last; ++k)
                    active[k] = medley_pattern_[(i * tx_num_tones() + k) % 511];
                auto* wave = cfg_.medley_cache + i * body;
                if (cfg_.is_atu_c) real_ifft_256(active, wave, 112000.0f);
                else real_ifft_64(active, wave, 28000.0f);
            }
        }
        std::memset(pilot_wave_, 0, sizeof(pilot_wave_));
        if (cfg_.is_atu_c) {
            std::memset(active, 0, sizeof(active));
            active[kDsPilotTone] = {1, 0};
            real_ifft_256(active, pilot_wave_ + kDsCp, 112000.0f);
            std::memcpy(pilot_wave_, pilot_wave_ + body, cp * sizeof(int16_t));
        }
        for (size_t n = 0; n < kRx414FftN; ++n) {
            double sample = 0;
            for (size_t k = cfg_.is_atu_c ? kUsFirstTone : kRx414DsFirstTone; k <= (cfg_.is_atu_c ? kRx414UsLastTone : kRx414DsLastTone); ++k) {
                double phase = 6.283185307179586 * n * k / kRx414FftN;
                sample += reverb_rx_[k].re * std::cos(phase) - reverb_rx_[k].im * std::sin(phase);
            }
            reverb_reference_[n] = static_cast<int16_t>(sample * 128);
        }
    }
}

void G992Modem::reset() {
    handshake_silent_ = true;
    g994_mod_.init(cfg_.is_atu_c);
    g994_demod_.init(cfg_.is_atu_c);
    g994_session_.init(cfg_.is_atu_c);

    std::memset(last_tx_276k_, 0, sizeof(last_tx_276k_));
    std::memset(last_tx_full_, 0, sizeof(last_tx_full_));
    std::memset(fir_hist_, 0, sizeof(fir_hist_));
    std::memset(rx_hist_, 0, sizeof(rx_hist_));
    std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
    rx_sym_offset_ = rx_sym_len();
    medley_slip_one_ = false;
    std::memset(feq_, 0, sizeof(feq_));
    std::memset(feq_showtime_, 0, sizeof(feq_showtime_));
    std::memset(h_est_, 0, sizeof(h_est_));
    std::memset(medley_h_acc_, 0, sizeof(medley_h_acc_));
    std::memset(snr_acc_sig_, 0, sizeof(snr_acc_sig_));
    std::memset(snr_acc_err_, 0, sizeof(snr_acc_err_));
    std::memset(snr_db_tone_, 0, sizeof(snr_db_tone_));
    std::memset(bits_tx_, 0, sizeof(bits_tx_));
    std::memset(bits_rx_, 0, sizeof(bits_rx_));
    for (size_t k = 0; k < kDsNumTones; ++k) {
        gain_tx_[k] = kNominalGainQ11;
        gain_rx_[k] = kNominalGainQ11;
    }
    tdec_.reset();
    tx_scram_.reset();
    rx_scram_.reset();
    atm_tx_scram_.reset();
    atm_rx_delin_.reset();
    tx_atm_pos_ = kAtmCellBytes;
    user_tx_head_ = 0;
    user_tx_tail_ = 0;
    user_tx_count_ = 0;
    tx_bytes_per_sym_ = 0;
    rx_bytes_per_sym_ = 0;
    rs_r_ = cfg_.rs_parity_bytes;
    sf_sym_tx_ = 0;
    sf_sym_rx_ = 0;
    tx_crc8_ = 0;
    rx_crc8_ = 0;
    sf_tx_total_ = 0;
    sf_rx_total_ = 0;
    unsynced_frames_ = 0;
    crc8_errors_ = 0;
    rs_corrected_ = 0;
    rs_uncorr_ = 0;
    los_syms_ = 0;
    avg_snr_db_ = 0.0f;
    avg_atten_db_ = 0.0f;
    // A bandwidth test in progress dies with the line. Report the loss once the link is
    // back up (tick() has the clock); queued user cells are gone with the reset.
    if (speedtest_state_ == SpeedTestState::Running) {
        speedtest_state_ = SpeedTestState::LinkLost;
        speedtest_link_lost_ = true;
    }
    speedtest_tx_bytes_ = 0;
    speedtest_rx_bytes_ = 0;
    speedtest_peer_start_ = false;
    speedtest_peer_stop_ = false;
    speedtest_end_us_ = 0;
    // Keep reliable text across a retrain: requeue the in-flight message so it
    // retransmits with fresh retry bounds once Showtime is restored. Delivery
    // is at-least-once: a peer that already delivered the message but lost the ACK will
    // deliver it again after its own retrain clears the reassembly state.
    arq_clear_inflight(/*requeue=*/true);
    // Receiver reassembly state does not survive the restart either.
    rx_text_len_ = 0;
    rx_text_next_frag_ = 0;
    rx_text_seq_ = 0xFFFF;
    last_rx_text_seq_ = 0xFFFF;

    drift_per_symbol_ = timing_error_ = 0;
    best_reverb_corr_ = 0;
    diag_cp_offset = 0;
    rx_feq_valid_ = false;
    rx_bits_ready_ = false;
    tx_bits_ready_ = false;

    InitState start = cfg_.admin_up ? InitState::G994_Handshake : InitState::Offline;
    enter_tx_state(start);
    enter_rx_state(start);
    update_overall_state();
}

void G992Modem::retrain() {
    reset();
}

void G992Modem::update_overall_state() {
    if (tx_state_ == InitState::Showtime && rx_state_ == InitState::Showtime) {
        state_ = InitState::Showtime;
    } else if (tx_state_ == InitState::Offline || rx_state_ == InitState::Offline) {
        state_ = InitState::Offline;
    } else if (tx_state_ == InitState::G994_Handshake) {
        state_ = InitState::G994_Handshake;
    } else {
        state_ = (static_cast<uint8_t>(tx_state_) <= static_cast<uint8_t>(rx_state_)) ? tx_state_ : rx_state_;
    }
}

void G992Modem::enter_tx_state(InitState next) {
    tx_state_ = next;
    tx_syms_ = 0;
    init_tx_len_ = 0;
    init_tx_pos_ = 0;

    if (next == InitState::G994_Handshake) {
        g994_mod_.reset();
        g994_demod_.reset();
        g994_session_.reset();
    } else if (next == InitState::Medley) {
        medley_tx_pos_ = 0;
        medley_sym_idx_tx_ = 0;
    } else if (next == InitState::Rates1) {
        uint8_t buf[64] = {};
        size_t nbits = 0;
        build_rates1_msg(buf, nbits);
        load_init_msg_bits(buf, nbits);
    } else if (next == InitState::Msg1) {
        uint8_t buf[16] = {};
        size_t nbits = 0;
        build_msg1(buf, nbits);
        load_init_msg_bits(buf, nbits);
    } else if (next == InitState::Rates2) {
        uint8_t buf[16] = {};
        size_t nbits = 0;
        build_rates2_msg(buf, nbits);
        load_init_msg_bits(buf, nbits);
    } else if (next == InitState::Msg2) {
        uint8_t buf[16] = {};
        size_t nbits = 0;
        build_msg2(buf, nbits);
        load_init_msg_bits(buf, nbits);
    } else if (next == InitState::BitsAndGains) {
        uint8_t buf[256] = {};
        size_t nbits = 0;
        build_bg_msg(buf, nbits);
        load_init_msg_bits(buf, nbits);
    } else if (next == InitState::Showtime) {
        sf_sym_tx_ = 0;
        tx_scram_.reset();
        atm_tx_scram_.reset();
        tx_atm_pos_ = kAtmCellBytes;
        tx_crc8_ = 0;
        size_t tx_bits = 0;
        for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
            if (k == tx_pilot_tone()) continue;
            tx_bits += bits_tx_[k];
        }
        tx_bytes_per_sym_ = tx_bits / 8;
    }
    update_overall_state();
}

void G992Modem::enter_rx_state(InitState next) {
    rx_state_ = next;
    rx_syms_ = 0;
    segue_detect_count_ = 0;
    pilot_detect_count_ = 0;
    init_rx_len_ = 0;

    if (next == InitState::Medley) {
        medley_rx_pos_ = 0;
        medley_syms_rx_ = 0;
        std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
        if (!cfg_.rx_414k) rx_sym_offset_ = rx_sym_len();
        medley_slip_one_ = false;
        std::memset(medley_h_acc_, 0, sizeof(medley_h_acc_));
        std::memset(snr_acc_sig_, 0, sizeof(snr_acc_sig_));
        std::memset(snr_acc_err_, 0, sizeof(snr_acc_err_));
    } else if (next == InitState::Showtime) {
        sf_sym_rx_ = 0;
        rx_scram_.reset();
        atm_rx_delin_.reset();
        rx_crc8_ = 0;
        los_syms_ = 0;
        size_t rx_bits = 0;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            rx_bits += bits_rx_[k];
        }
        rx_bytes_per_sym_ = rx_bits / 8;
    }
    update_overall_state();
}

void G992Modem::load_init_msg_bits(const uint8_t* bytes, size_t num_bits) {
    init_tx_len_ = std::min(num_bits, kMaxInitMsgBits);
    init_tx_pos_ = 0;
    for (size_t i = 0; i < init_tx_len_; ++i) {
        init_tx_bits_[i] = static_cast<uint8_t>((bytes[i / 8] >> (i % 8)) & 1u);
    }
}

void G992Modem::build_rates1_msg(uint8_t* out, size_t& out_bits) const {
    // 4 rate options (8 bytes total = 64 bits: [RS_R, max_bits] x 4).
    out[0] = cfg_.rs_parity_bytes; out[1] = cfg_.max_bits_per_tone;
    out[2] = cfg_.rs_parity_bytes; out[3] = 4;
    out[4] = 2;                    out[5] = 2;
    out[6] = 0;                    out[7] = 2;
    out_bits = 64;
}

void G992Modem::build_msg1(uint8_t* out, size_t& out_bits) const {
    // ITU-T G.992.2 48-bit C-MSG1 / R-MSG1 (6 bytes).
    out[0] = 0x22; // G.992.2 identifier
    out[1] = cfg_.target_snr_margin_db;
    out[2] = cfg_.rs_parity_bytes;
    out[3] = cfg_.max_bits_per_tone;
    out[4] = 0;
    out[5] = crc8_g992(out, 5);
    out_bits = 48;
}

void G992Modem::build_rates2_msg(uint8_t* out, size_t& out_bits) const {
    // Selected rate option index (8 bits).
    out[0] = 0x01; // Option 1
    out_bits = 8;
}

void G992Modem::build_msg2(uint8_t* out, size_t& out_bits) const {
    // ITU-T G.992.2 48-bit C-MSG2 / R-MSG2 (6 bytes).
    out[0] = 0x22;
    out[1] = rs_r_;
    out[2] = static_cast<uint8_t>(rx_first_tone());
    out[3] = static_cast<uint8_t>(rx_last_tone());
    out[4] = 0x01;
    out[5] = crc8_g992(out, 5);
    out_bits = 48;
}

void G992Modem::build_bg_msg(uint8_t* out, size_t& out_bits) const {
    // SPLDSL compact table. Send 128 four-bit allocations with nominal
    // gains in both directions. This differs from standard bits and gains.
    std::memset(out, 0, 64);
    for (size_t k = 0; k < kDsNumTones; ++k) {
        uint8_t b = (k < rx_num_tones()) ? (bits_rx_[k] & 0x0Fu) : 0u;
        if ((k & 1u) == 0) out[k / 2] = b;
        else out[k / 2] |= static_cast<uint8_t>(b << 4);
    }
    out_bits = 512;
}

void G992Modem::parse_bg_msg(const uint8_t* bits, size_t num_bits) {
    std::memset(bits_tx_, 0, sizeof(bits_tx_));
    if (num_bits < 512) return;
    // A nonzero allocation in the reserved low band indicates a bad table.
    for (size_t i = 0; i < 4 * kUsFirstTone; ++i)
        if (bits[i]) return;
    size_t n_tones = tx_num_tones();
    for (size_t k = 0; k < n_tones; ++k) {
        uint8_t b = 0;
        for (int j = 0; j < 4; ++j) {
            b |= static_cast<uint8_t>((bits[k * 4 + j] & 1u) << j);
        }
        if (k < tx_first_tone() || k > tx_last_tone() || k == tx_pilot_tone()) {
            b = 0;
        } else if (b < kMinToneBits) {
            b = 0;
        } else if (b > kMaxToneBits) {
            b = kMaxToneBits;
        }
        bits_tx_[k] = b;
        gain_tx_[k] = kNominalGainQ11;
    }
}

void G992Modem::compute_rx_bit_loading() {
    std::memset(bits_rx_, 0, sizeof(bits_rx_));
    float snr_sum = 0.0f;
    size_t snr_cnt = 0;
    float h_mag_sum = 0.0f;

    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
        if (k == rx_pilot_tone()) {
            bits_rx_[k] = 0;
            continue;
        }
        float sig = snr_acc_sig_[k];
        float err = std::max(snr_acc_err_[k], 1e-6f);
        float snr_lin = sig / err;
        float snr_db = 10.0f * std::log10(std::max(snr_lin, 1e-3f));
        if (snr_db < 0.0f) snr_db = 0.0f;
        if (snr_db > 60.0f) snr_db = 60.0f;
        snr_db_tone_[k] = snr_db;

        uint8_t b = snr_to_bits(snr_db, cfg_.target_snr_margin_db, cfg_.max_bits_per_tone);
        bits_rx_[k] = b;
        gain_rx_[k] = kNominalGainQ11;

        snr_sum += snr_db;
        ++snr_cnt;
        h_mag_sum += std::sqrt(h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im);
    }

    // Ensure total bits per symbol is at least (rs_r_ + 2) bytes so RS FEC always has room.
    size_t total_bits = 0;
    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) total_bits += bits_rx_[k];
    if (total_bits < static_cast<size_t>(rs_r_ + 2) * 8u) {
        // Fallback: load 2 bits (4-QAM) on best tones if line is marginal.
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            if (bits_rx_[k] < 2 && snr_db_tone_[k] >= 6.0f) {
                bits_rx_[k] = 2;
            }
        }
    }

    avg_snr_db_ = (snr_cnt > 0) ? (snr_sum / static_cast<float>(snr_cnt)) : 0.0f;
    float mean_h = (snr_cnt > 0) ? (h_mag_sum / static_cast<float>(snr_cnt)) : 0.0f;
    // Nominal transmitted tone magnitude in FFT units ~ 2000; estimate path attenuation in dB.
    avg_atten_db_ = (mean_h > 1.0f) ? std::max(0.0f, 20.0f * std::log10(2000.0f / mean_h)) : 60.0f;
}

size_t G992Modem::step_g994_block(const int16_t* rx_samples, size_t rx_count,
                                 int16_t* out_tx_q15, size_t max_tx) {
    if (state_ != InitState::G994_Handshake) {
        size_t n = std::min(g994_mod_.samples_per_block(), max_tx);
        std::memset(out_tx_q15, 0, n * sizeof(int16_t));
        return n;
    }

    if (!rx_samples || rx_count != g994::kRxBlock || !out_tx_q15 ||
        max_tx < g994_mod_.samples_per_block()) return 0;
    g994::DpskDemodulator::BaudResult result{};
    bool flip = false;
    if (g994_demod_.process_block(rx_samples, rx_count, result))
        g994_session_.step_baud(result, handshake_silent_, flip);
    size_t written = g994_mod_.synthesize_block(handshake_silent_, flip, out_tx_q15, max_tx);

    if (g994_session_.is_complete()) {
        // G.994.1 Handshake succeeded! Transition immediately to G.992.2 Initialization!
        enter_tx_state(InitState::Quiet2);
        enter_rx_state(InitState::Quiet2);
    }
    return written;
}

void SPLDSL_RAM_FUNC(G992Modem::synthesize_dmt_tx)(const ComplexF* tones, bool with_cp, int16_t* out_tx) {
    if (cfg_.is_atu_c) {
        int16_t body[kDsFftN];
        real_ifft_256(tones, body, cfg_.rx_414k && g994_session_.peer_is_spldsl() ? 112000.0f : 60000.0f);
        (void)with_cp;
        std::memcpy(out_tx, body + (kDsFftN - kDsCp), kDsCp * sizeof(int16_t));
        std::memcpy(out_tx + kDsCp, body, kDsFftN * sizeof(int16_t));
        // Save decimated 276 kHz copy of local TX for time-domain echo cancellation.
        for (size_t i = 0; i < kUsSymLen; ++i) {
            last_tx_276k_[i] = out_tx[i * 4];
        }
    } else {
        int16_t body[kUsFftN];
        real_ifft_64(tones, body, 28000.0f);
        std::memcpy(out_tx, body + (kUsFftN - kUsCp), kUsCp * sizeof(int16_t));
        std::memcpy(out_tx + kUsCp, body, kUsFftN * sizeof(int16_t));
        std::memcpy(last_tx_276k_, out_tx, kUsSymLen * sizeof(int16_t));
        for (size_t i = 0; i < kDsSymLen; ++i) {
            last_tx_full_[i] = out_tx[i / 4];
        }
    }
}

void SPLDSL_RAM_FUNC(G992Modem::analyze_dmt_rx)(const int16_t* rx_samples, size_t rx_count,
                               bool /*with_cp*/, ComplexF* out_tones) {
    std::memset(out_tones, 0, kDsNumTones * sizeof(ComplexF));

    // Apply time-domain echo cancellation directly on the incoming ADC samples!
    int16_t cleaned[kDsSymLen] = {};
    size_t n_copy = std::min(rx_count, kDsSymLen);
    // Remove per-symbol DC bias (32-bit fast sum).
    int32_t dc_sum = 0;
    for (size_t i = 0; i < n_copy; ++i) dc_sum += rx_samples[i];
    int32_t dc = (n_copy == 68) ? ((dc_sum * 482) >> 15) :
                 (n_copy == 102) ? ((dc_sum * 321) >> 15) :
                 ((n_copy > 0) ? (dc_sum / static_cast<int32_t>(n_copy)) : 0);
    for (size_t i = 0; i < n_copy; ++i) {
        int32_t v = static_cast<int32_t>(rx_samples[i]) - dc;
        if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
        cleaned[i] = static_cast<int16_t>(v);
    }

    if (cfg_.echo_cancel_enabled && !cfg_.rx_414k) {
        // Train echo canceller cleanly during dedicated half-duplex Pilot1 windows:
        // - ATU-C trains during Pilot1 symbols 0..31 (while ATU-R is silent).
        // - ATU-R trains during Pilot1 symbols 32..63 (while ATU-C sends only Tone 64 pilot).
        // Freeze weights afterwards for zero LMS misadjustment in Reverb1/Medley/Showtime!
        bool adapt = false;
        if (tx_state_ == InitState::Pilot1) {
            adapt = cfg_.is_atu_c ? (tx_syms_ < kPilot1Syms / 2) : (tx_syms_ >= kPilot1Syms / 2);
        }
        if (n_copy >= kDsSymLen && !cfg_.is_atu_c) {
            tdec_.process(last_tx_full_, cleaned, kDsSymLen, adapt, 0.25f);
        } else if (n_copy >= kUsSymLen) {
            tdec_.process(last_tx_276k_, cleaned, kUsSymLen, adapt, 0.25f);
        }
    }

    // Capture scope snapshot from echo-cancelled RX waveform.
    size_t scope_n = std::min(n_copy, kScopeSamples);
    for (size_t i = 0; i < scope_n; ++i) {
        int32_t v = cleaned[i] >> 7;
        if (v > 127) v = 127; else if (v < -128) v = -128;
        last_scope_[i] = static_cast<int8_t>(v);
    }

    if (n_copy >= kDsSymLen && !cfg_.is_atu_c && !cfg_.rx_414k) {
        // Full-rate 1.104 MHz downstream receiver (256-pt FFT, bins 0..127).
        real_fft_256(cleaned + kDsCp, out_tones);
    } else if (cfg_.rx_414k && n_copy >= kRx414SymLen) {
        // Filter continuously before selecting the remote FFT window. The
        // complementary 11-tap filters have a five-sample group delay.
        int16_t ext[10 + kRx414SymLen];
        std::memcpy(ext, fir_hist_, 10 * sizeof(int16_t));
        std::memcpy(ext + 10, cleaned, kRx414SymLen * sizeof(int16_t));
        std::memcpy(fir_hist_, cleaned + (kRx414SymLen - 10), 10 * sizeof(int16_t));

        int16_t band[kRx414SymLen];
        if (cfg_.is_atu_c) {
            for (size_t i = 0; i < kRx414SymLen; ++i) {
                const int16_t* p = ext + i + 5;
                int32_t acc = 21845 * p[0]
                            +  8169 * (p[-1] + p[1])
                            -  2959 * (p[-2] + p[2])
                            +   374 * (p[-4] + p[4])
                            -   144 * (p[-5] + p[5]);
                int32_t v = acc >> 15;
                if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
                band[i] = static_cast<int16_t>(v);
            }
        } else {
            for (size_t i = 0; i < kRx414SymLen; ++i) {
                const int16_t* p = ext + i + 5;
                int32_t acc = 10923 * p[0]
                            -  8169 * (p[-1] + p[1])
                            +  2959 * (p[-2] + p[2])
                            -   374 * (p[-4] + p[4])
                            +   144 * (p[-5] + p[5]);
                int32_t v = acc >> 15;
                if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
                band[i] = static_cast<int16_t>(v);
            }
        }

        std::memmove(rx_hist_, rx_hist_ + kRx414SymLen, kRx414SymLen * sizeof(int16_t));
        std::memcpy(rx_hist_ + kRx414SymLen, band, kRx414SymLen * sizeof(int16_t));
        // Keep filter history continuous even when the state only needs time samples.
        if (rx_state_ == InitState::Quiet2 || rx_state_ == InitState::Pilot1 ||
            rx_state_ == InitState::Segue1 || rx_state_ == InitState::Segue2 ||
            rx_state_ == InitState::Segue3 ||
            (rx_state_ == InitState::Reverb1 && g994_session_.peer_is_spldsl() && rx_syms_ < 67) ||
            (rx_state_ == InitState::Medley && medley_syms_rx_ < 128)) return;
        real_fft_96(rx_hist_ + rx_sym_offset_ + kRx414Cp, out_tones, rx_first_tone(), rx_last_tone());
    } else if (n_copy >= kUsSymLen) {
        // Shift echo-cancelled 276 kHz samples into 2-symbol sliding window `rx_hist_[0..135]`.
        std::memmove(rx_hist_, rx_hist_ + kUsSymLen, kUsSymLen * sizeof(int16_t));
        std::memcpy(rx_hist_ + kUsSymLen, cleaned, kUsSymLen * sizeof(int16_t));

        // 276 kHz receiver (64-pt FFT, bins 0..31) starting at CP-aligned `rx_sym_offset_`.
        ComplexF bins[kUsNumTones] = {};
        real_fft_64(rx_hist_ + rx_sym_offset_ + kUsCp, bins);

        if (cfg_.is_atu_c) std::memcpy(out_tones, bins, sizeof(bins));
    }

    // Lightweight integer spectrum update (zero sqrt/log10 in real-time 246 us DMT loop!).
    if ((rx_syms_ & 0x1Fu) == 0) {
        size_t f0 = rx_first_tone();
        for (size_t i = 0; i < kSpectrumBins; ++i) {
            size_t k = f0 + i;
            int32_t mag = (k < kDsNumTones)
                              ? (static_cast<int32_t>(std::fabs(out_tones[k].re)) +
                                 static_cast<int32_t>(std::fabs(out_tones[k].im)))
                              : 0;
            int32_t val = mag >> 6;
            if (val > 255) val = 255;
            last_spectrum_[i] = static_cast<uint8_t>(val);
        }
    }
}

size_t SPLDSL_RAM_FUNC(G992Modem::step_dmt_symbol)(const int16_t* rx_samples, size_t rx_count,
                                  int16_t* out_tx_q15, size_t max_tx) {
    const size_t sym_len = cfg_.is_atu_c ? kDsSymLen : kUsSymLen;
    if (!out_tx_q15 || max_tx < sym_len || (!rx_samples && rx_count)) return 0;
    if (cfg_.rx_414k && rx_count != kRx414SymLen) return 0;

    if (state_ == InitState::Offline || state_ == InitState::G994_Handshake) {
        std::memset(out_tx_q15, 0, sym_len * sizeof(int16_t));
        return sym_len;
    }

    // A one-sample FFT displacement rotates tone k by 2*pi*k/N. Apply the
    // reciprocal rotation to the equalizer when following the remote clock.
    if (cfg_.rx_414k && drift_per_symbol_ != 0) {
        timing_error_ += drift_per_symbol_;
        if (std::fabs(timing_error_) >= 0.5f) {
            int shift = timing_error_ > 0 ? -1 : 1;
            if ((shift < 0 && rx_sym_offset_ == 0) || (shift > 0 && rx_sym_offset_ == kRx414SymLen)) {
                retrain();
                std::memset(out_tx_q15, 0, sym_len * sizeof(int16_t));
                return sym_len;
            }
            rx_sym_offset_ += shift;
            timing_error_ += shift;
            for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                float c = sample_phase_[k].re, s = shift * sample_phase_[k].im;
                auto h = h_est_[k], f = feq_showtime_[k];
                h_est_[k] = {c*h.re - s*h.im, s*h.re + c*h.im};
                feq_[k] = feq_showtime_[k] = {c*f.re + s*f.im, c*f.im - s*f.re};
            }
        }
    }

    // 1. Analyze incoming RX DMT symbol.
    ComplexF rx_tones[kDsNumTones] = {};
    analyze_dmt_rx(rx_samples, rx_count, true, rx_tones);

    // Helper: detect 180-degree phase-inverted REVERB (SEGUE) using current FEQ.
    auto check_segue_detected = [&]() -> bool {
        if (!rx_feq_valid_) return false;
        float dot = 0.0f;
        float ref_e = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            float yr = rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im;
            float yi = rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re;
            dot += yr * reverb_rx_[k].re + yi * reverb_rx_[k].im;
            ref_e += reverb_rx_[k].re * reverb_rx_[k].re + reverb_rx_[k].im * reverb_rx_[k].im;
        }
        return (ref_e > 0.1f && dot < -0.35f * ref_e);
    };

    // Helper: detect presence of peer's REVERB energy.
    auto rx_band_energy = [&]() -> float {
        float e = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            e += rx_tones[k].re * rx_tones[k].re + rx_tones[k].im * rx_tones[k].im;
        }
        return e;
    };

    // Helper: demodulate 1-bit/symbol initialization message bit across all active RX tones,
    // and track crystal phase drift (SCO) on h_est_/feq_ using the decided +/-1 symbol!
    auto demod_init_bit = [&]() -> uint8_t {
        float dot = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            float yr = rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im;
            float yi = rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re;
            dot += yr * reverb_rx_[k].re + yi * reverb_rx_[k].im;
        }
        uint8_t bit = (dot < 0.0f) ? 1u : 0u;
        // Decision-directed phase tracking during RATES2/MSG2/B&G (140 ms = up to 250 deg crystal drift!).
        if (rx_state_ >= InitState::Rates2) {
            const float sgn = bit ? -1.0f : 1.0f;
            // Stagger the narrow-band equalizer updates across four symbols.
            const size_t stride = cfg_.rx_414k ? 4 : 1;
            const size_t offset = cfg_.rx_414k ? rx_syms_ % 4 : 0;
            const float alpha = cfg_.rx_414k ? 0.375f : 0.125f;
            for (size_t k = rx_first_tone() + offset; k <= rx_last_tone(); k += stride) {
                if (k == rx_pilot_tone()) continue;
                float hr = sgn * (rx_tones[k].re * reverb_rx_[k].re + rx_tones[k].im * reverb_rx_[k].im);
                float hi = sgn * (rx_tones[k].im * reverb_rx_[k].re - rx_tones[k].re * reverb_rx_[k].im);
                h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
                h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
                float mag2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                if (mag2 > 1e-3f) {
                    feq_[k] = {h_est_[k].re / mag2, -h_est_[k].im / mag2};
                    feq_showtime_[k] = feq_[k];
                }
            }
        }
        return bit;
    };

    // ==================== 2. RX State Machine (SEGUE1-locked to peer!) ====================
    ++rx_syms_;
    switch (rx_state_) {
        case InitState::Quiet2:
            if (rx_syms_ >= kQuiet2Syms) enter_rx_state(InitState::Pilot1);
            break;

        case InitState::Pilot1:
            if (rx_syms_ >= kPilot1Syms) enter_rx_state(InitState::Reverb1);
            break;

        case InitState::Reverb1: {
            // Search two offsets per repeated training symbol. Align before SEGUE
            // so the PRBS and message boundaries follow the same FFT window.
            if (cfg_.rx_414k && g994_session_.peer_is_spldsl() && rx_syms_ <= 67) {
                if (rx_syms_ <= 16) break;
                for (size_t d = (rx_syms_ - 17) * 2; d < (rx_syms_ - 16) * 2; ++d) {
                    int32_t corr = 0;
                    for (size_t n = 0; n < kRx414FftN; ++n)
                        corr += (rx_hist_[d + kRx414Cp + n] >> 3) * reverb_reference_[n];
                    if (corr > best_reverb_corr_) {
                        best_reverb_corr_ = corr;
                        rx_sym_offset_ = (d + kRx414SymLen - kRx414Cp / 2) % kRx414SymLen;
                        diag_cp_offset = rx_sym_offset_;
                    }
                }
                break;
            }
            // Once peer's REVERB arrives (non-zero band energy), train H[k] & FEQ, then watch for SEGUE1!
            float e = rx_band_energy();
            if (e > 5000.0f) {
                if (rx_syms_ >= kReverb1Syms / 2 && rx_feq_valid_ && check_segue_detected()) {
                    // Exact symbol 0 of peer's 10-symbol SEGUE1 detected!
                    enter_rx_state(InitState::Segue1);
                    rx_syms_ = 1; // Count this symbol as #1 of 10
                    // If ATU-R, lock our TX to start R-SEGUE1 right now as well!
                    if (!cfg_.is_atu_c && tx_state_ == InitState::Reverb1) {
                        enter_tx_state(InitState::Segue1);
                    }
                    break;
                }
                const float alpha = rx_feq_valid_ ? 0.125f : 1.0f;
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    float hr = rx_tones[k].re * reverb_rx_[k].re + rx_tones[k].im * reverb_rx_[k].im;
                    float hi = rx_tones[k].im * reverb_rx_[k].re - rx_tones[k].re * reverb_rx_[k].im;
                    if (!rx_feq_valid_) {
                        h_est_[k] = {hr, hi};
                    } else {
                        h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
                        h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
                    }
                    float mag2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                    if (mag2 > 1e-3f) {
                        feq_[k] = {h_est_[k].re / mag2, -h_est_[k].im / mag2};
                    }
                }
                rx_feq_valid_ = true;
            }
            break;
        }

        case InitState::Segue1:
            if (rx_syms_ >= kSegueSyms) enter_rx_state(InitState::Rates1);
            break;

        case InitState::Rates1:
            if (init_rx_len_ < kMaxInitMsgBits) init_rx_bits_[init_rx_len_++] = demod_init_bit();
            if (rx_syms_ >= 64) enter_rx_state(InitState::Msg1);
            break;

        case InitState::Msg1:
            if (init_rx_len_ < kMaxInitMsgBits) init_rx_bits_[init_rx_len_++] = demod_init_bit();
            if (rx_syms_ >= 48) enter_rx_state(InitState::Medley);
            break;

        case InitState::Medley: {
            // If CP alignment shifted rx_sym_offset_ into prev symbol (<= 34), skip advancing
            // PRBS & rx_syms_ once to lock onto exact peer symbol k!
            if (medley_slip_one_) {
                medley_slip_one_ = false;
                --rx_syms_;
                break;
            }

            ComplexF exp_rx[kDsNumTones];
            const bool narrow = cfg_.rx_414k && g994_session_.peer_is_spldsl();
            const auto end = narrow ? rx_last_tone() + 1 : rx_num_tones();
            for (size_t k = narrow ? rx_first_tone() : 0; k < end; ++k)
                exp_rx[k] = medley_pattern_[(medley_rx_pos_ + k) % 511];
            medley_rx_pos_ = (medley_rx_pos_ + rx_num_tones()) % 511;

            // The 276 kHz simulation uses cyclic prefix correlation. The
            // 414 kHz path already aligned its window during REVERB.
            constexpr uint32_t kEcTrainEnd  = 64;
            constexpr uint32_t kCpAlignEnd  = 128;
            constexpr uint32_t kHTrainEnd   = 320;
            if (medley_syms_rx_ < kEcTrainEnd) {
                ++medley_syms_rx_;
            } else if (medley_syms_rx_ < kCpAlignEnd) {
                if (!cfg_.rx_414k && cfg_.is_atu_c) {
                    constexpr size_t slen = kUsSymLen;
                    constexpr size_t cp_n = kUsCp;
                    constexpr size_t fft_n = kUsFftN;
                    for (size_t d = 1; d <= slen; ++d) {
                        int64_t c = 0;
                        for (size_t m = 0; m < cp_n; ++m) {
                            c += static_cast<int32_t>(rx_hist_[d + m]) *
                                 static_cast<int32_t>(rx_hist_[d + m + fft_n]);
                        }
                        cp_corr_acc_[d - 1] += c;
                    }
                    if (medley_syms_rx_ == kCpAlignEnd - 1) {
                        size_t best_d = slen;
                        int64_t best_val = cp_corr_acc_[slen - 1];
                        for (size_t d = 1; d <= slen; ++d) {
                            if (cp_corr_acc_[d - 1] > best_val) {
                                best_val = cp_corr_acc_[d - 1];
                                best_d = d;
                            }
                        }
                        rx_sym_offset_ = best_d;
                        diag_cp_offset = static_cast<uint32_t>(best_d);
                        if (best_d <= slen / 2) {
                            medley_slip_one_ = true;
                        }
                    }
                }
                ++medley_syms_rx_;
            } else if (medley_syms_rx_ < kHTrainEnd) {
                // Average the channel over recent symbols to track phase drift.
                const bool first_h = (medley_syms_rx_ == kCpAlignEnd);
                const float alpha = first_h ? 1.0f : 0.125f;
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    if (k == rx_pilot_tone()) continue;
                    float hr = rx_tones[k].re * exp_rx[k].re + rx_tones[k].im * exp_rx[k].im;
                    float hi = rx_tones[k].im * exp_rx[k].re - rx_tones[k].re * exp_rx[k].im;
                    if (first_h) {
                        medley_h_acc_[k] = {hr, hi};
                    } else {
                        medley_h_acc_[k].re = (1.0f - alpha) * medley_h_acc_[k].re + alpha * hr;
                        medley_h_acc_[k].im = (1.0f - alpha) * medley_h_acc_[k].im + alpha * hi;
                    }
                }
                ++medley_syms_rx_;
                if (medley_syms_rx_ == kHTrainEnd) {
                    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                        if (k == rx_pilot_tone()) continue;
                        ComplexF hk = medley_h_acc_[k];
                        h_est_[k] = hk;
                        float mag2 = hk.re * hk.re + hk.im * hk.im;
                        if (mag2 > 1e-3f) {
                            feq_showtime_[k] = {hk.re / mag2, -hk.im / mag2};
                            feq_[k] = feq_showtime_[k]; // Update init FEQ to newly CP-aligned channel!
                        }
                    }
                }
            } else {
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    if (k == rx_pilot_tone()) continue;
                    ComplexF rk = rx_tones[k];
                    // 1. Measure out-of-sample prediction error BEFORE updating h_est_!
                    float yr = rk.re * feq_showtime_[k].re - rk.im * feq_showtime_[k].im;
                    float yi = rk.re * feq_showtime_[k].im + rk.im * feq_showtime_[k].re;
                    float er = yr - exp_rx[k].re;
                    float ei = yi - exp_rx[k].im;
                    snr_acc_sig_[k] += exp_rx[k].re * exp_rx[k].re + exp_rx[k].im * exp_rx[k].im;
                    snr_acc_err_[k] += er * er + ei * ei;

                    // Update the channel only after measuring the prediction error.
                    constexpr float kAlpha = 0.125f;
                    float hr = rk.re * exp_rx[k].re + rk.im * exp_rx[k].im;
                    float hi = rk.im * exp_rx[k].re - rk.re * exp_rx[k].im;
                    h_est_[k].re = (1.0f - kAlpha) * h_est_[k].re + kAlpha * hr;
                    h_est_[k].im = (1.0f - kAlpha) * h_est_[k].im + kAlpha * hi;
                    float mag2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                    if (mag2 > 1e-3f) {
                        feq_showtime_[k] = {h_est_[k].re / mag2, -h_est_[k].im / mag2};
                        feq_[k] = feq_showtime_[k];
                    }
                }
                ++medley_syms_rx_;
            }
            // Estimate sampling clock offset over 96 symbols using the phase
            // slope of the known MEDLEY tones. Ignore estimates outside 60 ppm.
            if (cfg_.rx_414k && medley_syms_rx_ == 352)
                std::copy_n(h_est_, kRx414NumTones, timing_ref_);
            if (cfg_.rx_414k && medley_syms_rx_ == 448) {
                float cross = 0, dot = 0;
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    if (k == rx_pilot_tone()) continue;
                    auto a = timing_ref_[k], b = h_est_[k];
                    cross += a.re*b.im - a.im*b.re;
                    dot += a.re*b.re + a.im*b.im;
                }
                float center = 0.5f * (rx_first_tone() + rx_last_tone());
                float slope = std::atan2(cross, dot) / (6.283185307f * center);
                if (std::fabs(slope) < 60e-6f * kRx414SymLen) {
                    drift_per_symbol_ = slope;
                    timing_error_ = 448 * slope;
                }
            }
            if (rx_syms_ >= kMedleySyms) {
                compute_rx_bit_loading();
                rx_bits_ready_ = true;
                enter_rx_state(InitState::Segue2);
            }
            break;
        }

        case InitState::Segue2:
            if (rx_syms_ >= kSegueSyms) enter_rx_state(InitState::Rates2);
            break;

        case InitState::Rates2:
            if (init_rx_len_ < kMaxInitMsgBits) init_rx_bits_[init_rx_len_++] = demod_init_bit();
            if (rx_syms_ >= 8) enter_rx_state(InitState::Msg2);
            break;

        case InitState::Msg2:
            if (init_rx_len_ < kMaxInitMsgBits) init_rx_bits_[init_rx_len_++] = demod_init_bit();
            if (rx_syms_ >= 48) enter_rx_state(InitState::BitsAndGains);
            break;

        case InitState::BitsAndGains:
            if (init_rx_len_ < kMaxInitMsgBits) init_rx_bits_[init_rx_len_++] = demod_init_bit();
            if (rx_syms_ >= 512) {
                parse_bg_msg(init_rx_bits_, init_rx_len_);
                tx_bits_ready_ = true;
                enter_rx_state(InitState::Segue3);
            }
            break;

        case InitState::Segue3:
            if (rx_syms_ >= kSegueSyms) enter_rx_state(InitState::Showtime);
            break;

        case InitState::Showtime:
            decode_showtime_symbol(rx_tones);
            break;

        default:
            break;
    }

    // ==================== 3. TX State Machine ====================
    ComplexF tx_tones[kDsNumTones] = {};
    const InitState sending = tx_state_;
    const bool narrow_tx = cfg_.rx_414k && g994_session_.peer_is_spldsl();
    const auto symbol_index = tx_syms_;
    ++tx_syms_;
    switch (tx_state_) {
        case InitState::Quiet2:
            if (tx_syms_ >= kQuiet2Syms) enter_tx_state(InitState::Pilot1);
            break;

        case InitState::Pilot1:
            if (cfg_.is_atu_c) {
                if (tx_syms_ <= kPilot1Syms / 2) {
                    // First half: ATU-R is silent -> ATU-C sends wideband C-REVERB1 to train its echo canceller!
                    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                        tx_tones[k] = reverb_tx_[k];
                    }
                } else {
                    // Second half: C-PILOT1 (Tone 64 only) while ATU-R trains its echo canceller.
                    tx_tones[kDsPilotTone] = {1.0f, 0.0f};
                }
            } else {
                if (tx_syms_ > kPilot1Syms / 2) {
                    // Second half: ATU-R sends R-REVERB1 to train its echo canceller cleanly.
                    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                        tx_tones[k] = reverb_tx_[k];
                    }
                }
            }
            if (tx_syms_ >= kPilot1Syms) enter_tx_state(InitState::Reverb1);
            break;

        case InitState::Reverb1:
            for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                tx_tones[k] = reverb_tx_[k];
            }
            // ATU-C initiates C-SEGUE1 once REVERB1 duration elapsed (and peer's R-REVERB1 has trained our FEQ).
            if (cfg_.is_atu_c && tx_syms_ >= kReverb1Syms && rx_feq_valid_) {
                enter_tx_state(InitState::Segue1);
            }
            break;

        case InitState::Segue1:
            for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                tx_tones[k] = {-reverb_tx_[k].re, -reverb_tx_[k].im};
            }
            if (tx_syms_ >= kSegueSyms) enter_tx_state(InitState::Rates1);
            break;

        case InitState::Rates1:
        case InitState::Msg1:
        case InitState::Rates2:
        case InitState::Msg2:
        case InitState::BitsAndGains: {
            uint8_t tx_b = (init_tx_pos_ < init_tx_len_) ? init_tx_bits_[init_tx_pos_] : 0u;
            float sign = tx_b ? -1.0f : 1.0f;
            for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                tx_tones[k] = {reverb_tx_[k].re * sign, reverb_tx_[k].im * sign};
            }
            ++init_tx_pos_;
            if (init_tx_pos_ >= init_tx_len_) {
                if (tx_state_ == InitState::Rates1) enter_tx_state(InitState::Msg1);
                else if (tx_state_ == InitState::Msg1) enter_tx_state(InitState::Medley);
                else if (tx_state_ == InitState::Rates2) enter_tx_state(InitState::Msg2);
                else if (tx_state_ == InitState::Msg2) enter_tx_state(InitState::BitsAndGains);
                else if (tx_state_ == InitState::BitsAndGains) enter_tx_state(InitState::Segue3);
            }
            break;
        }

        case InitState::Medley:
            if (!(narrow_tx && cached_medley_)) {
                for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k)
                    tx_tones[k] = medley_pattern_[(medley_tx_pos_ + k) % 511];
            }
            medley_tx_pos_ = (medley_tx_pos_ + tx_num_tones()) % 511;
            ++medley_sym_idx_tx_;
            if (tx_syms_ >= kMedleySyms) {
                enter_tx_state(InitState::Segue2);
            }
            break;

        case InitState::Segue2:
            for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                tx_tones[k] = {-reverb_tx_[k].re, -reverb_tx_[k].im};
            }
            if (tx_syms_ >= kSegueSyms) enter_tx_state(InitState::Rates2);
            break;

        case InitState::Segue3:
            for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
                tx_tones[k] = {-reverb_tx_[k].re, -reverb_tx_[k].im};
            }
            if (tx_syms_ >= kSegueSyms) enter_tx_state(InitState::Showtime);
            break;

        case InitState::Showtime:
            encode_showtime_symbol(tx_tones);
            break;

        default:
            break;
    }

    if (state_ == InitState::Showtime && (!tx_bytes_per_sym_ || !rx_bytes_per_sym_)) {
        retrain();
    }
    if (in_g994_phase()) {
        std::memset(out_tx_q15, 0, sym_len * sizeof(int16_t));
        return sym_len;
    }
    if (state_ != InitState::Showtime && (tx_syms_ > kMaxInitSyms || rx_syms_ > kMaxInitSyms)) {
        retrain();
    }

    if (narrow_tx && cached_medley_ && sending == InitState::Medley) {
        const size_t body = cfg_.is_atu_c ? kDsFftN : kUsFftN;
        const size_t cp = sym_len - body;
        const auto* wave = cfg_.medley_cache + (symbol_index % 511) * body;
        std::memcpy(out_tx_q15, wave + body - cp, cp * sizeof(int16_t));
        std::memcpy(out_tx_q15 + cp, wave, body * sizeof(int16_t));
    } else if (narrow_tx && sending == InitState::Pilot1) {
        bool reverb = cfg_.is_atu_c == (symbol_index < kPilot1Syms / 2);
        std::memcpy(out_tx_q15, reverb ? reverb_wave_ : pilot_wave_, sym_len * sizeof(int16_t));
    } else if (narrow_tx && sending != InitState::Medley && sending != InitState::Showtime) {
        // All message and SEGUE symbols are signed copies of REVERB.
        const auto k = tx_first_tone();
        const int sign = sending == InitState::Quiet2 ? 0 :
            (tx_tones[k].re == reverb_tx_[k].re ? 1 : -1);
        for (size_t i = 0; i < sym_len; ++i) out_tx_q15[i] = sign * reverb_wave_[i];
    } else {
        synthesize_dmt_tx(tx_tones, true, out_tx_q15);
    }
    return sym_len;
}

void SPLDSL_RAM_FUNC(G992Modem::encode_showtime_symbol)(ComplexF* tones) {
    // Symbol 68 of each 69-symbol superframe is the ITU-T G.992.2 Sync symbol (REVERB 4-QAM).
    if (sf_sym_tx_ == kSuperframeDataSyms) {
        for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
            if (tx_bytes_per_sym_ == 0 || bits_tx_[k] >= kMinToneBits || k == tx_pilot_tone()) {
                tones[k] = reverb_tx_[k];
            }
        }
        sf_sym_tx_ = 0;
        ++sf_tx_total_;
        return;
    }

    // Build payload bytes for this DMT data symbol:
    // Byte 0 of symbol 0 carries the previous superframe's CRC-8 check byte.
    const size_t total_bytes = tx_bytes_per_sym_;
    if (total_bytes == 0) {
        ++sf_sym_tx_;
        return;
    }

    const size_t r = (total_bytes > static_cast<size_t>(rs_r_) + 2u) ? rs_r_ : 0u;
    const size_t k_bytes = total_bytes - r;

    uint8_t raw[128] = {};
    uint8_t cw[128] = {};
    size_t data_start = 0;
    if (sf_sym_tx_ == 0) {
        raw[0] = tx_crc8_;
        tx_crc8_ = 0;
        data_start = 1;
    }

    // Pull bytes from ATM TC cell stream (user PVC 0/35 if queued, else standard ATM idle cell).
    for (size_t i = data_start; i < k_bytes; ++i) {
        if (tx_atm_pos_ >= kAtmCellBytes) {
            if (user_tx_tail_ != user_tx_head_) {
                atm_make_cell(kUserVpi, kUserVci, 0, false, user_tx_q_[user_tx_tail_], tx_atm_cell_);
                user_tx_tail_ = (user_tx_tail_ + 1) % kUserCellQueueDepth;
                --user_tx_count_;
            } else if (speedtest_state_ == SpeedTestState::Running) {
                uint8_t st_pay[kAtmPayloadBytes] = {};
                st_pay[0] = static_cast<uint8_t>(AtmUserTag::SpeedData);
                st_pay[1] = static_cast<uint8_t>(speedtest_tx_bytes_ & 0xFFu);
                speedtest_tx_bytes_ += (kAtmPayloadBytes - 2);
                atm_make_cell(kUserVpi, kUserVci, 0, false, st_pay, tx_atm_cell_);
            } else {
                atm_make_idle_cell(tx_atm_cell_);
            }
            // Scramble 48-byte ATM payload with x^43 + 1 (header remains unscrambled for HEC delineation).
            atm_tx_scram_.scramble(tx_atm_cell_ + kAtmHeaderBytes, kAtmPayloadBytes);
            tx_atm_pos_ = 0;
        }
        raw[i] = tx_atm_cell_[tx_atm_pos_++];
    }

    tx_crc8_ = crc8_g992(raw + data_start, k_bytes - data_start, tx_crc8_);

    // Reed-Solomon FEC encode (GF(256), 0x11D).
    if (r > 0) {
        ReedSolomon::encode(raw, k_bytes, r, cw);
    } else {
        std::memcpy(cw, raw, total_bytes);
    }

    // ITU-T G.992.2 23-bit frame scrambler (1 + x^18 + x^23).
    tx_scram_.scramble_bytes(cw, total_bytes);

    // Map scrambled codeword bits onto active DMT tones using fast 32-bit bit-accumulator!
    uint32_t bit_acc = 0;
    int bit_avail = 0;
    size_t byte_pos = 0;
    const size_t t_first = tx_first_tone();
    const size_t t_last = tx_last_tone();
    const size_t t_pilot = tx_pilot_tone();

    for (size_t k = t_first; k <= t_last; ++k) {
        if (k == t_pilot) {
            tones[k] = {1.0f, 0.0f}; // Unmodulated pilot tone (Tone 64 DS / Tone 16 US)
            continue;
        }
        uint8_t nb = bits_tx_[k];
        if (nb < kMinToneBits) continue;
        while (bit_avail < nb) {
            uint8_t bval = (byte_pos < total_bytes) ? cw[byte_pos++] : 0u;
            bit_acc |= static_cast<uint32_t>(bval) << bit_avail;
            bit_avail += 8;
        }
        uint16_t sym_bits = static_cast<uint16_t>(bit_acc & ((1u << nb) - 1u));
        bit_acc >>= nb;
        bit_avail -= nb;
        tones[k] = qam_encode(nb, sym_bits);
    }

    ++sf_sym_tx_;
}

void SPLDSL_RAM_FUNC(G992Modem::decode_showtime_symbol)(const ComplexF* rx_tones) {
    // Symbol 68 is the Sync symbol: use it to gently refresh feq_showtime_ and check for LOS!
    if (sf_sym_rx_ == kSuperframeDataSyms) {
        if (atm_rx_delin_.state() == AtmCellDelineator::State::Sync) {
            unsynced_frames_ = 0;
        } else if (++unsynced_frames_ >= 60) {
            retrain();
            return;
        }
        float sig_e = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            float hr = rx_tones[k].re * reverb_rx_[k].re + rx_tones[k].im * reverb_rx_[k].im;
            float hi = rx_tones[k].im * reverb_rx_[k].re - rx_tones[k].re * reverb_rx_[k].im;
            sig_e += hr * hr + hi * hi;
            const float alpha = 0.25f;
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
            float mag2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
            if (mag2 > 1e-3f) {
                feq_showtime_[k] = {h_est_[k].re / mag2, -h_est_[k].im / mag2};
            }
        }
        if (sig_e < 100.0f) {
            ++los_syms_;
            if (los_syms_ >= 4) { // ~68 ms of lost sync symbols -> LOS retrain
                retrain();
                return;
            }
        } else {
            los_syms_ = 0;
        }
        sf_sym_rx_ = 0;
        ++sf_rx_total_;
        return;
    }

    const size_t total_bytes = rx_bytes_per_sym_;
    if (total_bytes == 0) {
        ++sf_sym_rx_;
        return;
    }

    // Estimate phase slope from the decided QAM points every fourth symbol.
    uint8_t cw[128] = {};
    uint32_t bit_acc = 0;
    int bit_cnt = 0;
    size_t byte_pos = 0;
    float err_sum = 0.0f;
    size_t active_cnt = 0;
    float dd_im_acc = 0.0f;
    float dd_re_acc = 0.0f;
    const bool measure_err = ((sf_sym_rx_ & 0x07u) == 0);
    const size_t r_first = rx_first_tone();
    const size_t r_last = rx_last_tone();
    const size_t r_pilot = rx_pilot_tone();

    for (size_t k = r_first; k <= r_last; ++k) {
        if (k == r_pilot) continue;
        uint8_t nb = bits_rx_[k];
        if (nb < kMinToneBits) continue;
        float yr = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
        float yi = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
        float err_sq = 0.0f;
        uint16_t sym_bits = qam_decode(nb, {yr, yi}, measure_err ? &err_sq : nullptr);
        if (measure_err) {
            err_sum += err_sq;
            ++active_cnt;
        }
        // Decision-directed phase error weighted by tone index k (for SCO slope dphi/tone).
        if (cfg_.rx_414k && (sf_sym_rx_ & 0x03u) == 0) {
            ComplexF ref = qam_encode(nb, sym_bits);
            float fk = static_cast<float>(k);
            dd_im_acc += fk * (yi * ref.re - yr * ref.im);
            dd_re_acc += fk * fk * (yr * ref.re + yi * ref.im);
        }
        bit_acc |= static_cast<uint32_t>(sym_bits) << bit_cnt;
        bit_cnt += nb;
        while (bit_cnt >= 8) {
            if (byte_pos < total_bytes) cw[byte_pos++] = static_cast<uint8_t>(bit_acc & 0xFFu);
            bit_acc >>= 8;
            bit_cnt -= 8;
        }
    }

    // Apply small-angle SCO phase rotation to feq_showtime_[k] every 4th symbol (~1 ms)!
    if (cfg_.rx_414k && (sf_sym_rx_ & 0x03u) == 0 && dd_re_acc > 1.0f) {
        float dphi_per_tone = 0.65f * (dd_im_acc / dd_re_acc);
        if (dphi_per_tone > 0.02f) dphi_per_tone = 0.02f;
        else if (dphi_per_tone < -0.02f) dphi_per_tone = -0.02f;
        for (size_t k = r_first; k <= r_last; ++k) {
            if (k == r_pilot || bits_rx_[k] < kMinToneBits) continue;
            float ang = -dphi_per_tone * static_cast<float>(k);
            float fr = feq_showtime_[k].re;
            float fi = feq_showtime_[k].im;
            auto h = h_est_[k];
            h_est_[k] = {h.re + ang*h.im, h.im - ang*h.re};
            feq_showtime_[k].re = fr - ang * fi;
            feq_showtime_[k].im = fi + ang * fr;
        }
    }

    if (active_cnt > 0 && (sf_sym_rx_ & 0x07u) == 0) {
        float mean_err = std::max(err_sum / static_cast<float>(active_cnt), 1e-5f);
        float inst_snr = 10.0f * std::log10(1.0f / mean_err);
        if (inst_snr < 0.0f) inst_snr = 0.0f;
        if (inst_snr > 50.0f) inst_snr = 50.0f;
        avg_snr_db_ = 0.90f * avg_snr_db_ + 0.10f * inst_snr;
    }

    // Descramble 23-bit G.992.2 scrambler.
    rx_scram_.descramble_bytes(cw, total_bytes);

    // Reed-Solomon FEC decode.
    const size_t r = (total_bytes > static_cast<size_t>(rs_r_) + 2u) ? rs_r_ : 0u;
    const size_t k_bytes = total_bytes - r;
    if (r > 0) {
        int corr = ReedSolomon::decode(cw, total_bytes, r);
        if (corr > 0) rs_corrected_ += static_cast<uint32_t>(corr);
        else if (corr < 0) ++rs_uncorr_;
    }

    size_t data_start = 0;
    if (sf_sym_rx_ == 0) {
        if (sf_rx_total_ > 0 && cw[0] != rx_crc8_) {
            ++crc8_errors_;
        }
        rx_crc8_ = 0;
        data_start = 1;
    }
    rx_crc8_ = crc8_g992(cw + data_start, k_bytes - data_start, rx_crc8_);

    // Feed recovered bearer bytes into ITU-T I.432.1 ATM Cell Delineator.
    uint8_t cell[kAtmCellBytes];
    for (size_t i = data_start; i < k_bytes; ++i) {
        if (atm_rx_delin_.push_byte(cw[i], cell)) {
            handle_rx_atm_cell(cell);
        }
    }

    ++sf_sym_rx_;
}

void G992Modem::handle_rx_atm_cell(const uint8_t cell[kAtmCellBytes]) {
    if (atm_is_idle_cell(cell)) return;

    uint8_t vpi = 0, pti = 0;
    uint16_t vci = 0;
    atm_parse_header(cell, vpi, vci, pti);
    if (vpi != kUserVpi || vci != kUserVci) return;

    const uint8_t* p = cell + kAtmHeaderBytes;
    AtmUserTag tag = static_cast<AtmUserTag>(p[0]);
    uint8_t out_pkt[80] = {};

    if (tag == AtmUserTag::Text) {
        // [tag][seq_lo][seq_hi][frag_len][nfrag][data...42]
        // seq bits 0..8 are the message id, bits 9..10 the fragment index. Messages of up to
        // kMaxTextPayload (64) bytes need at most kTextMaxFrags (2) cells.
        const uint16_t wire_seq = static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8);
        const uint8_t frag_len = p[3];
        const uint8_t nfrag = p[4];
        const uint16_t msg_seq = static_cast<uint16_t>(wire_seq & 0x01FFu);
        const uint8_t frag_idx = static_cast<uint8_t>((wire_seq >> 9) & 0x03u);
        if (nfrag == 0 || nfrag > kTextMaxFrags || frag_idx >= nfrag ||
            frag_len == 0 || frag_len > kTextFragBytes) {
            return;
        }
        // Only the final fragment of a message may be short, and the reassembled
        // message must fit the CLI text payload limit.
        if (frag_idx + 1 < nfrag && frag_len != kTextFragBytes) return;
        if (frag_idx + 1 == nfrag &&
            static_cast<size_t>(frag_idx) * kTextFragBytes + frag_len > kMaxTextPayload) {
            return;
        }

        // Duplicate of an already-delivered message (the sender retransmits when its ACK is
        // lost): re-ACK so the sender can complete, but never deliver twice.
        if (msg_seq == last_rx_text_seq_) {
            uint8_t ack_pay[kAtmPayloadBytes] = {};
            ack_pay[0] = static_cast<uint8_t>(AtmUserTag::TextAck);
            ack_pay[1] = static_cast<uint8_t>(msg_seq & 0xFFu);
            ack_pay[2] = static_cast<uint8_t>(msg_seq >> 8);
            enqueue_user_cell(ack_pay);
            return;
        }

        // Reassembly accepts strictly in-order fragments of the current message. Fragment 0
        // starts (or restarts) reassembly; anything else out of order is dropped and the
        // sender's bounded retransmissions recover it.
        if (frag_idx == 0) {
            rx_text_seq_ = msg_seq;
            rx_text_next_frag_ = 0;
            rx_text_len_ = 0;
        } else if (msg_seq != rx_text_seq_ || frag_idx != rx_text_next_frag_) {
            return;
        }
        if (rx_text_len_ + frag_len > kMaxTextPayload) return;
        std::memcpy(rx_text_buf_ + rx_text_len_, p + 5, frag_len);
        rx_text_len_ += frag_len;
        ++rx_text_next_frag_;
        if (frag_idx + 1 < nfrag) return; // wait for the remaining fragments

        // Message complete: deliver once, then ACK the message id (fragments stripped).
        last_rx_text_seq_ = msg_seq;
        const size_t total_len = rx_text_len_;
        rx_text_len_ = 0;
        rx_text_next_frag_ = 0;
        rx_text_seq_ = 0xFFFF;
        uint8_t ack_pay[kAtmPayloadBytes] = {};
        ack_pay[0] = static_cast<uint8_t>(AtmUserTag::TextAck);
        ack_pay[1] = static_cast<uint8_t>(msg_seq & 0xFFu);
        ack_pay[2] = static_cast<uint8_t>(msg_seq >> 8);
        enqueue_user_cell(ack_pay);

        if (rx_cb_) {
            size_t n = make_ble_text_packet(msg_seq, rx_text_buf_, total_len, out_pkt, sizeof(out_pkt));
            if (n > 0) rx_cb_(out_pkt, n, rx_user_);
        }
    } else if (tag == AtmUserTag::TextAck) {
        const uint16_t seq = static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8);
        // Complete the in-flight ARQ message when this ACK is for it; stale ACKs are
        // forwarded to the host, which matches them against its message history.
        if (arq_inflight_active_ && seq == arq_inflight_.seq) {
            arq_clear_inflight(/*requeue=*/false);
        }
        if (rx_cb_) {
            size_t n = make_ble_text_ack_packet(seq, out_pkt, sizeof(out_pkt));
            if (n > 0) rx_cb_(out_pkt, n, rx_user_);
        }
    } else if (tag == AtmUserTag::PingReq) {
        uint8_t rep[kAtmPayloadBytes] = {};
        rep[0] = static_cast<uint8_t>(AtmUserTag::PingReply);
        rep[1] = p[1];
        enqueue_user_cell(rep);
    } else if (tag == AtmUserTag::PingReply) {
        if (rx_cb_) {
            out_pkt[0] = static_cast<uint8_t>(BleMsgType::Ping);
            out_pkt[1] = p[1];
            rx_cb_(out_pkt, 2, rx_user_);
        }
    } else if (tag == AtmUserTag::SpeedData) {
        speedtest_rx_bytes_ += (kAtmPayloadBytes - 2);
    } else if (tag == AtmUserTag::SpeedCtl) {
        // The peer coordinates a bandwidth test. Cell handling has no clock, so tick()
        // applies the request with a timestamp.
        if (p[1] != 0) speedtest_peer_start_ = true;
        else speedtest_peer_stop_ = true;
    }
}

bool G992Modem::enqueue_user_cell(const uint8_t payload[kAtmPayloadBytes]) {
    size_t next = (user_tx_head_ + 1) % kUserCellQueueDepth;
    if (next == user_tx_tail_) return false;
    std::memcpy(user_tx_q_[user_tx_head_], payload, kAtmPayloadBytes);
    user_tx_head_ = next;
    ++user_tx_count_;
    return true;
}

size_t G992Modem::pending_user_cells() const {
    return user_tx_count_;
}

bool G992Modem::take_user_cell(uint8_t out_payload[kAtmPayloadBytes]) {
    if (user_tx_tail_ == user_tx_head_ || !out_payload) return false;
    std::memcpy(out_payload, user_tx_q_[user_tx_tail_], kAtmPayloadBytes);
    user_tx_tail_ = (user_tx_tail_ + 1) % kUserCellQueueDepth;
    --user_tx_count_;
    return true;
}

void G992Modem::on_host_tx_write(const uint8_t* data, size_t len, uint64_t now_us) {
    if (!data || len < 1) return;
    BleMsgType type = static_cast<BleMsgType>(data[0]);
    if (type == BleMsgType::Text && len >= 4) {
        // Queue the message for ARQ transmission; tick() puts it on the wire with bounded
        // retransmissions. The queue is bounded, so the oldest message makes room.
        size_t tlen = std::min<size_t>(len - 3, kMaxTextPayload);
        if (tlen == 0) return;
        if (text_q_count_ == kTextQDepth) {
            text_q_head_ = (text_q_head_ + 1) % kTextQDepth;
            --text_q_count_;
        }
        ArqText& slot = text_q_[text_q_tail_];
        slot.seq = static_cast<uint16_t>(data[1] | (static_cast<uint16_t>(data[2]) << 8));
        slot.len = static_cast<uint8_t>(tlen);
        slot.nfrag = static_cast<uint8_t>((tlen + kTextFragBytes - 1) / kTextFragBytes);
        std::memcpy(slot.data, data + 3, tlen);
        text_q_tail_ = (text_q_tail_ + 1) % kTextQDepth;
        ++text_q_count_;
    } else if (type == BleMsgType::Ping && len >= 2) {
        last_ping_id_ = data[1];
        uint8_t pay[kAtmPayloadBytes] = {};
        pay[0] = static_cast<uint8_t>(AtmUserTag::PingReq);
        pay[1] = data[1];
        enqueue_user_cell(pay);
    } else if (type == BleMsgType::SpeedTest && len >= 2) {
        if (data[1] != 0) {
            if (state_ == InitState::Showtime && cfg_.admin_up) {
                speedtest_begin(now_us);
                speedtest_report(now_us, SpeedTestState::Running);
                // Ask the peer to run its side of the full-duplex test.
                uint8_t pay[kAtmPayloadBytes] = {};
                pay[0] = static_cast<uint8_t>(AtmUserTag::SpeedCtl);
                pay[1] = 1;
                enqueue_user_cell(pay);
            } else {
                // Not in Showtime: report the current state so the console resynchronizes
                // instead of waiting forever for a Running packet that never comes.
                speedtest_report(now_us, speedtest_state_);
            }
        } else if (speedtest_state_ == SpeedTestState::Running) {
            speedtest_end_us_ = now_us;
            speedtest_rereports_ = 3;
            speedtest_report(now_us, SpeedTestState::Stopped);
            uint8_t pay[kAtmPayloadBytes] = {};
            pay[0] = static_cast<uint8_t>(AtmUserTag::SpeedCtl);
            pay[1] = 0;
            enqueue_user_cell(pay);
        } else {
            speedtest_report(now_us, speedtest_state_);
        }
    } else if (type == BleMsgType::Config && len >= 2) {
        if (data[1] == 1) {
            retrain();
        }
    }
}

void G992Modem::speedtest_begin(uint64_t now_us) {
    speedtest_state_ = SpeedTestState::Running;
    speedtest_start_us_ = now_us;
    speedtest_end_us_ = 0;
    speedtest_last_report_us_ = now_us;
    speedtest_rereports_ = 0;
    speedtest_link_lost_ = false;
    speedtest_tx_bytes_ = 0;
    speedtest_rx_bytes_ = 0;
}

void G992Modem::speedtest_report(uint64_t now_us, SpeedTestState state) {
    speedtest_state_ = state;
    speedtest_last_report_us_ = now_us;
    if (!rx_cb_) return;
    const uint64_t end_us = (state == SpeedTestState::Running) ? now_us : speedtest_end_us_;
    const uint64_t elapsed_us = (end_us > speedtest_start_us_) ? (end_us - speedtest_start_us_) : 0;
    const uint32_t elapsed_ms = static_cast<uint32_t>(std::min<uint64_t>(elapsed_us / 1000, 65535));
    const uint32_t tx_bps = elapsed_us
        ? static_cast<uint32_t>((static_cast<uint64_t>(speedtest_tx_bytes_) * 8000000ULL) / elapsed_us)
        : 0;
    const uint32_t rx_bps = elapsed_us
        ? static_cast<uint32_t>((static_cast<uint64_t>(speedtest_rx_bytes_) * 8000000ULL) / elapsed_us)
        : 0;
    uint8_t pkt[kSpeedTestPacketBytes] = {};
    // Full-duplex: both directions run for the whole test, so the phase field is unused.
    size_t n = make_ble_speedtest_packet(state, static_cast<uint16_t>(elapsed_ms),
                                         speedtest_tx_bytes_, tx_bps,
                                         speedtest_rx_bytes_, rx_bps, 0,
                                         pkt, sizeof(pkt));
    if (n > 0) rx_cb_(pkt, n, rx_user_);
}

void G992Modem::arq_send_inflight_cells() {
    for (uint8_t f = 0; f < arq_inflight_.nfrag; ++f) {
        const size_t off = static_cast<size_t>(f) * kTextFragBytes;
        const size_t flen = std::min<size_t>(kTextFragBytes, static_cast<size_t>(arq_inflight_.len) - off);
        const uint16_t wire_seq = static_cast<uint16_t>((arq_inflight_.seq & 0x01FFu) |
                                                        (static_cast<uint16_t>(f) << 9));
        uint8_t pay[kAtmPayloadBytes] = {};
        pay[0] = static_cast<uint8_t>(AtmUserTag::Text);
        pay[1] = static_cast<uint8_t>(wire_seq & 0xFFu);
        pay[2] = static_cast<uint8_t>(wire_seq >> 8);
        pay[3] = static_cast<uint8_t>(flen);
        pay[4] = arq_inflight_.nfrag;
        std::memcpy(pay + 5, arq_inflight_.data + off, flen);
        // Best effort: a fragment that does not fit is recovered by the next retransmission.
        enqueue_user_cell(pay);
    }
}

void G992Modem::arq_clear_inflight(bool requeue) {
    if (!arq_inflight_active_) return;
    if (requeue && text_q_count_ < kTextQDepth) {
        // Requeue for retransmission after the link returns (e.g. following a retrain).
        text_q_[text_q_tail_] = arq_inflight_;
        text_q_tail_ = (text_q_tail_ + 1) % kTextQDepth;
        ++text_q_count_;
    }
    arq_inflight_active_ = false;
    arq_retries_ = 0;
}

void G992Modem::tick(uint64_t now_us) {
    // 1. Peer-coordinated bandwidth test requests (cells carry no clock; apply here).
    if (speedtest_peer_start_) {
        speedtest_peer_start_ = false;
        if (state_ == InitState::Showtime && cfg_.admin_up &&
            speedtest_state_ != SpeedTestState::Running) {
            speedtest_begin(now_us);
            speedtest_report(now_us, SpeedTestState::Running);
        }
    }
    if (speedtest_peer_stop_) {
        speedtest_peer_stop_ = false;
        if (speedtest_state_ == SpeedTestState::Running) {
            speedtest_end_us_ = now_us;
            speedtest_rereports_ = 3;
            speedtest_report(now_us, SpeedTestState::Stopped);
        }
    }
    // 2. Report a bandwidth test lost to retrain/LOS (reset() flagged it; it has no clock).
    if (speedtest_link_lost_) {
        speedtest_link_lost_ = false;
        speedtest_end_us_ = speedtest_last_report_us_;
        speedtest_rereports_ = 3;
        speedtest_report(now_us, SpeedTestState::LinkLost);
    }
    // 3. Bandwidth test duration cap, progress and terminal reporting.
    if (speedtest_state_ == SpeedTestState::Running) {
        const uint64_t elapsed = (now_us > speedtest_start_us_) ? (now_us - speedtest_start_us_) : 0;
        if (elapsed >= cfg_.speedtest_duration_us) {
            speedtest_end_us_ = speedtest_start_us_ + cfg_.speedtest_duration_us;
            speedtest_rereports_ = 3;
            speedtest_report(now_us, (speedtest_tx_bytes_ || speedtest_rx_bytes_)
                                         ? SpeedTestState::Complete : SpeedTestState::NoAcks);
        } else if (now_us - speedtest_last_report_us_ >= kSpeedTestReportUs) {
            speedtest_report(now_us, SpeedTestState::Running);
        }
    } else if (speedtest_rereports_ > 0 && now_us - speedtest_last_report_us_ >= kSpeedTestReportUs) {
        // A terminal packet lost in the Core 0 <-> Core 1 ring would otherwise leave the
        // console stuck on "Testing wire"; re-send it a bounded number of times.
        --speedtest_rereports_;
        speedtest_report(now_us, speedtest_state_);
    }
    // 4. Reliable CLI text: start the next message in Showtime, or retransmit/fail the
    // in-flight one after the ARQ deadline.
    if (!arq_inflight_active_ && text_q_count_ > 0 && state_ == InitState::Showtime) {
        const ArqText& head = text_q_[text_q_head_];
        const size_t free_slots = (kUserCellQueueDepth - 1) - user_tx_count_;
        if (free_slots >= head.nfrag) {
            arq_inflight_ = head;
            text_q_head_ = (text_q_head_ + 1) % kTextQDepth;
            --text_q_count_;
            arq_inflight_active_ = true;
            arq_retries_ = 0;
            arq_send_inflight_cells();
            arq_deadline_us_ = now_us + kTextArqRetryUs;
        }
    }
    if (arq_inflight_active_ && now_us >= arq_deadline_us_) {
        if (arq_retries_ < kTextArqMaxRetries) {
            ++arq_retries_;
            arq_send_inflight_cells();
            arq_deadline_us_ = now_us + kTextArqRetryUs;
        } else {
            // Bounded retries exhausted: report the failure to the host instead of leaving
            // the message queued as "sending" forever.
            uint8_t fail[3] = {static_cast<uint8_t>(BleMsgType::TextFail),
                               static_cast<uint8_t>(arq_inflight_.seq & 0xFFu),
                               static_cast<uint8_t>(arq_inflight_.seq >> 8)};
            arq_clear_inflight(/*requeue=*/false);
            if (rx_cb_) rx_cb_(fail, sizeof(fail), rx_user_);
        }
    }
}

G992Telemetry G992Modem::telemetry() const {
    G992Telemetry t{};
    t.init_state = state_;
    t.g994_state = g994_session_.state();
    t.is_atu_c = cfg_.is_atu_c;

    if (state_ == InitState::Offline) t.link_state = LinkState::Idle;
    else if (state_ == InitState::G994_Handshake) t.link_state = LinkState::Dialing;
    else if (state_ == InitState::Showtime && atm_rx_delin_.state() == AtmCellDelineator::State::Sync)
        t.link_state = LinkState::Showtime;
    else t.link_state = LinkState::Training;

    // Effective payload bitrate: 4000 data symbols/sec * payload bytes/symbol * 8 bits/byte.
    const size_t tx_r = (tx_bytes_per_sym_ > static_cast<size_t>(rs_r_) + 2u) ? rs_r_ : 0u;
    const size_t rx_r = (rx_bytes_per_sym_ > static_cast<size_t>(rs_r_) + 2u) ? rs_r_ : 0u;
    t.tx_bitrate_bps = (state_ == InitState::Showtime && tx_bytes_per_sym_ > tx_r)
                           ? static_cast<uint32_t>((tx_bytes_per_sym_ - tx_r) * 8u * 4000u)
                           : 0u;
    t.rx_bitrate_bps = (state_ == InitState::Showtime && rx_bytes_per_sym_ > rx_r)
                           ? static_cast<uint32_t>((rx_bytes_per_sym_ - rx_r) * 8u * 4000u)
                           : 0u;

    if (in_g994_phase() || state_ == InitState::Offline) return t;
    for (size_t k = 0; k < kDsNumTones; ++k) {
        t.bits_tx[k] = bits_tx_[k];
        t.bits_rx[k] = bits_rx_[k];
        if (bits_tx_[k] >= kMinToneBits) ++t.tx_active_tones;
        if (bits_rx_[k] >= kMinToneBits) ++t.rx_active_tones;
        if (bits_rx_[k] > t.max_mod_bits) t.max_mod_bits = bits_rx_[k];
        if (snr_db_tone_[k] == 0) continue;
        int q2 = static_cast<int>(snr_db_tone_[k] * 4.0f + 0.5f);
        if (q2 < 0) q2 = 0; else if (q2 > 255) q2 = 255;
        t.snr_per_tone_q2[k] = static_cast<uint8_t>(q2);
    }

    t.snr_db = avg_snr_db_;
    t.attenuation_db = avg_atten_db_;
    t.superframes_tx = sf_tx_total_;
    t.superframes_rx = sf_rx_total_;
    t.crc8_errors = crc8_errors_;
    t.rs_corrected_bytes = rs_corrected_;
    t.rs_uncorrectable = rs_uncorr_;
    t.atm_rx_cells = atm_rx_delin_.valid_cells();
    t.atm_idle_cells = atm_rx_delin_.idle_cells();
    t.atm_hec_errors = atm_rx_delin_.hec_errors();
    t.atm_sync = (atm_rx_delin_.state() == AtmCellDelineator::State::Sync);
    return t;
}

G992Modem::RxBand G992Modem::rx_band() const {
    RxBand b;
    b.sample_rate_hz = cfg_.rx_414k ? kRx414SampleRateHz : kUsSampleRateHz;
    b.fft_n = cfg_.rx_414k ? kRx414FftN : kUsFftN;
    const size_t first = rx_first_tone();
    const size_t last = rx_last_tone();
    b.first_tone = static_cast<uint16_t>(first);
    // to_stats_snapshot() packs at most kDmtNumTones slots, so report the same count the
    // consumer can actually read.
    const size_t band = last >= first ? (last - first + 1) : 0;
    b.num_tones = static_cast<uint16_t>(std::min(band, static_cast<size_t>(kDmtNumTones)));
    b.pilot_tone = static_cast<uint16_t>(rx_pilot_tone());
    return b;
}

float G992Modem::clock_drift_ppm() const {
    // drift_per_symbol_ is a per-symbol sample offset, and the MEDLEY estimator rejects
    // anything above 60e-6 * kRx414SymLen, so divide by the symbol length to get ppm.
    const float sym_len = static_cast<float>(rx_sym_len());
    if (sym_len <= 0.0f) return 0.0f;
    const float ppm = (drift_per_symbol_ / sym_len) * 1.0e6f;
    return std::fabs(ppm) <= 500.0f ? ppm : 0.0f; // also rejects a non-finite estimate
}

StatsSnapshot G992Modem::to_stats_snapshot() const {
    G992Telemetry t = telemetry();
    StatsSnapshot s{};
    s.link_state = t.link_state;
    s.phy_mode = PhyMode::Dmt;
    s.active_tones = t.rx_active_tones;
    s.max_mod_bits = t.max_mod_bits;
    s.tx_bitrate_bps = t.tx_bitrate_bps;
    s.rx_bitrate_bps = t.rx_bitrate_bps;
    s.snr_db = t.snr_db;
    s.attenuation_db = t.attenuation_db;
    s.fec_corrected_total = t.rs_corrected_bytes;
    s.crc_errors_total = t.crc8_errors + t.rs_uncorrectable + t.atm_hec_errors;
    s.clock_drift_ppm = clock_drift_ppm();
    s.tx_frames_total = t.superframes_tx;
    s.rx_frames_total = t.superframes_rx;
    std::memcpy(s.scope, last_scope_, sizeof(s.scope));
    std::memcpy(s.spectrum, last_spectrum_, sizeof(s.spectrum));

    // Pack the active RX band into snapshot slots 0..num_tones-1; slot i is G.992.2 tone
    // (f0 + i). Slots past the band stay zero so no consumer can render out-of-band tones.
    const size_t f0 = rx_first_tone();
    const size_t band = static_cast<size_t>(rx_band().num_tones);
    for (size_t i = 0; i < band && i < kDmtNumTones; ++i) {
        const size_t k = f0 + i;
        if (k >= kDsNumTones) break;
        s.bits_per_tone[i] = t.bits_rx[k];
        s.snr_per_tone[i] = t.snr_per_tone_q2[k];
    }
    return s;
}

} // namespace spldsl::g992

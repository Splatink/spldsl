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
    bool role_changed = (cfg.is_atu_c != cfg_.is_atu_c) ||
                        (cfg.rx_subnyquist_276k != cfg_.rx_subnyquist_276k) ||
                        (cfg.admin_up != cfg_.admin_up);
    cfg_ = cfg;
    if (role_changed) {
        build_reverb_patterns();
        reset();
    }
}

void G992Modem::build_reverb_patterns() {
    std::memset(reverb_tx_, 0, sizeof(reverb_tx_));
    std::memset(reverb_rx_, 0, sizeof(reverb_rx_));

    // ITU-T G.992.2 Section 10.2: REVERB assigns 4-QAM points from the 9-bit PRBS (x^9 + x^4 + 1)
    // to every tone index 0..N/2-1, keeping only active band tones non-zero.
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
}

void G992Modem::reset() {
    uint32_t tx_fs = cfg_.is_atu_c ? kDsSampleRateHz : kUsSampleRateHz;
    // Use 480 kHz for G.994.1 RX when rx_subnyquist_276k or on Pico hardware (65 kHz separation from local TX).
    // Note: pass 480 kHz on ATU-C too when on Pico hardware (PICO_ON_DEVICE).
#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
    uint32_t g994_rx_fs = 480000u;
#else
    uint32_t g994_rx_fs = cfg_.is_atu_c ? kUsSampleRateHz : (cfg_.rx_subnyquist_276k ? 480000u : kDsSampleRateHz);
#endif
    g994_mod_.init(cfg_.is_atu_c, tx_fs);
    g994_demod_.init(cfg_.is_atu_c, g994_rx_fs);
    g994_session_.init(cfg_.is_atu_c);

    std::memset(last_tx_276k_, 0, sizeof(last_tx_276k_));
    std::memset(last_tx_full_, 0, sizeof(last_tx_full_));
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
    tx_bytes_per_sym_ = 0;
    rx_bytes_per_sym_ = 0;
    rs_r_ = cfg_.rs_parity_bytes;
    sf_sym_tx_ = 0;
    sf_sym_rx_ = 0;
    tx_crc8_ = 0;
    rx_crc8_ = 0;
    sf_tx_total_ = 0;
    sf_rx_total_ = 0;
    crc8_errors_ = 0;
    rs_corrected_ = 0;
    rs_uncorr_ = 0;
    los_syms_ = 0;
    avg_snr_db_ = 0.0f;
    avg_atten_db_ = 0.0f;
    speedtest_active_ = false;
    speedtest_tx_bytes_ = 0;
    speedtest_rx_bytes_ = 0;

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
        medley_prbs_tx_.reset();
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
        medley_prbs_rx_.reset();
        medley_syms_rx_ = 0;
        std::memset(medley_h_acc_, 0, sizeof(medley_h_acc_));
        std::memset(medley_h_z3_, 0, sizeof(medley_h_z3_));
        std::memset(medley_h_z4_, 0, sizeof(medley_h_z4_));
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
    out[4] = cfg_.rx_subnyquist_276k ? 0x01u : 0x00u;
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
    // ITU-T G.992.2 C-B&G / R-B&G: sends our computed RX bit-loading table (b_i: 4 bits)
    // and fine gain (g_i: 12 bits) for each tone the peer will transmit to us!
    // Compact encoding for tones [rx_first..rx_last]:
    // Actually, for full ITU-T G.992.2 symmetry, transmit 16 bits per tone for tones 0..rx_num_tones-1
    // (128 tones for R-B&G? That's 2048 bits = 0.5 s; 32 tones for C-B&G = 512 bits = 0.126 s).
    // Wait: to keep symmetric exchange duration aligned between ATU-C (32 tones) and ATU-R (128 tones),
    // send 128 tones * 4 bits = 512 bits (b_i only) or 32 tones * 16 bits = 512 bits!
    // Even better: send full 4-bit b_i for all 128 tone slots = 512 bits (64 bytes) on both sides
    // (tones 32..127 zero on C-B&G), taking exact 512 DMT symbols (126 ms) on both sides!
    std::memset(out, 0, 64);
    for (size_t k = 0; k < kDsNumTones; ++k) {
        uint8_t b = (k < rx_num_tones()) ? (bits_rx_[k] & 0x0Fu) : 0u;
        if ((k & 1u) == 0) out[k / 2] = b;
        else out[k / 2] |= static_cast<uint8_t>(b << 4);
    }
    out_bits = 512;
}

void G992Modem::parse_bg_msg(const uint8_t* bits, size_t num_bits) {
    if (num_bits < 512) return;
    std::memset(bits_tx_, 0, sizeof(bits_tx_));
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

size_t G992Modem::step_g994_baud(const int16_t* rx_samples, size_t rx_count,
                                 int16_t* out_tx_q15, size_t max_tx) {
    if (state_ != InitState::G994_Handshake) {
        size_t n = std::min(g994_mod_.samples_per_baud(), max_tx);
        std::memset(out_tx_q15, 0, n * sizeof(int16_t));
        return n;
    }

    auto rx_res = g994_demod_.process_baud(rx_samples, rx_count);
    bool tx_silent = true;
    bool tx_flip = false;
    g994_session_.step_baud(rx_res, tx_silent, tx_flip);

    size_t written = g994_mod_.synthesize_baud(tx_silent, tx_flip, out_tx_q15, max_tx);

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
        real_ifft_256(tones, body, 60000.0f);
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
    // Remove per-symbol DC bias (32-bit fast sum; 68/272 samples fit easily in int32_t).
    int32_t dc_sum = 0;
    for (size_t i = 0; i < n_copy; ++i) dc_sum += rx_samples[i];
    int32_t dc = (n_copy == 68) ? ((dc_sum * 482) >> 15) : ((n_copy > 0) ? (dc_sum / static_cast<int32_t>(n_copy)) : 0);
    for (size_t i = 0; i < n_copy; ++i) {
        int32_t v = static_cast<int32_t>(rx_samples[i]) - dc;
        if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
        cleaned[i] = static_cast<int16_t>(v);
    }

    if (cfg_.echo_cancel_enabled) {
        // Train echo canceller cleanly during dedicated half-duplex Pilot1 windows:
        // - ATU-C trains during Pilot1 symbols 0..31 (while ATU-R is silent).
        // - ATU-R trains during Pilot1 symbols 32..63 (while ATU-C sends only Tone 64 pilot).
        // Freeze weights afterwards for zero LMS misadjustment in Reverb1/Medley/Showtime!
        bool adapt = false;
        if (tx_state_ == InitState::Pilot1) {
            adapt = cfg_.is_atu_c ? (tx_syms_ < kPilot1Syms / 2) : (tx_syms_ >= kPilot1Syms / 2);
        }
        if (n_copy >= kDsSymLen && !cfg_.is_atu_c && !cfg_.rx_subnyquist_276k) {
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

    if (n_copy >= kDsSymLen && !cfg_.is_atu_c && !cfg_.rx_subnyquist_276k) {
        // Full-rate 1.104 MHz downstream receiver (256-pt FFT, bins 0..127).
        real_fft_256(cleaned + kDsCp, out_tones);
    } else if (n_copy >= kUsSymLen) {
        // 276 kHz receiver (64-pt FFT, bins 0..31).
        ComplexF bins[kUsNumTones] = {};
        real_fft_64(cleaned + kUsCp, bins);

        if (cfg_.is_atu_c) {
            // ATU-C receives Upstream directly in Zone 1 (tones 0..31).
            std::memcpy(out_tones, bins, sizeof(bins));
        } else {
            // RP2040 ATU-R receives Downstream tones 33..63 in Zone 2 (conjugate-flipped: bin b <-> tone 64 - b).
            for (size_t b = 1; b < kUsNumTones; ++b) {
                size_t ds_tone = 64 - b;
                out_tones[ds_tone] = {bins[b].re, -bins[b].im};
            }
        }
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
    if (max_tx < sym_len) return 0;

    if (state_ == InitState::Offline || state_ == InitState::G994_Handshake) {
        std::memset(out_tx_q15, 0, sym_len * sizeof(int16_t));
        return sym_len;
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

    // Helper: demodulate 1-bit/symbol initialization message bit across all active RX tones.
    auto demod_init_bit = [&]() -> uint8_t {
        float dot = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            float yr = rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im;
            float yi = rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re;
            dot += yr * reverb_rx_[k].re + yi * reverb_rx_[k].im;
        }
        return (dot < 0.0f) ? 1u : 0u;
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
            // Once peer's REVERB arrives (non-zero band energy), train H[k] & FEQ, then watch for SEGUE1!
            float e = rx_band_energy();
            if (e > 5000.0f) {
                if (rx_feq_valid_ && check_segue_detected()) {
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
            ComplexF exp_rx[kDsNumTones] = {};
            for (size_t k = 0; k < rx_num_tones(); ++k) {
                exp_rx[k] = medley_prbs_rx_.next_4qam();
            }
            // First half of MEDLEY: orthogonal PRBS correlation estimates exact alias-free H[k]
            // (and Zone 3/4 channel responses on RP2040 276 kHz receiver so we can cancel them in 2nd half!).
            if (medley_syms_rx_ < kMedleySyms / 2) {
                if (cfg_.rx_subnyquist_276k && !cfg_.is_atu_c) {
                    // Joint 3-zone NLMS (Zone 2 = 64-b, Zone 3 = 64+b, Zone 4 = 128-b):
                    // |z2|^2 = |z3|^2 = |z4|^2 = 1 -> total norm = 3.0; converges to <-50 dB in 256 syms!
                    constexpr float kStep = 0.20f / 3.0f;
                    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                        if (k == rx_pilot_tone()) continue;
                        size_t b = 64 - k;
                        ComplexF z2 = exp_rx[k];
                        ComplexF z3 = {exp_rx[64 + b].re, -exp_rx[64 + b].im};
                        ComplexF z4 = exp_rx[128 - b];
                        float yr = (medley_h_acc_[k].re * z2.re - medley_h_acc_[k].im * z2.im) +
                                   (medley_h_z3_[b].re * z3.re - medley_h_z3_[b].im * z3.im) +
                                   (medley_h_z4_[b].re * z4.re - medley_h_z4_[b].im * z4.im);
                        float yi = (medley_h_acc_[k].re * z2.im + medley_h_acc_[k].im * z2.re) +
                                   (medley_h_z3_[b].re * z3.im + medley_h_z3_[b].im * z3.re) +
                                   (medley_h_z4_[b].re * z4.im + medley_h_z4_[b].im * z4.re);
                        float er = rx_tones[k].re - yr;
                        float ei = rx_tones[k].im - yi;
                        medley_h_acc_[k].re += kStep * (er * z2.re + ei * z2.im);
                        medley_h_acc_[k].im += kStep * (ei * z2.re - er * z2.im);
                        medley_h_z3_[b].re  += kStep * (er * z3.re + ei * z3.im);
                        medley_h_z3_[b].im  += kStep * (ei * z3.re - er * z3.im);
                        medley_h_z4_[b].re  += kStep * (er * z4.re + ei * z4.im);
                        medley_h_z4_[b].im  += kStep * (ei * z4.re - er * z4.im);
                    }
                } else {
                    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                        if (k == rx_pilot_tone()) continue;
                        medley_h_acc_[k].re += rx_tones[k].re * exp_rx[k].re + rx_tones[k].im * exp_rx[k].im;
                        medley_h_acc_[k].im += rx_tones[k].im * exp_rx[k].re - rx_tones[k].re * exp_rx[k].im;
                    }
                }
                ++medley_syms_rx_;
                if (medley_syms_rx_ == kMedleySyms / 2) {
                    float scale = (cfg_.rx_subnyquist_276k && !cfg_.is_atu_c)
                                      ? 1.0f
                                      : (1.0f / static_cast<float>(kMedleySyms / 2));
                    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                        if (k == rx_pilot_tone()) continue;
                        ComplexF hk = {medley_h_acc_[k].re * scale, medley_h_acc_[k].im * scale};
                        h_est_[k] = hk;
                        float mag2 = hk.re * hk.re + hk.im * hk.im;
                        if (mag2 > 1e-3f) {
                            feq_showtime_[k] = {hk.re / mag2, -hk.im / mag2};
                        }
                    }
                }
            } else {
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    if (k == rx_pilot_tone()) continue;
                    ComplexF rk = rx_tones[k];
                    if (cfg_.rx_subnyquist_276k && !cfg_.is_atu_c) {
                        // Cancel known aliased Zone 3 & Zone 4 MEDLEY tones to measure true Showtime SNR!
                        size_t b = 64 - k;
                        ComplexF z3 = {exp_rx[64 + b].re, -exp_rx[64 + b].im};
                        ComplexF z4 = exp_rx[128 - b];
                        rk.re -= (medley_h_z3_[b].re * z3.re - medley_h_z3_[b].im * z3.im) +
                                 (medley_h_z4_[b].re * z4.re - medley_h_z4_[b].im * z4.im);
                        rk.im -= (medley_h_z3_[b].re * z3.im + medley_h_z3_[b].im * z3.re) +
                                 (medley_h_z4_[b].re * z4.im + medley_h_z4_[b].im * z4.re);
                    }
                    float yr = rk.re * feq_showtime_[k].re - rk.im * feq_showtime_[k].im;
                    float yi = rk.re * feq_showtime_[k].im + rk.im * feq_showtime_[k].re;
                    float er = yr - exp_rx[k].re;
                    float ei = yi - exp_rx[k].im;
                    snr_acc_sig_[k] += exp_rx[k].re * exp_rx[k].re + exp_rx[k].im * exp_rx[k].im;
                    snr_acc_err_[k] += er * er + ei * ei;
                }
                ++medley_syms_rx_;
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
            for (size_t k = 0; k < tx_num_tones(); ++k) {
                ComplexF pt = medley_prbs_tx_.next_4qam();
                if (k >= tx_first_tone() && k <= tx_last_tone()) {
                    tx_tones[k] = pt;
                }
            }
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

    if (state_ != InitState::Showtime && (tx_syms_ > kMaxInitSyms || rx_syms_ > kMaxInitSyms)) {
        retrain();
    }

    synthesize_dmt_tx(tx_tones, true, out_tx_q15);
    return sym_len;
}

void SPLDSL_RAM_FUNC(G992Modem::encode_showtime_symbol)(ComplexF* tones) {
    // Symbol 68 of each 69-symbol superframe is the ITU-T G.992.2 Sync symbol (REVERB 4-QAM).
    if (sf_sym_tx_ == kSuperframeDataSyms) {
        for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
            tones[k] = reverb_tx_[k];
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
            } else if (speedtest_active_) {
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

    // Map scrambled codeword bits onto active DMT tones according to negotiated bits_tx_[k].
    size_t bit_pos = 0;
    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
        if (k == tx_pilot_tone()) {
            tones[k] = {1.0f, 0.0f}; // Unmodulated pilot tone (Tone 64 DS / Tone 16 US)
            continue;
        }
        uint8_t nb = bits_tx_[k];
        if (nb < kMinToneBits) continue;
        uint16_t sym_bits = 0;
        for (uint8_t b = 0; b < nb; ++b) {
            size_t idx = bit_pos++;
            uint8_t bit = (idx / 8 < total_bytes) ? static_cast<uint8_t>((cw[idx / 8] >> (idx % 8)) & 1u) : 0u;
            sym_bits |= static_cast<uint16_t>(bit << b);
        }
        ComplexF pt = qam_encode(nb, sym_bits);
        float g = static_cast<float>(gain_tx_[k]) / static_cast<float>(kNominalGainQ11);
        tones[k] = {pt.re * g, pt.im * g};
    }

    ++sf_sym_tx_;
}

void SPLDSL_RAM_FUNC(G992Modem::decode_showtime_symbol)(const ComplexF* rx_tones) {
    // Symbol 68 is the Sync symbol: use it to gently refresh feq_showtime_ and check for LOS!
    if (sf_sym_rx_ == kSuperframeDataSyms) {
        float sig_e = 0.0f;
        for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
            if (k == rx_pilot_tone()) continue;
            float hr = rx_tones[k].re * reverb_rx_[k].re + rx_tones[k].im * reverb_rx_[k].im;
            float hi = rx_tones[k].im * reverb_rx_[k].re - rx_tones[k].re * reverb_rx_[k].im;
            sig_e += hr * hr + hi * hi;
            if (!cfg_.rx_subnyquist_276k) {
                const float alpha = 0.05f;
                h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
                h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
                float mag2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                if (mag2 > 1e-3f) {
                    feq_showtime_[k] = {h_est_[k].re / mag2, -h_est_[k].im / mag2};
                }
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

    // Demap QAM constellations using 1-tap FEQ.
    uint8_t cw[128] = {};
    size_t bit_pos = 0;
    float err_sum = 0.0f;
    size_t active_cnt = 0;

    for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
        if (k == rx_pilot_tone()) continue;
        uint8_t nb = bits_rx_[k];
        if (nb < kMinToneBits) continue;
        float yr = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
        float yi = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
        float err_sq = 0.0f;
        uint16_t sym_bits = qam_decode(nb, {yr, yi}, &err_sq);
        err_sum += err_sq;
        ++active_cnt;

        for (uint8_t b = 0; b < nb; ++b) {
            size_t idx = bit_pos++;
            if (idx / 8 < total_bytes && ((sym_bits >> b) & 1u)) {
                cw[idx / 8] |= static_cast<uint8_t>(1u << (idx % 8));
            }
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
        uint16_t seq = static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8);
        size_t len = std::min<size_t>(p[3], kAtmPayloadBytes - 4);
        // Send ACK back over ATM PVC 0/35.
        uint8_t ack_pay[kAtmPayloadBytes] = {};
        ack_pay[0] = static_cast<uint8_t>(AtmUserTag::TextAck);
        ack_pay[1] = p[1];
        ack_pay[2] = p[2];
        enqueue_user_cell(ack_pay);

        if (rx_cb_) {
            size_t n = make_ble_text_packet(seq, p + 4, len, out_pkt, sizeof(out_pkt));
            if (n > 0) rx_cb_(out_pkt, n, rx_user_);
        }
    } else if (tag == AtmUserTag::TextAck) {
        uint16_t seq = static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8);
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
    }
}

bool G992Modem::enqueue_user_cell(const uint8_t payload[kAtmPayloadBytes]) {
    size_t next = (user_tx_head_ + 1) % kUserCellQueueDepth;
    if (next == user_tx_tail_) return false;
    std::memcpy(user_tx_q_[user_tx_head_], payload, kAtmPayloadBytes);
    user_tx_head_ = next;
    return true;
}

void G992Modem::on_host_tx_write(const uint8_t* data, size_t len, uint64_t /*now_us*/) {
    if (!data || len < 1) return;
    BleMsgType type = static_cast<BleMsgType>(data[0]);
    if (type == BleMsgType::Text && len >= 4) {
        uint8_t pay[kAtmPayloadBytes] = {};
        pay[0] = static_cast<uint8_t>(AtmUserTag::Text);
        pay[1] = data[1];
        pay[2] = data[2];
        size_t tlen = std::min<size_t>(len - 3, kAtmPayloadBytes - 4);
        pay[3] = static_cast<uint8_t>(tlen);
        std::memcpy(pay + 4, data + 3, tlen);
        enqueue_user_cell(pay);
    } else if (type == BleMsgType::Ping && len >= 2) {
        last_ping_id_ = data[1];
        uint8_t pay[kAtmPayloadBytes] = {};
        pay[0] = static_cast<uint8_t>(AtmUserTag::PingReq);
        pay[1] = data[1];
        enqueue_user_cell(pay);
    } else if (type == BleMsgType::SpeedTest && len >= 2) {
        speedtest_active_ = (data[1] != 0);
        if (speedtest_active_) {
            speedtest_tx_bytes_ = 0;
            speedtest_rx_bytes_ = 0;
        }
    } else if (type == BleMsgType::Config && len >= 2) {
        if (data[1] == 1) {
            retrain();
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
    else if (state_ == InitState::Showtime) t.link_state = LinkState::Showtime;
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

    for (size_t k = 0; k < kDsNumTones; ++k) {
        t.bits_tx[k] = bits_tx_[k];
        t.bits_rx[k] = bits_rx_[k];
        if (bits_tx_[k] >= kMinToneBits) ++t.tx_active_tones;
        if (bits_rx_[k] >= kMinToneBits) ++t.rx_active_tones;
        if (bits_rx_[k] > t.max_mod_bits) t.max_mod_bits = bits_rx_[k];
        int q2 = static_cast<int>(std::lround(snr_db_tone_[k] * 4.0f));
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
    s.tx_frames_total = t.superframes_tx;
    s.rx_frames_total = t.superframes_rx;
    std::memcpy(s.scope, last_scope_, sizeof(s.scope));
    std::memcpy(s.spectrum, last_spectrum_, sizeof(s.spectrum));

    // Map first 32 tones of our active RX band into the 32-bin CLI telemetry snapshot.
    size_t f0 = rx_first_tone();
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        size_t k = f0 + i;
        if (k < kDsNumTones) {
            s.bits_per_tone[i] = t.bits_rx[k];
            s.snr_per_tone[i] = t.snr_per_tone_q2[k];
        }
    }
    return s;
}

} // namespace spldsl::g992

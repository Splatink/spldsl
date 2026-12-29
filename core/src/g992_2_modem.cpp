#include "spldsl/g992_2_modem.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl::g992 {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr uint32_t kMedleySymbols = 16384;
constexpr float kEnergyOn = 1.0e7f;
constexpr float kEnergyOff = 1.0e6f;

uint8_t bit_reverse8(uint8_t v) {
    v = static_cast<uint8_t>((v & 0xF0u) >> 4 | (v & 0x0Fu) << 4);
    v = static_cast<uint8_t>((v & 0xCCu) >> 2 | (v & 0x33u) << 2);
    v = static_cast<uint8_t>((v & 0xAAu) >> 1 | (v & 0x55u) << 1);
    return v;
}

void pack_crc16_bytes(uint16_t crc, uint8_t out[2]) {
    out[0] = out[1] = 0;
    for (int i = 0; i < 16; ++i) {
        uint8_t bit = static_cast<uint8_t>((crc >> (15 - i)) & 1u);
        out[i / 8] |= static_cast<uint8_t>(bit << (i % 8));
    }
}

uint16_t unpack_crc16_bytes(const uint8_t in[2]) {
    uint16_t crc = 0;
    for (int i = 0; i < 16; ++i) {
        uint8_t bit = static_cast<uint8_t>((in[i / 8] >> (i % 8)) & 1u);
        crc = static_cast<uint16_t>((crc << 1) | bit);
    }
    return crc;
}

void bytes_to_bits_lsb(const uint8_t* bytes, size_t nbytes, uint8_t* bits) {
    for (size_t i = 0; i < nbytes; ++i)
        for (int b = 0; b < 8; ++b)
            bits[i * 8 + b] = static_cast<uint8_t>((bytes[i] >> b) & 1u);
}

void bits_to_bytes_lsb(const uint8_t* bits, size_t nbits, uint8_t* bytes) {
    const size_t nbytes = (nbits + 7) / 8;
    std::memset(bytes, 0, nbytes);
    for (size_t i = 0; i < nbits; ++i)
        if (bits[i] & 1u) bytes[i / 8] |= static_cast<uint8_t>(1u << (i % 8));
}

void set_field_bits(uint8_t* bits, int lsb_index, int width, uint32_t value) {
    for (int i = 0; i < width; ++i)
        bits[lsb_index + i] = static_cast<uint8_t>((value >> i) & 1u);
}

uint32_t get_field_bits(const uint8_t* bits, int lsb_index, int width) {
    uint32_t v = 0;
    for (int i = 0; i < width; ++i)
        v |= static_cast<uint32_t>(bits[lsb_index + i] & 1u) << i;
    return v;
}

void set_packed_bit(uint8_t* buf, uint32_t idx, uint8_t bit) {
    if (bit & 1u) buf[idx / 8] |= static_cast<uint8_t>(1u << (idx % 8));
}

uint8_t get_packed_bit(const uint8_t* buf, uint32_t idx) {
    return static_cast<uint8_t>((buf[idx / 8] >> (idx % 8)) & 1u);
}

uint8_t rate_pattern_from_option(uint8_t opt) {
    // Table 37/39/41: option 1 -> 00010001 (0x11), option 2 -> 0x22, etc.
    switch (opt) {
        case 0: return 0x11;
        case 1: return 0x22;
        case 2: return 0x44;
        case 3: return 0x88;
        default: return 0x00;
    }
}

int option_from_rate_pattern(uint8_t pattern) {
    if (pattern == 0x11) return 0;
    if (pattern == 0x22) return 1;
    if (pattern == 0x44) return 2;
    if (pattern == 0x88) return 3;
    return -1;
}

uint8_t clamp_bits_cap(uint8_t v) {
    if (v < kMinToneBits) return kMinToneBits;
    if (v > kMaxToneBits) return kMaxToneBits;
    return v;
}

uint8_t snr_to_bits(float snr_db, uint8_t target_margin_db, uint8_t max_bits) {
    float eff = snr_db - static_cast<float>(target_margin_db);
    static constexpr float kThresh[9] = {
        0.0f, 0.0f, 8.0f, 11.0f, 14.0f, 17.0f, 20.5f, 24.0f, 28.0f
    };
    uint8_t best = 0;
    uint8_t cap = std::min<uint8_t>(max_bits, kMaxToneBits);
    for (uint8_t b = kMinToneBits; b <= cap; ++b)
        if (eff >= kThresh[b]) best = b;
    return best;
}

} // namespace

const char* init_state_name(InitState s) {
    switch (s) {
        case InitState::Offline:        return "Offline";
        case InitState::G994_Handshake: return "G.994.1 Handshake";
        case InitState::Quiet2:         return "QUIET2";
        case InitState::Pilot1:         return "PILOT1";
        case InitState::Pilot1A:        return "PILOT1A";
        case InitState::Quiet3A:        return "QUIET3A";
        case InitState::Reverb1:        return "REVERB1";
        case InitState::Pilot2:         return "PILOT2";
        case InitState::Ect:            return "ECT";
        case InitState::Reverb2:        return "REVERB2";
        case InitState::Quiet5:         return "QUIET5";
        case InitState::Pilot3:         return "PILOT3";
        case InitState::Reverb3:        return "REVERB3";
        case InitState::Segue1:         return "SEGUE1";
        case InitState::Rates1:         return "RATES1";
        case InitState::Crc1:           return "CRC1";
        case InitState::Msg1:           return "MSG1";
        case InitState::Crc2:           return "CRC2";
        case InitState::Medley:         return "MEDLEY";
        case InitState::Reverb4:        return "REVERB4";
        case InitState::Segue2:         return "SEGUE2";
        case InitState::RatesRA:        return "RATES-RA";
        case InitState::CrcRA1:         return "CRC-RA1";
        case InitState::MsgRA:          return "MSG-RA";
        case InitState::CrcRA2:         return "CRC-RA2";
        case InitState::ReverbRA:       return "REVERB-RA";
        case InitState::Msg2:           return "MSG2";
        case InitState::Crc3:           return "CRC3";
        case InitState::Rates2:         return "RATES2";
        case InitState::Crc4:           return "CRC4";
        case InitState::BG:             return "B&G";
        case InitState::Crc5:           return "CRC5";
        case InitState::Reverb5:        return "REVERB5";
        case InitState::SegueRA:        return "SEGUE-RA";
        case InitState::Segue3:         return "SEGUE3";
        case InitState::Segue4:         return "SEGUE4";
        case InitState::Segue5:         return "SEGUE5";
        case InitState::Showtime:       return "Showtime";
        default:                        return "Unknown";
    }
}

void G992Modem::init(const G992Config& cfg, HostRxCallback rx_cb, void* rx_user) {
    cfg_ = cfg;
    rx_cb_ = rx_cb;
    rx_user_ = rx_user;
    reset();
}

void G992Modem::set_config(const G992Config& cfg) {
    bool role_changed = cfg.medley_cache != cfg_.medley_cache ||
                        cfg.medley_capacity != cfg_.medley_capacity ||
                        (cfg.rx_414k != cfg_.rx_414k) || (cfg.is_atu_c != cfg_.is_atu_c) ||
                        (cfg.admin_up != cfg_.admin_up);
    bool profile_changed = (cfg.target_snr_margin_db != cfg_.target_snr_margin_db) ||
                           (cfg.max_bits_per_tone != cfg_.max_bits_per_tone) ||
                           (cfg.rs_parity_bytes != cfg_.rs_parity_bytes);
    cfg_ = cfg;
    if (role_changed || profile_changed) reset();
}

void G992Modem::build_reverb_patterns() {
    std::memset(reverb_tx_, 0, sizeof(reverb_tx_));
    std::memset(reverb_rx_, 0, sizeof(reverb_rx_));
    const size_t tf = tx_first_tone(), tl = tx_last_tone();
    const size_t rf = rx_first_tone(), rl = rx_last_tone();
    if (cfg_.is_atu_c) {
        g992_ds_sync_symbol(reverb_tx_, false, true, tf, tl);
        g992_us_sync_symbol(reverb_rx_, false, true, rf, rl);
    } else {
        g992_us_sync_symbol(reverb_tx_, false, true, tf, tl);
        g992_ds_sync_symbol(reverb_rx_, false, true, rf, rl);
    }
    build_showtime_sync_expected();
    if (cfg_.rx_414k) {
        for (size_t k = 0; k < kRx414NumTones; ++k) {
            float angle = kTwoPi * static_cast<float>(k) / static_cast<float>(kRx414FftN);
            sample_phase_[k] = {std::cos(angle), std::sin(angle)};
        }
        // Time-domain I/Q analytic reference for the repeated sync/REVERB pattern at 414 kHz
        // so CP acquisition is phase-invariant even at 160-203 kHz where fractional delay shifts phase.
        const size_t rf = rx_first_tone(), rl = rx_last_tone();
        for (size_t n = 0; n < kRx414FftN; ++n) {
            double acc_i = 0.0, acc_q = 0.0;
            for (size_t k = rf; k <= rl; ++k) {
                if (k == rx_pilot_tone()) continue;
                ComplexF e = reverb_rx_[k];
                double ang = 6.283185307179586 * static_cast<double>(k * n) / kRx414FftN;
                double cs = std::cos(ang), sn = std::sin(ang);
                acc_i += 2.0 * (static_cast<double>(e.re) * cs - static_cast<double>(e.im) * sn);
                acc_q += 2.0 * (static_cast<double>(e.re) * sn + static_cast<double>(e.im) * cs);
            }
            long vi = std::lround(acc_i * 256.0);
            long vq = std::lround(acc_q * 256.0);
            if (vi > 32767) vi = 32767; else if (vi < -32767) vi = -32767;
            if (vq > 32767) vq = 32767; else if (vq < -32767) vq = -32767;
            sync_ref_414_[n] = static_cast<int16_t>(vi);
            sync_ref_414_q_[n] = static_cast<int16_t>(vq);
        }
    }
}

void G992Modem::build_showtime_sync_expected() {
    std::memset(showtime_sync_rx_, 0, sizeof(showtime_sync_rx_));
    const size_t rf = rx_first_tone(), rl = rx_last_tone();
    if (cfg_.is_atu_c) {
        g992_us_sync_symbol(showtime_sync_rx_, false, true, rf, rl);
    } else {
        g992_ds_sync_symbol(showtime_sync_rx_, false, true, rf, rl);
    }
}

void G992Modem::build_rate_options() {
    const bool narrow = narrow_profile();
    const uint8_t max_bits = clamp_bits_cap(cfg_.max_bits_per_tone);
    size_t ds_tones = 0, us_tones = 0;
    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k)
        if (k != tx_pilot_tone()) ++ds_tones;
    for (size_t k = 7; k <= (narrow ? kRx414UsLastTone : kUsLastTone); ++k)
        ++us_tones;
    const size_t ds_cap_bytes = (ds_tones * max_bits) / 8;
    const size_t us_cap_bytes = (us_tones * max_bits) / 8;
    uint8_t r_req = cfg_.rs_parity_bytes;
    if (!(r_req == 0 || r_req == 4 || r_req == 8 || r_req == 16)) r_req = 4;

    uint8_t ds_des[4];
    uint8_t us_des[4];
    if (narrow) {
        ds_des[0] = 3; ds_des[1] = 2; ds_des[2] = 2; ds_des[3] = 2;
        us_des[0] = 3; us_des[1] = 2; us_des[2] = 1; us_des[3] = 1;
    } else {
        ds_des[0] = 32; ds_des[1] = 16; ds_des[2] = 8; ds_des[3] = 4;
        us_des[0] = 8;  us_des[1] = 6;  us_des[2] = 4; us_des[3] = 2;
    }
    uint8_t min_ds = 2, min_us = 1;
    uint8_t r_ds = r_req, r_us = r_req;
    if (ds_cap_bytes < static_cast<size_t>(min_ds + 1 + r_ds)) r_ds = 0;
    if (us_cap_bytes < static_cast<size_t>(min_us + 1 + r_us)) r_us = 0;
    size_t max_ds_bi = ds_cap_bytes > (1 + r_ds) ? ds_cap_bytes - 1 - r_ds : 0;
    size_t max_us_bi = us_cap_bytes > (1 + r_us) ? us_cap_bytes - 1 - r_us : 0;
    if (max_ds_bi > 255) max_ds_bi = 255;
    if (max_us_bi > 255) max_us_bi = 255;
    if (max_ds_bi < min_ds) max_ds_bi = min_ds;
    if (max_us_bi < min_us) max_us_bi = min_us;

    for (int i = 0; i < 4; ++i) {
        RateOption& o = rates_c1_[i];
        o.ds_bi = static_cast<uint8_t>(std::min<size_t>(ds_des[i], max_ds_bi));
        o.us_bi = static_cast<uint8_t>(std::min<size_t>(us_des[i], max_us_bi));
        if (o.ds_bi < min_ds) o.ds_bi = min_ds;
        if (o.us_bi < min_us) o.us_bi = min_us;
        o.r_ds = r_ds; o.s_ds = 1; o.i_ds = 1;
        o.r_us = r_us; o.s_us = 1; o.i_us = 1;
        rates_cra_[i] = o;
    }
    sel_ds_opt_ = 0;
    sel_us_opt_ = 0;
}

void G992Modem::init_rx_frontend() {
    std::memset(rx_hist_, 0, sizeof(rx_hist_));
    std::memset(raw_hist_, 0, sizeof(raw_hist_));
    std::memset(fir_hist_, 0, sizeof(fir_hist_));
    std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
    rx_sym_offset_ = rx_cp_ ? 6 : 0;
    cp_acquire_syms_ = 0;
    cp_train_syms_ = 0;
    cp_locked_ = false;
    cp_track_init_ = false;
    diag_cp_offset = 0;
}

void G992Modem::reset() {
    handshake_silent_ = true;
    g994_mod_.init(cfg_.is_atu_c);
    g994_demod_.init(cfg_.is_atu_c);
    g994_session_.init(cfg_.is_atu_c);

    tx_cp_ = false;
    rx_cp_ = false;
    c_reverb1_seen_ = false;
    c_sync_timer_ = 0;
    c_state_syms_ = 0;
    c_phase_ = CPhase::None;
    r_phase_ = RPhase::None;
    r_rx_phase_ = RPhase::None;
    r_phase_syms_ = 0;
    r_rx_syms_ = 0;
    tx_syms_ = rx_syms_ = 0;
    r_pilot1_seen_ = false;
    have_r_crc_ra2_ = have_r_crc4_ = have_r_crc5_ = false;
    have_c_crc2_ = have_c_crc_ra2_ = have_c_crc5_ = false;
    have_c_crc3_seg_ = false;
    r_tx_reverb_ra_hold_ = r_tx_reverb5_hold_ = false;
    c_tx_reverb4_hold_ = c_tx_reverb_ra_hold_ = c_tx_reverb5_hold_ = false;
    r_tx_msg_len_ = r_tx_msg_pos_ = 0;
    msg_stage_ = 0;
    msg_symbol_index_ = 0;
    msg_error_ = false;
    init_crc_pass_ = 0;
    init_crc_fail_ = 0;
    diag_corr_ = 0.0f;
    diag_preamble_ok_ = 0;
    c_rx_bg_stage_ = r_rx_bg_stage_ = 0;

    std::memset(fir_hist_, 0, sizeof(fir_hist_));
    std::memset(raw_hist_, 0, sizeof(raw_hist_));
    std::memset(last_tx_414_, 0, sizeof(last_tx_414_));
    tx_cache_kind_ = 0;
    tx_cache_cp_ = false;
    reverb_cache_valid_[0] = false;
    reverb_cache_valid_[1] = false;
    tx_sync_sign_ = 0;
    last_tx_414_len_ = 0;
    dc_est_ = 0.0f;
    std::memset(h_est_, 0, sizeof(h_est_));
    std::memset(feq_, 0, sizeof(feq_));
    std::memset(feq_showtime_, 0, sizeof(feq_showtime_));
    std::memset(timing_ref_, 0, sizeof(timing_ref_));
    std::memset(medley_h_acc_, 0, sizeof(medley_h_acc_));
    std::memset(medley_h_, 0, sizeof(medley_h_));
    std::memset(snr_acc_sig_, 0, sizeof(snr_acc_sig_));
    std::memset(snr_acc_err_, 0, sizeof(snr_acc_err_));
    std::memset(snr_db_tone_, 0, sizeof(snr_db_tone_));
    std::memset(bits_tx_, 0, sizeof(bits_tx_));
    std::memset(bits_rx_, 0, sizeof(bits_rx_));
    for (size_t k = 0; k < kDsNumTones; ++k) {
        gain_tx_[k] = kNominalGainQ11;
        gain_rx_[k] = kNominalGainQ11;
    }
    gsync_tx_ = gsync_rx_ = kNominalGainQ11;
    k_tx_ = k_rx_ = 1;
    r_tx_ = r_rx_ = 4;
    bits_per_sym_tx_ = bits_per_sym_rx_ = 0;
    bytes_per_sym_tx_ = bytes_per_sym_rx_ = 0;
    tx_params_ready_ = rx_params_ready_ = false;
    sf_sym_tx_ = sf_sym_rx_ = 0;
    tx_scram_.reset();
    rx_scram_.reset();
    tx_crc_running_ = tx_crc_prev_ = 0;
    rx_crc_running_ = rx_crc_expected_next_ = 0;
    rx_have_prev_crc_ = false;
    rx_showtime_locked_ = false;
    rx_sync_fail_ = 0;
    tx_sf_index_ = 0;
    atm_tx_scram_.reset();
    atm_rx_delin_.reset();
    tx_atm_pos_ = kAtmCellBytes;
    user_tx_head_ = user_tx_tail_ = user_tx_count_ = 0;
    std::memset(snr_db_tone_, 0, sizeof(snr_db_tone_));
    sf_tx_total_ = sf_rx_total_ = 0;
    unsynced_frames_ = 0;
    crc8_errors_ = rs_corrected_ = rs_uncorr_ = 0;
    los_syms_ = 0;
    avg_snr_db_ = avg_atten_db_ = 0;
    std::memset(last_scope_, 0, sizeof(last_scope_));
    std::memset(last_spectrum_, 0, sizeof(last_spectrum_));
    drift_per_symbol_ = timing_error_ = 0;
    medley_rx_index_ = medley_total_ = 0;
    tdec_.reset();
    if (speedtest_state_ == SpeedTestState::Running) {
        speedtest_state_ = SpeedTestState::LinkLost;
        speedtest_link_lost_ = true;
    }
    speedtest_tx_bytes_ = speedtest_rx_bytes_ = 0;
    speedtest_peer_start_ = speedtest_peer_stop_ = false;
    speedtest_end_us_ = 0;
    arq_clear_inflight(/*requeue=*/true);
    rx_text_len_ = 0;
    rx_text_next_frag_ = 0;
    rx_text_seq_ = 0xFFFF;
    last_rx_text_seq_ = 0xFFFF;

    build_reverb_patterns();
    // Precompute the 511 MEDLEY TX waveforms into the caller-supplied SRAM cache
    // so MEDLEY runs in ~1.5 us/symbol instead of running an IFFT on every symbol.
    if (cfg_.medley_cache && narrow_profile()) {
        const size_t n_fft = cfg_.is_atu_c ? kDsFftN : kUsFftN;
        if (cfg_.medley_capacity >= 511u * n_fft) {
            const bool saved_cp = tx_cp_;
            tx_cp_ = false;
            const size_t tf = tx_first_tone(), tl = tx_last_tone();
            ComplexF mt[kDsNumTones];
            for (uint32_t m = 0; m < 511u; ++m) {
                if (cfg_.is_atu_c) {
                    std::memset(mt, 0, sizeof(mt));
                    g992_ds_medley_symbol(mt, m, true, tf, tl);
                } else {
                    std::memset(mt, 0, sizeof(mt));
                    g992_us_medley_symbol(mt, m, true, tf, tl);
                }
                synthesize_dmt_tx(mt, cfg_.medley_cache + static_cast<size_t>(m) * n_fft);
            }
            tx_cp_ = saved_cp;
        }
    }
    init_rx_frontend();
    InitState start = cfg_.admin_up ? InitState::G994_Handshake : InitState::Offline;
    enter_tx_state(start);
    enter_rx_state(start);
    update_overall_state();
}

void G992Modem::retrain() { reset(); }

void SPLDSL_RAM_FUNC(G992Modem::update_overall_state)() {
    if (tx_state_ == InitState::Showtime && rx_state_ == InitState::Showtime) {
        state_ = InitState::Showtime;
    } else if (tx_state_ == InitState::Offline || rx_state_ == InitState::Offline) {
        state_ = InitState::Offline;
    } else if (tx_state_ == InitState::G994_Handshake || rx_state_ == InitState::G994_Handshake) {
        state_ = InitState::G994_Handshake;
    } else {
        state_ = (static_cast<uint8_t>(tx_state_) <= static_cast<uint8_t>(rx_state_)) ? tx_state_ : rx_state_;
    }
}

bool G992Modem::rate_uses_cp(InitState st) const {
    if (cfg_.is_atu_c) {
        switch (st) {
            case InitState::Rates1: case InitState::Crc1: case InitState::Msg1: case InitState::Crc2:
            case InitState::Medley: case InitState::Reverb4: case InitState::Segue2:
            case InitState::RatesRA: case InitState::CrcRA1: case InitState::MsgRA: case InitState::CrcRA2:
            case InitState::ReverbRA: case InitState::Msg2: case InitState::Crc3: case InitState::Rates2:
            case InitState::Crc4: case InitState::BG: case InitState::Crc5: case InitState::Reverb5:
            case InitState::SegueRA: case InitState::Segue3: case InitState::Showtime:
                return true;
            default: return false;
        }
    } else {
        switch (st) {
            case InitState::Reverb3: case InitState::Rates1:
            case InitState::Medley: case InitState::Reverb4: case InitState::Segue3:
            case InitState::RatesRA: case InitState::CrcRA1: case InitState::MsgRA: case InitState::CrcRA2:
            case InitState::ReverbRA: case InitState::Msg2: case InitState::Crc3: case InitState::Rates2:
            case InitState::Crc4: case InitState::BG: case InitState::Crc5: case InitState::Reverb5:
            case InitState::Segue4: case InitState::Segue5: case InitState::Showtime:
                return true;
            default: return false;
        }
    }
}

void G992Modem::enter_tx_state(InitState next) {
    tx_state_ = next;
    tx_syms_ = 0;
    tx_cp_ = rate_uses_cp(next);
    update_overall_state();
}

void G992Modem::enter_rx_state(InitState next) {
    rx_state_ = next;
    rx_syms_ = 0;
    update_overall_state();
}

size_t SPLDSL_RAM_FUNC(G992Modem::tx_symbol_samples)() const {
    if (cfg_.is_atu_c) return tx_cp_ ? kDsSymLen : kDsFftN;
    return tx_cp_ ? kUsSymLen : kUsFftN;
}

size_t G992Modem::rx_symbol_samples() const {
    if (cfg_.rx_414k) return rx_cp_ ? kRx414SymLen : kRx414FftN;
    if (cfg_.is_atu_c) return rx_cp_ ? kUsSymLen : kUsFftN;
    return rx_cp_ ? kDsSymLen : kDsFftN;
}

void SPLDSL_RAM_FUNC(G992Modem::synthesize_dmt_tx)(const ComplexF* tones, int16_t* out_tx) {
    const bool narrow = narrow_profile();
    if (cfg_.is_atu_c) {
        const float scale = (cfg_.rx_414k && narrow) ? 360000.0f : 60000.0f;
        if (narrow && cfg_.rx_414k) {
            // Half-rate 128-pt IFFT (64-pt complex core, ~2.5x faster than 256-pt)
            // followed by 2x linear upsampling to 1.104 MHz. All narrowband DS tones
            // (37..47 = 160..203 kHz) lie well below the 276 kHz Nyquist frequency.
            const float half_scale = scale * 0.5f;
            int16_t body128[128];
            real_ifft_128(tones, body128, half_scale);
            if (tones[kDsPilotTone].re != 0.0f) {
                // Tone 64 is exact Nyquist of 552 kHz: cos(pi * n) = (-1)^n.
                const int32_t p = static_cast<int32_t>(tones[kDsPilotTone].re * (half_scale / 64.0f));
                for (size_t i = 0; i < 128; ++i) {
                    int32_t v = body128[i] + ((i & 1u) ? -p : p);
                    if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
                    body128[i] = static_cast<int16_t>(v);
                }
            }
            if (tx_cp_) {
                // Direct 2x linear upsample from [body128[120..127], body128[0..127]] into out_tx[0..271].
                for (size_t i = 0; i < 7; ++i) {
                    int32_t a = body128[120 + i], b = body128[121 + i];
                    out_tx[2 * i] = static_cast<int16_t>(a);
                    out_tx[2 * i + 1] = static_cast<int16_t>((a + b) >> 1);
                }
                {
                    int32_t a = body128[127], b = body128[0];
                    out_tx[14] = static_cast<int16_t>(a);
                    out_tx[15] = static_cast<int16_t>((a + b) >> 1);
                }
                for (size_t i = 0; i < 127; ++i) {
                    int32_t a = body128[i], b = body128[i + 1];
                    out_tx[16 + 2 * i] = static_cast<int16_t>(a);
                    out_tx[17 + 2 * i] = static_cast<int16_t>((a + b) >> 1);
                }
                out_tx[270] = body128[127];
                out_tx[271] = body128[127];
            } else {
                for (size_t i = 0; i < 127; ++i) {
                    out_tx[2 * i] = body128[i];
                    out_tx[2 * i + 1] = static_cast<int16_t>((static_cast<int32_t>(body128[i]) + body128[i + 1]) >> 1);
                }
                out_tx[254] = body128[127];
                out_tx[255] = body128[127];
            }
        } else if (tx_cp_) {
            int16_t body[kDsFftN];
            real_ifft_256(tones, body, scale);
            std::memcpy(out_tx, body + (kDsFftN - kDsCp), kDsCp * sizeof(int16_t));
            std::memcpy(out_tx + kDsCp, body, kDsFftN * sizeof(int16_t));
        } else {
            real_ifft_256(tones, out_tx, scale);
        }
        if (cfg_.echo_cancel_enabled && !external_echo_ref_) {
            const size_t n_out = tx_cp_ ? kDsSymLen : kDsFftN;
            const size_t n_us = n_out / 4;
            for (size_t i = 0; i < n_us; ++i) last_tx_276k_[i] = out_tx[i * 4];
        }
    } else {
        const float scale = (cfg_.rx_414k && narrow) ? 112000.0f : 28000.0f;
        if (tx_cp_) {
            int16_t body[kUsFftN];
            real_ifft_64(tones, body, scale);
            std::memcpy(out_tx, body + (kUsFftN - kUsCp), kUsCp * sizeof(int16_t));
            std::memcpy(out_tx + kUsCp, body, kUsFftN * sizeof(int16_t));
        } else {
            real_ifft_64(tones, out_tx, scale);
        }
        const size_t n_tx = tx_cp_ ? kUsSymLen : kUsFftN;
        const size_t n_full = n_tx * 4;
        for (size_t i = 0; i < n_full; ++i) last_tx_full_[i] = out_tx[i / 4];
        std::memcpy(last_tx_276k_, out_tx, n_tx * sizeof(int16_t));
    }
    // Store the 414 kHz resampling of this TX block for narrow echo cancellation.
    // Pure integer Q16 linear interpolation (avoids soft-double divides on Cortex-M33).
    if (cfg_.echo_cancel_enabled && !external_echo_ref_) {
        const size_t n_out = tx_cp_ ? (cfg_.is_atu_c ? kDsSymLen : kUsSymLen)
                                    : (cfg_.is_atu_c ? kDsFftN : kUsFftN);
        const size_t n414 = std::min<size_t>(
            cfg_.is_atu_c ? (n_out * 3 / 8) : (n_out * 3 / 2), kRx414SymLen);
        if (n414 > 0) {
            const uint32_t step_q16 = static_cast<uint32_t>((static_cast<uint64_t>(n_out) << 16) / n414);
            uint32_t pos_q16 = 0;
            for (size_t i = 0; i < n414; ++i) {
                size_t idx = pos_q16 >> 16;
                int32_t frac = static_cast<int32_t>(pos_q16 & 0xFFFFu);
                int32_t a = out_tx[idx];
                int32_t b = out_tx[(idx + 1 < n_out) ? idx + 1 : idx];
                last_tx_414_[i] = static_cast<int16_t>(a + (((b - a) * frac) >> 16));
                pos_q16 += step_q16;
            }
        }
        last_tx_414_len_ = n414;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::analyze_rx)(const int16_t* rx_samples, size_t rx_count, ComplexF* out_tones) {
    std::memset(out_tones, 0, (cfg_.rx_414k ? kRx414NumTones : kDsNumTones) * sizeof(ComplexF));
    int16_t cleaned[kDsSymLen];
    const size_t n = std::min(rx_count, sizeof(cleaned) / sizeof(cleaned[0]));
    if (cfg_.rx_414k) {
        // Block-rate slow DC tracker: subtract constant dc inside the sample loop
        // (~3 us vs ~24 us per-sample update) with zero step inside a symbol.
        const int32_t dc = static_cast<int32_t>(dc_est_);
        int32_t sum = 0;
        for (size_t i = 0; i < n; ++i) {
            int32_t x = rx_samples[i];
            sum += x;
            int32_t v = x - dc;
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            cleaned[i] = static_cast<int16_t>(v);
        }
        if (n > 0) {
            float block_mean = static_cast<float>(sum) / static_cast<float>(n);
            dc_est_ += (block_mean - dc_est_) * (static_cast<float>(n) / 4096.0f);
        }
    } else {
        int32_t dc_sum = 0;
        for (size_t i = 0; i < n; ++i) dc_sum += rx_samples[i];
        int32_t dc = n ? (dc_sum / static_cast<int32_t>(n)) : 0;
        for (size_t i = 0; i < n; ++i) {
            int32_t v = static_cast<int32_t>(rx_samples[i]) - dc;
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            cleaned[i] = static_cast<int16_t>(v);
            cleaned_buf_[i] = cleaned[i];
        }
    }
    if (cfg_.echo_cancel_enabled && !cfg_.rx_414k) {
        bool adapt = false;
        if (cfg_.is_atu_c) {
            adapt = (tx_state_ == InitState::Ect);
            if (n >= kUsSymLen) {
                tdec_.process(last_tx_276k_, cleaned, kUsSymLen, adapt, 0.25f);
            } else if (n >= kUsFftN) {
                tdec_.process(last_tx_276k_, cleaned, kUsFftN, adapt, 0.25f);
            }
        } else {
            adapt = (r_phase_ == RPhase::Ect);
            if (n >= kDsSymLen) {
                tdec_.process(last_tx_full_, cleaned, kDsSymLen, adapt, 0.25f);
            } else if (n >= kDsFftN) {
                tdec_.process(last_tx_full_, cleaned, kDsFftN, adapt, 0.25f);
            }
        }
    }
    if (cfg_.rx_414k) {
        const size_t sym_len = rx_cp_ ? kRx414SymLen : kRx414FftN;
        if (n < sym_len) return;
        // Remove the local TX echo with an adaptive NLMS filter when enabled.
        bool ect_adapt = false;
        const bool snap_rms = ((rx_syms_ & 0x3Fu) == 0u);
        if (snap_rms) {
            uint32_t acc = 0;
            for (size_t i = 0; i < sym_len; ++i) {
                int32_t v = cleaned[i];
                acc += static_cast<uint32_t>(v < 0 ? -v : v);
            }
            diag_rms_pre_ = acc / static_cast<uint32_t>(sym_len);
        }
        if (cfg_.echo_cancel_enabled && last_tx_414_len_ >= sym_len) {
            ect_adapt = cfg_.is_atu_c ? (tx_state_ == InitState::Ect)
                                      : (r_phase_ == RPhase::Ect);
            tdec_.process(last_tx_414_, cleaned, sym_len, ect_adapt, 0.0625f);
        }
        if (snap_rms) {
            uint32_t acc = 0;
            for (size_t i = 0; i < sym_len; ++i) {
                int32_t v = cleaned[i];
                acc += static_cast<uint32_t>(v < 0 ? -v : v);
            }
            diag_rms_post_ = acc / static_cast<uint32_t>(sym_len);
        }
        // Scope snapshot AFTER echo cancellation (only needed for CLI display; every 32nd symbol).
        if ((rx_syms_ & 0x1Fu) == 0) {
            size_t scope_n = std::min(n, static_cast<size_t>(kScopeSamples));
            for (size_t i = 0; i < scope_n; ++i) {
                int32_t v = cleaned[i] >> 7;
                if (v > 127) v = 127; else if (v < -128) v = -128;
                last_scope_[i] = static_cast<int8_t>(v);
            }
        }
        // During C-ECT / R-ECT neither endpoint decodes rx_tones (ATU-C is in Quiet3,
        // ATU-R only sees C-PILOT3 outside 37..47). Skipping the 96-pt FFT keeps ECT
        // well below 100 us so NLMS converges with zero RX ring slips.
        if (ect_adapt && narrow_profile()) return;
        if (rx_cp_) {
            constexpr size_t H = 4 * kRx414SymLen;
            for (size_t i = 0; i < H - sym_len; ++i) raw_hist_[i] = raw_hist_[i + sym_len];
            for (size_t i = 0; i < sym_len; ++i) raw_hist_[H - sym_len + i] = cleaned[i];
            auto rotate_fe = [&](int shift) {
                if (shift == 0) return;
                for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                    if (k >= kRx414NumTones) continue;
                    float ang = kTwoPi * static_cast<float>(k) * static_cast<float>(shift) /
                                static_cast<float>(kRx414FftN);
                    float c = std::cos(ang);
                    float sn = std::sin(ang);
                    auto rot = [&](ComplexF v) {
                        return ComplexF{v.re * c - v.im * sn, v.re * sn + v.im * c};
                    };
                    h_est_[k] = rot(h_est_[k]);
                    timing_ref_[k] = rot(timing_ref_[k]);
                    feq_[k] = ComplexF{feq_[k].re * c + feq_[k].im * sn,
                                       -feq_[k].re * sn + feq_[k].im * c};
                    feq_showtime_[k] = ComplexF{feq_showtime_[k].re * c + feq_showtime_[k].im * sn,
                                                -feq_showtime_[k].re * sn + feq_showtime_[k].im * c};
                }
            };
            if (!cp_locked_) {
                // Wait 2 symbols for the 4-symbol raw_hist_ window to fill with CP-framed
                // symbols, then run full 96-sample phase-invariant I/Q correlation across
                // 102 lags over 13 symbols (8 lags/symbol). Finishes at symbol 15 (leaving
                // 17 symbols of the 32-symbol 0x55 preamble for FEQ training).
                if (cp_acquire_syms_ < 2u) {
                    ++cp_acquire_syms_;
                    rx_sym_offset_ = 0;
                } else {
                    const size_t step = cp_acquire_syms_ - 2u;
                    const size_t r_start = step * 8u;
                    for (size_t k = 0; k < 8u; ++k) {
                        const size_t r = r_start + k;
                        if (r >= sym_len) break;
                        const size_t st = sym_len + r + kRx414Cp;
                        int32_t di = 0, dq = 0;
                        for (size_t n = 0; n < kRx414FftN; ++n) {
                            const int32_t x = static_cast<int32_t>(raw_hist_[st + n]) >> 4;
                            di += x * (static_cast<int32_t>(sync_ref_414_[n]) >> 4);
                            dq += x * (static_cast<int32_t>(sync_ref_414_q_[n]) >> 4);
                        }
                        cp_corr_acc_[r] = static_cast<int64_t>(di) * static_cast<int64_t>(di) +
                                          static_cast<int64_t>(dq) * static_cast<int64_t>(dq);
                    }
                    ++cp_acquire_syms_;
                    if ((step + 1u) * 8u >= sym_len) {
                        // Maximize a 5-lag boxcar sum across the 6-sample CP plateau so
                        // best_r lands dead-center in the cyclic prefix with ±3 samples margin.
                        size_t best_r = 0;
                        int64_t best = -1;
                        for (size_t r = 0; r < sym_len; ++r) {
                            int64_t s = 0;
                            for (int d = -2; d <= 2; ++d) {
                                size_t idx = (r + sym_len + static_cast<size_t>(d)) % sym_len;
                                s += cp_corr_acc_[idx];
                            }
                            if (s > best) { best = s; best_r = r; }
                        }
                        rx_sym_offset_ = best_r;
                        diag_cp_offset = static_cast<uint32_t>(best_r);
                        cp_locked_ = true;
                    } else {
                        rx_sym_offset_ = 0;
                    }
                }
            } else {
                bool track_sync = false;
                if (false && track_sync) {
                    int64_t ref_energy = 0;
                    for (size_t n = 0; n < kRx414FftN; ++n)
                        ref_energy += static_cast<int32_t>(sync_ref_414_[n]) *
                                      sync_ref_414_[n];
                    int best_shift = 0;
                    double best_norm = 0.0;
                    for (int ds = -2; ds <= 2; ++ds) {
                        int rr = static_cast<int>(rx_sym_offset_) + ds;
                        while (rr < 0) rr += static_cast<int>(sym_len);
                        while (rr >= static_cast<int>(sym_len)) rr -= static_cast<int>(sym_len);
                        const size_t st = sym_len + static_cast<size_t>(rr) + kRx414Cp;
                        int64_t dot = 0, we = 0;
                        for (size_t n = 0; n < kRx414FftN; ++n) {
                            int32_t x = raw_hist_[st + n];
                            dot += x * static_cast<int32_t>(sync_ref_414_[n]);
                            we += x * x;
                        }
                        double den = std::sqrt(static_cast<double>(we) *
                                               static_cast<double>(ref_energy > 0 ? ref_energy : 1));
                        double norm = den > 0 ? std::fabs(static_cast<double>(dot)) / den : 0.0;
                        if (norm > best_norm) { best_norm = norm; best_shift = ds; }
                    }
                    if (best_shift != 0 && best_norm > 0.86) {
                        rx_sym_offset_ = static_cast<size_t>(
                            (static_cast<int>(rx_sym_offset_) + best_shift + static_cast<int>(sym_len)) %
                            static_cast<int>(sym_len));
                        diag_cp_offset = static_cast<uint32_t>(rx_sym_offset_);
                        rotate_fe(best_shift);
                    }
                }
            }
            const bool in_data_phase = false && (rx_state_ == InitState::Medley) && ((rx_syms_ & 7u) == 0);
            if (cp_locked_ && in_data_phase) {
                const size_t r0 = rx_sym_offset_;
                size_t rp = (r0 + 1) % sym_len;
                size_t rm = (r0 + sym_len - 1) % sym_len;
                auto cp_at = [&](size_t rr) {
                    const size_t base = sym_len + rr;
                    int64_t c = 0;
                    for (size_t m = 0; m < kRx414Cp; ++m)
                        c += static_cast<int32_t>(raw_hist_[base + m]) *
                             static_cast<int32_t>(raw_hist_[base + m + kRx414FftN]);
                    return c;
                };
                int64_t c0 = cp_at(r0), cp = cp_at(rp), cm = cp_at(rm);
                if (!cp_track_init_) {
                    cp_corr_acc_[0] = c0;
                    cp_corr_acc_[1] = cp;
                    cp_corr_acc_[2] = cm;
                    cp_track_init_ = true;
                } else {
                    cp_corr_acc_[0] = (cp_corr_acc_[0] * 7 + c0) / 8;
                    cp_corr_acc_[1] = (cp_corr_acc_[1] * 7 + cp) / 8;
                    cp_corr_acc_[2] = (cp_corr_acc_[2] * 7 + cm) / 8;
                }
                if (cp_corr_acc_[0] < 0) cp_corr_acc_[0] = 0;
                if (cp_corr_acc_[1] < 0) cp_corr_acc_[1] = 0;
                if (cp_corr_acc_[2] < 0) cp_corr_acc_[2] = 0;
                if (cp_corr_acc_[1] > cp_corr_acc_[0] * 3 / 2 &&
                    cp_corr_acc_[1] > cp_corr_acc_[2]) {
                    rx_sym_offset_ = rp;
                    diag_cp_offset = static_cast<uint32_t>(rp);
                    rotate_fe(1);
                    cp_track_init_ = false;
                } else if (cp_corr_acc_[2] > cp_corr_acc_[0] * 3 / 2 &&
                           cp_corr_acc_[2] > cp_corr_acc_[1]) {
                    rx_sym_offset_ = rm;
                    diag_cp_offset = static_cast<uint32_t>(rm);
                    rotate_fe(-1);
                    cp_track_init_ = false;
                }
            }
            const size_t rf = rx_first_tone(), rl = rx_last_tone();
            const size_t pilot_bin = cfg_.is_atu_c ? 0u : static_cast<size_t>(kRx414FftN - kDsPilotTone);
            const size_t body_start = sym_len + rx_sym_offset_ + kRx414Cp;
            if (body_start + kRx414FftN <= H)
                real_fft_96(raw_hist_ + body_start, out_tones, rf, rl, pilot_bin);
        } else {
            const size_t rf = rx_first_tone(), rl = rx_last_tone();
            const size_t pilot_bin = cfg_.is_atu_c ? 0u : static_cast<size_t>(kRx414FftN - kDsPilotTone);
            real_fft_96(cleaned, out_tones, rf, rl, pilot_bin);
        }
    } else if (cfg_.is_atu_c) {
        // Full-rate upstream receiver: 64-pt FFT at 276 kHz.
        const bool has_cp = (n >= kUsSymLen);
        const size_t cp = has_cp ? kUsCp : 0;
        if (n < (has_cp ? kUsSymLen : kUsFftN)) return;
        real_fft_64(cleaned + cp, out_tones);
    } else {
        // Full-rate downstream receiver: 256-pt FFT at 1.104 MHz.
        const bool has_cp = (n >= kDsSymLen);
        const size_t cp = has_cp ? kDsCp : 0;
        if (n < (has_cp ? kDsSymLen : kDsFftN)) return;
        real_fft_256(cleaned + cp, out_tones);
    }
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

void SPLDSL_RAM_FUNC(G992Modem::train_reverb)(const ComplexF* rx_tones, float alpha, bool invert) {
    const size_t f = rx_first_tone(), l = rx_last_tone();
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        ComplexF e = reverb_rx_[k];
        if (invert) { e.re = -e.re; e.im = -e.im; }
        float mag2 = e.re * e.re + e.im * e.im;
        if (mag2 < 0.25f) continue;
        float hr = (rx_tones[k].re * e.re + rx_tones[k].im * e.im) / mag2;
        float hi = (rx_tones[k].im * e.re - rx_tones[k].re * e.im) / mag2;
        if (alpha >= 0.999f) {
            h_est_[k] = {hr, hi};
        } else {
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
        }
        float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
        if (m2 > 1e-6f) {
            feq_[k] = {h_est_[k].re / m2, -h_est_[k].im / m2};
            feq_showtime_[k] = feq_[k];
        }
    }
}

float SPLDSL_RAM_FUNC(G992Modem::sync_correlation)(const ComplexF* rx_tones, bool use_feq) const {
    const size_t f = rx_first_tone(), l = rx_last_tone();
    float dot = 0.0f, ey = 0.0f, ee = 0.0f;
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        ComplexF e = reverb_rx_[k];
        float e2 = e.re * e.re + e.im * e.im;
        if (e2 < 0.25f) continue;
        ComplexF y = rx_tones[k];
        if (use_feq) {
            y = {rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im,
                 rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re};
        }
        dot += y.re * e.re + y.im * e.im;
        ey += y.re * y.re + y.im * y.im;
        ee += e2;
    }
    if (ey <= 1e-6f || ee <= 1e-6f) return 0.0f;
    return dot / std::sqrt(ey * ee);
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::demod_sync_bit)(const ComplexF* rx_tones) const {
    const size_t f = rx_first_tone(), l = rx_last_tone();
    float dot = 0.0f;
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        ComplexF e = reverb_rx_[k];
        if (e.re * e.re + e.im * e.im < 0.25f) continue;
        float yr = rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im;
        float yi = rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re;
        dot += yr * e.re + yi * e.im;
    }
    return dot < 0.0f ? 1u : 0u;
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::demod_qpsk_byte_ds)(const ComplexF* rx_tones) const {
    static constexpr size_t kPrimary[4] = {43, 44, 45, 46};
    uint8_t byte = 0;
    for (int j = 0; j < 4; ++j) {
        size_t a = kPrimary[j], b = a + 48;
        auto eq = [&](size_t k) {
            return ComplexF{rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im,
                            rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re};
        };
        ComplexF ya = eq(a), yb = eq(b);
        if (narrow_profile()) { yb = {0.0f, 0.0f}; }
        float re = ya.re + yb.re;
        float im = ya.im + yb.im;
        if (re < 0) byte |= static_cast<uint8_t>(1u << (2 * j));
        if (im < 0) byte |= static_cast<uint8_t>(1u << (2 * j + 1));
    }
    return byte;
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::demod_qpsk_byte_us)(const ComplexF* rx_tones) const {
    static constexpr size_t kPrimary[4] = {10, 11, 12, 13};
    uint8_t byte = 0;
    for (int j = 0; j < 4; ++j) {
        size_t a = kPrimary[j], b = a + 10;
        auto eq = [&](size_t k) {
            return ComplexF{rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im,
                            rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re};
        };
        ComplexF ya = eq(a), yb = eq(b);
        if (narrow_profile()) { yb = {0.0f, 0.0f}; }
        float re = ya.re + yb.re;
        float im = ya.im + yb.im;
        if (re < 0) byte |= static_cast<uint8_t>(1u << (2 * j));
        if (im < 0) byte |= static_cast<uint8_t>(1u << (2 * j + 1));
    }
    return byte;
}

void SPLDSL_RAM_FUNC(G992Modem::modulate_qpsk_byte_ds)(uint8_t byte, ComplexF* tones) const {
    std::memset(tones, 0, kDsNumTones * sizeof(ComplexF));
    static constexpr size_t kPrimary[4] = {43, 44, 45, 46};
    for (int j = 0; j < 4; ++j) {
        uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
        uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
        ComplexF pt = g992_4qam_from_bits(b0, b1);
        tones[kPrimary[j]] = pt;
        tones[kPrimary[j] + 48] = pt;
    }
    tones[kDsPilotTone] = {1.0f, 1.0f};
}

void SPLDSL_RAM_FUNC(G992Modem::modulate_qpsk_byte_us)(uint8_t byte, ComplexF* tones) const {
    std::memset(tones, 0, kDsNumTones * sizeof(ComplexF));
    static constexpr size_t kPrimary[4] = {10, 11, 12, 13};
    for (int j = 0; j < 4; ++j) {
        uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
        uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
        ComplexF pt = g992_4qam_from_bits(b0, b1);
        tones[kPrimary[j]] = pt;
        tones[kPrimary[j] + 10] = pt;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::compute_snr_block)(const ComplexF* rx_tones, uint32_t medley_index, bool downstream) {
    ComplexF exp[kDsNumTones];
    if (downstream) {
        g992_ds_medley_symbol(exp, medley_index, true, rx_first_tone(), rx_last_tone());
    } else {
        g992_us_medley_symbol(exp, medley_index, true, rx_first_tone(), rx_last_tone());
    }
    const size_t f = rx_first_tone(), l = rx_last_tone();
    const bool update_feq = (medley_index < 64) || ((medley_index & 3u) == 0u);
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        const ComplexF e = exp[k];
        const float e2 = e.re * e.re + e.im * e.im;
        if (e2 < 0.25f) continue;
        const float inv_e2 = (e2 == 2.0f) ? 0.5f : (1.0f / e2);
        if (medley_index < 64) {
            float hr = (rx_tones[k].re * e.re + rx_tones[k].im * e.im) * inv_e2;
            float hi = (rx_tones[k].im * e.re - rx_tones[k].re * e.im) * inv_e2;
            if (medley_index == 0) h_est_[k] = {hr, hi};
            else {
                h_est_[k].re = 0.9f * h_est_[k].re + 0.1f * hr;
                h_est_[k].im = 0.9f * h_est_[k].im + 0.1f * hi;
            }
            float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
            if (m2 > 1e-6f) {
                float inv_m2 = 1.0f / m2;
                feq_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                feq_showtime_[k] = feq_[k];
            }
            continue;
        }
        ComplexF y = {rx_tones[k].re * feq_[k].re - rx_tones[k].im * feq_[k].im,
                      rx_tones[k].re * feq_[k].im + rx_tones[k].im * feq_[k].re};
        float er = y.re - e.re, ei = y.im - e.im;
        snr_acc_sig_[k] += e2;
        snr_acc_err_[k] += er * er + ei * ei;
        if (update_feq) {
            // Slow decision-directed channel update using the known MEDLEY point.
            const float alpha = 0.08f;
            float hr = (rx_tones[k].re * e.re + rx_tones[k].im * e.im) * inv_e2;
            float hi = (rx_tones[k].im * e.re - rx_tones[k].re * e.im) * inv_e2;
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
            float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
            if (m2 > 1e-6f) {
                float inv_m2 = 1.0f / m2;
                feq_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                feq_showtime_[k] = feq_[k];
            }
        }
    }
}

void G992Modem::finish_medley_snr(bool downstream) {
    const size_t f = rx_first_tone(), l = rx_last_tone();
    float sum_db = 0.0f;
    size_t cnt = 0;
    float hmag_sum = 0.0f;
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        float sig = snr_acc_sig_[k];
        float err = std::max(snr_acc_err_[k], 1e-6f);
        float snr = sig > 1e-6f ? sig / err : 1e-3f;
        float db = 10.0f * std::log10(std::max(snr, 1e-3f));
        if (db < 0.0f) db = 0.0f;
        if (db > 60.0f) db = 60.0f;
        snr_db_tone_[k] = db;
        sum_db += db;
        ++cnt;
        hmag_sum += std::sqrt(h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im);
    }
    avg_snr_db_ = cnt ? sum_db / static_cast<float>(cnt) : 0.0f;
    float mean_h = cnt ? hmag_sum / static_cast<float>(cnt) : 1.0f;
    avg_atten_db_ = (mean_h > 1.0f) ? std::max(0.0f, 20.0f * std::log10(60000.0f / mean_h)) : 60.0f;
    att_est_ = static_cast<uint8_t>(std::min(127.0f, avg_atten_db_ * 2.0f));
    margin_est_ = cfg_.target_snr_margin_db > 31 ? 31 : cfg_.target_snr_margin_db;
    (void)downstream;
}

void G992Modem::allocate_bits(const float* snr_db, size_t first, size_t last,
                              size_t pilot, uint8_t max_bits, size_t target_bits,
                              uint8_t* bits_out, uint16_t* gain_out, size_t* active_tones,
                              uint8_t* max_mod) const {
    for (size_t k = 0; k < kDsNumTones; ++k) {
        bits_out[k] = 0;
        if (gain_out) gain_out[k] = 0;
    }
    max_bits = clamp_bits_cap(max_bits);
    const uint8_t margin = cfg_.target_snr_margin_db;
    static constexpr float kThresh[9] = {
        0.0f, 0.0f, 8.0f, 11.0f, 14.0f, 17.0f, 20.5f, 24.0f, 28.0f
    };
    size_t sum = 0;
    while (sum < target_bits) {
        size_t best_k = first;
        int best_step = 0;
        float best_score = -1e30f;
        bool found = false;
        for (size_t k = first; k <= last; ++k) {
            if (k == pilot) continue;
            uint8_t cur = bits_out[k];
            if (cur >= max_bits) continue;
            int step = (cur == 0) ? 2 : 1;
            if (cur + step > max_bits) continue;
            if (sum + step > target_bits) continue;
            uint8_t nb = static_cast<uint8_t>(cur + step);
            float score = snr_db[k] - static_cast<float>(margin) - kThresh[nb] -
                          (cur == 0 ? 0.01f : 0.0f);
            if (!found || score > best_score) {
                found = true;
                best_score = score;
                best_k = k;
                best_step = step;
            }
        }
        if (!found) {
            // Best effort: allow overshooting an odd step by finding any valid increment.
            for (size_t k = first; k <= last; ++k) {
                if (k == pilot) continue;
                uint8_t cur = bits_out[k];
                if (cur >= max_bits) continue;
                int step = (cur == 0) ? 2 : 1;
                if (cur + step > max_bits) continue;
                best_k = k; best_step = step; found = true; break;
            }
            if (!found) break;
        }
        bits_out[best_k] = static_cast<uint8_t>(bits_out[best_k] + best_step);
        sum += static_cast<size_t>(best_step);
    }
    size_t active = 0;
    uint8_t mm = 0;
    static constexpr float kAvgEnergy[9] = {0.0f, 0.0f, 2.0f, 6.0f, 10.0f, 26.0f, 42.0f, 106.0f, 170.0f};
    for (size_t k = first; k <= last; ++k) {
        if (bits_out[k] >= kMinToneBits) {
            ++active;
            if (bits_out[k] > mm) mm = bits_out[k];
            if (gain_out) {
                uint8_t nb = bits_out[k];
                float g = 512.0f * std::sqrt(2.0f / kAvgEnergy[nb > 8 ? 8 : nb]);
                uint16_t gi = static_cast<uint16_t>(std::lround(g));
                if (gi < 97) gi = 97;   // approx 0.19 minimum
                if (gi > 681) gi = 681; // approx 1.33 maximum
                gain_out[k] = gi;
            }
        }
    }
    if (active_tones) *active_tones = active;
    if (max_mod) *max_mod = mm;
}

void G992Modem::parse_c_rates(const uint8_t* data, RateOption out[4]) const {
    for (int o = 0; o < 4; ++o) {
        const uint8_t* p = data + o * 30;
        RateOption r{};
        r.ds_bi = p[10];
        r.us_bi = p[17];
        r.r_ds = p[21];
        r.s_ds = p[22] ? p[22] : 1;
        r.i_ds = p[23] ? p[23] : 1;
        r.r_us = p[26];
        r.s_us = p[27] ? p[27] : 1;
        r.i_us = p[28] ? p[28] : 1;
        out[o] = r;
    }
}

void G992Modem::build_c_rates(uint8_t out[120]) const {
    std::memset(out, 0, 120);
    for (int o = 0; o < 4; ++o) {
        uint8_t* p = out + o * 30;
        const RateOption& r = rates_cra_[o];
        p[10] = r.ds_bi;
        p[17] = r.us_bi;
        p[21] = r.r_ds;
        p[22] = r.s_ds;
        p[23] = r.i_ds;
        p[26] = r.r_us;
        p[27] = r.s_us;
        p[28] = r.i_us;
    }
}

void G992Modem::build_r_rates1(uint8_t out[44]) const {
    std::memset(out, 0, 44);
    for (int o = 0; o < 4; ++o) {
        uint8_t* p = out + o * 11;
        const RateOption& r = rates_c1_[o];
        p[3] = r.us_bi;
        p[7] = r.r_us;
        p[8] = r.s_us;
        p[9] = r.i_us;
    }
}

void G992Modem::build_c_msg1_bits(uint8_t bits[48]) const {
    std::memset(bits, 0, 48);
    uint8_t maxb = clamp_bits_cap(cfg_.max_bits_per_tone);
    set_field_bits(bits, 0, 4, maxb);
    set_field_bits(bits, 6, 3, 7);   // Initialization Politeness Power Cutback = 0 dB (111b)
    bits[9] = 1; bits[10] = 1;       // Framing mode bits 10,9 = 1,1
    bits[15] = 1;                    // Unused bit shall be 1
    bits[16] = 0;                    // Annex A non-overlapped FDM, no echo canceller option
    set_field_bits(bits, 44, 4, cfg_.target_snr_margin_db & 0x0Fu);
}

void G992Modem::build_msg1_bits(uint8_t bits[48]) const {
    if (cfg_.is_atu_c) build_c_msg1_bits(bits);
    else build_r_msg1_bits(bits);
}

void G992Modem::build_r_msg1_bits(uint8_t bits[48]) const {
    std::memset(bits, 0, 48);
    uint8_t maxb = clamp_bits_cap(cfg_.max_bits_per_tone);
    set_field_bits(bits, 0, 4, maxb);
    bits[9] = 1; bits[10] = 1;
    bits[15] = 1;
    bits[16] = 0;
}

void G992Modem::parse_bg_upstream(const uint8_t* bytes) {
    // C-B&G describes upstream bits/gains for tones 1..31.
    const bool local_tx = !cfg_.is_atu_c;
    uint8_t* bits_dst = local_tx ? bits_tx_ : bits_rx_;
    uint16_t* gain_dst = local_tx ? gain_tx_ : gain_rx_;
    std::memset(bits_dst, 0, kDsNumTones * sizeof(uint8_t));
    for (size_t k = 0; k < kDsNumTones; ++k) gain_dst[k] = 0;
    for (size_t i = 1; i <= 31; ++i) {
        uint32_t base = static_cast<uint32_t>((i - 1) * 16);
        uint8_t b = 0;
        for (int j = 0; j < 4; ++j)
            b |= static_cast<uint8_t>(get_packed_bit(bytes, base + j) << j);
        uint16_t g = 0;
        for (int j = 0; j < 12; ++j)
            g |= static_cast<uint16_t>(get_packed_bit(bytes, base + 4 + j) << j);
        bits_dst[i] = b;
        gain_dst[i] = g;
    }
    const size_t f = local_tx ? tx_first_tone() : rx_first_tone();
    const size_t l = local_tx ? tx_last_tone() : rx_last_tone();
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = f; k <= l; ++k) {
        if (bits_dst[k] >= kMinToneBits) {
            if (gain_dst[k] == 0) gain_dst[k] = kNominalGainQ11;
            gsum += gain_dst[k]; ++gcnt;
        } else {
            gain_dst[k] = 0;
        }
    }
    uint16_t gs = gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11;
    size_t bits = 0;
    for (size_t k = f; k <= l; ++k) bits += bits_dst[k];
    uint8_t kk = static_cast<uint8_t>(rates_cra_[sel_us_opt_].us_bi + 1);
    uint8_t rr = rates_cra_[sel_us_opt_].r_us;
    if (local_tx) {
        gsync_tx_ = gs;
        bits_per_sym_tx_ = static_cast<uint8_t>(bits);
        bytes_per_sym_tx_ = static_cast<uint8_t>((bits + 7) / 8);
        k_tx_ = kk; r_tx_ = rr;
        tx_scram_.reset(); sf_sym_tx_ = 0;
        tx_params_ready_ = true;
    } else {
        gsync_rx_ = gs;
        bits_per_sym_rx_ = static_cast<uint8_t>(bits);
        bytes_per_sym_rx_ = static_cast<uint8_t>((bits + 7) / 8);
        k_rx_ = kk; r_rx_ = rr;
        rx_scram_.reset(); sf_sym_rx_ = 0;
        rx_params_ready_ = true;
    }
}

void G992Modem::build_bg_upstream(uint8_t* bytes) {
    // Allocate upstream bits for the selected US option based on measured R-MEDLEY SNR.
    std::memset(bytes, 0, 62);
    RateOption& opt = rates_cra_[sel_us_opt_];
    const uint8_t maxb = clamp_bits_cap(cfg_.max_bits_per_tone);
    const size_t target_bits = static_cast<size_t>(opt.us_bi + 1 + opt.r_us) * 8u;
    size_t active = 0;
    uint8_t mm = 0;
    allocate_bits(snr_db_tone_, kUsFirstTone,
                  narrow_profile() ? kRx414UsLastTone : kUsLastTone,
                  kNoPilotTone, maxb, target_bits, bits_rx_, gain_rx_, &active, &mm);
    for (size_t i = 1; i <= 31; ++i) {
        uint32_t base = static_cast<uint32_t>((i - 1) * 16);
        uint8_t b = bits_rx_[i] & 0x0Fu;
        uint16_t g = gain_rx_[i];
        for (int j = 0; j < 4; ++j) set_packed_bit(bytes, base + j, static_cast<uint8_t>((b >> j) & 1u));
        for (int j = 0; j < 12; ++j) set_packed_bit(bytes, base + 4 + j, static_cast<uint16_t>((g >> j) & 1u));
    }
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = kUsFirstTone; k <= (narrow_profile() ? kRx414UsLastTone : kUsLastTone); ++k)
        if (bits_rx_[k] >= kMinToneBits && gain_rx_[k]) { gsum += gain_rx_[k]; ++gcnt; }
    gsync_rx_ = gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11;
    bits_per_sym_rx_ = static_cast<uint8_t>(target_bits);
    bytes_per_sym_rx_ = static_cast<uint8_t>(target_bits / 8);
    k_rx_ = static_cast<uint8_t>(opt.us_bi + 1);
    r_rx_ = opt.r_us;
    rx_params_ready_ = true;
}

void G992Modem::parse_bg_downstream(const uint8_t* bytes) {
    // R-B&G describes downstream bits/gains for tones 1..127 (pairs 1..255).
    std::memset(bits_tx_, 0, sizeof(bits_tx_));
    for (size_t k = 0; k < kDsNumTones; ++k) gain_tx_[k] = 0;
    for (size_t i = 1; i <= 127; ++i) {
        uint32_t base = static_cast<uint32_t>((i - 1) * 16);
        uint8_t b = 0;
        for (int j = 0; j < 4; ++j)
            b |= static_cast<uint8_t>(get_packed_bit(bytes, base + j) << j);
        uint16_t g = 0;
        for (int j = 0; j < 12; ++j)
            g |= static_cast<uint16_t>(get_packed_bit(bytes, base + 4 + j) << j);
        bits_tx_[i] = b;
        gain_tx_[i] = g;
    }
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k) {
        if (bits_tx_[k] >= kMinToneBits) {
            if (gain_tx_[k] == 0) gain_tx_[k] = kNominalGainQ11;
            gsum += gain_tx_[k]; ++gcnt;
        } else if (k != tx_pilot_tone()) {
            gain_tx_[k] = 0;
        }
    }
    gsync_tx_ = (gain_tx_[kDsPilotTone] && cfg_.is_atu_c && tx_first_tone() <= kDsPilotTone &&
                 kDsPilotTone <= tx_last_tone())
                    ? gain_tx_[kDsPilotTone]
                    : (gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11);
    size_t bits = 0;
    for (size_t k = tx_first_tone(); k <= tx_last_tone(); ++k)
        if (k != tx_pilot_tone()) bits += bits_tx_[k];
    bits_per_sym_tx_ = static_cast<uint8_t>(bits);
    bytes_per_sym_tx_ = static_cast<uint8_t>((bits + 7) / 8);
    RateOption& opt = rates_cra_[sel_ds_opt_];
    k_tx_ = static_cast<uint8_t>(opt.ds_bi + 1);
    r_tx_ = opt.r_ds;
    tx_scram_.reset();
    sf_sym_tx_ = 0;
    tx_crc_running_ = 0;
    tx_crc_prev_ = 0;
    tx_params_ready_ = true;
}

void G992Modem::build_bg_downstream(uint8_t* bytes) {
    std::memset(bytes, 0, 510);
    RateOption& opt = rates_cra_[sel_ds_opt_];
    const uint8_t maxb = clamp_bits_cap(peer_max_bits_ ? peer_max_bits_ : cfg_.max_bits_per_tone);
    const size_t target_bits = static_cast<size_t>(opt.ds_bi + 1 + opt.r_ds) * 8u;
    size_t active = 0;
    uint8_t mm = 0;
    uint8_t alloc_bits[kDsNumTones] = {};
    uint16_t alloc_gain[kDsNumTones] = {};
    allocate_bits(snr_db_tone_, kDsFirstTone,
                  narrow_profile() ? kRx414DsLastTone : kDsLastTone,
                  kDsPilotTone, maxb, target_bits, alloc_bits, alloc_gain, &active, &mm);
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = kDsFirstTone; k <= (narrow_profile() ? kRx414DsLastTone : kDsLastTone); ++k)
        if (alloc_bits[k] >= kMinToneBits && alloc_gain[k]) { gsum += alloc_gain[k]; ++gcnt; }
    uint16_t gsync = gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11;
    alloc_gain[kDsPilotTone] = gsync;
    for (size_t i = 1; i <= 127; ++i) {
        uint8_t b = alloc_bits[i];
        uint16_t g = alloc_gain[i];
        if (i == kDsPilotTone) { b = 0; g = gsync; }
        if (i < kDsFirstTone || i > (narrow_profile() ? kRx414DsLastTone : kDsLastTone)) {
            if (i != kDsPilotTone) { b = 0; g = 0; }
        }
        uint32_t base = static_cast<uint32_t>((i - 1) * 16);
        for (int j = 0; j < 4; ++j) set_packed_bit(bytes, base + j, static_cast<uint8_t>((b >> j) & 1u));
        for (int j = 0; j < 12; ++j) set_packed_bit(bytes, base + 4 + j, static_cast<uint16_t>((g >> j) & 1u));
    }
    if (cfg_.is_atu_c) {
        std::memcpy(bits_tx_, alloc_bits, sizeof(bits_tx_));
        std::memcpy(gain_tx_, alloc_gain, sizeof(gain_tx_));
        gsync_tx_ = gsync;
        tx_params_ready_ = true;
    } else {
        std::memcpy(bits_rx_, alloc_bits, sizeof(bits_rx_));
        std::memcpy(gain_rx_, alloc_gain, sizeof(gain_rx_));
        gsync_rx_ = gsync;
        bits_per_sym_rx_ = static_cast<uint8_t>(target_bits);
        bytes_per_sym_rx_ = static_cast<uint8_t>(target_bits / 8);
        k_rx_ = static_cast<uint8_t>(opt.ds_bi + 1);
        r_rx_ = opt.r_ds;
        rx_scram_.reset();
        sf_sym_rx_ = 0;
        rx_params_ready_ = true;
    }
}

void G992Modem::apply_final_showtime_params() {
    // Called after C-RATES2/C-B&G on ATU-R and after R-RATES2/R-B&G on ATU-C.
    tx_scram_.reset();
    rx_scram_.reset();
    sf_sym_tx_ = sf_sym_rx_ = 0;
    tx_crc_running_ = tx_crc_prev_ = 0;
    rx_crc_running_ = rx_crc_expected_next_ = 0;
    rx_have_prev_crc_ = false;
    rx_showtime_locked_ = false;
    rx_sync_fail_ = 0;
    tx_sf_index_ = 0;
    atm_tx_scram_.reset();
    atm_rx_delin_.reset();
    tx_atm_pos_ = kAtmCellBytes;
}

uint8_t G992Modem::sync_byte_for_df(uint8_t df) const {
    if (df == 0) return tx_crc_prev_;
    if (df == 1 || df == 34 || df == 35) return 0xFF; // indicator bits, active-low all clear
    if ((df & 3u) == 2u || (df & 3u) == 3u) return 0x0Cu; // eoc no-synchronization fill
    return 0x00; // aoc stuffing
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::next_bearer_byte)() {
    if (tx_atm_pos_ >= kAtmCellBytes) {
        if (user_tx_tail_ != user_tx_head_) {
            atm_make_cell(kUserVpi, kUserVci, 0, false, user_tx_q_[user_tx_tail_], tx_atm_cell_);
            user_tx_tail_ = (user_tx_tail_ + 1) % kUserCellQueueDepth;
            --user_tx_count_;
        } else if (speedtest_state_ == SpeedTestState::Running) {
            uint8_t pay[kAtmPayloadBytes] = {};
            pay[0] = static_cast<uint8_t>(AtmUserTag::SpeedData);
            pay[1] = static_cast<uint8_t>(speedtest_tx_bytes_ & 0xFFu);
            speedtest_tx_bytes_ += (kAtmPayloadBytes - 2);
            atm_make_cell(kUserVpi, kUserVci, 0, false, pay, tx_atm_cell_);
        } else {
            atm_make_idle_cell(tx_atm_cell_);
        }
        atm_tx_scram_.scramble(tx_atm_cell_ + kAtmHeaderBytes, kAtmPayloadBytes);
        tx_atm_pos_ = 0;
    }
    return bit_reverse8(tx_atm_cell_[tx_atm_pos_++]);
}

void SPLDSL_RAM_FUNC(G992Modem::encode_showtime_symbol)(ComplexF* tones) {
    std::memset(tones, 0, kDsNumTones * sizeof(ComplexF));
    const size_t tf = tx_first_tone(), tl = tx_last_tone(), tp = tx_pilot_tone();
    if (sf_sym_tx_ == kSuperframeDataSyms) {
        if (cfg_.is_atu_c)
            g992_ds_sync_symbol(tones, false, true, tf, tl);
        else
            g992_us_sync_symbol(tones, false, true, tf, tl);
        float gs = (gsync_tx_ ? static_cast<float>(gsync_tx_) : 512.0f) / 512.0f;
        for (size_t k = tf; k <= tl; ++k) {
            if (tones[k].re != 0 || tones[k].im != 0) {
                tones[k].re *= gs; tones[k].im *= gs;
            }
        }
        if (cfg_.is_atu_c && (tp < tf || tp > tl)) {
            // Keep the downstream pilot present in the pilot band even for narrow profiles.
            tones[tp] = {gs, gs};
        }
        sf_sym_tx_ = 0;
        ++sf_tx_total_;
        ++tx_sf_index_;
        return;
    }

    const uint8_t K = k_tx_ ? k_tx_ : 1;
    const uint8_t R = r_tx_;
    const uint8_t N = static_cast<uint8_t>(K + R);
    uint8_t mux[160] = {};
    uint8_t cw[160] = {};
    mux[0] = sync_byte_for_df(sf_sym_tx_);
    for (uint8_t i = 1; i < K; ++i) mux[i] = next_bearer_byte();

    if (sf_sym_tx_ == 0) {
        tx_crc_running_ = crc8_g992(mux + 1, K - 1, 0x00);
    } else {
        tx_crc_running_ = crc8_g992(mux, K, tx_crc_running_);
    }
    if (sf_sym_tx_ == kSuperframeDataSyms - 1) {
        tx_crc_prev_ = tx_crc_running_;
    }

    tx_scram_.scramble_bytes(mux, K);
    if (R > 0) ReedSolomon::encode(mux, K, R, cw);
    else std::memcpy(cw, mux, K);

    uint8_t bits[1024] = {};
    bytes_to_bits_lsb(cw, N, bits);
    size_t bitpos = 0;
    for (size_t k = tf; k <= tl; ++k) {
        if (k == tp) continue;
        uint8_t nb = bits_tx_[k];
        if (nb < kMinToneBits) continue;
        uint16_t val = 0;
        for (uint8_t j = 0; j < nb; ++j) {
            uint8_t b = bitpos < static_cast<size_t>(N) * 8 ? bits[bitpos] : 0;
            if (b && bitpos < static_cast<size_t>(N) * 8) val |= static_cast<uint16_t>(1u << j);
            ++bitpos;
        }
        ComplexF pt = qam_encode(nb, val);
        uint16_t g = gain_tx_[k] ? gain_tx_[k] : kNominalGainQ11;
        float sc = static_cast<float>(g) / 512.0f;
        tones[k] = {pt.re * sc, pt.im * sc};
    }
    if (cfg_.is_atu_c) {
        uint16_t pg = gain_tx_[kDsPilotTone] ? gain_tx_[kDsPilotTone] : gsync_tx_;
        float sc = static_cast<float>(pg ? pg : kNominalGainQ11) / 512.0f;
        tones[kDsPilotTone] = {sc, sc};
    }
    ++sf_sym_tx_;
}

void SPLDSL_RAM_FUNC(G992Modem::decode_showtime_symbol)(const ComplexF* rx_tones) {
    const size_t rf = rx_first_tone(), rl = rx_last_tone(), rp = rx_pilot_tone();
    const size_t K = k_rx_ ? k_rx_ : 1;
    const size_t R = r_rx_;
    const size_t N = K + R;
    if (N == 0 || N > 160) return;

    // Sync-symbol correlation (uses allocated data tones only).
    float dot = 0.0f, ey = 0.0f, ee = 0.0f;
    for (size_t k = rf; k <= rl; ++k) {
        if (k == rp) continue;
        if (bits_rx_[k] < kMinToneBits) continue;
        ComplexF e = showtime_sync_rx_[k];
        if (e.re * e.re + e.im * e.im < 0.25f) continue;
        float yr = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
        float yi = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
        dot += yr * e.re + yi * e.im;
        ey += yr * yr + yi * yi;
        ee += e.re * e.re + e.im * e.im;
    }
    float cosv = (ey > 1e-9f && ee > 1e-9f) ? dot / std::sqrt(ey * ee) : 0.0f;

    if (cosv > 0.80f) {
        rx_sync_fail_ = 0;
        if (!rx_showtime_locked_) {
            rx_showtime_locked_ = true;
            // The self-synchronizing descrambler has been fed continuously even
            // before superframe lock, so do not reset it here.
            rx_have_prev_crc_ = false;
            rx_crc_running_ = 0;
            // Re-sync the self-synchronizing descrambler by feeding this symbol later.
            atm_rx_delin_.reset();
            sf_sym_rx_ = 0;
            sf_rx_total_ = 0;
        } else if (sf_sym_rx_ != kSuperframeDataSyms) {
            // Unexpected sync symbol: re-align superframe boundary.
            sf_sym_rx_ = 0;
        }
        // Sync symbols are used for superframe alignment and LOS.  Channel and
        // phase tracking are updated from the known MEDLEY sequence and the
        // decision-directed data symbols, avoiding any dependence on the
        // implementation-defined gsync amplitude.
        if (sf_sym_rx_ == kSuperframeDataSyms) {
            sf_sym_rx_ = 0;
            ++sf_rx_total_;
            if (atm_rx_delin_.state() == AtmCellDelineator::State::Sync) unsynced_frames_ = 0;
            else if (++unsynced_frames_ >= 60) { retrain(); return; }
        }
        // Feed zero descrambler state? The next data symbol follows directly.
        return;
    }

    if (rx_showtime_locked_ && sf_sym_rx_ == kSuperframeDataSyms) {
        // Expected sync symbol missed.
        if (++rx_sync_fail_ >= 2) { retrain(); return; }
        sf_sym_rx_ = 0;
        return;
    }
    uint8_t bits[1024] = {};
    size_t bitpos = 0;
    for (size_t k = rf; k <= rl; ++k) {
        if (k == rp) continue;
        uint8_t nb = bits_rx_[k];
        if (nb < kMinToneBits) continue;
        float g = (gain_rx_[k] ? static_cast<float>(gain_rx_[k]) : 512.0f) / 512.0f;
        float yr = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
        float yi = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
        ComplexF pt = {yr / g, yi / g};
        uint16_t val = qam_decode(nb, pt);
        for (uint8_t j = 0; j < nb; ++j) {
            if (bitpos < N * 8) bits[bitpos] = static_cast<uint8_t>((val >> j) & 1u);
            ++bitpos;
        }
        if (rx_showtime_locked_) {
            ComplexF ref = qam_encode(nb, val);
            float rr = ref.re * g, ri = ref.im * g;
            float e2 = rr * rr + ri * ri;
            if (e2 > 1e-6f) {
                float hr = (rx_tones[k].re * rr + rx_tones[k].im * ri) / e2;
                float hi = (rx_tones[k].im * rr - rx_tones[k].re * ri) / e2;
                const float alpha = 0.02f;
                h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
                h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
                float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                if (m2 > 1e-6f) feq_showtime_[k] = {h_est_[k].re / m2, -h_est_[k].im / m2};
            }
        }
    }

    uint8_t cw[160] = {};
    bits_to_bytes_lsb(bits, N * 8, cw);
    if (!rx_showtime_locked_) {
        // Keep the descrambler synchronized to the received bit stream while acquiring sync.
        rx_scram_.descramble_bytes(cw, K);
        return;
    }

    if (R > 0) {
        int corr = ReedSolomon::decode(cw, N, R);
        if (corr > 0) rs_corrected_ += static_cast<uint32_t>(corr);
        else if (corr < 0) ++rs_uncorr_;
    }
    rx_scram_.descramble_bytes(cw, K);

    if (sf_sym_rx_ == 0) {
        if (rx_have_prev_crc_ && cw[0] != rx_crc_expected_next_) ++crc8_errors_;
        rx_crc_running_ = crc8_g992(cw + 1, K - 1, 0x00);
    } else {
        rx_crc_running_ = crc8_g992(cw, K, rx_crc_running_);
    }
    if (sf_sym_rx_ == kSuperframeDataSyms - 1) {
        rx_crc_expected_next_ = rx_crc_running_;
        rx_have_prev_crc_ = true;
    }

    uint8_t cell[kAtmCellBytes];
    for (size_t i = 1; i < K; ++i) {
        uint8_t atm_byte = bit_reverse8(cw[i]);
        if (atm_rx_delin_.push_byte(atm_byte, cell)) handle_rx_atm_cell(cell);
    }
    ++sf_sym_rx_;
}

static float band_energy(const ComplexF* tones, size_t first, size_t last, size_t pilot) {
    float e = 0.0f;
    for (size_t k = first; k <= last; ++k) {
        if (k == pilot) continue;
        e += tones[k].re * tones[k].re + tones[k].im * tones[k].im;
    }
    return e;
}

void SPLDSL_RAM_FUNC(G992Modem::process_atu_c_rx)(const ComplexF* rx_tones) {
    const size_t rf = rx_first_tone(), rl = rx_last_tone(), rp = rx_pilot_tone();
    if (c_reverb1_seen_ && c_sync_timer_ < 1000000u) ++c_sync_timer_;
    const float energy = band_energy(rx_tones, rf, rl, rp);
    const float corr = (c_reverb1_seen_ && energy > kEnergyOff) ? sync_correlation(rx_tones, true) : 0.0f;

    switch (c_phase_) {
        case CPhase::None:
        case CPhase::WaitReverb1:
            // Only accept R-REVERB1 once ATU-C is actually transmitting C-PILOT1 and
            // we see 16 consecutive coherent symbols (rejects G.994.1 tail / ADC noise).
            if (tx_state_ == InitState::Pilot1 && energy > kEnergyOn) {
                if (c_state_syms_ == 0) {
                    train_reverb(rx_tones, 1.0f);
                    c_state_syms_ = 1;
                } else if (sync_correlation(rx_tones, true) > 0.65f) {
                    train_reverb(rx_tones, 0.25f);
                    if (++c_state_syms_ >= 16u) {
                        c_reverb1_seen_ = true;
                        c_sync_timer_ = 16; // Compensate for 16-symbol WaitReverb1 detection latency
                        c_state_syms_ = 0;
                        c_phase_ = CPhase::Reverb1;
                        rx_state_ = InitState::Reverb1;
                        rx_syms_ = 0;
                    }
                } else {
                    train_reverb(rx_tones, 1.0f);
                    c_state_syms_ = 1;
                }
            } else {
                c_state_syms_ = 0;
            }
            break;

        case CPhase::Reverb1:
            if (c_sync_timer_ == 2500) diag_corr_ = corr;
            if (c_sync_timer_ >= 4096) {
                c_phase_ = CPhase::Quiet3;
                rx_state_ = InitState::Quiet2;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.125f);
            }
            break;

        case CPhase::Quiet3:
            if (c_sync_timer_ >= 6656) {
                c_phase_ = CPhase::Reverb2;
                rx_state_ = InitState::Reverb2;
            }
            break;

        case CPhase::Ect:
            break;

        case CPhase::Reverb2:
            if (energy > kEnergyOff && corr > -0.35f) train_reverb(rx_tones, 0.125f);
            if (c_sync_timer_ >= 7550) {
                c_phase_ = CPhase::WaitSegue1;
                rx_state_ = InitState::Reverb2;
            }
            break;

        case CPhase::WaitSegue1:
            if (energy > kEnergyOn && corr < -0.45f) {
                c_phase_ = CPhase::Segue1;
                r_phase_syms_ = 1;
                rx_state_ = InitState::Segue1;
            }
            break;

        case CPhase::Segue1:
            if (++r_phase_syms_ >= 10) {
                rx_cp_ = true;
                rx_sym_offset_ = 6;
                cp_locked_ = false;
                cp_acquire_syms_ = 0;
                std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
                c_phase_ = CPhase::Reverb3;
                rx_state_ = InitState::Reverb3;
            }
            break;

        case CPhase::Reverb3: {
            const bool cp_ok = cp_locked_ || !cfg_.rx_414k;
            if (cfg_.rx_414k && cp_ok && cp_train_syms_ < 32 && energy > kEnergyOn) {
                // Re-train the equalizer on the filtered CP waveform.
                train_reverb(rx_tones, cp_train_syms_ == 0 ? 1.0f : 0.25f, false);
                ++cp_train_syms_;
            } else if (cp_ok && energy > kEnergyOn && corr < -0.45f) {
                c_phase_ = CPhase::Segue2;
                r_phase_syms_ = 1;
                rx_state_ = InitState::Segue2;
            } else if (cp_ok && energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.125f);
            }
            break;
        }

        case CPhase::Segue2:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::MsgRates1;
                rx_state_ = InitState::Rates1;
                msg_stage_ = 0;
                init_rx_count_ = 0;
            }
            break;

        case CPhase::MsgRates1: {
            if (init_rx_count_ == 42) {
                diag_preamble_ok_ = static_cast<uint32_t>(std::fabs(corr) * 1000.0f);
            }
            if (init_rx_count_ < kMaxMsgBits)
                init_rx_bits_[init_rx_count_++] = demod_sync_bit(rx_tones);
            if (init_rx_count_ == 400 && msg_stage_ == 0) {
                uint16_t calc = crc16_g992_init_bits(init_rx_bits_ + 32, 352);
                uint16_t recv = 0;
                for (int i = 0; i < 16; ++i)
                    recv = static_cast<uint16_t>((recv << 1) | (init_rx_bits_[384 + i] & 1u));
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint8_t rb[44] = {};
                bits_to_bytes_lsb(init_rx_bits_ + 32, 352, rb);
                for (int o = 0; o < 4; ++o) {
                    const uint8_t* p = rb + o * 11;
                    RateOption r{};
                    r.us_bi = p[3];
                    r.r_us = p[7]; r.s_us = p[8] ? p[8] : 1; r.i_us = p[9] ? p[9] : 1;
                    r.ds_bi = rates_c1_[o].ds_bi;
                    r.r_ds = rates_c1_[o].r_ds; r.s_ds = rates_c1_[o].s_ds; r.i_ds = rates_c1_[o].i_ds;
                    rates_r1_[o] = r;
                }
                // R-RATES1 may update upstream rate options when C-RATES1 was lacked/echoed.
                for (int o = 0; o < 4; ++o) {
                    if (rates_r1_[o].us_bi) rates_cra_[o].us_bi = rates_r1_[o].us_bi;
                    if (rates_r1_[o].r_us) {
                        rates_cra_[o].r_us = rates_r1_[o].r_us;
                        rates_cra_[o].s_us = rates_r1_[o].s_us;
                        rates_cra_[o].i_us = rates_r1_[o].i_us;
                    }
                }
                msg_stage_ = 1;
            } else if (init_rx_count_ == 464 && msg_stage_ == 1) {
                uint16_t calc = crc16_g992_init_bits(init_rx_bits_ + 400, 48);
                uint16_t recv = 0;
                for (int i = 0; i < 16; ++i)
                    recv = static_cast<uint16_t>((recv << 1) | (init_rx_bits_[448 + i] & 1u));
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint8_t mb = static_cast<uint8_t>(get_field_bits(init_rx_bits_ + 400, 0, 4));
                if (mb >= kMinToneBits && mb <= kMaxToneBits) peer_max_bits_ = mb;
                uint8_t crc_tmp[2] = {};
                pack_crc16_bytes(calc, crc_tmp);
                msg_stage_ = 2;
                c_phase_ = CPhase::Medley;
                rx_state_ = InitState::Medley;
                medley_rx_index_ = 0;
                medley_total_ = kMedleySymbols;
                std::memset(snr_acc_sig_, 0, sizeof(snr_acc_sig_));
                std::memset(snr_acc_err_, 0, sizeof(snr_acc_err_));
            }
            break;
        }

        case CPhase::Medley:
            compute_snr_block(rx_tones, medley_rx_index_, false);
            if (++medley_rx_index_ >= kMedleySymbols) {
                finish_medley_snr(false);
                c_phase_ = CPhase::Reverb4;
                rx_state_ = InitState::Reverb4;
            }
            break;

        case CPhase::Reverb4:
            if (energy > kEnergyOn && corr < -0.45f) {
                c_phase_ = CPhase::Segue3;
                r_phase_syms_ = 1;
                rx_state_ = InitState::Segue3;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.125f);
            }
            break;

        case CPhase::Segue3:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::MsgRA;
                rx_state_ = InitState::MsgRA;
                msg_stage_ = 0;
            }
            break;

        case CPhase::MsgRA: {
            if (msg_stage_ < 15) init_rx_bytes_[msg_stage_++] = demod_qpsk_byte_us(rx_tones);
            if (msg_stage_ == 12) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_, 10);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 10);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint8_t bits80[80] = {};
                bytes_to_bits_lsb(init_rx_bytes_, 10, bits80);
                r_msg_ra_bmax_ = static_cast<uint16_t>(get_field_bits(bits80, 0, 12));
                r_msg_ra_ncloaded_ = static_cast<uint8_t>(get_field_bits(bits80, 32, 8));
                r_msg_ra_k_ = static_cast<uint8_t>(get_field_bits(bits80, 40, 9));
                r_msg_ra_r_ = static_cast<uint8_t>(get_field_bits(bits80, 49, 7));
                r_msg_ra_att_ = static_cast<uint8_t>(get_field_bits(bits80, 25, 7));
                r_msg_ra_margin_ = static_cast<uint8_t>(get_field_bits(bits80, 16, 5));
            } else if (msg_stage_ == 15) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_ + 12, 1);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 13);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                r_rates_ra_byte_ = init_rx_bytes_[12];
                have_r_crc_ra2_ = true;
                c_phase_ = CPhase::ReverbRA;
                rx_state_ = InitState::ReverbRA;
                msg_stage_ = 0;
            }
            break;
        }

        case CPhase::ReverbRA:
            if (energy > kEnergyOn && corr < -0.45f) {
                c_phase_ = CPhase::SegueRA;
                r_phase_syms_ = 1;
                rx_state_ = InitState::SegueRA;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.0625f);
            }
            break;

        case CPhase::SegueRA:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::Msg2;
                rx_state_ = InitState::Msg2;
                msg_stage_ = 0;
            }
            break;

        case CPhase::Msg2: {
            if (msg_stage_ < 9) init_rx_bytes_[msg_stage_++] = demod_qpsk_byte_us(rx_tones);
            if (msg_stage_ == 6) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_, 4);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 4);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint32_t m = static_cast<uint32_t>(init_rx_bytes_[0]) |
                             (static_cast<uint32_t>(init_rx_bytes_[1]) << 8) |
                             (static_cast<uint32_t>(init_rx_bytes_[2]) << 16) |
                             (static_cast<uint32_t>(init_rx_bytes_[3]) << 24);
                r_msg2_bmax_ = static_cast<uint8_t>(std::min<uint32_t>(255, m & 0xFFFu));
            } else if (msg_stage_ == 9) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_ + 6, 1);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 7);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                r_rates2_byte_ = init_rx_bytes_[6];
                int opt = option_from_rate_pattern(r_rates2_byte_);
                if (opt >= 0) sel_ds_opt_ = static_cast<uint8_t>(opt);
                have_r_crc4_ = true;
                c_phase_ = CPhase::Reverb5;
                rx_state_ = InitState::Reverb5;
                msg_stage_ = 0;
            }
            break;
        }

        case CPhase::Reverb5:
            if (energy > kEnergyOn && corr < -0.45f) {
                c_phase_ = CPhase::Segue4;
                r_phase_syms_ = 1;
                rx_state_ = InitState::Segue4;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.0625f);
            }
            break;

        case CPhase::Segue4:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::BG;
                rx_state_ = InitState::BG;
                c_rx_bg_stage_ = 0;
                std::memset(init_rx_bytes_, 0, sizeof(init_rx_bytes_));
            }
            break;

        case CPhase::BG:
            if (c_rx_bg_stage_ < 512)
                init_rx_bytes_[c_rx_bg_stage_++] = demod_qpsk_byte_us(rx_tones);
            if (c_rx_bg_stage_ == 512) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_, 510);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 510);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                parse_bg_downstream(init_rx_bytes_);
                have_r_crc5_ = true;
                c_phase_ = CPhase::Reverb6;
                rx_state_ = InitState::Reverb6;
                c_rx_bg_stage_ = 0;
            }
            break;

        case CPhase::Reverb6:
            if (tx_state_ == InitState::Showtime && energy > kEnergyOn && corr < -0.45f) {
                // R-SEGUE5 starts after the ATU-R sees all ten C-SEGUE3 symbols.
                c_phase_ = CPhase::Segue5;
                r_phase_syms_ = 1;
                rx_state_ = InitState::Segue5;
            }
            break;

        case CPhase::Segue5:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::Showtime;
                rx_state_ = InitState::Showtime;
                rx_showtime_locked_ = false;
            }
            break;

        case CPhase::Showtime:
            decode_showtime_symbol(rx_tones);
            break;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::step_atu_c_tx)(ComplexF* tx_tones) {
    const size_t tf = tx_first_tone(), tl = tx_last_tone();
    const bool narrow = narrow_profile();
    const bool skip_cached_tones = (!cfg_.echo_cancel_enabled || external_echo_ref_) && narrow;
    if (!skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
    auto emit_sync = [&](bool invert) {
        if (!skip_cached_tones) g992_ds_sync_symbol(tx_tones, invert, true, tf, tl);
        tx_sync_sign_ = invert ? -1 : 1;
    };
    auto emit_pilot = [&]() {
        if (skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
        tx_tones[kDsPilotTone] = {1.0f, 0.0f};
    };
    auto build_c_msg_ra_bytes = [&](uint8_t out[6]) {
        uint8_t bits[48] = {};
        set_field_bits(bits, 44, 4, cfg_.target_snr_margin_db & 0x0Fu);
        set_field_bits(bits, 38, 6, 0);   // ATU-R minimum noise margin 0 dB
        set_field_bits(bits, 32, 6, 15);  // ATU-R maximum noise margin +15 dB
        bits_to_bytes_lsb(bits, 48, out);
    };
    auto build_c_msg2_bytes = [&](uint8_t out[4]) {
        // Compute maximum upstream bits/symbol from measured SNR.
        uint32_t total = 0;
        uint8_t cap = std::min<uint8_t>(clamp_bits_cap(cfg_.max_bits_per_tone),
                                        peer_max_bits_ ? peer_max_bits_ : 8);
        for (size_t k = kUsFirstTone; k <= (narrow ? kRx414UsLastTone : kUsLastTone); ++k)
            total += snr_to_bits(snr_db_tone_[k], cfg_.target_snr_margin_db, cap);
        if (total > 511) total = 511;
        c_msg2_bmax_ = static_cast<uint8_t>(total);
        uint32_t m = 0;
        uint32_t att = static_cast<uint32_t>(std::min<uint32_t>(63, att_est_));
        m |= (att & 0x3Fu) << 26;
        m |= (static_cast<uint32_t>(margin_est_ & 0x1Fu)) << 16;
        m |= (total & 0x1FFu);
        out[0] = static_cast<uint8_t>(m & 0xFFu);
        out[1] = static_cast<uint8_t>((m >> 8) & 0xFFu);
        out[2] = static_cast<uint8_t>((m >> 16) & 0xFFu);
        out[3] = static_cast<uint8_t>((m >> 24) & 0xFFu);
    };

    // Pre-training timeline relative to detected R-REVERB1.
    if (tx_state_ == InitState::Quiet2) {
        if (++tx_syms_ >= 128) { tx_state_ = InitState::Pilot1; tx_syms_ = 0; }
        return;
    }
    if (c_reverb1_seen_ && !c_messages_started_) {
        uint32_t t = c_sync_timer_;
        if (t < 512) { emit_pilot(); tx_state_ = InitState::Pilot1; return; }
        if (t < 1024) { emit_sync(false); tx_state_ = InitState::Reverb1; return; }
        if (t < 4096) { emit_pilot(); tx_state_ = InitState::Pilot2; return; }
        if (t < 4608) {
            // Vendor-defined C-ECT: broadband PRBS across tones 1..47 (4.3-202.7 kHz)
            // so the 8-tap echo canceller learns the full analog RC impulse response
            // across both bands and cancels out-of-band CP-discontinuity sidelobes.
            if (narrow && cfg_.rx_414k && cfg_.echo_cancel_enabled) {
                if (!(skip_cached_tones && tx_cache_kind_ == 3 && tx_cp_ == tx_cache_cp_)) {
                    std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
                    g992_ds_medley_symbol(tx_tones, 0, true, 1, 47);
                    for (size_t k = 1; k <= 47; ++k) {
                        tx_tones[k].re *= 0.5f;
                        tx_tones[k].im *= 0.5f;
                    }
                }
            } else {
                emit_sync(false);
            }
            tx_state_ = InitState::Ect;
            return;
        }
        if (t < 6144) { emit_sync(false); tx_state_ = InitState::Reverb2; return; }
        if (t < 6656) { emit_pilot(); tx_state_ = InitState::Pilot3; return; }
        if (t < 7680) { emit_sync(false); tx_state_ = InitState::Reverb3; return; }
        if (t < 7690) { emit_sync(true); tx_state_ = InitState::Segue1; return; }
        // Start C-RATES1/C-CRC1/C-MSG1/C-CRC2 (1072 symbols, CP from C-RATES1 on).
        c_messages_started_ = true;
        tx_cp_ = true;
        uint8_t rates[120] = {};
        for (int o = 0; o < 4; ++o) {
            uint8_t* p = rates + o * 30;
            const RateOption& r = rates_c1_[o];
            p[10] = r.ds_bi; p[17] = r.us_bi;
            p[21] = r.r_ds; p[22] = r.s_ds; p[23] = r.i_ds;
            p[26] = r.r_us; p[27] = r.s_us; p[28] = r.i_us;
        }
        std::memset(init_tx_bits_, 0, sizeof(init_tx_bits_));
        // 4-byte 0x55 prefix (32 bits)
        for (int i = 0; i < 4; ++i)
            for (int b = 0; b < 8; ++b) init_tx_bits_[i * 8 + b] = (0x55u >> b) & 1u;
        bytes_to_bits_lsb(rates, 120, init_tx_bits_ + 32);
        uint16_t crc1 = crc16_g992_init(rates, 120);
        uint8_t crc_b[2]; pack_crc16_bytes(crc1, crc_b);
        bytes_to_bits_lsb(crc_b, 2, init_tx_bits_ + 992);
        uint8_t mb[48] = {};
        build_c_msg1_bits(mb);
        std::memcpy(init_tx_bits_ + 1008, mb, 48);
        uint16_t crc2 = crc16_g992_init_bits(mb, 48);
        pack_crc16_bytes(crc2, crc_b);
        bytes_to_bits_lsb(crc_b, 2, init_tx_bits_ + 1056);
        init_tx_len_ = 1072;
        init_tx_pos_ = 1;
        // Emit the first C-RATES1 bit in this same symbol (no gap after C-SEGUE1).
        emit_sync(init_tx_bits_[0] != 0);
        tx_state_ = InitState::Rates1;
        tx_syms_ = 0;
        return;
    }
    if (!c_reverb1_seen_) {
        emit_pilot();
        tx_state_ = InitState::Pilot1;
        return;
    }

    switch (tx_state_) {
        case InitState::Rates1:
        case InitState::Crc1:
        case InitState::Msg1:
        case InitState::Crc2: {
            uint8_t bit = init_tx_pos_ < init_tx_len_ ? init_tx_bits_[init_tx_pos_++] : 0;
            emit_sync(bit != 0);
            if (init_tx_pos_ >= 1016 && init_tx_pos_ < 1056) tx_state_ = InitState::Msg1;
            if (init_tx_pos_ >= 1056) tx_state_ = InitState::Crc2;
            if (init_tx_pos_ >= init_tx_len_) {
                tx_state_ = InitState::Medley;
                tx_syms_ = 0;
            }
            break;
        }
        case InitState::Medley:
            if (!(skip_cached_tones && tx_syms_ > 0 && cfg_.medley_cache && cfg_.medley_capacity >= 511u * kDsFftN)) {
                if (skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
                g992_ds_medley_symbol(tx_tones, tx_syms_, true, tf, tl);
            }
            if (++tx_syms_ >= kMedleySymbols) {
                tx_state_ = InitState::Reverb4;
                tx_syms_ = 0;
                c_state_syms_ = 0;
            }
            break;
        case InitState::Reverb4:
            emit_sync(false);
            if (have_r_crc_ra2_) {
                if (++c_state_syms_ >= 80) {
                    tx_state_ = InitState::Segue2;
                    tx_syms_ = 0;
                }
            }
            break;
        case InitState::Segue2:
            emit_sync(true);
            if (++tx_syms_ >= 10) {
                // C-RATES-RA/C-CRC-RA1/C-MSG-RA/C-CRC-RA2: 130 bytes at 8 bits/symbol.
                uint8_t block[130] = {};
                for (int o = 0; o < 4; ++o) {
                    uint8_t* p = block + o * 30;
                    const RateOption& r = rates_cra_[o];
                    p[10] = r.ds_bi; p[17] = r.us_bi;
                    p[21] = r.r_ds; p[22] = r.s_ds; p[23] = r.i_ds;
                    p[26] = r.r_us; p[27] = r.s_us; p[28] = r.i_us;
                }
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(block, 120), c2);
                block[120] = c2[0]; block[121] = c2[1];
                build_c_msg_ra_bytes(block + 122);
                pack_crc16_bytes(crc16_g992_init(block + 122, 6), c2);
                block[128] = c2[0]; block[129] = c2[1];
                std::memcpy(init_tx_bits_, block, 130);
                init_tx_len_ = 130;
                tx_syms_ = 0;
                tx_state_ = InitState::RatesRA;
            }
            break;
        case InitState::RatesRA:
        case InitState::CrcRA1:
        case InitState::MsgRA:
        case InitState::CrcRA2: {
            uint8_t byte = tx_syms_ < init_tx_len_ ? init_tx_bits_[tx_syms_] : 0;
            modulate_qpsk_byte_ds(byte, tx_tones);
            ++tx_syms_;
            if (tx_syms_ >= 120 && tx_syms_ < 122) tx_state_ = InitState::CrcRA1;
            else if (tx_syms_ >= 122 && tx_syms_ < 128) tx_state_ = InitState::MsgRA;
            else if (tx_syms_ >= 128) tx_state_ = InitState::CrcRA2;
            if (tx_syms_ >= 130) {
                tx_state_ = InitState::ReverbRA;
                tx_syms_ = 0;
                c_state_syms_ = 0;
            }
            break;
        }
        case InitState::ReverbRA:
            emit_sync(false);
            if (have_r_crc4_) {
                if (++c_state_syms_ >= 80) {
                    tx_state_ = InitState::SegueRA;
                    tx_syms_ = 0;
                }
            }
            break;
        case InitState::SegueRA:
            emit_sync(true);
            if (++tx_syms_ >= 10) {
                // Choose upstream option based on measured upstream SNR.
                uint8_t cap = std::min<uint8_t>(clamp_bits_cap(cfg_.max_bits_per_tone),
                                                peer_max_bits_ ? peer_max_bits_ : 8);
                size_t supported = 0;
                for (size_t k = kUsFirstTone; k <= (narrow ? kRx414UsLastTone : kUsLastTone); ++k)
                    supported += snr_to_bits(snr_db_tone_[k], cfg_.target_snr_margin_db, cap);
                int chosen = 3;
                for (int i = 0; i < 4; ++i) {
                    const RateOption& r = rates_cra_[i];
                    size_t need = static_cast<size_t>(r.us_bi + 1 + r.r_us) * 8u;
                    if (need <= supported) { chosen = i; break; }
                }
                sel_us_opt_ = static_cast<uint8_t>(chosen);

                // C-MSG2 / C-CRC3 / C-RATES2 / C-CRC4 / C-B&G / C-CRC5 = 73 symbols.
                uint8_t block[73] = {};
                build_c_msg2_bytes(block);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(block, 4), c2);
                block[4] = c2[0]; block[5] = c2[1];
                block[6] = static_cast<uint8_t>(((sel_ds_opt_ + 1) << 4) | (sel_us_opt_ + 1));
                pack_crc16_bytes(crc16_g992_init(block + 6, 1), c2);
                block[7] = c2[0]; block[8] = c2[1];
                build_bg_upstream(block + 9);
                pack_crc16_bytes(crc16_g992_init(block + 9, 62), c2);
                block[71] = c2[0]; block[72] = c2[1];
                std::memcpy(init_tx_bits_, block, 73);
                init_tx_len_ = 73;
                tx_syms_ = 0;
                tx_state_ = InitState::Msg2;
            }
            break;
        case InitState::Msg2:
        case InitState::Crc3:
        case InitState::Rates2:
        case InitState::Crc4:
        case InitState::BG:
        case InitState::Crc5: {
            uint8_t byte = tx_syms_ < init_tx_len_ ? init_tx_bits_[tx_syms_] : 0;
            modulate_qpsk_byte_ds(byte, tx_tones);
            ++tx_syms_;
            if (tx_syms_ >= 4 && tx_syms_ < 6) tx_state_ = InitState::Crc3;
            else if (tx_syms_ >= 6 && tx_syms_ < 7) tx_state_ = InitState::Rates2;
            else if (tx_syms_ >= 7 && tx_syms_ < 9) tx_state_ = InitState::Crc4;
            else if (tx_syms_ >= 9 && tx_syms_ < 71) tx_state_ = InitState::BG;
            else if (tx_syms_ >= 71) tx_state_ = InitState::Crc5;
            if (tx_syms_ >= 73) {
                tx_state_ = InitState::Reverb5;
                tx_syms_ = 0;
            }
            break;
        }
        case InitState::Reverb5:
            emit_sync(false);
            if (have_r_crc5_) {
                tx_state_ = InitState::Segue3;
                tx_syms_ = 0;
            }
            break;
        case InitState::Segue3:
            emit_sync(true);
            if (++tx_syms_ >= 10) {
                tx_state_ = InitState::Showtime;
                tx_syms_ = 0;
                tx_cp_ = true;
                apply_final_showtime_params();
            }
            break;
        case InitState::Showtime:
            encode_showtime_symbol(tx_tones);
            break;
        default:
            break;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::process_atu_r_rx)(const ComplexF* rx_tones) {
    const size_t rf = rx_first_tone(), rl = rx_last_tone(), rp = rx_pilot_tone();
    const float energy = band_energy(rx_tones, rf, rl, rp);
    const float corr = energy > kEnergyOff ? sync_correlation(rx_tones, true) : 0.0f;

    switch (r_rx_phase_) {
        case RPhase::None:
        case RPhase::WaitPilot: {
            float pilot_mag2 = 0.0f;
            if (cfg_.rx_414k) {
                // Tone 64 (276 kHz) aliases to bin 32 when sampled at 414 kHz.
                pilot_mag2 = rx_tones[32].re * rx_tones[32].re + rx_tones[32].im * rx_tones[32].im;
            } else {
                pilot_mag2 = rx_tones[kDsPilotTone].re * rx_tones[kDsPilotTone].re +
                             rx_tones[kDsPilotTone].im * rx_tones[kDsPilotTone].im;
            }
            // Require a sustained C-PILOT1 tone (16 consecutive symbols above floor)
            // so G.994.1 tail / ADC noise cannot false-trigger R-REVERB1 while ATU-C
            // is still finishing G.994.1.
            if (pilot_mag2 > 5.0e7f) {
                if (++r_rx_syms_ >= 16u) {
                    r_pilot1_seen_ = true;
                    r_phase_ = RPhase::Quiet2;
                    r_phase_syms_ = 0;
                    r_rx_phase_ = RPhase::Quiet2;
                    r_rx_syms_ = 0;
                    rx_state_ = InitState::Quiet2;
                }
            } else {
                r_rx_syms_ = 0;
            }
            break;
        }

        case RPhase::Quiet2:
            // Wait for the ATU-C to start C-REVERB1/C-PILOT2; training begins when energy appears.
            if (energy > kEnergyOn) train_reverb(rx_tones, 0.25f);
            if (r_phase_ == RPhase::Reverb1) r_rx_phase_ = RPhase::Reverb1;
            else if (r_phase_ == RPhase::Quiet3 || r_phase_ == RPhase::Ect) r_rx_phase_ = RPhase::Quiet3;
            else if (r_phase_ == RPhase::Reverb2) r_rx_phase_ = RPhase::Reverb2;
            else if (r_phase_ == RPhase::Reverb3) r_rx_phase_ = RPhase::Reverb3;
            break;

        case RPhase::Reverb1:
        case RPhase::Quiet3:
        case RPhase::Ect:
            if (r_phase_ == RPhase::Quiet3 && r_phase_syms_ == 1500) diag_corr_ = corr;
            if (energy > kEnergyOn) train_reverb(rx_tones, 0.125f);
            if (r_phase_ == RPhase::Reverb2) { r_rx_phase_ = RPhase::Reverb2; r_rx_syms_ = 0; }
            else if (r_phase_ == RPhase::Reverb3) r_rx_phase_ = RPhase::Reverb3;
            break;

        case RPhase::Reverb2:
            // C-REVERB3 starts after the 512-symbol C-PILOT3 silence gap during which
            // 160-203 kHz carrier phase can rotate ~180 deg from crystal ppm offset.
            // Re-lock FEQ on 64 symbols of actual C-REVERB3 energy before arming C-SEGUE1
            // detection so stale FEQ cannot false-trigger Segue1 on the start of C-REVERB3.
            if (r_rx_syms_ < 64u) {
                if (energy > kEnergyOn) {
                    train_reverb(rx_tones, r_rx_syms_ < 8u ? 0.5f : 0.25f);
                    ++r_rx_syms_;
                }
            } else if (energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::Segue1;
                r_rx_syms_ = 1;
            } else if (energy > kEnergyOn) {
                train_reverb(rx_tones, 0.125f);
            }
            if (r_phase_ == RPhase::Reverb3) r_rx_phase_ = RPhase::Reverb3;
            break;

        case RPhase::Reverb3:
            // Receiving C-REVERB3 (normal) then C-SEGUE1 (inverted, no CP), then C-RATES1 (CP).
            if (r_phase_ != RPhase::Reverb3 && r_phase_ != RPhase::MsgRates1) {
                if (energy > kEnergyOn && corr < -0.45f) {
                    r_rx_phase_ = RPhase::Segue1;
                    r_rx_syms_ = 1;
                } else if (energy > kEnergyOff) {
                    train_reverb(rx_tones, 0.125f);
                }
            } else if (r_phase_ == RPhase::Reverb3 && energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::Segue1;
                r_rx_syms_ = 1;
            } else if (energy > kEnergyOff) {
                train_reverb(rx_tones, 0.0625f);
            }
            break;

        case RPhase::Segue1:
            if (r_rx_syms_ < 4u && !(energy > kEnergyOn && corr < -0.35f)) {
                r_rx_phase_ = (r_phase_ == RPhase::Reverb3) ? RPhase::Reverb3 : RPhase::Reverb2;
                r_rx_syms_ = 64u;
                break;
            }
            if (++r_rx_syms_ >= 10) {
                rx_cp_ = true;
                rx_sym_offset_ = 6;
                cp_locked_ = false;
                cp_acquire_syms_ = 0;
                std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
                if (cfg_.rx_414k) {
                    // The 4-block CP receiver has a two-symbol processing latency.
                    r_rx_phase_ = RPhase::Segue2;
                    r_rx_syms_ = 0;
                } else {
                    r_rx_phase_ = RPhase::MsgRates1;
                    rx_state_ = InitState::Rates1;
                    msg_stage_ = 0;
                    init_rx_count_ = 0;
                }
            }
            break;

        case RPhase::Segue2:
            if (++r_rx_syms_ >= 2) {
                r_rx_phase_ = RPhase::MsgRates1;
                rx_state_ = InitState::Rates1;
                msg_stage_ = 0;
                init_rx_count_ = 0;
            }
            break;

        case RPhase::MsgRates1: {
            if (cfg_.rx_414k && cp_locked_ && init_rx_count_ < 32 && energy > kEnergyOn) {
                uint8_t known = static_cast<uint8_t>((0x55u >> (init_rx_count_ & 7u)) & 1u);
                float palpha = (init_rx_count_ <= 27) ? 1.0f : 0.5f;
                train_reverb(rx_tones, palpha, known != 0);
            }
            if (init_rx_count_ == 42) {
                diag_preamble_ok_ = static_cast<uint32_t>(std::fabs(corr) * 1000.0f);
            }
            if (init_rx_count_ < kMaxMsgBits)
                init_rx_bits_[init_rx_count_++] = demod_sync_bit(rx_tones);
            if (init_rx_count_ == 1008 && msg_stage_ == 0) {
                uint16_t calc = crc16_g992_init_bits(init_rx_bits_ + 32, 960);
                uint16_t recv = 0;
                for (int i = 0; i < 16; ++i)
                    recv = static_cast<uint16_t>((recv << 1) | (init_rx_bits_[992 + i] & 1u));
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint8_t rb[120] = {};
                bits_to_bytes_lsb(init_rx_bits_ + 32, 960, rb);
                parse_c_rates(rb, rates_c1_);
                for (int i = 0; i < 4; ++i) rates_cra_[i] = rates_c1_[i];
                msg_stage_ = 1;
            } else if (init_rx_count_ == 1072 && msg_stage_ == 1) {
                uint16_t calc = crc16_g992_init_bits(init_rx_bits_ + 1008, 48);
                uint16_t recv = 0;
                for (int i = 0; i < 16; ++i)
                    recv = static_cast<uint16_t>((recv << 1) | (init_rx_bits_[1056 + i] & 1u));
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                uint8_t mb = static_cast<uint8_t>(get_field_bits(init_rx_bits_ + 1008, 0, 4));
                if (mb >= kMinToneBits && mb <= kMaxToneBits) {
                    c_msg1_max_bits_ = mb;
                    peer_max_bits_ = mb;
                }
                have_c_crc2_ = true;
                r_rx_phase_ = RPhase::Medley;
                rx_state_ = InitState::Medley;
                medley_rx_index_ = 0;
                medley_total_ = kMedleySymbols;
                std::memset(snr_acc_sig_, 0, sizeof(snr_acc_sig_));
                std::memset(snr_acc_err_, 0, sizeof(snr_acc_err_));
                msg_stage_ = 0;
            }
            break;
        }

        case RPhase::Medley:
            compute_snr_block(rx_tones, medley_rx_index_, true);
            if (++medley_rx_index_ >= kMedleySymbols) {
                finish_medley_snr(true);
                r_rx_phase_ = RPhase::Reverb4;
                rx_state_ = InitState::Reverb4;
            }
            break;

        case RPhase::Reverb4:
            if (energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::Segue3;
                r_rx_syms_ = 1;
                rx_state_ = InitState::Segue2;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.125f);
            }
            break;

        case RPhase::Segue3:
            if (++r_rx_syms_ >= 10) {
                r_rx_phase_ = RPhase::MsgRA;
                rx_state_ = InitState::MsgRA;
                msg_stage_ = 0;
            }
            break;

        case RPhase::MsgRA: {
            if (msg_stage_ < 130) init_rx_bytes_[msg_stage_++] = demod_qpsk_byte_ds(rx_tones);
            if (msg_stage_ == 122) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_, 120);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 120);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                parse_c_rates(init_rx_bytes_, rates_cra_);
            } else if (msg_stage_ == 130) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_ + 122, 6);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 128);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                have_c_crc_ra2_ = true;
                r_rx_phase_ = RPhase::ReverbRA;
                rx_state_ = InitState::ReverbRA;
                msg_stage_ = 0;
            }
            break;
        }

        case RPhase::ReverbRA:
            if (energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::SegueRA;
                r_rx_syms_ = 1;
                rx_state_ = InitState::SegueRA;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.0625f);
            }
            break;

        case RPhase::SegueRA:
            if (++r_rx_syms_ >= 10) {
                r_rx_phase_ = RPhase::Msg2;
                rx_state_ = InitState::Msg2;
                msg_stage_ = 0;
            }
            break;

        case RPhase::Msg2: {
            if (msg_stage_ < 73) init_rx_bytes_[msg_stage_++] = demod_qpsk_byte_ds(rx_tones);
            if (msg_stage_ == 6) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_, 4);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 4);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
            } else if (msg_stage_ == 9) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_ + 6, 1);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 7);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                c_rates2_byte_ = init_rx_bytes_[6];
                uint8_t ds_opt = (c_rates2_byte_ >> 4) & 0x0Fu;
                uint8_t us_opt = c_rates2_byte_ & 0x0Fu;
                if (ds_opt >= 1 && ds_opt <= 4) sel_ds_opt_ = static_cast<uint8_t>(ds_opt - 1);
                if (us_opt >= 1 && us_opt <= 4) sel_us_opt_ = static_cast<uint8_t>(us_opt - 1);
            } else if (msg_stage_ == 73) {
                uint16_t calc = crc16_g992_init(init_rx_bytes_ + 9, 62);
                uint16_t recv = unpack_crc16_bytes(init_rx_bytes_ + 71);
                if (recv != calc) { msg_error_ = true; ++init_crc_fail_; } else ++init_crc_pass_;
                parse_bg_upstream(init_rx_bytes_ + 9);
                have_c_crc5_ = true;
                r_rx_phase_ = RPhase::Reverb5;
                rx_state_ = InitState::Reverb5;
                msg_stage_ = 0;
            }
            break;
        }

        case RPhase::Reverb5:
            if (energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::Reverb6;
                r_rx_syms_ = 1;
                rx_state_ = InitState::Reverb6;
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.0625f);
            }
            break;

        case RPhase::Reverb6:
            // This phase is reused to count C-SEGUE3 (10 symbols); then downstream SHOWTIME starts.
            if (++r_rx_syms_ >= 10) {
                have_c_crc3_seg_ = true;
                r_rx_phase_ = RPhase::Showtime;
                rx_state_ = InitState::Showtime;
                rx_showtime_locked_ = false;
            }
            break;

        case RPhase::ReverbRAHold:
        case RPhase::Reverb5Hold:
        case RPhase::Segue4:
        case RPhase::BG:
        case RPhase::Segue5:
            break;

        case RPhase::Showtime:
            decode_showtime_symbol(rx_tones);
            break;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::step_atu_r_tx)(ComplexF* tx_tones) {
    const size_t tf = tx_first_tone(), tl = tx_last_tone();
    const bool narrow = narrow_profile();
    const bool skip_cached_tones = (!cfg_.echo_cancel_enabled || external_echo_ref_) && narrow;
    if (!skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
    auto emit_sync = [&](bool invert) {
        if (!skip_cached_tones) g992_us_sync_symbol(tx_tones, invert, true, tf, tl);
        tx_sync_sign_ = invert ? -1 : 1;
    };
    auto emit_block_byte = [&](uint8_t byte) {
        modulate_qpsk_byte_us(byte, tx_tones);
    };

    switch (r_phase_) {
        case RPhase::None:
        case RPhase::WaitPilot:
            if (r_pilot1_seen_) {
                r_phase_ = RPhase::Quiet2;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Quiet2;
            }
            break;

        case RPhase::Quiet2:
            tx_state_ = InitState::Quiet2;
            if (++r_phase_syms_ >= 128) {
                r_phase_ = RPhase::Reverb1;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Reverb1;
            }
            break;

        case RPhase::Reverb1:
            tx_state_ = InitState::Reverb1;
            emit_sync(false);
            if (++r_phase_syms_ >= 4096) { r_phase_ = RPhase::Quiet3; r_phase_syms_ = 0; }
            break;

        case RPhase::Quiet3:
            tx_state_ = InitState::Quiet2;
            if (++r_phase_syms_ >= 2048) { r_phase_ = RPhase::Ect; r_phase_syms_ = 0; }
            break;

        case RPhase::Ect:
            tx_state_ = InitState::Ect;
            // Vendor-defined R-ECT: broadband PRBS across tones 1..31 (4.3-133.7 kHz)
            // so the 8-tap echo canceller learns the full analog RC impulse response.
            if (narrow && cfg_.rx_414k && cfg_.echo_cancel_enabled) {
                if (!(skip_cached_tones && tx_cache_kind_ == 3 && tx_cp_ == tx_cache_cp_)) {
                    std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
                    g992_us_medley_symbol(tx_tones, 0, true, 1, 31);
                    for (size_t k = 1; k <= 31; ++k) {
                        tx_tones[k].re *= 0.6f;
                        tx_tones[k].im *= 0.6f;
                    }
                }
            } else {
                emit_sync(false);
            }
            if (++r_phase_syms_ >= 512) { r_phase_ = RPhase::Reverb2; r_phase_syms_ = 0; }
            break;

        case RPhase::Reverb2:
            tx_state_ = InitState::Reverb2;
            emit_sync(false);
            if (++r_phase_syms_ >= 1024) { r_phase_ = RPhase::Segue1; r_phase_syms_ = 0; }
            break;

        case RPhase::Segue1:
            tx_state_ = InitState::Segue1;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                r_phase_ = RPhase::Reverb3;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Reverb3;
            }
            break;

        case RPhase::Reverb3:
            tx_state_ = InitState::Reverb3;
            tx_cp_ = true;
            emit_sync(false);
            if (have_c_crc2_) {
                if (++r_phase_syms_ >= 20) {
                    r_phase_ = RPhase::Segue2;
                    r_phase_syms_ = 0;
                }
            }
            break;

        case RPhase::Segue2:
            tx_state_ = InitState::Segue2;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                r_phase_ = RPhase::MsgRates1;
                r_phase_syms_ = 0;
                r_tx_msg_len_ = 0;
                r_tx_msg_pos_ = 0;
            }
            break;

        case RPhase::MsgRates1: {
            // 464 symbols: R-RATES1(384) + R-CRC1(16) + R-MSG1(48) + R-CRC2(16)
            if (r_tx_msg_pos_ == 0 && r_tx_msg_len_ == 0) {
                uint8_t rb[44] = {};
                build_r_rates1(rb);
                uint8_t prefix[4] = {0x55, 0x55, 0x55, 0x55};
                for (int i = 0; i < 4; ++i)
                    for (int b = 0; b < 8; ++b)
                        r_tx_msg_[i * 8 + b] = (prefix[i] >> b) & 1u;
                bytes_to_bits_lsb(rb, 44, r_tx_msg_ + 32);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(rb, 44), c2);
                bytes_to_bits_lsb(c2, 2, r_tx_msg_ + 384);
                uint8_t mb[48] = {};
                build_r_msg1_bits(mb);
                std::memcpy(r_tx_msg_ + 400, mb, 48);
                pack_crc16_bytes(crc16_g992_init_bits(mb, 48), c2);
                bytes_to_bits_lsb(c2, 2, r_tx_msg_ + 448);
                r_tx_msg_len_ = 464;
                r_tx_msg_pos_ = 0;
                r_phase_ = RPhase::MsgRates1;
            }
            uint8_t bit = r_tx_msg_pos_ < r_tx_msg_len_ ? r_tx_msg_[r_tx_msg_pos_++] : 0;
            emit_sync(bit != 0);
            if (r_tx_msg_pos_ >= 400 && r_tx_msg_pos_ < 448) tx_state_ = InitState::Msg1;
            if (r_tx_msg_pos_ >= 448) tx_state_ = InitState::Crc2;
            if (r_tx_msg_pos_ >= r_tx_msg_len_) {
                r_phase_ = RPhase::Medley;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Medley;
            }
            break;
        }

        case RPhase::Medley:
            tx_state_ = InitState::Medley;
            if (!(skip_cached_tones && r_phase_syms_ > 0 && cfg_.medley_cache && cfg_.medley_capacity >= 511u * kUsFftN)) {
                if (skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
                g992_us_medley_symbol(tx_tones, r_phase_syms_, true, tf, tl);
            }
            if (++r_phase_syms_ >= kMedleySymbols) {
                r_phase_ = RPhase::Reverb4;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Reverb4;
            }
            break;

        case RPhase::Reverb4:
            tx_state_ = InitState::Reverb4;
            emit_sync(false);
            if (++r_phase_syms_ >= 128) { r_phase_ = RPhase::Segue3; r_phase_syms_ = 0; }
            break;

        case RPhase::Segue3: {
            tx_state_ = InitState::Segue3;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                // Build R-MSG-RA/R-CRC-RA1/R-RATES-RA/R-CRC-RA2 = 15 bytes.
                uint8_t cap = std::min<uint8_t>(clamp_bits_cap(cfg_.max_bits_per_tone),
                                                peer_max_bits_ ? peer_max_bits_ : 8);
                size_t supported = 0;
                for (size_t k = kDsFirstTone; k <= (narrow ? kRx414DsLastTone : kDsLastTone); ++k) {
                    if (k == kDsPilotTone) continue;
                    supported += snr_to_bits(snr_db_tone_[k], cfg_.target_snr_margin_db, cap);
                }
                int chosen = 3;
                for (int i = 0; i < 4; ++i) {
                    const RateOption& r = rates_c1_[i];
                    size_t need = static_cast<size_t>(r.ds_bi + 1 + r.r_ds) * 8u;
                    if (need <= supported) { chosen = i; break; }
                }
                sel_ds_opt_ = static_cast<uint8_t>(chosen);
                const RateOption& dsopt = rates_c1_[sel_ds_opt_];
                size_t target_bits = static_cast<size_t>(dsopt.ds_bi + 1 + dsopt.r_ds) * 8u;
                uint8_t tmp_bits[kDsNumTones] = {};
                uint16_t tmp_gain[kDsNumTones] = {};
                size_t active = 0;
                uint8_t mm = 0;
                allocate_bits(snr_db_tone_, kDsFirstTone,
                              narrow ? kRx414DsLastTone : kDsLastTone,
                              kDsPilotTone, cap, target_bits, tmp_bits, tmp_gain, &active, &mm);
                uint8_t bits80[80] = {};
                set_field_bits(bits80, 49, 7, dsopt.r_ds & 0x7Fu);
                set_field_bits(bits80, 40, 9, (dsopt.ds_bi + 1) & 0x1FFu);
                set_field_bits(bits80, 32, 8, active & 0xFFu);
                set_field_bits(bits80, 25, 7, att_est_ & 0x7Fu);
                set_field_bits(bits80, 21, 4, 6); // coding gain = 3 dB (0.5 dB steps)
                set_field_bits(bits80, 16, 5, margin_est_ & 0x1Fu);
                set_field_bits(bits80, 0, 12, std::min<size_t>(supported, 4095));
                uint8_t block[15] = {};
                bits_to_bytes_lsb(bits80, 80, block);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(block, 10), c2);
                block[10] = c2[0]; block[11] = c2[1];
                block[12] = rate_pattern_from_option(sel_ds_opt_);
                pack_crc16_bytes(crc16_g992_init(block + 12, 1), c2);
                block[13] = c2[0]; block[14] = c2[1];
                std::memcpy(r_tx_msg_, block, 15);
                r_tx_msg_len_ = 15;
                r_tx_msg_pos_ = 0;
                r_phase_ = RPhase::MsgRA;
                r_phase_syms_ = 0;
                tx_state_ = InitState::MsgRA;
            }
            break;
        }

        case RPhase::MsgRA:
            tx_state_ = InitState::MsgRA;
            emit_block_byte(r_tx_msg_pos_ < r_tx_msg_len_ ? r_tx_msg_[r_tx_msg_pos_++] : 0);
            if (r_tx_msg_pos_ >= r_tx_msg_len_) {
                r_phase_ = RPhase::ReverbRA;
                r_phase_syms_ = 0;
                tx_state_ = InitState::ReverbRA;
                r_tx_reverb_ra_hold_ = false;
            }
            break;

        case RPhase::ReverbRA:
            tx_state_ = InitState::ReverbRA;
            emit_sync(false);
            if (have_c_crc_ra2_) {
                if (++r_phase_syms_ >= 64) {
                    r_phase_ = RPhase::SegueRA;
                    r_phase_syms_ = 0;
                }
            }
            break;

        case RPhase::SegueRA:
            tx_state_ = InitState::SegueRA;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                // Build R-MSG2/R-CRC3/R-RATES2/R-CRC4 = 9 bytes.
                uint8_t cap = std::min<uint8_t>(clamp_bits_cap(cfg_.max_bits_per_tone),
                                                peer_max_bits_ ? peer_max_bits_ : 8);
                size_t supported = 0;
                for (size_t k = kDsFirstTone; k <= (narrow ? kRx414DsLastTone : kDsLastTone); ++k) {
                    if (k == kDsPilotTone) continue;
                    supported += snr_to_bits(snr_db_tone_[k], cfg_.target_snr_margin_db, cap);
                }
                int chosen = 3;
                for (int i = 0; i < 4; ++i) {
                    const RateOption& r = rates_cra_[i];
                    size_t need = static_cast<size_t>(r.ds_bi + 1 + r.r_ds) * 8u;
                    if (need <= supported) { chosen = i; break; }
                }
                sel_ds_opt_ = static_cast<uint8_t>(chosen);
                uint32_t m = 0;
                m |= (static_cast<uint32_t>(att_est_ & 0x7Fu)) << 25;
                m |= (static_cast<uint32_t>(margin_est_ & 0x1Fu)) << 16;
                m |= static_cast<uint32_t>(std::min<size_t>(supported, 4095));
                uint8_t block[9] = {};
                block[0] = static_cast<uint8_t>(m & 0xFF);
                block[1] = static_cast<uint8_t>((m >> 8) & 0xFF);
                block[2] = static_cast<uint8_t>((m >> 16) & 0xFF);
                block[3] = static_cast<uint8_t>((m >> 24) & 0xFF);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(block, 4), c2);
                block[4] = c2[0]; block[5] = c2[1];
                block[6] = rate_pattern_from_option(sel_ds_opt_);
                pack_crc16_bytes(crc16_g992_init(block + 6, 1), c2);
                block[7] = c2[0]; block[8] = c2[1];
                std::memcpy(r_tx_msg_, block, 9);
                r_tx_msg_len_ = 9;
                r_tx_msg_pos_ = 0;
                r_phase_ = RPhase::Msg2;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Msg2;
            }
            break;

        case RPhase::Msg2:
            tx_state_ = InitState::Msg2;
            emit_block_byte(r_tx_msg_pos_ < r_tx_msg_len_ ? r_tx_msg_[r_tx_msg_pos_++] : 0);
            if (r_tx_msg_pos_ >= r_tx_msg_len_) {
                r_phase_ = RPhase::Reverb5;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Reverb5;
            }
            break;

        case RPhase::Reverb5:
            tx_state_ = InitState::Reverb5;
            emit_sync(false);
            if (have_c_crc5_) {
                if (++r_phase_syms_ >= 64) {
                    r_phase_ = RPhase::Segue4;
                    r_phase_syms_ = 0;
                }
            }
            break;

        case RPhase::ReverbRAHold:
        case RPhase::Reverb5Hold:
            break;

        case RPhase::Segue4:
            tx_state_ = InitState::Segue4;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                // Build R-B&G (510 bytes) + R-CRC5 (2 bytes).
                uint8_t bg[510] = {};
                build_bg_downstream(bg);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(bg, 510), c2);
                std::memcpy(r_tx_msg_, bg, 510);
                r_tx_msg_[510] = c2[0];
                r_tx_msg_[511] = c2[1];
                r_tx_msg_len_ = 512;
                r_tx_msg_pos_ = 0;
                r_phase_ = RPhase::BG;
                r_phase_syms_ = 0;
                tx_state_ = InitState::BG;
            }
            break;

        case RPhase::BG:
            tx_state_ = InitState::BG;
            emit_block_byte(r_tx_msg_pos_ < r_tx_msg_len_ ? r_tx_msg_[r_tx_msg_pos_++] : 0);
            if (r_tx_msg_pos_ >= r_tx_msg_len_) {
                r_phase_ = RPhase::Reverb6;
                r_phase_syms_ = 0;
                tx_state_ = InitState::Reverb6;
            }
            break;

        case RPhase::Reverb6:
            tx_state_ = InitState::Reverb6;
            emit_sync(false);
            if (have_c_crc3_seg_) {
                r_phase_ = RPhase::Segue5;
                r_phase_syms_ = 0;
            }
            break;

        case RPhase::Segue5:
            tx_state_ = InitState::Segue5;
            emit_sync(true);
            if (++r_phase_syms_ >= 10) {
                r_phase_ = RPhase::Showtime;
                tx_state_ = InitState::Showtime;
                tx_syms_ = 0;
                tx_cp_ = true;
                apply_final_showtime_params();
            }
            break;

        case RPhase::Showtime:
            tx_state_ = InitState::Showtime;
            encode_showtime_symbol(tx_tones);
            break;
    }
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
        bool was_atu_c = cfg_.is_atu_c;
        // Rebuild the active narrow/full profile now that peer_is_spldsl() is known.
        build_reverb_patterns();
    // Precompute the 511 MEDLEY TX waveforms into the caller-supplied SRAM cache
    // so MEDLEY runs in ~1.5 us/symbol instead of running an IFFT on every symbol.
    if (cfg_.medley_cache && narrow_profile()) {
        const size_t n_fft = cfg_.is_atu_c ? kDsFftN : kUsFftN;
        if (cfg_.medley_capacity >= 511u * n_fft) {
            const bool saved_cp = tx_cp_;
            tx_cp_ = false;
            const size_t tf = tx_first_tone(), tl = tx_last_tone();
            ComplexF mt[kDsNumTones];
            for (uint32_t m = 0; m < 511u; ++m) {
                if (cfg_.is_atu_c) {
                    std::memset(mt, 0, sizeof(mt));
                    g992_ds_medley_symbol(mt, m, true, tf, tl);
                } else {
                    std::memset(mt, 0, sizeof(mt));
                    g992_us_medley_symbol(mt, m, true, tf, tl);
                }
                synthesize_dmt_tx(mt, cfg_.medley_cache + static_cast<size_t>(m) * n_fft);
            }
            tx_cp_ = saved_cp;
        }
    }
        build_rate_options();
        init_rx_frontend();
        tx_cp_ = false;
        rx_cp_ = false;
        c_reverb1_seen_ = false;
        c_messages_started_ = false;
        c_sync_timer_ = 0;
        c_state_syms_ = 0;
        r_pilot1_seen_ = false;
        r_phase_syms_ = 0;
        r_rx_syms_ = 0;
        if (was_atu_c) {
            c_phase_ = CPhase::WaitReverb1;
            tx_state_ = InitState::Quiet2;
            rx_state_ = InitState::Reverb1;
            tx_syms_ = 0;
        } else {
            r_phase_ = RPhase::WaitPilot;
            r_rx_phase_ = RPhase::WaitPilot;
            tx_state_ = InitState::Quiet2;
            rx_state_ = InitState::Quiet2;
        }
        msg_stage_ = 0;
        msg_symbol_index_ = 0;
        msg_error_ = false;
    init_crc_pass_ = 0;
    init_crc_fail_ = 0;
    diag_corr_ = 0.0f;
    diag_preamble_ok_ = 0;
        update_overall_state();
    }
    return written;
}

void SPLDSL_RAM_FUNC(G992Modem::set_echo_reference)(const int16_t* tx_414, size_t count) {
    if (!tx_414 || count == 0) {
        external_echo_ref_ = false;
        return;
    }
    const size_t n = std::min(count, static_cast<size_t>(kRx414SymLen));
    std::memcpy(last_tx_414_, tx_414, n * sizeof(int16_t));
    last_tx_414_len_ = n;
    external_echo_ref_ = true;
}

size_t SPLDSL_RAM_FUNC(G992Modem::step_dmt_symbol)(const int16_t* rx_samples, size_t rx_count,
                                  int16_t* out_tx_q15, size_t max_tx) {
    if (!out_tx_q15) return 0;
    if (state_ == InitState::Offline || state_ == InitState::G994_Handshake) {
        const size_t out_len = tx_symbol_samples();
        if (max_tx < out_len) return 0;
        std::memset(out_tx_q15, 0, out_len * sizeof(int16_t));
        return out_len;
    }
    ++rx_syms_;
    ComplexF rx_tones[kDsNumTones] = {};
    uint64_t p0 = prof_now_us_ ? prof_now_us_() : 0;
    analyze_rx(rx_samples, rx_count, rx_tones);
    uint64_t p1 = prof_now_us_ ? prof_now_us_() : 0;
    if (cfg_.is_atu_c) process_atu_c_rx(rx_tones);
    else process_atu_r_rx(rx_tones);
    uint64_t p2 = prof_now_us_ ? prof_now_us_() : 0;

    const InitState prev_tx_state = tx_state_;
    const uint32_t prev_medley_idx = cfg_.is_atu_c ? tx_syms_ : r_phase_syms_;
    tx_sync_sign_ = 0;
    ComplexF tx_tones[kDsNumTones] = {};
    if (cfg_.is_atu_c) step_atu_c_tx(tx_tones);
    else step_atu_r_tx(tx_tones);
    uint64_t p3 = prof_now_us_ ? prof_now_us_() : 0;
    const size_t out_len = tx_symbol_samples();
    if (max_tx < out_len) return 0;
    const size_t n_fft = cfg_.is_atu_c ? kDsFftN : kUsFftN;
    const size_t n_cp = cfg_.is_atu_c ? kDsCp : kUsCp;
    const bool use_tx_cache = !cfg_.echo_cancel_enabled || external_echo_ref_;
    if (use_tx_cache && tx_state_ == InitState::Quiet2) {
        std::memset(out_tx_q15, 0, out_len * sizeof(int16_t));
    } else if (use_tx_cache && tx_sync_sign_ != 0 && narrow_profile()) {
        const size_t c_idx = tx_cp_ ? 1u : 0u;
        if (!reverb_cache_valid_[c_idx] && out_len <= kDsSymLen) {
            ComplexF ref_t[kDsNumTones] = {};
            if (cfg_.is_atu_c) g992_ds_sync_symbol(ref_t, false, true, tx_first_tone(), tx_last_tone());
            else g992_us_sync_symbol(ref_t, false, true, tx_first_tone(), tx_last_tone());
            synthesize_dmt_tx(ref_t, reverb_cache_[c_idx]);
            reverb_cache_valid_[c_idx] = true;
        }
        if (reverb_cache_valid_[c_idx]) {
            const int16_t* src = reverb_cache_[c_idx];
            if (tx_sync_sign_ > 0) {
                std::memcpy(out_tx_q15, src, out_len * sizeof(int16_t));
            } else {
                for (size_t i = 0; i < out_len; ++i) out_tx_q15[i] = static_cast<int16_t>(-src[i]);
            }
        } else {
            synthesize_dmt_tx(tx_tones, out_tx_q15);
        }
    } else if (use_tx_cache && tx_state_ == InitState::Medley &&
        prev_tx_state == InitState::Medley && cfg_.medley_cache &&
        cfg_.medley_capacity >= 511u * n_fft && narrow_profile()) {
        const int16_t* body = cfg_.medley_cache + static_cast<size_t>(prev_medley_idx % 511u) * n_fft;
        if (tx_cp_) {
            std::memcpy(out_tx_q15, body + (n_fft - n_cp), n_cp * sizeof(int16_t));
            std::memcpy(out_tx_q15 + n_cp, body, n_fft * sizeof(int16_t));
        } else {
            std::memcpy(out_tx_q15, body, n_fft * sizeof(int16_t));
        }
    } else {
        uint8_t cache_kind = 0;
        if (use_tx_cache && tx_state_ == prev_tx_state) {
            switch (tx_state_) {
                case InitState::Pilot1:
                case InitState::Pilot2:
                case InitState::Pilot3:  cache_kind = 1; break;
                case InitState::Reverb1:
                case InitState::Reverb2:
                case InitState::Reverb3:
                case InitState::Reverb4:
                case InitState::Reverb5:
                case InitState::Reverb6: cache_kind = 2; break;
                case InitState::Ect:     cache_kind = 3; break;
                default: break;
            }
        }
        if (cache_kind != 0 && cache_kind == tx_cache_kind_ && tx_cp_ == tx_cache_cp_) {
            if (cache_kind == 3 && g992_ds_prbs_bit(rx_syms_)) {
                for (size_t i = 0; i < out_len; ++i)
                    out_tx_q15[i] = static_cast<int16_t>(-tx_cache_[i]);
            } else {
                std::memcpy(out_tx_q15, tx_cache_, out_len * sizeof(int16_t));
            }
        } else {
            synthesize_dmt_tx(tx_tones, out_tx_q15);
            if (cache_kind != 0 && out_len <= kDsSymLen) {
                std::memcpy(tx_cache_, out_tx_q15, out_len * sizeof(int16_t));
                tx_cache_kind_ = cache_kind;
                tx_cache_cp_ = tx_cp_;
            }
        }
    }
    uint64_t p4 = prof_now_us_ ? prof_now_us_() : 0;
    if (prof_now_us_) {
        prof_us_[0] = static_cast<uint32_t>(p1 - p0);
        prof_us_[1] = static_cast<uint32_t>(p2 - p1);
        prof_us_[2] = static_cast<uint32_t>(p3 - p2);
        prof_us_[3] = static_cast<uint32_t>(p4 - p3);
    }

    if (state_ != InitState::Showtime && tx_syms_ > 400000u && rx_syms_ > 400000u)
        retrain();
    if (tx_state_ == InitState::Showtime && rx_state_ == InitState::Showtime &&
        (!tx_params_ready_ || !rx_params_ready_ ||
         bits_per_sym_tx_ == 0 || bits_per_sym_rx_ == 0 ||
         bytes_per_sym_tx_ != static_cast<uint8_t>(k_tx_ + r_tx_) ||
         bytes_per_sym_rx_ != static_cast<uint8_t>(k_rx_ + r_rx_))) {
        retrain();
    }
    update_overall_state();
    return out_len;
}

void SPLDSL_RAM_FUNC(G992Modem::handle_rx_atm_cell)(const uint8_t cell[kAtmCellBytes]) {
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


G992Telemetry SPLDSL_RAM_FUNC(G992Modem::telemetry)() const {
    G992Telemetry t{};
    t.init_state = state_;
    t.g994_state = g994_session_.state();
    t.is_atu_c = cfg_.is_atu_c;
    if (state_ == InitState::Offline) t.link_state = LinkState::Idle;
    else if (state_ == InitState::G994_Handshake) t.link_state = LinkState::Dialing;
    else if (state_ == InitState::Showtime && atm_rx_delin_.state() == AtmCellDelineator::State::Sync)
        t.link_state = LinkState::Showtime;
    else t.link_state = LinkState::Training;

    const RateOption& ds = rates_cra_[sel_ds_opt_];
    const RateOption& us = rates_cra_[sel_us_opt_];
    if (state_ == InitState::Showtime) {
        t.tx_bitrate_bps = static_cast<uint32_t>(cfg_.is_atu_c ? ds.ds_bi : us.us_bi) * 32000u;
        t.rx_bitrate_bps = static_cast<uint32_t>(cfg_.is_atu_c ? us.us_bi : ds.ds_bi) * 32000u;
    }
    if (in_g994_phase() || state_ == InitState::Offline) return t;
    for (size_t k = 0; k < kDsNumTones; ++k) {
        t.bits_tx[k] = bits_tx_[k];
        t.bits_rx[k] = bits_rx_[k];
        if (bits_tx_[k] >= kMinToneBits) ++t.tx_active_tones;
        if (bits_rx_[k] >= kMinToneBits) ++t.rx_active_tones;
        if (bits_rx_[k] > t.max_mod_bits) t.max_mod_bits = bits_rx_[k];
        if (snr_db_tone_[k] == 0.0f) continue;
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
    const size_t band = last >= first ? (last - first + 1) : 0;
    b.num_tones = static_cast<uint16_t>(std::min(band, static_cast<size_t>(kDmtNumTones)));
    b.pilot_tone = static_cast<uint16_t>(rx_pilot_tone() == kNoPilotTone ? 0 : rx_pilot_tone());
    return b;
}

float G992Modem::clock_drift_ppm() const {
    const float sym_len = static_cast<float>(rx_cp_ ? (cfg_.rx_414k ? kRx414SymLen : kUsSymLen) : 96);
    if (sym_len <= 0.0f) return 0.0f;
    const float ppm = (drift_per_symbol_ / sym_len) * 1.0e6f;
    return std::fabs(ppm) <= 500.0f ? ppm : 0.0f;
}

StatsSnapshot SPLDSL_RAM_FUNC(G992Modem::to_stats_snapshot)() const {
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

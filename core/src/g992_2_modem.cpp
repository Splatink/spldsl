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

#if defined(__GNUC__) && !defined(__clang__)
#define SPLDSL_NO_IDIOM __attribute__((noinline, optimize("no-tree-loop-distribute-patterns")))
#else
#define SPLDSL_NO_IDIOM
#endif

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(mod_ram_zero_u8)(uint8_t* dst, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = 0;
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(mod_ram_copy_u8)(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(mod_ram_zero_u32)(uint32_t* dst, size_t words) {
    size_t i = 0;
    for (; i + 3u < words; i += 4u) {
        dst[i] = 0; dst[i + 1u] = 0; dst[i + 2u] = 0; dst[i + 3u] = 0;
    }
    for (; i < words; ++i) dst[i] = 0;
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(mod_ram_zero_i16)(int16_t* dst, size_t n) {
    if ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) {
        mod_ram_zero_u32(reinterpret_cast<uint32_t*>(dst), n >> 1);
        if (n & 1u) dst[n - 1] = 0;
    } else {
        for (size_t i = 0; i < n; ++i) dst[i] = 0;
    }
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(mod_ram_copy_i16)(int16_t* dst, const int16_t* src, size_t n) {
    if (((reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src)) & 3u) == 0u) {
        uint32_t* d32 = reinterpret_cast<uint32_t*>(dst);
        const uint32_t* s32 = reinterpret_cast<const uint32_t*>(src);
        const size_t n2 = n >> 1;
        size_t i = 0;
        for (; i + 3u < n2; i += 4u) {
            const uint32_t a = s32[i];
            const uint32_t b = s32[i + 1u];
            const uint32_t c = s32[i + 2u];
            const uint32_t d = s32[i + 3u];
            d32[i]      = a;
            d32[i + 1u] = b;
            d32[i + 2u] = c;
            d32[i + 3u] = d;
        }
        for (; i < n2; ++i) d32[i] = s32[i];
        if (n & 1u) dst[n - 1] = src[n - 1];
    } else {
        for (size_t i = 0; i < n; ++i) dst[i] = src[i];
    }
}

static inline void ram_zero_u8(uint8_t* dst, size_t n) { mod_ram_zero_u8(dst, n); }
static inline void ram_copy_u8(uint8_t* dst, const uint8_t* src, size_t n) { mod_ram_copy_u8(dst, src, n); }
static inline void ram_zero_i16(int16_t* dst, size_t n) { mod_ram_zero_i16(dst, n); }
static inline void ram_copy_i16(int16_t* dst, const int16_t* src, size_t n) { mod_ram_copy_i16(dst, src, n); }
static inline void ram_move_i16(int16_t* dst, const int16_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}
static inline void ram_zero_tones(ComplexF* dst, size_t n) {
    mod_ram_zero_u32(reinterpret_cast<uint32_t*>(dst), n * 2u);
}

static inline uint8_t bit_reverse8(uint8_t v) {
#if defined(__ARM_ARCH) && (__ARM_ARCH >= 7)
    uint32_t r = v;
    __asm__("rbit %0, %1" : "=r"(r) : "r"(r));
    return static_cast<uint8_t>(r >> 24);
#else
    v = static_cast<uint8_t>((v & 0xF0u) >> 4 | (v & 0x0Fu) << 4);
    v = static_cast<uint8_t>((v & 0xCCu) >> 2 | (v & 0x33u) << 2);
    v = static_cast<uint8_t>((v & 0xAAu) >> 1 | (v & 0x55u) << 1);
    return v;
#endif
}

static inline void pack_crc16_bytes(uint16_t crc, uint8_t out[2]) {
    out[0] = out[1] = 0;
    for (int i = 0; i < 16; ++i) {
        uint8_t bit = static_cast<uint8_t>((crc >> (15 - i)) & 1u);
        out[i / 8] |= static_cast<uint8_t>(bit << (i % 8));
    }
}

static inline uint16_t unpack_crc16_bytes(const uint8_t in[2]) {
    uint16_t crc = 0;
    for (int i = 0; i < 16; ++i) {
        uint8_t bit = static_cast<uint8_t>((in[i / 8] >> (i % 8)) & 1u);
        crc = static_cast<uint16_t>((crc << 1) | bit);
    }
    return crc;
}

static inline void bytes_to_bits_lsb(const uint8_t* bytes, size_t nbytes, uint8_t* bits) {
    for (size_t i = 0; i < nbytes; ++i)
        for (int b = 0; b < 8; ++b)
            bits[i * 8 + b] = static_cast<uint8_t>((bytes[i] >> b) & 1u);
}

static inline void bits_to_bytes_lsb(const uint8_t* bits, size_t nbits, uint8_t* bytes) {
    const size_t nbytes = (nbits + 7) / 8;
    ram_zero_u8(bytes, nbytes);
    for (size_t i = 0; i < nbits; ++i)
        if (bits[i] & 1u) bytes[i / 8] |= static_cast<uint8_t>(1u << (i % 8));
}

static inline void set_field_bits(uint8_t* bits, int lsb_index, int width, uint32_t value) {
    for (int i = 0; i < width; ++i)
        bits[lsb_index + i] = static_cast<uint8_t>((value >> i) & 1u);
}

static inline uint32_t get_field_bits(const uint8_t* bits, int lsb_index, int width) {
    uint32_t v = 0;
    for (int i = 0; i < width; ++i)
        v |= static_cast<uint32_t>(bits[lsb_index + i] & 1u) << i;
    return v;
}

static inline void set_packed_bit(uint8_t* buf, uint32_t idx, uint8_t bit) {
    if (bit & 1u) buf[idx / 8] |= static_cast<uint8_t>(1u << (idx % 8));
}

static inline uint8_t get_packed_bit(const uint8_t* buf, uint32_t idx) {
    return static_cast<uint8_t>((buf[idx / 8] >> (idx % 8)) & 1u);
}

static inline uint8_t rate_pattern_from_option(uint8_t opt) {
    // Table 37/39/41: option 1 -> 00010001 (0x11), option 2 -> 0x22, etc.
    switch (opt) {
        case 0: return 0x11;
        case 1: return 0x22;
        case 2: return 0x44;
        case 3: return 0x88;
        default: return 0x00;
    }
}

static inline int option_from_rate_pattern(uint8_t pattern) {
    if (pattern == 0x11) return 0;
    if (pattern == 0x22) return 1;
    if (pattern == 0x44) return 2;
    if (pattern == 0x88) return 3;
    return -1;
}

static inline uint8_t clamp_bits_cap(uint8_t v) {
    if (v < kMinToneBits) return kMinToneBits;
    if (v > kMaxToneBits) return kMaxToneBits;
    return v;
}

static constexpr float SPLDSL_RAM_DATA("g992_qam_thresh") kQamThreshDb[9] = {
    0.0f, 0.0f, 11.5f, 15.5f, 19.0f, 22.5f, 25.5f, 28.5f, 31.5f
};

static inline uint8_t snr_to_bits(float snr_db, uint8_t target_margin_db, uint8_t max_bits) {
    const float eff = snr_db - static_cast<float>(target_margin_db);
    uint8_t best = 0;
    const uint8_t cap = std::min<uint8_t>(max_bits, kMaxToneBits);
    for (uint8_t b = kMinToneBits; b <= cap; ++b)
        if (eff >= kQamThreshDb[b]) best = b;
    return best;
}

// Fast SRAM-resident atan2f (~0.001 rad accuracy, zero Flash libm calls).
static inline float fast_atan2f(float y, float x) {
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kHalfPi = 1.57079632679489661923f;
    const float ax = std::fabs(x);
    const float ay = std::fabs(y);
    if (ax < 1e-12f && ay < 1e-12f) return 0.0f;
    const bool swap = (ay > ax);
    const float z = swap ? (ax / ay) : (ay / ax);
    const float z2 = z * z;
    float a = z * (0.9998660f + z2 * (-0.3302995f + z2 * (0.1801410f + z2 * (-0.0851330f + z2 * 0.0208351f))));
    if (swap) a = kHalfPi - a;
    if (x < 0.0f) a = kPi - a;
    return (y < 0.0f) ? -a : a;
}

// Branchless SRAM-resident IEEE-754 log10 approximation (~0.025 dB accuracy, zero Flash calls).
static inline float fast_log10f(float x) {
    if (x <= 1e-12f) return -12.0f;
    uint32_t bits = 0;
    std::memcpy(&bits, &x, sizeof(bits));
    const int exp2 = static_cast<int>((bits >> 23) & 0xFFu) - 127;
    const uint32_t m_bits = (bits & 0x007FFFFFu) | 0x3F800000u;
    float m = 1.0f;
    std::memcpy(&m, &m_bits, sizeof(m));
    const float u = m - 1.0f;
    const float log2_m = u * (1.442695f + u * (-0.721347f + u * 0.278652f));
    return (static_cast<float>(exp2) + log2_m) * 0.3010299957f;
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

const char* drop_reason_name(DropReason r) {
    switch (r) {
        case DropReason::None:        return "none";
        case DropReason::SyncLoss:    return "sync-loss";
        case DropReason::AtmNoSync:   return "atm-lcd";
        case DropReason::InitTimeout: return "init-timeout";
        case DropReason::BadParams:   return "bad-params";
        case DropReason::UserRetrain: return "operator";
        default:                      return "unknown";
    }
}

void G992Modem::init(const G992Config& cfg, HostRxCallback rx_cb, void* rx_user) {
    init_phy_tables();
    cfg_ = cfg;
    rx_cb_ = rx_cb;
    rx_user_ = rx_user;
    medley_cache_valid_ = false;
    qpsk_cache_valid_ = false;
    reset();
    precompute_medley_cache();
    precompute_qpsk_ds_cache();
}

void G992Modem::precompute_qpsk_ds_cache() {
    if (!cfg_.is_atu_c) return;
    const bool narrow = narrow_profile();
    if (qpsk_cache_valid_ && qpsk_cache_is_narrow_ == narrow) return;
    const bool saved_cp = tx_cp_;
    tx_cp_ = false;
    static constexpr size_t kPrimary[4] = {43, 44, 45, 46};
    ComplexF t[kDsNumTones];
    for (uint8_t nib = 0; nib < 16; ++nib) {
        // Low nibble: tones 43, 44 (+ 91, 92 if full-band) + pilot 64.
        std::memset(t, 0, sizeof(t));
        for (int j = 0; j < 2; ++j) {
            uint8_t b0 = static_cast<uint8_t>((nib >> (2 * j)) & 1u);
            uint8_t b1 = static_cast<uint8_t>((nib >> (2 * j + 1)) & 1u);
            ComplexF pt = g992_4qam_from_bits(b0, b1);
            t[kPrimary[j]] = pt;
            if (!narrow) t[kPrimary[j] + 48] = pt;
        }
        t[kDsPilotTone] = {1.0f, 1.0f};
        synthesize_dmt_tx(t, qpsk_lo_cache_[nib]);

        // High nibble: tones 45, 46 (+ 93, 94 if full-band).
        std::memset(t, 0, sizeof(t));
        for (int j = 2; j < 4; ++j) {
            uint8_t b0 = static_cast<uint8_t>((nib >> (2 * (j - 2))) & 1u);
            uint8_t b1 = static_cast<uint8_t>((nib >> (2 * (j - 2) + 1)) & 1u);
            ComplexF pt = g992_4qam_from_bits(b0, b1);
            t[kPrimary[j]] = pt;
            if (!narrow) t[kPrimary[j] + 48] = pt;
        }
        synthesize_dmt_tx(t, qpsk_hi_cache_[nib]);
    }
    tx_cp_ = saved_cp;
    qpsk_cache_valid_ = true;
    qpsk_cache_is_narrow_ = narrow;
}

void G992Modem::precompute_medley_cache() {
    if (!cfg_.medley_cache && !cfg_.medley_cache_i8) return;
    const bool narrow = narrow_profile();
    if (medley_cache_valid_ && medley_cache_is_narrow_ == narrow) return;
    const size_t n_fft = cfg_.is_atu_c ? kDsFftN : (cfg_.tx_552k ? kUs552FftN : kUsFftN);
    const uint32_t period = cfg_.is_atu_c ? 511u : 63u;
    if (cfg_.medley_capacity < static_cast<size_t>(period) * n_fft) return;
    const bool saved_cp = tx_cp_;
    tx_cp_ = false;
    const size_t tf = tx_first_tone(), tl = tx_last_tone();
    ComplexF mt[kDsNumTones];
    int16_t tmp_sym[kDsFftN];
    for (uint32_t m = 0; m < period; ++m) {
        if (cfg_.is_atu_c) {
            std::memset(mt, 0, sizeof(mt));
            g992_ds_medley_symbol(mt, m, true, tf, tl);
        } else {
            std::memset(mt, 0, sizeof(mt));
            g992_us_medley_symbol(mt, m, true, tf, tl);
        }
        if (cfg_.medley_cache) {
            synthesize_dmt_tx(mt, cfg_.medley_cache + static_cast<size_t>(m) * n_fft);
        } else {
            synthesize_dmt_tx(mt, tmp_sym);
            int8_t* dst = cfg_.medley_cache_i8 + static_cast<size_t>(m) * n_fft;
            for (size_t i = 0; i < n_fft; ++i) {
                int32_t q = (static_cast<int32_t>(tmp_sym[i]) + 128) >> 8;
                if (q > 127) q = 127; else if (q < -128) q = -128;
                dst[i] = static_cast<int8_t>(q);
            }
        }
    }
    tx_cp_ = saved_cp;
    medley_cache_valid_ = true;
    medley_cache_is_narrow_ = narrow;
}

void G992Modem::set_config(const G992Config& cfg) {
    bool role_changed = cfg.medley_cache != cfg_.medley_cache ||
                        cfg.medley_cache_i8 != cfg_.medley_cache_i8 ||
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
        // Uses single-precision phasor recurrence (zero double trig calls on Cortex-M33).
        const size_t rf = rx_first_tone(), rl = rx_last_tone();
        float acc_i[kRx414FftN] = {};
        float acc_q[kRx414FftN] = {};
        for (size_t k = rf; k <= rl && k < kRx414NumTones; ++k) {
            if (k == rx_pilot_tone()) continue;
            const ComplexF e = reverb_rx_[k];
            const float step_c = sample_phase_[k].re;
            const float step_s = sample_phase_[k].im;
            float cs = 1.0f, sn = 0.0f;
            for (size_t n = 0; n < kRx414FftN; ++n) {
                acc_i[n] += 2.0f * (e.re * cs - e.im * sn);
                acc_q[n] += 2.0f * (e.re * sn + e.im * cs);
                const float nc = cs * step_c - sn * step_s;
                const float ns = cs * step_s + sn * step_c;
                cs = nc;
                sn = ns;
            }
        }
        for (size_t n = 0; n < kRx414FftN; ++n) {
            long vi = std::lround(acc_i[n] * 8.0f);
            long vq = std::lround(acc_q[n] * 8.0f);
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
    uint8_t ds_r_opt[4];
    uint8_t us_r_opt[4];
    if (narrow) {
        // Initial C-RATES1 ladder for narrowband 414 kHz (15 DS / 19 US tones).
        // C-RATES-RA refines all 4 options to the exact measured capacity in 32 kbps steps.
        const uint8_t r2 = r_req >= 2 ? 2 : 0;
        ds_des[0] = 8; ds_des[1] = 5; ds_des[2] = 3; ds_des[3] = 1;
        us_des[0] = 8; us_des[1] = 5; us_des[2] = 3; us_des[3] = 1;
        ds_r_opt[0] = r_req; ds_r_opt[1] = r_req; ds_r_opt[2] = r2; ds_r_opt[3] = 0;
        us_r_opt[0] = r_req; us_r_opt[1] = r_req; us_r_opt[2] = r2; us_r_opt[3] = 0;
    } else {
        ds_des[0] = 32; ds_des[1] = 16; ds_des[2] = 8; ds_des[3] = 4;
        us_des[0] = 8;  us_des[1] = 6;  us_des[2] = 4; us_des[3] = 2;
        for (int i = 0; i < 4; ++i) { ds_r_opt[i] = r_req; us_r_opt[i] = r_req; }
    }
    uint8_t min_ds = 1, min_us = 1;

    for (int i = 0; i < 4; ++i) {
        RateOption& o = rates_c1_[i];
        uint8_t r_ds = ds_r_opt[i];
        uint8_t r_us = us_r_opt[i];
        if (ds_cap_bytes < static_cast<size_t>(min_ds + 1 + r_ds)) r_ds = 0;
        if (us_cap_bytes < static_cast<size_t>(min_us + 1 + r_us)) r_us = 0;
        size_t max_ds_bi = ds_cap_bytes > static_cast<size_t>(1u + r_ds) ? ds_cap_bytes - 1u - r_ds : 0;
        size_t max_us_bi = us_cap_bytes > static_cast<size_t>(1u + r_us) ? us_cap_bytes - 1u - r_us : 0;
        if (max_ds_bi > 255) max_ds_bi = 255;
        if (max_us_bi > 255) max_us_bi = 255;
        if (max_ds_bi < min_ds) max_ds_bi = min_ds;
        if (max_us_bi < min_us) max_us_bi = min_us;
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

void SPLDSL_RAM_FUNC(G992Modem::update_rate_options_ra)() {
    // ITU-T G.992.2 Section 11.4.4: tailor the 4 C-RATES-RA options to the actual
    // downstream capacity reported in R-MSG-RA (r_msg_ra_bmax_) and ATU-C's measured
    // upstream capacity from R-MEDLEY, hitting the exact maximum 32 kbps step with FEC.
    const bool narrow = narrow_profile();
    const uint8_t cap = std::min<uint8_t>(clamp_bits_cap(cfg_.max_bits_per_tone),
                                          peer_max_bits_ ? peer_max_bits_ : kMaxToneBits);
    uint8_t r_req = cfg_.rs_parity_bytes;
    if (!(r_req == 0 || r_req == 2 || r_req == 4 || r_req == 8 || r_req == 16)) r_req = 4;

    size_t us_supported = 0;
    for (size_t k = kUsFirstTone; k <= (narrow ? kRx414UsLastTone : kUsLastTone); ++k) {
        us_supported += snr_to_bits(snr_db_tone_[k], cfg_.target_snr_margin_db, cap);
    }
    const size_t ds_supported = r_msg_ra_bmax_;

    auto pick_dir = [&](size_t bmax, uint8_t min_bi, uint8_t out_bi[4], uint8_t out_r[4]) {
        const size_t total_bytes = bmax / 8u;
        uint8_t r_best = r_req;
        if (r_best > 0 && total_bytes < static_cast<size_t>(min_bi + 1u + r_best)) {
            r_best = (r_req >= 2 && total_bytes >= static_cast<size_t>(min_bi + 3u)) ? 2u : 0u;
        }
        size_t best_bi = (total_bytes > static_cast<size_t>(1u + r_best))
                             ? (total_bytes - 1u - r_best)
                             : min_bi;
        if (best_bi > 250u) best_bi = 250u;
        if (best_bi < min_bi) best_bi = min_bi;

        out_bi[0] = static_cast<uint8_t>(best_bi);
        out_r[0]  = r_best;

        if (best_bi > min_bi) {
            out_bi[1] = static_cast<uint8_t>(best_bi - 1u);
            out_r[1]  = r_best;
        } else {
            out_bi[1] = min_bi;
            out_r[1]  = (r_best >= 2u) ? 2u : 0u;
        }

        const uint8_t half_bi = static_cast<uint8_t>(std::max<size_t>(min_bi, best_bi / 2u));
        out_bi[2] = half_bi;
        out_r[2]  = (r_req >= 2u && total_bytes >= static_cast<size_t>(half_bi + 3u)) ? 2u : 0u;

        out_bi[3] = min_bi;
        out_r[3]  = 0u;
    };

    uint8_t ds_bi[4], ds_r[4], us_bi[4], us_r[4];
    const uint8_t min_ds = 1u;
    const uint8_t min_us = 1u;
    if (ds_supported >= 16u) {
        pick_dir(ds_supported, min_ds, ds_bi, ds_r);
    } else {
        for (int i = 0; i < 4; ++i) { ds_bi[i] = rates_c1_[i].ds_bi; ds_r[i] = rates_c1_[i].r_ds; }
    }
    if (us_supported >= 16u) {
        pick_dir(us_supported, min_us, us_bi, us_r);
    } else {
        for (int i = 0; i < 4; ++i) { us_bi[i] = rates_c1_[i].us_bi; us_r[i] = rates_c1_[i].r_us; }
    }
    for (int i = 0; i < 4; ++i) {
        rates_cra_[i].ds_bi = ds_bi[i];
        rates_cra_[i].r_ds  = ds_r[i];
        rates_cra_[i].s_ds  = 1;
        rates_cra_[i].i_ds  = 1;
        rates_cra_[i].us_bi = us_bi[i];
        rates_cra_[i].r_us  = us_r[i];
        rates_cra_[i].s_us  = 1;
        rates_cra_[i].i_us  = 1;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::reset_timing_corrector)() {
    for (size_t k = 0; k < kRx414NumTones; ++k) {
        timing_corr_[k] = {1.0f, 0.0f};
        drift_step_[k] = {1.0f, 0.0f};
    }
    timing_error_ = 0.0f;
}

void SPLDSL_RAM_FUNC(G992Modem::update_drift_step)() {
    const size_t rf = rx_first_tone(), rl = rx_last_tone();
    const float scale = kTwoPi * drift_per_symbol_ / static_cast<float>(kRx414FftN);
    for (size_t k = rf; k <= rl && k < kRx414NumTones; ++k) {
        const float ang = scale * static_cast<float>(k);
        const float a2 = ang * ang;
        // |ang| <= 0.032 rad for <= 100 ppm drift: Taylor is accurate to full float32 precision.
        drift_step_[k] = {1.0f - 0.5f * a2, ang * (1.0f - a2 * (1.0f / 6.0f))};
    }
}

void SPLDSL_RAM_FUNC(G992Modem::update_medley_drift)(uint32_t span, bool refine) {
    if (span == 0) return;
    const size_t f = rx_first_tone(), l = rx_last_tone();
    float cross = 0.0f, dot = 0.0f, ksum = 0.0f, wsum = 0.0f;
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        const ComplexF a = timing_ref_[k];
        const ComplexF b = h_est_[k];
        const float a2 = a.re * a.re + a.im * a.im;
        const float b2 = b.re * b.re + b.im * b.im;
        if (a2 < 1.0f || b2 < 1.0f) continue;
        const float w = std::sqrt(a2 * b2);
        cross += a.re * b.im - a.im * b.re;
        dot += a.re * b.re + a.im * b.im;
        ksum += w * static_cast<float>(k);
        wsum += w;
    }
    if (wsum <= 0.0f) return;
    const float mean_k = ksum / wsum;
    if (mean_k <= 0.0f) return;
    const float phase = fast_atan2f(cross, dot);
    // h_est phase advances by -2*pi*k*(delta_samples)/N between snapshots.
    const float delta_samples = -phase * static_cast<float>(kRx414FftN) /
                                (kTwoPi * mean_k);
    float estimate = delta_samples / static_cast<float>(span);
    const float max_drift = 100.0e-6f * static_cast<float>(kRx414SymLen);
    if (estimate > max_drift || estimate < -max_drift) return;
    if (refine) drift_per_symbol_ += 0.5f * estimate;
    else drift_per_symbol_ = estimate;
    if (drift_per_symbol_ > max_drift) drift_per_symbol_ = max_drift;
    if (drift_per_symbol_ < -max_drift) drift_per_symbol_ = -max_drift;
    update_drift_step();
}

void G992Modem::init_rx_frontend() {
    std::memset(rx_hist_, 0, sizeof(rx_hist_));
    std::memset(raw_hist_, 0, sizeof(raw_hist_));
    std::memset(fir_hist_, 0, sizeof(fir_hist_));
    std::memset(cp_corr_acc_, 0, sizeof(cp_corr_acc_));
    rx_sym_offset_ = rx_cp_ ? 6 : 0;
    rx_414_fifo_len_ = 0;
    rx_414_skip_symbol_ = false;
    rx_414_extra_symbol_ = false;
    cp_acquire_syms_ = 0;
    cp_train_syms_ = 0;
    cp_locked_ = false;
    cp_track_init_ = false;
    diag_cp_offset = 0;
    reset_timing_corrector();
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
    c_segue_confirm_ = 0;
    tx_syms_ = rx_syms_ = init_total_syms_ = 0;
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
    for (size_t i = 0; i < 4; ++i) reverb_cache_valid_[i] = false;
    showtime_sync_cache_valid_ = false;
    tx_sync_sign_ = 0;
    last_tx_414_len_ = 0;
    rx_414_fifo_len_ = 0;
    rx_414_skip_symbol_ = false;
    rx_414_extra_symbol_ = false;
    dc_est_ = 0.0f;
    std::memset(h_est_, 0, sizeof(h_est_));
    std::memset(h_ref_m2_, 0, sizeof(h_ref_m2_));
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
    showtime_acq_syms_ = 0;
    crc8_errors_ = rs_corrected_ = rs_uncorr_ = 0;
    los_syms_ = 0;
    avg_snr_db_ = avg_atten_db_ = 0;
    std::memset(last_scope_, 0, sizeof(last_scope_));
    std::memset(last_spectrum_, 0, sizeof(last_spectrum_));
    drift_per_symbol_ = timing_error_ = 0;
    medley_rx_index_ = medley_total_ = 0;
    medley_drift_ref_valid_ = false;
    medley_drift_next_ = 0;
    c_reverb3_drift_syms_ = 0;
    r_rates_preamble_locked_ = false;
    r_preamble_last_bit_ = -1;
    r_preamble_run_ = 0;
    reset_timing_corrector();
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
    showtime_since_us_ = 0;
    g994_heard_peer_ = false;

    build_reverb_patterns();
    init_rx_frontend();
    InitState start = cfg_.admin_up ? InitState::G994_Handshake : InitState::Offline;
    enter_tx_state(start);
    enter_rx_state(start);
    update_overall_state();
}

void G992Modem::record_drop(DropReason reason) {
    last_drop_reason_ = reason;
    if (reason == DropReason::UserRetrain || reason == DropReason::None) return;
    uint8_t code = 0;
    if (state_ == InitState::Showtime && atm_rx_delin_.state() == AtmCellDelineator::State::Sync) {
        const uint64_t now = prof_now_us_ ? prof_now_us_() : now_us_;
        const bool stable = (showtime_since_us_ != 0 && now >= showtime_since_us_ + 2000000ULL);
        code = stable ? 4u : 3u;
    } else if (state_ == InitState::Showtime) {
        code = 3u;
    } else if (state_ != InitState::G994_Handshake && state_ != InitState::Offline) {
        code = 2u;
    } else if (g994_heard_peer_) {
        code = 1u;
    }
    if (code != 0) {
        last_failure_code_ = code;
        ++last_failure_seq_;
    }
}

void G992Modem::retrain_with_reason(DropReason reason) {
    record_drop(reason);
    reset();
}

void G992Modem::retrain() {
    last_drop_reason_ = DropReason::UserRetrain;
    reset();
}

static inline bool g994_state_has_peer(g994::State s, bool is_atu_c) {
    if (s == g994::State::Idle || s == g994::State::Failed) return false;
    if (is_atu_c) return s != g994::State::C_Tones;
    return s != g994::State::R_TonesReq &&
           s != g994::State::R_Silent1 &&
           s != g994::State::R_Tone1;
}

bool G992Modem::has_peer_activity() const {
    if (state_ == InitState::Offline) return false;
    if (state_ != InitState::G994_Handshake) return true;
    return g994_state_has_peer(g994_session_.state(), cfg_.is_atu_c) ||
           g994_session_.rx_valid_frames() > 0 ||
           g994_session_.rx_galf_count() > 2;
}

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
    if (cfg_.tx_552k) return tx_cp_ ? kUs552SymLen : kUs552FftN;
    return tx_cp_ ? kUsSymLen : kUsFftN;
}

size_t SPLDSL_RAM_FUNC(G992Modem::rx_symbol_samples)() const {
    if (cfg_.rx_414k) return rx_cp_ ? kRx414SymLen : kRx414FftN;
    if (cfg_.is_atu_c) return rx_cp_ ? kUsSymLen : kUsFftN;
    return rx_cp_ ? kDsSymLen : kDsFftN;
}

void SPLDSL_RAM_FUNC(G992Modem::synthesize_dmt_tx)(const ComplexF* tones, int16_t* out_tx) {
    const bool narrow = narrow_profile();
    if (cfg_.is_atu_c) {
        // 15 narrowband DS tones (T33..T47): scale 480000 gives ~45% FS RMS and 28 dB clip SNR.
        // Full-band hardware (95 tones): scale 180000 gives ~40% FS RMS and strong C-PILOT1A/1.
        const float scale = cfg_.rx_414k ? (narrow ? 480000.0f : 180000.0f) : 60000.0f;
        const bool fast_narrow = (narrow && cfg_.rx_414k && tx_state_ != InitState::Ect);
        if (tx_cp_) {
            int16_t* body = out_tx + kDsCp;
            if (fast_narrow) real_ifft_256_narrow_ds(tones, body, scale);
            else real_ifft_256(tones, body, scale);
            ram_copy_i16(out_tx, body + (kDsFftN - kDsCp), kDsCp);
        } else {
            if (fast_narrow) real_ifft_256_narrow_ds(tones, out_tx, scale);
            else real_ifft_256(tones, out_tx, scale);
        }
        if (uses_echo_canceller() && !external_echo_ref_) {
            const size_t n_out = tx_cp_ ? kDsSymLen : kDsFftN;
            const size_t n_us = n_out / 4;
            for (size_t i = 0; i < n_us; ++i) last_tx_276k_[i] = out_tx[i * 4];
        }
    } else if (cfg_.tx_552k) {
        // 2x oversampled ATU-R TX (552 kHz, 128-pt IFFT + 8-sample CP): eliminates the
        // 276 kHz image at 203..246 kHz that otherwise aliases onto Slave's 414 kHz DS RX.
        const float scale = (cfg_.rx_414k && narrow) ? 200000.0f : 56000.0f;
        const bool fast_narrow = (narrow && cfg_.rx_414k && tx_state_ != InitState::Ect);
        ComplexF t64[64];
        if (!fast_narrow) {
            ram_zero_tones(t64, 64);
            for (size_t k = 0; k < kUsNumTones; ++k) t64[k] = tones[k];
        }
        if (tx_cp_) {
            int16_t* body = out_tx + kUs552Cp;
            if (fast_narrow) real_ifft_128_narrow_us(tones, body, scale);
            else real_ifft_128(t64, body, scale);
            ram_copy_i16(out_tx, body + (kUs552FftN - kUs552Cp), kUs552Cp);
        } else {
            if (fast_narrow) real_ifft_128_narrow_us(tones, out_tx, scale);
            else real_ifft_128(t64, out_tx, scale);
        }
        if (cfg_.echo_cancel_enabled && !external_echo_ref_) {
            const size_t n_tx = tx_cp_ ? kUs552SymLen : kUs552FftN;
            for (size_t i = 0; i < n_tx / 2 && i < kUsSymLen; ++i) last_tx_276k_[i] = out_tx[i * 2];
            for (size_t i = 0; i < n_tx * 2 && i < kDsSymLen; ++i) last_tx_full_[i] = out_tx[i / 2];
        }
    } else {
        const float scale = (cfg_.rx_414k && narrow) ? 72000.0f : 28000.0f;
        const bool fast_narrow = (narrow && cfg_.rx_414k && tx_state_ != InitState::Ect);
        if (tx_cp_) {
            int16_t* body = out_tx + kUsCp;
            if (fast_narrow) real_ifft_64_narrow_us(tones, body, scale);
            else real_ifft_64(tones, body, scale);
            ram_copy_i16(out_tx, body + (kUsFftN - kUsCp), kUsCp);
        } else {
            if (fast_narrow) real_ifft_64_narrow_us(tones, out_tx, scale);
            else real_ifft_64(tones, out_tx, scale);
        }
        if (cfg_.echo_cancel_enabled && !external_echo_ref_) {
            const size_t n_tx = tx_cp_ ? kUsSymLen : kUsFftN;
            const size_t n_full = n_tx * 4;
            for (size_t i = 0; i < n_full; ++i) last_tx_full_[i] = out_tx[i / 4];
            ram_copy_i16(last_tx_276k_, out_tx, n_tx);
        }
    }
    // Store the 414 kHz resampling of this TX block for narrow echo cancellation.
    // Pure integer Q16 linear interpolation (avoids soft-double divides on Cortex-M33).
    if (uses_echo_canceller() && !external_echo_ref_) {
        const size_t n_out = tx_symbol_samples();
        const size_t n414 = std::min<size_t>(
            cfg_.is_atu_c ? (n_out * 3 / 8)
                          : (cfg_.tx_552k ? (n_out * 3 / 4) : (n_out * 3 / 2)),
            kRx414SymLen);
        if (n414 > 0) {
            const uint32_t step_q16 = static_cast<uint32_t>((static_cast<uint64_t>(n_out) << 16) / n414);
            uint32_t pos_q16 = 0;
            for (size_t i = 0; i < n414; ++i) {
                size_t idx = pos_q16 >> 16;
                int32_t frac = static_cast<int32_t>((pos_q16 >> 1) & 0x7FFFu);
                int32_t a = out_tx[idx];
                int32_t b = out_tx[(idx + 1 < n_out) ? idx + 1 : idx];
                last_tx_414_[i] = static_cast<int16_t>(a + (((b - a) * frac) >> 15));
                pos_q16 += step_q16;
            }
        }
        last_tx_414_len_ = n414;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::process_rx_414_cp_window)(ComplexF* out_tones) {
    constexpr size_t H = 4 * kRx414SymLen;
    const size_t rf = rx_first_tone(), rl = rx_last_tone();
    const size_t pilot_bin = cfg_.is_atu_c ? 0u : static_cast<size_t>(kRx414FftN - kDsPilotTone);
    if (cp_locked_ && drift_per_symbol_ != 0.0f) {
        timing_error_ += drift_per_symbol_;
        const bool renorm = ((rx_syms_ & 63u) == 0u);
        for (size_t k = rf; k <= rl; ++k) {
            const ComplexF c = timing_corr_[k];
            const ComplexF d = drift_step_[k];
            float nr = c.re * d.re - c.im * d.im;
            float ni = c.re * d.im + c.im * d.re;
            if (renorm) {
                const float inv = 1.5f - 0.5f * (nr * nr + ni * ni);
                nr *= inv;
                ni *= inv;
            }
            timing_corr_[k] = {nr, ni};
        }
    }
    const int32_t bs = static_cast<int32_t>(kRx414SymLen) + rx_sym_offset_ +
                       static_cast<int32_t>(kRx414Cp);
    if (bs >= 0 && bs + static_cast<int32_t>(kRx414FftN) <= static_cast<int32_t>(H))
        real_fft_96(raw_hist_ + bs, out_tones, rf, rl, pilot_bin);
    if (cp_locked_) {
        for (size_t k = rf; k <= rl; ++k) {
            const ComplexF c = timing_corr_[k];
            const ComplexF t = out_tones[k];
            out_tones[k] = {t.re * c.re - t.im * c.im,
                            t.re * c.im + t.im * c.re};
        }
    }
}

void SPLDSL_RAM_FUNC(G992Modem::analyze_rx)(const int16_t* rx_samples, size_t rx_count, ComplexF* out_tones) {
    if (!(cfg_.rx_414k && cp_locked_)) {
        ram_zero_tones(out_tones, cfg_.rx_414k ? kRx414NumTones : kDsNumTones);
    }
    // Fast path for 414 kHz CP-mode RX (with or without echo cancellation): shift raw_hist_ once,
    // subtract DC directly into the tail of raw_hist_, and run echo cancellation in-place
    // (avoids stack cleaned[272] + redundant 102-sample copy on every DMT symbol).
    if (cfg_.rx_414k && rx_cp_) {
        const size_t sym_len = kRx414SymLen;
        if (rx_count < sym_len) return;
        const size_t shift_n = (cp_locked_ && rx_count == sym_len + 1u) ? rx_count : sym_len;
        constexpr size_t H = 4 * kRx414SymLen;
        ram_copy_i16(raw_hist_, raw_hist_ + shift_n, H - shift_n);
        int16_t* dst = raw_hist_ + (H - shift_n);
        const int32_t dc = static_cast<int32_t>(dc_est_);
        int32_t sum = 0;
        for (size_t i = 0; i < shift_n; ++i) {
            const int32_t x = rx_samples[i];
            sum += x;
            int32_t v = x - dc;
#if defined(__ARM_FEATURE_DSP)
            __asm__("ssat %0, #16, %1" : "=r"(v) : "r"(v));
#else
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
#endif
            dst[i] = static_cast<int16_t>(v);
        }
        const float block_mean = static_cast<float>(sum) / static_cast<float>(shift_n);
        dc_est_ += (block_mean - dc_est_) * (static_cast<float>(shift_n) / 4096.0f);
        const bool snap_rms = ((rx_syms_ & 0x3Fu) == 0u);
        const bool do_ec = uses_echo_canceller() && last_tx_414_len_ >= shift_n;
        if (snap_rms) {
            uint32_t acc = 0, eacc = 0;
            for (size_t i = 0; i < sym_len; ++i) {
                int32_t v = dst[i];
                acc += static_cast<uint32_t>(v < 0 ? -v : v);
                if (do_ec && i < last_tx_414_len_) {
                    int32_t ev = last_tx_414_[i];
                    eacc += static_cast<uint32_t>(ev < 0 ? -ev : ev);
                }
            }
            diag_rms_pre_ = acc / static_cast<uint32_t>(sym_len);
            diag_echo_rms_ = do_ec ? static_cast<uint16_t>(eacc / static_cast<uint32_t>(sym_len)) : 0;
        }
        bool ect_adapt = false;
        if (do_ec) {
            ect_adapt = cfg_.is_atu_c ? (tx_state_ == InitState::Ect)
                                      : (r_phase_ == RPhase::Ect);
            tdec_.process(last_tx_414_, dst, shift_n, ect_adapt, 0.0625f);
        }
        if (snap_rms) {
            if (do_ec) {
                uint32_t acc = 0;
                for (size_t i = 0; i < sym_len; ++i) {
                    int32_t v = dst[i];
                    acc += static_cast<uint32_t>(v < 0 ? -v : v);
                }
                diag_rms_post_ = acc / static_cast<uint32_t>(sym_len);
            } else {
                diag_rms_post_ = diag_rms_pre_;
            }
        }
        if ((rx_syms_ & 0x1Fu) == 0u) {
            const size_t scope_n = std::min(shift_n, static_cast<size_t>(kScopeSamples));
            for (size_t i = 0; i < scope_n; ++i) {
                int32_t v = dst[i] >> 7;
                if (v > 127) v = 127; else if (v < -128) v = -128;
                last_scope_[i] = static_cast<int8_t>(v);
            }
        }
        if (ect_adapt) return;
        if (shift_n > sym_len) {
            rx_sym_offset_ -= static_cast<int32_t>(shift_n - sym_len);
            diag_cp_offset = static_cast<uint32_t>(
                (rx_sym_offset_ % static_cast<int32_t>(sym_len) +
                 static_cast<int32_t>(sym_len)) % static_cast<int32_t>(sym_len));
        }
        const size_t rf = rx_first_tone(), rl = rx_last_tone();
        if (!cp_locked_) {
            if (cp_acquire_syms_ < 3u) {
                ++cp_acquire_syms_;
                rx_sym_offset_ = 0;
                return;
            }
            const size_t step = cp_acquire_syms_ - 3u;
            const size_t r_start = step * 8u;
            auto corr_sym = [&](size_t st) -> int64_t {
                int32_t di = 0, dq = 0;
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1)
                struct __attribute__((packed)) PackedU32 { uint32_t v; };
                for (size_t k = 0; k < kRx414FftN; k += 2u) {
                    const uint32_t xv = reinterpret_cast<const PackedU32*>(raw_hist_ + st + k)->v;
                    const uint32_t ri = reinterpret_cast<const PackedU32*>(sync_ref_414_ + k)->v;
                    const uint32_t rq = reinterpret_cast<const PackedU32*>(sync_ref_414_q_ + k)->v;
                    __asm__("smlad %0, %1, %2, %0" : "+r"(di) : "r"(xv), "r"(ri));
                    __asm__("smlad %0, %1, %2, %0" : "+r"(dq) : "r"(xv), "r"(rq));
                }
#else
                for (size_t k = 0; k < kRx414FftN; ++k) {
                    const int32_t x = static_cast<int32_t>(raw_hist_[st + k]);
                    di += x * static_cast<int32_t>(sync_ref_414_[k]);
                    dq += x * static_cast<int32_t>(sync_ref_414_q_[k]);
                }
#endif
                return static_cast<int64_t>(di) * static_cast<int64_t>(di) +
                       static_cast<int64_t>(dq) * static_cast<int64_t>(dq);
            };
            for (size_t k = 0; k < 8u; ++k) {
                const size_t r = r_start + k;
                if (r >= sym_len) break;
                const size_t st0 = sym_len + r + kRx414Cp;
                const size_t st1 = 2u * sym_len + r + kRx414Cp;
                cp_corr_acc_[r] = corr_sym(st0) + corr_sym(st1);
            }
            ++cp_acquire_syms_;
            if ((step + 1u) * 8u >= sym_len) {
                size_t best_r = 0;
                int64_t best = -1;
                for (size_t r = 0; r < sym_len; ++r) {
                    if (cp_corr_acc_[r] > best) { best = cp_corr_acc_[r]; best_r = r; }
                }
                const size_t centered = (best_r + sym_len - (kRx414Cp / 2u)) % sym_len;
                rx_sym_offset_ = static_cast<int32_t>(centered);
                diag_cp_offset = static_cast<uint32_t>(centered);
                reset_timing_corrector();
                cp_track_init_ = false;
                cp_locked_ = true;
            } else {
                rx_sym_offset_ = 0;
                return;
            }
        } else {
            int shift = 0;
            if (timing_error_ >= 0.5f) {
                shift = 1;
                timing_error_ -= 1.0f;
            } else if (timing_error_ <= -0.5f) {
                shift = -1;
                timing_error_ += 1.0f;
            }
            if (shift != 0) {
                rx_sym_offset_ += shift;
                diag_cp_offset = static_cast<uint32_t>(
                    (rx_sym_offset_ % static_cast<int32_t>(sym_len) +
                     static_cast<int32_t>(sym_len)) % static_cast<int32_t>(sym_len));
                for (size_t k = rf; k <= rl; ++k) {
                    const float c = sample_phase_[k].re;
                    const float sn = (shift > 0) ? -sample_phase_[k].im : sample_phase_[k].im;
                    const ComplexF v = timing_corr_[k];
                    timing_corr_[k] = {v.re * c - v.im * sn, v.re * sn + v.im * c};
                }
            }
            if (rx_sym_offset_ >= static_cast<int32_t>(sym_len)) {
                rx_sym_offset_ -= static_cast<int32_t>(sym_len);
                diag_cp_offset = static_cast<uint32_t>(rx_sym_offset_);
                rx_414_skip_symbol_ = true;
                return;
            }
            if (rx_sym_offset_ < 0) {
                // During Showtime, defer the extra RX symbol until the next cached TX sync
                // symbol (sf_sym_tx_ == kSuperframeDataSyms) while raw_hist_ still has
                // headroom so double-RX never exceeds the 246.377 us real-time budget.
                const bool defer = (tx_state_ == InitState::Showtime &&
                                    sf_sym_tx_ < kSuperframeDataSyms &&
                                    rx_sym_offset_ > -96);
                if (!defer) rx_414_extra_symbol_ = true;
            }
        }
        process_rx_414_cp_window(out_tones);
        if ((rx_syms_ & 0x1Fu) == 0u) {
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
        return;
    }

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
        // When locked in CP mode, absorb a +1 ADC clock-drift sample directly into
        // raw_hist_ (shifting rx_sym_offset_ by -1) so step_dmt_symbol stays on the
        // zero-copy fast path instead of stalling inside the unaligned rx_414_fifo_ path.
        const size_t shift_n = (rx_cp_ && cp_locked_ && n == sym_len + 1u) ? n : sym_len;
        // Remove the local TX echo with an adaptive NLMS filter when enabled.
        bool ect_adapt = false;
        const bool snap_rms = ((rx_syms_ & 0x3Fu) == 0u);
        if (snap_rms) {
            uint32_t acc = 0, eacc = 0;
            for (size_t i = 0; i < sym_len; ++i) {
                int32_t v = cleaned[i];
                acc += static_cast<uint32_t>(v < 0 ? -v : v);
                if (i < last_tx_414_len_) {
                    int32_t ev = last_tx_414_[i];
                    eacc += static_cast<uint32_t>(ev < 0 ? -ev : ev);
                }
            }
            diag_rms_pre_ = acc / static_cast<uint32_t>(sym_len);
            diag_echo_rms_ = static_cast<uint16_t>(eacc / static_cast<uint32_t>(sym_len));
        }
        if (uses_echo_canceller() && last_tx_414_len_ >= shift_n) {
            ect_adapt = cfg_.is_atu_c ? (tx_state_ == InitState::Ect)
                                      : (r_phase_ == RPhase::Ect);
            tdec_.process(last_tx_414_, cleaned, shift_n, ect_adapt, 0.0625f);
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
        if (ect_adapt) return;
        if (rx_cp_) {
            constexpr size_t H = 4 * kRx414SymLen;
            ram_copy_i16(raw_hist_, raw_hist_ + shift_n, H - shift_n);
            ram_copy_i16(raw_hist_ + (H - shift_n), cleaned, shift_n);
            if (shift_n > sym_len) {
                rx_sym_offset_ -= static_cast<int32_t>(shift_n - sym_len);
                diag_cp_offset = static_cast<uint32_t>(
                    (rx_sym_offset_ % static_cast<int32_t>(sym_len) +
                     static_cast<int32_t>(sym_len)) % static_cast<int32_t>(sym_len));
            }
            const size_t rf = rx_first_tone(), rl = rx_last_tone();
            if (!cp_locked_) {
                // Wait 3 symbols so raw_hist_ slots 1..3 contain CP-framed symbols,
                // then run 96-sample phase-invariant I/Q correlation across 102 lags
                // over 13 symbols (8 lags/symbol, 2 symbols/lag). Skip the 96-pt FFT
                // until cp_locked_ becomes true so acquisition stays well under 150 us.
                if (cp_acquire_syms_ < 3u) {
                    ++cp_acquire_syms_;
                    rx_sym_offset_ = 0;
                    return;
                } else {
                    const size_t step = cp_acquire_syms_ - 3u;
                    const size_t r_start = step * 8u;
                    auto corr_sym = [&](size_t st) -> int64_t {
                        int32_t di = 0, dq = 0;
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1)
                        struct __attribute__((packed)) PackedU32 { uint32_t v; };
                        for (size_t n = 0; n < kRx414FftN; n += 2u) {
                            const uint32_t xv = reinterpret_cast<const PackedU32*>(raw_hist_ + st + n)->v;
                            const uint32_t ri = reinterpret_cast<const PackedU32*>(sync_ref_414_ + n)->v;
                            const uint32_t rq = reinterpret_cast<const PackedU32*>(sync_ref_414_q_ + n)->v;
                            __asm__("smlad %0, %1, %2, %0" : "+r"(di) : "r"(xv), "r"(ri));
                            __asm__("smlad %0, %1, %2, %0" : "+r"(dq) : "r"(xv), "r"(rq));
                        }
#else
                        for (size_t n = 0; n < kRx414FftN; ++n) {
                            const int32_t x = static_cast<int32_t>(raw_hist_[st + n]);
                            di += x * static_cast<int32_t>(sync_ref_414_[n]);
                            dq += x * static_cast<int32_t>(sync_ref_414_q_[n]);
                        }
#endif
                        return static_cast<int64_t>(di) * static_cast<int64_t>(di) +
                               static_cast<int64_t>(dq) * static_cast<int64_t>(dq);
                    };
                    for (size_t k = 0; k < 8u; ++k) {
                        const size_t r = r_start + k;
                        if (r >= sym_len) break;
                        const size_t st0 = sym_len + r + kRx414Cp;
                        const size_t st1 = 2u * sym_len + r + kRx414Cp;
                        cp_corr_acc_[r] = corr_sym(st0) + corr_sym(st1);
                    }
                    ++cp_acquire_syms_;
                    if ((step + 1u) * 8u >= sym_len) {
                        // cp_corr_acc_ peaks sharply at the exact body start (end of the
                        // 6-sample CP) where all active tones align in phase with sync_ref_414_.
                        // Place the FFT window CP/2 samples earlier (dead center of the CP)
                        // so clock drift has +/-3 samples of ISI-free margin in both directions.
                        size_t best_r = 0;
                        int64_t best = -1;
                        for (size_t r = 0; r < sym_len; ++r) {
                            if (cp_corr_acc_[r] > best) { best = cp_corr_acc_[r]; best_r = r; }
                        }
                        const size_t centered = (best_r + sym_len - (kRx414Cp / 2u)) % sym_len;
                        rx_sym_offset_ = static_cast<int32_t>(centered);
                        diag_cp_offset = static_cast<uint32_t>(centered);
                        reset_timing_corrector();
                        cp_track_init_ = false;
                        cp_locked_ = true;
                    } else {
                        rx_sym_offset_ = 0;
                        return;
                    }
                }
            } else {
                // Step integer rx_sym_offset_ symmetrically at +/-0.5 samples whenever
                // the coherent timing accumulator crosses half a sample, keeping the
                // FFT window within +/-0.5 samples of CP center with zero random walk.
                int shift = 0;
                if (timing_error_ >= 0.5f) {
                    shift = 1;
                    timing_error_ -= 1.0f;
                } else if (timing_error_ <= -0.5f) {
                    shift = -1;
                    timing_error_ += 1.0f;
                }
                if (shift != 0) {
                    rx_sym_offset_ += shift;
                    diag_cp_offset = static_cast<uint32_t>(
                        (rx_sym_offset_ % static_cast<int32_t>(sym_len) +
                         static_cast<int32_t>(sym_len)) % static_cast<int32_t>(sym_len));
                    // Changing the FFT window rotates tone k by exp(+j2*pi*k*shift/N);
                    // fold the inverse rotation into the continuous timing corrector.
                    for (size_t k = rf; k <= rl; ++k) {
                        const float c = sample_phase_[k].re;
                        const float sn = (shift > 0) ? -sample_phase_[k].im : sample_phase_[k].im;
                        const ComplexF v = timing_corr_[k];
                        timing_corr_[k] = {v.re * c - v.im * sn, v.re * sn + v.im * c};
                    }
                }
                // Handle full-symbol wrap so arbitrary clock drift never pushes the
                // FFT window outside raw_hist_ during long MEDLEY or Showtime runs.
                if (rx_sym_offset_ >= static_cast<int32_t>(sym_len)) {
                    rx_sym_offset_ -= static_cast<int32_t>(sym_len);
                    diag_cp_offset = static_cast<uint32_t>(rx_sym_offset_);
                    rx_414_skip_symbol_ = true;
                    return;
                }
                if (rx_sym_offset_ < 0) {
                    const bool defer = (tx_state_ == InitState::Showtime &&
                                        sf_sym_tx_ < kSuperframeDataSyms &&
                                        rx_sym_offset_ > -96);
                    if (!defer) rx_414_extra_symbol_ = true;
                }
            }
            process_rx_414_cp_window(out_tones);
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
        const float mag2 = e.re * e.re + e.im * e.im;
        if (mag2 < 0.25f) continue;
        const float inv_e2 = (mag2 == 2.0f) ? 0.5f : (1.0f / mag2);
        const float hr = (rx_tones[k].re * e.re + rx_tones[k].im * e.im) * inv_e2;
        const float hi = (rx_tones[k].im * e.re - rx_tones[k].re * e.im) * inv_e2;
        if (alpha >= 0.999f) {
            h_est_[k] = {hr, hi};
        } else {
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
        }
        const float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
        if (m2 > 1e-6f) {
            const float inv_m2 = 1.0f / m2;
            feq_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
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

uint8_t SPLDSL_RAM_FUNC(G992Modem::demod_qpsk_byte_ds)(const ComplexF* rx_tones) {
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
    if (cfg_.rx_414k && narrow_profile() && cp_locked_) {
        // Decision-directed per-tone tracking keeps the narrow QPSK control
        // messages coherent while the sampling clocks differ.
        for (int j = 0; j < 4; ++j) {
            const size_t k = kPrimary[j];
            const uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
            const uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
            const ComplexF pt = g992_4qam_from_bits(b0, b1);
            const float e2 = pt.re * pt.re + pt.im * pt.im;
            if (e2 < 0.25f) continue;
            const ComplexF x = rx_tones[k];
            const float hr = (x.re * pt.re + x.im * pt.im) / e2;
            const float hi = (x.im * pt.re - x.re * pt.im) / e2;
            const float alpha = 0.125f;
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
            const float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
            if (m2 > 1e-6f) {
                const float inv_m2 = 1.0f / m2;
                feq_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                feq_showtime_[k] = feq_[k];
            }
        }
    }
    return byte;
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::demod_qpsk_byte_us)(const ComplexF* rx_tones) {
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
    if (cfg_.rx_414k && narrow_profile() && cp_locked_) {
        for (int j = 0; j < 4; ++j) {
            const size_t k = kPrimary[j];
            const uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
            const uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
            const ComplexF pt = g992_4qam_from_bits(b0, b1);
            const float e2 = pt.re * pt.re + pt.im * pt.im;
            if (e2 < 0.25f) continue;
            const ComplexF x = rx_tones[k];
            const float hr = (x.re * pt.re + x.im * pt.im) / e2;
            const float hi = (x.im * pt.re - x.re * pt.im) / e2;
            const float alpha = 0.125f;
            h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
            h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
            const float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
            if (m2 > 1e-6f) {
                const float inv_m2 = 1.0f / m2;
                feq_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                feq_showtime_[k] = feq_[k];
            }
        }
    }
    return byte;
}

void SPLDSL_RAM_FUNC(G992Modem::modulate_qpsk_byte_ds)(uint8_t byte, ComplexF* tones) const {
    ram_zero_tones(tones, kDsNumTones);
    static constexpr size_t kPrimary[4] = {43, 44, 45, 46};
    for (int j = 0; j < 4; ++j) {
        uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
        uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
        ComplexF pt = g992_4qam_from_bits(b0, b1);
        tones[kPrimary[j]] = pt;
        if (!narrow_profile()) tones[kPrimary[j] + 48] = pt;
    }
    tones[kDsPilotTone] = {1.0f, 1.0f};
}

void SPLDSL_RAM_FUNC(G992Modem::modulate_qpsk_byte_us)(uint8_t byte, ComplexF* tones) const {
    ram_zero_tones(tones, kUsNumTones);
    static constexpr size_t kPrimary[4] = {10, 11, 12, 13};
    for (int j = 0; j < 4; ++j) {
        uint8_t b0 = static_cast<uint8_t>((byte >> (2 * j)) & 1u);
        uint8_t b1 = static_cast<uint8_t>((byte >> (2 * j + 1)) & 1u);
        ComplexF pt = g992_4qam_from_bits(b0, b1);
        tones[kPrimary[j]] = pt;
        if (!narrow_profile()) tones[kPrimary[j] + 10] = pt;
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
            // Decision-directed channel update using the known MEDLEY point. The
            // 414 kHz receiver tracks faster so it follows the residual while the
            // sampling-clock estimate converges.
            const float alpha = cfg_.rx_414k ? 0.125f : 0.08f;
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

void SPLDSL_RAM_FUNC(G992Modem::finish_medley_snr)(bool downstream) {
    const size_t f = rx_first_tone(), l = rx_last_tone();
    float sum_db = 0.0f;
    size_t cnt = 0;
    float hmag_sum = 0.0f;
    for (size_t k = f; k <= l; ++k) {
        if (k == rx_pilot_tone()) continue;
        float sig = snr_acc_sig_[k];
        float err = std::max(snr_acc_err_[k], 1e-6f);
        float snr = sig > 1e-6f ? sig / err : 1e-3f;
        float db = 10.0f * fast_log10f(std::max(snr, 1e-3f));
        if (db < 0.0f) db = 0.0f;
        if (db > 60.0f) db = 60.0f;
        snr_db_tone_[k] = db;
        sum_db += db;
        ++cnt;
        hmag_sum += std::sqrt(h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im);
    }
    avg_snr_db_ = cnt ? sum_db / static_cast<float>(cnt) : 0.0f;
    float mean_h = cnt ? hmag_sum / static_cast<float>(cnt) : 1.0f;
    avg_atten_db_ = (mean_h > 1.0f) ? std::max(0.0f, 20.0f * fast_log10f(60000.0f / mean_h)) : 60.0f;
    att_est_ = static_cast<uint8_t>(std::min(127.0f, avg_atten_db_ * 2.0f));
    margin_est_ = cfg_.target_snr_margin_db > 31 ? 31 : cfg_.target_snr_margin_db;
    (void)downstream;
}

void SPLDSL_RAM_FUNC(G992Modem::allocate_bits)(const float* snr_db, size_t first, size_t last,
                              size_t pilot, uint8_t max_bits, size_t target_bits,
                              uint8_t* bits_out, uint16_t* gain_out, size_t* active_tones,
                              uint8_t* max_mod) const {
    ram_zero_u8(bits_out, kDsNumTones);
    if (gain_out) ram_zero_i16(reinterpret_cast<int16_t*>(gain_out), kDsNumTones);
    max_bits = clamp_bits_cap(max_bits);
    const uint8_t margin = cfg_.target_snr_margin_db;
    // Pass 1: seed directly from SNR thresholds in O(N) so we only adjust the small
    // remainder (typically 0..8 bits) instead of 60+ greedy passes from zero.
    size_t sum = 0;
    for (size_t k = first; k <= last; ++k) {
        if (k == pilot) continue;
        const uint8_t b = snr_to_bits(snr_db[k], margin, max_bits);
        bits_out[k] = b;
        sum += b;
    }
    // Trim excess bits from the tone with the lowest margin until sum <= target_bits.
    while (sum > target_bits) {
        size_t worst_k = first;
        int worst_step = 0;
        float worst_score = 1e30f;
        bool found = false;
        const size_t excess = sum - target_bits;
        for (size_t k = first; k <= last; ++k) {
            if (k == pilot) continue;
            const uint8_t cur = bits_out[k];
            if (cur < kMinToneBits) continue;
            const int step = (cur == kMinToneBits) ? 2 : 1;
            if (excess == 1u && step == 2) continue;
            const float score = snr_db[k] - static_cast<float>(margin) - kQamThreshDb[cur];
            if (!found || score < worst_score) {
                found = true;
                worst_score = score;
                worst_k = k;
                worst_step = step;
            }
        }
        if (!found) {
            // Only 2-bit tones left and excess == 1: drop one 2-bit tone, then top up 1 bit.
            for (size_t k = first; k <= last; ++k) {
                if (k == pilot || bits_out[k] < kMinToneBits) continue;
                const float score = snr_db[k] - static_cast<float>(margin) - kQamThreshDb[bits_out[k]];
                if (!found || score < worst_score) {
                    found = true;
                    worst_score = score;
                    worst_k = k;
                    worst_step = 2;
                }
            }
            if (!found) break;
        }
        bits_out[worst_k] = static_cast<uint8_t>(bits_out[worst_k] - worst_step);
        sum -= static_cast<size_t>(worst_step);
    }
    // Top up any shortfall greedily by highest SNR margin.
    while (sum < target_bits) {
        size_t best_k = first;
        int best_step = 0;
        float best_score = -1e30f;
        bool found = false;
        for (size_t k = first; k <= last; ++k) {
            if (k == pilot) continue;
            const uint8_t cur = bits_out[k];
            if (cur >= max_bits) continue;
            const int step = (cur == 0) ? 2 : 1;
            if (cur + step > max_bits) continue;
            if (sum + static_cast<size_t>(step) > target_bits) continue;
            const uint8_t nb = static_cast<uint8_t>(cur + step);
            const float score = snr_db[k] - static_cast<float>(margin) - kQamThreshDb[nb] -
                                (cur == 0 ? 0.01f : 0.0f);
            if (!found || score > best_score) {
                found = true;
                best_score = score;
                best_k = k;
                best_step = step;
            }
        }
        if (!found) {
            for (size_t k = first; k <= last; ++k) {
                if (k == pilot) continue;
                const uint8_t cur = bits_out[k];
                if (cur >= max_bits) continue;
                const int step = (cur == 0) ? 2 : 1;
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
    // ITU-T G.992.2 Section 7.9 / 11.9.10: g_i in C-B&G / R-B&G is the U3.9 fine gain
    // adjustment relative to MEDLEY (512 = 1.000 = 0 dB, legal range [0.75, 1.33] = [384, 681]).
    // Constellation RMS normalization sqrt(2 / E(b)) is applied by the transceiver itself.
    for (size_t k = first; k <= last; ++k) {
        if (bits_out[k] >= kMinToneBits) {
            ++active;
            if (bits_out[k] > mm) mm = bits_out[k];
            if (gain_out) {
                gain_out[k] = kNominalGainQ11;
            }
        }
    }
    if (active_tones) *active_tones = active;
    if (max_mod) *max_mod = mm;
}

void SPLDSL_RAM_FUNC(G992Modem::parse_c_rates)(const uint8_t* data, RateOption out[4]) const {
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

void SPLDSL_RAM_FUNC(G992Modem::build_c_rates)(uint8_t out[120]) const {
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

void SPLDSL_RAM_FUNC(G992Modem::build_r_rates1)(uint8_t out[44]) const {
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

void SPLDSL_RAM_FUNC(G992Modem::build_c_msg1_bits)(uint8_t bits[48]) const {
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

void SPLDSL_RAM_FUNC(G992Modem::build_r_msg1_bits)(uint8_t bits[48]) const {
    std::memset(bits, 0, 48);
    uint8_t maxb = clamp_bits_cap(cfg_.max_bits_per_tone);
    set_field_bits(bits, 0, 4, maxb);
    bits[9] = 1; bits[10] = 1;
    bits[15] = 1;
    bits[16] = 0;
}

void SPLDSL_RAM_FUNC(G992Modem::parse_bg_upstream)(const uint8_t* bytes) {
    // C-B&G describes upstream bits/gains for tones 1..31 (16-bit LE entries: bits[3:0], gain[15:4]).
    const bool local_tx = !cfg_.is_atu_c;
    uint8_t* bits_dst = local_tx ? bits_tx_ : bits_rx_;
    uint16_t* gain_dst = local_tx ? gain_tx_ : gain_rx_;
    ram_zero_u8(bits_dst, kDsNumTones);
    for (size_t k = 0; k < kDsNumTones; ++k) gain_dst[k] = 0;
    for (size_t i = 1; i <= 31; ++i) {
        const size_t off = (i - 1u) * 2u;
        const uint16_t entry = static_cast<uint16_t>(bytes[off]) |
                               (static_cast<uint16_t>(bytes[off + 1u]) << 8);
        bits_dst[i] = static_cast<uint8_t>(entry & 0x0Fu);
        gain_dst[i] = static_cast<uint16_t>(entry >> 4);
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
        bits_per_sym_tx_ = static_cast<uint16_t>(bits);
        bytes_per_sym_tx_ = static_cast<uint8_t>((bits + 7) / 8);
        k_tx_ = kk; r_tx_ = rr;
        tx_scram_.reset(); sf_sym_tx_ = 0;
        tx_params_ready_ = true;
    } else {
        gsync_rx_ = gs;
        bits_per_sym_rx_ = static_cast<uint16_t>(bits);
        bytes_per_sym_rx_ = static_cast<uint8_t>((bits + 7) / 8);
        k_rx_ = kk; r_rx_ = rr;
        rx_scram_.reset(); sf_sym_rx_ = 0;
        rx_params_ready_ = true;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::build_bg_upstream)(uint8_t* bytes) {
    // Allocate upstream bits for the selected US option based on measured R-MEDLEY SNR.
    ram_zero_u8(bytes, 62);
    RateOption& opt = rates_cra_[sel_us_opt_];
    const uint8_t maxb = clamp_bits_cap(cfg_.max_bits_per_tone);
    const size_t target_bits = static_cast<size_t>(opt.us_bi + 1 + opt.r_us) * 8u;
    size_t active = 0;
    uint8_t mm = 0;
    allocate_bits(snr_db_tone_, kUsFirstTone,
                  narrow_profile() ? kRx414UsLastTone : kUsLastTone,
                  kNoPilotTone, maxb, target_bits, bits_rx_, gain_rx_, &active, &mm);
    for (size_t i = 1; i <= 31; ++i) {
        const uint16_t entry = static_cast<uint16_t>(bits_rx_[i] & 0x0Fu) |
                               static_cast<uint16_t>((gain_rx_[i] & 0x0FFFu) << 4);
        const size_t off = (i - 1u) * 2u;
        bytes[off]      = static_cast<uint8_t>(entry & 0xFFu);
        bytes[off + 1u] = static_cast<uint8_t>(entry >> 8);
    }
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = kUsFirstTone; k <= (narrow_profile() ? kRx414UsLastTone : kUsLastTone); ++k)
        if (bits_rx_[k] >= kMinToneBits && gain_rx_[k]) { gsum += gain_rx_[k]; ++gcnt; }
    gsync_rx_ = gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11;
    bits_per_sym_rx_ = static_cast<uint16_t>(target_bits);
    bytes_per_sym_rx_ = static_cast<uint8_t>(target_bits / 8);
    k_rx_ = static_cast<uint8_t>(opt.us_bi + 1);
    r_rx_ = opt.r_us;
    rx_params_ready_ = true;
}

void SPLDSL_RAM_FUNC(G992Modem::parse_bg_downstream)(const uint8_t* bytes) {
    // R-B&G describes downstream bits/gains for tones 1..127 (16-bit LE entries).
    ram_zero_u8(bits_tx_, sizeof(bits_tx_));
    for (size_t k = 0; k < kDsNumTones; ++k) gain_tx_[k] = 0;
    for (size_t i = 1; i <= 127; ++i) {
        const size_t off = (i - 1u) * 2u;
        const uint16_t entry = static_cast<uint16_t>(bytes[off]) |
                               (static_cast<uint16_t>(bytes[off + 1u]) << 8);
        bits_tx_[i] = static_cast<uint8_t>(entry & 0x0Fu);
        gain_tx_[i] = static_cast<uint16_t>(entry >> 4);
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
    bits_per_sym_tx_ = static_cast<uint16_t>(bits);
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

void SPLDSL_RAM_FUNC(G992Modem::build_bg_downstream)(uint8_t* bytes) {
    ram_zero_u8(bytes, 510);
    RateOption& opt = rates_cra_[sel_ds_opt_];
    const uint8_t maxb = clamp_bits_cap(peer_max_bits_ ? peer_max_bits_ : cfg_.max_bits_per_tone);
    const size_t target_bits = static_cast<size_t>(opt.ds_bi + 1 + opt.r_ds) * 8u;
    size_t active = 0;
    uint8_t mm = 0;
    uint8_t alloc_bits[kDsNumTones];
    uint16_t alloc_gain[kDsNumTones];
    ram_zero_u8(alloc_bits, sizeof(alloc_bits));
    for (size_t k = 0; k < kDsNumTones; ++k) alloc_gain[k] = 0;
    const size_t first_ds = narrow_profile() ? kRx414DsFirstTone : kDsFirstTone;
    const size_t last_ds = narrow_profile() ? kRx414DsLastTone : kDsLastTone;
    allocate_bits(snr_db_tone_, first_ds, last_ds,
                  kDsPilotTone, maxb, target_bits, alloc_bits, alloc_gain, &active, &mm);
    uint32_t gsum = 0, gcnt = 0;
    for (size_t k = first_ds; k <= last_ds; ++k)
        if (alloc_bits[k] >= kMinToneBits && alloc_gain[k]) { gsum += alloc_gain[k]; ++gcnt; }
    uint16_t gsync = gcnt ? static_cast<uint16_t>(gsum / gcnt) : kNominalGainQ11;
    alloc_gain[kDsPilotTone] = gsync;
    for (size_t i = 1; i <= 127; ++i) {
        uint8_t b = alloc_bits[i];
        uint16_t g = alloc_gain[i];
        if (i == kDsPilotTone) { b = 0; g = gsync; }
        else if (i < first_ds || i > last_ds) { b = 0; g = 0; }
        const uint16_t entry = static_cast<uint16_t>(b & 0x0Fu) |
                               static_cast<uint16_t>((g & 0x0FFFu) << 4);
        const size_t off = (i - 1u) * 2u;
        bytes[off]      = static_cast<uint8_t>(entry & 0xFFu);
        bytes[off + 1u] = static_cast<uint8_t>(entry >> 8);
    }
    if (cfg_.is_atu_c) {
        ram_copy_u8(bits_tx_, alloc_bits, sizeof(bits_tx_));
        for (size_t k = 0; k < kDsNumTones; ++k) gain_tx_[k] = alloc_gain[k];
        gsync_tx_ = gsync;
        tx_params_ready_ = true;
    } else {
        ram_copy_u8(bits_rx_, alloc_bits, sizeof(bits_rx_));
        for (size_t k = 0; k < kDsNumTones; ++k) gain_rx_[k] = alloc_gain[k];
        gsync_rx_ = gsync;
        bits_per_sym_rx_ = static_cast<uint16_t>(target_bits);
        bytes_per_sym_rx_ = static_cast<uint8_t>(target_bits / 8);
        k_rx_ = static_cast<uint8_t>(opt.ds_bi + 1);
        r_rx_ = opt.r_ds;
        rx_scram_.reset();
        sf_sym_rx_ = 0;
        rx_params_ready_ = true;
    }
}

void SPLDSL_RAM_FUNC(G992Modem::apply_final_showtime_params)() {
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
    showtime_sync_cache_valid_ = false;
    // ITU-T G.992.2 Section 7.8 / 7.9: normalize each b-bit QAM constellation to the same
    // average power as 4-QAM MEDLEY (E=2) before applying fine gain g_i / 512.
    static constexpr float SPLDSL_RAM_DATA("qam_med_norm") kQamMedleyNorm[9] = {
        1.0f, 1.0f,
        1.00000000f, // b=2: sqrt(2/2)
        0.57735027f, // b=3: sqrt(2/6)
        0.44721360f, // b=4: sqrt(2/10)
        0.27735010f, // b=5: sqrt(2/26)
        0.21821789f, // b=6: sqrt(2/42)
        0.13736056f, // b=7: sqrt(2/106)
        0.10846523f, // b=8: sqrt(2/170)
    };
    static constexpr float SPLDSL_RAM_DATA("qam_med_scale") kQamMedleyScale[9] = {
        1.0f, 1.0f,
        1.00000000f, // b=2: sqrt(2/2)
        1.73205081f, // b=3: sqrt(6/2)
        2.23606798f, // b=4: sqrt(10/2)
        3.60555128f, // b=5: sqrt(26/2)
        4.58257569f, // b=6: sqrt(42/2)
        7.28010989f, // b=7: sqrt(106/2)
        9.21954446f, // b=8: sqrt(170/2)
    };
    const size_t tf = tx_first_tone(), tl = tx_last_tone(), tp = tx_pilot_tone();
    const size_t rf = rx_first_tone(), rl = rx_last_tone(), rp = rx_pilot_tone();
    const float ds_scale = cfg_.rx_414k ? (narrow_profile() ? 480000.0f : 180000.0f) : 60000.0f;
    const float ds_hpre_q4 = ds_scale * (16.0f / 256.0f);
    tx_loaded_count_ = 0;
    for (size_t k = tf; k <= tl; ++k) {
        const uint8_t bt = bits_tx_[k] > 8 ? 8 : bits_tx_[k];
        const float gt = static_cast<float>(gain_tx_[k] ? gain_tx_[k] : kNominalGainQ11) * (1.0f / 512.0f);
        gain_tx_f_[k] = gt * kQamMedleyNorm[bt];
        if (k != tp && bits_tx_[k] >= kMinToneBits) {
            tx_loaded_k_[tx_loaded_count_] = static_cast<uint8_t>(k);
            tx_loaded_nb_[tx_loaded_count_] = bits_tx_[k];
            tx_loaded_gain_[tx_loaded_count_] = gain_tx_f_[k];
            tx_loaded_gain_q4_[tx_loaded_count_] = static_cast<int32_t>(std::lround(gain_tx_f_[k] * ds_hpre_q4));
            ++tx_loaded_count_;
        }
    }
    if (cfg_.is_atu_c) {
        const uint16_t pg = gain_tx_[kDsPilotTone] ? gain_tx_[kDsPilotTone] : gsync_tx_;
        const float psc = static_cast<float>(pg ? pg : kNominalGainQ11) * (1.0f / 512.0f);
        tx_pilot_gain_q4_ = static_cast<int32_t>(std::lround(psc * ds_hpre_q4));
    }
    rx_loaded_count_ = 0;
    for (size_t k = rf; k <= rl; ++k) {
        const uint8_t br = bits_rx_[k] > 8 ? 8 : bits_rx_[k];
        const float gr = static_cast<float>(gain_rx_[k] ? gain_rx_[k] : kNominalGainQ11) * (1.0f / 512.0f);
        gain_rx_f_[k] = gr * kQamMedleyNorm[br];
        inv_gain_rx_[k] = (1.0f / gr) * kQamMedleyScale[br];
        h_ref_m2_[k] = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
        feq_scaled_[k] = {feq_showtime_[k].re * inv_gain_rx_[k], feq_showtime_[k].im * inv_gain_rx_[k]};
        if (k != rp && bits_rx_[k] >= kMinToneBits) {
            rx_loaded_k_[rx_loaded_count_] = static_cast<uint8_t>(k);
            rx_loaded_nb_[rx_loaded_count_] = bits_rx_[k];
            rx_loaded_inv_gain_[rx_loaded_count_] = inv_gain_rx_[k];
            rx_loaded_gain_[rx_loaded_count_] = gain_rx_f_[k];
            ++rx_loaded_count_;
        }
    }
}

uint8_t SPLDSL_RAM_FUNC(G992Modem::sync_byte_for_df)(uint8_t df) const {
    if (df == 0) return bit_reverse8(tx_crc_prev_);
    if (df == 1 || df == 34 || df == 35) return 0xFF; // indicator bits, active-low all clear
    if ((df & 3u) == 2u || (df & 3u) == 3u) return 0x0Cu; // eoc no-synchronization fill
    return 0x00; // aoc stuffing
}

void SPLDSL_RAM_FUNC(G992Modem::fill_next_tx_atm_cell)() {
    if (user_tx_tail_ != user_tx_head_) {
        atm_make_cell(kUserVpi, kUserVci, 0, false, user_tx_q_[user_tx_tail_], tx_atm_cell_);
        user_tx_tail_ = (user_tx_tail_ + 1) % kUserCellQueueDepth;
        --user_tx_count_;
    } else if (raw_atm_tx_cb_ && raw_atm_tx_cb_(tx_atm_cell_, raw_atm_user_)) {
        last_data_activity_us_ = prof_now_us_ ? prof_now_us_() : now_us_;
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

uint8_t SPLDSL_RAM_FUNC(G992Modem::next_bearer_byte)() {
    if (tx_atm_pos_ >= kAtmCellBytes) {
        fill_next_tx_atm_cell();
    }
    return bit_reverse8(tx_atm_cell_[tx_atm_pos_++]);
}

void SPLDSL_RAM_FUNC(G992Modem::encode_showtime_symbol)(ComplexF* tones) {
    const size_t tf = tx_first_tone(), tl = tx_last_tone(), tp = tx_pilot_tone();
    const bool narrow = narrow_profile();
    if (narrow) {
        for (size_t k = tf; k <= tl; ++k) tones[k] = {0.0f, 0.0f};
        if (cfg_.is_atu_c) tones[kDsPilotTone] = {0.0f, 0.0f};
    } else {
        ram_zero_tones(tones, cfg_.is_atu_c ? kDsNumTones : kUsNumTones);
    }
    if (sf_sym_tx_ == kSuperframeDataSyms) {
        const bool can_cache = (!uses_echo_canceller() || external_echo_ref_);
        if (!can_cache || !showtime_sync_cache_valid_) {
            if (cfg_.is_atu_c)
                g992_ds_sync_symbol(tones, false, true, tf, tl);
            else
                g992_us_sync_symbol(tones, false, true, tf, tl);
            const float gs = (gsync_tx_ ? static_cast<float>(gsync_tx_) : 512.0f) * (1.0f / 512.0f);
            for (size_t k = tf; k <= tl; ++k) {
                if (tones[k].re != 0 || tones[k].im != 0) {
                    tones[k].re *= gs; tones[k].im *= gs;
                }
            }
            if (cfg_.is_atu_c && (tp < tf || tp > tl)) {
                // Keep the downstream pilot present in the pilot band even for narrow profiles.
                tones[tp] = {gs, gs};
            }
        }
        if (can_cache) tx_sync_sign_ = 2;
        sf_sym_tx_ = 0;
        ++sf_tx_total_;
        ++tx_sf_index_;
        return;
    }

    const uint8_t K = k_tx_ ? k_tx_ : 1;
    const uint8_t R = r_tx_;
    const uint8_t N = static_cast<uint8_t>(K + R);
    uint8_t mux[160];
    uint8_t cw[160];
    mux[0] = sync_byte_for_df(sf_sym_tx_);
    {
        uint8_t out_i = 1;
        while (out_i < K) {
            if (tx_atm_pos_ >= kAtmCellBytes) {
                fill_next_tx_atm_cell();
            }
            const size_t avail = kAtmCellBytes - tx_atm_pos_;
            const size_t take = (static_cast<size_t>(K - out_i) < avail) ? static_cast<size_t>(K - out_i) : avail;
            const uint8_t* src = tx_atm_cell_ + tx_atm_pos_;
            for (size_t j = 0; j < take; ++j) mux[out_i++] = bit_reverse8(src[j]);
            tx_atm_pos_ += take;
        }
    }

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
    else ram_copy_u8(cw, mux, K);

    // Fast O(1) inline float-LUT QAM encoding over compact loaded-tone list (ascending tone k).
    static constexpr float SPLDSL_RAM_DATA("enc_qam3_xf") kEncX3f[8] = { 1.f,  1.f, -1.f, -1.f, -3.f,  1.f, -1.f,  3.f};
    static constexpr float SPLDSL_RAM_DATA("enc_qam3_yf") kEncY3f[8] = { 1.f, -1.f,  1.f, -1.f,  1.f,  3.f, -3.f, -1.f};
    static constexpr float SPLDSL_RAM_DATA("enc_qam4_f")  kEnc4f[4]  = { 1.f,  3.f, -3.f, -1.f};
    static constexpr float SPLDSL_RAM_DATA("enc_qam6_f")  kEnc6f[8]  = { 1.f,  3.f,  5.f,  7.f, -7.f, -5.f, -3.f, -1.f};
    uint32_t bitbuf = 0;
    uint32_t bitcnt = 0;
    size_t byte_idx = 0;
    const size_t n_loaded = tx_loaded_count_;
    for (size_t li = 0; li < n_loaded; ++li) {
        const size_t k = tx_loaded_k_[li];
        const uint8_t nb = tx_loaded_nb_[li];
        while (bitcnt < nb && byte_idx < N) {
            bitbuf |= static_cast<uint32_t>(cw[byte_idx++]) << bitcnt;
            bitcnt += 8u;
        }
        const uint32_t val = bitbuf & ((1u << nb) - 1u);
        bitbuf >>= nb;
        bitcnt = (bitcnt >= nb) ? (bitcnt - nb) : 0u;
        const float sc = tx_loaded_gain_[li];
        if (nb == 2u) {
            tones[k] = {(val & 2u) ? -sc : sc, (val & 1u) ? -sc : sc};
        } else if (nb == 3u) {
            tones[k] = {kEncX3f[val] * sc, kEncY3f[val] * sc};
        } else if (nb == 4u) {
            const uint32_t ix = ((val >> 2) & 2u) | ((val >> 1) & 1u);
            const uint32_t iy = ((val >> 1) & 2u) | (val & 1u);
            tones[k] = {kEnc4f[ix] * sc, kEnc4f[iy] * sc};
        } else if (nb == 5u) {
            const uint32_t n3 = (val >> 2) & 7u;
            const float x = 2.0f * kEncX3f[n3] + ((val & 2u) ? 1.0f : -1.0f);
            const float y = 2.0f * kEncY3f[n3] + ((val & 1u) ? 1.0f : -1.0f);
            tones[k] = {x * sc, y * sc};
        } else if (nb == 6u) {
            const uint32_t ix = ((val >> 3) & 4u) | ((val >> 2) & 2u) | ((val >> 1) & 1u);
            const uint32_t iy = ((val >> 2) & 4u) | ((val >> 1) & 2u) | (val & 1u);
            tones[k] = {kEnc6f[ix] * sc, kEnc6f[iy] * sc};
        } else {
            const ComplexF pt = qam_encode(nb, static_cast<uint16_t>(val));
            tones[k] = {pt.re * sc, pt.im * sc};
        }
    }
    if (cfg_.is_atu_c) {
        uint16_t pg = gain_tx_[kDsPilotTone] ? gain_tx_[kDsPilotTone] : gsync_tx_;
        float sc = static_cast<float>(pg ? pg : kNominalGainQ11) * (1.0f / 512.0f);
        tones[kDsPilotTone] = {sc, sc};
    }
    ++sf_sym_tx_;
}

void SPLDSL_RAM_FUNC(G992Modem::encode_showtime_symbol_ds_fast)(int16_t* out_tx_q15) {
    // Zero-float Annex A full-band downstream Showtime data symbol encoder + Q4 integer IFFT.
    const uint8_t K = k_tx_ ? k_tx_ : 1;
    const uint8_t R = r_tx_;
    const uint8_t N = static_cast<uint8_t>(K + R);
    uint8_t mux[160];
    uint8_t cw[160];
    mux[0] = sync_byte_for_df(sf_sym_tx_);
    {
        uint8_t out_i = 1;
        while (out_i < K) {
            if (tx_atm_pos_ >= kAtmCellBytes) {
                fill_next_tx_atm_cell();
            }
            const size_t avail = kAtmCellBytes - tx_atm_pos_;
            const size_t take = (static_cast<size_t>(K - out_i) < avail) ? static_cast<size_t>(K - out_i) : avail;
            const uint8_t* src = tx_atm_cell_ + tx_atm_pos_;
            for (size_t j = 0; j < take; ++j) mux[out_i++] = bit_reverse8(src[j]);
            tx_atm_pos_ += take;
        }
    }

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
    else ram_copy_u8(cw, mux, K);

    alignas(8) int32_t tones_q4[kDsNumTones * 2];
    const bool narrow = narrow_profile();
    // Zero only active DS range (tones 33..47 in narrowband, 32..127 in full-band) without Flash memset.
    const size_t z_start = narrow ? (kRx414DsFirstTone * 2u) : (kDsFirstTone * 2u);
    const size_t z_end   = narrow ? ((kRx414DsLastTone + 1u) * 2u) : (kDsNumTones * 2u);
    for (size_t i = z_start; i < z_end; ++i) {
        tones_q4[i] = 0;
#if defined(__GNUC__)
        __asm__ volatile("" : : "r"(tones_q4) : "memory");
#endif
    }

    static constexpr int8_t SPLDSL_RAM_DATA("enc_qam3_xi") kEncX3i[8] = { 1,  1, -1, -1, -3,  1, -1,  3};
    static constexpr int8_t SPLDSL_RAM_DATA("enc_qam3_yi") kEncY3i[8] = { 1, -1,  1, -1,  1,  3, -3, -1};
    static constexpr int8_t SPLDSL_RAM_DATA("enc_qam4_i")  kEnc4i[4]  = { 1,  3, -3, -1};
    static constexpr int8_t SPLDSL_RAM_DATA("enc_qam6_i")  kEnc6i[8]  = { 1,  3,  5,  7, -7, -5, -3, -1};
    uint32_t bitbuf = 0;
    uint32_t bitcnt = 0;
    size_t byte_idx = 0;
    const size_t n_loaded = tx_loaded_count_;
    for (size_t li = 0; li < n_loaded; ++li) {
        const size_t k = tx_loaded_k_[li];
        const uint8_t nb = tx_loaded_nb_[li];
        while (bitcnt < nb && byte_idx < N) {
            bitbuf |= static_cast<uint32_t>(cw[byte_idx++]) << bitcnt;
            bitcnt += 8u;
        }
        const uint32_t val = bitbuf & ((1u << nb) - 1u);
        bitbuf >>= nb;
        bitcnt = (bitcnt >= nb) ? (bitcnt - nb) : 0u;
        const int32_t sc = tx_loaded_gain_q4_[li];
        if (nb == 2u) {
            tones_q4[2 * k]     = (val & 2u) ? -sc : sc;
            tones_q4[2 * k + 1] = (val & 1u) ? -sc : sc;
        } else if (nb == 3u) {
            tones_q4[2 * k]     = kEncX3i[val] * sc;
            tones_q4[2 * k + 1] = kEncY3i[val] * sc;
        } else if (nb == 4u) {
            const uint32_t ix = ((val >> 2) & 2u) | ((val >> 1) & 1u);
            const uint32_t iy = ((val >> 1) & 2u) | (val & 1u);
            tones_q4[2 * k]     = kEnc4i[ix] * sc;
            tones_q4[2 * k + 1] = kEnc4i[iy] * sc;
        } else if (nb == 5u) {
            const uint32_t n3 = (val >> 2) & 7u;
            const int32_t x = 2 * kEncX3i[n3] + ((val & 2u) ? 1 : -1);
            const int32_t y = 2 * kEncY3i[n3] + ((val & 1u) ? 1 : -1);
            tones_q4[2 * k]     = x * sc;
            tones_q4[2 * k + 1] = y * sc;
        } else if (nb == 6u) {
            const uint32_t ix = ((val >> 3) & 4u) | ((val >> 2) & 2u) | ((val >> 1) & 1u);
            const uint32_t iy = ((val >> 2) & 4u) | ((val >> 1) & 2u) | (val & 1u);
            tones_q4[2 * k]     = kEnc6i[ix] * sc;
            tones_q4[2 * k + 1] = kEnc6i[iy] * sc;
        } else {
            const ComplexF pt = qam_encode(nb, static_cast<uint16_t>(val));
            tones_q4[2 * k]     = static_cast<int32_t>(pt.re) * sc;
            tones_q4[2 * k + 1] = static_cast<int32_t>(pt.im) * sc;
        }
    }
    tones_q4[2 * kDsPilotTone]     = tx_pilot_gain_q4_;
    tones_q4[2 * kDsPilotTone + 1] = tx_pilot_gain_q4_;
    ++sf_sym_tx_;

    if (tx_cp_) {
        int16_t* body = out_tx_q15 + kDsCp;
        if (narrow) real_ifft_256_narrow_ds_q4(tones_q4, body);
        else        real_ifft_256_q4_ds(tones_q4, body);
        ram_copy_i16(out_tx_q15, body + (kDsFftN - kDsCp), kDsCp);
    } else {
        if (narrow) real_ifft_256_narrow_ds_q4(tones_q4, out_tx_q15);
        else        real_ifft_256_q4_ds(tones_q4, out_tx_q15);
    }
}

void SPLDSL_RAM_FUNC(G992Modem::decode_showtime_symbol)(const ComplexF* rx_tones) {
    const size_t rf = rx_first_tone(), rl = rx_last_tone(), rp = rx_pilot_tone();
    const size_t K = k_rx_ ? k_rx_ : 1;
    const size_t R = r_rx_;
    const size_t N = K + R;
    if (N == 0 || N > 160) return;

    // Only test for the superframe sync symbol while acquiring lock or on the
    // scheduled sync symbol (sf_sym_rx_ == 68). Correlating all rf..rl tones
    // (including unloaded tones that are silent on data symbols and active on
    // sync symbols) prevents false sync triggers on low-tone-count QPSK data
    // symbols and skips sync correlation on all 68 data symbols once locked.
    if (!rx_showtime_locked_ || sf_sym_rx_ == kSuperframeDataSyms) {
        float dot = 0.0f, ey = 0.0f, ee = 0.0f;
        for (size_t k = rf; k <= rl; ++k) {
            if (k == rp) continue;
            const ComplexF e = showtime_sync_rx_[k];
            const float e2 = e.re * e.re + e.im * e.im;
            if (e2 < 0.25f) continue;
            const float yr0 = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
            const float yi0 = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
            float yr = yr0, yi = yi0;
            const float y2 = yr * yr + yi * yi;
            // Soft-limit single-tone outliers so one noisy/faded carrier cannot dominate ey
            // and blind the superframe sync detector while the rest of the band is locked.
            if (y2 > 4.0f * e2) {
                const float sc = 2.0f * std::sqrt(e2 / y2);
                yr *= sc;
                yi *= sc;
            }
            dot += yr * e.re + yi * e.im;
            ey += yr * yr + yi * yi;
            ee += e2;
        }
        // Strict cos > 0.70 (0.49) during initial superframe acquisition prevents false
        // locks on data symbols; once locked on the scheduled 69th symbol, cos > 0.45
        // (0.2025) tolerates momentary phase/alias dips while still catching LOS/sync loss.
        const float cos2_thr = rx_showtime_locked_ ? 0.2025f : 0.49f;
        const bool is_sync = (dot > 0.0f && ey > 1e-9f && ee > 1e-9f &&
                              (dot * dot) > (cos2_thr * ey * ee));
        if (is_sync) {
            rx_sync_fail_ = 0;
            showtime_acq_syms_ = 0;
            if (!rx_showtime_locked_) {
                rx_showtime_locked_ = true;
                // The self-synchronizing descrambler has been fed continuously even
                // before superframe lock, so do not reset it here.
                rx_have_prev_crc_ = false;
                rx_crc_running_ = 0;
                atm_rx_delin_.reset();
                sf_sym_rx_ = 0;
                sf_rx_total_ = 0;
            } else {
                // On 414 kHz hardware, keep h_est_/feq_showtime_ frozen to the R-MEDLEY
                // reference so per-tone FEQ adaptation cannot absorb a linear phase slope
                // and silently walk the FFT window out of the 6-sample cyclic prefix.
                if (!cfg_.rx_414k) {
                    for (size_t k = rf; k <= rl; ++k) {
                        if (k == rp) continue;
                        const ComplexF e = showtime_sync_rx_[k];
                        const float e2 = e.re * e.re + e.im * e.im;
                        if (e2 < 0.25f) continue;
                        const float yr = rx_tones[k].re * feq_showtime_[k].re - rx_tones[k].im * feq_showtime_[k].im;
                        const float yi = rx_tones[k].re * feq_showtime_[k].im + rx_tones[k].im * feq_showtime_[k].re;
                        const float re_p = yr * e.re + yi * e.im;
                        const float im_p = yi * e.re - yr * e.im;
                        const float p2 = re_p * re_p + im_p * im_p;
                        if (p2 < 1e-6f) continue;
                        if (bits_rx_[k] < kMinToneBits || re_p <= 0.0f || std::fabs(im_p) > re_p) {
                            const float inv_e2 = 1.0f / e2;
                            const float hr = (rx_tones[k].re * e.re + rx_tones[k].im * e.im) * inv_e2;
                            const float hi = (rx_tones[k].im * e.re - rx_tones[k].re * e.im) * inv_e2;
                            const float hm2 = hr * hr + hi * hi;
                            const float cur2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                            if (hm2 > 1e-6f && cur2 > 1e-6f) {
                                const float sc = std::sqrt(cur2 / hm2);
                                const float a = (bits_rx_[k] < kMinToneBits) ? 0.15f : 0.50f;
                                h_est_[k].re = (1.0f - a) * h_est_[k].re + a * (hr * sc);
                                h_est_[k].im = (1.0f - a) * h_est_[k].im + a * (hi * sc);
                                const float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                                if (m2 > 1e-6f) {
                                    const float inv_m2 = 1.0f / m2;
                                    feq_showtime_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                                    feq_scaled_[k] = {feq_showtime_[k].re * inv_gain_rx_[k],
                                                      feq_showtime_[k].im * inv_gain_rx_[k]};
                                }
                            }
                        }
                    }
                }
                sf_sym_rx_ = 0;
                ++sf_rx_total_;
                if (atm_rx_delin_.state() == AtmCellDelineator::State::Sync) {
                    unsynced_frames_ = 0;
                    if (showtime_since_us_ == 0) {
                        showtime_since_us_ = prof_now_us_ ? prof_now_us_() : (now_us_ ? now_us_ : 1ULL);
                    }
                } else if (++unsynced_frames_ >= 60) {
                    retrain_with_reason(DropReason::AtmNoSync);
                    return;
                }
            }
            return;
        }
        if (rx_showtime_locked_) {
            // Expected sync symbol missed. True wire-unplug LOS (received FEQ energy
            // >4 dB below expected sync energy `ee`) retrains quickly (4 superframes
            // ~= 68 ms), while signal-present noise bursts tolerate 15 misses (~255 ms).
            const uint32_t max_misses = (ey < 0.40f * ee) ? 4u : 25u;
            if (++rx_sync_fail_ >= max_misses) {
                retrain_with_reason(DropReason::SyncLoss);
                return;
            }
            sf_sym_rx_ = 0;
            return;
        }
        // Bound Showtime sync acquisition so we never hang indefinitely if the peer dropped.
        if (++showtime_acq_syms_ >= 1500u) {
            retrain_with_reason(DropReason::SyncLoss);
            return;
        }
        // Skip full QAM decoding while searching for the first superframe sync symbol;
        // the 23-bit self-synchronizing descrambler re-locks within 1 data symbol after sync.
        return;
    }

    uint8_t cw[160];
    uint32_t bitbuf = 0;
    uint32_t bitcnt = 0;
    size_t byte_idx = 0;
    float dd_im_acc = 0.0f, dd_re_acc = 0.0f;
    const bool run_pll = rx_showtime_locked_ && cfg_.rx_414k && ((rx_syms_ & 7u) == 0u);
    const size_t n_rx_loaded = rx_loaded_count_;
    for (size_t li = 0; li < n_rx_loaded; ++li) {
        const size_t k = rx_loaded_k_[li];
        const uint8_t nb = rx_loaded_nb_[li];
        const ComplexF fs = feq_scaled_[k];
        const ComplexF pt = {
            rx_tones[k].re * fs.re - rx_tones[k].im * fs.im,
            rx_tones[k].re * fs.im + rx_tones[k].im * fs.re
        };
        const bool need_ref = run_pll || (rx_showtime_locked_ && !cfg_.rx_414k);
        ComplexF ref{};
        uint16_t val = 0;
        if (nb == 2u) {
            const uint16_t bx = (pt.re < 0.0f) ? 2u : 0u;
            const uint16_t by = (pt.im < 0.0f) ? 1u : 0u;
            val = static_cast<uint16_t>(bx | by);
            ref = {bx ? -1.0f : 1.0f, by ? -1.0f : 1.0f};
        } else if (nb == 3u) {
            static constexpr uint8_t SPLDSL_RAM_DATA("st_qam3_lut") kLut3[16] = {
                6, 3, 4, 4,  6, 3, 2, 2,  1, 1, 0, 5,  7, 7, 0, 5
            };
            static constexpr int8_t SPLDSL_RAM_DATA("st_qam3_x") kX3[8] = { 1,  1, -1, -1, -3,  1, -1,  3};
            static constexpr int8_t SPLDSL_RAM_DATA("st_qam3_y") kY3[8] = { 1, -1,  1, -1,  1,  3, -3, -1};
            const uint32_t gx = (pt.re < 0.0f) ? ((pt.re < -2.0f) ? 0u : 1u) : ((pt.re < 2.0f) ? 2u : 3u);
            const uint32_t gy = (pt.im < 0.0f) ? ((pt.im < -2.0f) ? 0u : 1u) : ((pt.im < 2.0f) ? 2u : 3u);
            val = kLut3[(gx << 2) | gy];
            ref = {static_cast<float>(kX3[val]), static_cast<float>(kY3[val])};
        } else if (nb == 4u) {
            uint16_t bx, by;
            float rx, ry;
            if (pt.re < 0.0f) {
                if (pt.re < -2.0f) { bx = 8u;  rx = -3.0f; }
                else               { bx = 10u; rx = -1.0f; }
            } else {
                if (pt.re < 2.0f)  { bx = 0u;  rx =  1.0f; }
                else               { bx = 2u;  rx =  3.0f; }
            }
            if (pt.im < 0.0f) {
                if (pt.im < -2.0f) { by = 4u;  ry = -3.0f; }
                else               { by = 5u;  ry = -1.0f; }
            } else {
                if (pt.im < 2.0f)  { by = 0u;  ry =  1.0f; }
                else               { by = 1u;  ry =  3.0f; }
            }
            val = static_cast<uint16_t>(bx | by);
            ref = {rx, ry};
        } else if (nb == 6u) {
            static constexpr uint8_t SPLDSL_RAM_DATA("st_qam6_x") kDec6X[8] = {32, 34, 40, 42, 0, 2, 8, 10};
            int gx = static_cast<int>((pt.re + 8.0f) * 0.5f);
            if (gx < 0) gx = 0; else if (gx > 7) gx = 7;
            int gy = static_cast<int>((pt.im + 8.0f) * 0.5f);
            if (gy < 0) gy = 0; else if (gy > 7) gy = 7;
            val = static_cast<uint16_t>(kDec6X[gx] | (kDec6X[gy] >> 1));
            ref = {static_cast<float>(2 * gx - 7), static_cast<float>(2 * gy - 7)};
        } else {
            val = qam_decode(nb, pt, nullptr, need_ref ? &ref : nullptr);
        }
        bitbuf |= static_cast<uint32_t>(val) << bitcnt;
        bitcnt += nb;
        while (bitcnt >= 8u && byte_idx < N) {
            cw[byte_idx++] = static_cast<uint8_t>(bitbuf & 0xFFu);
            bitbuf >>= 8;
            bitcnt -= 8u;
        }
        if (rx_showtime_locked_) {
            if (run_pll) {
                const float fk = static_cast<float>(k);
                dd_im_acc += fk * (pt.im * ref.re - pt.re * ref.im);
                dd_re_acc += fk * fk * (pt.re * ref.re + pt.im * ref.im);
            }
            // On 414 kHz hardware, keep feq_showtime_ frozen to the R-MEDLEY channel
            // estimate while the coherent Type-II timing PLL (run_pll) tracks clock drift,
            // preventing FEQ/PLL phase-slope competition from walking out of the 6-sample CP.
            if (!cfg_.rx_414k) {
                const float er = pt.re - ref.re;
                const float ei = pt.im - ref.im;
                const float ref2 = ref.re * ref.re + ref.im * ref.im;
                if ((er * er + ei * ei) < 0.35f * ref2) {
                    const float g = rx_loaded_gain_[li];
                    const float rr = ref.re * g, ri = ref.im * g;
                    const float e2 = rr * rr + ri * ri;
                    if (e2 > 1e-6f) {
                        const float inv_e2 = 1.0f / e2;
                        const float hr = (rx_tones[k].re * rr + rx_tones[k].im * ri) * inv_e2;
                        const float hi = (rx_tones[k].im * rr - rx_tones[k].re * ri) * inv_e2;
                        const float alpha = cfg_.rx_414k ? 0.05f : 0.02f;
                        h_est_[k].re = (1.0f - alpha) * h_est_[k].re + alpha * hr;
                        h_est_[k].im = (1.0f - alpha) * h_est_[k].im + alpha * hi;
                        float m2 = h_est_[k].re * h_est_[k].re + h_est_[k].im * h_est_[k].im;
                        const float ref_m2 = h_ref_m2_[k];
                        if (ref_m2 > 1e-6f && m2 > 1e-6f) {
                            const float lo_m2 = 0.25f * ref_m2;
                            const float hi_m2 = 4.00f * ref_m2;
                            if (m2 < lo_m2) {
                                const float sc = std::sqrt(lo_m2 / m2);
                                h_est_[k].re *= sc;
                                h_est_[k].im *= sc;
                                m2 = lo_m2;
                            } else if (m2 > hi_m2) {
                                const float sc = std::sqrt(hi_m2 / m2);
                                h_est_[k].re *= sc;
                                h_est_[k].im *= sc;
                                m2 = hi_m2;
                            }
                        }
                        if (m2 > 1e-6f) {
                            const float inv_m2 = 1.0f / m2;
                            feq_showtime_[k] = {h_est_[k].re * inv_m2, -h_est_[k].im * inv_m2};
                            feq_scaled_[k] = {feq_showtime_[k].re * inv_gain_rx_[k],
                                              feq_showtime_[k].im * inv_gain_rx_[k]};
                        }
                    }
                }
            }
        }
    }
    if (byte_idx < N) {
        cw[byte_idx++] = static_cast<uint8_t>(bitbuf & 0xFFu);
        while (byte_idx < N) {
            cw[byte_idx++] = 0;
#if defined(__GNUC__)
            __asm__ volatile("" : : "r"(cw) : "memory");
#endif
        }
    }
    if (run_pll && dd_re_acc > 1.0f) {
        // Type-II coherent timing PLL (updated every 4th symbol = ~1015 Hz): drives the
        // residual linear-in-k phase slope to zero with 1/4 the CPU overhead.
        float dphi = dd_im_acc / dd_re_acc;
        if (dphi > 0.03f) dphi = 0.03f;
        else if (dphi < -0.03f) dphi = -0.03f;
        const float err_samples = -dphi * static_cast<float>(kRx414FftN) / kTwoPi;
        const float step_s = 0.25f * err_samples;
        timing_error_ += step_s;
        const float rot_scale = kTwoPi * step_s / static_cast<float>(kRx414FftN);
        for (size_t k = rf; k <= rl; ++k) {
            const float ang = rot_scale * static_cast<float>(k);
            const float a2 = ang * ang;
            const float cr = 1.0f - 0.5f * a2;
            const float ci = ang;
            const ComplexF v = timing_corr_[k];
            timing_corr_[k] = {v.re * cr - v.im * ci, v.re * ci + v.im * cr};
        }
        const float max_drift = 100.0e-6f * static_cast<float>(kRx414SymLen);
        drift_per_symbol_ += 0.004f * err_samples;
        if (drift_per_symbol_ > max_drift) drift_per_symbol_ = max_drift;
        else if (drift_per_symbol_ < -max_drift) drift_per_symbol_ = -max_drift;
        if ((rx_syms_ & 15u) == 0u) update_drift_step();
    }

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
        if (rx_have_prev_crc_ && cw[0] != bit_reverse8(rx_crc_expected_next_)) ++crc8_errors_;
        rx_crc_running_ = crc8_g992(cw + 1, K - 1, 0x00);
    } else {
        rx_crc_running_ = crc8_g992(cw, K, rx_crc_running_);
    }
    if (sf_sym_rx_ == kSuperframeDataSyms - 1) {
        // Superframe 0 right after sync acquisition warms up the 23-bit self-synchronizing
        // descrambler during df=0, so start CRC-8 checking from superframe 1 onward.
        if (sf_rx_total_ > 0) {
            rx_crc_expected_next_ = rx_crc_running_;
            rx_have_prev_crc_ = true;
        }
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
            // we see 16 consecutive coherent broadband symbols (requiring >= 8 active
            // tones rejects 3-carrier G.994.1 R-TONE1 if the remote restarted).
            if ((tx_state_ == InitState::Pilot1 || tx_state_ == InitState::Pilot1A) && energy > kEnergyOn) {
                size_t active_t = 0;
                const float t_thr = 0.01f * energy;
                for (size_t k = rf; k <= rl; ++k) {
                    if (k == rp) continue;
                    const float e2 = rx_tones[k].re * rx_tones[k].re + rx_tones[k].im * rx_tones[k].im;
                    if (e2 > t_thr) ++active_t;
                }
                if (active_t < 8u) {
                    c_state_syms_ = 0;
                } else if (c_state_syms_ == 0) {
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
                c_state_syms_ = 0;
                rx_state_ = InitState::Reverb2;
            }
            break;

        case CPhase::Ect:
            break;

        case CPhase::Reverb2:
            // R-REVERB2 resumes after 2560 symbols (0.63 s) of R-QUIET3 + R-ECT,
            // during which crystal ppm offset can rotate upstream carrier phase
            // past 90-180 deg. Wait a brief guard past R-ECT, then unconditionally
            // re-lock h_est_ on 64 coherent R-REVERB2 symbols before arming WaitSegue1.
            if (c_sync_timer_ >= 6720 && energy > kEnergyOn) {
                if (c_state_syms_ == 0u) {
                    train_reverb(rx_tones, 1.0f);
                    c_state_syms_ = 1u;
                } else if (corr > 0.5f) {
                    const float a = (c_state_syms_ < 8u) ? 0.25f : 0.125f;
                    train_reverb(rx_tones, a);
                    if (++c_state_syms_ >= 64u) {
                        c_phase_ = CPhase::WaitSegue1;
                        c_segue_confirm_ = 0;
                        c_state_syms_ = 0;
                        rx_state_ = InitState::Reverb2;
                    }
                } else {
                    train_reverb(rx_tones, 1.0f);
                    c_state_syms_ = 1u;
                }
            }
            break;

        case CPhase::WaitSegue1:
            if (energy > kEnergyOn && corr < -0.45f) {
                if (++c_segue_confirm_ >= 3u) {
                    c_phase_ = CPhase::Segue1;
                    r_phase_syms_ = c_segue_confirm_;
                    c_segue_confirm_ = 0;
                    rx_state_ = InitState::Segue1;
                }
            } else {
                c_segue_confirm_ = 0;
                if (energy > kEnergyOff && corr > -0.35f) train_reverb(rx_tones, 0.125f);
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
                if (++cp_train_syms_ == 32u) {
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                    c_reverb3_drift_syms_ = 0;
                    c_segue_confirm_ = 0;
                }
            } else if (cp_ok && energy > kEnergyOn && corr < -0.45f) {
                if (++c_segue_confirm_ >= 3u) {
                    c_phase_ = CPhase::Segue2;
                    r_phase_syms_ = c_segue_confirm_;
                    c_segue_confirm_ = 0;
                    rx_state_ = InitState::Segue2;
                }
            } else {
                c_segue_confirm_ = 0;
                if (cp_ok && energy > kEnergyOff && corr > -0.35f) {
                    train_reverb(rx_tones, 0.125f);
                    if (cfg_.rx_414k && ++c_reverb3_drift_syms_ == 128u) {
                        const bool first = (drift_per_symbol_ == 0.0f);
                        update_medley_drift(128u, !first);
                        if (first) timing_error_ += drift_per_symbol_ * 160.0f;
                        std::copy_n(h_est_, kDsNumTones, timing_ref_);
                        c_reverb3_drift_syms_ = 0;
                    }
                }
            }
            break;
        }

        case CPhase::Segue2:
            if (++r_phase_syms_ >= 10) {
                c_phase_ = CPhase::MsgRates1;
                rx_state_ = InitState::Rates1;
                msg_stage_ = 0;
                init_rx_count_ = 0;
                r_rates_preamble_locked_ = false;
                r_preamble_last_bit_ = -1;
                r_preamble_run_ = 0;
            }
            break;

        case CPhase::MsgRates1: {
            if (cfg_.rx_414k) {
                if (!cp_locked_) break;
                if (!r_rates_preamble_locked_) {
                    uint8_t bit = demod_sync_bit(rx_tones);
                    if (r_preamble_run_ == 0) {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        r_preamble_run_ = 1;
                        if (energy > kEnergyOff) train_reverb(rx_tones, 0.125f, bit != 0);
                        break;
                    }
                    if (bit != static_cast<uint8_t>(r_preamble_last_bit_)) {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        if (r_preamble_run_ < 255u) ++r_preamble_run_;
                    } else if (r_preamble_run_ >= 8u) {
                        if (bit != 0u) {
                            for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                                h_est_[k].re = -h_est_[k].re; h_est_[k].im = -h_est_[k].im;
                                feq_[k].re = -feq_[k].re; feq_[k].im = -feq_[k].im;
                                feq_showtime_[k].re = -feq_showtime_[k].re;
                                feq_showtime_[k].im = -feq_showtime_[k].im;
                            }
                            bit ^= 1u;
                        }
                        for (size_t i = 0; i < 32u; ++i)
                            init_rx_bits_[i] = static_cast<uint8_t>((0x55u >> (i & 7u)) & 1u);
                        init_rx_count_ = 32u;
                        init_rx_bits_[init_rx_count_++] = bit;
                        r_rates_preamble_locked_ = true;
                        msg_stage_ = 0;
                        if (energy > kEnergyOff) train_reverb(rx_tones, 0.125f, bit != 0);
                        break;
                    } else {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        r_preamble_run_ = 1;
                    }
                    if (energy > kEnergyOff) train_reverb(rx_tones, 0.125f, bit != 0);
                    break;
                }
            }
            if (init_rx_count_ == 42) {
                diag_preamble_ok_ = static_cast<uint32_t>(std::fabs(corr) * 1000.0f);
            }
            const uint8_t sync_bit = demod_sync_bit(rx_tones);
            if (cfg_.rx_414k && cp_locked_ && energy > kEnergyOff)
                train_reverb(rx_tones, 0.125f, sync_bit != 0);
            if (init_rx_count_ < kMaxMsgBits)
                init_rx_bits_[init_rx_count_++] = sync_bit;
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
            if (cfg_.rx_414k) {
                if (medley_rx_index_ == 64) {
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                    medley_drift_ref_valid_ = true;
                    medley_drift_next_ = 192;
                } else if (medley_drift_ref_valid_ && medley_rx_index_ >= medley_drift_next_) {
                    const uint32_t span = (medley_drift_next_ == 192) ? 128u : 512u;
                    const bool first = (drift_per_symbol_ == 0.0f);
                    update_medley_drift(span, !first);
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                    medley_drift_next_ = medley_rx_index_ + 512u;
                }
            }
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
            } else if (energy > kEnergyOff && corr > -0.35f) {
                train_reverb(rx_tones, 0.0625f);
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
    const bool skip_cached_tones = (!uses_echo_canceller() || external_echo_ref_);
    if (!skip_cached_tones) std::memset(tx_tones, 0, kDsNumTones * sizeof(ComplexF));
    auto emit_sync = [&](bool invert) {
        if (!skip_cached_tones) g992_ds_sync_symbol(tx_tones, invert, true, tf, tl);
        tx_sync_sign_ = invert ? -1 : 1;
    };
    auto emit_pilot = [&](float amp = 1.0f) {
        if (skip_cached_tones) ram_zero_tones(tx_tones, kDsNumTones);
        // ITU-T G.992.2: tone 64 pilot uses 4-QAM (0,0) -> (+,+) at 45 deg, continuous
        // in phase with the pilot carried in C-REVERB / C-SEGUE / C-MEDLEY / Showtime.
        tx_tones[kDsPilotTone] = {amp, amp};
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
    const bool use_r_ack1 = g994_session_.negotiated_r_ack1();
    if (tx_state_ == InitState::Quiet2) {
        if (++tx_syms_ >= 32) {
            tx_state_ = use_r_ack1 ? InitState::Pilot1A : InitState::Pilot1;
            tx_syms_ = 0;
        }
        return;
    }
    if (c_reverb1_seen_ && !c_messages_started_) {
        uint32_t t = c_sync_timer_;
        if (t < 512) {
            if (use_r_ack1) {
                if (skip_cached_tones) ram_zero_tones(tx_tones, kDsNumTones);
                tx_state_ = InitState::Quiet3A;
            } else {
                emit_pilot(narrow ? 2.2f : 1.0f);
                tx_state_ = InitState::Pilot1;
            }
            return;
        }
        if (t < 1024) { emit_sync(false); tx_state_ = InitState::Reverb1; return; }
        if (t < 4096) { emit_pilot(1.0f); tx_state_ = InitState::Pilot2; return; }
        if (t < 4608) {
            // Vendor-defined C-ECT: broadband PRBS across tones 1..47 (4.3-202.7 kHz)
            // so the 8-tap echo canceller learns the full analog RC impulse response
            // across both bands and cancels out-of-band CP-discontinuity sidelobes.
            if (narrow && cfg_.rx_414k && cfg_.echo_cancel_enabled) {
                if (!(skip_cached_tones && tx_cache_kind_ == 3 && tx_cp_ == tx_cache_cp_)) {
                    ram_zero_tones(tx_tones, kDsNumTones);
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
        if (t < 6656) {
            if (use_r_ack1) {
                if (skip_cached_tones) ram_zero_tones(tx_tones, kDsNumTones);
                tx_state_ = InitState::Quiet5;
            } else {
                emit_pilot(1.0f);
                tx_state_ = InitState::Pilot3;
            }
            return;
        }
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
        emit_pilot(narrow ? 2.2f : 1.0f);
        tx_state_ = use_r_ack1 ? InitState::Pilot1A : InitState::Pilot1;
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
            if (!(skip_cached_tones && tx_syms_ > 0 && (cfg_.medley_cache || cfg_.medley_cache_i8) &&
                  cfg_.medley_capacity >= 511u * kDsFftN)) {
                if (skip_cached_tones) ram_zero_tones(tx_tones, kDsNumTones);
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
                // Refine C-RATES-RA dynamically to the measured DS & US capacities.
                update_rate_options_ra();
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
            if (skip_cached_tones && qpsk_cache_valid_) {
                tx_qpsk_byte_active_ = true;
                tx_qpsk_byte_val_ = byte;
            } else {
                modulate_qpsk_byte_ds(byte, tx_tones);
            }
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
                uint8_t block[73];
                ram_zero_u8(block, 73);
                build_c_msg2_bytes(block);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(block, 4), c2);
                block[4] = c2[0]; block[5] = c2[1];
                // ITU-T G.992.2 Table 37: C-RATES2 one-hot nibbles (DS opt in bits 7:4, US opt in bits 3:0).
                block[6] = static_cast<uint8_t>((1u << ((sel_ds_opt_ & 3u) + 4u)) | (1u << (sel_us_opt_ & 3u)));
                pack_crc16_bytes(crc16_g992_init(block + 6, 1), c2);
                block[7] = c2[0]; block[8] = c2[1];
                build_bg_upstream(block + 9);
                pack_crc16_bytes(crc16_g992_init(block + 9, 62), c2);
                block[71] = c2[0]; block[72] = c2[1];
                ram_copy_u8(init_tx_bits_, block, 73);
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
            if (skip_cached_tones && qpsk_cache_valid_) {
                tx_qpsk_byte_active_ = true;
                tx_qpsk_byte_val_ = byte;
            } else {
                modulate_qpsk_byte_ds(byte, tx_tones);
            }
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
            // Require a sustained, pure C-PILOT1 tone (16 consecutive symbols above
            // floor with pilot strongly dominating the data band) so multi-tone
            // G.994.1 signals can never false-trigger R-REVERB1 while real C-PILOT1
            // locks immediately even if it started before WaitPilot entered.
            if (pilot_mag2 > 5.0e7f && pilot_mag2 > 4.0f * energy) {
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
            if (r_phase_ == RPhase::Reverb1) { r_rx_phase_ = RPhase::Reverb1; rx_state_ = InitState::Reverb1; }
            else if (r_phase_ == RPhase::Quiet3 || r_phase_ == RPhase::Ect) { r_rx_phase_ = RPhase::Quiet3; rx_state_ = InitState::Ect; }
            else if (r_phase_ == RPhase::Reverb2) { r_rx_phase_ = RPhase::Reverb2; rx_state_ = InitState::Reverb2; }
            else if (r_phase_ == RPhase::Reverb3) { r_rx_phase_ = RPhase::Reverb3; rx_state_ = InitState::Reverb3; }
            break;

        case RPhase::Reverb1:
        case RPhase::Quiet3:
        case RPhase::Ect:
            if (r_phase_ == RPhase::Quiet3 && r_phase_syms_ == 1500) diag_corr_ = corr;
            if (energy > kEnergyOn) train_reverb(rx_tones, 0.125f);
            if (r_phase_ == RPhase::Reverb2) { r_rx_phase_ = RPhase::Reverb2; rx_state_ = InitState::Reverb2; r_rx_syms_ = 0; }
            else if (r_phase_ == RPhase::Reverb3) { r_rx_phase_ = RPhase::Reverb3; rx_state_ = InitState::Reverb3; r_rx_syms_ = 0; }
            break;

        case RPhase::Reverb2:
        case RPhase::Reverb3:
            // C-REVERB3 starts after the 512-symbol C-PILOT3 silence gap during which
            // 160-203 kHz carrier phase can rotate ~180 deg from crystal ppm offset.
            // Re-lock FEQ on 64 symbols of actual C-REVERB3 energy before arming C-SEGUE1
            // detection — even if r_phase_ has already advanced to RPhase::Reverb3 — so
            // stale FEQ can never false-trigger Segue1 on the start of C-REVERB3.
            if (r_rx_syms_ < 64u) {
                if (energy > kEnergyOn) {
                    const float a = (r_rx_syms_ == 0u) ? 1.0f : (r_rx_syms_ < 8u ? 0.25f : 0.125f);
                    train_reverb(rx_tones, a);
                    ++r_rx_syms_;
                }
            } else if (energy > kEnergyOn && corr < -0.45f) {
                r_rx_phase_ = RPhase::Segue1;
                rx_state_ = InitState::Segue1;
                r_rx_syms_ = 1;
            } else if (energy > kEnergyOff) {
                train_reverb(rx_tones, 0.125f);
            }
            if (r_rx_phase_ == RPhase::Reverb2 && r_phase_ == RPhase::Reverb3) {
                r_rx_phase_ = RPhase::Reverb3;
                rx_state_ = InitState::Reverb3;
            }
            break;

        case RPhase::Segue1:
            if (r_rx_syms_ < 6u && !(energy > kEnergyOn && corr < -0.35f)) {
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
                    r_rates_preamble_locked_ = false;
                    r_preamble_last_bit_ = -1;
                    r_preamble_run_ = 0;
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
                r_rates_preamble_locked_ = false;
                r_preamble_last_bit_ = -1;
                r_preamble_run_ = 0;
            }
            break;

        case RPhase::MsgRates1: {
            if (cfg_.rx_414k) {
                // C-RATES1 starts with 32 alternating sync symbols (0x55). The
                // no-CP -> CP block transition can place the nominal symbol
                // counter a symbol early or late depending on the arbitrary line
                // delay, so synchronize on the end of that alternating preamble
                // instead of trusting the nominal block count.
                if (!cp_locked_) break;
                if (!r_rates_preamble_locked_) {
                    if (r_preamble_run_ == 0) train_reverb(rx_tones, 1.0f, false);
                    uint8_t bit = demod_sync_bit(rx_tones);
                    if (r_preamble_run_ == 0) {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        r_preamble_run_ = 1;
                        break;
                    }
                    const float pre_alpha = (r_preamble_run_ < 8u)
                        ? (1.0f / static_cast<float>(r_preamble_run_ + 1u))
                        : 0.125f;
                    if (bit != static_cast<uint8_t>(r_preamble_last_bit_)) {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        if (r_preamble_run_ < 255u) ++r_preamble_run_;
                    } else if (r_preamble_run_ >= 8u) {
                        // Previous symbol is preamble bit 31 (0), current is data
                        // bit 32 (0). Resolve the global BPSK sign ambiguity if the
                        // first symbol we trained on was inverted.
                        if (bit != 0u) {
                            for (size_t k = rx_first_tone(); k <= rx_last_tone(); ++k) {
                                h_est_[k].re = -h_est_[k].re; h_est_[k].im = -h_est_[k].im;
                                feq_[k].re = -feq_[k].re; feq_[k].im = -feq_[k].im;
                                feq_showtime_[k].re = -feq_showtime_[k].re;
                                feq_showtime_[k].im = -feq_showtime_[k].im;
                            }
                            bit ^= 1u;
                        }
                        for (size_t i = 0; i < 32u; ++i)
                            init_rx_bits_[i] = static_cast<uint8_t>((0x55u >> (i & 7u)) & 1u);
                        init_rx_count_ = 32u;
                        init_rx_bits_[init_rx_count_++] = bit;
                        r_rates_preamble_locked_ = true;
                        msg_stage_ = 0;
                        if (energy > kEnergyOff) train_reverb(rx_tones, 0.125f, bit != 0);
                        break;
                    } else {
                        r_preamble_last_bit_ = static_cast<int8_t>(bit);
                        r_preamble_run_ = 1;
                    }
                    if (energy > kEnergyOff) train_reverb(rx_tones, pre_alpha, bit != 0);
                    break;
                }
                if (init_rx_count_ == 42)
                    diag_preamble_ok_ = static_cast<uint32_t>(std::fabs(corr) * 1000.0f);
                const uint8_t bit = demod_sync_bit(rx_tones);
                if (energy > kEnergyOff) train_reverb(rx_tones, 0.125f, bit != 0);
                if (init_rx_count_ == 64u) {
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                } else if (init_rx_count_ == 192u && std::fabs(corr) > 0.45f) {
                    const bool first = (drift_per_symbol_ == 0.0f);
                    update_medley_drift(128u, !first);
                    if (first) {
                        float jump = drift_per_symbol_ * 192.0f;
                        if (jump > 1.5f) jump = 1.5f;
                        else if (jump < -1.5f) jump = -1.5f;
                        timing_error_ += jump;
                    }
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                } else if ((init_rx_count_ == 448u || init_rx_count_ == 704u) && std::fabs(corr) > 0.45f) {
                    update_medley_drift(256u, true);
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                }
                if (init_rx_count_ < kMaxMsgBits)
                    init_rx_bits_[init_rx_count_++] = bit;
            } else {
                if (init_rx_count_ == 42)
                    diag_preamble_ok_ = static_cast<uint32_t>(std::fabs(corr) * 1000.0f);
                if (init_rx_count_ < kMaxMsgBits)
                    init_rx_bits_[init_rx_count_++] = demod_sync_bit(rx_tones);
            }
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
            if (cfg_.rx_414k) {
                if (medley_rx_index_ == 64) {
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                    medley_drift_ref_valid_ = true;
                    medley_drift_next_ = 192;
                } else if (medley_drift_ref_valid_ && medley_rx_index_ >= medley_drift_next_) {
                    const uint32_t span = (medley_drift_next_ == 192) ? 128u : 512u;
                    const bool first = (drift_per_symbol_ == 0.0f);
                    update_medley_drift(span, !first);
                    std::copy_n(h_est_, kDsNumTones, timing_ref_);
                    medley_drift_next_ = medley_rx_index_ + 512u;
                }
            }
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
                auto decode_opt_nib = [](uint8_t nib) -> int {
                    if (nib == 1u) return 0;
                    if (nib == 2u) return 1;
                    if (nib == 4u) return 2;
                    if (nib == 8u) return 3;
                    return -1;
                };
                int ds_opt = decode_opt_nib(static_cast<uint8_t>((c_rates2_byte_ >> 4) & 0x0Fu));
                int us_opt = decode_opt_nib(static_cast<uint8_t>(c_rates2_byte_ & 0x0Fu));
                if (ds_opt >= 0) sel_ds_opt_ = static_cast<uint8_t>(ds_opt);
                if (us_opt >= 0) sel_us_opt_ = static_cast<uint8_t>(us_opt);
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
    if (!skip_cached_tones) ram_zero_tones(tx_tones, kUsNumTones);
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
                    ram_zero_tones(tx_tones, kUsNumTones);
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
            if (!(skip_cached_tones && r_phase_syms_ > 0 && cfg_.medley_cache && cfg_.medley_capacity >= 63u * kUsFftN)) {
                if (skip_cached_tones) ram_zero_tones(tx_tones, kUsNumTones);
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
                const size_t first_ds = narrow ? kRx414DsFirstTone : kDsFirstTone;
                const size_t last_ds = narrow ? kRx414DsLastTone : kDsLastTone;
                size_t supported = 0;
                for (size_t k = first_ds; k <= last_ds; ++k) {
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
                allocate_bits(snr_db_tone_, first_ds, last_ds,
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
                const size_t first_ds = narrow ? kRx414DsFirstTone : kDsFirstTone;
                const size_t last_ds = narrow ? kRx414DsLastTone : kDsLastTone;
                size_t supported = 0;
                for (size_t k = first_ds; k <= last_ds; ++k) {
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
                // Build R-B&G (510 bytes) + R-CRC5 (2 bytes) directly into r_tx_msg_ (zero extra copy).
                build_bg_downstream(r_tx_msg_);
                uint8_t c2[2];
                pack_crc16_bytes(crc16_g992_init(r_tx_msg_, 510), c2);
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
    if (g994_demod_.process_block(rx_samples, rx_count, result)) {
        g994_session_.step_baud(result, handshake_silent_, flip);
        if (g994_state_has_peer(g994_session_.state(), cfg_.is_atu_c) ||
            g994_session_.rx_valid_frames() > 0 ||
            g994_session_.rx_galf_count() > 2) {
            g994_heard_peer_ = true;
        }
    }
    size_t written = g994_mod_.synthesize_block(handshake_silent_, flip, out_tx_q15, max_tx);

    if (g994_session_.is_complete()) {
        bool was_atu_c = cfg_.is_atu_c;
        // Rebuild the active narrow/full profile now that peer_is_spldsl() is known.
        build_reverb_patterns();
    // Ensure the periodic MEDLEY and QPSK control caches match the negotiated band profile.
    // Full-band is already precomputed at init() so commercial router handoff has 0 ms stall.
    precompute_medley_cache();
    precompute_qpsk_ds_cache();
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
    const size_t n = std::min(count, static_cast<size_t>(kRx414SymLen + 8));
    ram_copy_i16(last_tx_414_, tx_414, n);
    last_tx_414_len_ = n;
    external_echo_ref_ = true;
}

size_t SPLDSL_RAM_FUNC(G992Modem::step_dmt_symbol)(const int16_t* rx_samples, size_t rx_count,
                                  int16_t* out_tx_q15, size_t max_tx) {
    if (!out_tx_q15) return 0;
    if (state_ == InitState::Offline || state_ == InitState::G994_Handshake) {
        const size_t out_len = tx_symbol_samples();
        if (max_tx < out_len) return 0;
        ram_zero_i16(out_tx_q15, out_len);
        return out_len;
    }
    ++rx_syms_;
    ComplexF rx_tones[kDsNumTones];
    uint64_t p0 = prof_now_us_ ? prof_now_us_() : 0;
    uint64_t p_an_acc = 0;
    auto run_rx_symbol = [&](const int16_t* samples, size_t count) {
        rx_414_skip_symbol_ = false;
        rx_414_extra_symbol_ = false;
        uint64_t a0 = prof_now_us_ ? prof_now_us_() : 0;
        analyze_rx(samples, count, rx_tones);
        if (prof_now_us_) p_an_acc += (prof_now_us_() - a0);
        if (rx_414_skip_symbol_) return;
        if (cfg_.is_atu_c) process_atu_c_rx(rx_tones);
        else process_atu_r_rx(rx_tones);
        if (rx_414_extra_symbol_) {
            // Peer clock is faster than ours and rx_sym_offset_ stepped below 0:
            // advance by one full symbol in raw_hist_ and decode the next symbol too.
            rx_sym_offset_ += static_cast<int32_t>(kRx414SymLen);
            diag_cp_offset = static_cast<uint32_t>(rx_sym_offset_);
            ram_zero_tones(rx_tones, kRx414NumTones);
            process_rx_414_cp_window(rx_tones);
            if (cfg_.is_atu_c) process_atu_c_rx(rx_tones);
            else process_atu_r_rx(rx_tones);
        }
    };
    const size_t rx_need = rx_symbol_samples();
    if (cfg_.rx_414k && rx_cp_ && !cp_locked_ && cp_acquire_syms_ == 0 &&
        rx_count == rx_need && rx_414_fifo_len_ > 0 && rx_414_fifo_len_ < rx_need) {
        // Once both TX and RX use CP and CP search has not started yet, drop the
        // sub-symbol residue from the transient no-CP/CP mismatch so MEDLEY and
        // Showtime stay on the zero-copy fast path.
        rx_414_fifo_len_ = 0;
    }
    const bool direct_drift_sample = (cfg_.rx_414k && rx_cp_ && cp_locked_ &&
                                      rx_414_fifo_len_ == 0 && rx_count == rx_need + 1u);
    if (cfg_.rx_414k && !direct_drift_sample && (rx_count != rx_need || rx_414_fifo_len_ > 0)) {
        // Decouple fixed-duration HAL RX blocks (96 or 102 samples) from asynchronous
        // rx_cp_ transitions so TX and RX can switch CP independently with zero slips.
        const size_t space = sizeof(rx_414_fifo_) / sizeof(rx_414_fifo_[0]) - rx_414_fifo_len_;
        const size_t take = std::min(rx_count, space);
        if (take > 0) {
            ram_copy_i16(rx_414_fifo_ + rx_414_fifo_len_, rx_samples, take);
            if (last_tx_414_len_ >= take) {
                ram_copy_i16(echo_414_fifo_ + rx_414_fifo_len_, last_tx_414_, take);
            } else {
                ram_zero_i16(echo_414_fifo_ + rx_414_fifo_len_, take);
            }
            rx_414_fifo_len_ += take;
        }
        int16_t saved_echo[kRx414SymLen + 8];
        const size_t saved_echo_len = external_echo_ref_ ? 0u : last_tx_414_len_;
        if (saved_echo_len > 0) ram_copy_i16(saved_echo, last_tx_414_, saved_echo_len);
        while (rx_414_fifo_len_ >= rx_symbol_samples()) {
            const size_t need = rx_symbol_samples();
            ram_copy_i16(last_tx_414_, echo_414_fifo_, need);
            last_tx_414_len_ = need;
            run_rx_symbol(rx_414_fifo_, need);
            // Guard before unsigned subtraction: run_rx_symbol() may call retrain()->reset(),
            // which zeroes rx_414_fifo_len_ (previously caused 4 GB unsigned-underflow overwrite!).
            if (state_ == InitState::G994_Handshake || state_ == InitState::Offline ||
                rx_414_fifo_len_ < need) break;
            const size_t rem = rx_414_fifo_len_ - need;
            if (rem > 0) {
                ram_move_i16(rx_414_fifo_, rx_414_fifo_ + need, rem);
                ram_move_i16(echo_414_fifo_, echo_414_fifo_ + need, rem);
            }
            rx_414_fifo_len_ = rem;
        }
        if (saved_echo_len > 0) {
            ram_copy_i16(last_tx_414_, saved_echo, saved_echo_len);
            last_tx_414_len_ = saved_echo_len;
        }
    } else {
        run_rx_symbol(rx_samples, rx_count);
    }
    uint64_t p1 = prof_now_us_ ? prof_now_us_() : 0;
    uint64_t p2 = p1;

    const InitState prev_tx_state = tx_state_;
    const uint32_t prev_medley_idx = cfg_.is_atu_c ? tx_syms_ : r_phase_syms_;
    tx_sync_sign_ = 0;
    tx_qpsk_byte_active_ = false;
    const bool use_tx_cache = !uses_echo_canceller() || external_echo_ref_;
    size_t out_len = 0;
    uint64_t p3 = p2;
    if (use_tx_cache && cfg_.is_atu_c &&
        tx_state_ == InitState::Showtime && sf_sym_tx_ < kSuperframeDataSyms) {
        out_len = tx_symbol_samples();
        if (max_tx < out_len) return 0;
        encode_showtime_symbol_ds_fast(out_tx_q15);
        p3 = prof_now_us_ ? prof_now_us_() : 0;
    } else {
    ComplexF tx_tones[kDsNumTones];
    if (cfg_.is_atu_c) step_atu_c_tx(tx_tones);
    else step_atu_r_tx(tx_tones);
    p3 = prof_now_us_ ? prof_now_us_() : 0;
    out_len = tx_symbol_samples();
    if (max_tx < out_len) return 0;
    const size_t n_fft = cfg_.is_atu_c ? kDsFftN : (cfg_.tx_552k ? kUs552FftN : kUsFftN);
    const size_t n_cp = cfg_.is_atu_c ? kDsCp : (cfg_.tx_552k ? kUs552Cp : kUsCp);
    if (use_tx_cache && (tx_state_ == InitState::Quiet2 ||
                         tx_state_ == InitState::Quiet3A ||
                         tx_state_ == InitState::Quiet5)) {
        ram_zero_i16(out_tx_q15, out_len);
    } else if (use_tx_cache && tx_qpsk_byte_active_ && qpsk_cache_valid_ && cfg_.is_atu_c) {
        const int16_t* lo = qpsk_lo_cache_[tx_qpsk_byte_val_ & 0x0Fu];
        const int16_t* hi = qpsk_hi_cache_[tx_qpsk_byte_val_ >> 4];
        int16_t* body = tx_cp_ ? (out_tx_q15 + kDsCp) : out_tx_q15;
        for (size_t i = 0; i < kDsFftN; ++i) {
            int32_t v = static_cast<int32_t>(lo[i]) + static_cast<int32_t>(hi[i]);
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            body[i] = static_cast<int16_t>(v);
        }
        if (tx_cp_) ram_copy_i16(out_tx_q15, body + (kDsFftN - kDsCp), kDsCp);
    } else if (use_tx_cache && tx_sync_sign_ == 2 && out_len <= kDsSymLen) {
        if (!showtime_sync_cache_valid_) {
            synthesize_dmt_tx(tx_tones, showtime_sync_cache_);
            showtime_sync_cache_valid_ = true;
        }
        ram_copy_i16(out_tx_q15, showtime_sync_cache_, out_len);
    } else if (use_tx_cache && tx_sync_sign_ != 0) {
        const bool inv = (tx_sync_sign_ < 0);
        const size_t c_idx = (tx_cp_ ? 2u : 0u) | (inv ? 1u : 0u);
        if (!reverb_cache_valid_[c_idx] && out_len <= kDsSymLen) {
            ComplexF ref_t[kDsNumTones];
            ram_zero_tones(ref_t, cfg_.is_atu_c ? kDsNumTones : kUsNumTones);
            if (cfg_.is_atu_c) g992_ds_sync_symbol(ref_t, inv, true, tx_first_tone(), tx_last_tone());
            else g992_us_sync_symbol(ref_t, inv, true, tx_first_tone(), tx_last_tone());
            synthesize_dmt_tx(ref_t, reverb_cache_[c_idx]);
            reverb_cache_valid_[c_idx] = true;
        }
        if (reverb_cache_valid_[c_idx]) {
            ram_copy_i16(out_tx_q15, reverb_cache_[c_idx], out_len);
        } else {
            synthesize_dmt_tx(tx_tones, out_tx_q15);
        }
    } else if (use_tx_cache && tx_state_ == InitState::Medley &&
        prev_tx_state == InitState::Medley && (cfg_.medley_cache || cfg_.medley_cache_i8) &&
        cfg_.medley_capacity >= (cfg_.is_atu_c ? 511u : 63u) * n_fft) {
        const uint32_t period = cfg_.is_atu_c ? 511u : 63u;
        if (cfg_.medley_cache) {
            const int16_t* body = cfg_.medley_cache + static_cast<size_t>(prev_medley_idx % period) * n_fft;
            if (tx_cp_) {
                ram_copy_i16(out_tx_q15, body + (n_fft - n_cp), n_cp);
                ram_copy_i16(out_tx_q15 + n_cp, body, n_fft);
            } else {
                ram_copy_i16(out_tx_q15, body, n_fft);
            }
        } else {
            const int8_t* body = cfg_.medley_cache_i8 + static_cast<size_t>(prev_medley_idx % period) * n_fft;
            if (tx_cp_) {
                for (size_t i = 0; i < n_cp; ++i)
                    out_tx_q15[i] = static_cast<int16_t>(static_cast<int32_t>(body[n_fft - n_cp + i]) << 8);
                for (size_t i = 0; i < n_fft; ++i)
                    out_tx_q15[n_cp + i] = static_cast<int16_t>(static_cast<int32_t>(body[i]) << 8);
            } else {
                for (size_t i = 0; i < n_fft; ++i)
                    out_tx_q15[i] = static_cast<int16_t>(static_cast<int32_t>(body[i]) << 8);
            }
        }
    } else {
        uint8_t cache_kind = 0;
        if (use_tx_cache && tx_state_ == prev_tx_state) {
            switch (tx_state_) {
                case InitState::Pilot1:
                case InitState::Pilot1A:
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
                ram_copy_i16(out_tx_q15, tx_cache_, out_len);
            }
        } else {
            synthesize_dmt_tx(tx_tones, out_tx_q15);
            if (cache_kind != 0 && out_len <= kDsSymLen) {
                ram_copy_i16(tx_cache_, out_tx_q15, out_len);
                tx_cache_kind_ = cache_kind;
                tx_cache_cp_ = tx_cp_;
            }
        }
    }
    }
    uint64_t p4 = prof_now_us_ ? prof_now_us_() : 0;
    if (prof_now_us_) {
        prof_us_[0] = static_cast<uint32_t>(p_an_acc);
        prof_us_[1] = static_cast<uint32_t>((p1 - p0) > p_an_acc ? (p1 - p0 - p_an_acc) : 0);
        prof_us_[2] = static_cast<uint32_t>(p3 - p2);
        prof_us_[3] = static_cast<uint32_t>(p4 - p3);
    }

    if (state_ != InitState::Showtime) {
        ++init_total_syms_;
        if ((cfg_.is_atu_c && c_phase_ == CPhase::WaitReverb1 && rx_syms_ > 40000u) ||
            (cfg_.is_atu_c && (c_phase_ == CPhase::Reverb2 || c_phase_ == CPhase::WaitSegue1) &&
             c_sync_timer_ > 24000u) ||
            (!cfg_.is_atu_c && r_phase_ == RPhase::WaitPilot && rx_syms_ > 40000u) ||
            init_total_syms_ > 80000u) {
            retrain_with_reason(DropReason::InitTimeout);
        }
    }
    if (tx_state_ == InitState::Showtime && rx_state_ == InitState::Showtime &&
        (!tx_params_ready_ || !rx_params_ready_ ||
         bits_per_sym_tx_ == 0 || bits_per_sym_rx_ == 0 ||
         bytes_per_sym_tx_ != static_cast<uint8_t>(k_tx_ + r_tx_) ||
         bytes_per_sym_rx_ != static_cast<uint8_t>(k_rx_ + r_rx_))) {
        retrain_with_reason(DropReason::BadParams);
    }
    update_overall_state();
    return out_len;
}

void SPLDSL_RAM_FUNC(G992Modem::handle_rx_atm_cell)(const uint8_t cell[kAtmCellBytes]) {
    if (atm_is_idle_cell(cell)) return;
    last_data_activity_us_ = prof_now_us_ ? prof_now_us_() : now_us_;

    uint8_t vpi = 0, pti = 0;
    uint16_t vci = 0;
    atm_parse_header(cell, vpi, vci, pti);
    if (raw_atm_rx_cb_ && (!narrow_profile() || vpi != kUserVpi || vci != kUserVci)) {
        raw_atm_rx_cb_(cell, raw_atm_user_);
        return;
    }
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

bool SPLDSL_RAM_FUNC(G992Modem::enqueue_user_cell)(const uint8_t payload[kAtmPayloadBytes]) {
    size_t next = (user_tx_head_ + 1) % kUserCellQueueDepth;
    if (next == user_tx_tail_) return false;
    std::memcpy(user_tx_q_[user_tx_head_], payload, kAtmPayloadBytes);
    user_tx_head_ = next;
    ++user_tx_count_;
    last_data_activity_us_ = prof_now_us_ ? prof_now_us_() : now_us_;
    return true;
}

size_t G992Modem::pending_user_cells() const {
    return user_tx_count_;
}

bool SPLDSL_RAM_FUNC(G992Modem::take_user_cell)(uint8_t out_payload[kAtmPayloadBytes]) {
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

void SPLDSL_RAM_FUNC(G992Modem::tick)(uint64_t now_us) {
    now_us_ = now_us;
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
    G992Telemetry t;
    ram_zero_u8(reinterpret_cast<uint8_t*>(&t), sizeof(t));
    t.init_state = state_;
    t.g994_state = g994_session_.state();
    t.is_atu_c = cfg_.is_atu_c;
    t.narrow_profile = narrow_profile();
    t.rx_sync_fails = rx_sync_fail_;
    t.last_drop_reason = last_drop_reason_;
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
        t.k_tx = k_tx_;
        t.r_tx = r_tx_;
        t.k_rx = k_rx_;
        t.r_rx = r_rx_;
        t.bits_per_sym_tx = bits_per_sym_tx_;
        t.bits_per_sym_rx = bits_per_sym_rx_;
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
    t.peer_att_db = r_msg_ra_att_;
    t.peer_margin_db = r_msg_ra_margin_;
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

G992Modem::RxBand SPLDSL_RAM_FUNC(G992Modem::rx_band)() const {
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

float SPLDSL_RAM_FUNC(G992Modem::clock_drift_ppm)() const {
    const float sym_len = static_cast<float>(rx_cp_ ? (cfg_.rx_414k ? kRx414SymLen : kUsSymLen) : 96);
    if (sym_len <= 0.0f) return 0.0f;
    const float ppm = (drift_per_symbol_ / sym_len) * 1.0e6f;
    return std::fabs(ppm) <= 500.0f ? ppm : 0.0f;
}

StatsSnapshot SPLDSL_RAM_FUNC(G992Modem::to_stats_snapshot)() const {
    return to_stats_snapshot(telemetry());
}

StatsSnapshot SPLDSL_RAM_FUNC(G992Modem::to_stats_snapshot)(const G992Telemetry& t) const {
    StatsSnapshot s;
    ram_zero_u8(reinterpret_cast<uint8_t*>(&s), sizeof(s));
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
    ram_copy_u8(reinterpret_cast<uint8_t*>(s.scope), reinterpret_cast<const uint8_t*>(last_scope_), sizeof(s.scope));
    ram_copy_u8(s.spectrum, last_spectrum_, sizeof(s.spectrum));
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

#include "spldsl/phy_dmt.hpp"
#include "spldsl/fec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

namespace spldsl {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kInvSqrt2 = 0.7071067811865475f;
constexpr float kInvSqrt10 = 0.31622776601683794f;
constexpr float kInvSqrt42 = 0.1543033499620919f;
constexpr int16_t kQ15ToneAmp = 20000; // Max 64-QAM corner |v|=30550 < 32767 -> zero Q15 IFFT butterfly overflow!
constexpr int16_t kQ15RobustAmp = 28000; // +3 dB boost for low-tone-count BPSK headers & Dialing/Training (still < 0.9x RMS!)
constexpr int32_t kIfftGainNum = 9;    // Gain = 4.5x after 6-stage >>1 IFFT (+2.2 dB TX level)
constexpr int32_t kIfftGainDen = 2;

inline int16_t clamp_q15(int32_t v) {
#if SPLDSL_HAS_ARM_SAT
    int32_t r;
    asm("ssat %0, #16, %1" : "=r"(r) : "r"(v));
    return static_cast<int16_t>(r);
#else
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return static_cast<int16_t>(v);
#endif
}

inline int32_t fast_lround(float v) {
#if SPLDSL_USE_FPU_DSP
    return static_cast<int32_t>(std::lround(v));
#else
    return (v >= 0.0f) ? static_cast<int32_t>(v + 0.5f) : static_cast<int32_t>(v - 0.5f);
#endif
}

// Fast IEEE-754 log10*10 (dB) approximation: < 0.03 dB error, ~50x faster than soft-float log10f on RP2040!
inline float fast_10log10(float x) {
    if (x <= 1e-6f) return -60.0f;
    uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    float exp = static_cast<float>(static_cast<int32_t>(bits >> 23) - 127);
    bits = (bits & 0x007FFFFFu) | 0x3F800000u;
    float m;
    std::memcpy(&m, &bits, sizeof(m));
    float log2x = exp + (-0.34484843f * m + 2.02466578f) * m - 1.67487759f;
    return 3.01029996f * log2x;
}

inline uint8_t prbs_bit(uint32_t& state) {
    // 15-bit maximal-length LFSR (x^15 + x^14 + 1, period 32767) — whitens OFDM symbols to prevent PAPR clipping
    // on periodic/all-zero payloads (e.g. silence, repeated bytes).
    uint32_t bit = ((state >> 14) ^ (state >> 13)) & 1u;
    state = ((state << 1) | bit) & 0x7FFFu;
    return static_cast<uint8_t>(bit);
}

inline int8_t clamp_llr_i32(int32_t v) {
#if SPLDSL_HAS_ARM_SAT
    int32_t r;
    asm("ssat %0, #8, %1" : "=r"(r) : "r"(v));
    if (r == -128) r = -127;
    return static_cast<int8_t>(r);
#else
    if (v >= 127) return 127;
    if (v <= -127) return -127;
    return static_cast<int8_t>(v);
#endif
}

// Fast integer atan2 returning angle in Q15 [-32768..+32767] where 32768 == pi (< 0.2 deg max error).
inline int32_t atan2_q15(int32_t y, int32_t x) {
    if (x == 0 && y == 0) return 0;
    int32_t ax = (x < 0) ? -x : x;
    int32_t ay = (y < 0) ? -y : y;
    auto octant = [](int32_t num, int32_t den) -> int32_t {
        int32_t r = (num << 14) / den; // Q14 in [0..16384]
        return (r >> 1) + ((((2848 * r) >> 14) * (16384 - r)) >> 14);
    };
    int32_t ang = (ax >= ay) ? octant(ay, ax) : (16384 - octant(ax, ay));
    if (x < 0) ang = 32768 - ang;
    if (y < 0) ang = -ang;
    return ang;
}

// 65-entry quarter-wave sine LUT in Q14 [0..16384] for [0 .. pi/2], stored in SRAM.
static constexpr int16_t SPLDSL_RAM_DATA("sin_lut") kSinQ14[65] = {
        0,   402,   804,  1205,  1606,  2006,  2404,  2801,
     3196,  3590,  3981,  4370,  4756,  5139,  5520,  5897,
     6270,  6639,  7005,  7366,  7723,  8076,  8423,  8765,
     9102,  9434,  9760, 10080, 10394, 10702, 11003, 11297,
    11585, 11866, 12140, 12406, 12665, 12916, 13160, 13395,
    13623, 13842, 14053, 14256, 14449, 14635, 14811, 14978,
    15137, 15286, 15426, 15557, 15679, 15791, 15893, 15986,
    16069, 16143, 16207, 16261, 16305, 16340, 16364, 16379,
    16384,
};

inline int32_t sin_q14_from_u16(uint16_t u) {
    uint32_t quad = u >> 14;
    uint32_t off = u & 0x3FFFu;
    if (quad & 1u) off = 16384u - off;
    uint32_t idx = off >> 8;
    uint32_t frac = off & 0xFFu;
    int32_t v = (idx >= 64u)
                    ? 16384
                    : (kSinQ14[idx] + (((kSinQ14[idx + 1] - kSinQ14[idx]) * static_cast<int32_t>(frac)) >> 8));
    return (quad >= 2u) ? -v : v;
}

inline void cos_sin_q14(int32_t ang_q15, int32_t& c_q14, int32_t& s_q14) {
    uint16_t u = static_cast<uint16_t>(ang_q15 & 0xFFFF);
    s_q14 = sin_q14_from_u16(u);
    c_q14 = sin_q14_from_u16(static_cast<uint16_t>((u + 16384u) & 0xFFFFu));
}

static void SPLDSL_RAM_FUNC(fft64_q15_impl)(ComplexQ15 buf[kDmtN], bool inverse, const ComplexQ15 tw[kDmtN / 2]) {
    // 1. Bit-reversal permutation (6 bits for N=64) via compact SRAM LUT.
    static constexpr uint8_t SPLDSL_RAM_DATA("fft_bitrev") kBitRev[64] = {
         0, 32, 16, 48,  8, 40, 24, 56,  4, 36, 20, 52, 12, 44, 28, 60,
         2, 34, 18, 50, 10, 42, 26, 58,  6, 38, 22, 54, 14, 46, 30, 62,
         1, 33, 17, 49,  9, 41, 25, 57,  5, 37, 21, 53, 13, 45, 29, 61,
         3, 35, 19, 51, 11, 43, 27, 59,  7, 39, 23, 55, 15, 47, 31, 63,
    };
    for (size_t i = 0; i < kDmtN; ++i) {
        size_t j = kBitRev[i];
        if (i < j) {
            std::swap(buf[i], buf[j]);
        }
    }

    // Stage 1 (half = 1, W = 1): multiply-free.
    for (size_t base = 0; base < kDmtN; base += 2) {
        const int32_t ur = buf[base].re;
        const int32_t ui = buf[base].im;
        const int32_t vr = buf[base + 1].re;
        const int32_t vi = buf[base + 1].im;
        buf[base].re     = clamp_q15((ur + vr + 1) >> 1);
        buf[base].im     = clamp_q15((ui + vi + 1) >> 1);
        buf[base + 1].re = clamp_q15((ur - vr + 1) >> 1);
        buf[base + 1].im = clamp_q15((ui - vi + 1) >> 1);
    }

    // Stage 2 (half = 2, W = 1 and W = +/-j): multiply-free.
    for (size_t base = 0; base < kDmtN; base += 4) {
        // k = 0: W = (1, 0)
        {
            const int32_t ur = buf[base].re;
            const int32_t ui = buf[base].im;
            const int32_t vr = buf[base + 2].re;
            const int32_t vi = buf[base + 2].im;
            buf[base].re     = clamp_q15((ur + vr + 1) >> 1);
            buf[base].im     = clamp_q15((ui + vi + 1) >> 1);
            buf[base + 2].re = clamp_q15((ur - vr + 1) >> 1);
            buf[base + 2].im = clamp_q15((ui - vi + 1) >> 1);
        }
        // k = 1: W = (0, -1) for forward, (0, +1) for inverse
        {
            const int32_t ur = buf[base + 1].re;
            const int32_t ui = buf[base + 1].im;
            const int32_t vr = inverse ? -static_cast<int32_t>(buf[base + 3].im)
                                       :  static_cast<int32_t>(buf[base + 3].im);
            const int32_t vi = inverse ?  static_cast<int32_t>(buf[base + 3].re)
                                       : -static_cast<int32_t>(buf[base + 3].re);
            buf[base + 1].re = clamp_q15((ur + vr + 1) >> 1);
            buf[base + 1].im = clamp_q15((ui + vi + 1) >> 1);
            buf[base + 3].re = clamp_q15((ur - vr + 1) >> 1);
            buf[base + 3].im = clamp_q15((ui - vi + 1) >> 1);
        }
    }

    // Stages 3..6 (half = 4, 8, 16, 32) with >>1 per-stage scaling and shift-based twiddle stride.
    size_t tw_stride = kDmtN / 8;
    for (size_t half = 4; half < kDmtN; half <<= 1, tw_stride >>= 1) {
        const size_t step = half << 1;
        for (size_t base = 0; base < kDmtN; base += step) {
            for (size_t k = 0; k < half; ++k) {
                const ComplexQ15& w = tw[k * tw_stride];
                const int32_t wr = w.re;
                const int32_t wi = inverse ? -static_cast<int32_t>(w.im) : static_cast<int32_t>(w.im);

                const ComplexQ15& u = buf[base + k];
                const ComplexQ15& v = buf[base + k + half];

                const int32_t vr = (static_cast<int32_t>(v.re) * wr - static_cast<int32_t>(v.im) * wi + 16384) >> 15;
                const int32_t vi = (static_cast<int32_t>(v.re) * wi + static_cast<int32_t>(v.im) * wr + 16384) >> 15;

                const int32_t ur = u.re;
                const int32_t ui = u.im;

                buf[base + k].re        = clamp_q15((ur + vr + 1) >> 1);
                buf[base + k].im        = clamp_q15((ui + vi + 1) >> 1);
                buf[base + k + half].re = clamp_q15((ur - vr + 1) >> 1);
                buf[base + k + half].im = clamp_q15((ui - vi + 1) >> 1);
            }
        }
    }
}

#if SPLDSL_USE_FPU_DSP
struct ComplexF32 {
    float re = 0.0f;
    float im = 0.0f;
};
#endif

// 32-entry Q15 twiddle table: W_64^k = cos(2*pi*k/64) - j*sin(2*pi*k/64).
struct DmtTables {
    ComplexQ15 twiddle[kDmtN / 2];
#if SPLDSL_USE_FPU_DSP
    ComplexF32 twiddle_f[kDmtN / 2];
#endif
    ComplexQ15 sync_freq[kDmtNumTones];
    int16_t sync_time[kDmtN];
    float sync_time_f[kDmtN];
    size_t data_tones[kDmtDataTones];

    DmtTables() {
        for (size_t k = 0; k < kDmtN / 2; ++k) {
            float ang = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(kDmtN);
            float c = std::cos(ang);
            float s = -std::sin(ang);
            twiddle[k].re = clamp_q15(static_cast<int32_t>(std::lround(c * 32767.0f)));
            twiddle[k].im = clamp_q15(static_cast<int32_t>(std::lround(s * 32767.0f)));
#if SPLDSL_USE_FPU_DSP
            twiddle_f[k].re = c;
            twiddle_f[k].im = s;
#endif
        }

        size_t di = 0;
        for (size_t k = 0; k < kDmtNumTones; ++k) {
            if (PhyDmt::is_data_tone(k)) {
                data_tones[di++] = k;
            }
            if (k >= kDmtFirstTone && k <= kDmtLastTone) {
                // Newman quadratic phase for low-PAPR wideband channel sounding preamble.
                float idx = static_cast<float>(k - kDmtFirstTone);
                float phi = kPi * idx * (idx + 1.0f) / static_cast<float>(kDmtLastTone - kDmtFirstTone + 1);
                sync_freq[k].re = clamp_q15(static_cast<int32_t>(std::lround(std::cos(phi) * kQ15ToneAmp)));
                sync_freq[k].im = clamp_q15(static_cast<int32_t>(std::lround(std::sin(phi) * kQ15ToneAmp)));
            } else {
                sync_freq[k] = {0, 0};
            }
        }

        // Synthesize time-domain sync symbol S_sync[0..63].
        ComplexQ15 buf[kDmtN] = {};
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            buf[k] = sync_freq[k];
            buf[kDmtN - k] = {sync_freq[k].re, static_cast<int16_t>(-sync_freq[k].im)};
        }
        fft64_q15_impl(buf, true, twiddle);
        for (size_t n = 0; n < kDmtN; ++n) {
            int32_t s = (static_cast<int32_t>(buf[n].re) * kIfftGainNum) / kIfftGainDen;
            sync_time[n] = clamp_q15(s);
            sync_time_f[n] = static_cast<float>(sync_time[n]) / 32768.0f;
        }
    }
};

const DmtTables& tables() {
    static const DmtTables t;
    return t;
}

uint8_t crc3_header(uint16_t hdr11) {
    // 3-bit CRC (poly x^3 + x + 1 -> 0x03) over 11-bit header (10-bit (len-1) + 1-bit use_bitload).
    uint8_t crc = 0x07u;
    for (int i = 10; i >= 0; --i) {
        uint8_t bit = static_cast<uint8_t>((hdr11 >> i) & 1u);
        uint8_t top = (crc >> 2) & 1u;
        crc = static_cast<uint8_t>((crc << 1) & 0x07u);
        if (bit ^ top) crc ^= 0x03u;
    }
    return crc;
}

// Pure-integer SRAM-resident Schmidl-Cox + Matched-Filter sync scan (zero float ops on RP2040!).
// Uses O(1) exact sliding-window e_sum & p_sc so matched-filter correlation only runs on candidate offsets.
static bool SPLDSL_RAM_FUNC(find_dmt_sync_q12)(const int16_t* samples_q12, size_t max_d,
                                               const int16_t sync_q10[kDmtN], int64_t sync_energy,
                                               size_t& out_d_fine) {
    uint64_t best_score = 0;
    size_t d_fine = 0;

    int32_t e_sum = 0;
    int32_t p_sc = 0;
    for (size_t m = 0; m < kDmtN; ++m) {
        int32_t a = samples_q12[m];
        int32_t b = samples_q12[m + kDmtN];
        e_sum += a * a + b * b;
        p_sc += a * b;
    }

    for (size_t d = 0; d <= max_d; ++d) {
        if (d > 0) {
            int32_t a_out = samples_q12[d - 1];
            int32_t b_mid = samples_q12[d - 1 + kDmtN];
            int32_t b_in  = samples_q12[d - 1 + 2 * kDmtN];
            e_sum += b_in * b_in - a_out * a_out;
            p_sc  += b_mid * b_in - a_out * b_mid;
        }
        if (e_sum < 16384 || p_sc <= (e_sum >> 3)) continue;

        const int16_t* p1 = samples_q12 + d;
        const int16_t* p2 = p1 + kDmtN;
        int32_t corr = 0;
#if SPLDSL_HAS_ARM_DSP
        for (size_t m = 0; m < kDmtN; m += 2) {
            uint32_t v1, v2, vs, sum;
            std::memcpy(&v1, p1 + m, 4);
            std::memcpy(&v2, p2 + m, 4);
            std::memcpy(&vs, sync_q10 + m, 4);
            asm("sadd16 %0, %1, %2" : "=r"(sum) : "r"(v1), "r"(v2));
            asm("smlad %0, %1, %2, %0" : "+r"(corr) : "r"(sum), "r"(vs));
        }
#else
        for (size_t m = 0; m < kDmtN; ++m) {
            corr += (static_cast<int32_t>(p1[m]) + static_cast<int32_t>(p2[m])) * sync_q10[m];
        }
#endif

        // Pure integer equivalent of score^2 = (corr^2 / (2*e_sum*sync_e)) * ((2*p_sc / e_sum)^2).
        uint32_t ue_s = static_cast<uint32_t>(e_sum >> 8); // >= 64 since e_sum >= 16384
        uint32_t p_norm = static_cast<uint32_t>(p_sc << 3) / ue_s; // Q10 [0..1024], 32-bit div
        uint64_t c_abs = static_cast<uint64_t>(corr < 0 ? -corr : corr);
        uint64_t mf_num = (c_abs * c_abs) / static_cast<uint64_t>(static_cast<uint32_t>(e_sum));
        uint64_t score_i = (mf_num >> 8) * (static_cast<uint64_t>(p_norm) * p_norm);
        if (score_i > best_score) {
            best_score = score_i;
            d_fine = d;
        }
    }
    const uint64_t min_score = (((static_cast<uint64_t>(2 * sync_energy) * 4ULL) / 1000ULL) >> 8) * (1024ULL * 1024ULL);
    if (best_score < min_score) return false;
    out_d_fine = d_fine;
    return true;
}

inline int16_t pilot_sign_q15(size_t sym_idx) {
    // Alternating BPSK pilot polarity (+1, -1, +1, ...) reduces spectral spikes.
    return (sym_idx & 1u) ? static_cast<int16_t>(-kQ15ToneAmp) : kQ15ToneAmp;
}

#if SPLDSL_USE_FPU_DSP
// Hardware FPU 32-point complex radix-2 FFT/IFFT (unscaled) in SRAM for RP2350 Cortex-M33.
// Eliminates per-stage >>1 quantization loss and Q15 saturation overhead.
static void SPLDSL_RAM_FUNC(fft32_f32_impl)(ComplexF32 buf[kDmtN / 2], bool inverse,
                                            const ComplexF32 tw64[kDmtN / 2]) {
    constexpr size_t M = kDmtN / 2; // 32
    static constexpr uint8_t SPLDSL_RAM_DATA("fft32_bitrev_f") kBitRev32[M] = {
         0, 16,  8, 24,  4, 20, 12, 28,
         2, 18, 10, 26,  6, 22, 14, 30,
         1, 17,  9, 25,  5, 21, 13, 29,
         3, 19, 11, 27,  7, 23, 15, 31,
    };
    for (size_t i = 0; i < M; ++i) {
        size_t j = kBitRev32[i];
        if (i < j) std::swap(buf[i], buf[j]);
    }

    // Stage 1 (half = 1, W = 1): multiply-free.
    for (size_t base = 0; base < M; base += 2) {
        const float ur = buf[base].re,     ui = buf[base].im;
        const float vr = buf[base + 1].re, vi = buf[base + 1].im;
        buf[base].re     = ur + vr;
        buf[base].im     = ui + vi;
        buf[base + 1].re = ur - vr;
        buf[base + 1].im = ui - vi;
    }

    // Stage 2 (half = 2, W = 1 and +/-j): multiply-free.
    for (size_t base = 0; base < M; base += 4) {
        {
            const float ur = buf[base].re,     ui = buf[base].im;
            const float vr = buf[base + 2].re, vi = buf[base + 2].im;
            buf[base].re     = ur + vr;
            buf[base].im     = ui + vi;
            buf[base + 2].re = ur - vr;
            buf[base + 2].im = ui - vi;
        }
        {
            const float ur = buf[base + 1].re, ui = buf[base + 1].im;
            const float vr = inverse ? -buf[base + 3].im :  buf[base + 3].im;
            const float vi = inverse ?  buf[base + 3].re : -buf[base + 3].re;
            buf[base + 1].re = ur + vr;
            buf[base + 1].im = ui + vi;
            buf[base + 3].re = ur - vr;
            buf[base + 3].im = ui - vi;
        }
    }

    // Stages 3..5 (half = 4, 8, 16) using W_64^(k * tw_stride) with tw_stride = 8, 4, 2.
    size_t tw_stride = 8;
    for (size_t half = 4; half < M; half <<= 1, tw_stride >>= 1) {
        const size_t step = half << 1;
        for (size_t base = 0; base < M; base += step) {
            for (size_t k = 0; k < half; ++k) {
                const ComplexF32& w = tw64[k * tw_stride];
                const float wr = w.re;
                const float wi = inverse ? -w.im : w.im;

                const float ur = buf[base + k].re;
                const float ui = buf[base + k].im;
                const float bvr = buf[base + k + half].re;
                const float bvi = buf[base + k + half].im;

                const float vr = bvr * wr - bvi * wi;
                const float vi = bvr * wi + bvi * wr;

                buf[base + k].re        = ur + vr;
                buf[base + k].im        = ui + vi;
                buf[base + k + half].re = ur - vr;
                buf[base + k + half].im = ui - vi;
            }
        }
    }
}

// Hardware FPU 64-point real-input forward FFT via 32-point complex FFT (1/64 scaling).
static void SPLDSL_RAM_FUNC(rfft64_f32_ram)(const int16_t* src_q12,
                                            const ComplexF32 tw64[kDmtN / 2],
                                            ComplexF32 out_bins[kDmtNumTones]) {
    constexpr size_t M = kDmtN / 2; // 32
    ComplexF32 z[M];
    for (size_t m = 0; m < M; ++m) {
        z[m].re = static_cast<float>(src_q12[2 * m]);
        z[m].im = static_cast<float>(src_q12[2 * m + 1]);
    }
    fft32_f32_impl(z, false, tw64);

    constexpr float kScale = 0.5f / static_cast<float>(kDmtN); // 0.5 for even/odd split * 1/64
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const ComplexF32& zk = z[k];
        const ComplexF32& zck = z[M - k];
        const float er = (zk.re + zck.re) * kScale;
        const float ei = (zk.im - zck.im) * kScale;
        const float or_ = (zk.im + zck.im) * kScale;
        const float oi_ = (zck.re - zk.re) * kScale;

        const float wr = tw64[k].re;
        const float wi = tw64[k].im;
        const float wor = or_ * wr - oi_ * wi;
        const float woi = or_ * wi + oi_ * wr;

        out_bins[k].re = er + wor;
        out_bins[k].im = ei + woi;
    }
}

// Hardware FPU 64-point real-output OFDM symbol synthesis (exact wire compatibility with Q15 TX).
static void SPLDSL_RAM_FUNC(synthesize_symbol_f32_to_ptr)(const ComplexQ15 tones[kDmtNumTones],
                                                          int16_t* dst,
                                                          const ComplexF32 tw[kDmtN / 2]) {
    constexpr size_t M = kDmtN / 2; // 32
    ComplexF32 z[M];
    z[0] = {0.0f, 0.0f};
    for (size_t k = 1; k < M; ++k) {
        const float xr = static_cast<float>(tones[k].re);
        const float xi = static_cast<float>(tones[k].im);
        const float xcr = static_cast<float>(tones[M - k].re);
        const float xci = -static_cast<float>(tones[M - k].im);

        const float er = 0.5f * (xr + xcr);
        const float ei = 0.5f * (xi + xci);
        const float dr = 0.5f * (xr - xcr);
        const float di = 0.5f * (xi - xci);

        const float wr = tw[k].re;
        const float wi = -tw[k].im;
        const float or_ = dr * wr - di * wi;
        const float oi_ = dr * wi + di * wr;

        z[k].re = er - oi_;
        z[k].im = ei + or_;
    }
    fft32_f32_impl(z, true, tw);

    constexpr float kOutGain = static_cast<float>(kIfftGainNum) /
                               (static_cast<float>(kIfftGainDen) * static_cast<float>(M));
    int16_t* sym_dst = dst + kDmtCp;
    for (size_t m = 0; m < M; ++m) {
        sym_dst[2 * m]     = clamp_q15(fast_lround(z[m].re * kOutGain));
        sym_dst[2 * m + 1] = clamp_q15(fast_lround(z[m].im * kOutGain));
    }
    for (size_t n = 0; n < kDmtCp; ++n) {
        dst[n] = sym_dst[kDmtN - kDmtCp + n];
    }
}

static bool SPLDSL_RAM_FUNC(demod_symbol_f32_ram)(const int16_t* samples_q12, size_t count,
                                                  size_t d_sync, size_t sym_idx,
                                                  const ComplexF32 tw[kDmtN / 2],
                                                  const float eq_re[kDmtNumTones],
                                                  const float eq_im[kDmtNumTones],
                                                  bool use_pilot_b, float& filt_slope_rad,
                                                  float out_re[kDmtNumTones],
                                                  float out_im[kDmtNumTones],
                                                  float& out_pilot_slope_rad) {
    const size_t sym_off = d_sync + 2 * kDmtN + sym_idx * kDmtSymLen + kDmtCp;
    if (sym_off + kDmtN > count) return false;

    ComplexF32 y[kDmtNumTones];
    rfft64_f32_ram(samples_q12 + sym_off, tw, y);

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float yr = y[k].re;
        const float yi = y[k].im;
        const float er = eq_re[k];
        const float ei = eq_im[k];
        out_re[k] = std::clamp(yr * er - yi * ei, -8.0f, 8.0f);
        out_im[k] = std::clamp(yr * ei + yi * er, -8.0f, 8.0f);
    }

    // Fast in-SRAM baseband SCO pilot tracking: phi(k) = slope * k (avoids Flash libm calls).
    constexpr float kQ15ToRad = kPi / 32768.0f;
    constexpr float kRadToQ15 = 32768.0f / kPi;
    constexpr float kQ14ToF32 = 1.0f / 16384.0f;
    const bool neg_p = (sym_idx & 1u) != 0;
    const float pa_re = neg_p ? -out_re[kDmtPilotToneA] : out_re[kDmtPilotToneA];
    const float pa_im = neg_p ? -out_im[kDmtPilotToneA] : out_im[kDmtPilotToneA];
    const float theta_a = static_cast<float>(atan2_q15(
        static_cast<int32_t>(pa_im * 4096.0f),
        static_cast<int32_t>(pa_re * 4096.0f))) * kQ15ToRad;
    float slope_rad = theta_a * (1.0f / static_cast<float>(kDmtPilotToneA));
    if (use_pilot_b) {
        const float pb_re = neg_p ? -out_re[kDmtPilotToneB] : out_re[kDmtPilotToneB];
        const float pb_im = neg_p ? -out_im[kDmtPilotToneB] : out_im[kDmtPilotToneB];
        float theta_b = static_cast<float>(atan2_q15(
            static_cast<int32_t>(pb_im * 4096.0f),
            static_cast<int32_t>(pb_re * 4096.0f))) * kQ15ToRad;
        const float expected_b = 3.0f * theta_a;
        constexpr float kTwoPi = 2.0f * kPi;
        while (theta_b - expected_b > kPi) theta_b -= kTwoPi;
        while (theta_b - expected_b < -kPi) theta_b += kTwoPi;
        slope_rad = (theta_a + 3.0f * theta_b) * (1.0f / 80.0f);
    }

    constexpr float kMaxSlopeStep = 16.0f * kQ15ToRad;
    const float delta = (slope_rad - filt_slope_rad) * (90.0f / 256.0f);
    filt_slope_rad += std::clamp(delta, -kMaxSlopeStep, kMaxSlopeStep);
    out_pilot_slope_rad = filt_slope_rad;

    // In-SRAM phase rotation across tones 2..29.
    const int32_t slope_q15 = static_cast<int32_t>(filt_slope_rad * kRadToQ15);
    int32_t cp_q14, sp_q14, dc_q14, ds_q14;
    cos_sin_q14(slope_q15 * static_cast<int32_t>(kDmtFirstTone), cp_q14, sp_q14);
    cos_sin_q14(slope_q15, dc_q14, ds_q14);
    float cp = static_cast<float>(cp_q14) * kQ14ToF32;
    float sp = static_cast<float>(sp_q14) * kQ14ToF32;
    const float dc = static_cast<float>(dc_q14) * kQ14ToF32;
    const float ds = static_cast<float>(ds_q14) * kQ14ToF32;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float r = out_re[k];
        const float im = out_im[k];
        out_re[k] = r * cp + im * sp;
        out_im[k] = -r * sp + im * cp;
        const float ncp = cp * dc - sp * ds;
        const float nsp = cp * ds + sp * dc;
        cp = ncp;
        sp = nsp;
    }
    return true;
}

static bool SPLDSL_RAM_FUNC(demod_data_symbols_f32_ram)(const int16_t* samples_q12, size_t count,
                                                        size_t d_sync, size_t data_syms,
                                                        const ComplexF32 tw[kDmtN / 2],
                                                        const float eq_re[kDmtNumTones],
                                                        const float eq_im[kDmtNumTones],
                                                        bool use_pilot_b, float& filt_slope_rad,
                                                        const uint8_t active_bits[kDmtNumTones],
                                                        const size_t data_tones[kDmtDataTones],
                                                        const float tone_llr_scale[kDmtNumTones],
                                                        size_t total_coded_bits,
                                                        int8_t* llr_out, float& out_last_slope) {
    constexpr float kThresh16 = 2.0f * kInvSqrt10;
    constexpr float kT4_64    = 4.0f * kInvSqrt42;
    constexpr float kT2_64    = 2.0f * kInvSqrt42;

    float z_re[kDmtNumTones], z_im[kDmtNumTones];
    int8_t* dst = llr_out;
    for (size_t s = 0; s < data_syms; ++s) {
        float slope_s = 0.0f;
        if (!demod_symbol_f32_ram(samples_q12, count, d_sync, s + 2, tw,
                                  eq_re, eq_im, use_pilot_b, filt_slope_rad,
                                  z_re, z_im, slope_s)) {
            return false;
        }
        out_last_slope = slope_s;

        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = data_tones[i];
            uint8_t nb = active_bits[k];
            if (nb == 0) continue;

            const float sc = tone_llr_scale[k];
            const float xr = z_re[k];
            const float xi = z_im[k];

            if (nb == 1) {
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
            } else if (nb == 2) {
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
            } else if (nb == 4) {
                const float axr = std::fabs(xr);
                const float axi = std::fabs(xi);
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround((kThresh16 - axr) * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
                *dst++ = clamp_llr_i32(fast_lround((kThresh16 - axi) * sc));
            } else if (nb == 6) {
                const float axr = std::fabs(xr);
                const float axi = std::fabs(xi);
                const float dr = std::fabs(axr - kT4_64);
                const float di = std::fabs(axi - kT4_64);
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT4_64 - axr) * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT2_64 - dr) * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT4_64 - axi) * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT2_64 - di) * sc));
            }
        }
    }

    uint32_t scram = 0x7ACEu;
    for (size_t i = 0; i < total_coded_bits; ++i) {
        if (prbs_bit(scram)) {
            llr_out[i] = static_cast<int8_t>(-llr_out[i]);
        }
    }
    return true;
}
#else
// 32-point int32 radix-2 FFT/IFFT in SRAM (used for 2x faster real-valued 64-point DMT FFT/IFFT).
// Uses the even-indexed entries of the 64-point twiddle table: W_32^k = W_64^(2k).
// Shifts >>1 on stages 1..4 only (total scale = 1/16) with zero intermediate Q15 clamping.
struct ComplexI32 {
    int32_t re;
    int32_t im;
};

static void SPLDSL_RAM_FUNC(fft32_i32_impl)(ComplexI32 buf[kDmtN / 2], bool inverse,
                                            const ComplexQ15 tw64[kDmtN / 2]) {
    constexpr size_t M = kDmtN / 2; // 32
    static constexpr uint8_t SPLDSL_RAM_DATA("fft32_bitrev") kBitRev32[M] = {
         0, 16,  8, 24,  4, 20, 12, 28,
         2, 18, 10, 26,  6, 22, 14, 30,
         1, 17,  9, 25,  5, 21, 13, 29,
         3, 19, 11, 27,  7, 23, 15, 31,
    };
    for (size_t i = 0; i < M; ++i) {
        size_t j = kBitRev32[i];
        if (i < j) std::swap(buf[i], buf[j]);
    }

    // Stage 1 (half = 1, W = 1): multiply-free, >>1.
    for (size_t base = 0; base < M; base += 2) {
        const int32_t ur = buf[base].re,     ui = buf[base].im;
        const int32_t vr = buf[base + 1].re, vi = buf[base + 1].im;
        buf[base].re     = (ur + vr + 1) >> 1;
        buf[base].im     = (ui + vi + 1) >> 1;
        buf[base + 1].re = (ur - vr + 1) >> 1;
        buf[base + 1].im = (ui - vi + 1) >> 1;
    }

    // Stage 2 (half = 2, W = 1 and +/-j): multiply-free, >>1.
    for (size_t base = 0; base < M; base += 4) {
        {
            const int32_t ur = buf[base].re,     ui = buf[base].im;
            const int32_t vr = buf[base + 2].re, vi = buf[base + 2].im;
            buf[base].re     = (ur + vr + 1) >> 1;
            buf[base].im     = (ui + vi + 1) >> 1;
            buf[base + 2].re = (ur - vr + 1) >> 1;
            buf[base + 2].im = (ui - vi + 1) >> 1;
        }
        {
            const int32_t ur = buf[base + 1].re, ui = buf[base + 1].im;
            const int32_t vr = inverse ? -buf[base + 3].im :  buf[base + 3].im;
            const int32_t vi = inverse ?  buf[base + 3].re : -buf[base + 3].re;
            buf[base + 1].re = (ur + vr + 1) >> 1;
            buf[base + 1].im = (ui + vi + 1) >> 1;
            buf[base + 3].re = (ur - vr + 1) >> 1;
            buf[base + 3].im = (ui - vi + 1) >> 1;
        }
    }

    // Stages 3..4 (half = 4, 8): >>1; Stage 5 (half = 16): no >>1 (total scale = 1/16).
    size_t tw_stride = 8;
    for (size_t half = 4; half < M; half <<= 1, tw_stride >>= 1) {
        const size_t step = half << 1;
        const bool shift = (half < 16);
        for (size_t base = 0; base < M; base += step) {
            for (size_t k = 0; k < half; ++k) {
                const ComplexQ15& w = tw64[k * tw_stride];
                const int32_t wr = w.re;
                const int32_t wi = inverse ? -static_cast<int32_t>(w.im) : static_cast<int32_t>(w.im);

                const int32_t ur = buf[base + k].re;
                const int32_t ui = buf[base + k].im;
                const int32_t bvr = buf[base + k + half].re;
                const int32_t bvi = buf[base + k + half].im;

                const int32_t vr = (bvr * wr - bvi * wi + 16384) >> 15;
                const int32_t vi = (bvr * wi + bvi * wr + 16384) >> 15;

                if (shift) {
                    buf[base + k].re        = (ur + vr + 1) >> 1;
                    buf[base + k].im        = (ui + vi + 1) >> 1;
                    buf[base + k + half].re = (ur - vr + 1) >> 1;
                    buf[base + k + half].im = (ui - vi + 1) >> 1;
                } else {
                    buf[base + k].re        = ur + vr;
                    buf[base + k].im        = ui + vi;
                    buf[base + k + half].re = ur - vr;
                    buf[base + k + half].im = ui - vi;
                }
            }
        }
    }
}

// Fast 64-point real-input forward FFT via 32-point int32 complex FFT (exact 1/16 scaling,
// +12 dB less quantization noise than 1/64 Q15 FFT, zero overflow for any Q15 input).
static void SPLDSL_RAM_FUNC(rfft64_i32_ram)(const int16_t* src_q12, int32_t rx_gain_q8,
                                            const ComplexQ15 tw64[kDmtN / 2],
                                            ComplexI32 out_bins[kDmtNumTones]) {
    constexpr size_t M = kDmtN / 2; // 32
    ComplexI32 z[M];
    for (size_t m = 0; m < M; ++m) {
        z[m].re = clamp_q15((static_cast<int32_t>(src_q12[2 * m]) * rx_gain_q8) >> 8);
        z[m].im = clamp_q15((static_cast<int32_t>(src_q12[2 * m + 1]) * rx_gain_q8) >> 8);
    }
    fft32_i32_impl(z, false, tw64);

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const ComplexI32& zk = z[k];
        const ComplexI32& zck = z[M - k];
        const int32_t er = (zk.re + zck.re + 1) >> 1;
        const int32_t ei = (zk.im - zck.im + 1) >> 1;
        // Divide odd component by 4 before Q15 multiply (keeps |or_| <= 32767), then >>14 to match er/ei.
        const int32_t or_ = (zk.im + zck.im + 2) >> 2;
        const int32_t oi_ = (zck.re - zk.re + 2) >> 2;

        const int32_t wr = tw64[k].re;
        const int32_t wi = tw64[k].im;
        const int32_t wor = (or_ * wr - oi_ * wi + 8192) >> 14;
        const int32_t woi = (or_ * wi + oi_ * wr + 8192) >> 14;

        out_bins[k].re = er + wor;
        out_bins[k].im = ei + woi;
    }
}

static void SPLDSL_RAM_FUNC(synthesize_symbol_to_ptr)(const ComplexQ15 tones[kDmtNumTones],
                                                      int16_t* dst,
                                                      const ComplexQ15 tw[kDmtN / 2]) {
    constexpr size_t M = kDmtN / 2; // 32
    ComplexI32 z[M];
    z[0] = {0, 0};
    // Pack conjugate-symmetric 64-bin spectrum into 32-point int32 IFFT input
    // (1/4 scale here * 1/16 IFFT = 1/64 exact, zero pre-IFFT Q15 clipping on 64-QAM corners!).
    for (size_t k = 1; k < M; ++k) {
        const int32_t xr = tones[k].re;
        const int32_t xi = tones[k].im;
        const int32_t xcr = tones[M - k].re;
        const int32_t xci = -static_cast<int32_t>(tones[M - k].im);

        const int32_t er = (xr + xcr + 1) >> 1;
        const int32_t ei = (xi + xci + 1) >> 1;
        const int32_t dr = (xr - xcr + 1) >> 1;
        const int32_t di = (xi - xci + 1) >> 1;

        // O = 0.5 * (X[k] - conj(X[32-k])) * conj(W_64^k), then Z[k] = 0.5 * (E + j*O).
        const int32_t wr = tw[k].re;
        const int32_t wi = -static_cast<int32_t>(tw[k].im);
        const int32_t or_ = (dr * wr - di * wi + 16384) >> 15;
        const int32_t oi_ = (dr * wi + di * wr + 16384) >> 15;

        z[k].re = (er - oi_ + 1) >> 1;
        z[k].im = (ei + or_ + 1) >> 1;
    }
    fft32_i32_impl(z, true, tw);

    int16_t* sym_dst = dst + kDmtCp;
    for (size_t m = 0; m < M; ++m) {
        int32_t s0 = (z[m].re * kIfftGainNum) / kIfftGainDen;
        int32_t s1 = (z[m].im * kIfftGainNum) / kIfftGainDen;
        sym_dst[2 * m]     = clamp_q15(s0);
        sym_dst[2 * m + 1] = clamp_q15(s1);
    }
    // Prepend 12-sample cyclic prefix from the tail of the 64-sample symbol.
    for (size_t n = 0; n < kDmtCp; ++n) {
        dst[n] = sym_dst[kDmtN - kDmtCp + n];
    }
}
#endif // !SPLDSL_USE_FPU_DSP

// Q15 constellation mapper (unit average energy * kQ15ToneAmp).
inline ComplexQ15 map_bits_q15(const uint8_t* bits, size_t pos, size_t total_bits, uint8_t nbits) {
    if (pos >= total_bits) return {0, 0}; // Keep unused padding tones silent (prevents coherent (-7,-7) PAPR clipping!)
    auto get_bit = [&](size_t idx) -> uint8_t {
        return (idx < total_bits) ? (bits[idx] & 1u) : static_cast<uint8_t>((idx * 73u + 19u) & 1u);
    };

    if (nbits == 1) {
        // BPSK: 0 -> -1, 1 -> +1
        int16_t re = get_bit(pos) ? kQ15ToneAmp : static_cast<int16_t>(-kQ15ToneAmp);
        return {re, 0};
    }
    if (nbits == 2) {
        // Gray QPSK: (±1 ± j) / sqrt(2)
        constexpr int16_t kQpsk = static_cast<int16_t>(kQ15ToneAmp * kInvSqrt2 + 0.5f);
        int16_t re = get_bit(pos) ? kQpsk : static_cast<int16_t>(-kQpsk);
        int16_t im = get_bit(pos + 1) ? kQpsk : static_cast<int16_t>(-kQpsk);
        return {re, im};
    }
    if (nbits == 4) {
        // Gray 16-QAM: 00->-3, 01->-1, 11->+1, 10->+3 (scaled by 1/sqrt(10))
        constexpr int16_t kL1 = static_cast<int16_t>(kQ15ToneAmp * kInvSqrt10 + 0.5f);
        constexpr int16_t kL3 = static_cast<int16_t>(kQ15ToneAmp * 3.0f * kInvSqrt10 + 0.5f);
        auto map2 = [&](uint8_t b0, uint8_t b1) -> int16_t {
            int16_t mag = b1 ? kL1 : kL3;
            return b0 ? mag : static_cast<int16_t>(-mag);
        };
        int16_t re = map2(get_bit(pos), get_bit(pos + 1));
        int16_t im = map2(get_bit(pos + 2), get_bit(pos + 3));
        return {re, im};
    }
    if (nbits == 6) {
        // Gray 64-QAM (8-PAM per axis, scaled by 1/sqrt(42)):
        // b0=sign (1:+), b1=inner (1:{1,3}, 0:{5,7}), b2=mid (1:{3,5}, 0:{1,7})
        constexpr int16_t kL1 = static_cast<int16_t>(kQ15ToneAmp * 1.0f * kInvSqrt42 + 0.5f);
        constexpr int16_t kL3 = static_cast<int16_t>(kQ15ToneAmp * 3.0f * kInvSqrt42 + 0.5f);
        constexpr int16_t kL5 = static_cast<int16_t>(kQ15ToneAmp * 5.0f * kInvSqrt42 + 0.5f);
        constexpr int16_t kL7 = static_cast<int16_t>(kQ15ToneAmp * 7.0f * kInvSqrt42 + 0.5f);
        auto map3 = [&](uint8_t b0, uint8_t b1, uint8_t b2) -> int16_t {
            int16_t mag = b1 ? (b2 ? kL3 : kL1) : (b2 ? kL5 : kL7);
            return b0 ? mag : static_cast<int16_t>(-mag);
        };
        int16_t re = map3(get_bit(pos), get_bit(pos + 1), get_bit(pos + 2));
        int16_t im = map3(get_bit(pos + 3), get_bit(pos + 4), get_bit(pos + 5));
        return {re, im};
    }
    return {0, 0};
}

static void SPLDSL_RAM_FUNC(modulate_data_symbols_ram)(uint8_t* coded_ptr, size_t coded_len,
                                                       size_t data_syms, bool use_bitload,
                                                       const uint8_t active_bits[kDmtNumTones],
                                                       const size_t data_tones[kDmtDataTones],
#if SPLDSL_USE_FPU_DSP
                                                       const ComplexF32 tw[kDmtN / 2],
#else
                                                       const ComplexQ15 tw[kDmtN / 2],
#endif
                                                       int16_t* dst) {
    uint32_t scram = 0x7ACEu;
    for (size_t i = 0; i < coded_len; ++i) {
        coded_ptr[i] ^= prbs_bit(scram);
    }

    size_t bit_pos = 0;
    for (size_t s = 0; s < data_syms; ++s) {
        ComplexQ15 tones[kDmtNumTones] = {};
        int16_t p = pilot_sign_q15(s + 2);
        tones[kDmtPilotToneA] = {p, 0};
        tones[kDmtPilotToneB] = {p, 0};

        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = data_tones[i];
            uint8_t nb = active_bits[k];
            if (nb == 0) continue;
            if (!use_bitload && nb == 1) {
                uint8_t bit = (bit_pos < coded_len) ? (coded_ptr[bit_pos] & 1u) : 0u;
                tones[k] = {bit ? kQ15RobustAmp : static_cast<int16_t>(-kQ15RobustAmp), 0};
            } else {
                tones[k] = map_bits_q15(coded_ptr, bit_pos, coded_len, nb);
            }
            bit_pos += nb;
        }
#if SPLDSL_USE_FPU_DSP
        synthesize_symbol_f32_to_ptr(tones, dst + s * kDmtSymLen, tw);
#else
        synthesize_symbol_to_ptr(tones, dst + s * kDmtSymLen, tw);
#endif
    }
}

#if !SPLDSL_USE_FPU_DSP
static bool SPLDSL_RAM_FUNC(demod_symbol_q12_ram)(const int16_t* samples_q12, size_t count,
                                                  size_t d_sync, size_t sym_idx, int32_t rx_gain_q8,
                                                  const ComplexQ15 tw[kDmtN / 2],
                                                  const int32_t eq_re_q22[kDmtNumTones],
                                                  const int32_t eq_im_q22[kDmtNumTones],
                                                  bool use_pilot_b, int32_t& filt_slope_q19,
                                                  int32_t out_re[kDmtNumTones],
                                                  int32_t out_im[kDmtNumTones],
                                                  int32_t& out_pilot_slope_q19) {
    const size_t sym_off = d_sync + 2 * kDmtN + sym_idx * kDmtSymLen + kDmtCp;
    if (sym_off + kDmtN > count) return false;

    ComplexI32 y[kDmtNumTones];
    rfft64_i32_ram(samples_q12 + sym_off, rx_gain_q8, tw, y);

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        int32_t yr = y[k].re;
        int32_t yi = y[k].im;
        int32_t er = eq_re_q22[k];
        int32_t ei = eq_im_q22[k];
        // Nulls can amplify noise far beyond any valid Q12 symbol.
        // Saturate before the pilot angle and Q14 rotation products.
        out_re[k] = clamp_q15((yr * er - yi * ei + 512) >> 10);
        out_im[k] = clamp_q15((yr * ei + yi * er + 512) >> 10);
    }

    // Baseband sampling-clock-offset (SCO) tracking: phi(k) = slope * k (zero RF CFO on copper wire!).
    const bool neg_p = (sym_idx & 1u) != 0;
    int32_t pa_re = neg_p ? -out_re[kDmtPilotToneA] : out_re[kDmtPilotToneA];
    int32_t pa_im = neg_p ? -out_im[kDmtPilotToneA] : out_im[kDmtPilotToneA];
    int32_t theta_a = atan2_q15(pa_im, pa_re);
    int32_t slope_q19 = (theta_a << 4) / static_cast<int32_t>(kDmtPilotToneA);
    if (use_pilot_b) {
        int32_t pb_re = neg_p ? -out_re[kDmtPilotToneB] : out_re[kDmtPilotToneB];
        int32_t pb_im = neg_p ? -out_im[kDmtPilotToneB] : out_im[kDmtPilotToneB];
        int32_t theta_b = atan2_q15(pb_im, pb_re);
        int32_t expected_b = 3 * theta_a;
        while (theta_b - expected_b > 32768) theta_b -= 65536;
        while (theta_b - expected_b < -32768) theta_b += 65536;
        slope_q19 = ((theta_a + 3 * theta_b) << 4) / 80;
    }

    // A 100 ppm clock mismatch moves the slope by ~128 Q19 units per symbol.
    // Start at the preamble reference and reject large excursions from noisy pilots.
    const int32_t delta = ((slope_q19 - filt_slope_q19) * 90 + 128) >> 8;
    filt_slope_q19 += std::clamp<int32_t>(delta, -256, 256);
    out_pilot_slope_q19 = filt_slope_q19;

    // Direct Q14 LUT phase rotation per tone (zero cumulative magnitude/phase drift!).
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        int32_t cp, sp;
        cos_sin_q14((filt_slope_q19 * static_cast<int32_t>(k) + 8) >> 4, cp, sp);
        int32_t r = out_re[k];
        int32_t im = out_im[k];
        out_re[k] = (r * cp + im * sp + 8192) >> 14;
        out_im[k] = (-r * sp + im * cp + 8192) >> 14;
    }
    return true;
}

static bool SPLDSL_RAM_FUNC(demod_data_symbols_ram)(const int16_t* samples_q12, size_t count,
                                                    size_t d_sync, size_t data_syms, int32_t rx_gain_q8,
                                                    const ComplexQ15 tw[kDmtN / 2],
                                                    const int32_t eq_re_q22[kDmtNumTones],
                                                    const int32_t eq_im_q22[kDmtNumTones],
                                                    bool use_pilot_b, int32_t& filt_slope_q19,
                                                    const uint8_t active_bits[kDmtNumTones],
                                                    const size_t data_tones[kDmtDataTones],
                                                    const int32_t tone_llr_scale[kDmtNumTones],
                                                    size_t total_coded_bits,
                                                    int8_t* llr_out, int32_t& out_last_slope) {
    // Q12 constellation decision thresholds (4096 == 1.0):
    constexpr int32_t kThresh16Q12 = 2591; // 2 / sqrt(10) * 4096
    constexpr int32_t kT4_64Q12    = 2528; // 4 / sqrt(42) * 4096
    constexpr int32_t kT2_64Q12    = 1264; // 2 / sqrt(42) * 4096

    int32_t z_re[kDmtNumTones], z_im[kDmtNumTones];
    int8_t* dst = llr_out;
    for (size_t s = 0; s < data_syms; ++s) {
        int32_t slope_s = 0;
        if (!demod_symbol_q12_ram(samples_q12, count, d_sync, s + 2, rx_gain_q8, tw,
                                  eq_re_q22, eq_im_q22, use_pilot_b, filt_slope_q19,
                                  z_re, z_im, slope_s)) {
            return false;
        }
        out_last_slope = slope_s;

        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = data_tones[i];
            uint8_t nb = active_bits[k];
            if (nb == 0) continue;

            int32_t sc = tone_llr_scale[k];
            int32_t xr = z_re[k];
            int32_t xi = z_im[k];

            if (nb == 1) {
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
            } else if (nb == 2) {
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
            } else if (nb == 4) {
                int32_t axr = (xr < 0) ? -xr : xr;
                int32_t axi = (xi < 0) ? -xi : xi;
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32(((kThresh16Q12 - axr) * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
                *dst++ = clamp_llr_i32(((kThresh16Q12 - axi) * sc) >> 12);
            } else if (nb == 6) {
                int32_t axr = (xr < 0) ? -xr : xr;
                int32_t axi = (xi < 0) ? -xi : xi;
                int32_t dr = axr - kT4_64Q12;
                int32_t di = axi - kT4_64Q12;
                if (dr < 0) dr = -dr;
                if (di < 0) di = -di;
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT4_64Q12 - axr) * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT2_64Q12 - dr) * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT4_64Q12 - axi) * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT2_64Q12 - di) * sc) >> 12);
            }
        }
    }

    // Descramble soft LLRs before Viterbi FEC decode.
    uint32_t scram = 0x7ACEu;
    for (size_t i = 0; i < total_coded_bits; ++i) {
        if (prbs_bit(scram)) {
            llr_out[i] = static_cast<int8_t>(-llr_out[i]);
        }
    }
    return true;
}
#endif // !SPLDSL_USE_FPU_DSP

} // namespace

void PhyDmt::fft64_q15(ComplexQ15 buf[kDmtN], bool inverse) {
    fft64_q15_impl(buf, inverse, tables().twiddle);
}

void PhyDmt::make_robust_profile(uint8_t out_bits[kDmtNumTones]) {
    std::memset(out_bits, 0, kDmtNumTones);
    // Use low-frequency tones 2..11 (7.8..43.0 kHz, 9 data tones) for Dialing & Training
    // so harsh high-RC / long-line channels lock cleanly without dead high-frequency tones.
    for (size_t k = kDmtFirstTone; k <= 11; ++k) {
        if (is_data_tone(k)) out_bits[k] = 1;
    }
}

FecRate PhyDmt::select_fec_rate(bool use_bitload, size_t bits_per_sym, size_t payload_bytes) {
    // Voice is best effort. Protect short frames (including a full voice field)
    // with the unpunctured code. Length is known from the robust PHY header.
    if (!use_bitload || payload_bytes <= 256) return FecRate::R1_2;
    if (bits_per_sym >= 104) return FecRate::R3_4; // Clean full 16-QAM / 64-QAM links only
    if (bits_per_sym >= 36) return FecRate::R2_3;  // Mid-SNR QPSK / mixed 16-QAM
    return FecRate::R1_2;                          // Low-SNR / harsh line BPSK (d_free=8)
}

void PhyDmt::compute_bit_loading(const float snr_per_tone_db[kDmtNumTones],
                                 uint8_t out_bits[kDmtNumTones]) {
    std::memset(out_bits, 0, kDmtNumTones);
    size_t total_bits = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (!is_data_tone(k)) continue;
        float snr = snr_per_tone_db[k];
        for (uint8_t bits : {6, 4, 2, 1}) {
            if (snr >= kSnrThresholdDb[bits]) {
                out_bits[k] = bits;
                break;
            }
        }
        total_bits += out_bits[k];
    }

    // Guarantee at least 8 BPSK tones on extreme channels so Showtime stays alive.
    if (total_bits < 8) {
        std::array<std::pair<float, size_t>, kDmtDataTones> ranked;
        size_t idx = 0;
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (is_data_tone(k)) ranked[idx++] = {snr_per_tone_db[k], k};
        }
        std::sort(ranked.begin(), ranked.end(),
                  [](const auto& a, const auto& b) { return a.first > b.first; });
        for (size_t i = 0; i < 8 && i < ranked.size(); ++i) {
            if (out_bits[ranked[i].second] == 0) out_bits[ranked[i].second] = 1;
        }
    }
}

void PhyDmt::pack_bit_loading(const uint8_t bits[kDmtNumTones], uint8_t out[kPackedBitloadBytes]) {
    std::memset(out, 0, kPackedBitloadBytes);
    const auto& dt = tables().data_tones;
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        uint8_t b = bits[dt[i]];
        uint8_t code = (b >= 6) ? 4u : (b >= 4) ? 3u : (b >= 2) ? 2u : (b >= 1) ? 1u : 0u;
        size_t bit_off = i * 3;
        size_t byte_idx = bit_off / 8;
        size_t bit_shift = bit_off % 8;
        out[byte_idx] |= static_cast<uint8_t>(code << bit_shift);
        if (bit_shift > 5 && byte_idx + 1 < kPackedBitloadBytes) {
            out[byte_idx + 1] |= static_cast<uint8_t>(code >> (8 - bit_shift));
        }
    }
}

void PhyDmt::unpack_bit_loading(const uint8_t in[kPackedBitloadBytes], uint8_t out_bits[kDmtNumTones]) {
    std::memset(out_bits, 0, kDmtNumTones);
    const auto& dt = tables().data_tones;
    static constexpr uint8_t kCodeToBits[8] = {0, 1, 2, 4, 6, 0, 0, 0};
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        size_t bit_off = i * 3;
        size_t byte_idx = bit_off / 8;
        size_t bit_shift = bit_off % 8;
        uint8_t code = (in[byte_idx] >> bit_shift) & 0x07u;
        if (bit_shift > 5 && byte_idx + 1 < kPackedBitloadBytes) {
            code |= static_cast<uint8_t>((in[byte_idx + 1] << (8 - bit_shift)) & 0x07u);
        }
        out_bits[dt[i]] = kCodeToBits[code & 0x07u];
    }
}

size_t PhyDmt::estimate_burst_samples(size_t payload_bytes,
                                      const uint8_t bits_per_tone[kDmtNumTones],
                                      bool use_bitload) {
    uint8_t active_bits[kDmtNumTones];
    if (use_bitload && bits_per_tone) {
        std::memcpy(active_bits, bits_per_tone, kDmtNumTones);
    } else {
        make_robust_profile(active_bits);
    }
    size_t bits_per_sym = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (is_data_tone(k)) bits_per_sym += active_bits[k];
    }
    if (bits_per_sym == 0) bits_per_sym = kDmtDataTones;
    FecRate fec_rate = select_fec_rate(use_bitload, bits_per_sym, payload_bytes);
    size_t coded_bits = fec_coded_bit_count(payload_bytes + 2, fec_rate);
    size_t data_syms = (coded_bits + bits_per_sym - 1) / bits_per_sym;
    return kPreambleSamples + (2 + data_syms) * kDmtSymLen;
}

std::vector<int16_t> PhyDmt::modulate(const uint8_t* payload, size_t len,
                                      const uint8_t bits_per_tone[kDmtNumTones],
                                      bool use_bitload) {
    if (!payload || len == 0 || len > kMaxFrameBytes) return {};

    uint8_t active_bits[kDmtNumTones];
    if (use_bitload && bits_per_tone) {
        std::memcpy(active_bits, bits_per_tone, kDmtNumTones);
    } else {
        make_robust_profile(active_bits);
    }

    size_t bits_per_sym = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (is_data_tone(k)) bits_per_sym += active_bits[k];
    }
    if (bits_per_sym == 0) {
        make_robust_profile(active_bits);
        bits_per_sym = kDmtDataTones;
        use_bitload = false;
    }

    // 1. Append CRC-16-CCITT and adaptive K=5 FEC (Rate-1/2 on handshake/low-SNR, 2/3, 3/4, 5/6 in Showtime).
    const FecRate fec_rate = select_fec_rate(use_bitload, bits_per_sym, len);
    std::vector<uint8_t> frame(len + 2);
    std::memcpy(frame.data(), payload, len);
    uint16_t crc = crc16_ccitt(payload, len);
    frame[len] = static_cast<uint8_t>(crc & 0xFFu);
    frame[len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    std::vector<uint8_t> coded = fec_encode_bits(frame.data(), frame.size(), fec_rate);

    const size_t data_syms = (coded.size() + bits_per_sym - 1) / bits_per_sym;
    const auto& tbl = tables();

    std::vector<int16_t> out(kPreambleSamples + (2 + data_syms) * kDmtSymLen);
    int16_t* dst = out.data();

    // 2. Preamble: CP of S_sync + S_sync + S_sync.
    std::memcpy(dst, tbl.sync_time + (kDmtN - kDmtCp), kDmtCp * sizeof(int16_t));
    dst += kDmtCp;
    std::memcpy(dst, tbl.sync_time, kDmtN * sizeof(int16_t));
    dst += kDmtN;
    std::memcpy(dst, tbl.sync_time, kDmtN * sizeof(int16_t));
    dst += kDmtN;

    // 3. Symbols 0 & 1: Ultra-robust 2x time+frequency-diverse low-frequency BPSK PHY Header:
    //    14 bits (10b (len-1) + 1b use_bitload + 3b CRC3) sent on low tones 2..16 (7.8..62.5 kHz)
    //    in Sym 0 and reversed across tones 16..2 in Sym 1, with +3 dB BPSK boost (+6 dB MRC total).
    uint16_t hdr11 = static_cast<uint16_t>(((len - 1) & 0x3FFu) | (use_bitload ? 0x400u : 0x000u));
    uint8_t hdr_crc = crc3_header(hdr11);
    uint16_t hdr14 = hdr11 | static_cast<uint16_t>(hdr_crc << 11);

    for (size_t hs = 0; hs < 2; ++hs) {
        ComplexQ15 hdr_tones[kDmtNumTones] = {};
        int16_t p = pilot_sign_q15(hs);
        hdr_tones[kDmtPilotToneA] = {p, 0};
        hdr_tones[kDmtPilotToneB] = {p, 0};
        for (size_t i = 0; i < 14; ++i) {
            int16_t b = ((hdr14 >> i) & 1u) ? kQ15RobustAmp : static_cast<int16_t>(-kQ15RobustAmp);
            size_t tone_idx = (hs == 0) ? tbl.data_tones[i] : tbl.data_tones[13 - i];
            hdr_tones[tone_idx] = {b, 0};
        }
#if SPLDSL_USE_FPU_DSP
        synthesize_symbol_f32_to_ptr(hdr_tones, dst, tbl.twiddle_f);
#else
        synthesize_symbol_to_ptr(hdr_tones, dst, tbl.twiddle);
#endif
        dst += kDmtSymLen;
    }

    // 4. Data symbols using active bit-loading table (100% SRAM-resident loop).
#if SPLDSL_USE_FPU_DSP
    modulate_data_symbols_ram(coded.data(), coded.size(), data_syms, use_bitload,
                              active_bits, tbl.data_tones, tbl.twiddle_f, dst);
#else
    modulate_data_symbols_ram(coded.data(), coded.size(), data_syms, use_bitload,
                              active_bits, tbl.data_tones, tbl.twiddle, dst);
#endif

    return out;
}

namespace {

struct DmtTxStreamCtx {
    const uint8_t* coded_ptr;
    size_t coded_len;
    size_t data_syms;
    size_t bit_pos;
    size_t stage; // 0 = preamble, 1 = hdr0, 2 = hdr1, 3..(2+data_syms) = data syms
    uint16_t hdr14;
    bool use_bitload;
    uint8_t active_bits[kDmtNumTones];
    const size_t* data_tones;
#if SPLDSL_USE_FPU_DSP
    const ComplexF32* tw;
#else
    const ComplexQ15* tw;
#endif
    const int16_t* sync_time;
};

static size_t SPLDSL_RAM_FUNC(produce_dmt_samples_ram)(void* raw_ctx, int16_t* dst, size_t max_samples) {
    auto* c = static_cast<DmtTxStreamCtx*>(raw_ctx);

    if (c->stage == 0) {
        if (max_samples < PhyDmt::kPreambleSamples) return 0;
        std::memcpy(dst, c->sync_time + (kDmtN - kDmtCp), kDmtCp * sizeof(int16_t));
        std::memcpy(dst + kDmtCp, c->sync_time, kDmtN * sizeof(int16_t));
        std::memcpy(dst + kDmtCp + kDmtN, c->sync_time, kDmtN * sizeof(int16_t));
        c->stage = 1;
        return PhyDmt::kPreambleSamples;
    }

    if (c->stage <= 2) {
        if (max_samples < kDmtSymLen) return 0;
        const size_t hs = c->stage - 1;
        ComplexQ15 hdr_tones[kDmtNumTones] = {};
        int16_t p = pilot_sign_q15(hs);
        hdr_tones[kDmtPilotToneA] = {p, 0};
        hdr_tones[kDmtPilotToneB] = {p, 0};
        for (size_t i = 0; i < 14; ++i) {
            int16_t b = ((c->hdr14 >> i) & 1u) ? kQ15RobustAmp : static_cast<int16_t>(-kQ15RobustAmp);
            size_t tone_idx = (hs == 0) ? c->data_tones[i] : c->data_tones[13 - i];
            hdr_tones[tone_idx] = {b, 0};
        }
#if SPLDSL_USE_FPU_DSP
        synthesize_symbol_f32_to_ptr(hdr_tones, dst, c->tw);
#else
        synthesize_symbol_to_ptr(hdr_tones, dst, c->tw);
#endif
        ++c->stage;
        return kDmtSymLen;
    }

    if ((c->stage - 3) < c->data_syms) {
        if (max_samples < kDmtSymLen) return 0;
        const size_t s = c->stage - 3;
        ComplexQ15 tones[kDmtNumTones] = {};
        int16_t p = pilot_sign_q15(s + 2);
        tones[kDmtPilotToneA] = {p, 0};
        tones[kDmtPilotToneB] = {p, 0};

        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = c->data_tones[i];
            uint8_t nb = c->active_bits[k];
            if (nb == 0) continue;
            if (!c->use_bitload && nb == 1) {
                uint8_t bit = (c->bit_pos < c->coded_len) ? (c->coded_ptr[c->bit_pos] & 1u) : 0u;
                tones[k] = {bit ? kQ15RobustAmp : static_cast<int16_t>(-kQ15RobustAmp), 0};
            } else {
                tones[k] = map_bits_q15(c->coded_ptr, c->bit_pos, c->coded_len, nb);
            }
            c->bit_pos += nb;
        }
#if SPLDSL_USE_FPU_DSP
        synthesize_symbol_f32_to_ptr(tones, dst, c->tw);
#else
        synthesize_symbol_to_ptr(tones, dst, c->tw);
#endif
        ++c->stage;
        return kDmtSymLen;
    }

    return 0;
}

} // namespace

size_t PhyDmt::modulate_and_transmit(const uint8_t* payload, size_t len,
                                     const uint8_t bits_per_tone[kDmtNumTones],
                                     bool use_bitload, ILineHal& hal,
                                     PhyWorkspace& ws) {
    if (!payload || len == 0 || len > kMaxFrameBytes) return 0;

    uint8_t active_bits[kDmtNumTones];
    if (use_bitload && bits_per_tone) {
        std::memcpy(active_bits, bits_per_tone, kDmtNumTones);
    } else {
        make_robust_profile(active_bits);
    }

    size_t bits_per_sym = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (is_data_tone(k)) bits_per_sym += active_bits[k];
    }
    if (bits_per_sym == 0) {
        make_robust_profile(active_bits);
        bits_per_sym = kDmtDataTones;
        use_bitload = false;
    }

    const FecRate fec_rate = select_fec_rate(use_bitload, bits_per_sym, len);
    uint8_t* frame = ws.tx.frame_with_crc;
    std::memcpy(frame, payload, len);
    uint16_t crc = crc16_ccitt(payload, len);
    frame[len] = static_cast<uint8_t>(crc & 0xFFu);
    frame[len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    const size_t coded_len = fec_encode_bits_into(frame, len + 2, ws.tx.coded_bits,
                                                  sizeof(ws.tx.coded_bits), fec_rate);
    if (coded_len == 0) return 0;

    uint32_t scram = 0x7ACEu;
    for (size_t i = 0; i < coded_len; ++i) {
        ws.tx.coded_bits[i] ^= prbs_bit(scram);
    }

    const size_t data_syms = (coded_len + bits_per_sym - 1) / bits_per_sym;
    const size_t total_samples = kPreambleSamples + (2 + data_syms) * kDmtSymLen;
    const auto& tbl = tables();

    uint16_t hdr11 = static_cast<uint16_t>(((len - 1) & 0x3FFu) | (use_bitload ? 0x400u : 0x000u));
    uint8_t hdr_crc = crc3_header(hdr11);
    uint16_t hdr14 = hdr11 | static_cast<uint16_t>(hdr_crc << 11);

    DmtTxStreamCtx ctx{};
    ctx.coded_ptr = ws.tx.coded_bits;
    ctx.coded_len = coded_len;
    ctx.data_syms = data_syms;
    ctx.bit_pos = 0;
    ctx.stage = 0;
    ctx.hdr14 = hdr14;
    ctx.use_bitload = use_bitload;
    std::memcpy(ctx.active_bits, active_bits, kDmtNumTones);
    ctx.data_tones = tbl.data_tones;
#if SPLDSL_USE_FPU_DSP
    ctx.tw = tbl.twiddle_f;
#else
    ctx.tw = tbl.twiddle;
#endif
    ctx.sync_time = tbl.sync_time;

    return hal.transmit_analog_stream(total_samples, produce_dmt_samples_ram, &ctx) ? total_samples : 0;
}

size_t PhyDmt::modulate_and_transmit(const uint8_t* payload, size_t len,
                                     const uint8_t bits_per_tone[kDmtNumTones],
                                     bool use_bitload, ILineHal& hal) {
    auto ws = std::make_unique<PhyWorkspace>();
    return modulate_and_transmit(payload, len, bits_per_tone, use_bitload, hal, *ws);
}

DmtRxResult PhyDmt::demodulate(const float* samples, size_t count,
                               const uint8_t rx_bits_per_tone[kDmtNumTones],
                               size_t max_sync_offset) {
    if (!samples || count < kPreambleSamples + kDmtSymLen) {
        DmtRxResult res;
        res.fail_stage = 1;
        return res;
    }
    std::vector<int16_t> s_q12(count);
    for (size_t i = 0; i < count; ++i) {
        int32_t v = static_cast<int32_t>(samples[i] * 2048.0f);
        if (v > 4095) v = 4095;
        else if (v < -4095) v = -4095;
        s_q12[i] = static_cast<int16_t>(v);
    }
    return demodulate_q12(s_q12.data(), count, rx_bits_per_tone, max_sync_offset);
}

// SNR-adaptive 5-tone quadratic Savitzky-Golay channel smoother.
// Removes linear timing phase slope, smooths H[k] = avg(Y[k]) * conj(X_sync[k]) across 5 tones,
// and backs off smoothly at low SNR or wherever local curvature/echo exceeds the noise floor.
static void smooth_channel_estimate(float h_re[kDmtNumTones], float h_im[kDmtNumTones],
                                    const float tone_noise[kDmtNumTones], float avg_snr_db) {
    // Ramp smoothing from 0 at <=12 dB to 1 at >=18 dB so harsh/low-SNR channels stay untouched.
    const float snr_alpha = std::clamp((avg_snr_db - 12.0f) * (1.0f / 6.0f), 0.0f, 1.0f);
    if (snr_alpha <= 0.0f) return;

    // 1. Estimate linear timing phase slope across active tones (power-weighted).
    float r_re = 0.0f, r_im = 0.0f;
    for (size_t k = kDmtFirstTone; k < kDmtLastTone; ++k) {
        r_re += h_re[k + 1] * h_re[k] + h_im[k + 1] * h_im[k];
        r_im += h_im[k + 1] * h_re[k] - h_re[k + 1] * h_im[k];
    }
    const float slope = std::atan2(r_im, r_re);
    const float dc = std::cos(slope);
    const float ds = std::sin(slope);

    // 2. Derotate H[k] by exp(-j * slope * (k - kDmtFirstTone)).
    float d_re[kDmtNumTones] = {};
    float d_im[kDmtNumTones] = {};
    float c = 1.0f, s = 0.0f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        d_re[k] = h_re[k] * c + h_im[k] * s;
        d_im[k] = -h_re[k] * s + h_im[k] * c;
        float nc = c * dc - s * ds;
        float ns = c * ds + s * dc;
        c = nc;
        s = ns;
    }

    // 3. 5-tone quadratic Savitzky-Golay fit + per-tone residual guard + re-rotation.
    constexpr float kInv35 = 1.0f / 35.0f;
    c = 1.0f;
    s = 0.0f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float sr = d_re[k], si = d_im[k];
        if (k == kDmtFirstTone) {
            sr = (31.0f * d_re[k] + 9.0f * d_re[k + 1] - 3.0f * d_re[k + 2] - 5.0f * d_re[k + 3] + 3.0f * d_re[k + 4]) * kInv35;
            si = (31.0f * d_im[k] + 9.0f * d_im[k + 1] - 3.0f * d_im[k + 2] - 5.0f * d_im[k + 3] + 3.0f * d_im[k + 4]) * kInv35;
        } else if (k == kDmtFirstTone + 1) {
            sr = (9.0f * d_re[k - 1] + 13.0f * d_re[k] + 12.0f * d_re[k + 1] + 6.0f * d_re[k + 2] - 5.0f * d_re[k + 3]) * kInv35;
            si = (9.0f * d_im[k - 1] + 13.0f * d_im[k] + 12.0f * d_im[k + 1] + 6.0f * d_im[k + 2] - 5.0f * d_im[k + 3]) * kInv35;
        } else if (k == kDmtLastTone - 1) {
            sr = (-5.0f * d_re[k - 3] + 6.0f * d_re[k - 2] + 12.0f * d_re[k - 1] + 13.0f * d_re[k] + 9.0f * d_re[k + 1]) * kInv35;
            si = (-5.0f * d_im[k - 3] + 6.0f * d_im[k - 2] + 12.0f * d_im[k - 1] + 13.0f * d_im[k] + 9.0f * d_im[k + 1]) * kInv35;
        } else if (k == kDmtLastTone) {
            sr = (3.0f * d_re[k - 4] - 5.0f * d_re[k - 3] - 3.0f * d_re[k - 2] + 9.0f * d_re[k - 1] + 31.0f * d_re[k]) * kInv35;
            si = (3.0f * d_im[k - 4] - 5.0f * d_im[k - 3] - 3.0f * d_im[k - 2] + 9.0f * d_im[k - 1] + 31.0f * d_im[k]) * kInv35;
        } else {
            sr = (-3.0f * d_re[k - 2] + 12.0f * d_re[k - 1] + 17.0f * d_re[k] + 12.0f * d_re[k + 1] - 3.0f * d_re[k + 2]) * kInv35;
            si = (-3.0f * d_im[k - 2] + 12.0f * d_im[k - 1] + 17.0f * d_im[k] + 12.0f * d_im[k + 1] - 3.0f * d_im[k + 2]) * kInv35;
        }

        // Guard against sharp notches / strong echoes: if residual exceeds expected preamble noise,
        // back off blending smoothly on that tone.
        const float err_re = sr - d_re[k];
        const float err_im = si - d_im[k];
        const float err_p = err_re * err_re + err_im * err_im;
        const float noi_p = std::max(tone_noise[k], 1e-6f);
        const float fit_w = noi_p / (noi_p + 0.25f * err_p);
        const float a = snr_alpha * fit_w;

        const float fr = d_re[k] + a * err_re;
        const float fi = d_im[k] + a * err_im;

        h_re[k] = fr * c - fi * s;
        h_im[k] = fr * s + fi * c;

        float nc = c * dc - s * ds;
        float ns = c * ds + s * dc;
        c = nc;
        s = ns;
    }
}

DmtRxView PhyDmt::demodulate_q12(const int16_t* samples_q12, size_t count,
                                 const uint8_t rx_bits_per_tone[kDmtNumTones],
                                 PhyWorkspace& ws,
                                 size_t max_sync_offset) {
    DmtRxView res;
    if (!samples_q12 || count < kPreambleSamples + kDmtSymLen) { res.fail_stage = 1; return res; }

    const auto& tbl = tables();

    // 1. Direct Fixed-Point Normalized Matched-Filter + Schmidl-Cox Sync over [0 .. max_d].
    // Uses Q12 integer math (1-cycle MUL on RP2040 M0+) directly on samples_q12 — zero copy, zero float!
    const size_t max_d = std::min(count - 2 * kDmtN - kDmtSymLen,
                                  (max_sync_offset == SIZE_MAX) ? count : (max_sync_offset + 64));

    int16_t sync_q10[kDmtN];
    int64_t sync_energy = 0;
    for (size_t m = 0; m < kDmtN; ++m) {
        sync_q10[m] = static_cast<int16_t>(tbl.sync_time[m] >> 5); // Q10 [-1024..+1023]
        sync_energy += static_cast<int64_t>(sync_q10[m]) * sync_q10[m];
    }

    size_t d_fine = 0;
    if (!find_dmt_sync_q12(samples_q12, max_d, sync_q10, sync_energy, d_fine)) {
        res.fail_stage = 2;
        return res;
    }

    // Pull window back 2 samples into the 12-sample CP so multipath echoes stay ISI-free.
    const size_t d_sync = (d_fine >= 2) ? (d_fine - 2) : d_fine;
    if (d_sync + 2 * kDmtN + kDmtSymLen > count) { res.fail_stage = 5; return res; }

#if SPLDSL_USE_FPU_DSP
    // 3. Hardware FPU Channel Estimation & Per-Tone SNR from the two preamble halves.
    ComplexF32 y1[kDmtNumTones], y2[kDmtNumTones];
    rfft64_f32_ram(samples_q12 + d_sync, tbl.twiddle_f, y1);
    rfft64_f32_ram(samples_q12 + d_sync + kDmtN, tbl.twiddle_f, y2);

    float eq_re[kDmtNumTones] = {};
    float eq_im[kDmtNumTones] = {};
    float h_re[kDmtNumTones] = {};
    float h_im[kDmtNumTones] = {};
    float coherent_power = 0.0f, noise_power = 0.0f;
    float tone_sig[kDmtNumTones] = {};
    float tone_noise[kDmtNumTones] = {};
    float tone_weight[kDmtNumTones] = {};

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float avg_re = 0.5f * (y1[k].re + y2[k].re);
        const float avg_im = 0.5f * (y1[k].im + y2[k].im);
        const float dif_re = 0.5f * (y1[k].re - y2[k].re);
        const float dif_im = 0.5f * (y1[k].im - y2[k].im);

        const float sig_p = avg_re * avg_re + avg_im * avg_im;
        const float noi_p = 2.0f * (dif_re * dif_re + dif_im * dif_im);
        coherent_power += sig_p - 0.5f * noi_p;
        noise_power += noi_p;
        tone_sig[k] = sig_p;
        tone_noise[k] = std::max(noi_p, 1e-6f);

        const float x_re = static_cast<float>(tbl.sync_freq[k].re) * (1.0f / static_cast<float>(kQ15ToneAmp));
        const float x_im = static_cast<float>(tbl.sync_freq[k].im) * (1.0f / static_cast<float>(kQ15ToneAmp));
        // H[k] = avg(Y[k]) * conj(X_sync[k])
        h_re[k] = avg_re * x_re + avg_im * x_im;
        h_im[k] = avg_im * x_re - avg_re * x_im;
        tone_weight[k] = sig_p;
    }

    constexpr float ref_bin = kQ15ToneAmp * float(kIfftGainNum) / (kIfftGainDen * kDmtN * 16);
    constexpr float ref_power = (kDmtLastTone - kDmtFirstTone + 1) * ref_bin * ref_bin;
    const float power_ratio = coherent_power / ref_power;
    res.attenuation_db = -fast_10log10(std::max(power_ratio, 1e-6f));
    res.preamble_noise_mv = std::sqrt(2.0f * noise_power) * (3300.0f / 4095.0f);

    float snr_sum_db = 0.0f;
    size_t snr_cnt = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float n_smooth = tone_noise[k];
        if (k > kDmtFirstTone && k < kDmtLastTone) {
            n_smooth = 0.5f * tone_noise[k] + 0.25f * tone_noise[k - 1] + 0.25f * tone_noise[k + 1];
        }
        float snr_lin = tone_sig[k] / std::max(n_smooth, 1e-6f);
        float snr_db = std::clamp(fast_10log10(std::max(snr_lin, 0.01f)), 0.0f, 45.0f);
        res.snr_per_tone_db[k] = snr_db;
        res.snr_per_tone_q2[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround(snr_db * 4.0f), 0, 255));
        snr_sum_db += snr_db;
        ++snr_cnt;
    }
    res.snr_db = snr_cnt ? (snr_sum_db / static_cast<float>(snr_cnt)) : 0.0f;

    smooth_channel_estimate(h_re, h_im, tone_noise, res.snr_db);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float denom = h_re[k] * h_re[k] + h_im[k] * h_im[k] + 1e-4f;
        eq_re[k] =  h_re[k] / denom;
        eq_im[k] = -h_im[k] / denom;
    }

    float max_w = 1e-6f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (tone_weight[k] > max_w) max_w = tone_weight[k];
    }
    const float inv_max_w = 1.0f / max_w;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        tone_weight[k] *= inv_max_w;
        float db = fast_10log10(std::max(tone_weight[k], 1e-4f));
        res.spectrum[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround((db + 36.0f) * (240.0f / 36.0f)), 0, 240));
    }

    const bool use_pilot_b = (res.snr_per_tone_db[kDmtPilotToneB] >= 6.0f && tone_weight[kDmtPilotToneB] >= 0.08f);

    // 4. Demodulate Symbols 0 & 1 (2x Time+Frequency-Diverse Low-Frequency BPSK Header with MRC).
    float filt_slope_rad = 0.0f;
    float z0_re[kDmtNumTones], z0_im[kDmtNumTones];
    float z1_re[kDmtNumTones], z1_im[kDmtNumTones];
    float slope0 = 0.0f, slope1 = 0.0f;
    if (!demod_symbol_f32_ram(samples_q12, count, d_sync, 0, tbl.twiddle_f,
                              eq_re, eq_im, use_pilot_b, filt_slope_rad,
                              z0_re, z0_im, slope0)) { res.fail_stage = 5; return res; }
    if (!demod_symbol_f32_ram(samples_q12, count, d_sync, 1, tbl.twiddle_f,
                              eq_re, eq_im, use_pilot_b, filt_slope_rad,
                              z1_re, z1_im, slope1)) { res.fail_stage = 5; return res; }

    uint16_t hdr14 = 0;
    for (size_t i = 0; i < 14; ++i) {
        size_t k0 = tbl.data_tones[i];
        size_t k1 = tbl.data_tones[13 - i];
        float comb = tone_weight[k0] * z0_re[k0] + tone_weight[k1] * z1_re[k1];
        if (comb >= 0.0f) hdr14 |= static_cast<uint16_t>(1u << i);
    }

    uint16_t hdr11 = hdr14 & 0x7FFu;
    uint8_t hdr_crc = static_cast<uint8_t>((hdr14 >> 11) & 0x07u);
    if (hdr_crc != crc3_header(hdr11)) { res.fail_stage = 3; return res; }

    const size_t payload_len = static_cast<size_t>(hdr11 & 0x3FFu) + 1;
    const bool use_bitload = (hdr11 & 0x400u) != 0;
    if (payload_len == 0 || payload_len > kMaxFrameBytes) { res.fail_stage = 4; return res; }

    uint8_t active_bits[kDmtNumTones];
    if (use_bitload && rx_bits_per_tone) {
        std::memcpy(active_bits, rx_bits_per_tone, kDmtNumTones);
    } else {
        make_robust_profile(active_bits);
    }

    size_t bits_per_sym = 0;
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        bits_per_sym += active_bits[tbl.data_tones[i]];
    }
    if (bits_per_sym == 0) return res;

    const FecRate fec_rate = select_fec_rate(use_bitload, bits_per_sym, payload_len);
    const size_t total_frame_bytes = payload_len + 2; // payload + CRC16
    const size_t total_coded_bits = fec_coded_bit_count(total_frame_bytes, fec_rate);
    const size_t data_syms = (total_coded_bits + bits_per_sym - 1) / bits_per_sym;

    // 5. Demodulate Data Symbols into soft LLRs [-127..+127] using hardware FPU in SRAM.
    const size_t soft_llr_need = data_syms * bits_per_sym;
    if (soft_llr_need > PhyWorkspace::kMaxSoftLlrs) { res.fail_stage = 4; return res; }
    int8_t* soft_llrs = ws.rx.soft_llrs;

    float tone_llr_scale[kDmtNumTones] = {};
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        size_t k = tbl.data_tones[i];
        uint8_t nb = active_bits[k];
        float w = std::clamp(tone_weight[k] * 1.25f, 0.02f, 1.0f);
        float base = (nb == 1) ? 96.0f : (nb == 2) ? 120.0f : (nb == 4) ? 160.0f : 220.0f;
        tone_llr_scale[k] = base * w;
    }

    float last_slope = slope0;
    if (!demod_data_symbols_f32_ram(samples_q12, count, d_sync, data_syms, tbl.twiddle_f,
                                    eq_re, eq_im, use_pilot_b, filt_slope_rad,
                                    active_bits, tbl.data_tones, tone_llr_scale,
                                    total_coded_bits, soft_llrs, last_slope)) {
        res.fail_stage = 5;
        return res;
    }

    // 6. Soft-Decision Viterbi FEC Decode + CRC-16 Check (100% SRAM, zero heap allocations).
    uint32_t fec_corr = 0;
    uint8_t* decoded = ws.rx.decoded;
    const size_t dec_len = fec_decode_soft_into(
        soft_llrs, total_coded_bits, total_frame_bytes,
        decoded, PhyWorkspace::kMaxFrameWithCrc,
        ws.rx.fec_traceback, PhyWorkspace::kMaxFecSteps,
        &fec_corr, fec_rate);
    if (dec_len != total_frame_bytes) return res;

    uint16_t rx_crc = static_cast<uint16_t>(decoded[payload_len]) |
                      (static_cast<uint16_t>(decoded[payload_len + 1]) << 8);
    if (rx_crc != crc16_ccitt(decoded, payload_len)) { res.fail_stage = 6; return res; }

    if (data_syms >= 2) {
        float dslope = last_slope - slope0;
        float sym_span = static_cast<float>(data_syms * kDmtSymLen);
        float drift_rad_per_bin = dslope / (2.0f * kPi / static_cast<float>(kDmtN));
        res.clock_drift_ppm = std::clamp((drift_rad_per_bin / sym_span) * 1e6f, -500.0f, 500.0f);
    }
#else
    // Auto-scale Q12 RX samples into Q15 using integer preamble RMS (1 sqrt per burst, 0 float per sample).
    uint64_t sum_sq = 0;
    for (size_t m = 0; m < 2 * kDmtN; ++m) {
        int32_t v = samples_q12[d_sync + m];
        sum_sq += static_cast<uint64_t>(v * v);
    }
    float rms_q12 = std::max(std::sqrt(static_cast<float>(sum_sq) * (1.0f / static_cast<float>(2 * kDmtN))), 0.25f);
    // Original float gain: (v / 2048) * (18000 / ((rms_q12 / 2048) * 3.5)) = v * (18000 / (rms_q12 * 3.5)).
    const int32_t rx_gain_q8 = std::clamp<int32_t>(fast_lround((18000.0f * 256.0f) / (rms_q12 * 3.5f)), 1, 65536);

    // 3. Channel Estimation & Per-Tone SNR from the two preamble halves (runs once per burst).
    ComplexI32 y1[kDmtNumTones], y2[kDmtNumTones];
    rfft64_i32_ram(samples_q12 + d_sync, rx_gain_q8, tbl.twiddle, y1);
    rfft64_i32_ram(samples_q12 + d_sync + kDmtN, rx_gain_q8, tbl.twiddle, y2);

    int32_t eq_re_q22[kDmtNumTones] = {};
    int32_t eq_im_q22[kDmtNumTones] = {};
    float h_re[kDmtNumTones] = {};
    float h_im[kDmtNumTones] = {};
    float coherent_power = 0.0f, noise_power = 0.0f;
    float tone_sig[kDmtNumTones] = {};
    float tone_noise[kDmtNumTones] = {};
    float tone_weight[kDmtNumTones] = {};

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float avg_re = 0.5f * (static_cast<float>(y1[k].re) + static_cast<float>(y2[k].re));
        float avg_im = 0.5f * (static_cast<float>(y1[k].im) + static_cast<float>(y2[k].im));
        float dif_re = 0.5f * (static_cast<float>(y1[k].re) - static_cast<float>(y2[k].re));
        float dif_im = 0.5f * (static_cast<float>(y1[k].im) - static_cast<float>(y2[k].im));

        float sig_p = avg_re * avg_re + avg_im * avg_im;
        float noi_p = 2.0f * (dif_re * dif_re + dif_im * dif_im);
        // Cross-power of the repeated halves removes the expected bias
        // from uncorrelated noise in the averaged channel estimate.
        coherent_power += sig_p - 0.5f * noi_p;
        noise_power += noi_p;
        tone_sig[k] = sig_p;
        tone_noise[k] = std::max(noi_p, 1.0f);

        float x_re = static_cast<float>(tbl.sync_freq[k].re) / static_cast<float>(kQ15ToneAmp);
        float x_im = static_cast<float>(tbl.sync_freq[k].im) / static_cast<float>(kQ15ToneAmp);
        h_re[k] = avg_re * x_re + avg_im * x_im;
        h_im[k] = avg_im * x_re - avg_re * x_im;
        tone_weight[k] = sig_p;
    }

    // Undo RX gain and 4x rfft64_i32_ram scaling vs 1/64 FFT to compare with ref_bin.
    const float counts_per_bin = 64.0f / static_cast<float>(rx_gain_q8);
    constexpr float ref_bin = kQ15ToneAmp * float(kIfftGainNum) / (kIfftGainDen * kDmtN * 16);
    constexpr float ref_power = (kDmtLastTone - kDmtFirstTone + 1) * ref_bin * ref_bin;
    const float power_ratio = coherent_power * counts_per_bin * counts_per_bin / ref_power;
    res.attenuation_db = -fast_10log10(std::max(power_ratio, 1e-6f));
    res.preamble_noise_mv = std::sqrt(2.0f * noise_power) * counts_per_bin * (3300.0f / 4095.0f);

    // Light 3-tap smoothing of noise power across adjacent tones for stable per-tone SNR.
    float snr_sum_db = 0.0f;
    size_t snr_cnt = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float n_smooth = tone_noise[k];
        if (k > kDmtFirstTone && k < kDmtLastTone) {
            n_smooth = 0.5f * tone_noise[k] + 0.25f * tone_noise[k - 1] + 0.25f * tone_noise[k + 1];
        }
        float snr_lin = tone_sig[k] / std::max(n_smooth, 1.0f);
        float snr_db = fast_10log10(std::max(snr_lin, 0.01f));
        snr_db = std::clamp(snr_db, 0.0f, 45.0f);
        res.snr_per_tone_db[k] = snr_db;
        res.snr_per_tone_q2[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround(snr_db * 4.0f), 0, 255));
        snr_sum_db += snr_db;
        ++snr_cnt;
    }
    res.snr_db = snr_cnt ? (snr_sum_db / static_cast<float>(snr_cnt)) : 0.0f;

    // 1-tap ZF equalizer stored in Q22 (int32_t): Y[k] * E_q22[k] >> 10 -> Q12 (4096 == 1.0).
    smooth_channel_estimate(h_re, h_im, tone_noise, res.snr_db);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float denom = h_re[k] * h_re[k] + h_im[k] * h_im[k] + 16.0f;
        eq_re_q22[k] = fast_lround(( h_re[k] / denom) * 4194304.0f);
        eq_im_q22[k] = fast_lround((-h_im[k] / denom) * 4194304.0f);
    }

    // Normalize tone weights to Q10 [0..1024] for integer MRC header & LLR weighting.
    float max_w = 1.0f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (tone_weight[k] > max_w) max_w = tone_weight[k];
    }
    int32_t tone_weight_q10[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        tone_weight[k] /= max_w;
        tone_weight_q10[k] = fast_lround(tone_weight[k] * 1024.0f);
        float db = fast_10log10(std::max(tone_weight[k], 1e-4f));
        res.spectrum[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround((db + 36.0f) * (240.0f / 36.0f)), 0, 240));
    }

    const bool use_pilot_b = (res.snr_per_tone_db[kDmtPilotToneB] >= 6.0f && tone_weight[kDmtPilotToneB] >= 0.08f);

    // 4. Demodulate Symbols 0 & 1 (2x Time+Frequency-Diverse Low-Frequency BPSK Header with MRC).
    int32_t filt_slope_q19 = 0; // Q19 angle per tone bin (524288 == pi rad/bin)
    int32_t z0_re[kDmtNumTones], z0_im[kDmtNumTones];
    int32_t z1_re[kDmtNumTones], z1_im[kDmtNumTones];
    int32_t slope0 = 0, slope1 = 0;
    if (!demod_symbol_q12_ram(samples_q12, count, d_sync, 0, rx_gain_q8, tbl.twiddle,
                              eq_re_q22, eq_im_q22, use_pilot_b, filt_slope_q19,
                              z0_re, z0_im, slope0)) { res.fail_stage = 5; return res; }
    if (!demod_symbol_q12_ram(samples_q12, count, d_sync, 1, rx_gain_q8, tbl.twiddle,
                              eq_re_q22, eq_im_q22, use_pilot_b, filt_slope_q19,
                              z1_re, z1_im, slope1)) { res.fail_stage = 5; return res; }

    uint16_t hdr14 = 0;
    for (size_t i = 0; i < 14; ++i) {
        size_t k0 = tbl.data_tones[i];
        size_t k1 = tbl.data_tones[13 - i];
        int32_t comb = tone_weight_q10[k0] * z0_re[k0] + tone_weight_q10[k1] * z1_re[k1];
        if (comb >= 0) hdr14 |= static_cast<uint16_t>(1u << i);
    }

    uint16_t hdr11 = hdr14 & 0x7FFu;
    uint8_t hdr_crc = static_cast<uint8_t>((hdr14 >> 11) & 0x07u);
    if (hdr_crc != crc3_header(hdr11)) { res.fail_stage = 3; return res; }

    const size_t payload_len = static_cast<size_t>(hdr11 & 0x3FFu) + 1;
    const bool use_bitload = (hdr11 & 0x400u) != 0;
    if (payload_len == 0 || payload_len > kMaxFrameBytes) { res.fail_stage = 4; return res; }

    uint8_t active_bits[kDmtNumTones];
    if (use_bitload && rx_bits_per_tone) {
        std::memcpy(active_bits, rx_bits_per_tone, kDmtNumTones);
    } else {
        make_robust_profile(active_bits);
    }

    size_t bits_per_sym = 0;
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        bits_per_sym += active_bits[tbl.data_tones[i]];
    }
    if (bits_per_sym == 0) return res;

    const FecRate fec_rate = select_fec_rate(use_bitload, bits_per_sym, payload_len);
    const size_t total_frame_bytes = payload_len + 2; // payload + CRC16
    const size_t total_coded_bits = fec_coded_bit_count(total_frame_bytes, fec_rate);
    const size_t data_syms = (total_coded_bits + bits_per_sym - 1) / bits_per_sym;

    // 5. Demodulate Data Symbols into soft LLRs [-127..+127] using pure integer Q12 math in SRAM.
    const size_t soft_llr_need = data_syms * bits_per_sym;
    if (soft_llr_need > PhyWorkspace::kMaxSoftLlrs) { res.fail_stage = 4; return res; }
    int8_t* soft_llrs = ws.rx.soft_llrs;

    // Precompute integer LLR scale per tone once before the symbol loop.
    int32_t tone_llr_scale[kDmtNumTones] = {};
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        size_t k = tbl.data_tones[i];
        uint8_t nb = active_bits[k];
        float w = std::clamp(tone_weight[k] * 1.25f, 0.02f, 1.0f);
        float base = (nb == 1) ? 96.0f : (nb == 2) ? 120.0f : (nb == 4) ? 160.0f : 220.0f;
        tone_llr_scale[k] = fast_lround(base * w);
    }

    int32_t last_slope = slope0;
    if (!demod_data_symbols_ram(samples_q12, count, d_sync, data_syms, rx_gain_q8, tbl.twiddle,
                                eq_re_q22, eq_im_q22, use_pilot_b, filt_slope_q19,
                                active_bits, tbl.data_tones, tone_llr_scale,
                                total_coded_bits, soft_llrs, last_slope)) {
        res.fail_stage = 5;
        return res;
    }

    // 6. Soft-Decision Viterbi FEC Decode + CRC-16 Check (100% SRAM, zero heap allocations).
    uint32_t fec_corr = 0;
    uint8_t* decoded = ws.rx.decoded;
    const size_t dec_len = fec_decode_soft_into(
        soft_llrs, total_coded_bits, total_frame_bytes,
        decoded, PhyWorkspace::kMaxFrameWithCrc,
        ws.rx.fec_traceback, PhyWorkspace::kMaxFecSteps,
        &fec_corr, fec_rate);
    if (dec_len != total_frame_bytes) return res;

    uint16_t rx_crc = static_cast<uint16_t>(decoded[payload_len]) |
                      (static_cast<uint16_t>(decoded[payload_len + 1]) << 8);
    if (rx_crc != crc16_ccitt(decoded, payload_len)) { res.fail_stage = 6; return res; }

    // Estimate clock drift (ppm) from pilot phase slope growth over the burst.
    if (data_syms >= 2) {
        float dslope = static_cast<float>(last_slope - slope0) * (kPi / 524288.0f);
        float sym_span = static_cast<float>(data_syms * kDmtSymLen);
        float drift_rad_per_bin = dslope / (2.0f * kPi / static_cast<float>(kDmtN));
        res.clock_drift_ppm = std::clamp((drift_rad_per_bin / sym_span) * 1e6f, -500.0f, 500.0f);
    }
#endif // !SPLDSL_USE_FPU_DSP

    res.valid = true;
    res.used_bitload = use_bitload;
    res.payload = decoded;
    res.payload_len = payload_len;
    res.fec_corrected = fec_corr;
    return res;
}

DmtRxResult PhyDmt::demodulate_q12(const int16_t* samples_q12, size_t count,
                                   const uint8_t rx_bits_per_tone[kDmtNumTones],
                                   size_t max_sync_offset) {
    auto ws = std::make_unique<PhyWorkspace>();
    DmtRxView view = demodulate_q12(samples_q12, count, rx_bits_per_tone, *ws, max_sync_offset);
    DmtRxResult res;
    res.valid = view.valid;
    res.used_bitload = view.used_bitload;
    res.fail_stage = view.fail_stage;
    if (view.payload && view.payload_len > 0) {
        res.payload.assign(view.payload, view.payload + view.payload_len);
    }
    res.snr_db = view.snr_db;
    res.attenuation_db = view.attenuation_db;
    res.preamble_noise_mv = view.preamble_noise_mv;
    res.clock_drift_ppm = view.clock_drift_ppm;
    res.fec_corrected = view.fec_corrected;
    std::memcpy(res.snr_per_tone_db, view.snr_per_tone_db, sizeof(res.snr_per_tone_db));
    std::memcpy(res.snr_per_tone_q2, view.snr_per_tone_q2, sizeof(res.snr_per_tone_q2));
    return res;
}

bool SPLDSL_RAM_FUNC(DmtStreamRx::begin)(const int16_t* q12, size_t avail,
                                         const uint8_t rx_bits_per_tone[kDmtNumTones],
                                         size_t max_sync_offset) {
    // Need enough samples for max sync offset + preamble + 2-symbol BPSK header.
    const size_t min_search = (max_sync_offset == SIZE_MAX ? 64u : (max_sync_offset + 64u));
    const size_t min_need = min_search + 2 * kDmtN + 2 * kDmtSymLen;
    if (!q12 || avail < min_need) return false;

    const auto& tbl = tables();
    const size_t max_d = std::min(avail - 2 * kDmtN - 2 * kDmtSymLen, min_search);
    int16_t sync_q10[kDmtN];
    int64_t sync_energy = 0;
    for (size_t m = 0; m < kDmtN; ++m) {
        sync_q10[m] = static_cast<int16_t>(tbl.sync_time[m] >> 5);
        sync_energy += static_cast<int64_t>(sync_q10[m]) * sync_q10[m];
    }

    size_t d_fine = 0;
    if (!find_dmt_sync_q12(q12, max_d, sync_q10, sync_energy, d_fine)) {
        state_ = State::Failed;
        fail_stage_ = 2;
        return true;
    }

    d_sync_ = (d_fine >= 2) ? (d_fine - 2) : 0;
    if (d_sync_ + 2 * kDmtN + 2 * kDmtSymLen > avail) return false;

    std::memset(spectrum_, 0, sizeof(spectrum_));

#if SPLDSL_USE_FPU_DSP
    ComplexF32 y1[kDmtNumTones], y2[kDmtNumTones];
    rfft64_f32_ram(q12 + d_sync_, tbl.twiddle_f, y1);
    rfft64_f32_ram(q12 + d_sync_ + kDmtN, tbl.twiddle_f, y2);

    float h_re[kDmtNumTones] = {};
    float h_im[kDmtNumTones] = {};
    float coherent_power = 0.0f, noise_power = 0.0f;
    float tone_sig[kDmtNumTones] = {};
    float tone_noise[kDmtNumTones] = {};
    float tone_weight[kDmtNumTones] = {};

    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float avg_re = 0.5f * (y1[k].re + y2[k].re);
        const float avg_im = 0.5f * (y1[k].im + y2[k].im);
        const float dif_re = 0.5f * (y1[k].re - y2[k].re);
        const float dif_im = 0.5f * (y1[k].im - y2[k].im);

        const float sig_p = avg_re * avg_re + avg_im * avg_im;
        const float noi_p = 2.0f * (dif_re * dif_re + dif_im * dif_im);
        coherent_power += sig_p - 0.5f * noi_p;
        noise_power += noi_p;
        tone_sig[k] = sig_p;
        tone_noise[k] = std::max(noi_p, 1e-6f);

        const float x_re = static_cast<float>(tbl.sync_freq[k].re) * (1.0f / static_cast<float>(kQ15ToneAmp));
        const float x_im = static_cast<float>(tbl.sync_freq[k].im) * (1.0f / static_cast<float>(kQ15ToneAmp));
        h_re[k] = avg_re * x_re + avg_im * x_im;
        h_im[k] = avg_im * x_re - avg_re * x_im;
        tone_weight[k] = sig_p;
    }

    constexpr float ref_bin = kQ15ToneAmp * float(kIfftGainNum) / (kIfftGainDen * kDmtN * 16);
    constexpr float ref_power = (kDmtLastTone - kDmtFirstTone + 1) * ref_bin * ref_bin;
    attenuation_db_ = -fast_10log10(std::max(coherent_power / ref_power, 1e-6f));
    preamble_noise_mv_ = std::sqrt(2.0f * noise_power) * (3300.0f / 4095.0f);

    float snr_sum = 0.0f;
    size_t snr_cnt = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float n_smooth = tone_noise[k];
        if (k > kDmtFirstTone && k < kDmtLastTone) {
            n_smooth = 0.5f * tone_noise[k] + 0.25f * tone_noise[k - 1] + 0.25f * tone_noise[k + 1];
        }
        float snr_db = std::clamp(fast_10log10(std::max(tone_sig[k] / std::max(n_smooth, 1e-6f), 0.01f)), 0.0f, 45.0f);
        snr_per_tone_db_[k] = snr_db;
        snr_per_tone_q2_[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround(snr_db * 4.0f), 0, 255));
        snr_sum += snr_db;
        ++snr_cnt;
    }
    snr_db_ = snr_cnt ? (snr_sum / static_cast<float>(snr_cnt)) : 0.0f;

    smooth_channel_estimate(h_re, h_im, tone_noise, snr_db_);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        const float denom = h_re[k] * h_re[k] + h_im[k] * h_im[k] + 1e-4f;
        eq_re_[k] =  h_re[k] / denom;
        eq_im_[k] = -h_im[k] / denom;
    }

    float max_w = 1e-6f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (tone_weight[k] > max_w) max_w = tone_weight[k];
    }
    const float inv_max_w = 1.0f / max_w;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        tone_weight[k] *= inv_max_w;
        float db = fast_10log10(std::max(tone_weight[k], 1e-4f));
        spectrum_[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround((db + 36.0f) * (240.0f / 36.0f)), 0, 240));
    }

    use_pilot_b_ = (snr_per_tone_db_[kDmtPilotToneB] >= 6.0f && tone_weight[kDmtPilotToneB] >= 0.08f);
    filt_slope_rad_ = 0.0f;
    float z0_re[kDmtNumTones], z0_im[kDmtNumTones], z1_re[kDmtNumTones], z1_im[kDmtNumTones];
    float slope1 = 0.0f;
    if (!demod_symbol_f32_ram(q12, avail, d_sync_, 0, tbl.twiddle_f, eq_re_, eq_im_, use_pilot_b_, filt_slope_rad_, z0_re, z0_im, slope0_) ||
        !demod_symbol_f32_ram(q12, avail, d_sync_, 1, tbl.twiddle_f, eq_re_, eq_im_, use_pilot_b_, filt_slope_rad_, z1_re, z1_im, slope1)) {
        state_ = State::Failed;
        fail_stage_ = 5;
        return true;
    }

    uint16_t hdr14 = 0;
    for (size_t i = 0; i < 14; ++i) {
        size_t k0 = tbl.data_tones[i];
        size_t k1 = tbl.data_tones[13 - i];
        if (tone_weight[k0] * z0_re[k0] + tone_weight[k1] * z1_re[k1] >= 0.0f) {
            hdr14 |= static_cast<uint16_t>(1u << i);
        }
    }
#else
    uint64_t sum_sq = 0;
    for (size_t m = 0; m < 2 * kDmtN; ++m) {
        int32_t v = q12[d_sync_ + m];
        sum_sq += static_cast<uint64_t>(v * v);
    }
    float rms_q12 = std::max(std::sqrt(static_cast<float>(sum_sq) * (1.0f / static_cast<float>(2 * kDmtN))), 0.25f);
    rx_gain_q8_ = std::clamp<int32_t>(fast_lround((18000.0f * 256.0f) / (rms_q12 * 3.5f)), 1, 65536);

    ComplexI32 y1[kDmtNumTones], y2[kDmtNumTones];
    rfft64_i32_ram(q12 + d_sync_, rx_gain_q8_, tbl.twiddle, y1);
    rfft64_i32_ram(q12 + d_sync_ + kDmtN, rx_gain_q8_, tbl.twiddle, y2);

    float h_re[kDmtNumTones] = {};
    float h_im[kDmtNumTones] = {};
    float coherent_power = 0.0f, noise_power = 0.0f;
    float tone_sig[kDmtNumTones] = {};
    float tone_noise[kDmtNumTones] = {};
    float tone_weight[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float avg_re = 0.5f * (static_cast<float>(y1[k].re) + static_cast<float>(y2[k].re));
        float avg_im = 0.5f * (static_cast<float>(y1[k].im) + static_cast<float>(y2[k].im));
        float dif_re = 0.5f * (static_cast<float>(y1[k].re) - static_cast<float>(y2[k].re));
        float dif_im = 0.5f * (static_cast<float>(y1[k].im) - static_cast<float>(y2[k].im));
        float sig_p = avg_re * avg_re + avg_im * avg_im;
        float noi_p = 2.0f * (dif_re * dif_re + dif_im * dif_im);
        coherent_power += sig_p - 0.5f * noi_p;
        noise_power += noi_p;
        tone_sig[k] = sig_p;
        tone_noise[k] = std::max(noi_p, 1.0f);

        float x_re = static_cast<float>(tbl.sync_freq[k].re) * (1.0f / static_cast<float>(kQ15ToneAmp));
        float x_im = static_cast<float>(tbl.sync_freq[k].im) * (1.0f / static_cast<float>(kQ15ToneAmp));
        h_re[k] = avg_re * x_re + avg_im * x_im;
        h_im[k] = avg_im * x_re - avg_re * x_im;
        tone_weight[k] = sig_p;
    }

    constexpr float ref_bin = kQ15ToneAmp * float(kIfftGainNum) / (kIfftGainDen * kDmtN * 16);
    constexpr float ref_power = (kDmtLastTone - kDmtFirstTone + 1) * ref_bin * ref_bin;
    float counts_per_bin = 64.0f / float(rx_gain_q8_);
    attenuation_db_ = -fast_10log10(std::max((coherent_power * counts_per_bin * counts_per_bin) / ref_power, 1e-6f));
    preamble_noise_mv_ = std::sqrt(2.0f * noise_power) * counts_per_bin * (3300.0f / 4095.0f);

    float snr_sum = 0.0f;
    size_t snr_cnt = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float n_smooth = tone_noise[k];
        if (k > kDmtFirstTone && k < kDmtLastTone) {
            n_smooth = 0.5f * tone_noise[k] + 0.25f * tone_noise[k - 1] + 0.25f * tone_noise[k + 1];
        }
        float snr_db = std::clamp(fast_10log10(std::max(tone_sig[k] / std::max(n_smooth, 1.0f), 0.01f)), 0.0f, 45.0f);
        snr_per_tone_db_[k] = snr_db;
        snr_per_tone_q2_[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround(snr_db * 4.0f), 0, 255));
        snr_sum += snr_db;
        ++snr_cnt;
    }
    snr_db_ = snr_cnt ? (snr_sum / static_cast<float>(snr_cnt)) : 0.0f;

    smooth_channel_estimate(h_re, h_im, tone_noise, snr_db_);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        float denom = h_re[k] * h_re[k] + h_im[k] * h_im[k] + 16.0f;
        eq_re_q22_[k] = fast_lround(( h_re[k] / denom) * 4194304.0f);
        eq_im_q22_[k] = fast_lround((-h_im[k] / denom) * 4194304.0f);
    }

    float max_w = 1.0f;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (tone_weight[k] > max_w) max_w = tone_weight[k];
    }
    int32_t tone_weight_q10[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        tone_weight[k] /= max_w;
        tone_weight_q10[k] = fast_lround(tone_weight[k] * 1024.0f);
        float db = fast_10log10(std::max(tone_weight[k], 1e-4f));
        spectrum_[k] = static_cast<uint8_t>(std::clamp<int32_t>(fast_lround((db + 36.0f) * (240.0f / 36.0f)), 0, 240));
    }

    use_pilot_b_ = (snr_per_tone_db_[kDmtPilotToneB] >= 6.0f && tone_weight[kDmtPilotToneB] >= 0.08f);
    filt_slope_q19_ = 0;
    int32_t z0_re[kDmtNumTones], z0_im[kDmtNumTones], z1_re[kDmtNumTones], z1_im[kDmtNumTones];
    int32_t slope1 = 0;
    if (!demod_symbol_q12_ram(q12, avail, d_sync_, 0, rx_gain_q8_, tbl.twiddle, eq_re_q22_, eq_im_q22_, use_pilot_b_, filt_slope_q19_, z0_re, z0_im, slope0_) ||
        !demod_symbol_q12_ram(q12, avail, d_sync_, 1, rx_gain_q8_, tbl.twiddle, eq_re_q22_, eq_im_q22_, use_pilot_b_, filt_slope_q19_, z1_re, z1_im, slope1)) {
        state_ = State::Failed;
        fail_stage_ = 5;
        return true;
    }

    uint16_t hdr14 = 0;
    for (size_t i = 0; i < 14; ++i) {
        size_t k0 = tbl.data_tones[i];
        size_t k1 = tbl.data_tones[13 - i];
        if (tone_weight_q10[k0] * z0_re[k0] + tone_weight_q10[k1] * z1_re[k1] >= 0) {
            hdr14 |= static_cast<uint16_t>(1u << i);
        }
    }
#endif

    uint16_t hdr11 = hdr14 & 0x7FFu;
    uint8_t hdr_crc = static_cast<uint8_t>((hdr14 >> 11) & 0x07u);
    if (hdr_crc != crc3_header(hdr11)) {
        state_ = State::Failed;
        fail_stage_ = 3;
        return true;
    }

    payload_len_ = static_cast<size_t>(hdr11 & 0x3FFu) + 1;
    use_bitload_ = (hdr11 & 0x400u) != 0;
    if (payload_len_ == 0 || payload_len_ > kMaxFrameBytes) {
        state_ = State::Failed;
        fail_stage_ = 4;
        return true;
    }

    if (use_bitload_ && rx_bits_per_tone) {
        std::memcpy(active_bits_, rx_bits_per_tone, kDmtNumTones);
    } else {
        PhyDmt::make_robust_profile(active_bits_);
    }

    size_t bits_per_sym = 0;
    for (size_t i = 0; i < kDmtDataTones; ++i) {
        bits_per_sym += active_bits_[tbl.data_tones[i]];
    }
    if (bits_per_sym == 0) {
        state_ = State::Failed;
        fail_stage_ = 4;
        return true;
    }

    fec_rate_ = PhyDmt::select_fec_rate(use_bitload_, bits_per_sym, payload_len_);
    total_frame_bytes_ = payload_len_ + 2;
    total_coded_bits_ = fec_coded_bit_count(total_frame_bytes_, fec_rate_);
    data_syms_ = (total_coded_bits_ + bits_per_sym - 1) / bits_per_sym;
    if (data_syms_ * bits_per_sym > PhyWorkspace::kMaxSoftLlrs) {
        state_ = State::Failed;
        fail_stage_ = 4;
        return true;
    }

    for (size_t i = 0; i < kDmtDataTones; ++i) {
        size_t k = tbl.data_tones[i];
        uint8_t nb = active_bits_[k];
        float w = std::clamp(tone_weight[k] * 1.25f, 0.02f, 1.0f);
        float base = (nb == 1) ? 96.0f : (nb == 2) ? 120.0f : (nb == 4) ? 160.0f : 220.0f;
#if SPLDSL_USE_FPU_DSP
        tone_llr_scale_[k] = base * w;
#else
        tone_llr_scale_[k] = fast_lround(base * w);
#endif
    }

    sym_idx_ = 0;
    llr_pos_ = 0;
    last_slope_ = slope0_;
    expected_end_ = d_sync_ + 2 * kDmtN + (2 + data_syms_) * kDmtSymLen + 8;
    state_ = (data_syms_ == 0) ? State::Ready : State::Data;
    return true;
}

size_t SPLDSL_RAM_FUNC(DmtStreamRx::step_symbols)(const int16_t* q12, size_t avail,
                                                  PhyWorkspace& ws, size_t max_syms) {
    if (state_ != State::Data || !q12) return 0;
    const auto& tbl = tables();
    size_t done = 0;
    int8_t* dst = ws.rx.soft_llrs + llr_pos_;

#if SPLDSL_USE_FPU_DSP
    constexpr float kThresh16 = 2.0f * kInvSqrt10;
    constexpr float kT4_64    = 4.0f * kInvSqrt42;
    constexpr float kT2_64    = 2.0f * kInvSqrt42;
    float z_re[kDmtNumTones], z_im[kDmtNumTones];
    while (sym_idx_ < data_syms_ && done < max_syms) {
        const size_t sym_off = d_sync_ + 2 * kDmtN + (sym_idx_ + 2) * kDmtSymLen + kDmtCp;
        if (sym_off + kDmtN > avail) break;
        float slope_s = 0.0f;
        if (!demod_symbol_f32_ram(q12, avail, d_sync_, sym_idx_ + 2, tbl.twiddle_f,
                                  eq_re_, eq_im_, use_pilot_b_, filt_slope_rad_,
                                  z_re, z_im, slope_s)) {
            state_ = State::Failed;
            fail_stage_ = 5;
            return done;
        }
        last_slope_ = slope_s;
        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = tbl.data_tones[i];
            uint8_t nb = active_bits_[k];
            if (nb == 0) continue;
            const float sc = tone_llr_scale_[k];
            const float xr = z_re[k], xi = z_im[k];
            if (nb == 1) {
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
            } else if (nb == 2) {
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
            } else if (nb == 4) {
                const float axr = std::fabs(xr), axi = std::fabs(xi);
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround((kThresh16 - axr) * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
                *dst++ = clamp_llr_i32(fast_lround((kThresh16 - axi) * sc));
            } else if (nb == 6) {
                const float axr = std::fabs(xr), axi = std::fabs(xi);
                const float dr = std::fabs(axr - kT4_64), di = std::fabs(axi - kT4_64);
                *dst++ = clamp_llr_i32(fast_lround(xr * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT4_64 - axr) * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT2_64 - dr) * sc));
                *dst++ = clamp_llr_i32(fast_lround(xi * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT4_64 - axi) * sc));
                *dst++ = clamp_llr_i32(fast_lround((kT2_64 - di) * sc));
            }
        }
        ++sym_idx_;
        ++done;
    }
#else
    constexpr int32_t kThresh16Q12 = 2591;
    constexpr int32_t kT4_64Q12    = 2528;
    constexpr int32_t kT2_64Q12    = 1264;
    int32_t z_re[kDmtNumTones], z_im[kDmtNumTones];
    while (sym_idx_ < data_syms_ && done < max_syms) {
        const size_t sym_off = d_sync_ + 2 * kDmtN + (sym_idx_ + 2) * kDmtSymLen + kDmtCp;
        if (sym_off + kDmtN > avail) break;
        int32_t slope_s = 0;
        if (!demod_symbol_q12_ram(q12, avail, d_sync_, sym_idx_ + 2, rx_gain_q8_, tbl.twiddle,
                                  eq_re_q22_, eq_im_q22_, use_pilot_b_, filt_slope_q19_,
                                  z_re, z_im, slope_s)) {
            state_ = State::Failed;
            fail_stage_ = 5;
            return done;
        }
        last_slope_ = slope_s;
        for (size_t i = 0; i < kDmtDataTones; ++i) {
            size_t k = tbl.data_tones[i];
            uint8_t nb = active_bits_[k];
            if (nb == 0) continue;
            int32_t sc = tone_llr_scale_[k];
            int32_t xr = z_re[k], xi = z_im[k];
            if (nb == 1) {
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
            } else if (nb == 2) {
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
            } else if (nb == 4) {
                int32_t axr = (xr < 0) ? -xr : xr, axi = (xi < 0) ? -xi : xi;
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32(((kThresh16Q12 - axr) * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
                *dst++ = clamp_llr_i32(((kThresh16Q12 - axi) * sc) >> 12);
            } else if (nb == 6) {
                int32_t axr = (xr < 0) ? -xr : xr, axi = (xi < 0) ? -xi : xi;
                int32_t dr = axr - kT4_64Q12; if (dr < 0) dr = -dr;
                int32_t di = axi - kT4_64Q12; if (di < 0) di = -di;
                *dst++ = clamp_llr_i32((xr * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT4_64Q12 - axr) * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT2_64Q12 - dr) * sc) >> 12);
                *dst++ = clamp_llr_i32((xi * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT4_64Q12 - axi) * sc) >> 12);
                *dst++ = clamp_llr_i32(((kT2_64Q12 - di) * sc) >> 12);
            }
        }
        ++sym_idx_;
        ++done;
    }
#endif
    llr_pos_ = static_cast<size_t>(dst - ws.rx.soft_llrs);
    if (sym_idx_ >= data_syms_) state_ = State::Ready;
    return done;
}

DmtRxView SPLDSL_RAM_FUNC(DmtStreamRx::finalize)(PhyWorkspace& ws) {
    DmtRxView res;
    res.snr_db = snr_db_;
    res.attenuation_db = attenuation_db_;
    res.preamble_noise_mv = preamble_noise_mv_;
    std::memcpy(res.snr_per_tone_db, snr_per_tone_db_, sizeof(res.snr_per_tone_db));
    std::memcpy(res.snr_per_tone_q2, snr_per_tone_q2_, sizeof(res.snr_per_tone_q2));
    std::memcpy(res.spectrum, spectrum_, sizeof(res.spectrum));
    if (state_ != State::Ready) {
        res.fail_stage = fail_stage_ ? fail_stage_ : 5;
        state_ = State::Idle;
        return res;
    }

    int8_t* soft_llrs = ws.rx.soft_llrs;
    uint32_t scram = 0x7ACEu;
    for (size_t i = 0; i < total_coded_bits_; ++i) {
        if (prbs_bit(scram)) soft_llrs[i] = static_cast<int8_t>(-soft_llrs[i]);
    }

    uint32_t fec_corr = 0;
    uint8_t* decoded = ws.rx.decoded;
    const size_t dec_len = fec_decode_soft_into(
        soft_llrs, total_coded_bits_, total_frame_bytes_,
        decoded, PhyWorkspace::kMaxFrameWithCrc,
        ws.rx.fec_traceback, PhyWorkspace::kMaxFecSteps,
        &fec_corr, fec_rate_);
    state_ = State::Idle;
    if (dec_len != total_frame_bytes_) { res.fail_stage = 6; return res; }

    uint16_t rx_crc = static_cast<uint16_t>(decoded[payload_len_]) |
                      (static_cast<uint16_t>(decoded[payload_len_ + 1]) << 8);
    if (rx_crc != crc16_ccitt(decoded, payload_len_)) { res.fail_stage = 6; return res; }

    if (data_syms_ >= 2) {
#if SPLDSL_USE_FPU_DSP
        float dslope = last_slope_ - slope0_;
#else
        float dslope = static_cast<float>(last_slope_ - slope0_) * (kPi / 524288.0f);
#endif
        float sym_span = static_cast<float>(data_syms_ * kDmtSymLen);
        float drift_rad_per_bin = dslope / (2.0f * kPi / static_cast<float>(kDmtN));
        res.clock_drift_ppm = std::clamp((drift_rad_per_bin / sym_span) * 1e6f, -500.0f, 500.0f);
    }

    res.valid = true;
    res.used_bitload = use_bitload_;
    res.payload = decoded;
    res.payload_len = payload_len_;
    res.fec_corrected = fec_corr;
    return res;
}

} // namespace spldsl

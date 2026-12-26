#include "spldsl/phy_css.hpp"
#include "spldsl/fec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr int16_t kCssTxAmp = 28000; // Constant-envelope amplitude (~0.855 full-scale, +8 dB over DMT RMS)
constexpr size_t kCarrierNum = 5;    // f_c = (5 / 64) * 250 kHz = 19,531.25 Hz (band: 3.91 .. 35.16 kHz)
constexpr size_t kCarrierPeriod = 64;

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

inline uint8_t prbs_bit(uint32_t& state) {
    uint32_t bit = ((state >> 14) ^ (state >> 13)) & 1u;
    state = ((state << 1) | bit) & 0x7FFFu;
    return static_cast<uint8_t>(bit);
}

// Fast IEEE-754 log10*10 (dB) approximation (< 0.03 dB error).
inline float fast_10log10(float x) {
    if (x <= 1e-6f) return -60.0f;
    uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    float exp = static_cast<float>(static_cast<int32_t>(bits >> 23) - 127);
    bits = (bits & 0x007FFFFFu) | 0x3F800000u;
    float m;
    std::memcpy(&m, &bits, sizeof(bits));
    float log2x = exp + (-0.34484843f * m + 2.02466578f) * m - 1.67487759f;
    return 3.01029996f * log2x;
}

// 4-bit CRC (poly 0x03, non-zero init 0x0A) over 4-bit (len - 1) field.
uint8_t crc4_header(uint8_t val4) {
    uint8_t crc = 0x0Au ^ (val4 & 0x0Fu);
    for (int i = 0; i < 4; ++i) {
        if (crc & 0x08u) {
            crc = static_cast<uint8_t>(((crc << 1) ^ 0x03u) & 0x0Fu);
        } else {
            crc = static_cast<uint8_t>((crc << 1) & 0x0Fu);
        }
    }
    return crc;
}

// In-place 16-point complex Q15 radix-2 forward FFT (SRAM-resident on Pico).
static void SPLDSL_RAM_FUNC(fft16_q15_impl)(ComplexQ15 buf[PhyCss::kNumChips],
                                            const ComplexQ15 tw[PhyCss::kNumChips / 2]) {
    static constexpr uint8_t SPLDSL_RAM_DATA("css_bitrev") kBitRev16[16] = {
         0, 8, 4, 12, 2, 10, 6, 14,
         1, 9, 5, 13, 3, 11, 7, 15,
    };
    for (size_t i = 0; i < PhyCss::kNumChips; ++i) {
        size_t j = kBitRev16[i];
        if (i < j) std::swap(buf[i], buf[j]);
    }

    // Stage 1 (half = 1, W = 1)
    for (size_t base = 0; base < PhyCss::kNumChips; base += 2) {
        const int32_t ur = buf[base].re;
        const int32_t ui = buf[base].im;
        const int32_t vr = buf[base + 1].re;
        const int32_t vi = buf[base + 1].im;
        buf[base].re     = clamp_q15((ur + vr + 1) >> 1);
        buf[base].im     = clamp_q15((ui + vi + 1) >> 1);
        buf[base + 1].re = clamp_q15((ur - vr + 1) >> 1);
        buf[base + 1].im = clamp_q15((ui - vi + 1) >> 1);
    }

    // Stage 2 (half = 2, W = 1 and W = -j)
    for (size_t base = 0; base < PhyCss::kNumChips; base += 4) {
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
        {
            const int32_t ur = buf[base + 1].re;
            const int32_t ui = buf[base + 1].im;
            const int32_t vr = static_cast<int32_t>(buf[base + 3].im);
            const int32_t vi = -static_cast<int32_t>(buf[base + 3].re);
            buf[base + 1].re = clamp_q15((ur + vr + 1) >> 1);
            buf[base + 1].im = clamp_q15((ui + vi + 1) >> 1);
            buf[base + 3].re = clamp_q15((ur - vr + 1) >> 1);
            buf[base + 3].im = clamp_q15((ui - vi + 1) >> 1);
        }
    }

    // Stages 3..4 (half = 4, 8)
    size_t tw_stride = PhyCss::kNumChips / 8;
    for (size_t half = 4; half < PhyCss::kNumChips; half <<= 1, tw_stride >>= 1) {
        const size_t step = half << 1;
        for (size_t base = 0; base < PhyCss::kNumChips; base += step) {
            for (size_t k = 0; k < half; ++k) {
                const ComplexQ15& w = tw[k * tw_stride];
                const int32_t wr = w.re;
                const int32_t wi = w.im;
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

struct CssTables {
    ComplexQ15 twiddle16[PhyCss::kNumChips / 2];
    int16_t carrier_re[kCarrierPeriod];        // Q15 cos(2*pi*9*n/64)
    int16_t carrier_im[kCarrierPeriod];        // Q15 sin(2*pi*9*n/64)
    int16_t base_up_re[PhyCss::kSymSamples];   // Q15 cos(phi_up(n))
    int16_t base_up_im[PhyCss::kSymSamples];   // Q15 sin(phi_up(n))
    // 32-chip conjugate base up-chirp for post-decimation dechirping (Q15):
    // chip_dechirp[c] = exp(-j * phi_up(4*c + 1.5))
    int16_t chip_dechirp_re[PhyCss::kNumChips];
    int16_t chip_dechirp_im[PhyCss::kNumChips];
    // Full-rate conjugate reference templates for RX sync (Q10, [-1024..+1024]):
    // up_ref[n]   = exp(-j * (w_c * n + phi_up(n)))
    // down_ref[n] = exp(-j * (w_c * n - phi_up(n)))
    int16_t up_ref_re_q10[PhyCss::kSymSamples];
    int16_t up_ref_im_q10[PhyCss::kSymSamples];
    int16_t down_ref_re_q10[PhyCss::kSymSamples];
    int16_t down_ref_im_q10[PhyCss::kSymSamples];

    CssTables() {
        for (size_t k = 0; k < PhyCss::kNumChips / 2; ++k) {
            float ang = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(PhyCss::kNumChips);
            twiddle16[k].re = clamp_q15(static_cast<int32_t>(std::lround(std::cos(ang) * 32767.0f)));
            twiddle16[k].im = clamp_q15(static_cast<int32_t>(std::lround(-std::sin(ang) * 32767.0f)));
        }
        for (size_t n = 0; n < kCarrierPeriod; ++n) {
            float ang = 2.0f * kPi * static_cast<float>(kCarrierNum * n) / static_cast<float>(kCarrierPeriod);
            carrier_re[n] = clamp_q15(static_cast<int32_t>(std::lround(std::cos(ang) * 32767.0f)));
            carrier_im[n] = clamp_q15(static_cast<int32_t>(std::lround(std::sin(ang) * 32767.0f)));
        }
        for (size_t n = 0; n < PhyCss::kSymSamples; ++n) {
            float u = static_cast<float>(n) / static_cast<float>(PhyCss::kSymSamples);
            float phi_up = kPi * static_cast<float>(PhyCss::kNumChips) * (u * u - u);
            base_up_re[n] = clamp_q15(static_cast<int32_t>(std::lround(std::cos(phi_up) * 32767.0f)));
            base_up_im[n] = clamp_q15(static_cast<int32_t>(std::lround(std::sin(phi_up) * 32767.0f)));

            float wc_n = 2.0f * kPi * static_cast<float>(kCarrierNum * n) / static_cast<float>(kCarrierPeriod);
            float ang_up = -(wc_n + phi_up);
            float ang_dn = -(wc_n - phi_up);
            up_ref_re_q10[n] = static_cast<int16_t>(std::lround(std::cos(ang_up) * 1024.0f));
            up_ref_im_q10[n] = static_cast<int16_t>(std::lround(std::sin(ang_up) * 1024.0f));
            down_ref_re_q10[n] = static_cast<int16_t>(std::lround(std::cos(ang_dn) * 1024.0f));
            down_ref_im_q10[n] = static_cast<int16_t>(std::lround(std::sin(ang_dn) * 1024.0f));
        }
        for (size_t c = 0; c < PhyCss::kNumChips; ++c) {
            // Zero-phase 5-tap LPF is centered at exact chip sample n = 4*c (zero wraparound phase jump!)
            float u = static_cast<float>(c * PhyCss::kDecim) / static_cast<float>(PhyCss::kSymSamples);
            float phi_up = kPi * static_cast<float>(PhyCss::kNumChips) * (u * u - u);
            chip_dechirp_re[c] = clamp_q15(static_cast<int32_t>(std::lround(std::cos(-phi_up) * 32767.0f)));
            chip_dechirp_im[c] = clamp_q15(static_cast<int32_t>(std::lround(std::sin(-phi_up) * 32767.0f)));
        }
    }
};

const CssTables& css_tables() {
    static const CssTables t;
    return t;
}

// Synthesize one 128-sample chirp symbol into `dst`:
// `down_chirp=false` -> cyclic-shifted up-chirp for `sym` in [0..31].
// `down_chirp=true`  -> base down-chirp (sync marker).
static void SPLDSL_RAM_FUNC(synth_css_symbol)(const CssTables& t, uint8_t sym, bool down_chirp, int16_t* dst) {
    const size_t shift = (static_cast<size_t>(sym) & (PhyCss::kNumChips - 1)) * PhyCss::kDecim;
    for (size_t n = 0; n < PhyCss::kSymSamples; ++n) {
        const size_t cn = n & (kCarrierPeriod - 1);
        const int32_t cr = t.carrier_re[cn];
        const int32_t ci = t.carrier_im[cn];
        int32_t v;
        if (!down_chirp) {
            const size_t idx = (n + shift) & (PhyCss::kSymSamples - 1);
            // Re( (cr + j*ci) * (br + j*bi) ) = cr*br - ci*bi
            v = (cr * t.base_up_re[idx] - ci * t.base_up_im[idx]) >> 15;
        } else {
            // Down-chirp uses conjugate baseband chirp (br - j*bi) -> cr*br + ci*bi
            v = (cr * t.base_up_re[n] + ci * t.base_up_im[n]) >> 15;
        }
        dst[n] = clamp_q15((v * kCssTxAmp) >> 15);
    }
}

// Magnitude square root: hardware FPU vsqrt.f32 on RP2350, integer bitwise sqrt on RP2040.
inline uint32_t isqrt_u64(uint64_t x) {
    if (x == 0) return 0;
#if SPLDSL_USE_FPU_DSP
    if (x <= 0xFFFFFFFFFFFFULL) {
        return static_cast<uint32_t>(std::sqrt(static_cast<float>(x)));
    }
#endif
    uint64_t r = 0;
    uint64_t bit = 1ULL << 62;
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<uint32_t>(r);
}

// Evaluate phase-invariant I/Q matched-filter sync score at offset `d` for [Up, Up, Down].
static uint64_t SPLDSL_RAM_FUNC(eval_css_sync_score)(const int16_t* s, size_t d,
                                                     const CssTables& t, uint64_t& out_e_win) {
    const int16_t* p1 = s + d;
    const int16_t* p2 = p1 + PhyCss::kSymSamples;
    const int16_t* p3 = p2 + PhyCss::kSymSamples;

    int32_t i1 = 0, q1 = 0, i2 = 0, q2 = 0, i3 = 0, q3 = 0;
    uint64_t e_win = 0;
#if SPLDSL_HAS_ARM_DSP
    for (size_t n = 0; n < PhyCss::kSymSamples; n += 2) {
        uint32_t v1, v2, v3, vur, vui, vdr, vdi;
        std::memcpy(&v1, p1 + n, 4);
        std::memcpy(&v2, p2 + n, 4);
        std::memcpy(&v3, p3 + n, 4);
        std::memcpy(&vur, t.up_ref_re_q10 + n, 4);
        std::memcpy(&vui, t.up_ref_im_q10 + n, 4);
        std::memcpy(&vdr, t.down_ref_re_q10 + n, 4);
        std::memcpy(&vdi, t.down_ref_im_q10 + n, 4);
        uint32_t e1, e2, e3;
        asm("smuad %0, %1, %1" : "=r"(e1) : "r"(v1));
        asm("smuad %0, %1, %1" : "=r"(e2) : "r"(v2));
        asm("smuad %0, %1, %1" : "=r"(e3) : "r"(v3));
        e_win += static_cast<uint64_t>(e1) + static_cast<uint64_t>(e2) + static_cast<uint64_t>(e3);
        asm("smlad %0, %1, %2, %0" : "+r"(i1) : "r"(v1), "r"(vur));
        asm("smlad %0, %1, %2, %0" : "+r"(q1) : "r"(v1), "r"(vui));
        asm("smlad %0, %1, %2, %0" : "+r"(i2) : "r"(v2), "r"(vur));
        asm("smlad %0, %1, %2, %0" : "+r"(q2) : "r"(v2), "r"(vui));
        asm("smlad %0, %1, %2, %0" : "+r"(i3) : "r"(v3), "r"(vdr));
        asm("smlad %0, %1, %2, %0" : "+r"(q3) : "r"(v3), "r"(vdi));
    }
#else
    for (size_t n = 0; n < PhyCss::kSymSamples; ++n) {
        const int32_t x1 = p1[n];
        const int32_t x2 = p2[n];
        const int32_t x3 = p3[n];
        e_win += static_cast<uint64_t>(x1 * x1 + x2 * x2 + x3 * x3);
        const int32_t ur = t.up_ref_re_q10[n];
        const int32_t ui = t.up_ref_im_q10[n];
        const int32_t dr = t.down_ref_re_q10[n];
        const int32_t di = t.down_ref_im_q10[n];
        i1 += x1 * ur;
        q1 += x1 * ui;
        i2 += x2 * ur;
        q2 += x2 * ui;
        i3 += x3 * dr;
        q3 += x3 * di;
    }
#endif
    out_e_win = e_win;
    if (e_win < 4096ULL) return 0;

    // Require both repeated up-chirps and the down-chirp to correlate strongly.
    // Coherent sum of Up1 + Up2 boosts signal +6 dB over noise; Down adds timing sharpness & DMT rejection.
    const int64_t up_i = static_cast<int64_t>(i1 + i2) >> 10;
    const int64_t up_q = static_cast<int64_t>(q1 + q2) >> 10;
    const int64_t dn_i = static_cast<int64_t>(i3) >> 10;
    const int64_t dn_q = static_cast<int64_t>(q3) >> 10;

    const uint64_t up_mag2 = static_cast<uint64_t>(up_i * up_i + up_q * up_q);
    const uint64_t dn_mag2 = static_cast<uint64_t>(dn_i * dn_i + dn_q * dn_q);
    if (up_mag2 == 0 || dn_mag2 == 0) return 0;

    // Normalize both terms by e_win (scaled to Q16) and take their geometric-like product so
    // a burst must have BOTH up-chirps AND the down-chirp (eliminates DMT false sync).
    const uint64_t up_norm = (up_mag2 << 10) / e_win; // Clean signal ~ 128*128*4 / (3*128*0.5) * 1024 ~ 341k -> ~30k
    const uint64_t dn_norm = (dn_mag2 << 10) / e_win;
    return up_norm * dn_norm;
}

static bool SPLDSL_RAM_FUNC(find_css_sync_q12)(const int16_t* samples_q12, size_t max_d,
                                               const CssTables& t, size_t& out_d) {
    uint64_t best_coarse = 0;
    size_t best_d_coarse = 0;
    for (size_t d = 0; d <= max_d; d += 2) {
        uint64_t e_win = 0;
        uint64_t sc = eval_css_sync_score(samples_q12, d, t, e_win);
        if (sc > best_coarse) {
            best_coarse = sc;
            best_d_coarse = d;
        }
    }

    // Refine at 1-sample resolution around the coarse peak.
    const size_t lo = (best_d_coarse > 4) ? (best_d_coarse - 4) : 0;
    const size_t hi = std::min(max_d, best_d_coarse + 4);
    uint64_t best_fine = 0;
    size_t best_d = best_d_coarse;
    for (size_t d = lo; d <= hi; ++d) {
        uint64_t e_win = 0;
        uint64_t sc = eval_css_sync_score(samples_q12, d, t, e_win);
        if (sc > best_fine) {
            best_fine = sc;
            best_d = d;
        }
    }

    // Threshold tuned empirically: clean signal gives score ~ 3e9; -12 dB SNR gives ~ 1e6;
    // pure noise / DMT preamble gives < 2e5.
    if (best_fine < 300000ULL) return false;
    out_d = best_d;
    return true;
}

// Mix down by carrier, decimate by 8 into 16 baseband chips, dechirp by conjugate up-chirp, and run 16-pt FFT.
static void SPLDSL_RAM_FUNC(dechirp_symbol_q12)(const int16_t* sym_q12, const CssTables& t,
                                                ComplexQ15 out_fft[PhyCss::kNumChips],
                                                uint32_t out_mag[PhyCss::kNumChips]) {
    int32_t re32[PhyCss::kNumChips];
    int32_t im32[PhyCss::kNumChips];
    int32_t max_abs = 1;

    // Fast per-symbol impulse clipper: limits isolated lightning/relay/switch spikes (> 3 * MAD)
    // so a single high-voltage impulse cannot wipe out all 16 FFT bins.
    uint32_t abs_sum = 0;
    for (size_t n = 0; n < PhyCss::kSymSamples; ++n) {
        int32_t v = sym_q12[n];
        abs_sum += static_cast<uint32_t>(v < 0 ? -v : v);
    }
    int32_t clip_lim = static_cast<int32_t>((abs_sum * 3u) / PhyCss::kSymSamples);
    if (clip_lim < 32) clip_lim = 32;

    static constexpr int8_t kTapOff[9] = {-4, -3, -2, -1, 0, 1, 2, 3, 4};
    static constexpr int32_t kTapW[9] = {1, 3, 6, 8, 9, 8, 6, 3, 1};

    for (size_t c = 0; c < PhyCss::kNumChips; ++c) {
        // The 45-weight Q12 x Q15 sum can exceed INT32_MAX.
        int64_t ar = 0, ai = 0;
        const int base = static_cast<int>(c * PhyCss::kDecim);
        for (int ti = 0; ti < 9; ++ti) {
            int ni = base + kTapOff[ti];
            if (ni < 0 || ni >= static_cast<int>(PhyCss::kSymSamples)) continue;
            const size_t n = static_cast<size_t>(ni);
            const size_t cn = n & (kCarrierPeriod - 1);
            int32_t s = sym_q12[n];
            if (s > clip_lim) s = clip_lim;
            else if (s < -clip_lim) s = -clip_lim;
            const int32_t x = s * kTapW[ti];
            // Mix down by exp(-j * w_c * n) = carrier_re - j * carrier_im
            ar += x * t.carrier_re[cn];
            ai -= x * t.carrier_im[cn];
        }
        // Shift down from Q12*Q15*45 to ~Q12
        ar >>= 18;
        ai >>= 18;
        // Post-decimation dechirp: multiply by exp(-j * phi_up(c))
        const int32_t dr = t.chip_dechirp_re[c];
        const int32_t di = t.chip_dechirp_im[c];
        const int32_t zr = (ar * dr - ai * di) >> 15;
        const int32_t zi = (ar * di + ai * dr) >> 15;
        re32[c] = zr;
        im32[c] = zi;
        int32_t ax = (zr < 0) ? -zr : zr;
        int32_t ay = (zi < 0) ? -zi : zi;
        if (ax > max_abs) max_abs = ax;
        if (ay > max_abs) max_abs = ay;
    }

    // Dynamic pre-FFT scaling into Q15 [-24000..+24000] so weak signals don't lose precision in Q15 FFT.
    int shift = 0;
    while (max_abs < 12000 && shift < 12) {
        max_abs *= 2;
        ++shift;
    }
    while (max_abs > 24000) {
        max_abs /= 2;
        --shift;
    }

    for (size_t c = 0; c < PhyCss::kNumChips; ++c) {
        int32_t r = (shift >= 0) ? (re32[c] * (1 << shift)) : (re32[c] >> (-shift));
        int32_t im = (shift >= 0) ? (im32[c] * (1 << shift)) : (im32[c] >> (-shift));
        out_fft[c].re = clamp_q15(r);
        out_fft[c].im = clamp_q15(im);
    }

    fft16_q15_impl(out_fft, t.twiddle16);

    for (size_t k = 0; k < PhyCss::kNumChips; ++k) {
        int64_t r = out_fft[k].re;
        int64_t im = out_fft[k].im;
        out_mag[k] = isqrt_u64(static_cast<uint64_t>(r * r + im * im));
    }
}

struct CssStreamCtx {
    const CssTables* t;
    uint8_t header_syms[PhyCss::kHeaderSyms];
    const uint8_t* coded_bits;
    size_t coded_len;
    size_t total_syms;
    size_t sym_idx;
    size_t sample_in_sym;
    int16_t sym_buf[PhyCss::kSymSamples];
};

static size_t SPLDSL_RAM_FUNC(css_stream_producer)(void* vctx, int16_t* dst, size_t max_samples) {
    auto* ctx = static_cast<CssStreamCtx*>(vctx);
    size_t written = 0;
    while (written < max_samples && ctx->sym_idx < ctx->total_syms) {
        if (ctx->sample_in_sym == 0) {
            if (ctx->sym_idx < 2) {
                synth_css_symbol(*ctx->t, 0, false, ctx->sym_buf);
            } else if (ctx->sym_idx == 2) {
                synth_css_symbol(*ctx->t, 0, true, ctx->sym_buf);
            } else if (ctx->sym_idx < PhyCss::kPreambleSyms + PhyCss::kHeaderSyms) {
                size_t hi = ctx->sym_idx - PhyCss::kPreambleSyms;
                synth_css_symbol(*ctx->t, ctx->header_syms[hi], false, ctx->sym_buf);
            } else {
                size_t di = ctx->sym_idx - (PhyCss::kPreambleSyms + PhyCss::kHeaderSyms);
                size_t bit_pos = di * PhyCss::kSf;
                uint8_t sym = 0;
                for (size_t b = 0; b < PhyCss::kSf; ++b) {
                    if (bit_pos + b < ctx->coded_len && ctx->coded_bits[bit_pos + b]) {
                        sym |= static_cast<uint8_t>(1u << b);
                    }
                }
                synth_css_symbol(*ctx->t, sym, false, ctx->sym_buf);
            }
        }
        size_t avail = PhyCss::kSymSamples - ctx->sample_in_sym;
        size_t take = std::min(avail, max_samples - written);
        std::memcpy(dst + written, ctx->sym_buf + ctx->sample_in_sym, take * sizeof(int16_t));
        written += take;
        ctx->sample_in_sym += take;
        if (ctx->sample_in_sym >= PhyCss::kSymSamples) {
            ctx->sample_in_sym = 0;
            ++ctx->sym_idx;
        }
    }
    return written;
}

bool prepare_css_tx(const uint8_t* payload, size_t len, PhyWorkspace& ws,
                    uint8_t out_hdr_syms[PhyCss::kHeaderSyms], size_t& out_coded_len,
                    size_t& out_total_syms) {
    if (!payload || len == 0 || len > PhyCss::kMaxPayloadBytes) return false;

    std::memcpy(ws.tx.frame_with_crc, payload, len);
    uint16_t crc = crc16_ccitt(payload, len);
    ws.tx.frame_with_crc[len] = static_cast<uint8_t>(crc & 0xFFu);
    ws.tx.frame_with_crc[len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

    // Whiten with 15-bit PRBS scrambler.
    uint32_t lfsr = 0x5A3Cu;
    for (size_t i = 0; i < len + 2; ++i) {
        uint8_t mask = 0;
        for (int b = 0; b < 8; ++b) {
            mask = static_cast<uint8_t>((mask << 1) | prbs_bit(lfsr));
        }
        ws.tx.frame_with_crc[i] ^= mask;
    }

    out_coded_len = fec_encode_bits_into(ws.tx.frame_with_crc, len + 2,
                                         ws.tx.coded_bits, sizeof(ws.tx.coded_bits),
                                         FecRate::R1_2);
    if (out_coded_len == 0) return false;

    const uint8_t val4 = static_cast<uint8_t>((len - 1) & 0x0Fu);
    const uint8_t hcrc = crc4_header(val4);
    // Repeat [val4, hcrc] 3x (6 chirps) for +4.8 dB soft-combining gain & impulse immunity.
    out_hdr_syms[0] = val4;
    out_hdr_syms[1] = hcrc;
    out_hdr_syms[2] = val4;
    out_hdr_syms[3] = hcrc;
    out_hdr_syms[4] = val4;
    out_hdr_syms[5] = hcrc;

    const size_t data_syms = (out_coded_len + PhyCss::kSf - 1) / PhyCss::kSf;
    out_total_syms = PhyCss::kPreambleSyms + PhyCss::kHeaderSyms + data_syms;
    return true;
}

} // namespace

size_t PhyCss::estimate_burst_samples(size_t payload_bytes) {
    if (payload_bytes == 0 || payload_bytes > kMaxPayloadBytes) return 0;
    const size_t coded_bits = fec_coded_bit_count(payload_bytes + 2, FecRate::R1_2);
    const size_t data_syms = (coded_bits + kSf - 1) / kSf;
    return (kPreambleSyms + kHeaderSyms + data_syms) * kSymSamples;
}

std::vector<int16_t> PhyCss::modulate(const uint8_t* payload, size_t len) {
    PhyWorkspace ws{};
    uint8_t hdr_syms[kHeaderSyms];
    size_t coded_len = 0, total_syms = 0;
    if (!prepare_css_tx(payload, len, ws, hdr_syms, coded_len, total_syms)) return {};

    CssStreamCtx ctx{&css_tables(),
                     {hdr_syms[0], hdr_syms[1], hdr_syms[2], hdr_syms[3], hdr_syms[4], hdr_syms[5]},
                     ws.tx.coded_bits, coded_len, total_syms, 0, 0, {}};
    std::vector<int16_t> out(total_syms * kSymSamples);
    size_t n = css_stream_producer(&ctx, out.data(), out.size());
    out.resize(n);
    return out;
}

size_t PhyCss::modulate_and_transmit(const uint8_t* payload, size_t len,
                                     ILineHal& hal, PhyWorkspace& ws) {
    uint8_t hdr_syms[kHeaderSyms];
    size_t coded_len = 0, total_syms = 0;
    if (!prepare_css_tx(payload, len, ws, hdr_syms, coded_len, total_syms)) return 0;

    CssStreamCtx ctx{&css_tables(),
                     {hdr_syms[0], hdr_syms[1], hdr_syms[2], hdr_syms[3], hdr_syms[4], hdr_syms[5]},
                     ws.tx.coded_bits, coded_len, total_syms, 0, 0, {}};
    const size_t total_samples = total_syms * kSymSamples;
    return hal.transmit_analog_stream(total_samples, css_stream_producer, &ctx) ? total_samples : 0;
}

size_t PhyCss::modulate_and_transmit(const uint8_t* payload, size_t len, ILineHal& hal) {
    PhyWorkspace ws{};
    return modulate_and_transmit(payload, len, hal, ws);
}

CssRxView PhyCss::demodulate_q12(const int16_t* samples_q12, size_t count,
                                 PhyWorkspace& ws, size_t max_sync_offset) {
    CssRxView res;
    if (!samples_q12 || count < kMinBurstSamples) {
        res.fail_stage = 1;
        return res;
    }

    const CssTables& t = css_tables();
    size_t max_d = count - kMinBurstSamples;
    if (max_sync_offset < max_d) max_d = max_sync_offset;

    size_t d_sync = 0;
    if (!find_css_sync_q12(samples_q12, max_d, t, d_sync)) {
        res.fail_stage = 2;
        return res;
    }

    // Estimate in-band channel SNR and path attenuation from the two repeated preamble up-chirps.
    {
        const int16_t* p1 = samples_q12 + d_sync;
        const int16_t* p2 = p1 + kSymSamples;
        int64_t sum_sq = 0, diff_sq = 0;
        for (size_t n = 0; n < kSymSamples; ++n) {
            int32_t a = p1[n];
            int32_t b = p2[n];
            int32_t s = a + b;
            int32_t df = a - b;
            sum_sq += static_cast<int64_t>(s) * s;
            diff_sq += static_cast<int64_t>(df) * df;
        }
        // sig_rms^2 = (sum_sq - diff_sq) / (4 * N), noise_rms^2 = diff_sq / (2 * N)
        float noise_var = static_cast<float>(diff_sq) / (2.0f * static_cast<float>(kSymSamples));
        float sig_var = static_cast<float>(sum_sq - diff_sq) / (4.0f * static_cast<float>(kSymSamples));
        // Also measure post-dechirp SNR (more accurate when channel SNR is deeply negative).
        ComplexQ15 f1[kNumChips], f2[kNumChips];
        uint32_t m1[kNumChips], m2[kNumChips];
        dechirp_symbol_q12(p1, t, f1, m1);
        dechirp_symbol_q12(p2, t, f2, m2);
        // Peak is at bin 0 (or ±1 if slight residual offset); take max around 0.
        float peak_p = 0.0f;
        for (size_t k : {size_t{0}, size_t{1}, kNumChips - 1}) {
            float p = static_cast<float>(m1[k]) * static_cast<float>(m1[k]) +
                      static_cast<float>(m2[k]) * static_cast<float>(m2[k]);
            if (p > peak_p) peak_p = p;
        }
        peak_p *= 0.5f;
        float noise_bins = 0.0f;
        for (size_t k = 2; k < kNumChips - 1; ++k) {
            noise_bins += static_cast<float>(m1[k]) * static_cast<float>(m1[k]) +
                          static_cast<float>(m2[k]) * static_cast<float>(m2[k]);
        }
        noise_bins /= static_cast<float>(2 * (kNumChips - 3));
        // Subtract 12.04 dB (10*log10(16)) spreading gain to report true in-band channel SNR!
        float despread_snr_db = fast_10log10(std::max(peak_p, 1.0f) / std::max(noise_bins, 1.0f));
        res.snr_db = std::clamp(despread_snr_db - 12.0412f, -20.0f, 45.0f);

        // Nominal TX chirp RMS in Q12: (28000 / 32768) * 2048 / sqrt(2) ~ 1237.4 -> var ~ 1.531e6.
        constexpr float kNominalTxVarQ12 = 1531250.0f;
        float est_sig_var = std::max(sig_var, 1.0f);
        res.attenuation_db = std::clamp(fast_10log10(kNominalTxVarQ12 / est_sig_var), 0.0f, 60.0f);
        res.preamble_noise_mv = std::sqrt(std::max(noise_var, 0.0f)) * (1650.0f / 2048.0f);
    }

    // Decode 6-chirp 3x-repeated header via non-coherent magnitude soft-combining (+4.8 dB gain).
    size_t pos = d_sync + kPreambleSamples;
    if (pos + kHeaderSamples > count) {
        res.fail_stage = 5;
        return res;
    }

    ComplexQ15 fft_buf[kNumChips];
    uint32_t mag[kNumChips];
    uint32_t acc_mag[2][kNumChips] = {};
    for (size_t h = 0; h < kHeaderSyms; ++h) {
        dechirp_symbol_q12(samples_q12 + pos + h * kSymSamples, t, fft_buf, mag);
        const size_t slot = h & 1u;
        for (size_t k = 0; k < kNumChips; ++k) {
            acc_mag[slot][k] += mag[k];
        }
    }
    pos += kHeaderSamples;

    uint8_t hdr_val[2] = {0, 0};
    for (size_t slot = 0; slot < 2; ++slot) {
        size_t best_k = 0;
        uint32_t best_m = acc_mag[slot][0];
        for (size_t k = 1; k < kNumChips; ++k) {
            if (acc_mag[slot][k] > best_m) {
                best_m = acc_mag[slot][k];
                best_k = k;
            }
        }
        hdr_val[slot] = static_cast<uint8_t>(best_k);
    }

    const uint8_t val4 = hdr_val[0] & 0x0Fu;
    const uint8_t rx_hcrc = hdr_val[1] & 0x0Fu;
    if (rx_hcrc != crc4_header(val4)) {
        res.fail_stage = 3;
        return res;
    }

    const size_t payload_len = static_cast<size_t>(val4) + 1u;
    if (payload_len == 0 || payload_len > kMaxPayloadBytes) {
        res.fail_stage = 4;
        return res;
    }

    const size_t expected_coded = fec_coded_bit_count(payload_len + 2, FecRate::R1_2);
    const size_t data_syms = (expected_coded + kSf - 1) / kSf;
    if (pos + data_syms * kSymSamples > count) {
        res.fail_stage = 5;
        return res;
    }

    // Demodulate data chirps into max-log-MAP soft LLRs [-127..+127] for K=5 soft Viterbi.
    size_t llr_idx = 0;
    for (size_t s = 0; s < data_syms; ++s) {
        dechirp_symbol_q12(samples_q12 + pos + s * kSymSamples, t, fft_buf, mag);
        uint32_t peak = 1;
        for (size_t k = 0; k < kNumChips; ++k) {
            if (mag[k] > peak) peak = mag[k];
        }
        for (size_t b = 0; b < kSf && llr_idx < expected_coded; ++b) {
            uint32_t max_one = 0;
            uint32_t max_zero = 0;
            for (size_t k = 0; k < kNumChips; ++k) {
                if ((k >> b) & 1u) {
                    if (mag[k] > max_one) max_one = mag[k];
                } else {
                    if (mag[k] > max_zero) max_zero = mag[k];
                }
            }
            int32_t diff = static_cast<int32_t>(max_one) - static_cast<int32_t>(max_zero);
            int32_t llr = (diff * 127) / static_cast<int32_t>(peak);
            ws.rx.soft_llrs[llr_idx++] = clamp_llr_i32(llr);
        }
    }

    uint32_t fec_corr = 0;
    size_t dec_len = fec_decode_soft_into(
        ws.rx.soft_llrs, expected_coded, payload_len + 2,
        ws.rx.decoded, sizeof(ws.rx.decoded),
        ws.rx.fec_traceback, sizeof(ws.rx.fec_traceback) / sizeof(ws.rx.fec_traceback[0]),
        &fec_corr, FecRate::R1_2);
    if (dec_len != payload_len + 2) {
        res.fail_stage = 6;
        return res;
    }

    // Descramble with 15-bit PRBS.
    uint32_t lfsr = 0x5A3Cu;
    for (size_t i = 0; i < payload_len + 2; ++i) {
        uint8_t mask = 0;
        for (int b = 0; b < 8; ++b) {
            mask = static_cast<uint8_t>((mask << 1) | prbs_bit(lfsr));
        }
        ws.rx.decoded[i] ^= mask;
    }

    const uint16_t rx_crc = static_cast<uint16_t>(ws.rx.decoded[payload_len]) |
                            (static_cast<uint16_t>(ws.rx.decoded[payload_len + 1]) << 8);
    if (rx_crc != crc16_ccitt(ws.rx.decoded, payload_len)) {
        res.fail_stage = 6;
        return res;
    }

    res.valid = true;
    res.fail_stage = 0;
    res.payload = ws.rx.decoded;
    res.payload_len = payload_len;
    res.fec_corrected = fec_corr;
    return res;
}

CssRxResult PhyCss::demodulate_q12(const int16_t* samples_q12, size_t count,
                                   size_t max_sync_offset) {
    PhyWorkspace ws{};
    CssRxView v = demodulate_q12(samples_q12, count, ws, max_sync_offset);
    CssRxResult out;
    out.valid = v.valid;
    out.fail_stage = v.fail_stage;
    out.snr_db = v.snr_db;
    out.attenuation_db = v.attenuation_db;
    out.preamble_noise_mv = v.preamble_noise_mv;
    out.fec_corrected = v.fec_corrected;
    if (v.valid && v.payload && v.payload_len > 0) {
        out.payload.assign(v.payload, v.payload + v.payload_len);
    }
    return out;
}

CssRxResult PhyCss::demodulate(const float* samples, size_t count, size_t max_sync_offset) {
    if (!samples || count < kMinBurstSamples) {
        CssRxResult r;
        r.fail_stage = 1;
        return r;
    }
    std::vector<int16_t> q12(count);
    for (size_t i = 0; i < count; ++i) {
        float v = samples[i] * 2048.0f;
        if (v > 4095.0f) v = 4095.0f;
        else if (v < -4095.0f) v = -4095.0f;
        q12[i] = static_cast<int16_t>(std::lround(v));
    }
    return demodulate_q12(q12.data(), q12.size(), max_sync_offset);
}

} // namespace spldsl

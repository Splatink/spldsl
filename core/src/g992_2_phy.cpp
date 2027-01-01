#include "spldsl/g992_2_phy.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spldsl::g992 {

namespace {

constexpr float kPi    = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;

// Precomputed twiddle tables for N = 256 (covers M = 128 and M = 32 by stride) in SRAM!
struct FftTwiddles {
    float cos_n256[128] = {};
    float sin_n256[128] = {};
    int16_t cos_q15[256] = {};
    int16_t sin_q15[256] = {};
    uint32_t w_q15[256] = {};
    uint8_t bitrev32[32] = {};
    int16_t cos96_q15[96] = {};
    int16_t sin96_q15[96] = {};
    bool inited = false;

    void init() {
        if (inited) return;
        for (size_t k = 0; k < 256; ++k) {
            float ang = kTwoPi * static_cast<float>(k) / 256.0f;
            float c = std::cos(ang);
            float s = std::sin(ang);
            if (k < 128) {
                cos_n256[k] = c;
                sin_n256[k] = s;
            }
            const int16_t cq = static_cast<int16_t>(std::lround(c * 32767.0f));
            const int16_t sq = static_cast<int16_t>(std::lround(s * 32767.0f));
            cos_q15[k] = cq;
            sin_q15[k] = sq;
            w_q15[k] = static_cast<uint32_t>(static_cast<uint16_t>(cq)) |
                       (static_cast<uint32_t>(static_cast<uint16_t>(sq)) << 16);
        }
        static constexpr uint8_t kBr32[32] = {
            0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30,
            1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31
        };
        for (size_t k = 0; k < 32; ++k) bitrev32[k] = kBr32[k];
        for (size_t k = 0; k < 96; ++k) {
            float ang = kTwoPi * static_cast<float>(k) / 96.0f;
            cos96_q15[k] = static_cast<int16_t>(std::lround(std::cos(ang) * 32767.0f));
            sin96_q15[k] = static_cast<int16_t>(std::lround(std::sin(ang) * 32767.0f));
        }
        inited = true;
    }
};

static FftTwiddles SPLDSL_RAM_DATA("g992_twiddles") g_twiddles;


// In-place radix-2 Cooley-Tukey complex FFT/IFFT for power-of-2 sizes (N = 32 or 128), zero trig calls!
// Unrolls stage 1 (len=2, W=1) and stage 2 (len=4, W=1, +/-j) for zero multiplies on the first 2 stages!
void SPLDSL_RAM_FUNC(complex_fft)(ComplexF* x, size_t n, bool inverse) {
    if (!g_twiddles.inited) g_twiddles.init();

    // Bit-reversal permutation (precomputed LUTs for N = 32 and 64).
    if (n == 32) {
        static constexpr uint8_t kBitRev32[32] = {
            0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30,
            1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31
        };
        for (size_t i = 0; i < 32; ++i) {
            size_t j = kBitRev32[i];
            if (i < j) { ComplexF tmp = x[i]; x[i] = x[j]; x[j] = tmp; }
        }
    } else if (n == 64) {
        static constexpr uint8_t SPLDSL_RAM_DATA("bitrev64_q15") kBitRev64[64] = {
            0,32,16,48,8,40,24,56,4,36,20,52,12,44,28,60,
            2,34,18,50,10,42,26,58,6,38,22,54,14,46,30,62,
            1,33,17,49,9,41,25,57,5,37,21,53,13,45,29,61,
            3,35,19,51,11,43,27,59,7,39,23,55,15,47,31,63
        };
        for (size_t i = 0; i < 64; ++i) {
            size_t j = kBitRev64[i];
            if (i < j) { ComplexF tmp = x[i]; x[i] = x[j]; x[j] = tmp; }
        }
    } else {
        for (size_t i = 1, j = 0; i < n; ++i) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                ComplexF tmp = x[i];
                x[i] = x[j];
                x[j] = tmp;
            }
        }
    }

    // Stage 1 (len = 2): W = 1 (pure add/sub, zero multiplies!)
    for (size_t i = 0; i < n; i += 2) {
        float ur = x[i].re, ui = x[i].im;
        float vr = x[i + 1].re, vi = x[i + 1].im;
        x[i].re = ur + vr; x[i].im = ui + vi;
        x[i + 1].re = ur - vr; x[i + 1].im = ui - vi;
    }

    // Stage 2 (len = 4): W0 = 1, W1 = +j (inverse) or -j (forward) (zero multiplies!)
    if (inverse) {
        for (size_t i = 0; i < n; i += 4) {
            float u0r = x[i].re,     u0i = x[i].im;
            float v0r = x[i + 2].re, v0i = x[i + 2].im;
            x[i].re     = u0r + v0r; x[i].im     = u0i + v0i;
            x[i + 2].re = u0r - v0r; x[i + 2].im = u0i - v0i;

            float u1r = x[i + 1].re, u1i = x[i + 1].im;
            float v1r = -x[i + 3].im, v1i = x[i + 3].re; // * (+j)
            x[i + 1].re = u1r + v1r; x[i + 1].im = u1i + v1i;
            x[i + 3].re = u1r - v1r; x[i + 3].im = u1i - v1i;
        }
    } else {
        for (size_t i = 0; i < n; i += 4) {
            float u0r = x[i].re,     u0i = x[i].im;
            float v0r = x[i + 2].re, v0i = x[i + 2].im;
            x[i].re     = u0r + v0r; x[i].im     = u0i + v0i;
            x[i + 2].re = u0r - v0r; x[i + 2].im = u0i - v0i;

            float u1r = x[i + 1].re, u1i = x[i + 1].im;
            float v1r = x[i + 3].im, v1i = -x[i + 3].re; // * (-j)
            x[i + 1].re = u1r + v1r; x[i + 1].im = u1i + v1i;
            x[i + 3].re = u1r - v1r; x[i + 3].im = u1i - v1i;
        }
    }

    // Stages 3..log2(n)
    const float* cos_t = g_twiddles.cos_n256;
    const float* sin_t = g_twiddles.sin_n256;
    for (size_t len = 8; len <= n; len <<= 1) {
        size_t half = len >> 1;
        size_t step = 256 / len;
        for (size_t j = 0; j < half; ++j) {
            size_t idx = j * step;
            float w_re = cos_t[idx];
            float w_im = inverse ? sin_t[idx] : -sin_t[idx];
            for (size_t i = j; i < n; i += len) {
                float ur = x[i].re, ui = x[i].im;
                float xr = x[i + half].re, xi = x[i + half].im;
                float vr = xr * w_re - xi * w_im;
                float vi = xr * w_im + xi * w_re;
                x[i].re        = ur + vr;
                x[i].im        = ui + vi;
                x[i + half].re = ur - vr;
                x[i + half].im = ui - vi;
            }
        }
    }
}

// Generic real-valued IFFT of size N using an N/2-point complex IFFT (zero trig calls!).
template <size_t N>
static __attribute__((always_inline)) inline void real_ifft_impl(const ComplexF tones[N / 2], int16_t out_time[N], float scale) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = N / 2;
    constexpr size_t kStride = 256 / N;
    ComplexF c[M];

    c[0].re = 0.5f * (tones[0].re + tones[0].im);
    c[0].im = 0.5f * (tones[0].re - tones[0].im);

    for (size_t k = 1; k < M; ++k) {
        float xr = tones[k].re;
        float xi = tones[k].im;
        float yr = tones[M - k].re;
        if (xr == 0.0f && xi == 0.0f && yr == 0.0f && tones[M - k].im == 0.0f) {
            c[k].re = 0.0f;
            c[k].im = 0.0f;
            continue;
        }
        float yi = -tones[M - k].im; // X*[M-k]

        float sr = 0.5f * (xr + yr);
        float si = 0.5f * (xi + yi);
        float dr = 0.5f * (xr - yr);
        float di = 0.5f * (xi - yi);

        float wr = g_twiddles.cos_n256[k * kStride];
        float wi = g_twiddles.sin_n256[k * kStride];
        float tr = -wi * dr - wr * di;
        float ti =  wr * dr - wi * di;

        c[k].re = sr + tr;
        c[k].im = si + ti;
    }

    complex_fft(c, M, true);

    // Fuse 1/M inverse scaling with output Q15 scaling in a single pass!
    const float fused_scale = scale * (1.0f / static_cast<float>(M));
    for (size_t i = 0; i < M; ++i) {
        int32_t v0 = static_cast<int32_t>(c[i].re * fused_scale);
        int32_t v1 = static_cast<int32_t>(c[i].im * fused_scale);
        if (v0 > 32767) v0 = 32767; else if (v0 < -32767) v0 = -32767;
        if (v1 > 32767) v1 = 32767; else if (v1 < -32767) v1 = -32767;
        out_time[2 * i]     = static_cast<int16_t>(v0);
        out_time[2 * i + 1] = static_cast<int16_t>(v1);
    }
}

// Generic real-valued FFT of size N using an N/2-point complex FFT (zero trig calls!).
template <size_t N>
static __attribute__((always_inline)) inline void real_fft_impl(const int16_t in_time[N], ComplexF tones[N / 2]) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = N / 2;
    constexpr size_t kStride = 256 / N;
    ComplexF c[M];
    for (size_t i = 0; i < M; ++i) {
        c[i].re = static_cast<float>(in_time[2 * i]);
        c[i].im = static_cast<float>(in_time[2 * i + 1]);
    }

    complex_fft(c, M, false);

    tones[0].re = c[0].re + c[0].im;
    tones[0].im = c[0].re - c[0].im;

    for (size_t k = 1; k < M; ++k) {
        float zr = c[k].re;
        float zi = c[k].im;
        float cr = c[M - k].re;
        float ci = -c[M - k].im; // Z*[M-k]

        float even_r = 0.5f * (zr + cr);
        float even_i = 0.5f * (zi + ci);
        float odd_r =  0.5f * (zi - ci);
        float odd_i = -0.5f * (zr - cr);

        float wr =  g_twiddles.cos_n256[k * kStride];
        float wi = -g_twiddles.sin_n256[k * kStride];
        float tr = wr * odd_r - wi * odd_i;
        float ti = wr * odd_i + wi * odd_r;

        tones[k].re = even_r + tr;
        tones[k].im = even_i + ti;
    }
}

// ======================== GF(256) Tables for Reed-Solomon (0x11D) ========================
struct Gf256Tables {
    uint8_t exp[512] = {};
    uint8_t log[256] = {};
    bool inited = false;

    void init() {
        if (inited) return;
        uint16_t x = 1;
        for (int i = 0; i < 255; ++i) {
            exp[i] = static_cast<uint8_t>(x);
            log[x] = static_cast<uint8_t>(i);
            x <<= 1;
            if (x & 0x100u) x ^= 0x11Du; // x^8 + x^4 + x^3 + x^2 + 1
        }
        for (int i = 255; i < 512; ++i) exp[i] = exp[i - 255];
        log[0] = 0;
        inited = true;
    }

    uint8_t mul(uint8_t a, uint8_t b) const {
        if (a == 0 || b == 0) return 0;
        return exp[static_cast<int>(log[a]) + static_cast<int>(log[b])];
    }

    uint8_t div(uint8_t a, uint8_t b) const {
        if (a == 0) return 0;
        return exp[static_cast<int>(log[a]) + 255 - static_cast<int>(log[b])];
    }

    uint8_t inv(uint8_t a) const {
        return exp[255 - static_cast<int>(log[a])];
    }
};

#if defined(__GNUC__) && !defined(__clang__)
#define SPLDSL_NO_IDIOM __attribute__((noinline, optimize("no-tree-loop-distribute-patterns")))
#else
#define SPLDSL_NO_IDIOM
#endif

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(phy_ram_copy_u8)(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(phy_ram_zero_u8)(uint8_t* dst, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = 0;
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(phy_ram_fill_u8)(uint8_t* dst, uint8_t val, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = val;
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(phy_ram_zero_u32)(uint32_t* dst, size_t words) {
    for (size_t i = 0; i < words; ++i) dst[i] = 0;
}

static void SPLDSL_NO_IDIOM SPLDSL_RAM_FUNC(phy_ram_copy_i16)(int16_t* dst, const int16_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

static inline void ram_copy_u8(uint8_t* dst, const uint8_t* src, size_t n) { phy_ram_copy_u8(dst, src, n); }
static inline void ram_zero_u8(uint8_t* dst, size_t n) { phy_ram_zero_u8(dst, n); }
static inline void ram_fill_u8(uint8_t* dst, uint8_t val, size_t n) { phy_ram_fill_u8(dst, val, n); }
static inline void ram_copy_i16(int16_t* dst, const int16_t* src, size_t n) { phy_ram_copy_i16(dst, src, n); }

struct NarrowIfftTables {
    // 4-fold quarter-wave packed Q13 (scale 8191) cos/sin tables for narrowband tones:
    // DS (N=256, Q=64, tones 33..47): even {34,36,38,40,42,44,46,0}, odd {33,35,37,39,41,43,45,47} -> 4 pairs each.
    // US (N=128, Q=32, tones 7..25):  even {8,10,12,14,16,18,20,22,24,0}, odd {7,9,11,13,15,17,19,21,23,25} -> 5 pairs each.
    uint32_t ds_e[65][8] = {};
    uint32_t ds_o[65][8] = {};
    uint32_t us128_e[33][10] = {};
    uint32_t us128_o[33][10] = {};
    bool inited = false;

    static uint32_t pack2_q13(float a, float b) {
        int32_t ia = static_cast<int32_t>(std::lround(a * 8191.0f));
        int32_t ib = static_cast<int32_t>(std::lround(b * 8191.0f));
        return static_cast<uint32_t>(static_cast<uint16_t>(ia)) |
               (static_cast<uint32_t>(static_cast<uint16_t>(ib)) << 16);
    }

    void init() {
        if (inited) return;
        static constexpr int kDsE[8] = {34, 36, 38, 40, 42, 44, 46, 0};
        static constexpr int kDsO[8] = {33, 35, 37, 39, 41, 43, 45, 47};
        for (int n = 0; n <= 64; ++n) {
            for (int p = 0; p < 4; ++p) {
                const int ke0 = kDsE[2 * p], ke1 = kDsE[2 * p + 1];
                const float ae0 = kTwoPi * static_cast<float>(ke0 * n) / 256.0f;
                const float ae1 = kTwoPi * static_cast<float>(ke1 * n) / 256.0f;
                ds_e[n][p]     = pack2_q13(std::cos(ae0), ke1 ? std::cos(ae1) : 0.0f);
                ds_e[n][p + 4] = pack2_q13(std::sin(ae0), ke1 ? std::sin(ae1) : 0.0f);
                const int ko0 = kDsO[2 * p], ko1 = kDsO[2 * p + 1];
                const float ao0 = kTwoPi * static_cast<float>(ko0 * n) / 256.0f;
                const float ao1 = kTwoPi * static_cast<float>(ko1 * n) / 256.0f;
                ds_o[n][p]     = pack2_q13(std::cos(ao0), std::cos(ao1));
                ds_o[n][p + 4] = pack2_q13(std::sin(ao0), std::sin(ao1));
            }
        }
        static constexpr int kUsE[10] = {8, 10, 12, 14, 16, 18, 20, 22, 24, 0};
        static constexpr int kUsO[10] = {7, 9, 11, 13, 15, 17, 19, 21, 23, 25};
        for (int n = 0; n <= 32; ++n) {
            for (int p = 0; p < 5; ++p) {
                const int ke0 = kUsE[2 * p], ke1 = kUsE[2 * p + 1];
                const float ae0 = kTwoPi * static_cast<float>(ke0 * n) / 128.0f;
                const float ae1 = kTwoPi * static_cast<float>(ke1 * n) / 128.0f;
                us128_e[n][p]     = pack2_q13(std::cos(ae0), ke1 ? std::cos(ae1) : 0.0f);
                us128_e[n][p + 5] = pack2_q13(std::sin(ae0), ke1 ? std::sin(ae1) : 0.0f);
                const int ko0 = kUsO[2 * p], ko1 = kUsO[2 * p + 1];
                const float ao0 = kTwoPi * static_cast<float>(ko0 * n) / 128.0f;
                const float ao1 = kTwoPi * static_cast<float>(ko1 * n) / 128.0f;
                us128_o[n][p]     = pack2_q13(std::cos(ao0), std::cos(ao1));
                us128_o[n][p + 5] = pack2_q13(std::sin(ao0), std::sin(ao1));
            }
        }
        inited = true;
    }
};

static NarrowIfftTables SPLDSL_RAM_DATA("narrow_ifft_tbl") g_narrow_ifft;

static __attribute__((always_inline)) inline int16_t clamp_i16(int32_t v) {
#if defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("ssat %0, #16, %1" : "=r"(r) : "r"(v));
    return static_cast<int16_t>(r);
#else
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return static_cast<int16_t>(v);
#endif
}

static __attribute__((always_inline)) inline uint32_t pack_i16_pair(float a, float b) {
    const int16_t ia = clamp_i16(static_cast<int32_t>(a));
    const int16_t ib = clamp_i16(static_cast<int32_t>(b));
    return static_cast<uint32_t>(static_cast<uint16_t>(ia)) |
           (static_cast<uint32_t>(static_cast<uint16_t>(ib)) << 16);
}

struct NarrowFft96Tables {
    // 4-fold quarter-wave packed Q12 (scale 4095) cos/sin tables for N=96 (H=48, Q=24 -> 12 pairs/tone).
    // Covers US tones 7..31 (indices 0..24), pilot alias 32 (index 25), DS narrow tones 33..47 (indices 26..40).
    static constexpr size_t kNumTones = 41;
    uint32_t c_tbl[kNumTones][12] = {};
    uint32_t s_tbl[kNumTones][12] = {};
    bool inited = false;

    static uint32_t pack2_q12(float a, float b) {
        int32_t ia = static_cast<int32_t>(std::lround(a * 4095.0f));
        int32_t ib = static_cast<int32_t>(std::lround(b * 4095.0f));
        return static_cast<uint32_t>(static_cast<uint16_t>(ia)) |
               (static_cast<uint32_t>(static_cast<uint16_t>(ib)) << 16);
    }

    static int tone_to_slot(size_t k) {
        if (k >= 7u && k <= 47u) return static_cast<int>(k - 7u);
        return -1;
    }

    void init() {
        if (inited) return;
        for (size_t idx = 0; idx < kNumTones; ++idx) {
            const size_t k = 7u + idx;
            for (size_t p = 0; p < 12; ++p) {
                const size_t n0 = 2u * p;
                const size_t n1 = 2u * p + 1u;
                const float a0 = kTwoPi * static_cast<float>(k * n0) / 96.0f;
                const float a1 = kTwoPi * static_cast<float>(k * n1) / 96.0f;
                float s0 = std::sin(a0);
                if (n0 == 0u && (k & 1u)) s0 = ((k & 3u) == 1u) ? 1.0f : -1.0f;
                c_tbl[idx][p] = pack2_q12(std::cos(a0), std::cos(a1));
                s_tbl[idx][p] = pack2_q12(s0, std::sin(a1));
            }
        }
        inited = true;
    }
};

static NarrowFft96Tables SPLDSL_RAM_DATA("narrow_fft96_tbl") g_narrow_fft96;

#if defined(__ARM_FEATURE_DSP)
__attribute__((naked, noinline)) static void SPLDSL_RAM_FUNC(fft96_tones_asm)(
    const uint32_t* /*in12*/, const uint32_t* /*tbl_start*/, int32_t* /*out*/, size_t /*count*/) {
    __asm__ volatile(
        "push {r4-r11, lr}\n\t"
        "add r3, r2, r3, lsl #2\n\t"
        "vmov s0, r3\n\t"
        "ldmia r0!, {r4-r11}\n\t"
        "ldr r12, [r0, #0]\n\t"
        "vmov s1, r12\n\t"
        "ldr r12, [r0, #4]\n\t"
        "vmov s2, r12\n\t"
        "ldr r12, [r0, #8]\n\t"
        "vmov s3, r12\n\t"
        "ldr r12, [r0, #12]\n\t"
        "vmov s4, r12\n\t"
        "1:\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smuad r12, r4, r0\n\t"
        "smlad r12, r5, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r6, r0, r12\n\t"
        "smlad r12, r7, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r8, r0, r12\n\t"
        "smlad r12, r9, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r10, r0, r12\n\t"
        "smlad r12, r11, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "vmov lr, s1\n\t"
        "smlad r12, lr, r0, r12\n\t"
        "vmov lr, s2\n\t"
        "smlad r12, lr, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "vmov lr, s3\n\t"
        "smlad r12, lr, r0, r12\n\t"
        "vmov lr, s4\n\t"
        "smlad r12, lr, r3, r12\n\t"
        "str r12, [r2], #4\n\t"
        "add r1, r1, #48\n\t"
        "vmov r0, s0\n\t"
        "cmp r2, r0\n\t"
        "bne 1b\n\t"
        "pop {r4-r11, pc}\n\t"
    );
}

__attribute__((naked, noinline)) static void SPLDSL_RAM_FUNC(ifft_dot4_pair_asm)(
    const uint32_t* /*ri8*/, const uint32_t* /*tbl*/, uint32_t* /*dst*/, size_t /*count*/) {
    __asm__ volatile(
        "push {r4-r11, lr}\n\t"
        "add lr, r2, r3, lsl #2\n\t"
        "ldmia r0, {r4-r11}\n\t"
        "1:\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smuad r12, r4, r0\n\t"
        "smlad r12, r5, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r6, r0, r12\n\t"
        "smlad r12, r7, r3, r12\n\t"
        "asr r12, r12, #12\n\t"
        "vmov s0, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smuad r12, r8, r0\n\t"
        "smlad r12, r9, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r10, r0, r12\n\t"
        "smlad r12, r11, r3, r12\n\t"
        "asr r12, r12, #12\n\t"
        "vmov r0, s0\n\t"
        "add r3, r0, r12\n\t"
        "sub r0, r0, r12\n\t"
        "ssat r3, #16, r3\n\t"
        "ssat r0, #16, r0\n\t"
        "pkhbt r3, r3, r0, lsl #16\n\t"
        "str r3, [r2], #4\n\t"
        "cmp r2, lr\n\t"
        "bne 1b\n\t"
        "pop {r4-r11, pc}\n\t"
    );
}

__attribute__((naked, noinline)) static void SPLDSL_RAM_FUNC(ifft_dot5_pair_asm)(
    const uint32_t* /*ri10*/, const uint32_t* /*tbl*/, uint32_t* /*dst*/, size_t /*count*/) {
    __asm__ volatile(
        "push {r4-r11, lr}\n\t"
        "add lr, r2, r3, lsl #2\n\t"
        "ldmia r0!, {r4-r8}\n\t"
        "ldmia r0!, {r9-r11}\n\t"
        "ldmia r0, {r0, r3}\n\t"
        "vmov s1, r0\n\t"
        "vmov s2, r3\n\t"
        "1:\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smuad r12, r4, r0\n\t"
        "smlad r12, r5, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r6, r0, r12\n\t"
        "smlad r12, r7, r3, r12\n\t"
        "ldr r0, [r1], #4\n\t"
        "smlad r12, r8, r0, r12\n\t"
        "asr r12, r12, #12\n\t"
        "vmov s0, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smuad r12, r9, r0\n\t"
        "smlad r12, r10, r3, r12\n\t"
        "ldmia r1!, {r0, r3}\n\t"
        "smlad r12, r11, r0, r12\n\t"
        "vmov r0, s1\n\t"
        "smlad r12, r0, r3, r12\n\t"
        "ldr r3, [r1], #4\n\t"
        "vmov r0, s2\n\t"
        "smlad r12, r0, r3, r12\n\t"
        "asr r12, r12, #12\n\t"
        "vmov r0, s0\n\t"
        "add r3, r0, r12\n\t"
        "sub r0, r0, r12\n\t"
        "ssat r3, #16, r3\n\t"
        "ssat r0, #16, r0\n\t"
        "pkhbt r3, r3, r0, lsl #16\n\t"
        "str r3, [r2], #4\n\t"
        "cmp r2, lr\n\t"
        "bne 1b\n\t"
        "pop {r4-r11, pc}\n\t"
    );
}
#else
static void fft96_tones_asm(const uint32_t* in12, const uint32_t* tbl_start, int32_t* out, size_t count) {
    const uint32_t* tbl = tbl_start;
    for (size_t t = 0; t < count; ++t, tbl += 24) {
        int32_t acc = 0;
        for (int i = 0; i < 12; ++i) {
            int32_t a0 = static_cast<int16_t>(in12[i] & 0xFFFFu);
            int32_t a1 = static_cast<int16_t>(in12[i] >> 16);
            int32_t b0 = static_cast<int16_t>(tbl[i] & 0xFFFFu);
            int32_t b1 = static_cast<int16_t>(tbl[i] >> 16);
            acc += a0 * b0 + a1 * b1;
        }
        out[t] = acc;
    }
}

static void ifft_dot4_pair_asm(const uint32_t* ri8, const uint32_t* tbl, uint32_t* dst, size_t count) {
    auto dot4 = [](const uint32_t* a, const uint32_t* b) -> int32_t {
        int32_t acc = 0;
        for (int i = 0; i < 4; ++i) {
            int32_t x0 = static_cast<int16_t>(a[i] & 0xFFFFu);
            int32_t x1 = static_cast<int16_t>(a[i] >> 16);
            int32_t y0 = static_cast<int16_t>(b[i] & 0xFFFFu);
            int32_t y1 = static_cast<int16_t>(b[i] >> 16);
            acc += x0 * y0 + x1 * y1;
        }
        return acc;
    };
    for (size_t n = 0; n < count; ++n, tbl += 8) {
        const int32_t ce = dot4(ri8, tbl) >> 12;
        const int32_t se = dot4(ri8 + 4, tbl + 4) >> 12;
        const int16_t ep = clamp_i16(ce + se);
        const int16_t em = clamp_i16(ce - se);
        dst[n] = static_cast<uint32_t>(static_cast<uint16_t>(ep)) |
                 (static_cast<uint32_t>(static_cast<uint16_t>(em)) << 16);
    }
}

static void ifft_dot5_pair_asm(const uint32_t* ri10, const uint32_t* tbl, uint32_t* dst, size_t count) {
    auto dot5 = [](const uint32_t* a, const uint32_t* b) -> int32_t {
        int32_t acc = 0;
        for (int i = 0; i < 5; ++i) {
            int32_t x0 = static_cast<int16_t>(a[i] & 0xFFFFu);
            int32_t x1 = static_cast<int16_t>(a[i] >> 16);
            int32_t y0 = static_cast<int16_t>(b[i] & 0xFFFFu);
            int32_t y1 = static_cast<int16_t>(b[i] >> 16);
            acc += x0 * y0 + x1 * y1;
        }
        return acc;
    };
    for (size_t n = 0; n < count; ++n, tbl += 10) {
        const int32_t ce = dot5(ri10, tbl) >> 12;
        const int32_t se = dot5(ri10 + 5, tbl + 5) >> 12;
        const int16_t ep = clamp_i16(ce + se);
        const int16_t em = clamp_i16(ce - se);
        dst[n] = static_cast<uint32_t>(static_cast<uint16_t>(ep)) |
                 (static_cast<uint32_t>(static_cast<uint16_t>(em)) << 16);
    }
}
#endif

static Gf256Tables SPLDSL_RAM_DATA("gf256_tbl") g_gf_tables;

static inline Gf256Tables& gf() {
    if (!g_gf_tables.inited) g_gf_tables.init();
    return g_gf_tables;
}

} // namespace

void SPLDSL_RAM_FUNC(complex_fft128_q15)(int32_t re[128], int32_t im[128]) {
    static constexpr uint8_t SPLDSL_RAM_DATA("bitrev128_q15") kBitRev128[128] = {
        0,64,32,96,16,80,48,112,8,72,40,104,24,88,56,120,
        4,68,36,100,20,84,52,116,12,76,44,108,28,92,60,124,
        2,66,34,98,18,82,50,114,10,74,42,106,26,90,58,122,
        6,70,38,102,22,86,54,118,14,78,46,110,30,94,62,126,
        1,65,33,97,17,81,49,113,9,73,41,105,25,89,57,121,
        5,69,37,101,21,85,53,117,13,77,45,109,29,93,61,125,
        3,67,35,99,19,83,51,115,11,75,43,107,27,91,59,123,
        7,71,39,103,23,87,55,119,15,79,47,111,31,95,63,127
    };
    for (size_t i = 0; i < 128; ++i) {
        size_t j = kBitRev128[i];
        if (i < j) {
            int32_t tr = re[i]; re[i] = re[j]; re[j] = tr;
            int32_t ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (size_t i = 0; i < 128; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }
    for (size_t i = 0; i < 128; i += 4) {
        int32_t u0r = re[i], u0i = im[i], v0r = re[i + 2], v0i = im[i + 2];
        re[i] = u0r + v0r; im[i] = u0i + v0i;
        re[i + 2] = u0r - v0r; im[i + 2] = u0i - v0i;
        int32_t u1r = re[i + 1], u1i = im[i + 1];
        int32_t v1r = -im[i + 3], v1i = re[i + 3]; // inverse: * (+j)
        re[i + 1] = u1r + v1r; im[i + 1] = u1i + v1i;
        re[i + 3] = u1r - v1r; im[i + 3] = u1i - v1i;
    }
    // Stage 3 (len = 8, inverse: W0=1, W1=(1+j)/sqrt2, W2=+j, W3=(-1+j)/sqrt2)
    constexpr int32_t kInvSqrt2Q15 = 23170;
    for (size_t i = 0; i < 128; i += 8) {
        { int32_t ur = re[i], ui = im[i], vr = re[i+4], vi = im[i+4];
          re[i] = ur + vr; im[i] = ui + vi; re[i+4] = ur - vr; im[i+4] = ui - vi; }
        { int32_t ur = re[i+1], ui = im[i+1], xr = re[i+5], xi = im[i+5];
          int32_t vr = ((xr - xi) * kInvSqrt2Q15) >> 15;
          int32_t vi = ((xr + xi) * kInvSqrt2Q15) >> 15;
          re[i+1] = ur + vr; im[i+1] = ui + vi; re[i+5] = ur - vr; im[i+5] = ui - vi; }
        { int32_t ur = re[i+2], ui = im[i+2], vr = -im[i+6], vi = re[i+6];
          re[i+2] = ur + vr; im[i+2] = ui + vi; re[i+6] = ur - vr; im[i+6] = ui - vi; }
        { int32_t ur = re[i+3], ui = im[i+3], xr = re[i+7], xi = im[i+7];
          int32_t vr = (-(xr + xi) * kInvSqrt2Q15) >> 15;
          int32_t vi = ((xr - xi) * kInvSqrt2Q15) >> 15;
          re[i+3] = ur + vr; im[i+3] = ui + vi; re[i+7] = ur - vr; im[i+7] = ui - vi; }
    }
    const int16_t* cos_t = g_twiddles.cos_q15;
    const int16_t* sin_t = g_twiddles.sin_q15;
    // Stages 4+5 (len=32, q=8) and 6+7 (len=128, q=32) fused as Radix-4 inverse passes:
    // halves memory traffic and cuts complex multiplies by 25%.
    for (size_t len = 32; len <= 128; len <<= 2) {
        const size_t q = len >> 2;
        const size_t step = 256 / len;
        // j = 0: w1 = w2 = w3 = 1 (zero multiplies)
        for (size_t i = 0; i < 128; i += len) {
            const size_t p0 = i, p1 = i + q, p2 = i + 2 * q, p3 = i + 3 * q;
            const int32_t b0r = re[p0], b0i = im[p0];
            const int32_t b1r = re[p1], b1i = im[p1];
            const int32_t b2r = re[p2], b2i = im[p2];
            const int32_t b3r = re[p3], b3i = im[p3];
            const int32_t t0r = b0r + b1r, t0i = b0i + b1i;
            const int32_t t1r = b0r - b1r, t1i = b0i - b1i;
            const int32_t t2r = b2r + b3r, t2i = b2i + b3i;
            const int32_t t3r = b2r - b3r, t3i = b2i - b3i;
            re[p0] = t0r + t2r; im[p0] = t0i + t2i;
            re[p2] = t0r - t2r; im[p2] = t0i - t2i;
            re[p1] = t1r - t3i; im[p1] = t1i + t3r;
            re[p3] = t1r + t3i; im[p3] = t1i - t3r;
        }
        for (size_t j = 1; j < q; ++j) {
            const size_t idx1 = j * step;
            const size_t idx2 = idx1 << 1;
            const size_t idx3 = idx1 + idx2;
            const int32_t w1r = cos_t[idx1], w1i = sin_t[idx1];
            const int32_t w2r = cos_t[idx2], w2i = sin_t[idx2];
            const int32_t w3r = cos_t[idx3], w3i = sin_t[idx3];
            for (size_t i = j; i < 128; i += len) {
                const size_t p0 = i, p1 = i + q, p2 = i + 2 * q, p3 = i + 3 * q;
                const int32_t b0r = re[p0], b0i = im[p0];
                const int32_t x1r = re[p1], x1i = im[p1];
                const int32_t x2r = re[p2], x2i = im[p2];
                const int32_t x3r = re[p3], x3i = im[p3];
                const int32_t b1r = (x1r * w2r - x1i * w2i) >> 15;
                const int32_t b1i = (x1r * w2i + x1i * w2r) >> 15;
                const int32_t b2r = (x2r * w1r - x2i * w1i) >> 15;
                const int32_t b2i = (x2r * w1i + x2i * w1r) >> 15;
                const int32_t b3r = (x3r * w3r - x3i * w3i) >> 15;
                const int32_t b3i = (x3r * w3i + x3i * w3r) >> 15;
                const int32_t t0r = b0r + b1r, t0i = b0i + b1i;
                const int32_t t1r = b0r - b1r, t1i = b0i - b1i;
                const int32_t t2r = b2r + b3r, t2i = b2i + b3i;
                const int32_t t3r = b2r - b3r, t3i = b2i - b3i;
                re[p0] = t0r + t2r; im[p0] = t0i + t2i;
                re[p2] = t0r - t2r; im[p2] = t0i - t2i;
                re[p1] = t1r - t3i; im[p1] = t1i + t3r;
                re[p3] = t1r + t3i; im[p3] = t1i - t3r;
            }
        }
    }
}

#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1) && defined(__ARM_FP)
// Zero-spill ARMv8-M DSP 128-point complex inverse FFT on interleaved int32_t [re, im] pairs,
// with fused Q15 SSAT+PKHBT int16_t output packing in Pass 4 directly to out_time[256].
// w_q15[256] is immediately followed by bitrev32[32] at +1024 bytes.
__attribute__((naked, noinline)) static void SPLDSL_RAM_FUNC(complex_ifft128_q15_asm)(
    const int32_t* /*src*/, int32_t* /*dst*/, int16_t* /*out_time*/, const uint32_t* /*w_q15*/) {
    __asm__ volatile(
        "push {r4-r11, lr}\n\t"
        "vmov s14, r1\n\t"               // s14 = dst (work)
        "vmov s13, r2\n\t"               // s13 = out_time
        "vmov s15, r3\n\t"               // s15 = w_q15

        // ---- Pass 1: Fused bitrev + Stage 1 + Stage 2 (32 groups of 4-pt inverse DFT) ----
        "add r12, r3, #1024\n\t"         // r12 = bitrev32 (immediately follows w_q15[256])
        "add lr, r12, #32\n\t"           // lr = bitrev32 + 32
        "1:\n\t"
        "ldrb r2, [r12], #1\n\t"         // j0 = bitrev32[g] (0..31)
        "add r3, r0, r2, lsl #3\n\t"     // p = src + j0 * 8
        "ldrd r4, r5, [r3, #0]\n\t"      // x0 = src[j0]
        "ldrd r6, r7, [r3, #512]\n\t"    // x1 = src[j0 + 64]
        "add r8, r4, r6\n\t"             // t0r
        "add r9, r5, r7\n\t"             // t0i
        "sub r4, r4, r6\n\t"             // t1r
        "sub r5, r5, r7\n\t"             // t1i
        "ldrd r6, r7, [r3, #256]\n\t"    // x2 = src[j0 + 32]
        "ldrd r10, r11, [r3, #768]\n\t"  // x3 = src[j0 + 96]
        "add r2, r6, r10\n\t"            // t2r
        "add r3, r7, r11\n\t"            // t2i
        "sub r6, r6, r10\n\t"            // t3r
        "sub r7, r7, r11\n\t"            // t3i
        "add r10, r8, r2\n\t"            // y0r = t0r + t2r
        "add r11, r9, r3\n\t"            // y0i = t0i + t2i
        "strd r10, r11, [r1, #0]\n\t"
        "sub r8, r8, r2\n\t"             // y2r = t0r - t2r
        "sub r9, r9, r3\n\t"             // y2i = t0i - t2i
        "strd r8, r9, [r1, #16]\n\t"
        "sub r10, r4, r7\n\t"            // y1r = t1r - t3i
        "add r11, r5, r6\n\t"            // y1i = t1i + t3r
        "strd r10, r11, [r1, #8]\n\t"
        "add r4, r4, r7\n\t"             // y3r = t1r + t3i
        "sub r5, r5, r6\n\t"             // y3i = t1i - t3r
        "strd r4, r5, [r1, #24]\n\t"
        "add r1, r1, #32\n\t"
        "cmp r12, lr\n\t"
        "bne 1b\n\t"

        // ---- Pass 2: Stage 3 (len = 8, 16 groups in-place on dst) ----
        "vmov r0, s14\n\t"               // r0 = dst
        "add lr, r0, #1024\n\t"
        "movw r12, #23170\n\t"           // kInvSqrt2Q15
        "2:\n\t"
        // j = 0: W = 1
        "ldrd r2, r3, [r0, #0]\n\t"
        "ldrd r4, r5, [r0, #32]\n\t"
        "add r6, r2, r4\n\t"
        "add r7, r3, r5\n\t"
        "strd r6, r7, [r0, #0]\n\t"
        "sub r2, r2, r4\n\t"
        "sub r3, r3, r5\n\t"
        "strd r2, r3, [r0, #32]\n\t"
        // j = 1: W = (1+j)/sqrt2
        "ldrd r2, r3, [r0, #8]\n\t"
        "ldrd r4, r5, [r0, #40]\n\t"
        "sub r6, r4, r5\n\t"
        "add r7, r4, r5\n\t"
        "smulwb r6, r6, r12\n\t"
        "smulwb r7, r7, r12\n\t"
        "add r8, r2, r6, lsl #1\n\t"
        "add r9, r3, r7, lsl #1\n\t"
        "strd r8, r9, [r0, #8]\n\t"
        "sub r2, r2, r6, lsl #1\n\t"
        "sub r3, r3, r7, lsl #1\n\t"
        "strd r2, r3, [r0, #40]\n\t"
        // j = 2: W = +j
        "ldrd r2, r3, [r0, #16]\n\t"
        "ldrd r4, r5, [r0, #48]\n\t"
        "sub r6, r2, r5\n\t"
        "add r7, r3, r4\n\t"
        "strd r6, r7, [r0, #16]\n\t"
        "add r2, r2, r5\n\t"
        "sub r3, r3, r4\n\t"
        "strd r2, r3, [r0, #48]\n\t"
        // j = 3: W = (-1+j)/sqrt2
        "ldrd r2, r3, [r0, #24]\n\t"
        "ldrd r4, r5, [r0, #56]\n\t"
        "add r6, r4, r5\n\t"
        "sub r7, r4, r5\n\t"
        "smulwb r6, r6, r12\n\t"
        "smulwb r7, r7, r12\n\t"
        "sub r8, r2, r6, lsl #1\n\t"
        "add r9, r3, r7, lsl #1\n\t"
        "strd r8, r9, [r0, #24]\n\t"
        "add r2, r2, r6, lsl #1\n\t"
        "sub r3, r3, r7, lsl #1\n\t"
        "strd r2, r3, [r0, #56]\n\t"
        "add r0, r0, #64\n\t"
        "cmp r0, lr\n\t"
        "bne 2b\n\t"

        // ---- Pass 3: Stages 4+5 fused Radix-4 (len = 32, q = 8, step = 8) ----
        // j = 0 (4 groups, w1=w2=w3=1)
        "vmov r0, s14\n\t"
        "add lr, r0, #1024\n\t"
        "3:\n\t"
        "ldrd r4, r5, [r0, #0]\n\t"
        "ldrd r6, r7, [r0, #64]\n\t"
        "add r8, r4, r6\n\t"
        "add r9, r5, r7\n\t"
        "sub r4, r4, r6\n\t"
        "sub r5, r5, r7\n\t"
        "ldrd r6, r7, [r0, #128]\n\t"
        "ldrd r10, r11, [r0, #192]\n\t"
        "add r2, r6, r10\n\t"
        "add r3, r7, r11\n\t"
        "sub r6, r6, r10\n\t"
        "sub r7, r7, r11\n\t"
        "add r10, r8, r2\n\t"
        "add r11, r9, r3\n\t"
        "strd r10, r11, [r0, #0]\n\t"
        "sub r8, r8, r2\n\t"
        "sub r9, r9, r3\n\t"
        "strd r8, r9, [r0, #128]\n\t"
        "sub r10, r4, r7\n\t"
        "add r11, r5, r6\n\t"
        "strd r10, r11, [r0, #64]\n\t"
        "add r4, r4, r7\n\t"
        "sub r5, r5, r6\n\t"
        "strd r4, r5, [r0, #192]\n\t"
        "add r0, r0, #256\n\t"
        "cmp r0, lr\n\t"
        "bne 3b\n\t"

        // j = 1..7 (idx1 = 8*j = byte_off in dst!)
        "mov r12, #8\n\t"
        "4:\n\t"
        "vmov r2, s15\n\t"
        "ldr r1, [r2, r12, lsl #2]\n\t"
        "vmov s0, r1\n\t"
        "ldr r1, [r2, r12, lsl #3]\n\t"
        "vmov s1, r1\n\t"
        "add r3, r12, r12, lsl #1\n\t"
        "ldr r1, [r2, r3, lsl #2]\n\t"
        "vmov s2, r1\n\t"
        "vmov r0, s14\n\t"
        "add r0, r0, r12\n\t"
        "add lr, r0, #1024\n\t"
        "5:\n\t"
        "ldrd r2, r3, [r0, #64]\n\t"
        "vmov r1, s1\n\t"
        "smulwb r4, r2, r1\n\t"
        "smulwt r5, r3, r1\n\t"
        "sub r4, r4, r5\n\t"
        "smulwt r5, r2, r1\n\t"
        "smlawb r5, r3, r1, r5\n\t"
        "ldrd r2, r3, [r0, #0]\n\t"
        "add r6, r2, r4, lsl #1\n\t"
        "add r7, r3, r5, lsl #1\n\t"
        "sub r8, r2, r4, lsl #1\n\t"
        "sub r9, r3, r5, lsl #1\n\t"
        "ldrd r2, r3, [r0, #128]\n\t"
        "vmov r1, s0\n\t"
        "smulwb r4, r2, r1\n\t"
        "smulwt r5, r3, r1\n\t"
        "sub r4, r4, r5\n\t"
        "smulwt r5, r2, r1\n\t"
        "smlawb r5, r3, r1, r5\n\t"
        "ldrd r2, r3, [r0, #192]\n\t"
        "vmov r1, s2\n\t"
        "smulwb r10, r2, r1\n\t"
        "smulwt r11, r3, r1\n\t"
        "sub r10, r10, r11\n\t"
        "smulwt r11, r2, r1\n\t"
        "smlawb r11, r3, r1, r11\n\t"
        "add r2, r4, r10\n\t"
        "sub r4, r4, r10\n\t"
        "add r3, r5, r11\n\t"
        "sub r5, r5, r11\n\t"
        "add r10, r6, r2, lsl #1\n\t"
        "add r11, r7, r3, lsl #1\n\t"
        "strd r10, r11, [r0, #0]\n\t"
        "sub r6, r6, r2, lsl #1\n\t"
        "sub r7, r7, r3, lsl #1\n\t"
        "strd r6, r7, [r0, #128]\n\t"
        "sub r10, r8, r5, lsl #1\n\t"
        "add r11, r9, r4, lsl #1\n\t"
        "strd r10, r11, [r0, #64]\n\t"
        "add r8, r8, r5, lsl #1\n\t"
        "sub r9, r9, r4, lsl #1\n\t"
        "strd r8, r9, [r0, #192]\n\t"
        "add r0, r0, #256\n\t"
        "cmp r0, lr\n\t"
        "bne 5b\n\t"
        "add r12, r12, #8\n\t"
        "cmp r12, #64\n\t"
        "bne 4b\n\t"

        // ---- Pass 4: Stages 6+7 fused Radix-4 + SSAT+PKHBT pack directly to out_time ----
        // j = 0 (w1=w2=w3=1)
        "vmov r0, s14\n\t"
        "vmov r1, s13\n\t"               // r1 = out_time
        "ldrd r4, r5, [r0, #0]\n\t"
        "ldrd r6, r7, [r0, #256]\n\t"
        "add r8, r4, r6\n\t"
        "add r9, r5, r7\n\t"
        "sub r4, r4, r6\n\t"
        "sub r5, r5, r7\n\t"
        "ldrd r6, r7, [r0, #512]\n\t"
        "ldrd r10, r11, [r0, #768]\n\t"
        "add r2, r6, r10\n\t"
        "add r3, r7, r11\n\t"
        "sub r6, r6, r10\n\t"
        "sub r7, r7, r11\n\t"
        "add r10, r8, r2\n\t"
        "add r11, r9, r3\n\t"
        "ssat r10, #16, r10\n\t"
        "ssat r11, #16, r11\n\t"
        "pkhbt r10, r10, r11, lsl #16\n\t"
        "str r10, [r1, #0]\n\t"
        "sub r8, r8, r2\n\t"
        "sub r9, r9, r3\n\t"
        "ssat r8, #16, r8\n\t"
        "ssat r9, #16, r9\n\t"
        "pkhbt r8, r8, r9, lsl #16\n\t"
        "str r8, [r1, #256]\n\t"
        "sub r10, r4, r7\n\t"
        "add r11, r5, r6\n\t"
        "ssat r10, #16, r10\n\t"
        "ssat r11, #16, r11\n\t"
        "pkhbt r10, r10, r11, lsl #16\n\t"
        "str r10, [r1, #128]\n\t"
        "add r4, r4, r7\n\t"
        "sub r5, r5, r6\n\t"
        "ssat r4, #16, r4\n\t"
        "ssat r5, #16, r5\n\t"
        "pkhbt r4, r4, r5, lsl #16\n\t"
        "str r4, [r1, #384]\n\t"
        "add r1, r1, #4\n\t"
        "vmov s13, r1\n\t"

        // j = 1..31 (p0 = dst + 8..248, out_p = out_time + 4..124, idx1 = 2, 4, ..., 62)
        "add r0, r0, #8\n\t"
        "vmov lr, s15\n\t"
        "mov r12, #2\n\t"
        "6:\n\t"
        "ldrd r2, r3, [r0, #256]\n\t"
        "ldr r1, [lr, r12, lsl #3]\n\t"
        "smulwb r4, r2, r1\n\t"
        "smulwt r5, r3, r1\n\t"
        "sub r4, r4, r5\n\t"
        "smulwt r5, r2, r1\n\t"
        "smlawb r5, r3, r1, r5\n\t"
        "ldrd r2, r3, [r0, #0]\n\t"
        "add r6, r2, r4, lsl #1\n\t"
        "add r7, r3, r5, lsl #1\n\t"
        "sub r8, r2, r4, lsl #1\n\t"
        "sub r9, r3, r5, lsl #1\n\t"
        "ldrd r2, r3, [r0, #512]\n\t"
        "ldr r1, [lr, r12, lsl #2]\n\t"
        "smulwb r4, r2, r1\n\t"
        "smulwt r5, r3, r1\n\t"
        "sub r4, r4, r5\n\t"
        "smulwt r5, r2, r1\n\t"
        "smlawb r5, r3, r1, r5\n\t"
        "ldrd r2, r3, [r0, #768]\n\t"
        "add r1, r12, r12, lsl #1\n\t"
        "ldr r1, [lr, r1, lsl #2]\n\t"
        "smulwb r10, r2, r1\n\t"
        "smulwt r11, r3, r1\n\t"
        "sub r10, r10, r11\n\t"
        "smulwt r11, r2, r1\n\t"
        "smlawb r11, r3, r1, r11\n\t"
        "add r2, r4, r10\n\t"
        "sub r4, r4, r10\n\t"
        "add r3, r5, r11\n\t"
        "sub r5, r5, r11\n\t"
        "vmov r1, s13\n\t"
        "add r10, r6, r2, lsl #1\n\t"
        "add r11, r7, r3, lsl #1\n\t"
        "ssat r10, #16, r10\n\t"
        "ssat r11, #16, r11\n\t"
        "pkhbt r10, r10, r11, lsl #16\n\t"
        "str r10, [r1, #0]\n\t"
        "sub r6, r6, r2, lsl #1\n\t"
        "sub r7, r7, r3, lsl #1\n\t"
        "ssat r6, #16, r6\n\t"
        "ssat r7, #16, r7\n\t"
        "pkhbt r6, r6, r7, lsl #16\n\t"
        "str r6, [r1, #256]\n\t"
        "sub r10, r8, r5, lsl #1\n\t"
        "add r11, r9, r4, lsl #1\n\t"
        "ssat r10, #16, r10\n\t"
        "ssat r11, #16, r11\n\t"
        "pkhbt r10, r10, r11, lsl #16\n\t"
        "str r10, [r1, #128]\n\t"
        "add r8, r8, r5, lsl #1\n\t"
        "sub r9, r9, r4, lsl #1\n\t"
        "ssat r8, #16, r8\n\t"
        "ssat r9, #16, r9\n\t"
        "pkhbt r8, r8, r9, lsl #16\n\t"
        "str r8, [r1, #384]\n\t"
        "add r1, r1, #4\n\t"
        "vmov s13, r1\n\t"
        "add r0, r0, #8\n\t"
        "add r12, r12, #2\n\t"
        "cmp r12, #64\n\t"
        "bne 6b\n\t"

        "pop {r4-r11, pc}\n\t"
    );
}
#endif

void SPLDSL_RAM_FUNC(real_ifft_256)(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = 128;
    const float pre = scale * (1.0f / 128.0f);
    const float hpre = pre * 0.5f;
    const float* cos_f = g_twiddles.cos_n256;
    const float* sin_f = g_twiddles.sin_n256;
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1) && defined(__ARM_FP)
    static_assert(offsetof(FftTwiddles, bitrev32) - offsetof(FftTwiddles, w_q15) == 1024,
                  "bitrev32 must immediately follow w_q15[256]");
    alignas(8) int32_t src[M * 2];
    alignas(8) int32_t dst[M * 2];
    src[0] = static_cast<int32_t>((tones[0].re + tones[0].im) * hpre);
    src[1] = static_cast<int32_t>((tones[0].re - tones[0].im) * hpre);
    // Check whether tones[1..31] are all zero (always true on Annex A DS Showtime) so k=1..31
    // can run completely branchless without per-tone vcmp+vmrs pipeline stalls.
    uint32_t lo_nz = 0;
    const uint32_t* t_u32 = reinterpret_cast<const uint32_t*>(tones + 1);
    for (size_t i = 0; i < 62; i += 2) {
        lo_nz |= t_u32[i] | t_u32[i + 1];
    }
    if (lo_nz == 0u) {
        for (size_t k = 1; k <= 31; ++k) {
            const size_t m = M - k;
            const float sr = tones[m].re * hpre;
            const float si = -tones[m].im * hpre;
            const float wr = cos_f[k];
            const float wi = sin_f[k];
            const float tr =  wi * sr + wr * si;
            const float ti = -wr * sr + wi * si;
            src[2 * k]     = static_cast<int32_t>(sr + tr);
            src[2 * k + 1] = static_cast<int32_t>(si + ti);
            src[2 * m]     = static_cast<int32_t>(sr - tr);
            src[2 * m + 1] = static_cast<int32_t>(ti - si);
        }
    } else {
        for (size_t k = 1; k <= 31; ++k) {
            const size_t m = M - k;
            const float xr = tones[k].re;
            const float xi = tones[k].im;
            const float yr = tones[m].re;
            const float yi = -tones[m].im;
            const float sr = (xr + yr) * hpre;
            const float si = (xi + yi) * hpre;
            const float dr = (xr - yr) * hpre;
            const float di = (xi - yi) * hpre;
            const float wr = cos_f[k];
            const float wi = sin_f[k];
            const float tr = -wi * dr - wr * di;
            const float ti =  wr * dr - wi * di;
            src[2 * k]     = static_cast<int32_t>(sr + tr);
            src[2 * k + 1] = static_cast<int32_t>(si + ti);
            src[2 * m]     = static_cast<int32_t>(sr - tr);
            src[2 * m + 1] = static_cast<int32_t>(ti - si);
        }
    }
    // k = 32..63: branchless FPU loop (avoids vcmp+vmrs+beq pipeline stalls).
    for (size_t k = 32; k < M / 2; ++k) {
        const size_t m = M - k;
        const float xr = tones[k].re;
        const float xi = tones[k].im;
        const float yr = tones[m].re;
        const float yi = -tones[m].im;
        const float sr = (xr + yr) * hpre;
        const float si = (xi + yi) * hpre;
        const float dr = (xr - yr) * hpre;
        const float di = (xi - yi) * hpre;
        const float wr = cos_f[k];
        const float wi = sin_f[k];
        const float tr = -wi * dr - wr * di;
        const float ti =  wr * dr - wi * di;
        src[2 * k]     = static_cast<int32_t>(sr + tr);
        src[2 * k + 1] = static_cast<int32_t>(si + ti);
        src[2 * m]     = static_cast<int32_t>(sr - tr);
        src[2 * m + 1] = static_cast<int32_t>(ti - si);
    }
    src[M]     = static_cast<int32_t>(tones[M / 2].re * pre);
    src[M + 1] = static_cast<int32_t>(-tones[M / 2].im * pre);
    complex_ifft128_q15_asm(src, dst, out_time, g_twiddles.w_q15);
#else
    int32_t re[M], im[M];
    re[0] = static_cast<int32_t>((tones[0].re + tones[0].im) * hpre);
    im[0] = static_cast<int32_t>((tones[0].re - tones[0].im) * hpre);
    for (size_t k = 1; k < M / 2; ++k) {
        const size_t m = M - k;
        const float xr = tones[k].re;
        const float xi = tones[k].im;
        const float yr = tones[m].re;
        const float yi = -tones[m].im;
        if (xr == 0.0f && xi == 0.0f && yr == 0.0f && yi == 0.0f) {
            re[k] = 0; im[k] = 0;
            re[m] = 0; im[m] = 0;
            continue;
        }
        const float sr = (xr + yr) * hpre;
        const float si = (xi + yi) * hpre;
        const float dr = (xr - yr) * hpre;
        const float di = (xi - yi) * hpre;
        const float wr = cos_f[k];
        const float wi = sin_f[k];
        const float tr = -wi * dr - wr * di;
        const float ti =  wr * dr - wi * di;
        re[k] = static_cast<int32_t>(sr + tr);
        im[k] = static_cast<int32_t>(si + ti);
        re[m] = static_cast<int32_t>(sr - tr);
        im[m] = static_cast<int32_t>(ti - si);
    }
    re[M / 2] = static_cast<int32_t>(tones[M / 2].re * pre);
    im[M / 2] = static_cast<int32_t>(-tones[M / 2].im * pre);
    complex_fft128_q15(re, im);
    for (size_t i = 0; i < M; ++i) {
        out_time[2 * i]     = clamp_i16(re[i]);
        out_time[2 * i + 1] = clamp_i16(im[i]);
    }
#endif
}

void SPLDSL_RAM_FUNC(real_ifft_256_q4_ds)(const int32_t tones_q4[kDsNumTones * 2], int16_t out_time[kDsFftN]) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = 128;
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1) && defined(__ARM_FP)
    static_assert(offsetof(FftTwiddles, bitrev32) - offsetof(FftTwiddles, w_q15) == 1024,
                  "bitrev32 must immediately follow w_q15[256]");
    alignas(8) int32_t src[M * 2];
    alignas(8) int32_t dst[M * 2];
    const uint32_t* wq = g_twiddles.w_q15;
    src[0] = 0;
    src[1] = 0;
    // k = 1..31: tones[k] == 0 (Annex A DS guardband), only tones[128-k] active.
    for (size_t k = 1; k <= 31; ++k) {
        const size_t m = M - k;
        const int32_t sr = tones_q4[2 * m];
        const int32_t si = -tones_q4[2 * m + 1];
        const uint32_t w = wq[k];
        int32_t tr, ti, tmp;
        __asm__(
            "smulwt %0, %3, %5\n\t"
            "smlawb %0, %4, %5, %0\n\t"
            "smulwt %1, %4, %5\n\t"
            "smulwb %2, %3, %5\n\t"
            "sub    %1, %1, %2\n\t"
            : "=&r"(tr), "=&r"(ti), "=&r"(tmp)
            : "r"(sr), "r"(si), "r"(w)
        );
        tr <<= 1;
        ti <<= 1;
        src[2 * k]     = (sr + tr + 8) >> 4;
        src[2 * k + 1] = (si + ti + 8) >> 4;
        src[2 * m]     = (sr - tr + 8) >> 4;
        src[2 * m + 1] = (ti - si + 8) >> 4;
    }
    // k = 32..63: both tones[k] and tones[128-k] active.
    for (size_t k = 32; k < M / 2; ++k) {
        const size_t m = M - k;
        const int32_t xr = tones_q4[2 * k];
        const int32_t xi = tones_q4[2 * k + 1];
        const int32_t yr = tones_q4[2 * m];
        const int32_t yi = -tones_q4[2 * m + 1];
        const int32_t sr = xr + yr;
        const int32_t si = xi + yi;
        const int32_t dr = xr - yr;
        const int32_t di = xi - yi;
        const uint32_t w = wq[k];
        int32_t tr, ti, tmp;
        __asm__(
            "smulwt %0, %3, %5\n\t"
            "smlawb %0, %4, %5, %0\n\t"
            "smulwb %1, %3, %5\n\t"
            "smulwt %2, %4, %5\n\t"
            "sub    %1, %1, %2\n\t"
            : "=&r"(tr), "=&r"(ti), "=&r"(tmp)
            : "r"(dr), "r"(di), "r"(w)
        );
        tr = -(tr << 1);
        ti <<= 1;
        src[2 * k]     = (sr + tr + 8) >> 4;
        src[2 * k + 1] = (si + ti + 8) >> 4;
        src[2 * m]     = (sr - tr + 8) >> 4;
        src[2 * m + 1] = (ti - si + 8) >> 4;
    }
    src[M]     = (tones_q4[M] + 4) >> 3;
    src[M + 1] = (-tones_q4[M + 1] + 4) >> 3;
    complex_ifft128_q15_asm(src, dst, out_time, wq);
#else
    int32_t re[M], im[M];
    re[0] = 0;
    im[0] = 0;
    const int16_t* cq = g_twiddles.cos_q15;
    const int16_t* sq = g_twiddles.sin_q15;
    for (size_t k = 1; k <= 31; ++k) {
        const size_t m = M - k;
        const int32_t sr = tones_q4[2 * m];
        const int32_t si = -tones_q4[2 * m + 1];
        const int32_t tr = static_cast<int32_t>((static_cast<int64_t>(sr) * sq[k] + static_cast<int64_t>(si) * cq[k]) >> 15);
        const int32_t ti = static_cast<int32_t>((static_cast<int64_t>(si) * sq[k] - static_cast<int64_t>(sr) * cq[k]) >> 15);
        re[k] = (sr + tr + 8) >> 4;
        im[k] = (si + ti + 8) >> 4;
        re[m] = (sr - tr + 8) >> 4;
        im[m] = (ti - si + 8) >> 4;
    }
    for (size_t k = 32; k < M / 2; ++k) {
        const size_t m = M - k;
        const int32_t xr = tones_q4[2 * k], xi = tones_q4[2 * k + 1];
        const int32_t yr = tones_q4[2 * m], yi = -tones_q4[2 * m + 1];
        const int32_t sr = xr + yr, si = xi + yi;
        const int32_t dr = xr - yr, di = xi - yi;
        const int32_t tr = -static_cast<int32_t>((static_cast<int64_t>(dr) * sq[k] + static_cast<int64_t>(di) * cq[k]) >> 15);
        const int32_t ti =  static_cast<int32_t>((static_cast<int64_t>(dr) * cq[k] - static_cast<int64_t>(di) * sq[k]) >> 15);
        re[k] = (sr + tr + 8) >> 4;
        im[k] = (si + ti + 8) >> 4;
        re[m] = (sr - tr + 8) >> 4;
        im[m] = (ti - si + 8) >> 4;
    }
    re[M / 2] = (tones_q4[M] + 4) >> 3;
    im[M / 2] = (-tones_q4[M + 1] + 4) >> 3;
    complex_fft128_q15(re, im);
    for (size_t i = 0; i < M; ++i) {
        out_time[2 * i]     = clamp_i16(re[i]);
        out_time[2 * i + 1] = clamp_i16(im[i]);
    }
#endif
}

static __attribute__((always_inline)) inline void emit_narrow_ds_quads(
    const uint32_t ep_em[65], const uint32_t op_om[65],
    int32_t pr, int32_t pi, int16_t out_time[kDsFftN]) {
    {
        const int32_t ep0 = static_cast<int16_t>(ep_em[0] & 0xFFFFu);
        const int32_t op0 = static_cast<int16_t>(op_om[0] & 0xFFFFu);
        out_time[0]   = clamp_i16(ep0 + op0 + pr);
        out_time[128] = clamp_i16(ep0 - op0 + pr);
        const int32_t epq = static_cast<int16_t>(ep_em[64] & 0xFFFFu);
        const int32_t opq = static_cast<int16_t>(op_om[64] & 0xFFFFu);
        out_time[64]  = clamp_i16(epq + opq + pr);
        out_time[192] = clamp_i16(epq - opq + pr);
    }
#if defined(__ARM_FEATURE_DSP) && (__ARM_FEATURE_DSP == 1)
    auto pack_p = [](int32_t lo, int32_t hi) -> uint32_t {
        return static_cast<uint32_t>(static_cast<uint16_t>(clamp_i16(lo))) |
               (static_cast<uint32_t>(static_cast<uint16_t>(clamp_i16(hi))) << 16);
    };
    const uint32_t p0 = pack_p(pr, pr);
    const uint32_t p1 = pack_p(-pi, pi);
    const uint32_t p2 = pack_p(-pr, -pr);
    const uint32_t p3 = pack_p(pi, -pi);
    auto emit_q = [&](size_t n, uint32_t p_pack) __attribute__((always_inline)) {
        const uint32_t ee = ep_em[n];
        const uint32_t oo = op_om[n];
        uint32_t sum, dif;
        __asm__(
            "qadd16 %0, %2, %3\n\t"
            "qsub16 %1, %2, %3\n\t"
            "qadd16 %0, %0, %4\n\t"
            "qadd16 %1, %1, %4\n\t"
            : "=&r"(sum), "=&r"(dif)
            : "r"(ee), "r"(oo), "r"(p_pack)
        );
        out_time[n]        = static_cast<int16_t>(sum & 0xFFFFu);
        out_time[256u - n] = static_cast<int16_t>(sum >> 16);
        out_time[128u + n] = static_cast<int16_t>(dif & 0xFFFFu);
        out_time[128u - n] = static_cast<int16_t>(dif >> 16);
    };
    emit_q(1, p1);
    emit_q(2, p2);
    emit_q(3, p3);
    for (size_t n = 4; n < 64; n += 4) {
        emit_q(n,      p0);
        emit_q(n + 1u, p1);
        emit_q(n + 2u, p2);
        emit_q(n + 3u, p3);
    }
#else
    auto emit_q = [&](size_t n, int32_t pn, int32_t pm) __attribute__((always_inline)) {
        const uint32_t ee = ep_em[n];
        const uint32_t oo = op_om[n];
        const int32_t ep = static_cast<int16_t>(ee & 0xFFFFu);
        const int32_t em = static_cast<int16_t>(ee >> 16);
        const int32_t op = static_cast<int16_t>(oo & 0xFFFFu);
        const int32_t om = static_cast<int16_t>(oo >> 16);
        out_time[n]        = clamp_i16(ep + op + pn);
        out_time[128u - n] = clamp_i16(em - om + pm);
        out_time[128u + n] = clamp_i16(ep - op + pn);
        out_time[256u - n] = clamp_i16(em + om + pm);
    };
    const int32_t mpi = -pi, mpr = -pr;
    emit_q(1, mpi, pi);
    emit_q(2, mpr, mpr);
    emit_q(3, pi,  mpi);
    for (size_t n = 4; n < 64; n += 4) {
        emit_q(n,      pr,  pr);
        emit_q(n + 1u, mpi, pi);
        emit_q(n + 2u, mpr, mpr);
        emit_q(n + 3u, pi,  mpi);
    }
#endif
}

void SPLDSL_RAM_FUNC(real_ifft_256_narrow_ds)(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale) {
    if (!g_narrow_ifft.inited) g_narrow_ifft.init();
    const float fac = scale * (1.0f / 256.0f);
    const int32_t pr = static_cast<int32_t>(tones[kDsPilotTone].re * (2.0f * fac));
    const int32_t pi = static_cast<int32_t>(tones[kDsPilotTone].im * (2.0f * fac));

    const uint32_t ri_e[8] = {
        pack_i16_pair(tones[34].re * fac, tones[36].re * fac),
        pack_i16_pair(tones[38].re * fac, tones[40].re * fac),
        pack_i16_pair(tones[42].re * fac, tones[44].re * fac),
        pack_i16_pair(tones[46].re * fac, 0.0f),
        pack_i16_pair(-tones[34].im * fac, -tones[36].im * fac),
        pack_i16_pair(-tones[38].im * fac, -tones[40].im * fac),
        pack_i16_pair(-tones[42].im * fac, -tones[44].im * fac),
        pack_i16_pair(-tones[46].im * fac, 0.0f),
    };
    const uint32_t ri_o[8] = {
        pack_i16_pair(tones[33].re * fac, tones[35].re * fac),
        pack_i16_pair(tones[37].re * fac, tones[39].re * fac),
        pack_i16_pair(tones[41].re * fac, tones[43].re * fac),
        pack_i16_pair(tones[45].re * fac, tones[47].re * fac),
        pack_i16_pair(-tones[33].im * fac, -tones[35].im * fac),
        pack_i16_pair(-tones[37].im * fac, -tones[39].im * fac),
        pack_i16_pair(-tones[41].im * fac, -tones[43].im * fac),
        pack_i16_pair(-tones[45].im * fac, -tones[47].im * fac),
    };
    uint32_t ep_em[65];
    uint32_t op_om[65];
    ifft_dot4_pair_asm(ri_e, &g_narrow_ifft.ds_e[0][0], ep_em, 65u);
    ifft_dot4_pair_asm(ri_o, &g_narrow_ifft.ds_o[0][0], op_om, 65u);
    emit_narrow_ds_quads(ep_em, op_om, pr, pi, out_time);
}

void SPLDSL_RAM_FUNC(real_ifft_256_narrow_ds_q4)(const int32_t tones_q4[kDsNumTones * 2], int16_t out_time[kDsFftN]) {
    if (!g_narrow_ifft.inited) g_narrow_ifft.init();
    auto pack_q4 = [](int32_t a, int32_t b) -> uint32_t {
        return static_cast<uint32_t>(static_cast<uint16_t>(clamp_i16(a >> 4))) |
               (static_cast<uint32_t>(static_cast<uint16_t>(clamp_i16(b >> 4))) << 16);
    };
    const int32_t pr = tones_q4[2 * kDsPilotTone] >> 3;
    const int32_t pi = tones_q4[2 * kDsPilotTone + 1] >> 3;
    const uint32_t ri_e[8] = {
        pack_q4(tones_q4[68],  tones_q4[72]),
        pack_q4(tones_q4[76],  tones_q4[80]),
        pack_q4(tones_q4[84],  tones_q4[88]),
        pack_q4(tones_q4[92],  0),
        pack_q4(-tones_q4[69], -tones_q4[73]),
        pack_q4(-tones_q4[77], -tones_q4[81]),
        pack_q4(-tones_q4[85], -tones_q4[89]),
        pack_q4(-tones_q4[93], 0),
    };
    const uint32_t ri_o[8] = {
        pack_q4(tones_q4[66],  tones_q4[70]),
        pack_q4(tones_q4[74],  tones_q4[78]),
        pack_q4(tones_q4[82],  tones_q4[86]),
        pack_q4(tones_q4[90],  tones_q4[94]),
        pack_q4(-tones_q4[67], -tones_q4[71]),
        pack_q4(-tones_q4[75], -tones_q4[79]),
        pack_q4(-tones_q4[83], -tones_q4[87]),
        pack_q4(-tones_q4[91], -tones_q4[95]),
    };
    uint32_t ep_em[65];
    uint32_t op_om[65];
    ifft_dot4_pair_asm(ri_e, &g_narrow_ifft.ds_e[0][0], ep_em, 65u);
    ifft_dot4_pair_asm(ri_o, &g_narrow_ifft.ds_o[0][0], op_om, 65u);
    emit_narrow_ds_quads(ep_em, op_om, pr, pi, out_time);
}

void SPLDSL_RAM_FUNC(real_ifft_128_narrow_us)(const ComplexF tones[kUsNumTones], int16_t out_time[kUs552FftN], float scale) {
    if (!g_narrow_ifft.inited) g_narrow_ifft.init();
    const float fac = scale * (1.0f / 128.0f);
    const uint32_t ri_e[10] = {
        pack_i16_pair(tones[8].re * fac,  tones[10].re * fac),
        pack_i16_pair(tones[12].re * fac, tones[14].re * fac),
        pack_i16_pair(tones[16].re * fac, tones[18].re * fac),
        pack_i16_pair(tones[20].re * fac, tones[22].re * fac),
        pack_i16_pair(tones[24].re * fac, 0.0f),
        pack_i16_pair(-tones[8].im * fac,  -tones[10].im * fac),
        pack_i16_pair(-tones[12].im * fac, -tones[14].im * fac),
        pack_i16_pair(-tones[16].im * fac, -tones[18].im * fac),
        pack_i16_pair(-tones[20].im * fac, -tones[22].im * fac),
        pack_i16_pair(-tones[24].im * fac, 0.0f),
    };
    const uint32_t ri_o[10] = {
        pack_i16_pair(tones[7].re * fac,  tones[9].re * fac),
        pack_i16_pair(tones[11].re * fac, tones[13].re * fac),
        pack_i16_pair(tones[15].re * fac, tones[17].re * fac),
        pack_i16_pair(tones[19].re * fac, tones[21].re * fac),
        pack_i16_pair(tones[23].re * fac, tones[25].re * fac),
        pack_i16_pair(-tones[7].im * fac,  -tones[9].im * fac),
        pack_i16_pair(-tones[11].im * fac, -tones[13].im * fac),
        pack_i16_pair(-tones[15].im * fac, -tones[17].im * fac),
        pack_i16_pair(-tones[19].im * fac, -tones[21].im * fac),
        pack_i16_pair(-tones[23].im * fac, -tones[25].im * fac),
    };
    uint32_t ep_em[33];
    uint32_t op_om[33];
    ifft_dot5_pair_asm(ri_e, &g_narrow_ifft.us128_e[0][0], ep_em, 33u);
    ifft_dot5_pair_asm(ri_o, &g_narrow_ifft.us128_o[0][0], op_om, 33u);

    {
        const int32_t ep0 = static_cast<int16_t>(ep_em[0] & 0xFFFFu);
        const int32_t op0 = static_cast<int16_t>(op_om[0] & 0xFFFFu);
        out_time[0]  = clamp_i16(ep0 + op0);
        out_time[64] = clamp_i16(ep0 - op0);
        const int32_t epq = static_cast<int16_t>(ep_em[32] & 0xFFFFu);
        const int32_t opq = static_cast<int16_t>(op_om[32] & 0xFFFFu);
        out_time[32] = clamp_i16(epq + opq);
        out_time[96] = clamp_i16(epq - opq);
    }
    for (size_t n = 1; n < 32; ++n) {
        const uint32_t ee = ep_em[n];
        const uint32_t oo = op_om[n];
        const int32_t ep = static_cast<int16_t>(ee & 0xFFFFu);
        const int32_t em = static_cast<int16_t>(ee >> 16);
        const int32_t op = static_cast<int16_t>(oo & 0xFFFFu);
        const int32_t om = static_cast<int16_t>(oo >> 16);
        out_time[n]        = clamp_i16(ep + op);
        out_time[64u - n]  = clamp_i16(em - om);
        out_time[64u + n]  = clamp_i16(ep - op);
        out_time[128u - n] = clamp_i16(em + om);
    }
}

void SPLDSL_RAM_FUNC(real_ifft_64_narrow_us)(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale) {
    real_ifft_64(tones, out_time, scale);
}

void SPLDSL_RAM_FUNC(complex_fft64_q15)(int32_t re[64], int32_t im[64]) {
    static constexpr uint8_t SPLDSL_RAM_DATA("bitrev64_q15") kBitRev64[64] = {
        0,32,16,48,8,40,24,56,4,36,20,52,12,44,28,60,
        2,34,18,50,10,42,26,58,6,38,22,54,14,46,30,62,
        1,33,17,49,9,41,25,57,5,37,21,53,13,45,29,61,
        3,35,19,51,11,43,27,59,7,39,23,55,15,47,31,63
    };
    for (size_t i = 0; i < 64; ++i) {
        size_t j = kBitRev64[i];
        if (i < j) {
            int32_t tr = re[i]; re[i] = re[j]; re[j] = tr;
            int32_t ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (size_t i = 0; i < 64; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }
    for (size_t i = 0; i < 64; i += 4) {
        int32_t u0r = re[i], u0i = im[i], v0r = re[i + 2], v0i = im[i + 2];
        re[i] = u0r + v0r; im[i] = u0i + v0i;
        re[i + 2] = u0r - v0r; im[i + 2] = u0i - v0i;
        int32_t u1r = re[i + 1], u1i = im[i + 1];
        int32_t v1r = -im[i + 3], v1i = re[i + 3]; // inverse: * (+j)
        re[i + 1] = u1r + v1r; im[i + 1] = u1i + v1i;
        re[i + 3] = u1r - v1r; im[i + 3] = u1i - v1i;
    }
    const int16_t* cos_t = g_twiddles.cos_q15;
    const int16_t* sin_t = g_twiddles.sin_q15;
    for (size_t len = 8; len <= 64; len <<= 1) {
        const size_t half = len >> 1;
        const size_t step = 256 / len;
        for (size_t j = 0; j < half; ++j) {
            const size_t idx = j * step;
            const int32_t wr = cos_t[idx];
            const int32_t wi = sin_t[idx]; // inverse: +sin
            for (size_t i = j; i < 64; i += len) {
                int32_t ur = re[i], ui = im[i];
                int32_t xr = re[i + half], xi = im[i + half];
                int32_t vr = (xr * wr - xi * wi) >> 15;
                int32_t vi = (xr * wi + xi * wr) >> 15;
                re[i] = ur + vr; im[i] = ui + vi;
                re[i + half] = ur - vr; im[i + half] = ui - vi;
            }
        }
    }
}

void SPLDSL_RAM_FUNC(real_ifft_128)(const ComplexF tones[64], int16_t out_time[128], float scale) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = 64;
    // Scale tones with 1/64 fused before the FFT so intermediate stages never overflow
    // int32_t when multiplied by Q15 twiddles (|re| * 32767 < 2^31).
    const float pre = scale * (1.0f / 64.0f);
    int32_t re[M], im[M];
    re[0] = static_cast<int32_t>(0.5f * (tones[0].re + tones[0].im) * pre);
    im[0] = static_cast<int32_t>(0.5f * (tones[0].re - tones[0].im) * pre);
    const float* cos_f = g_twiddles.cos_n256;
    const float* sin_f = g_twiddles.sin_n256;
    for (size_t k = 1; k < M; ++k) {
        float xr = tones[k].re;
        float xi = tones[k].im;
        float yr = tones[M - k].re;
        float yi = -tones[M - k].im;
        if (xr == 0.0f && xi == 0.0f && yr == 0.0f && yi == 0.0f) {
            re[k] = 0;
            im[k] = 0;
            continue;
        }
        float sr = 0.5f * (xr + yr);
        float si = 0.5f * (xi + yi);
        float dr = 0.5f * (xr - yr);
        float di = 0.5f * (xi - yi);
        float wr = cos_f[k * 2];
        float wi = sin_f[k * 2];
        float tr = -wi * dr - wr * di;
        float ti =  wr * dr - wi * di;
        re[k] = static_cast<int32_t>((sr + tr) * pre);
        im[k] = static_cast<int32_t>((si + ti) * pre);
    }
    complex_fft64_q15(re, im);
    for (size_t i = 0; i < M; ++i) {
        int32_t v0 = re[i];
        int32_t v1 = im[i];
        if (v0 > 32767) v0 = 32767; else if (v0 < -32767) v0 = -32767;
        if (v1 > 32767) v1 = 32767; else if (v1 < -32767) v1 = -32767;
        out_time[2 * i]     = static_cast<int16_t>(v0);
        out_time[2 * i + 1] = static_cast<int16_t>(v1);
    }
}

void SPLDSL_RAM_FUNC(real_fft_256)(const int16_t in_time[kDsFftN], ComplexF tones[kDsNumTones]) {
    real_fft_impl<kDsFftN>(in_time, tones);
}

void SPLDSL_RAM_FUNC(complex_fft32_q15)(int32_t re[32], int32_t im[32]) {
    static constexpr uint8_t SPLDSL_RAM_DATA("bitrev32_q15") kBitRev32[32] = {
        0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30,
        1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31
    };
    for (size_t i = 0; i < 32; ++i) {
        size_t j = kBitRev32[i];
        if (i < j) {
            int32_t tr = re[i]; re[i] = re[j]; re[j] = tr;
            int32_t ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (size_t i = 0; i < 32; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }
    for (size_t i = 0; i < 32; i += 4) {
        int32_t u0r = re[i], u0i = im[i], v0r = re[i + 2], v0i = im[i + 2];
        re[i] = u0r + v0r; im[i] = u0i + v0i;
        re[i + 2] = u0r - v0r; im[i + 2] = u0i - v0i;
        int32_t u1r = re[i + 1], u1i = im[i + 1];
        int32_t v1r = -im[i + 3], v1i = re[i + 3]; // inverse: * (+j)
        re[i + 1] = u1r + v1r; im[i + 1] = u1i + v1i;
        re[i + 3] = u1r - v1r; im[i + 3] = u1i - v1i;
    }
    const int16_t* cos_t = g_twiddles.cos_q15;
    const int16_t* sin_t = g_twiddles.sin_q15;
    for (size_t len = 8; len <= 32; len <<= 1) {
        const size_t half = len >> 1;
        const size_t step = 256 / len;
        for (size_t j = 0; j < half; ++j) {
            const size_t idx = j * step;
            const int32_t wr = cos_t[idx];
            const int32_t wi = sin_t[idx]; // inverse: +sin
            for (size_t i = j; i < 32; i += len) {
                int32_t ur = re[i], ui = im[i];
                int32_t xr = re[i + half], xi = im[i + half];
                int32_t vr = (xr * wr - xi * wi) >> 15;
                int32_t vi = (xr * wi + xi * wr) >> 15;
                re[i] = ur + vr; im[i] = ui + vi;
                re[i + half] = ur - vr; im[i + half] = ui - vi;
            }
        }
    }
}

void SPLDSL_RAM_FUNC(real_ifft_64)(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale) {
    if (!g_twiddles.inited) g_twiddles.init();
    constexpr size_t M = 32;
    const float pre = scale * (1.0f / 32.0f);
    int32_t re[M], im[M];
    re[0] = static_cast<int32_t>(0.5f * (tones[0].re + tones[0].im) * pre);
    im[0] = static_cast<int32_t>(0.5f * (tones[0].re - tones[0].im) * pre);
    const float* cos_f = g_twiddles.cos_n256;
    const float* sin_f = g_twiddles.sin_n256;
    for (size_t k = 1; k < M; ++k) {
        float xr = tones[k].re;
        float xi = tones[k].im;
        float yr = tones[M - k].re;
        float yi = -tones[M - k].im;
        if (xr == 0.0f && xi == 0.0f && yr == 0.0f && yi == 0.0f) {
            re[k] = 0;
            im[k] = 0;
            continue;
        }
        float sr = 0.5f * (xr + yr);
        float si = 0.5f * (xi + yi);
        float dr = 0.5f * (xr - yr);
        float di = 0.5f * (xi - yi);
        float wr = cos_f[k * 4];
        float wi = sin_f[k * 4];
        float tr = -wi * dr - wr * di;
        float ti =  wr * dr - wi * di;
        re[k] = static_cast<int32_t>((sr + tr) * pre);
        im[k] = static_cast<int32_t>((si + ti) * pre);
    }
    complex_fft32_q15(re, im);
    for (size_t i = 0; i < M; ++i) {
        int32_t v0 = re[i];
        int32_t v1 = im[i];
        if (v0 > 32767) v0 = 32767; else if (v0 < -32767) v0 = -32767;
        if (v1 > 32767) v1 = 32767; else if (v1 < -32767) v1 = -32767;
        out_time[2 * i]     = static_cast<int16_t>(v0);
        out_time[2 * i + 1] = static_cast<int16_t>(v1);
    }
}

void SPLDSL_RAM_FUNC(real_fft_64)(const int16_t in_time[kUsFftN], ComplexF tones[kUsNumTones]) {
    real_fft_impl<kUsFftN>(in_time, tones);
}

void SPLDSL_RAM_FUNC(complex_fft16_q15)(int32_t re[16], int32_t im[16]) {
    // Bit-reversal swap pairs for N=16 (6 swaps total; avoids 16-iter LUT loop).
    auto sw = [&](size_t a, size_t b) {
        int32_t tr = re[a]; re[a] = re[b]; re[b] = tr;
        int32_t ti = im[a]; im[a] = im[b]; im[b] = ti;
    };
    sw(1, 8); sw(2, 4); sw(3, 12); sw(5, 10); sw(7, 14); sw(11, 13);

    // Stage 1 (len = 2, W = 1)
    for (size_t i = 0; i < 16; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }
    // Stage 2 (len = 4, W0 = 1, W1 = -j)
    for (size_t i = 0; i < 16; i += 4) {
        int32_t u0r = re[i], u0i = im[i], v0r = re[i + 2], v0i = im[i + 2];
        re[i] = u0r + v0r; im[i] = u0i + v0i;
        re[i + 2] = u0r - v0r; im[i + 2] = u0i - v0i;
        int32_t u1r = re[i + 1], u1i = im[i + 1];
        int32_t v1r = im[i + 3], v1i = -re[i + 3];
        re[i + 1] = u1r + v1r; im[i + 1] = u1i + v1i;
        re[i + 3] = u1r - v1r; im[i + 3] = u1i - v1i;
    }
    // Stage 3 (len = 8, step = 12): j=0 -> W=1, j=2 -> W=-j, j=1,3 -> +/-sqrt(2)/2
    constexpr int32_t kInvSqrt2Q15 = 23170;
    for (size_t i = 0; i < 16; i += 8) {
        // j = 0: W = 1
        { int32_t ur = re[i], ui = im[i], vr = re[i+4], vi = im[i+4];
          re[i] = ur + vr; im[i] = ui + vi; re[i+4] = ur - vr; im[i+4] = ui - vi; }
        // j = 1: W = (1 - j) * inv_sqrt2
        { int32_t ur = re[i+1], ui = im[i+1], xr = re[i+5], xi = im[i+5];
          int32_t vr = ((xr + xi) * kInvSqrt2Q15) >> 15;
          int32_t vi = ((xi - xr) * kInvSqrt2Q15) >> 15;
          re[i+1] = ur + vr; im[i+1] = ui + vi; re[i+5] = ur - vr; im[i+5] = ui - vi; }
        // j = 2: W = -j
        { int32_t ur = re[i+2], ui = im[i+2], vr = im[i+6], vi = -re[i+6];
          re[i+2] = ur + vr; im[i+2] = ui + vi; re[i+6] = ur - vr; im[i+6] = ui - vi; }
        // j = 3: W = (-1 - j) * inv_sqrt2
        { int32_t ur = re[i+3], ui = im[i+3], xr = re[i+7], xi = im[i+7];
          int32_t vr = ((xi - xr) * kInvSqrt2Q15) >> 15;
          int32_t vi = (-(xr + xi) * kInvSqrt2Q15) >> 15;
          re[i+3] = ur + vr; im[i+3] = ui + vi; re[i+7] = ur - vr; im[i+7] = ui - vi; }
    }
    // Stage 4 (len = 16, step = 6): j=0 W=1, j=4 W=-j, remaining j=1,2,3,5,6,7
    { int32_t ur = re[0], ui = im[0], vr = re[8], vi = im[8];
      re[0] = ur + vr; im[0] = ui + vi; re[8] = ur - vr; im[8] = ui - vi; }
    { int32_t ur = re[4], ui = im[4], vr = im[12], vi = -re[12];
      re[4] = ur + vr; im[4] = ui + vi; re[12] = ur - vr; im[12] = ui - vi; }
    const int16_t* c96 = g_twiddles.cos96_q15;
    const int16_t* s96 = g_twiddles.sin96_q15;
    auto bfly16 = [&](size_t j) {
        int32_t wr = c96[j * 6];
        int32_t wi = -s96[j * 6];
        int32_t ur = re[j], ui = im[j], xr = re[j + 8], xi = im[j + 8];
        int32_t vr = (xr * wr - xi * wi) >> 15;
        int32_t vi = (xr * wi + xi * wr) >> 15;
        re[j] = ur + vr; im[j] = ui + vi;
        re[j + 8] = ur - vr; im[j + 8] = ui - vi;
    };
    bfly16(1); bfly16(2); bfly16(3); bfly16(5); bfly16(6); bfly16(7);
}

void SPLDSL_RAM_FUNC(real_fft_96)(const int16_t in_time[kRx414FftN], ComplexF tones[kRx414NumTones],
                                    size_t first, size_t last, size_t extra_tone) {
    // Fast 4-fold quarter-wave LDMIA+SMLAD DFT for US (7..25 narrow or 7..31 full-band)
    // and DS narrowband (33..47 + pilot alias 32).
    const bool fast_us = (first == kUsFirstTone &&
                          (last == kRx414UsLastTone || last == kUsLastTone) &&
                          extra_tone == 0u);
    const bool fast_ds = (first == kRx414DsFirstTone && last == kRx414DsLastTone &&
                          (extra_tone == 0u || extra_tone == 32u));
    if (fast_us || fast_ds) {
        if (!g_narrow_fft96.inited) g_narrow_fft96.init();
        auto pack2 = [](int32_t lo, int32_t hi) -> uint32_t {
            return static_cast<uint32_t>(static_cast<uint16_t>(lo)) |
                   (static_cast<uint32_t>(static_cast<uint16_t>(hi)) << 16);
        };
        uint32_t re_e32[12], re_o32[12], im_e32[12], im_o32[12];
        const int32_t x0  = in_time[0]  >> 3;
        const int32_t x24 = in_time[24] >> 3;
        const int32_t x48 = in_time[48] >> 3;
        const int32_t x72 = in_time[72] >> 3;
        const float re_e24_f = static_cast<float>((x24 + x72) * 8);
        {
            const int32_t a1 = in_time[1] >> 3, d1 = in_time[95] >> 3;
            const int32_t b1 = in_time[47] >> 3, c1 = in_time[49] >> 3;
            const int32_t ap1 = a1 + d1, am1 = a1 - d1;
            const int32_t bp1 = b1 + c1, bm1 = b1 - c1;
            re_e32[0] = pack2(x0 + x48,      ap1 + bp1);
            re_o32[0] = pack2(x0 - x48,      ap1 - bp1);
            im_e32[0] = pack2(0,             bm1 - am1);
            im_o32[0] = pack2(-(x24 - x72), -(am1 + bm1));
        }
        for (size_t p = 1; p < 12u; ++p) {
            const size_t n0 = 2u * p;
            const size_t n1 = n0 + 1u;
            const int32_t a0 = in_time[n0] >> 3, d0 = in_time[96u - n0] >> 3;
            const int32_t b0 = in_time[48u - n0] >> 3, c0 = in_time[48u + n0] >> 3;
            const int32_t ap0 = a0 + d0, am0 = a0 - d0;
            const int32_t bp0 = b0 + c0, bm0 = b0 - c0;
            const int32_t a1 = in_time[n1] >> 3, d1 = in_time[96u - n1] >> 3;
            const int32_t b1 = in_time[48u - n1] >> 3, c1 = in_time[48u + n1] >> 3;
            const int32_t ap1 = a1 + d1, am1 = a1 - d1;
            const int32_t bp1 = b1 + c1, bm1 = b1 - c1;
            re_e32[p] = pack2(ap0 + bp0,   ap1 + bp1);
            re_o32[p] = pack2(ap0 - bp0,   ap1 - bp1);
            im_e32[p] = pack2(bm0 - am0,   bm1 - am1);
            im_o32[p] = pack2(-(am0 + bm0), -(am1 + bm1));
        }
        constexpr float kScale = 8.0f / 4095.0f;
        int32_t acc_re[13], acc_im[13];
        if (fast_us) {
            const size_t n_even = (last == kUsLastTone) ? 12u : 9u;
            const size_t n_odd  = (last == kUsLastTone) ? 13u : 10u;
            // Even tones 8,10,...,24(30) -> slots 1,3,...,17(23).
            fft96_tones_asm(re_e32, g_narrow_fft96.c_tbl[1], acc_re, n_even);
            fft96_tones_asm(im_e32, g_narrow_fft96.s_tbl[1], acc_im, n_even);
            for (size_t i = 0; i < n_even; ++i) {
                const size_t k = 8u + 2u * i;
                tones[k].re = static_cast<float>(acc_re[i]) * kScale + (((k & 3u) == 0u) ? re_e24_f : -re_e24_f);
                tones[k].im = static_cast<float>(acc_im[i]) * kScale;
            }
            // Odd tones 7,9,...,25(31) -> slots 0,2,...,18(24).
            fft96_tones_asm(re_o32, g_narrow_fft96.c_tbl[0], acc_re, n_odd);
            fft96_tones_asm(im_o32, g_narrow_fft96.s_tbl[0], acc_im, n_odd);
            for (size_t i = 0; i < n_odd; ++i) {
                const size_t k = 7u + 2u * i;
                tones[k].re = static_cast<float>(acc_re[i]) * kScale;
                tones[k].im = static_cast<float>(acc_im[i]) * kScale;
            }
        } else {
            // DS even tones 34,36,...,46 -> slots 27,29,...,39 (7 tones); slot 25 is tone 32!
            if (extra_tone == 32u) {
                fft96_tones_asm(re_e32, g_narrow_fft96.c_tbl[25], acc_re, 8u);
                fft96_tones_asm(im_e32, g_narrow_fft96.s_tbl[25], acc_im, 8u);
                tones[32].re = static_cast<float>(acc_re[0]) * kScale + re_e24_f;
                tones[32].im = static_cast<float>(acc_im[0]) * kScale;
                for (size_t i = 0; i < 7u; ++i) {
                    const size_t k = 34u + 2u * i;
                    tones[k].re = static_cast<float>(acc_re[i + 1u]) * kScale + (((k & 3u) == 0u) ? re_e24_f : -re_e24_f);
                    tones[k].im = static_cast<float>(acc_im[i + 1u]) * kScale;
                }
            } else {
                fft96_tones_asm(re_e32, g_narrow_fft96.c_tbl[27], acc_re, 7u);
                fft96_tones_asm(im_e32, g_narrow_fft96.s_tbl[27], acc_im, 7u);
                for (size_t i = 0; i < 7u; ++i) {
                    const size_t k = 34u + 2u * i;
                    tones[k].re = static_cast<float>(acc_re[i]) * kScale + (((k & 3u) == 0u) ? re_e24_f : -re_e24_f);
                    tones[k].im = static_cast<float>(acc_im[i]) * kScale;
                }
            }
            // DS odd tones 33,35,...,47 -> slots 26,28,...,40 (8 tones, stride 2 slots).
            fft96_tones_asm(re_o32, g_narrow_fft96.c_tbl[26], acc_re, 8u);
            fft96_tones_asm(im_o32, g_narrow_fft96.s_tbl[26], acc_im, 8u);
            for (size_t i = 0; i < 8u; ++i) {
                const size_t k = 33u + 2u * i;
                tones[k].re = static_cast<float>(acc_re[i]) * kScale;
                tones[k].im = static_cast<float>(acc_im[i]) * kScale;
            }
        }
        return;
    }
    if (!g_twiddles.inited) g_twiddles.init();
    int32_t ar[16], ai[16], br[16], bi[16], cr[16], ci[16];
    for (size_t m = 0; m < 16; ++m) {
        size_t i0 = 6 * m;
        ar[m] = in_time[i0 + 0] >> 3; ai[m] = in_time[i0 + 1] >> 3;
        br[m] = in_time[i0 + 2] >> 3; bi[m] = in_time[i0 + 3] >> 3;
        cr[m] = in_time[i0 + 4] >> 3; ci[m] = in_time[i0 + 5] >> 3;
    }
    complex_fft16_q15(ar, ai);
    complex_fft16_q15(br, bi);
    complex_fft16_q15(cr, ci);

    // Allow for gain from each unscaled FFT stage. A packed input
    // has magnitude <= sqrt(2)*4096. Use Q14 after the 16-point FFT,
    // Q13 for differences, and Q12 after the radix-3 combination.
    constexpr int32_t kSqrt3HalfQ13 = 7094;
    int32_t zr[48], zi[48];
    for (size_t k = 0; k < 16; ++k) {
        int32_t w1r = g_twiddles.cos96_q15[2 * k] >> 1;
        int32_t w1i = -g_twiddles.sin96_q15[2 * k] >> 1;
        int32_t w2r = g_twiddles.cos96_q15[4 * k] >> 1;
        int32_t w2i = -g_twiddles.sin96_q15[4 * k] >> 1;

        int32_t t1r = (br[k] * w1r - bi[k] * w1i) >> 14;
        int32_t t1i = (br[k] * w1i + bi[k] * w1r) >> 14;
        int32_t t2r = (cr[k] * w2r - ci[k] * w2i) >> 14;
        int32_t t2i = (cr[k] * w2i + ci[k] * w2r) >> 14;

        int32_t sr = t1r + t2r, si = t1i + t2i;
        int32_t dr = t1r - t2r, di = t1i - t2i;

        int32_t half_sr = sr >> 1, half_si = si >> 1;
        int32_t jr = (di * kSqrt3HalfQ13) >> 13;
        int32_t ji = -(dr * kSqrt3HalfQ13) >> 13;

        zr[k]      = ar[k] + sr;
        zi[k]      = ai[k] + si;
        zr[k + 16] = ar[k] - half_sr + jr;
        zi[k + 16] = ai[k] - half_si + ji;
        zr[k + 32] = ar[k] - half_sr - jr;
        zi[k + 32] = ai[k] - half_si - ji;
    }

    // Only unpack the requested band.
    if (first == 0) {
        tones[0].re = static_cast<float>((zr[0] + zi[0]) * 8);
        tones[0].im = static_cast<float>((zr[0] - zi[0]) * 8);
        first = 1;
    }
    auto unpack_bin = [&](size_t k) {
        if (k == 0 || k >= kRx414NumTones) return;
        int32_t xr = zr[k],      xi = zi[k];
        int32_t yr = zr[48 - k], yi = -zi[48 - k];
        int32_t er = (xr + yr) >> 1;
        int32_t ei = (xi + yi) >> 1;
        int32_t or_ = (xi - yi) >> 1;
        int32_t oi = -(xr - yr) >> 1;
        int32_t wr =  g_twiddles.cos96_q15[k] >> 3;
        int32_t wi = -g_twiddles.sin96_q15[k] >> 3;
        int32_t tr = (wr * or_ - wi * oi) >> 12;
        int32_t ti = (wr * oi + wi * or_) >> 12;
        tones[k].re = static_cast<float>((er + tr) * 8);
        tones[k].im = static_cast<float>((ei + ti) * 8);
    };
    for (size_t k = first; k <= last && k < kRx414NumTones; ++k) unpack_bin(k);
    if (extra_tone > 0 && (extra_tone < first || extra_tone > last)) unpack_bin(extra_tone);
}

uint8_t SPLDSL_RAM_FUNC(InitPrbs9::next_bit)() {
    // ITU-T G.992.2 Section 7.10.5: DPRD d1..d9=1, d_n=d_(n-4)^d_(n-9), period 511.
    uint8_t out = static_cast<uint8_t>((reg_ >> 8) & 1u);
    uint8_t fb = static_cast<uint8_t>(((reg_ >> 8) ^ (reg_ >> 3)) & 1u);
    reg_ = static_cast<uint16_t>(((reg_ << 1) | fb) & 0x1FFu);
    return out;
}

ComplexF SPLDSL_RAM_FUNC(InitPrbs9::next_4qam)() {
    uint8_t b0 = next_bit();
    uint8_t b1 = next_bit();
    return g992_4qam_from_bits(b0, b1);
}

namespace {
// Precomputed 511-bit DPRD and 63-bit UPRD periods in SRAM (zero flash access in hot path).
uint8_t SPLDSL_RAM_DATA("g992_ds_prbs") g_ds_prbs[511];
uint8_t SPLDSL_RAM_DATA("g992_us_prbs") g_us_prbs[63];
bool g_prbs_inited = false;

void init_prbs_tables() {
    if (g_prbs_inited) return;
    // Downstream: d1..d9=1; recurrence d_n = d_{n-4} ^ d_{n-9}.
    uint8_t ds[511 + 16] = {};
    for (int i = 0; i < 9; ++i) ds[i] = 1;
    for (int n = 9; n < 511; ++n)
        ds[n] = static_cast<uint8_t>(ds[n - 4] ^ ds[n - 9]);
    for (int i = 0; i < 511; ++i) g_ds_prbs[i] = ds[i];

    // Upstream: d1..d6=1; recurrence d_n = d_{n-5} ^ d_{n-6}.
    uint8_t us[63 + 16] = {};
    for (int i = 0; i < 6; ++i) us[i] = 1;
    for (int n = 6; n < 63; ++n)
        us[n] = static_cast<uint8_t>(us[n - 5] ^ us[n - 6]);
    for (int i = 0; i < 63; ++i) g_us_prbs[i] = us[i];
    g_prbs_inited = true;
}
} // namespace

uint8_t SPLDSL_RAM_FUNC(g992_ds_prbs_bit)(uint32_t index) {
    if (!g_prbs_inited) init_prbs_tables();
    return g_ds_prbs[index % 511u];
}

uint8_t SPLDSL_RAM_FUNC(g992_us_prbs_bit)(uint32_t index) {
    if (!g_prbs_inited) init_prbs_tables();
    return g_us_prbs[index % 63u];
}

ComplexF SPLDSL_RAM_FUNC(g992_4qam_from_bits)(uint8_t b0, uint8_t b1, bool invert) {
    // Table 9: 00=++, 01=+-, 11=--, 10=-+. b0 sets X sign, b1 sets Y sign (1 -> -).
    float x = b0 ? -1.0f : 1.0f;
    float y = b1 ? -1.0f : 1.0f;
    if (invert) { x = -x; y = -y; }
    return {x, y};
}

void SPLDSL_RAM_FUNC(g992_ds_sync_symbol)(ComplexF out[kDsNumTones], bool invert, bool mask_inactive,
                         size_t first_tone, size_t last_tone) {
    phy_ram_zero_u32(reinterpret_cast<uint32_t*>(out), kDsNumTones * 2u);
    for (size_t k = 1; k < kDsNumTones; ++k) {
        if (mask_inactive && (k < first_tone || k > last_tone)) continue;
        if (k == kDsPilotTone) {
            // Bits 129 and 130 (tone 64) are overwritten by {0,0} -> (+,+).
            out[k] = {1.0f, 1.0f};
            if (invert) {
                // C-SEGUE leaves the pilot tone un-inverted (7.10.3 / 11.9.1).
                out[k] = {1.0f, 1.0f};
            }
            continue;
        }
        uint8_t b0 = g992_ds_prbs_bit(2u * static_cast<uint32_t>(k));
        uint8_t b1 = g992_ds_prbs_bit(2u * static_cast<uint32_t>(k) + 1u);
        out[k] = g992_4qam_from_bits(b0, b1, invert);
    }
}

void SPLDSL_RAM_FUNC(g992_us_sync_symbol)(ComplexF out[kUsNumTones], bool invert, bool mask_inactive,
                         size_t first_tone, size_t last_tone) {
    phy_ram_zero_u32(reinterpret_cast<uint32_t*>(out), kUsNumTones * 2u);
    for (size_t k = 1; k < kUsNumTones; ++k) {
        if (mask_inactive && (k < first_tone || k > last_tone)) continue;
        uint8_t b0 = g992_us_prbs_bit(2u * static_cast<uint32_t>(k));
        uint8_t b1 = g992_us_prbs_bit(2u * static_cast<uint32_t>(k) + 1u);
        out[k] = g992_4qam_from_bits(b0, b1, invert);
    }
}

void SPLDSL_RAM_FUNC(g992_ds_medley_symbol)(ComplexF out[kDsNumTones], uint32_t symbol_index, bool mask_inactive,
                           size_t first_tone, size_t last_tone) {
    if (!g_prbs_inited) init_prbs_tables();
    if (!mask_inactive) {
        phy_ram_zero_u32(reinterpret_cast<uint32_t*>(out), kDsNumTones * 2u);
        first_tone = 1;
        last_tone = kDsNumTones - 1;
    }
    const size_t f = (first_tone < 1) ? 1 : first_tone;
    const size_t l = (last_tone < kDsNumTones) ? last_tone : (kDsNumTones - 1);
    uint32_t idx = (symbol_index * 256u + 2u * static_cast<uint32_t>(f)) % 511u;
    for (size_t k = f; k <= l; ++k) {
        uint32_t i0 = idx;
        uint32_t i1 = idx + 1u;
        if (i1 >= 511u) i1 -= 511u;
        idx += 2u;
        if (idx >= 511u) idx -= 511u;
        if (k == kDsPilotTone) {
            out[k] = {1.0f, 1.0f};
            continue;
        }
        out[k] = {g_ds_prbs[i0] ? -1.0f : 1.0f, g_ds_prbs[i1] ? -1.0f : 1.0f};
    }
}

void SPLDSL_RAM_FUNC(g992_us_medley_symbol)(ComplexF out[kUsNumTones], uint32_t symbol_index, bool mask_inactive,
                           size_t first_tone, size_t last_tone) {
    if (!g_prbs_inited) init_prbs_tables();
    if (!mask_inactive) {
        phy_ram_zero_u32(reinterpret_cast<uint32_t*>(out), kUsNumTones * 2u);
        first_tone = 1;
        last_tone = kUsNumTones - 1;
    }
    const size_t f = (first_tone < 1) ? 1 : first_tone;
    const size_t l = (last_tone < kUsNumTones) ? last_tone : (kUsNumTones - 1);
    uint32_t idx = (symbol_index * 64u + 2u * static_cast<uint32_t>(f)) % 63u;
    for (size_t k = f; k <= l; ++k) {
        uint32_t i0 = idx;
        uint32_t i1 = idx + 1u;
        if (i1 >= 63u) i1 -= 63u;
        idx += 2u;
        if (idx >= 63u) idx -= 63u;
        out[k] = {g_us_prbs[i0] ? -1.0f : 1.0f, g_us_prbs[i1] ? -1.0f : 1.0f};
    }
}

uint8_t SPLDSL_RAM_FUNC(ShowtimeScrambler23::scramble_bit)(uint8_t in_bit) {
    uint8_t fb = static_cast<uint8_t>(((reg_ >> 17) ^ (reg_ >> 22)) & 1u);
    uint8_t out = static_cast<uint8_t>((in_bit & 1u) ^ fb);
    reg_ = ((reg_ << 1) | out) & 0x7FFFFFu;
    return out;
}

uint8_t SPLDSL_RAM_FUNC(ShowtimeScrambler23::descramble_bit)(uint8_t in_bit) {
    uint8_t b = in_bit & 1u;
    uint8_t fb = static_cast<uint8_t>(((reg_ >> 17) ^ (reg_ >> 22)) & 1u);
    uint8_t out = static_cast<uint8_t>(b ^ fb);
    reg_ = ((reg_ << 1) | b) & 0x7FFFFFu;
    return out;
}

static inline uint8_t bit_reverse8_phy(uint8_t v) {
#if defined(__ARM_ARCH) && (__ARM_ARCH >= 7)
    uint32_t r = v;
    __asm__("rbit %0, %1" : "=r"(r) : "r"(r));
    return static_cast<uint8_t>(r >> 24);
#else
    v = static_cast<uint8_t>(((v & 0xF0u) >> 4) | ((v & 0x0Fu) << 4));
    v = static_cast<uint8_t>(((v & 0xCCu) >> 2) | ((v & 0x33u) << 2));
    v = static_cast<uint8_t>(((v & 0xAAu) >> 1) | ((v & 0x55u) << 1));
    return v;
#endif
}

void SPLDSL_RAM_FUNC(ShowtimeScrambler23::scramble_bytes)(uint8_t* data, size_t len) {
    // Byte-at-a-time x^23 + x^18 + 1 (both taps >= 8 bits deep: bit-exact match with serial loop).
    uint32_t reg = reg_;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t fb = bit_reverse8_phy(static_cast<uint8_t>(((reg >> 10) ^ (reg >> 15)) & 0xFFu));
        const uint8_t out = static_cast<uint8_t>(data[i] ^ fb);
        reg = ((reg << 8) | bit_reverse8_phy(out)) & 0x7FFFFFu;
        data[i] = out;
    }
    reg_ = reg;
}

void SPLDSL_RAM_FUNC(ShowtimeScrambler23::descramble_bytes)(uint8_t* data, size_t len) {
    uint32_t reg = reg_;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t in = data[i];
        const uint8_t fb = bit_reverse8_phy(static_cast<uint8_t>(((reg >> 10) ^ (reg >> 15)) & 0xFFu));
        reg = ((reg << 8) | bit_reverse8_phy(in)) & 0x7FFFFFu;
        data[i] = static_cast<uint8_t>(in ^ fb);
    }
    reg_ = reg;
}

// Precomputed unit-energy QAM normalization constants for b = 0..8 (ZERO std::sqrt() in hot loop!).
// Even b (2,4,6,8): sqrt(2*(M^2-1)/3) = sqrt(2), sqrt(10), sqrt(42), sqrt(170).
// Odd b (3,5,7): sqrt(6), sqrt(20), sqrt(82).
static constexpr float SPLDSL_RAM_DATA("qam_scale") kQamScale[9] = {
    1.0f, 1.0f,
    1.414213562f, // b=2 (4-QAM):   sqrt(2)
    2.449489743f, // b=3 (8-QAM):   sqrt(6)
    3.162277660f, // b=4 (16-QAM):  sqrt(10)
    5.099019514f, // b=5 (32-QAM):  sqrt(26)
    6.480740698f, // b=6 (64-QAM):  sqrt(42)
    10.29563014f, // b=7 (128-QAM): sqrt(106)
    13.03840481f  // b=8 (256-QAM): sqrt(170)
};
static constexpr float SPLDSL_RAM_DATA("qam_norm") kQamNorm[9] = {
    1.0f, 1.0f,
    0.707106781f, // 1/sqrt(2)
    0.408248290f, // 1/sqrt(6)
    0.316227766f, // 1/sqrt(10)
    0.196116135f, // 1/sqrt(26)
    0.154303350f, // 1/sqrt(42)
    0.097128586f, // 1/sqrt(106)
    0.076696499f  // 1/sqrt(170)
};

// ITU-T G.992.2 Section 7.8 constellation mapping.  b0 is the first bit extracted
// (v0) and is the LSB of `bits`. Coordinates are the raw odd integers from the spec;
// gain scaling gi is applied separately by the modem.
static inline void qam_coords_from_bits(const uint8_t* v, int b, int& x, int& y) {
    if ((b & 1) == 0) {
        // Top two bits are the sign bits for X (v[b-1]) and Y (v[b-2]).
        x = v[b - 1] ? -1 : 1;
        y = v[b - 2] ? -1 : 1;
        for (int p = b - 3; p >= 1; p -= 2) {
            x = 2 * x + (v[p] ? 1 : -1);
            y = 2 * y + (v[p - 1] ? 1 : -1);
        }
    } else {
        // Base 3-bit cross constellation from Figure 14.
        int n3 = (v[b - 1] << 2) | (v[b - 2] << 1) | v[b - 3];
        static constexpr int8_t SPLDSL_RAM_DATA("qam_x3") kX3[8] = { 1,  1, -1, -1, -3,  1, -1,  3};
        static constexpr int8_t SPLDSL_RAM_DATA("qam_y3") kY3[8] = { 1, -1,  1, -1,  1,  3, -3, -1};
        x = kX3[n3];
        y = kY3[n3];
        for (int p = b - 4; p >= 1; p -= 2) {
            x = 2 * x + (v[p] ? 1 : -1);
            y = 2 * y + (v[p - 1] ? 1 : -1);
        }
    }
}

ComplexF SPLDSL_RAM_FUNC(qam_encode)(uint8_t num_bits, uint16_t bits) {
    // O(1) SRAM fast paths for common constellations (2, 3, 4 bits) used in Showtime.
    if (num_bits == 2) {
        static constexpr int8_t SPLDSL_RAM_DATA("qam2_x") kX2[4] = { 1,  1, -1, -1};
        static constexpr int8_t SPLDSL_RAM_DATA("qam2_y") kY2[4] = { 1, -1,  1, -1};
        const uint32_t i = bits & 3u;
        return {static_cast<float>(kX2[i]), static_cast<float>(kY2[i])};
    }
    if (num_bits == 3) {
        static constexpr int8_t SPLDSL_RAM_DATA("qam3_x") kX3f[8] = { 1,  1, -1, -1, -3,  1, -1,  3};
        static constexpr int8_t SPLDSL_RAM_DATA("qam3_y") kY3f[8] = { 1, -1,  1, -1,  1,  3, -3, -1};
        const uint32_t i = bits & 7u;
        return {static_cast<float>(kX3f[i]), static_cast<float>(kY3f[i])};
    }
    if (num_bits == 4) {
        static constexpr int8_t SPLDSL_RAM_DATA("qam4_xy") k4[4] = {1, 3, -3, -1};
        // Even b=4: x = 2*(v3?-1:1) + (v1?1:-1), y = 2*(v2?-1:1) + (v0?1:-1)
        const uint32_t ix = ((bits >> 2) & 2u) | ((bits >> 1) & 1u);
        const uint32_t iy = ((bits >> 1) & 2u) | (bits & 1u);
        return {static_cast<float>(k4[ix]), static_cast<float>(k4[iy])};
    }
    if (num_bits < 2 || num_bits > 8) return {0.0f, 0.0f};
    uint8_t v[8];
    for (uint8_t i = 0; i < num_bits; ++i) v[i] = static_cast<uint8_t>((bits >> i) & 1u);
    int x = 0, y = 0;
    qam_coords_from_bits(v, num_bits, x, y);
    return {static_cast<float>(x), static_cast<float>(y)};
}

static inline int quantize_odd(float x, int max_abs) {
    // Nearest odd integer in [-max_abs, max_abs] (avoids Flash lroundf calls).
    int n = static_cast<int>(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
    if (n > max_abs) n = max_abs;
    else if (n < -max_abs) n = -max_abs;
    if ((n & 1) == 0) {
        // Choose the adjacent odd with smaller squared error.
        if (x >= 0.0f) {
            if (n + 1 <= max_abs && (x - (n - 1)) * (x - (n - 1)) >= (x - (n + 1)) * (x - (n + 1)))
                n = n + 1;
            else
                n = n - 1;
        } else {
            if (n - 1 >= -max_abs && (x - (n + 1)) * (x - (n + 1)) >= (x - (n - 1)) * (x - (n - 1)))
                n = n - 1;
            else
                n = n + 1;
        }
        if (n > max_abs) n = max_abs;
        if (n < -max_abs) n = -max_abs;
    }
    return n;
}

struct OddQamLuts {
    uint8_t lut3[16] = {};
    uint8_t lut5[64] = {};
    uint8_t lut7[256] = {};
    bool inited = false;

    static void build(uint8_t b, int max_abs, uint8_t* lut) {
        const int side = max_abs + 1; // 4 for b=3, 8 for b=5, 16 for b=7
        const uint16_t total = static_cast<uint16_t>(1u << b);
        for (int gx = 0; gx < side; ++gx) {
            const float px = static_cast<float>(2 * gx - max_abs);
            for (int gy = 0; gy < side; ++gy) {
                const float py = static_cast<float>(2 * gy - max_abs);
                uint8_t best_v = 0;
                float best_d = 1e30f;
                for (uint16_t v = 0; v < total; ++v) {
                    ComplexF ref = qam_encode(b, v);
                    float dr = px - ref.re, di = py - ref.im;
                    float d = dr * dr + di * di;
                    if (d < best_d) { best_d = d; best_v = static_cast<uint8_t>(v); }
                }
                lut[gx * side + gy] = best_v;
            }
        }
    }

    void init() {
        if (inited) return;
        build(3, 3, lut3);
        build(5, 7, lut5);
        build(7, 15, lut7);
        inited = true;
    }
};

static OddQamLuts SPLDSL_RAM_DATA("odd_qam_luts") g_odd_qam_luts;

void init_phy_tables() {
    g_twiddles.init();
    g_narrow_ifft.init();
    g_narrow_fft96.init();
    g_gf_tables.init();
    g_odd_qam_luts.init();
}

uint16_t SPLDSL_RAM_FUNC(qam_decode)(uint8_t num_bits, ComplexF pt, float* out_err_sq, ComplexF* out_ref) {
    if (num_bits < 2 || num_bits > 8) {
        if (out_err_sq) *out_err_sq = 0.0f;
        if (out_ref) *out_ref = {0.0f, 0.0f};
        return 0;
    }
    uint16_t best_bits = 0;
    if ((num_bits & 1u) == 0) {
        int half = num_bits >> 1;
        int max_abs = (1 << half) - 1;
        int x = quantize_odd(pt.re, max_abs);
        int y = quantize_odd(pt.im, max_abs);
        // Convert signed odd coordinates back to the spec bit arrangement.
        uint16_t ux = static_cast<uint16_t>(x) & static_cast<uint16_t>((1u << (half + 1)) - 1u);
        uint16_t uy = static_cast<uint16_t>(y) & static_cast<uint16_t>((1u << (half + 1)) - 1u);
        uint16_t b = 0;
        for (int p = 1; p <= half; ++p) {
            if ((ux >> p) & 1u) b |= static_cast<uint16_t>(1u << (2 * p - 1));
            if ((uy >> p) & 1u) b |= static_cast<uint16_t>(1u << (2 * p - 2));
        }
        best_bits = b;
        if (out_ref) *out_ref = {static_cast<float>(x), static_cast<float>(y)};
        if (out_err_sq) {
            float dr = pt.re - static_cast<float>(x), di = pt.im - static_cast<float>(y);
            *out_err_sq = dr * dr + di * di;
        }
        return best_bits;
    } else {
        // O(1) cross-QAM slicing via SRAM lookup table (avoids 32/128-point brute-force search).
        if (!g_odd_qam_luts.inited) g_odd_qam_luts.init();
        const int half = (num_bits + 1) >> 1; // 2, 3, 4 for b=3, 5, 7
        const int max_abs = (1 << half) - 1;  // 3, 7, 15
        const int gx = (quantize_odd(pt.re, max_abs) + max_abs) >> 1;
        const int gy = (quantize_odd(pt.im, max_abs) + max_abs) >> 1;
        if (num_bits == 3)      best_bits = g_odd_qam_luts.lut3[(gx << 2) | gy];
        else if (num_bits == 5) best_bits = g_odd_qam_luts.lut5[(gx << 3) | gy];
        else                    best_bits = g_odd_qam_luts.lut7[(gx << 4) | gy];
    }
    if (out_err_sq || out_ref) {
        ComplexF ref = qam_encode(num_bits, best_bits);
        if (out_ref) *out_ref = ref;
        if (out_err_sq) {
            float dr = pt.re - ref.re, di = pt.im - ref.im;
            *out_err_sq = dr * dr + di * di;
        }
    }
    return best_bits;
}

bool SPLDSL_RAM_FUNC(ReedSolomon::encode)(const uint8_t* data, size_t k, size_t r, uint8_t* out_codeword) {
    if (!data || !out_codeword || k == 0 || k + r > kMaxCodeword || r > kMaxParity) return false;
    ram_copy_u8(out_codeword, data, k);
    if (r == 0) return true;

    const auto& g = gf();
    static uint8_t SPLDSL_RAM_DATA("rs_gen") cached_gen[kMaxParity + 1] = {};
    static uint8_t SPLDSL_RAM_DATA("rs_gen_log") cached_gen_log[kMaxParity + 1] = {};
    static size_t SPLDSL_RAM_DATA("rs_r") cached_r = 0;
    if (cached_r != r) {
        ram_zero_u8(cached_gen, sizeof(cached_gen));
        cached_gen[0] = 1;
        for (size_t i = 0; i < r; ++i) {
            uint8_t root = g.exp[i];
            for (size_t j = i + 1; j > 0; --j) {
                cached_gen[j] = static_cast<uint8_t>(cached_gen[j - 1] ^ g.mul(cached_gen[j], root));
            }
            cached_gen[0] = g.mul(cached_gen[0], root);
        }
        for (size_t j = 0; j < r; ++j) {
            cached_gen_log[j] = cached_gen[j] ? g.log[cached_gen[j]] : 0xFFu;
        }
        cached_r = r;
    }

    const uint8_t* exp_tbl = g.exp;
    const uint8_t* log_tbl = g.log;
    if (r == 4u) {
        uint8_t p0 = 0, p1 = 0, p2 = 0, p3 = 0;
        const uint8_t g0 = cached_gen_log[0], g1 = cached_gen_log[1];
        const uint8_t g2 = cached_gen_log[2], g3 = cached_gen_log[3];
        for (size_t i = 0; i < k; ++i) {
            const uint8_t fb = static_cast<uint8_t>(data[i] ^ p3);
            if (fb != 0) {
                const uint8_t* ef = exp_tbl + log_tbl[fb];
                p3 = static_cast<uint8_t>(p2 ^ ef[g3]);
                p2 = static_cast<uint8_t>(p1 ^ ef[g2]);
                p1 = static_cast<uint8_t>(p0 ^ ef[g1]);
                p0 = ef[g0];
            } else {
                p3 = p2; p2 = p1; p1 = p0; p0 = 0;
            }
        }
        out_codeword[k + 0] = p3;
        out_codeword[k + 1] = p2;
        out_codeword[k + 2] = p1;
        out_codeword[k + 3] = p0;
        return true;
    }

    uint8_t parity[kMaxParity];
    ram_zero_u8(parity, r);
    for (size_t i = 0; i < k; ++i) {
        const uint8_t fb = static_cast<uint8_t>(data[i] ^ parity[r - 1]);
        if (fb != 0) {
            const uint8_t* exp_fb = exp_tbl + log_tbl[fb];
            for (size_t j = r - 1; j > 0; --j) {
                const uint8_t gl = cached_gen_log[j];
                parity[j] = static_cast<uint8_t>(parity[j - 1] ^ (gl != 0xFFu ? exp_fb[gl] : 0u));
            }
            const uint8_t gl0 = cached_gen_log[0];
            parity[0] = (gl0 != 0xFFu) ? exp_fb[gl0] : 0u;
        } else {
            for (size_t j = r - 1; j > 0; --j) parity[j] = parity[j - 1];
            parity[0] = 0;
        }
    }

    for (size_t i = 0; i < r; ++i) {
        out_codeword[k + i] = parity[r - 1 - i];
    }
    return true;
}

int SPLDSL_RAM_FUNC(ReedSolomon::decode)(uint8_t* codeword, size_t n, size_t r) {
    if (!codeword || n == 0 || n > kMaxCodeword || r > kMaxParity || r >= n) return -1;
    if (r == 0) return 0;

    const auto& g = gf();
    // 1. Compute syndromes S[0..r-1] = C(alpha^i). S[0] (root=1) is a pure XOR;
    // for i >= 1, log[alpha^i] == i, avoiding 2/3 of the table lookups on clean symbols.
    uint8_t syn[kMaxParity];
    bool has_error = false;
    const uint8_t* exp_tbl = g.exp;
    const uint8_t* log_tbl = g.log;
    if (r == 4u) {
        uint8_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
        const uint8_t* e1 = exp_tbl + 1;
        const uint8_t* e2 = exp_tbl + 2;
        const uint8_t* e3 = exp_tbl + 3;
        for (size_t j = 0; j < n; ++j) {
            const uint8_t b = codeword[j];
            s0 ^= b;
            s1 = static_cast<uint8_t>((s1 ? e1[log_tbl[s1]] : 0u) ^ b);
            s2 = static_cast<uint8_t>((s2 ? e2[log_tbl[s2]] : 0u) ^ b);
            s3 = static_cast<uint8_t>((s3 ? e3[log_tbl[s3]] : 0u) ^ b);
        }
        syn[0] = s0; syn[1] = s1; syn[2] = s2; syn[3] = s3;
        has_error = ((s0 | s1 | s2 | s3) != 0u);
    } else {
        {
            uint8_t s0 = 0;
            for (size_t j = 0; j < n; ++j) s0 ^= codeword[j];
            syn[0] = s0;
            if (s0 != 0) has_error = true;
        }
        for (size_t i = 1; i < r; ++i) {
            uint8_t eval = 0;
            const uint8_t* exp_i = exp_tbl + i;
            for (size_t j = 0; j < n; ++j) {
                eval = static_cast<uint8_t>((eval ? exp_i[log_tbl[eval]] : 0u) ^ codeword[j]);
            }
            syn[i] = eval;
            if (eval != 0) has_error = true;
        }
    }
    if (!has_error) return 0;

    // 1b. Fast O(1) single-error solver (handles >99% of live RS corrections in ~1 us).
    if (syn[0] != 0 && r >= 2 && syn[1] != 0) {
        int pwr = static_cast<int>(log_tbl[syn[1]]) - static_cast<int>(log_tbl[syn[0]]);
        if (pwr < 0) pwr += 255;
        if (static_cast<size_t>(pwr) < n) {
            const uint8_t e = syn[0];
            const int log_e = log_tbl[e];
            bool ok = true;
            for (size_t i = 2; i < r; ++i) {
                const int exp_idx = (log_e + static_cast<int>(i) * pwr) % 255;
                if (syn[i] != exp_tbl[exp_idx]) { ok = false; break; }
            }
            if (ok) {
                codeword[n - 1u - static_cast<size_t>(pwr)] ^= e;
                return 1;
            }
        }
    }

    // 1c. Fast closed-form 2-error solver for r == 4 (t = 2): handles all 2-error and
    // uncorrectable r=4 codewords in ~3 us without running Berlekamp-Massey / Forney.
    if (r == 4u) {
        const uint8_t s0 = syn[0], s1 = syn[1], s2 = syn[2], s3 = syn[3];
        const uint8_t det = static_cast<uint8_t>(g.mul(s1, s1) ^ g.mul(s0, s2));
        if (det == 0) return -1;
        const uint8_t l1 = g.div(static_cast<uint8_t>(g.mul(s1, s2) ^ g.mul(s0, s3)), det);
        const uint8_t l2 = g.div(static_cast<uint8_t>(g.mul(s2, s2) ^ g.mul(s1, s3)), det);
        if (l2 == 0) return -1;
        const uint8_t log_l1 = l1 ? log_tbl[l1] : 0u;
        const uint8_t log_l2 = log_tbl[l2];
        size_t p0 = 0, p1 = 0, found = 0;
        uint8_t x0 = 0, x1 = 0;
        for (size_t i = 0; i < n; ++i) {
            const int power = static_cast<int>(n - 1u - i);
            const int inv_p = (power == 0) ? 0 : (255 - power);
            const int inv_p2 = (inv_p * 2 >= 255) ? (inv_p * 2 - 255) : (inv_p * 2);
            const uint8_t t1 = l1 ? exp_tbl[static_cast<int>(log_l1) + inv_p] : 0u;
            const uint8_t t2 = exp_tbl[static_cast<int>(log_l2) + inv_p2];
            if ((1u ^ t1 ^ t2) == 0u) {
                if (found == 0) { p0 = i; x0 = exp_tbl[power]; found = 1; }
                else if (found == 1) { p1 = i; x1 = exp_tbl[power]; found = 2; break; }
            }
        }
        if (found != 2 || x0 == x1) return -1;
        const uint8_t e1 = g.div(static_cast<uint8_t>(s1 ^ g.mul(s0, x0)), static_cast<uint8_t>(x0 ^ x1));
        const uint8_t e0 = static_cast<uint8_t>(s0 ^ e1);
        // Verify S2 and S3 before mutating codeword.
        const uint8_t x0_2 = g.mul(x0, x0), x1_2 = g.mul(x1, x1);
        if (static_cast<uint8_t>(g.mul(e0, x0_2) ^ g.mul(e1, x1_2)) != s2) return -1;
        if (static_cast<uint8_t>(g.mul(e0, g.mul(x0_2, x0)) ^ g.mul(e1, g.mul(x1_2, x1))) != s3) return -1;
        codeword[p0] ^= e0;
        codeword[p1] ^= e1;
        return 2;
    }

    // 2. Berlekamp-Massey algorithm to find error locator polynomial lambda(x).
    uint8_t C[kMaxParity + 1];
    uint8_t B[kMaxParity + 1];
    ram_zero_u8(C, r + 1u);
    ram_zero_u8(B, r + 1u);
    C[0] = 1;
    B[0] = 1;
    size_t L = 0;
    size_t m = 1;
    uint8_t b = 1;

    for (size_t step = 0; step < r; ++step) {
        uint8_t d = syn[step];
        for (size_t i = 1; i <= L; ++i) {
            d ^= g.mul(C[i], syn[step - i]);
        }
        if (d == 0) {
            ++m;
        } else {
            uint8_t T[kMaxParity + 1];
            ram_copy_u8(T, C, r + 1u);
            uint8_t coef = g.div(d, b);
            for (size_t i = 0; i + m <= r; ++i) {
                C[i + m] ^= g.mul(coef, B[i]);
            }
            if (2 * L <= step) {
                L = step + 1 - L;
                ram_copy_u8(B, T, r + 1u);
                b = d;
                m = 1;
            } else {
                ++m;
            }
        }
    }

    if (L == 0 || L > r / 2) return -1;

    // 3. Chien search for roots of lambda(x) -> error positions.
    size_t err_pos[kMaxParity];
    uint8_t err_xinv[kMaxParity];
    size_t found = 0;
    for (size_t i = 0; i < n; ++i) {
        // Codeword byte at index i corresponds to X = alpha^(n - 1 - i), X^-1 = alpha^(255 - (n - 1 - i)).
        const int power = static_cast<int>(n - 1 - i);
        const uint8_t xinv = exp_tbl[(power == 0) ? 0 : (255 - power)];
        const int log_xinv = log_tbl[xinv];
        uint8_t sum = C[0];
        uint8_t xp = 1;
        for (size_t j = 1; j <= L; ++j) {
            xp = exp_tbl[static_cast<int>(log_tbl[xp]) + log_xinv];
            if (C[j] != 0) sum ^= exp_tbl[static_cast<int>(log_tbl[C[j]]) + static_cast<int>(log_tbl[xp])];
        }
        if (sum == 0) {
            if (found >= L) return -1;
            err_pos[found] = i;
            err_xinv[found] = xinv;
            ++found;
        }
    }
    if (found != L) return -1;

    // 4. Forney algorithm: compute error evaluator omega(x) = S(x)*lambda(x) mod x^r.
    uint8_t omega[kMaxParity];
    for (size_t i = 0; i < r; ++i) {
        uint8_t acc = 0;
        for (size_t j = 0; j <= i && j <= L; ++j) {
            acc ^= g.mul(syn[i - j], C[j]);
        }
        omega[i] = acc;
    }

    for (size_t k = 0; k < L; ++k) {
        uint8_t xi = err_xinv[k];
        // Evaluate omega(xi).
        uint8_t num = 0;
        uint8_t xp = 1;
        for (size_t j = 0; j < L; ++j) {
            num ^= g.mul(omega[j], xp);
            xp = g.mul(xp, xi);
        }
        // Formal derivative lambda'(xi) in GF(2^8): odd-indexed terms only.
        uint8_t den = 0;
        uint8_t xi2 = g.mul(xi, xi);
        xp = 1;
        for (size_t j = 1; j <= L; j += 2) {
            den ^= g.mul(C[j], xp);
            xp = g.mul(xp, xi2);
        }
        if (den == 0) return -1;
        // For generator starting at alpha^0: e_k = X_k * omega(X_k^-1) / lambda'(X_k^-1)
        uint8_t xk = g.inv(xi);
        uint8_t mag = g.mul(xk, g.div(num, den));
        codeword[err_pos[k]] ^= mag;
    }

    // Verify all syndromes are now zero.
    {
        uint8_t s0 = 0;
        for (size_t j = 0; j < n; ++j) s0 ^= codeword[j];
        if (s0 != 0) return -1;
    }
    for (size_t i = 1; i < r; ++i) {
        uint8_t eval = 0;
        const uint8_t* exp_i = exp_tbl + i;
        for (size_t j = 0; j < n; ++j) {
            eval = static_cast<uint8_t>((eval ? exp_i[log_tbl[eval]] : 0u) ^ codeword[j]);
        }
        if (eval != 0) return -1;
    }
    return static_cast<int>(L);
}

uint8_t SPLDSL_RAM_FUNC(crc8_g992)(const uint8_t* data, size_t len, uint8_t init) {
    // G.992.2 Section 7.3.3.1.2: G(D)=D^8+D^4+D^3+D^2+1 (0x1D), bytes clocked LSB first via SRAM nibble LUT.
    static constexpr uint8_t SPLDSL_RAM_DATA("crc8_nrev") kNibRev[16] = {
        0x0, 0x8, 0x4, 0xC, 0x2, 0xA, 0x6, 0xE,
        0x1, 0x9, 0x5, 0xD, 0x3, 0xB, 0x7, 0xF,
    };
    static constexpr uint8_t SPLDSL_RAM_DATA("crc8_ntbl") kCrc8Tbl[16] = {
        0x00, 0x1D, 0x3A, 0x27, 0x74, 0x69, 0x4E, 0x53,
        0xE8, 0xF5, 0xD2, 0xCF, 0x9C, 0x81, 0xA6, 0xBB,
    };
    uint8_t crc = init;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t byte = data[i];
        crc = static_cast<uint8_t>((crc << 4) ^ kCrc8Tbl[(crc >> 4) ^ kNibRev[byte & 0x0Fu]]);
        crc = static_cast<uint8_t>((crc << 4) ^ kCrc8Tbl[(crc >> 4) ^ kNibRev[byte >> 4]]);
    }
    return crc;
}

uint8_t SPLDSL_RAM_FUNC(crc8_hec)(const uint8_t* data, size_t len) {
    // ITU-T I.432.1 HEC: x^8 + x^2 + x + 1 (0x07), MSB-first via SRAM nibble LUT.
    static constexpr uint8_t SPLDSL_RAM_DATA("hec_ntbl") kHecTbl[16] = {
        0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15,
        0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    };
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        crc = static_cast<uint8_t>((crc << 4) ^ kHecTbl[crc >> 4]);
        crc = static_cast<uint8_t>((crc << 4) ^ kHecTbl[crc >> 4]);
    }
    return crc;
}

uint8_t SPLDSL_RAM_FUNC(atm_hec)(const uint8_t hdr4[4]) {
    // ITU-T I.432.1: CRC-8 (x^8 + x^2 + x + 1 = 0x07) XOR coset 0x55.
    return static_cast<uint8_t>(crc8_hec(hdr4, 4) ^ 0x55u);
}

uint16_t SPLDSL_RAM_FUNC(crc16_g992_init_bits)(const uint8_t* bits, size_t num_bits) {
    // G.992.2 Section 11.9.3: a(D)D^16 mod (D^16+D^12+D^5+1), init 0, no complement.
    uint16_t crc = 0;
    for (size_t i = 0; i < num_bits; ++i) {
        uint8_t bit = bits[i] & 1u;
        uint8_t fb = static_cast<uint8_t>(((crc >> 15) & 1u) ^ bit);
        crc = static_cast<uint16_t>(crc << 1);
        if (fb) crc ^= 0x1021u;
    }
    return crc;
}

uint16_t SPLDSL_RAM_FUNC(crc16_g992_init)(const uint8_t* data, size_t len) {
    // Bit-exact G.992.2 Section 11.9.3 CRC-16 (poly 0x1021, LSB-first per byte) via SRAM nibble LUT.
    static constexpr uint8_t SPLDSL_RAM_DATA("crc16_nrev") kNibRev[16] = {
        0x0, 0x8, 0x4, 0xC, 0x2, 0xA, 0x6, 0xE,
        0x1, 0x9, 0x5, 0xD, 0x3, 0xB, 0x7, 0xF,
    };
    static constexpr uint16_t SPLDSL_RAM_DATA("crc16_ntbl") kCrcTbl[16] = {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
        0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    };
    uint16_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t byte = data[i];
        crc = static_cast<uint16_t>((crc << 4) ^ kCrcTbl[(crc >> 12) ^ kNibRev[byte & 0x0Fu]]);
        crc = static_cast<uint16_t>((crc << 4) ^ kCrcTbl[(crc >> 12) ^ kNibRev[byte >> 4]]);
    }
    return crc;
}

void SPLDSL_RAM_FUNC(atm_make_idle_cell)(uint8_t out_cell[kAtmCellBytes]) {
    out_cell[0] = 0x00;
    out_cell[1] = 0x00;
    out_cell[2] = 0x00;
    out_cell[3] = 0x01;
    out_cell[4] = atm_hec(out_cell); // 0x52
    ram_fill_u8(out_cell + kAtmHeaderBytes, 0x6A, kAtmPayloadBytes);
}

void SPLDSL_RAM_FUNC(atm_make_cell)(uint8_t vpi, uint16_t vci, uint8_t pti, bool clp,
                   const uint8_t payload[kAtmPayloadBytes], uint8_t out_cell[kAtmCellBytes]) {
    out_cell[0] = static_cast<uint8_t>((vpi >> 4) & 0x0Fu);
    out_cell[1] = static_cast<uint8_t>(((vpi & 0x0Fu) << 4) | ((vci >> 12) & 0x0Fu));
    out_cell[2] = static_cast<uint8_t>((vci >> 4) & 0xFFu);
    out_cell[3] = static_cast<uint8_t>(((vci & 0x0Fu) << 4) | ((pti & 0x07u) << 1) | (clp ? 1u : 0u));
    out_cell[4] = atm_hec(out_cell);
    if (payload) {
        ram_copy_u8(out_cell + kAtmHeaderBytes, payload, kAtmPayloadBytes);
    } else {
        ram_zero_u8(out_cell + kAtmHeaderBytes, kAtmPayloadBytes);
    }
}

bool SPLDSL_RAM_FUNC(atm_is_idle_cell)(const uint8_t cell[kAtmCellBytes]) {
    return cell[0] == 0x00 && cell[1] == 0x00 && cell[2] == 0x00 &&
           (cell[3] == 0x01 || cell[3] == 0x00);
}

void SPLDSL_RAM_FUNC(atm_parse_header)(const uint8_t hdr[kAtmHeaderBytes], uint8_t& out_vpi, uint16_t& out_vci, uint8_t& out_pti) {
    out_vpi = static_cast<uint8_t>(((hdr[0] & 0x0Fu) << 4) | ((hdr[1] >> 4) & 0x0Fu));
    out_vci = static_cast<uint16_t>(((hdr[1] & 0x0Fu) << 12) | (hdr[2] << 4) | ((hdr[3] >> 4) & 0x0Fu));
    out_pti = static_cast<uint8_t>((hdr[3] >> 1) & 0x07u);
}

void SPLDSL_RAM_FUNC(AtmScrambler43::scramble)(uint8_t* payload, size_t len) {
    // Pure 32-bit byte-at-a-time x^43 + 1 self-synchronizing scrambler (exact bit match).
    uint32_t hi = hi_;
    uint32_t lo = lo_;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t tap = static_cast<uint8_t>((hi >> 3) & 0xFFu);
        const uint8_t s = static_cast<uint8_t>(payload[i] ^ tap);
        hi = ((hi << 8) | (lo >> 24)) & 0x7FFu;
        lo = (lo << 8) | s;
        payload[i] = s;
    }
    hi_ = hi;
    lo_ = lo;
}

void SPLDSL_RAM_FUNC(AtmScrambler43::descramble)(uint8_t* payload, size_t len) {
    uint32_t hi = hi_;
    uint32_t lo = lo_;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t in = payload[i];
        const uint8_t tap = static_cast<uint8_t>((hi >> 3) & 0xFFu);
        payload[i] = static_cast<uint8_t>(in ^ tap);
        hi = ((hi << 8) | (lo >> 24)) & 0x7FFu;
        lo = (lo << 8) | in;
    }
    hi_ = hi;
    lo_ = lo;
}

void SPLDSL_RAM_FUNC(AtmCellDelineator::reset)() {
    state_ = State::Hunt;
    pos_ = 0;
    consec_good_ = 0;
    consec_bad_ = 0;
    descrambler_.reset();
    valid_cells_ = 0;
    idle_cells_ = 0;
    hec_errors_ = 0;
}

bool SPLDSL_RAM_FUNC(AtmCellDelineator::push_byte)(uint8_t byte, uint8_t out_cell[kAtmCellBytes]) {
    if (state_ == State::Hunt) {
        // Slide 5-byte window looking for a valid HEC.
        if (pos_ < kAtmHeaderBytes) {
            win_[pos_++] = byte;
        } else {
            for (size_t i = 0; i < kAtmHeaderBytes - 1; ++i) win_[i] = win_[i + 1];
            win_[kAtmHeaderBytes - 1] = byte;
        }
        if (pos_ == kAtmHeaderBytes && atm_hec(win_) == win_[4]) {
            state_ = State::PreSync;
            consec_good_ = 1;
            consec_bad_ = 0;
            // Continue collecting the remaining 48 bytes of this candidate cell.
        }
        return false;
    }

    // PreSync or Sync: collect full 53-byte cell.
    win_[pos_++] = byte;
    if (pos_ < kAtmCellBytes) return false;
    pos_ = 0;

    bool hec_ok = (atm_hec(win_) == win_[4]);
    if (state_ == State::PreSync) {
        if (hec_ok) {
            ++consec_good_;
            // Keep descrambler synced to incoming payloads even during PreSync.
            uint8_t tmp[kAtmPayloadBytes];
            ram_copy_u8(tmp, win_ + kAtmHeaderBytes, kAtmPayloadBytes);
            descrambler_.descramble(tmp, kAtmPayloadBytes);
            if (consec_good_ >= 6) { // ITU-T I.432.1 delta = 6
                state_ = State::Sync;
                consec_bad_ = 0;
            }
        } else {
            state_ = State::Hunt;
            pos_ = 0;
            consec_good_ = 0;
        }
        return false;
    }

    // State::Sync
    if (hec_ok) {
        consec_bad_ = 0;
        ++valid_cells_;
        ram_copy_u8(out_cell, win_, kAtmCellBytes);
        descrambler_.descramble(out_cell + kAtmHeaderBytes, kAtmPayloadBytes);
        if (atm_is_idle_cell(out_cell)) ++idle_cells_;
        return true;
    } else {
        ++hec_errors_;
        ++consec_bad_;
        if (consec_bad_ >= 7) { // ITU-T I.432.1 alpha = 7 -> LCD (Loss of Cell Delineation)
            state_ = State::Hunt;
            pos_ = 0;
            consec_good_ = 0;
            consec_bad_ = 0;
        }
        return false;
    }
}

void TimeEchoCanceller::reset() {
    std::memset(w_q15_, 0, sizeof(w_q15_));
    std::memset(hist_, 0, sizeof(hist_));
    updates_ = 0;
}

void SPLDSL_RAM_FUNC(TimeEchoCanceller::process)(const int16_t* local_tx_276k, int16_t* rx_inout, size_t count,
                                                 bool adapt, float mu) {
    if (!local_tx_276k || !rx_inout || count == 0) return;

    // Build contiguous 4-byte-aligned history + input buffer so the inner loop has zero
    // shift-register copies and loads adjacent int16_t pairs with aligned LDR + ARMv8-M SMLAD.
    // buf[0..6] = oldest..newest history (hist_[6]..hist_[0]), buf[7 + n] = local_tx[n].
    alignas(4) int16_t buf[kDsSymLen + 10];
    const size_t n_clamped = (count <= kDsSymLen) ? count : kDsSymLen;
    for (int i = 0; i < 7; ++i) buf[i] = static_cast<int16_t>(hist_[6 - i]);
    buf[7] = 0;
    ram_copy_i16(buf + 7, local_tx_276k, n_clamped);
    buf[7 + n_clamped] = 0;

    if (!adapt) {
#if defined(__ARM_FEATURE_DSP)
        auto pack2 = [](int32_t lo, int32_t hi) -> uint32_t {
            if (lo > 32767) lo = 32767; else if (lo < -32767) lo = -32767;
            if (hi > 32767) hi = 32767; else if (hi < -32767) hi = -32767;
            return static_cast<uint32_t>(static_cast<uint16_t>(lo)) |
                   (static_cast<uint32_t>(static_cast<uint16_t>(hi)) << 16);
        };
        const uint32_t w76 = pack2(w_q15_[7], w_q15_[6]);
        const uint32_t w54 = pack2(w_q15_[5], w_q15_[4]);
        const uint32_t w32 = pack2(w_q15_[3], w_q15_[2]);
        const uint32_t w10 = pack2(w_q15_[1], w_q15_[0]);
        const uint32_t* b32 = reinterpret_cast<const uint32_t*>(buf);
        // Process 2 samples per iteration: aligned 32-bit loads + shift-repack for odd offset.
        size_t n = 0;
        uint32_t x0 = b32[0];
        uint32_t x1 = b32[1];
        uint32_t x2 = b32[2];
        uint32_t x3 = b32[3];
        for (; n + 1u < n_clamped; n += 2u) {
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
            const uint32_t x4 = b32[(n >> 1) + 4u];
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
            int32_t acc0 = 0;
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x0), "r"(w76));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x1), "r"(w54));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x2), "r"(w32));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x3), "r"(w10));
            int32_t e0 = static_cast<int32_t>(rx_inout[n]) - (acc0 >> 15);
            rx_inout[n] = clamp_i16(e0);

            const uint32_t o0 = (x0 >> 16) | (x1 << 16);
            const uint32_t o1 = (x1 >> 16) | (x2 << 16);
            const uint32_t o2 = (x2 >> 16) | (x3 << 16);
            const uint32_t o3 = (x3 >> 16) | (x4 << 16);
            int32_t acc1 = 0;
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc1) : "r"(o0), "r"(w76));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc1) : "r"(o1), "r"(w54));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc1) : "r"(o2), "r"(w32));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc1) : "r"(o3), "r"(w10));
            int32_t e1 = static_cast<int32_t>(rx_inout[n + 1u]) - (acc1 >> 15);
            rx_inout[n + 1u] = clamp_i16(e1);

            x0 = x1; x1 = x2; x2 = x3; x3 = x4;
        }
        if (n < n_clamped) {
            int32_t acc0 = 0;
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x0), "r"(w76));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x1), "r"(w54));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x2), "r"(w32));
            __asm__("smlad %0, %1, %2, %0" : "+r"(acc0) : "r"(x3), "r"(w10));
            int32_t e0 = static_cast<int32_t>(rx_inout[n]) - (acc0 >> 15);
            if (e0 > 32767) e0 = 32767; else if (e0 < -32767) e0 = -32767;
            rx_inout[n] = static_cast<int16_t>(e0);
        }
#else
        const int32_t w0 = w_q15_[0], w1 = w_q15_[1], w2 = w_q15_[2], w3 = w_q15_[3];
        const int32_t w4 = w_q15_[4], w5 = w_q15_[5], w6 = w_q15_[6], w7 = w_q15_[7];
        for (size_t n = 0; n < n_clamped; ++n) {
            const int16_t* p = buf + n;
            int32_t y_q15 = ((w7 * p[0] + w6 * p[1]) >> 15) + ((w5 * p[2] + w4 * p[3]) >> 15)
                          + ((w3 * p[4] + w2 * p[5]) >> 15) + ((w1 * p[6] + w0 * p[7]) >> 15);
            int32_t e = static_cast<int32_t>(rx_inout[n]) - y_q15;
            if (e > 32767) e = 32767;
            else if (e < -32767) e = -32767;
            rx_inout[n] = static_cast<int16_t>(e);
        }
#endif
    } else {
        const float mu_scale = mu * 32768.0f;
        int32_t w0 = w_q15_[0], w1 = w_q15_[1], w2 = w_q15_[2], w3 = w_q15_[3];
        int32_t w4 = w_q15_[4], w5 = w_q15_[5], w6 = w_q15_[6], w7 = w_q15_[7];
        for (size_t n = 0; n < n_clamped; ++n) {
            const int16_t* p = buf + n;
            const int32_t h7 = p[0], h6 = p[1], h5 = p[2], h4 = p[3];
            const int32_t h3 = p[4], h2 = p[5], h1 = p[6], h0 = p[7];
            int32_t y_q15 = ((w7 * h7 + w6 * h6) >> 15) + ((w5 * h5 + w4 * h4) >> 15)
                          + ((w3 * h3 + w2 * h2) >> 15) + ((w1 * h1 + w0 * h0) >> 15);
            int32_t e = static_cast<int32_t>(rx_inout[n]) - y_q15;
            if (e > 32767) e = 32767;
            else if (e < -32767) e = -32767;
            rx_inout[n] = static_cast<int16_t>(e);

            // Adapt every 7th sample (coprime to 64/96/102/256/272, zero-divide via
            // ((n + updates_) & 7u) == 0u): ~7,400 uniform-phase updates during ECT.
            if (((n + updates_) & 7u) == 0u) {
                float energy = 10000.0f
                    + static_cast<float>(h0 * h0 + h1 * h1 + h2 * h2 + h3 * h3)
                    + static_cast<float>(h4 * h4 + h5 * h5 + h6 * h6 + h7 * h7);
                const float gain = mu_scale * static_cast<float>(e) / energy;
                auto upd = [&](int32_t& w, int32_t h) {
                    w += static_cast<int32_t>(gain * static_cast<float>(h));
                    if (w > 32767) w = 32767;
                    else if (w < -32767) w = -32767;
                };
                upd(w0, h0); upd(w1, h1); upd(w2, h2); upd(w3, h3);
                upd(w4, h4); upd(w5, h5); upd(w6, h6); upd(w7, h7);
                ++updates_;
            }
        }
        w_q15_[0] = w0; w_q15_[1] = w1; w_q15_[2] = w2; w_q15_[3] = w3;
        w_q15_[4] = w4; w_q15_[5] = w5; w_q15_[6] = w6; w_q15_[7] = w7;
    }

    for (int i = 0; i < 8; ++i) {
        int idx = static_cast<int>(n_clamped) + 6 - i;
        hist_[i] = (idx >= 0) ? buf[idx] : 0;
    }
}

} // namespace spldsl::g992

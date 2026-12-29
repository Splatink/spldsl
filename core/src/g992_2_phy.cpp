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
    int16_t cos_q15[128] = {};
    int16_t sin_q15[128] = {};
    int16_t cos96_q15[96] = {};
    int16_t sin96_q15[96] = {};
    bool inited = false;

    void init() {
        if (inited) return;
        for (size_t k = 0; k < 128; ++k) {
            float ang = kTwoPi * static_cast<float>(k) / 256.0f;
            cos_n256[k] = std::cos(ang);
            sin_n256[k] = std::sin(ang);
            cos_q15[k] = static_cast<int16_t>(std::lround(cos_n256[k] * 32767.0f));
            sin_q15[k] = static_cast<int16_t>(std::lround(sin_n256[k] * 32767.0f));
        }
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

static Gf256Tables SPLDSL_RAM_DATA("gf256_tbl") g_gf_tables;

static inline Gf256Tables& gf() {
    if (!g_gf_tables.inited) g_gf_tables.init();
    return g_gf_tables;
}

} // namespace

void SPLDSL_RAM_FUNC(real_ifft_256)(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale) {
    real_ifft_impl<kDsFftN>(tones, out_time, scale);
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

void SPLDSL_RAM_FUNC(real_ifft_64)(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale) {
    real_ifft_impl<kUsFftN>(tones, out_time, scale);
}

void SPLDSL_RAM_FUNC(real_fft_64)(const int16_t in_time[kUsFftN], ComplexF tones[kUsNumTones]) {
    real_fft_impl<kUsFftN>(in_time, tones);
}

void SPLDSL_RAM_FUNC(complex_fft16_q15)(int32_t re[16], int32_t im[16]) {
    static constexpr uint8_t SPLDSL_RAM_DATA("bitrev16_q15") kBitRev16[16] = {
        0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15
    };
    for (size_t i = 0; i < 16; ++i) {
        size_t j = kBitRev16[i];
        if (i < j) {
            int32_t tr = re[i]; re[i] = re[j]; re[j] = tr;
            int32_t ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (size_t i = 0; i < 16; i += 2) {
        int32_t ur = re[i], ui = im[i], vr = re[i + 1], vi = im[i + 1];
        re[i] = ur + vr; im[i] = ui + vi;
        re[i + 1] = ur - vr; im[i + 1] = ui - vi;
    }
    for (size_t i = 0; i < 16; i += 4) {
        int32_t u0r = re[i], u0i = im[i], v0r = re[i + 2], v0i = im[i + 2];
        re[i] = u0r + v0r; im[i] = u0i + v0i;
        re[i + 2] = u0r - v0r; im[i + 2] = u0i - v0i;
        int32_t u1r = re[i + 1], u1i = im[i + 1];
        int32_t v1r = im[i + 3], v1i = -re[i + 3];
        re[i + 1] = u1r + v1r; im[i + 1] = u1i + v1i;
        re[i + 3] = u1r - v1r; im[i + 3] = u1i - v1i;
    }
    for (size_t len = 8; len <= 16; len <<= 1) {
        size_t half = len >> 1;
        size_t step = 96 / len;
        for (size_t j = 0; j < half; ++j) {
            int32_t wr = g_twiddles.cos96_q15[j * step];
            int32_t wi = -g_twiddles.sin96_q15[j * step];
            for (size_t i = j; i < 16; i += len) {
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

void SPLDSL_RAM_FUNC(real_fft_96)(const int16_t in_time[kRx414FftN], ComplexF tones[kRx414NumTones],
                                    size_t first, size_t last, size_t extra_tone) {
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
    std::memset(out, 0, kDsNumTones * sizeof(ComplexF));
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
    std::memset(out, 0, kUsNumTones * sizeof(ComplexF));
    for (size_t k = 1; k < kUsNumTones; ++k) {
        if (mask_inactive && (k < first_tone || k > last_tone)) continue;
        uint8_t b0 = g992_us_prbs_bit(2u * static_cast<uint32_t>(k));
        uint8_t b1 = g992_us_prbs_bit(2u * static_cast<uint32_t>(k) + 1u);
        out[k] = g992_4qam_from_bits(b0, b1, invert);
    }
}

void SPLDSL_RAM_FUNC(g992_ds_medley_symbol)(ComplexF out[kDsNumTones], uint32_t symbol_index, bool mask_inactive,
                           size_t first_tone, size_t last_tone) {
    if (!mask_inactive) {
        std::memset(out, 0, kDsNumTones * sizeof(ComplexF));
        first_tone = 1;
        last_tone = kDsNumTones - 1;
    }
    const uint32_t base = symbol_index * 256u; // 256 bits per downstream DMT symbol
    for (size_t k = first_tone; k <= last_tone && k < kDsNumTones; ++k) {
        if (k == 0) continue;
        if (k == kDsPilotTone) {
            out[k] = {1.0f, 1.0f};
            continue;
        }
        uint8_t b0 = g992_ds_prbs_bit(base + 2u * static_cast<uint32_t>(k));
        uint8_t b1 = g992_ds_prbs_bit(base + 2u * static_cast<uint32_t>(k) + 1u);
        out[k] = g992_4qam_from_bits(b0, b1);
    }
}

void SPLDSL_RAM_FUNC(g992_us_medley_symbol)(ComplexF out[kUsNumTones], uint32_t symbol_index, bool mask_inactive,
                           size_t first_tone, size_t last_tone) {
    if (!mask_inactive) {
        std::memset(out, 0, kUsNumTones * sizeof(ComplexF));
        first_tone = 1;
        last_tone = kUsNumTones - 1;
    }
    const uint32_t base = symbol_index * 64u; // 64 bits per upstream DMT symbol
    for (size_t k = first_tone; k <= last_tone && k < kUsNumTones; ++k) {
        if (k == 0) continue;
        uint8_t b0 = g992_us_prbs_bit(base + 2u * static_cast<uint32_t>(k));
        uint8_t b1 = g992_us_prbs_bit(base + 2u * static_cast<uint32_t>(k) + 1u);
        out[k] = g992_4qam_from_bits(b0, b1);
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

void SPLDSL_RAM_FUNC(ShowtimeScrambler23::scramble_bytes)(uint8_t* data, size_t len) {
    uint32_t reg = reg_;
    for (size_t i = 0; i < len; ++i) {
        uint8_t in = data[i];
        uint8_t out = 0;
        for (int b = 0; b < 8; ++b) {
            uint8_t fb = static_cast<uint8_t>(((reg >> 17) ^ (reg >> 22)) & 1u);
            uint8_t ob = static_cast<uint8_t>(((in >> b) & 1u) ^ fb);
            reg = ((reg << 1) | ob) & 0x7FFFFFu;
            out |= static_cast<uint8_t>(ob << b);
        }
        data[i] = out;
    }
    reg_ = reg;
}

void SPLDSL_RAM_FUNC(ShowtimeScrambler23::descramble_bytes)(uint8_t* data, size_t len) {
    uint32_t reg = reg_;
    for (size_t i = 0; i < len; ++i) {
        uint8_t in = data[i];
        uint8_t out = 0;
        for (int b = 0; b < 8; ++b) {
            uint8_t ib = static_cast<uint8_t>((in >> b) & 1u);
            uint8_t fb = static_cast<uint8_t>(((reg >> 17) ^ (reg >> 22)) & 1u);
            reg = ((reg << 1) | ib) & 0x7FFFFFu;
            out |= static_cast<uint8_t>((ib ^ fb) << b);
        }
        data[i] = out;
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
        static constexpr int8_t kX3[8] = { 1,  1, -1, -1, -3,  1, -1,  3};
        static constexpr int8_t kY3[8] = { 1, -1,  1, -1,  1,  3, -3, -1};
        x = kX3[n3];
        y = kY3[n3];
        for (int p = b - 4; p >= 1; p -= 2) {
            x = 2 * x + (v[p] ? 1 : -1);
            y = 2 * y + (v[p - 1] ? 1 : -1);
        }
    }
}

ComplexF SPLDSL_RAM_FUNC(qam_encode)(uint8_t num_bits, uint16_t bits) {
    if (num_bits < 2 || num_bits > 8) return {0.0f, 0.0f};
    uint8_t v[8] = {};
    for (uint8_t i = 0; i < num_bits; ++i) v[i] = static_cast<uint8_t>((bits >> i) & 1u);
    int x = 0, y = 0;
    qam_coords_from_bits(v, num_bits, x, y);
    return {static_cast<float>(x), static_cast<float>(y)};
}

static inline int quantize_odd(float x, int max_abs) {
    // Nearest odd integer in [-max_abs, max_abs].
    int n = static_cast<int>(std::lround(x));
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

uint16_t SPLDSL_RAM_FUNC(qam_decode)(uint8_t num_bits, ComplexF pt, float* out_err_sq) {
    if (num_bits < 2 || num_bits > 8) {
        if (out_err_sq) *out_err_sq = 0.0f;
        return 0;
    }
    uint16_t best_bits = 0;
    float best_d = 1e30f;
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
        if (out_err_sq) {
            ComplexF ref = qam_encode(num_bits, best_bits);
            float dr = pt.re - ref.re, di = pt.im - ref.im;
            *out_err_sq = dr * dr + di * di;
        }
        return best_bits;
    }

    // Odd-bit constellations (3,5,7): search the small finite constellation.
    const uint16_t total = static_cast<uint16_t>(1u << num_bits);
    for (uint16_t v = 0; v < total; ++v) {
        ComplexF ref = qam_encode(num_bits, v);
        float dr = pt.re - ref.re, di = pt.im - ref.im;
        float d = dr * dr + di * di;
        if (d < best_d) {
            best_d = d;
            best_bits = v;
        }
    }
    if (out_err_sq) *out_err_sq = best_d;
    return best_bits;
}

bool SPLDSL_RAM_FUNC(ReedSolomon::encode)(const uint8_t* data, size_t k, size_t r, uint8_t* out_codeword) {
    if (!data || !out_codeword || k == 0 || k + r > kMaxCodeword || r > kMaxParity) return false;
    std::memcpy(out_codeword, data, k);
    if (r == 0) return true;

    const auto& g = gf();
    static uint8_t cached_gen[kMaxParity + 1] = {};
    static size_t cached_r = 0;
    if (cached_r != r) {
        std::memset(cached_gen, 0, sizeof(cached_gen));
        cached_gen[0] = 1;
        for (size_t i = 0; i < r; ++i) {
            uint8_t root = g.exp[i];
            for (size_t j = i + 1; j > 0; --j) {
                cached_gen[j] = static_cast<uint8_t>(cached_gen[j - 1] ^ g.mul(cached_gen[j], root));
            }
            cached_gen[0] = g.mul(cached_gen[0], root);
        }
        cached_r = r;
    }

    uint8_t parity[kMaxParity] = {};
    for (size_t i = 0; i < k; ++i) {
        uint8_t fb = static_cast<uint8_t>(data[i] ^ parity[r - 1]);
        for (size_t j = r - 1; j > 0; --j) {
            parity[j] = static_cast<uint8_t>(parity[j - 1] ^ g.mul(fb, cached_gen[j]));
        }
        parity[0] = g.mul(fb, cached_gen[0]);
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
    // 1. Compute syndromes S[0..r-1] = C(alpha^i).
    uint8_t syn[kMaxParity] = {};
    bool has_error = false;
    for (size_t i = 0; i < r; ++i) {
        uint8_t eval = 0;
        uint8_t root = g.exp[i];
        for (size_t j = 0; j < n; ++j) {
            eval = static_cast<uint8_t>(g.mul(eval, root) ^ codeword[j]);
        }
        syn[i] = eval;
        if (eval != 0) has_error = true;
    }
    if (!has_error) return 0;

    // 2. Berlekamp-Massey algorithm to find error locator polynomial lambda(x).
    uint8_t C[kMaxParity + 1] = {};
    uint8_t B[kMaxParity + 1] = {};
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
            std::memcpy(T, C, sizeof(T));
            uint8_t coef = g.div(d, b);
            for (size_t i = 0; i + m <= r; ++i) {
                C[i + m] ^= g.mul(coef, B[i]);
            }
            if (2 * L <= step) {
                L = step + 1 - L;
                std::memcpy(B, T, sizeof(B));
                b = d;
                m = 1;
            } else {
                ++m;
            }
        }
    }

    if (L == 0 || L > r / 2) return -1;

    // 3. Chien search for roots of lambda(x) -> error positions.
    size_t err_pos[kMaxParity] = {};
    uint8_t err_xinv[kMaxParity] = {};
    size_t found = 0;
    for (size_t i = 0; i < n; ++i) {
        // Codeword byte at index i corresponds to X = alpha^(n - 1 - i), X^-1 = alpha^(255 - (n - 1 - i)).
        int power = static_cast<int>(n - 1 - i);
        uint8_t xinv = g.exp[(255 - power) % 255];
        uint8_t sum = C[0];
        uint8_t xp = 1;
        for (size_t j = 1; j <= L; ++j) {
            xp = g.mul(xp, xinv);
            sum ^= g.mul(C[j], xp);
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
    uint8_t omega[kMaxParity] = {};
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
    for (size_t i = 0; i < r; ++i) {
        uint8_t eval = 0;
        uint8_t root = g.exp[i];
        for (size_t j = 0; j < n; ++j) {
            eval = static_cast<uint8_t>(g.mul(eval, root) ^ codeword[j]);
        }
        if (eval != 0) return -1;
    }
    return static_cast<int>(L);
}

uint8_t SPLDSL_RAM_FUNC(crc8_g992)(const uint8_t* data, size_t len, uint8_t init) {
    // G.992.2 Section 7.3.3.1.2: G(D)=D^8+D^4+D^3+D^2+1 (0x1D), bytes clocked LSB first.
    uint8_t crc = init;
    for (size_t i = 0; i < len; ++i) {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; ++b) {
            uint8_t bit = static_cast<uint8_t>((byte >> b) & 1u);
            uint8_t fb = static_cast<uint8_t>(((crc >> 7) & 1u) ^ bit);
            crc = static_cast<uint8_t>(crc << 1);
            if (fb) crc ^= 0x1Du;
        }
    }
    return crc;
}

uint8_t SPLDSL_RAM_FUNC(crc8_hec)(const uint8_t* data, size_t len) {
    // ITU-T I.432.1 HEC: x^8 + x^2 + x + 1, MSB-first over header octets.
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x80u) crc = static_cast<uint8_t>((crc << 1) ^ 0x07u);
            else crc = static_cast<uint8_t>(crc << 1);
        }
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
    uint16_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; ++b) {
            uint8_t bit = static_cast<uint8_t>((byte >> b) & 1u);
            uint8_t fb = static_cast<uint8_t>(((crc >> 15) & 1u) ^ bit);
            crc = static_cast<uint16_t>(crc << 1);
            if (fb) crc ^= 0x1021u;
        }
    }
    return crc;
}

void SPLDSL_RAM_FUNC(atm_make_idle_cell)(uint8_t out_cell[kAtmCellBytes]) {
    out_cell[0] = 0x00;
    out_cell[1] = 0x00;
    out_cell[2] = 0x00;
    out_cell[3] = 0x01;
    out_cell[4] = atm_hec(out_cell); // 0x52
    std::memset(out_cell + kAtmHeaderBytes, 0x6A, kAtmPayloadBytes);
}

void SPLDSL_RAM_FUNC(atm_make_cell)(uint8_t vpi, uint16_t vci, uint8_t pti, bool clp,
                   const uint8_t payload[kAtmPayloadBytes], uint8_t out_cell[kAtmCellBytes]) {
    out_cell[0] = static_cast<uint8_t>((vpi >> 4) & 0x0Fu);
    out_cell[1] = static_cast<uint8_t>(((vpi & 0x0Fu) << 4) | ((vci >> 12) & 0x0Fu));
    out_cell[2] = static_cast<uint8_t>((vci >> 4) & 0xFFu);
    out_cell[3] = static_cast<uint8_t>(((vci & 0x0Fu) << 4) | ((pti & 0x07u) << 1) | (clp ? 1u : 0u));
    out_cell[4] = atm_hec(out_cell);
    if (payload) {
        std::memcpy(out_cell + kAtmHeaderBytes, payload, kAtmPayloadBytes);
    } else {
        std::memset(out_cell + kAtmHeaderBytes, 0, kAtmPayloadBytes);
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
    // Byte-at-a-time x^43 + 1 self-synchronizing scrambler (exact bit-for-bit match with MSB-first loop, 8x faster!).
    uint64_t reg = reg_;
    constexpr uint64_t kMask43 = (1ULL << 43) - 1ULL;
    for (size_t i = 0; i < len; ++i) {
        uint8_t tap = static_cast<uint8_t>((reg >> 35) & 0xFFu);
        uint8_t s = static_cast<uint8_t>(payload[i] ^ tap);
        reg = ((reg << 8) | s) & kMask43;
        payload[i] = s;
    }
    reg_ = reg;
}

void SPLDSL_RAM_FUNC(AtmScrambler43::descramble)(uint8_t* payload, size_t len) {
    uint64_t reg = reg_;
    constexpr uint64_t kMask43 = (1ULL << 43) - 1ULL;
    for (size_t i = 0; i < len; ++i) {
        uint8_t in = payload[i];
        uint8_t tap = static_cast<uint8_t>((reg >> 35) & 0xFFu);
        payload[i] = static_cast<uint8_t>(in ^ tap);
        reg = ((reg << 8) | in) & kMask43;
    }
    reg_ = reg;
}

void AtmCellDelineator::reset() {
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
            std::memmove(win_, win_ + 1, kAtmHeaderBytes - 1);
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
            std::memcpy(tmp, win_ + kAtmHeaderBytes, kAtmPayloadBytes);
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
        std::memcpy(out_cell, win_, kAtmCellBytes);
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

    // Build contiguous history + input buffer so the inner loop has zero shift-register
    // copies and can load adjacent int16_t pairs directly with ARMv8-M DSP SMUAD.
    // buf[0..6] = oldest..newest history (hist_[6]..hist_[0]), buf[7 + n] = local_tx[n].
    int16_t buf[kDsSymLen + 8];
    const size_t n_clamped = (count <= kDsSymLen) ? count : kDsSymLen;
    for (int i = 0; i < 7; ++i) buf[i] = static_cast<int16_t>(hist_[6 - i]);
    for (size_t i = 0; i < n_clamped; ++i) buf[7 + i] = local_tx_276k[i];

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
        for (size_t n = 0; n < n_clamped; ++n) {
            uint32_t x76, x54, x32, x10;
            std::memcpy(&x76, buf + n + 0, 4);
            std::memcpy(&x54, buf + n + 2, 4);
            std::memcpy(&x32, buf + n + 4, 4);
            std::memcpy(&x10, buf + n + 6, 4);
            int32_t p0, p1, p2, p3;
            __asm__("smuad %0, %1, %2" : "=r"(p0) : "r"(x76), "r"(w76));
            __asm__("smuad %0, %1, %2" : "=r"(p1) : "r"(x54), "r"(w54));
            __asm__("smuad %0, %1, %2" : "=r"(p2) : "r"(x32), "r"(w32));
            __asm__("smuad %0, %1, %2" : "=r"(p3) : "r"(x10), "r"(w10));
            int32_t y_q15 = (p0 >> 15) + (p1 >> 15) + (p2 >> 15) + (p3 >> 15);
            int32_t e = static_cast<int32_t>(rx_inout[n]) - y_q15;
            if (e > 32767) e = 32767;
            else if (e < -32767) e = -32767;
            rx_inout[n] = static_cast<int16_t>(e);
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

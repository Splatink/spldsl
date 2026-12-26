#include "spldsl/dsp_utils.hpp"

#include <algorithm>
#include <cmath>
#include <complex>

namespace spldsl {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kAdcFullScaleMv = 3300.0f;
constexpr float kAdcMaxCounts = 4095.0f;
} // namespace

void DcBlocker::reset() {
    prev_x_ = 0.0f;
    prev_y_ = 0.0f;
}

float DcBlocker::process(float x) {
    float y = x - prev_x_ + alpha_ * prev_y_;
    prev_x_ = x;
    prev_y_ = y;
    return y;
}

void DcBlocker::process_block(const uint16_t* adc_in, float* out, size_t n, float& out_dc_mv) {
    if (n == 0) {
        out_dc_mv = 1650.0f;
        return;
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < n; ++i) {
        sum += adc_in[i];
    }
    int32_t mean_i = static_cast<int32_t>(sum / static_cast<uint32_t>(n));
    out_dc_mv = static_cast<float>(mean_i) * (kAdcFullScaleMv / kAdcMaxCounts);

    // Fast integer 1st-order DC blocker (alpha = 31/32 = 0.96875, ~1.24 kHz HPF @ 250 kHz) — zero soft-float in loop!
    int32_t px = mean_i;
    int32_t py = 0;
    constexpr float kScale = 2.0f / kAdcMaxCounts;
    for (size_t i = 0; i < n; ++i) {
        int32_t x = static_cast<int32_t>(adc_in[i]);
        int32_t y = (x - px) + ((py * 31) >> 5);
        px = x;
        py = y;
        out[i] = static_cast<float>(y) * kScale;
    }
    prev_x_ = static_cast<float>(px);
    prev_y_ = static_cast<float>(py);
}

void DcBlocker::process_block_q12(const uint16_t* adc_in, int16_t* out_q12, size_t n, float& out_dc_mv) {
    if (n == 0) {
        out_dc_mv = 1650.0f;
        return;
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < n; ++i) {
        sum += adc_in[i];
    }
    int32_t mean_i = static_cast<int32_t>(sum / static_cast<uint32_t>(n));
    out_dc_mv = static_cast<float>(mean_i) * (kAdcFullScaleMv / kAdcMaxCounts);

    // Pure integer 1st-order DC blocker (alpha = 31/32 = 0.96875, ~1.24 kHz HPF @ 250 kHz).
    // Output is directly in Q12 [-4095..+4095] (2048 = 1.0 full-scale) with zero soft-float ops.
    int32_t px = mean_i;
    int32_t py = 0;
    for (size_t i = 0; i < n; ++i) {
        int32_t x = static_cast<int32_t>(adc_in[i]);
        int32_t y = (x - px) + ((py * 31) >> 5);
        px = x;
        py = y;
#if SPLDSL_HAS_ARM_SAT
        int32_t sat;
        asm("ssat %0, #13, %1" : "=r"(sat) : "r"(y));
        if (sat == -4096) sat = -4095;
        out_q12[i] = static_cast<int16_t>(sat);
#else
        if (y > 4095) y = 4095;
        else if (y < -4095) y = -4095;
        out_q12[i] = static_cast<int16_t>(y);
#endif
    }
    prev_x_ = static_cast<float>(px);
    prev_y_ = static_cast<float>(py);
}

void compute_spectrum_32(const float* samples, size_t count, uint8_t out_bins[kSpectrumBins]) {
    constexpr size_t N = 64;
    std::complex<float> buf[N];

    // Take the most energetic / middle 64-sample window with Hann windowing.
    size_t start = (count > N) ? (count / 3) : 0;
    if (start + N > count) start = (count >= N) ? (count - N) : 0;

    for (size_t i = 0; i < N; ++i) {
        float w = 0.5f * (1.0f - std::cos(2.0f * kPi * static_cast<float>(i) / static_cast<float>(N - 1)));
        float s = (start + i < count) ? samples[start + i] : 0.0f;
        buf[i] = std::complex<float>(s * w, 0.0f);
    }

    // Bit-reversal permutation for radix-2 FFT (N=64, log2N=6).
    for (size_t i = 1, j = 0; i < N; ++i) {
        size_t bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(buf[i], buf[j]);
    }

    // Cooley-Tukey iterative FFT.
    for (size_t len = 2; len <= N; len <<= 1) {
        float angle = -2.0f * kPi / static_cast<float>(len);
        std::complex<float> wlen(std::cos(angle), std::sin(angle));
        for (size_t i = 0; i < N; i += len) {
            std::complex<float> w(1.0f, 0.0f);
            for (size_t j = 0; j < len / 2; ++j) {
                std::complex<float> u = buf[i + j];
                std::complex<float> v = buf[i + j + len / 2] * w;
                buf[i + j] = u + v;
                buf[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }

    // Map dB range [-60 dB .. 0 dB] to uint8 [0 .. 255].
    for (size_t k = 0; k < kSpectrumBins; ++k) {
        float mag = std::abs(buf[k]) / static_cast<float>(N / 2);
        float db = 20.0f * std::log10(mag + 1e-6f);
        float norm = (db + 60.0f) / 60.0f;
        norm = std::clamp(norm, 0.0f, 1.0f);
        out_bins[k] = static_cast<uint8_t>(norm * 255.0f);
    }
}

float goertzel_power(const float* samples, size_t count, float freq_hz, float sample_rate_hz) {
    if (count == 0) return 0.0f;
    float omega = 2.0f * kPi * freq_hz / sample_rate_hz;
    float coeff = 2.0f * std::cos(omega);
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        s0 = samples[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return power / static_cast<float>(count * count);
}

LineMetrics analyze_line_waveform(const uint16_t* adc_samples, size_t count) {
    LineMetrics m;
    if (count < 16) return m;

    uint16_t min_v = 4095;
    uint16_t max_v = 0;
    uint32_t sum = 0;
    for (size_t i = 0; i < count; ++i) {
        if (adc_samples[i] < min_v) min_v = adc_samples[i];
        if (adc_samples[i] > max_v) max_v = adc_samples[i];
        sum += adc_samples[i];
    }
    float mean = static_cast<float>(sum) / count;
    m.dc_offset_mv = (mean / kAdcMaxCounts) * kAdcFullScaleMv;
    m.signal_vpp_mv = (static_cast<float>(max_v - min_v) / kAdcMaxCounts) * kAdcFullScaleMv;

    // Estimate 10%-90% rise time from strongest upward transition.
    float low_th = static_cast<float>(min_v) + 0.15f * static_cast<float>(max_v - min_v);
    float high_th = static_cast<float>(min_v) + 0.85f * static_cast<float>(max_v - min_v);
    size_t best_rise_samples = 0;
    if (max_v > min_v + 40) {
        for (size_t i = 0; i + 1 < count; ++i) {
            if (adc_samples[i] <= low_th && adc_samples[i + 1] > low_th) {
                for (size_t j = i + 1; j < std::min(count, i + 16); ++j) {
                    if (adc_samples[j] >= high_th) {
                        size_t dt = j - i;
                        if (best_rise_samples == 0 || dt < best_rise_samples) {
                            best_rise_samples = dt;
                        }
                        break;
                    }
                }
            }
        }
    }
    const float sample_us = 1e6f / static_cast<float>(kSampleRateHz);
    m.rc_rise_time_us = (best_rise_samples > 0) ? (static_cast<float>(best_rise_samples) * sample_us) : sample_us;

    // Rough noise floor estimate from quietest 16-sample segment.
    // For 16 12-bit samples, both 16 * sum(x^2) and sum(x)^2 fit in
    // uint32_t. Keep soft float out of the RP2040 capture loop.
    uint32_t min_scaled_var = UINT32_MAX;
    for (size_t i = 0; i + 16 <= count; i += 16) {
        uint32_t total = 0, squares = 0;
        for (size_t j = 0; j < 16; ++j) {
            uint32_t v = adc_samples[i + j];
            total += v;
            squares += v * v;
        }
        min_scaled_var = std::min(min_scaled_var, 16u * squares - total * total);
    }
    const float min_var = min_scaled_var / (256.0f * kAdcMaxCounts * kAdcMaxCounts);
    m.noise_floor_db = 10.0f * std::log10(std::max(min_var, 1e-10f));
    return m;
}

} // namespace spldsl

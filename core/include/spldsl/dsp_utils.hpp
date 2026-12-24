#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl {

struct LineMetrics {
    float dc_offset_mv = 1650.0f;
    float signal_vpp_mv = 0.0f;
    float noise_floor_db = -60.0f;
    float snr_db = 0.0f;
    float rc_rise_time_us = 0.0f;
};

// Simple 1st-order DC blocker (high-pass ~250 Hz at 32 kHz) to remove earth-ground DC offset and 50/60 Hz hum.
class DcBlocker {
public:
    explicit DcBlocker(float alpha = 0.95f) : alpha_(alpha) {}
    void reset();
    float process(float x);
    void process_block(const uint16_t* adc_in, float* out, size_t n, float& out_dc_mv);
    void process_block_q12(const uint16_t* adc_in, int16_t* out_q12, size_t n, float& out_dc_mv);

private:
    float alpha_;
    float prev_x_ = 0.0f;
    float prev_y_ = 0.0f;
};

// Compute 64-point real FFT magnitudes (32 bins covering 0..16 kHz) in dB mapped to uint8 [0..255].
void compute_spectrum_32(const float* samples, size_t count, uint8_t out_bins[kSpectrumBins]);

// Single-frequency Goertzel power detector (normalized to block length).
float goertzel_power(const float* samples, size_t count, float freq_hz, float sample_rate_hz = static_cast<float>(kSampleRateHz));

// Estimate peak-to-peak signal (mV), noise floor (dB), and 10%-90% edge rise time (us) from an ADC burst.
LineMetrics analyze_line_waveform(const uint16_t* adc_samples, size_t count);

} // namespace spldsl

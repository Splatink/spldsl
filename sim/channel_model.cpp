#include "channel_model.hpp"
#include "spldsl/config.hpp"

#include <algorithm>
#include <cmath>

namespace spldsl::sim {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kVdd = 3.3f;
} // namespace

ChannelParams ChannelParams::bench_10cm() {
    ChannelParams p;
    p.attenuation = 0.95f;
    p.rc_cutoff_hz = 15000.0f;
    p.dc_offset_v = 1.65f;
    p.mains_hum_vpp = 0.005f;
    p.noise_vrms = 0.008f;
    p.impulse_prob = 0.0f;
    p.echo_gain = 0.0f;
    p.clock_drift_ppm = 20.0f;
    return p;
}

ChannelParams ChannelParams::copper_200m() {
    ChannelParams p;
    p.attenuation = 0.45f;
    p.rc_cutoff_hz = 6500.0f;
    p.dc_offset_v = 1.40f;
    p.mains_hum_vpp = 0.12f;
    p.noise_vrms = 0.04f;
    p.impulse_prob = 0.0005f;
    p.impulse_amp_v = 0.35f;
    p.echo_gain = 0.12f;
    p.echo_delay_samples = 5;
    p.clock_drift_ppm = 50.0f;
    return p;
}

ChannelParams ChannelParams::fence_500m_earth() {
    ChannelParams p;
    p.attenuation = 0.18f;
    p.rc_cutoff_hz = 4500.0f;
    p.dc_offset_v = 1.15f; // Earth-ground potential offset!
    p.mains_hum_vpp = 0.35f;
    p.noise_vrms = 0.09f;
    p.impulse_prob = 0.002f;
    p.impulse_amp_v = 0.65f;
    p.echo_gain = 0.20f;
    p.echo_delay_samples = 8;
    p.clock_drift_ppm = -60.0f;
    return p;
}

ChannelParams ChannelParams::survival_extreme() {
    ChannelParams p;
    p.attenuation = 0.10f;
    p.rc_cutoff_hz = 3200.0f;
    p.dc_offset_v = 0.95f;
    p.mains_hum_vpp = 0.50f;
    p.noise_vrms = 0.24f; // Sub-0 dB wideband SNR!
    p.impulse_prob = 0.004f;
    p.impulse_amp_v = 0.90f;
    p.echo_gain = 0.15f;
    p.echo_delay_samples = 10;
    p.clock_drift_ppm = 40.0f;
    return p;
}

ChannelModel::ChannelModel(const ChannelParams& p, uint32_t seed) : params_(p), rng_(seed) {}

std::vector<uint16_t> ChannelModel::transmit_through_wire(const uint8_t* tx_bits, size_t count) {
    // Pad with leading & trailing idle samples so the receiver must find sync cleanly.
    const size_t pad_pre = 24;
    const size_t pad_post = 24;
    const size_t total_in = pad_pre + count + pad_post;

    std::vector<float> analog(total_in, 0.0f);
    for (size_t i = 0; i < count; ++i) {
        // Digital 0/1 centered around 0V before attenuation (+/- 1.65V).
        analog[pad_pre + i] = tx_bits[i] ? (kVdd * 0.5f) : (-kVdd * 0.5f);
    }

    // 1. Apply wire RC low-pass filter (1-pole IIR).
    const float fs = static_cast<float>(kSampleRateHz);
    const float rc = 1.0f / (2.0f * kPi * std::max(params_.rc_cutoff_hz, 300.0f));
    const float dt = 1.0f / fs;
    const float alpha = dt / (rc + dt);

    std::vector<float> filtered(total_in, 0.0f);
    float y = 0.0f;
    for (size_t i = 0; i < total_in; ++i) {
        y += alpha * (analog[i] - y);
        filtered[i] = y * params_.attenuation;
    }

    // 2. Add unterminated fence multipath reflection echo.
    if (params_.echo_gain > 0.0f && params_.echo_delay_samples > 0) {
        std::vector<float> echoed = filtered;
        for (size_t i = params_.echo_delay_samples; i < total_in; ++i) {
            echoed[i] += params_.echo_gain * filtered[i - params_.echo_delay_samples];
        }
        filtered.swap(echoed);
    }

    // 3. Resample with clock drift (+/- ppm) + add DC earth offset, 50/60 Hz mains hum, AWGN, and impulse spikes.
    const double ratio = 1.0 + static_cast<double>(params_.clock_drift_ppm) * 1e-6;
    const size_t out_len = static_cast<size_t>(std::floor(static_cast<double>(total_in - 1) / ratio));

    std::normal_distribution<float> awgn(0.0f, params_.noise_vrms);
    std::uniform_real_distribution<float> uni(0.0f, 1.0f);

    std::vector<uint16_t> adc_out(out_len);
    const double dhum = 2.0 * kPi * static_cast<double>(params_.mains_freq_hz) / static_cast<double>(kSampleRateHz);

    for (size_t i = 0; i < out_len; ++i) {
        double src = static_cast<double>(i) * ratio;
        size_t i0 = static_cast<size_t>(src);
        float frac = static_cast<float>(src - static_cast<double>(i0));
        float sig = filtered[i0] * (1.0f - frac) + filtered[std::min(i0 + 1, total_in - 1)] * frac;

        float hum = (params_.mains_hum_vpp * 0.5f) * static_cast<float>(std::sin(hum_phase_));
        hum_phase_ += dhum;
        if (hum_phase_ >= 2.0 * kPi) hum_phase_ -= 2.0 * kPi;

        float noise = awgn(rng_);
        if (params_.impulse_prob > 0.0f && uni(rng_) < params_.impulse_prob) {
            noise += (uni(rng_) < 0.5f ? 1.0f : -1.0f) * params_.impulse_amp_v;
        }

        float volts = std::clamp(params_.dc_offset_v + sig + hum + noise, 0.0f, kVdd);
        adc_out[i] = static_cast<uint16_t>(std::lround((volts / kVdd) * 4095.0f));
    }
    return adc_out;
}

} // namespace spldsl::sim

#include "channel_model.hpp"
#include "spldsl/config.hpp"
#include "spldsl/phy_digital.hpp"

#include <algorithm>
#include <cmath>

namespace spldsl::sim {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kVdd = 3.3f;
} // namespace

ChannelParams ChannelParams::bench_10cm() {
    // 10 kOhm + 22 pF RC filter (fc ~723 kHz) passes entire 0..113.28 kHz DMT band flat.
    ChannelParams p;
    p.attenuation = 0.92f;
    p.rc_cutoff_hz = 723000.0f;
    p.dc_offset_v = 1.65f;
    p.mains_hum_vpp = 0.005f;
    p.noise_vrms = 0.006f;
    p.impulse_prob = 0.0f;
    p.echo_gain = 0.0f;
    p.clock_drift_ppm = 20.0f;
    return p;
}

ChannelParams ChannelParams::copper_200m() {
    // Frequency-selective 200 m copper pair: lower tones get 16-QAM/QPSK, upper tones roll off.
    ChannelParams p;
    p.attenuation = 0.60f;
    p.rc_cutoff_hz = 12000.0f;
    p.dc_offset_v = 1.45f;
    p.mains_hum_vpp = 0.10f;
    p.noise_vrms = 0.025f;
    p.impulse_prob = 0.0003f;
    p.impulse_amp_v = 0.30f;
    p.echo_gain = 0.12f;
    p.echo_delay_samples = 6;
    p.clock_drift_ppm = 45.0f;
    return p;
}

ChannelParams ChannelParams::fence_500m_earth() {
    // Heavy attenuation, RC rolloff, earth-ground offset & multipath reflection.
    ChannelParams p;
    p.attenuation = 0.35f;
    p.rc_cutoff_hz = 14000.0f;
    p.dc_offset_v = 1.15f;
    p.mains_hum_vpp = 0.25f;
    p.noise_vrms = 0.032f;
    p.impulse_prob = 0.0008f;
    p.impulse_amp_v = 0.45f;
    p.echo_gain = 0.18f;
    p.echo_delay_samples = 8;
    p.clock_drift_ppm = -50.0f;
    return p;
}

ChannelParams ChannelParams::survival_extreme() {
    // Severe low-SNR wire: adaptive bit-loading drops high tones and falls back to BPSK on low tones.
    ChannelParams p;
    p.attenuation = 0.28f;
    p.rc_cutoff_hz = 11000.0f;
    p.dc_offset_v = 1.05f;
    p.mains_hum_vpp = 0.35f;
    p.noise_vrms = 0.030f;
    p.impulse_prob = 0.001f;
    p.impulse_amp_v = 0.50f;
    p.echo_gain = 0.12f;
    p.echo_delay_samples = 9;
    p.clock_drift_ppm = 35.0f;
    return p;
}

ChannelParams ChannelParams::harsh_high_rc_long_line() {
    // High-impedance / capacitive line (skin, barbed wire, abandoned phone line):
    // 10 kHz RC cutoff (tau = 15.9 us), heavy attenuation, 400 mVpp hum, multipath echo, low SNR.
    ChannelParams p;
    p.attenuation = 0.25f;
    p.rc_cutoff_hz = 10000.0f;
    p.dc_offset_v = 1.00f;
    p.mains_hum_vpp = 0.40f;
    p.noise_vrms = 0.025f;
    p.impulse_prob = 0.001f;
    p.impulse_amp_v = 0.45f;
    p.echo_gain = 0.20f;
    p.echo_delay_samples = 8;
    p.clock_drift_ppm = -45.0f;
    return p;
}

ChannelParams ChannelParams::css_extreme() {
    // Extreme degraded copper / barbed-wire / wet-earth link where DMT completely fails
    // (negative in-band SNR, 5 kHz RC cutoff, 0.09x attenuation, heavy AWGN + hum + impulses + echo).
    ChannelParams p;
    p.attenuation = 0.09f;
    p.rc_cutoff_hz = 5000.0f;
    p.dc_offset_v = 0.90f;
    p.mains_hum_vpp = 0.55f;
    p.noise_vrms = 0.045f;
    p.impulse_prob = 0.002f;
    p.impulse_amp_v = 0.55f;
    p.echo_gain = 0.25f;
    p.echo_delay_samples = 8;
    p.clock_drift_ppm = 55.0f;
    return p;
}

ChannelModel::ChannelModel(const ChannelParams& p, uint32_t seed) : params_(p), rng_(seed) {}

std::vector<uint16_t> ChannelModel::transmit_through_wire(const int16_t* tx_q15, size_t count) {
    // Pad with leading & trailing idle samples so the receiver must find sync cleanly.
    const size_t pad_pre = 24;
    const size_t pad_post = 24;
    const size_t total_in = pad_pre + count + pad_post;

    std::vector<float> analog(total_in, 0.0f);
    for (size_t i = 0; i < count; ++i) {
        // Q15 [-32768..+32767] mapped to [-1.65V .. +1.65V].
        analog[pad_pre + i] = (static_cast<float>(tx_q15[i]) / 32768.0f) * (kVdd * 0.5f);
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

    // 2. Add unterminated wire multipath reflection echo.
    if (params_.echo_gain > 0.0f && params_.echo_delay_samples > 0) {
        std::vector<float> echoed = filtered;
        for (size_t i = params_.echo_delay_samples; i < total_in; ++i) {
            echoed[i] += params_.echo_gain * filtered[i - params_.echo_delay_samples];
        }
        filtered.swap(echoed);
    }

    // 3. Resample with clock drift (+/- ppm) + add DC offset, mains hum, AWGN, and impulse spikes.
    const double ratio = 1.0 + static_cast<double>(params_.clock_drift_ppm) * 1e-6;
    const size_t out_len = static_cast<size_t>(std::floor(static_cast<double>(total_in - 1) / ratio));

    std::normal_distribution<float> awgn(0.0f, params_.noise_vrms);
    std::uniform_real_distribution<float> uni(0.0f, 1.0f);

    std::vector<uint16_t> adc_out(out_len);
    const double dhum = 2.0 * kPi * static_cast<double>(params_.mains_freq_hz) / static_cast<double>(kSampleRateHz);

    for (size_t i = 0; i < out_len; ++i) {
        double src = static_cast<double>(i) * ratio;
        int64_t i0 = static_cast<int64_t>(src);
        float frac = static_cast<float>(src - static_cast<double>(i0));
        // 48 taps keep the Hann transition band above tone 29 (0.453 Fs).
        // Shorter filters attenuate that tone as the fractional delay approaches 0.5.
        float sig = 0.0f;
        if (frac < 1e-6f) {
            sig = filtered[static_cast<size_t>(i0)];
        } else {
            float wsum = 0.0f;
            for (int k = -23; k <= 24; ++k) {
                int64_t idx = i0 + k;
                if (idx < 0) idx = 0;
                if (idx >= static_cast<int64_t>(total_in)) idx = static_cast<int64_t>(total_in) - 1;
                float x = static_cast<float>(k) - frac;
                float s = (std::fabs(x) < 1e-6f) ? 1.0f : std::sin(kPi * x) / (kPi * x);
                float win = 0.5f * (1.0f + std::cos(kPi * x / 24.0f));
                float w = s * win;
                sig += filtered[static_cast<size_t>(idx)] * w;
                wsum += w;
            }
            if (wsum > 1e-6f) sig /= wsum;
        }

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

std::vector<uint8_t> ChannelModel::transmit_digital_through_wire(const uint8_t* wire_bytes, size_t count) {
    if (!wire_bytes || count == 0) return {};

    constexpr int kOsr = 8;
    const float fs = static_cast<float>(PhyDigital::kBaudRate * kOsr); // 25.0 MHz
    const float dt = 1.0f / fs;
    // Direct GPIO26/27 drive bypasses the 10 kOhm DAC resistors on clean bench links (~150 Ohm * 88 pF -> ~12 MHz).
    const float eff_fc = (params_.rc_cutoff_hz >= 500000.0f) ? 12000000.0f : params_.rc_cutoff_hz;
    const float rc = 1.0f / (2.0f * kPi * std::max(eff_fc, 300.0f));
    const float alpha = dt / (rc + dt);

    // Build 8x-oversampled ideal waveform (centered around 0V: -1.65V for 0, +1.65V for 1).
    std::vector<float> analog;
    analog.reserve((count + 4) * 10 * kOsr);
    auto push_bit = [&](int bit) {
        const float v = bit ? (kVdd * 0.5f) : (-kVdd * 0.5f);
        for (int s = 0; s < kOsr; ++s) analog.push_back(v);
    };
    // 2 idle high bit-times lead-in
    for (int i = 0; i < 20; ++i) push_bit(1);
    for (size_t i = 0; i < count; ++i) {
        uint8_t b = wire_bytes[i];
        push_bit(0); // start bit
        for (int bit = 0; bit < 8; ++bit) {
            push_bit((b >> bit) & 1);
        }
        push_bit(1); // stop bit
    }
    // 10 idle high bit-times tail
    for (int i = 0; i < 10; ++i) push_bit(1);

    // 1. 1-pole RC low-pass filter + attenuation
    std::vector<float> filtered(analog.size(), 0.0f);
    float y = kVdd * 0.5f;
    for (size_t i = 0; i < analog.size(); ++i) {
        y += alpha * (analog[i] - y);
        filtered[i] = y * params_.attenuation;
    }

    // 2. Echo reflection
    if (params_.echo_gain > 0.0f && params_.echo_delay_samples > 0) {
        std::vector<float> echoed = filtered;
        for (size_t i = params_.echo_delay_samples; i < filtered.size(); ++i) {
            echoed[i] += params_.echo_gain * filtered[i - params_.echo_delay_samples];
        }
        filtered.swap(echoed);
    }

    // 3. Add DC offset, hum, AWGN, impulse noise, and slice with CMOS Schmitt thresholds (2.0V / 0.8V)
    std::normal_distribution<float> awgn(0.0f, params_.noise_vrms);
    std::uniform_real_distribution<float> uni(0.0f, 1.0f);
    const double dhum = 2.0 * kPi * static_cast<double>(params_.mains_freq_hz) / static_cast<double>(fs);

    std::vector<uint8_t> logic(filtered.size(), 1);
    uint8_t cur_state = 1;
    for (size_t i = 0; i < filtered.size(); ++i) {
        float hum = (params_.mains_hum_vpp * 0.5f) * static_cast<float>(std::sin(hum_phase_));
        hum_phase_ += dhum;
        if (hum_phase_ >= 2.0 * kPi) hum_phase_ -= 2.0 * kPi;

        float noise = awgn(rng_);
        if (params_.impulse_prob > 0.0f && uni(rng_) < params_.impulse_prob) {
            noise += (uni(rng_) < 0.5f ? 1.0f : -1.0f) * params_.impulse_amp_v;
        }
        float volts = std::clamp(params_.dc_offset_v + filtered[i] + hum + noise, 0.0f, kVdd);
        if (cur_state == 0 && volts >= 2.0f) cur_state = 1;
        else if (cur_state == 1 && volts <= 0.8f) cur_state = 0;
        logic[i] = cur_state;
    }

    // 4. Bit-accurate 8x-oversampled UART RX matching digital_rx.pio:
    //    wait for falling start (0), sample 8 data bits spaced by 8 ticks starting at +12 ticks,
    //    check stop bit == 1 at +76 ticks.
    std::vector<uint8_t> out;
    size_t i = 0;
    while (i < logic.size()) {
        if (logic[i] != 0) {
            ++i;
            continue;
        }
        size_t pos = i + 12; // mid-point of data bit 0
        uint8_t val = 0;
        if (pos + 7 * kOsr + kOsr >= logic.size()) break;
        for (int bit = 0; bit < 8; ++bit) {
            val |= static_cast<uint8_t>(logic[pos + bit * kOsr] << bit);
        }
        size_t stop_pos = pos + 8 * kOsr;
        if (logic[stop_pos] == 1) {
            out.push_back(val);
            i = stop_pos + 1;
        } else {
            // Framing error: wait for line idle high before resyncing
            i = stop_pos;
            while (i < logic.size() && logic[i] == 0) ++i;
        }
    }
    return out;
}

} // namespace spldsl::sim

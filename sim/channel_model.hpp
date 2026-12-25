#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace spldsl::sim {

struct ChannelParams {
    float attenuation = 0.9f;         // Signal voltage scale [0.02 .. 1.0] (1.0 = full 3.3Vpp)
    float rc_cutoff_hz = 28000.0f;    // Effective channel low-pass cutoff frequency (Hz)
    float dc_offset_v = 1.65f;        // Receiver DC midpoint (earth-ground offset shifts this!)
    float mains_hum_vpp = 0.02f;      // 50/60 Hz mains hum amplitude (Vpp)
    float mains_freq_hz = 50.0f;      // 50 or 60 Hz
    float noise_vrms = 0.01f;         // AWGN noise RMS (Volts)
    float impulse_prob = 0.0f;        // Probability per sample of an impulse spike (0..0.02)
    float impulse_amp_v = 0.6f;       // Impulse spike amplitude (Volts)
    float echo_gain = 0.0f;           // Unterminated wire reflection gain (0..0.35)
    size_t echo_delay_samples = 6;    // Reflection delay in samples
    float clock_drift_ppm = 0.0f;     // Sample clock mismatch between TX and RX (+/- ppm)

    static ChannelParams bench_10cm();
    static ChannelParams copper_200m();
    static ChannelParams fence_500m_earth();
    static ChannelParams survival_extreme();
    static ChannelParams harsh_high_rc_long_line();
    static ChannelParams css_extreme();
};

class ChannelModel {
public:
    explicit ChannelModel(const ChannelParams& p = ChannelParams::bench_10cm(), uint32_t seed = 42);

    void set_params(const ChannelParams& p) { params_ = p; }
    const ChannelParams& params() const { return params_; }

    // Pass Q15 analog baseband TX samples ([-32768..+32767] @ 62.5 kHz) through the physical wire model
    // and return 12-bit ADC samples (0..4095 representing 0..3.3V).
    std::vector<uint16_t> transmit_through_wire(const int16_t* tx_q15, size_t count);

    // Pass 8N1 UART-framed digital bytes @ 3.125 Mbps (8x oversampled) through the physical wire model
    // and decode with CMOS Schmitt thresholds (2.0V / 0.8V) matching PIO digital_rx.
    std::vector<uint8_t> transmit_digital_through_wire(const uint8_t* wire_bytes, size_t count);

private:
    ChannelParams params_;
    std::mt19937 rng_;
    double hum_phase_ = 0.0;
};

} // namespace spldsl::sim

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/config.hpp"
#include "spldsl/hal.hpp"
#include "spldsl/phy_dmt.hpp"

namespace spldsl {

struct CssRxResult {
    bool valid = false;
    uint8_t fail_stage = 0; // 0=ok, 1=short, 2=no_sync, 3=hdr_crc, 4=hdr_len, 5=trunc, 6=payload_crc
    std::vector<uint8_t> payload;
    float snr_db = 0.0f;            // Estimated in-band channel SNR (before +15 dB chirp spreading gain)
    float attenuation_db = 0.0f;    // Estimated path loss relative to nominal TX chirp
    float preamble_noise_mv = 0.0f; // In-band RMS from repeated preamble up-chirp differences
    uint32_t fec_corrected = 0;
};

// Zero-allocation RX result view whose `payload` points into PhyWorkspace::rx.decoded.
struct CssRxView {
    bool valid = false;
    uint8_t fail_stage = 0;
    const uint8_t* payload = nullptr;
    size_t payload_len = 0;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f;
    float preamble_noise_mv = 0.0f;
    uint32_t fec_corrected = 0;
};

// Fixed-Point M-ary Orthogonal Chirp Spread Spectrum (CSS) PHY for extreme copper-line conditions
// where DMT/OFDM fails (negative SNR, severe low-pass RC rolloff, heavy mains hum & impulse noise).
//
// Parameters (@ 250 kHz baseband):
// - SF = 4 (M = 16 cyclic-shifted orthogonal linear chirps, 4 coded bits/symbol)
// - Decimation D = 8 -> B = 31.25 kHz low-band sweep (3.91 kHz .. 35.16 kHz, centered at 19.53 kHz = 5/64 * Fs)
// - Symbol length = 128 samples (512 us, 1953.125 sym/s, raw 7,812 bps; ~3,906 bps @ Rate-1/2 FEC)
// - Constant-envelope TX (+8 dB power advantage over OFDM) + 12 dB dechirp FFT gain + 9-tap LPF + K=5 soft Viterbi
// - Preamble: [UpChirp, UpChirp, DownChirp] (384 samples) for phase-invariant sync & DMT cross-rejection
class PhyCss {
public:
    static constexpr size_t kSf = 4;
    static constexpr size_t kNumChips = 1u << kSf;          // 16 orthogonal cyclic shifts
    static constexpr size_t kDecim = 8;                     // 250 kHz / 8 = 31.25 kHz low-band chirp bandwidth
    static constexpr size_t kSymSamples = kNumChips * kDecim; // 128 samples = 512 us
    static constexpr size_t kPreambleSyms = 3;              // Up, Up, Down
    static constexpr size_t kHeaderSyms = 6;                // 2 header syms (4b len-1 + 4b CRC-4) repeated 3x (+4.8 dB)
    static constexpr size_t kPreambleSamples = kPreambleSyms * kSymSamples; // 384 samples
    static constexpr size_t kHeaderSamples = kHeaderSyms * kSymSamples;     // 768 samples
    static constexpr size_t kMinBurstSamples = kPreambleSamples + kHeaderSamples + kSymSamples;
    static constexpr size_t kMaxPayloadBytes = 14;          // Fits in kMaxBurstSamples - 400 (9600 samples)
    static constexpr uint32_t kRawBitrateBps = (kSf * kSampleRateHz) / kSymSamples; // 7812 bps

    // Estimate burst length in baseband samples for a given payload length.
    static size_t estimate_burst_samples(size_t payload_bytes);

    // Modulate payload bytes into Q15 baseband samples [-32768..+32767] at 250 kHz.
    static std::vector<int16_t> modulate(const uint8_t* payload, size_t len);

    // Stream-modulate payload bytes directly through `hal.transmit_analog_stream()`, zero heap allocs.
    static size_t modulate_and_transmit(const uint8_t* payload, size_t len,
                                        ILineHal& hal, PhyWorkspace& ws);
    static size_t modulate_and_transmit(const uint8_t* payload, size_t len, ILineHal& hal);

    // Demodulate DC-blocked float samples (normalized ~[-1..+1]) captured at 250 kHz.
    static CssRxResult demodulate(const float* samples, size_t count,
                                  size_t max_sync_offset = SIZE_MAX);

    // Fixed-point Q12 entry point (2048 = 1.0 full-scale, [-4095..+4095]) — zero heap allocs.
    static CssRxView demodulate_q12(const int16_t* samples_q12, size_t count,
                                    PhyWorkspace& ws,
                                    size_t max_sync_offset = SIZE_MAX);
    static CssRxResult demodulate_q12(const int16_t* samples_q12, size_t count,
                                      size_t max_sync_offset = SIZE_MAX);
};

} // namespace spldsl

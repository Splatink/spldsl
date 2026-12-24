#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/phy_manchester.hpp"

namespace spldsl {

// Tier 2 (Rough Wire / Fence): Square-Wave 4-FSK
// Pure 0/1 digital square-wave TX at 4 orthogonal audio-band frequencies (2, 3, 4, 5 kHz),
// avoiding DC earth-ground offset and 50/60 Hz mains hum completely.
// Non-coherent Goertzel soft-decision demodulator on ADC RX.
class PhyFsk4 {
public:
    static constexpr size_t kSamplesPerSymbol = 16; // 2000 symbols/sec * 2 bits/sym = 4000 raw bps
    static constexpr float kToneFreqs[4] = {2000.0f, 3000.0f, 4000.0f, 5000.0f};

    static std::vector<uint8_t> modulate(const uint8_t* payload, size_t len);
    static PhyRxResult demodulate(const float* samples, size_t count, size_t max_sync_offset = SIZE_MAX);
};

} // namespace spldsl

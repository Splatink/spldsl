#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/phy_manchester.hpp"

namespace spldsl {

// Tier 1 (Fence Survival Mode): Direct-Sequence Spread Spectrum (DSSS)
// Spreads each coded bit with a 15-chip m-sequence (BPSK square-wave TX) at 2 samples/chip
// (30 samples/bit -> 1066 raw bps, +11.8 dB processing gain, survives < 0 dB SNR).
class PhyDsss {
public:
    static constexpr size_t kChipsPerBit = 15;
    static constexpr size_t kSamplesPerChip = 1;
    static constexpr size_t kSamplesPerBit = kChipsPerBit * kSamplesPerChip; // 15 samples/bit (2133 bps raw, fits 4096-sample DMA!)

    static std::vector<uint8_t> modulate(const uint8_t* payload, size_t len);
    static PhyRxResult demodulate(const float* samples, size_t count, size_t max_sync_offset = SIZE_MAX);
};

} // namespace spldsl

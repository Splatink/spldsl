#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/config.hpp"

namespace spldsl {

struct PhyRxResult {
    bool valid = false;
    PhyTier tier = PhyTier::Tier3_Manchester;
    std::vector<uint8_t> payload;
    float snr_db = 0.0f;
    float clock_drift_ppm = 0.0f;
    uint32_t fec_corrected = 0;
    int8_t eye_or_diag[kEyeSamples] = {};
};

// Tier 3 (Fast): Differential Manchester (Biphase-Mark)
// 100% digital 0/1 rail-to-rail TX, ADC soft-decision + early-late clock recovery RX.
// Uses 2 samples per half-bit (4 samples per bit -> 8000 raw bps, ~4000 bps net after 1/2 FEC,
// or 1 sample per half-bit = 16000 raw bps when `fast_mode` is enabled).
class PhyManchester {
public:
    static constexpr size_t kSamplesPerHalfBit = 2; // 4 samples/bit -> 8 kbps raw (very robust to RC smearing)
    static constexpr size_t kSamplesPerBit = kSamplesPerHalfBit * 2;

    // Modulate payload bytes (adds length + CRC16 + FEC + sync preamble) into 0/1 samples at 32 kHz.
    static std::vector<uint8_t> modulate(const uint8_t* payload, size_t len);

    // Demodulate DC-blocked float samples (centered around 0) captured at 32 kHz.
    static PhyRxResult demodulate(const float* samples, size_t count, size_t max_sync_offset = SIZE_MAX);
};

} // namespace spldsl

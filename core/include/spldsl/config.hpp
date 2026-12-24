#pragma once

#include <cstddef>
#include <cstdint>

namespace spldsl {

// Baseband sample rate for both PIO digital TX and ADC DMA RX.
constexpr uint32_t kSampleRateHz = 32000;

// Maximum payload size per TDD burst (bytes, before FEC).
constexpr size_t kMaxFrameBytes = 34;
constexpr size_t kMaxTextPayload = 64;
constexpr size_t kMaxVoicePayload = 24;

// Maximum digital TX / ADC RX burst buffer size in samples.
// 4608 samples @ 32 kHz = 144 ms max burst (covers Tier 1 DSSS survival frames with margin).
constexpr size_t kMaxBurstSamples = 4608;

// Telemetry visualization buffer sizes.
constexpr size_t kScopeSamples = 64;
constexpr size_t kEyeSamples = 64;
constexpr size_t kSpectrumBins = 32;

// Manually selected PHY modulation tier (no auto-negotiation).
enum class PhyTier : uint8_t {
    Tier1_Dsss = 1,       // DSSS spread-spectrum survival (~533 bps raw, < 0 dB SNR)
    Tier2_Fsk4 = 2,       // Square-wave 4-FSK + Goertzel soft-decision (~4000 bps raw)
    Tier3_Manchester = 3, // Differential Manchester fast mode (~8000 bps raw, self-clocking)
};

enum class LinkState : uint8_t {
    Idle = 0,
    Dialing = 1,   // Phase 1: Handshake (DIAL / DIAL_ACK) locking session ID & TDD phase
    Training = 2,  // Phase 2: 4x clean training round-trips verifying SNR & timing
    Showtime = 3,  // Phase 3: Locked synchronous TDD carrying voice + ARQ text
};

enum class NodeRole : uint8_t {
    Auto = 0,
    Master = 1,
    Slave = 2,
};

enum class LogicalChannel : uint8_t {
    Control = 0,
    Voice = 1,
    Text = 2,
    TextAck = 3,
};

struct ModemConfig {
    NodeRole role = NodeRole::Master;
    PhyTier active_tier = PhyTier::Tier3_Manchester;
    uint32_t tdd_slot_us = 100000;       // 100 ms default TDD cadence
    uint32_t stats_interval_us = 250000; // 4 Hz BLE telemetry updates
};

// Nominal raw bitrates per tier at Fs = 32000 Hz.
inline uint32_t tier_raw_bitrate(PhyTier tier) {
    switch (tier) {
        case PhyTier::Tier3_Manchester: return 8000;
        case PhyTier::Tier2_Fsk4:       return 4000;
        case PhyTier::Tier1_Dsss:       return 2133;
    }
    return 2133;
}

} // namespace spldsl

#pragma once

#include <cstddef>
#include <cstdint>

#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
#include "pico.h"
#define SPLDSL_RAM_FUNC(fn) __no_inline_not_in_flash_func(fn)
#define SPLDSL_RAM_DATA(name) __not_in_flash(name)
#else
#define SPLDSL_RAM_FUNC(fn) fn
#define SPLDSL_RAM_DATA(name)
#endif

#if defined(__ARM_FEATURE_SAT) && __ARM_FEATURE_SAT
#define SPLDSL_HAS_ARM_SAT 1
#else
#define SPLDSL_HAS_ARM_SAT 0
#endif

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#define SPLDSL_HAS_ARM_DSP 1
#else
#define SPLDSL_HAS_ARM_DSP 0
#endif

namespace spldsl {

// Baseband sample rate for both PIO1 Sigma-Delta DAC TX and ADC DMA RX.
// 48 MHz / 192 = 250,000 Hz exact (0 ppm ADC error); PIO1 DAC @ 32 MHz (128 MHz / 4 exact, 1 MHz 4x noise shaping).
constexpr uint32_t kSampleRateHz = 250000;

// DMT / OFDM parameters (real baseband DMT via 64-point conjugate-symmetric Q15 FFT/IFFT).
constexpr size_t kDmtN = 64;
constexpr size_t kDmtCp = 12;                 // 48 us CP @ 250 kHz (covers >3*tau of 10 kHz RC & multi-km echoes)
constexpr size_t kDmtSymLen = kDmtN + kDmtCp; // 76 samples = 304 us (3289.47 sym/s)
constexpr size_t kDmtNumTones = kDmtN / 2;    // 32 frequency bins (0 .. 125.0 kHz, 3906.25 Hz spacing)
constexpr size_t kDmtFirstTone = 2;           // 7.81 kHz (above DC blocker & 50/60 Hz mains hum)
constexpr size_t kDmtLastTone = 29;           // 113.28 kHz (cleanly inside 125.0 kHz Nyquist)
constexpr size_t kDmtPilotToneA = 8;          // 31.25 kHz known BPSK pilot tone for residual CPE tracking
constexpr size_t kDmtPilotToneB = 24;         // 93.75 kHz known BPSK pilot tone for residual CPE tracking
constexpr size_t kDmtDataTones = (kDmtLastTone - kDmtFirstTone + 1) - 2; // 26 data tones

// Maximum payload size per TDD burst (bytes, before CRC-16 + FEC).
// 1024 bytes fits 7B MAC header + 3B speedtest header + 1014B bulk payload, or coalesced Opus frames + ARQ text.
constexpr size_t kMaxFrameBytes = 1024;
constexpr size_t kMaxTextPayload = 64;
// 252 bytes fits two coalesced 20 ms 48 kbps Opus frames (2 * 121 = 242 B)
// while keeping the MAC frame <= 256 B (Rate-1/2 FEC).
constexpr size_t kMaxVoicePayload = 252;

// Maximum TX / ADC RX burst buffer size in samples.
// 10240 samples @ 250 kHz = 40.96 ms (covers 512B QPSK / 1024B 16-QAM & 64-QAM bursts & fits in RP2350 SRAM).
constexpr size_t kMaxBurstSamples = 10240;

// Telemetry visualization buffer sizes (total BLE stats packet = 214 bytes, single MTU notify).
constexpr size_t kScopeSamples = 64;
constexpr size_t kSpectrumBins = kDmtNumTones; // 32 bins

enum class LinkState : uint8_t {
    Idle = 0,      // Offline (wire unplugged or no peer response)
    Dialing = 1,   // Phase 1: Handshake (DIAL / DIAL_ACK) locking session ID & TDD phase
    Training = 2,  // Phase 2: Channel sounding, per-tone SNR measurement & bit-loading negotiation
    Showtime = 3,  // Phase 3: Locked synchronous TDD-DMT carrying voice + ARQ text
};

enum class NodeRole : uint8_t {
    Auto = 0,
    Master = 1,
    Slave = 2,
};

enum class PhyMode : uint8_t {
    Dmt = 0,     // Default: TDD-DMT / OFDM PHY
    Css = 1,     // Chirp Spread Spectrum (extreme-condition PHY)
};

enum class OperatingMode : uint8_t {
    Glite  = 0,  // ITU-T G.994.1 + G.992.2 (G.lite Annex A) full-duplex DMT
    Spldsl = 1,  // SPLDSL custom TDD-DMT / OFDM (250 kHz, 26 tones)
    Css    = 2,  // SPLDSL Chirp Spread Spectrum (SF4)
    Auto   = 3,  // Slave-only: auto-detect between G.lite and SPLDSL/CSS
};

inline const char* operating_mode_cli_name(OperatingMode m) {
    switch (m) {
        case OperatingMode::Glite:  return "glite";
        case OperatingMode::Spldsl: return "spldsl";
        case OperatingMode::Css:    return "css";
        case OperatingMode::Auto:   return "auto";
        default:                    return "glite";
    }
}

inline const char* operating_mode_display_name(OperatingMode m) {
    switch (m) {
        case OperatingMode::Glite:  return "ITU-T G.992.2 (G.lite)";
        case OperatingMode::Spldsl: return "SPLDSL TDD-DMT";
        case OperatingMode::Css:    return "SPLDSL CSS (SF4)";
        case OperatingMode::Auto:   return "Auto";
        default:                    return "ITU-T G.992.2 (G.lite)";
    }
}

inline const char* phy_mode_cli_name(PhyMode m) {
    switch (m) {
        case PhyMode::Dmt:     return "dmt";
        case PhyMode::Css:     return "css";
        default:               return "dmt";
    }
}

inline const char* phy_mode_display_name(PhyMode m) {
    switch (m) {
        case PhyMode::Dmt:     return "DMT";
        case PhyMode::Css:     return "CSS (SF4)";
        default:               return "DMT";
    }
}

enum class LogicalChannel : uint8_t {
    Control = 0,
    Voice = 1,
    Text = 2,
    TextAck = 3,
};

enum class VoiceCodec : uint8_t {
    None = 0,
    Opus48 = 1,
    Opus24 = 2,
    Opus12 = 3,
    Opus6 = 4,
    Codec2_2400 = 5,
    Codec2_450 = 6,
};

enum class VoiceCodecPolicy : uint8_t {
    Auto = 0,
    Opus48 = 1,
    Opus24 = 2,
    Opus12 = 3,
    Opus6 = 4,
    Codec2_2400 = 5,
    Codec2_450 = 6,
};

enum class CallState : uint8_t {
    Idle = 0,
    OutgoingRing = 1,
    IncomingRing = 2,
    Active = 3,
};

inline bool is_opus_codec(uint8_t mode) {
    return mode >= static_cast<uint8_t>(VoiceCodec::Opus48) &&
           mode <= static_cast<uint8_t>(VoiceCodec::Opus6);
}

inline const char* voice_codec_name(VoiceCodec c) {
    switch (c) {
        case VoiceCodec::Opus48:      return "opus48";
        case VoiceCodec::Opus24:      return "opus24";
        case VoiceCodec::Opus12:      return "opus12";
        case VoiceCodec::Opus6:       return "opus6";
        case VoiceCodec::Codec2_2400: return "codec2-2400";
        case VoiceCodec::Codec2_450:  return "codec2-450";
        default:                      return "none";
    }
}

inline const char* voice_codec_policy_name(VoiceCodecPolicy p) {
    if (p == VoiceCodecPolicy::Auto) return "auto";
    return voice_codec_name(static_cast<VoiceCodec>(p));
}

inline const char* call_state_name(CallState s) {
    switch (s) {
        case CallState::OutgoingRing: return "Calling";
        case CallState::IncomingRing: return "Ringing";
        case CallState::Active:       return "Active";
        default:                      return "Idle";
    }
}

constexpr uint32_t kDefaultToneMask = 0x3FFFFFFCu; // All tones 2..29 enabled

struct ModemConfig {
    NodeRole role = NodeRole::Master;
    uint32_t tdd_slot_us = 120000;       // Upper bound for training and adaptive Showtime retries
    uint32_t stats_interval_us = 250000; // 4 Hz BLE telemetry updates
    bool admin_up = true;                // Interface admin state (no shutdown / shutdown)
    uint8_t snr_margin_db = 2;           // Baseline target SNR margin (0..12 dB)
    uint8_t max_mod_bits = 6;            // Max constellation order per tone (1, 2, 4, 6)
    bool sra_enabled = true;             // Showtime Seamless Rate Adaptation (bit-swapping)
    uint32_t tone_mask = kDefaultToneMask; // Allowed data tone bitmask (bits 2..29)
    PhyMode phy_mode = PhyMode::Dmt;        // Master-selected TDD PHY mode (DMT or CSS)
    OperatingMode operating_mode = OperatingMode::Glite; // Active line operating mode (glite|spldsl|css|auto)
    VoiceCodecPolicy voice_codec_policy = VoiceCodecPolicy::Auto; // Master-authoritative voice codec
};

// Compute nominal raw DMT bitrate (bps) from a 32-tone bit-loading table.
inline uint32_t dmt_raw_bitrate(const uint8_t bits_per_tone[kDmtNumTones]) {
    uint32_t bits_per_sym = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
        bits_per_sym += bits_per_tone[k];
    }
    return (bits_per_sym * kSampleRateHz) / kDmtSymLen;
}

} // namespace spldsl

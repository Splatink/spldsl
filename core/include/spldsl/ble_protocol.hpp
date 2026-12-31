#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/config.hpp"

namespace spldsl {

// Shared 128-bit BLE GATT UUIDs (used by BTstack and Web Bluetooth).
constexpr const char* kBleServiceUuid     = "7e570001-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharTxUuid      = "7e570002-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharRxUuid      = "7e570003-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharStatsUuid   = "7e570004-5b1d-4d51-a100-000000000001";

// Wire layout of the extended line-configuration packet (BleMsgType::Config, action = 2).
// SerialConsole::action_apply_config() encodes it and the firmware Core 1 handler decodes it.
// Both sides must use these offsets: reading a field at the wrong offset silently applies an
// unrelated value. Fields the transceiver does not model are still transmitted for wire
// compatibility, and the receiver must ignore them rather than guess.
namespace cfgpkt {

constexpr size_t kTotalBytes = 18;

constexpr size_t kRole            = 2;  // NodeRole
constexpr size_t kAdminUp         = 3;  // 0 = administratively down
constexpr size_t kSnrMarginDb     = 4;  // 0..12 dB
constexpr size_t kMaxModBits      = 5;  // bits per tone
constexpr size_t kSraEnabled      = 6;  // SPLDSL TDD-DMT only
constexpr size_t kToneMask        = 7;  // u32 LE, SPLDSL TDD-DMT tone mask
constexpr size_t kTddSlotMs       = 11; // u16 LE, SPLDSL TDD slot ceiling
constexpr size_t kStatsIntervalMs = 13; // u16 LE, telemetry publish interval
constexpr size_t kPhyMode         = 15; // SPLDSL TDD PHY selection (DMT or CSS)
constexpr size_t kVoicePolicy     = 16; // voice codec policy
constexpr size_t kOperatingMode   = 17; // OperatingMode (glite|spldsl|css|auto)

} // namespace cfgpkt

constexpr uint8_t kStatsMagicV2 = 0xA6; // SPLDSL DMT/CSS telemetry format (214B base + 16B ext + 1B phy_mode + 2B voice)
constexpr size_t kStatsPacketBytes = 233;
constexpr size_t kSpeedTestPacketBytes = 21;

enum class BleMsgType : uint8_t {
    Text = 0x01,       // [type][seq_lo][seq_hi][utf8 bytes...]
    TextAck = 0x02,    // [type][seq_lo][seq_hi]
    Voice = 0x03,      // [type][codec_mode][seq][voice bytes...]
    Config = 0x04,     // [type][action: 0=noop, 1=retrain, 2=full][see cfgpkt for action=2]
    Ping = 0x05,       // [type][id]
    SpeedTest = 0x06,  // TX: [0x06][action: 0=stop, 1=start] | RX: [0x06][state][elapsed_ms:u16][tx_bytes:u32][tx_bps:u32][rx_bytes:u32][rx_bps:u32][phase:u8]
    TextFail = 0x07,   // [type][seq_lo][seq_hi] — ARQ gave up: message not acknowledged
};

enum class SpeedTestState : uint8_t {
    Idle = 0,
    Running = 1,
    Complete = 2,
    Stopped = 3,
    LinkLost = 4,
    NoAcks = 5,
};

struct StatsSnapshot {
    LinkState link_state = LinkState::Idle;
    PhyMode phy_mode = PhyMode::Dmt; // Active PHY (DMT or CSS fallback)
    uint8_t active_tones = 0;       // Number of active loaded data tones (0..26)
    uint8_t max_mod_bits = 0;       // Max constellation order loaded (0, 1=BPSK, 2=QPSK, 4=16-QAM)
    uint32_t tx_bitrate_bps = 0;
    uint32_t rx_bitrate_bps = 0;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f; // Estimated DMT path loss, including DAC and receiver
    float preamble_noise_mv = 0.0f; // In-band RMS from repeated preamble differences
    float signal_vpp_mv = 0.0f;
    float dc_offset_mv = 1650.0f;
    float noise_floor_db = -60.0f;
    float rc_rise_time_us = 0.0f;
    float clock_drift_ppm = 0.0f;
    uint32_t fec_corrected_total = 0;
    uint32_t crc_errors_total = 0;
    uint32_t tx_frames_total = 0;
    uint32_t rx_frames_total = 0;
    uint16_t rtt_ms = 0;
    uint32_t tx_duration_us = 0;
    uint32_t demod_us = 0;
    int8_t scope[kScopeSamples] = {};
    uint8_t snr_per_tone[kDmtNumTones] = {};   // Per-tone SNR in 0.25 dB units (0..255 -> 0..63.75 dB)
    uint8_t bits_per_tone[kDmtNumTones] = {};  // Per-tone bit-loading (0, 1, 2, 4)
    uint8_t spectrum[kSpectrumBins] = {};
    VoiceCodec active_voice_codec = VoiceCodec::None;
    VoiceCodecPolicy voice_codec_policy = VoiceCodecPolicy::Auto;
};

// Serialize/deserialize StatsSnapshot into little-endian serial telemetry.
size_t serialize_stats(const StatsSnapshot& s, uint8_t* out, size_t max_len);
std::vector<uint8_t> serialize_stats(const StatsSnapshot& s);
bool deserialize_stats(const uint8_t* data, size_t len, StatsSnapshot& out);

// Build BLE TX/RX packets (zero-allocation buffer overloads + convenience std::vector wrappers).
size_t make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len, uint8_t* out, size_t max_len);
size_t make_ble_text_ack_packet(uint16_t seq, uint8_t* out, size_t max_len);
size_t make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len,
                             uint8_t* out, size_t max_len);
size_t make_ble_speedtest_packet(SpeedTestState state, uint16_t elapsed_ms,
                                 uint32_t bytes_acked, uint32_t bps,
                                 uint32_t rx_bytes, uint32_t rx_bps,
                                 uint8_t phase, uint8_t* out, size_t max_len);

std::vector<uint8_t> make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len);
std::vector<uint8_t> make_ble_text_ack_packet(uint16_t seq);
std::vector<uint8_t> make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len);
std::vector<uint8_t> make_ble_speedtest_packet(SpeedTestState state, uint16_t elapsed_ms,
                                               uint32_t bytes_acked, uint32_t bps,
                                               uint32_t rx_bytes = 0, uint32_t rx_bps = 0,
                                               uint8_t phase = 0);

} // namespace spldsl

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/config.hpp"

namespace spldsl {

// Shared 128-bit BLE GATT UUIDs (used by NimBLE, BTstack, and Web Bluetooth).
constexpr const char* kBleServiceUuid     = "7e570001-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharTxUuid      = "7e570002-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharRxUuid      = "7e570003-5b1d-4d51-a100-000000000001";
constexpr const char* kBleCharStatsUuid   = "7e570004-5b1d-4d51-a100-000000000001";

enum class BleMsgType : uint8_t {
    Text = 0x01,       // [type][seq_lo][seq_hi][utf8 bytes...]
    TextAck = 0x02,    // [type][seq_lo][seq_hi]
    Voice = 0x03,      // [type][codec_mode][seq][voice bytes...]
    Config = 0x04,     // [type][active_tier][role]
    Ping = 0x05,       // [type][id]
};

struct StatsSnapshot {
    LinkState link_state = LinkState::Dialing;
    PhyTier active_tier = PhyTier::Tier3_Manchester;
    uint32_t tx_bitrate_bps = 0;
    uint32_t rx_bitrate_bps = 0;
    float snr_db = 0.0f;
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
    int8_t scope[kScopeSamples] = {};
    int8_t eye_or_diag[kEyeSamples] = {};
    uint8_t spectrum[kSpectrumBins] = {};
};

// Serialize/deserialize StatsSnapshot into a compact little-endian BLE notification (~196 bytes).
std::vector<uint8_t> serialize_stats(const StatsSnapshot& s);
bool deserialize_stats(const uint8_t* data, size_t len, StatsSnapshot& out);

// Build/parse BLE TX/RX packets.
std::vector<uint8_t> make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len);
std::vector<uint8_t> make_ble_text_ack_packet(uint16_t seq);
std::vector<uint8_t> make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len);

} // namespace spldsl

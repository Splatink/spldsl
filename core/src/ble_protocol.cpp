#include "spldsl/ble_protocol.hpp"

#include <cstring>

namespace spldsl {

namespace {

void push_u16(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void push_u32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
}

void push_f32(std::vector<uint8_t>& out, float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    push_u32(out, bits);
}

uint16_t read_u16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

float read_f32(const uint8_t* p) {
    uint32_t bits = read_u32(p);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

} // namespace

std::vector<uint8_t> serialize_stats(const StatsSnapshot& s) {
    // Fixed header (54 bytes) + 64 scope + 32 snr_per_tone + 32 bits_per_tone + 32 spectrum = 214 bytes.
    std::vector<uint8_t> out;
    out.reserve(230);

    out.push_back(kStatsMagicV2);
    out.push_back(static_cast<uint8_t>(s.link_state));
    out.push_back(s.active_tones);
    out.push_back(s.max_mod_bits);
    push_u32(out, s.tx_bitrate_bps);
    push_u32(out, s.rx_bitrate_bps);
    push_f32(out, s.snr_db);
    push_f32(out, s.signal_vpp_mv);
    push_f32(out, s.dc_offset_mv);
    push_f32(out, s.noise_floor_db);
    push_f32(out, s.rc_rise_time_us);
    push_f32(out, s.clock_drift_ppm);
    push_u32(out, s.fec_corrected_total);
    push_u32(out, s.crc_errors_total);
    push_u32(out, s.tx_frames_total);
    push_u32(out, s.rx_frames_total);
    push_u16(out, s.rtt_ms);

    for (size_t i = 0; i < kScopeSamples; ++i) {
        out.push_back(static_cast<uint8_t>(s.scope[i]));
    }
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        out.push_back(s.snr_per_tone[i]);
    }
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        out.push_back(s.bits_per_tone[i]);
    }
    for (size_t i = 0; i < kSpectrumBins; ++i) {
        out.push_back(s.spectrum[i]);
    }
    // Append only, preserving the original v2 offsets.
    push_f32(out, s.attenuation_db);
    push_f32(out, s.preamble_noise_mv);
    push_u32(out, s.tx_duration_us);
    push_u32(out, s.demod_us);
    return out;
}

bool deserialize_stats(const uint8_t* data, size_t len, StatsSnapshot& out) {
    constexpr size_t kExpectedLen = 54 + kScopeSamples + kDmtNumTones + kDmtNumTones + kSpectrumBins;
    if (!data || len < kExpectedLen || data[0] != kStatsMagicV2) return false;

    size_t off = 1;
    out.link_state = static_cast<LinkState>(data[off++]);
    out.active_tones = data[off++];
    out.max_mod_bits = data[off++];
    out.tx_bitrate_bps = read_u32(data + off); off += 4;
    out.rx_bitrate_bps = read_u32(data + off); off += 4;
    out.snr_db = read_f32(data + off); off += 4;
    out.signal_vpp_mv = read_f32(data + off); off += 4;
    out.dc_offset_mv = read_f32(data + off); off += 4;
    out.noise_floor_db = read_f32(data + off); off += 4;
    out.rc_rise_time_us = read_f32(data + off); off += 4;
    out.clock_drift_ppm = read_f32(data + off); off += 4;
    out.fec_corrected_total = read_u32(data + off); off += 4;
    out.crc_errors_total = read_u32(data + off); off += 4;
    out.tx_frames_total = read_u32(data + off); off += 4;
    out.rx_frames_total = read_u32(data + off); off += 4;
    out.rtt_ms = read_u16(data + off); off += 2;

    for (size_t i = 0; i < kScopeSamples; ++i) {
        out.scope[i] = static_cast<int8_t>(data[off++]);
    }
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        out.snr_per_tone[i] = data[off++];
    }
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        out.bits_per_tone[i] = data[off++];
    }
    for (size_t i = 0; i < kSpectrumBins; ++i) {
        out.spectrum[i] = data[off++];
    }
    const bool extended = len >= off + 16;
    out.attenuation_db = extended ? read_f32(data + off) : 0;
    out.preamble_noise_mv = extended ? read_f32(data + off + 4) : 0;
    out.tx_duration_us = extended ? read_u32(data + off + 8) : 0;
    out.demod_us = extended ? read_u32(data + off + 12) : 0;
    return true;
}

std::vector<uint8_t> make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len) {
    if (len > kMaxTextPayload || (!text && len)) return {};
    std::vector<uint8_t> out;
    out.reserve(3 + len);
    out.push_back(static_cast<uint8_t>(BleMsgType::Text));
    push_u16(out, seq);
    if (len) out.insert(out.end(), text, text + len);
    return out;
}

std::vector<uint8_t> make_ble_text_ack_packet(uint16_t seq) {
    std::vector<uint8_t> out;
    out.reserve(3);
    out.push_back(static_cast<uint8_t>(BleMsgType::TextAck));
    push_u16(out, seq);
    return out;
}

std::vector<uint8_t> make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len) {
    if (len > kMaxVoicePayload || (!data && len)) return {};
    std::vector<uint8_t> out;
    out.reserve(3 + len);
    out.push_back(static_cast<uint8_t>(BleMsgType::Voice));
    out.push_back(codec_mode);
    out.push_back(seq);
    if (len) out.insert(out.end(), data, data + len);
    return out;
}

std::vector<uint8_t> make_ble_speedtest_packet(SpeedTestState state, uint16_t elapsed_ms,
                                               uint32_t bytes_acked, uint32_t bps,
                                               uint32_t rx_bytes, uint32_t rx_bps,
                                               uint8_t phase) {
    std::vector<uint8_t> out;
    out.reserve(21);
    out.push_back(static_cast<uint8_t>(BleMsgType::SpeedTest));
    out.push_back(static_cast<uint8_t>(state));
    push_u16(out, elapsed_ms);
    push_u32(out, bytes_acked);
    push_u32(out, bps);
    push_u32(out, rx_bytes);
    push_u32(out, rx_bps);
    out.push_back(phase);
    return out;
}

} // namespace spldsl

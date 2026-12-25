#include "spldsl/ble_protocol.hpp"

#include <cstring>

namespace spldsl {

namespace {

void write_u16(uint8_t* out, size_t& off, uint16_t v) {
    out[off++] = static_cast<uint8_t>(v & 0xFFu);
    out[off++] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

void write_u32(uint8_t* out, size_t& off, uint32_t v) {
    out[off++] = static_cast<uint8_t>(v & 0xFFu);
    out[off++] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    out[off++] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    out[off++] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void write_f32(uint8_t* out, size_t& off, float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u32(out, off, bits);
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

size_t serialize_stats(const StatsSnapshot& s, uint8_t* out, size_t max_len) {
    if (!out || max_len < kStatsPacketBytes) return 0;
    // Fixed header (54 bytes) + 64 scope + 32 snr_per_tone + 32 bits_per_tone + 32 spectrum + 16 ext + 1 phy_mode = 231 bytes.
    size_t off = 0;
    out[off++] = kStatsMagicV2;
    out[off++] = static_cast<uint8_t>(s.link_state);
    out[off++] = s.active_tones;
    out[off++] = s.max_mod_bits;
    write_u32(out, off, s.tx_bitrate_bps);
    write_u32(out, off, s.rx_bitrate_bps);
    write_f32(out, off, s.snr_db);
    write_f32(out, off, s.signal_vpp_mv);
    write_f32(out, off, s.dc_offset_mv);
    write_f32(out, off, s.noise_floor_db);
    write_f32(out, off, s.rc_rise_time_us);
    write_f32(out, off, s.clock_drift_ppm);
    write_u32(out, off, s.fec_corrected_total);
    write_u32(out, off, s.crc_errors_total);
    write_u32(out, off, s.tx_frames_total);
    write_u32(out, off, s.rx_frames_total);
    write_u16(out, off, s.rtt_ms);

    for (size_t i = 0; i < kScopeSamples; ++i) {
        out[off++] = static_cast<uint8_t>(s.scope[i]);
    }
    std::memcpy(out + off, s.snr_per_tone, kDmtNumTones); off += kDmtNumTones;
    std::memcpy(out + off, s.bits_per_tone, kDmtNumTones); off += kDmtNumTones;
    std::memcpy(out + off, s.spectrum, kSpectrumBins); off += kSpectrumBins;
    // Append only, preserving the original v2 offsets.
    write_f32(out, off, s.attenuation_db);
    write_f32(out, off, s.preamble_noise_mv);
    write_u32(out, off, s.tx_duration_us);
    write_u32(out, off, s.demod_us);
    out[off++] = static_cast<uint8_t>(s.phy_mode);
    out[off++] = static_cast<uint8_t>(s.active_voice_codec);
    out[off++] = static_cast<uint8_t>(s.voice_codec_policy);
    return off;
}

std::vector<uint8_t> serialize_stats(const StatsSnapshot& s) {
    std::vector<uint8_t> out(kStatsPacketBytes);
    size_t n = serialize_stats(s, out.data(), out.size());
    out.resize(n);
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
    if (len >= off + 17 && data[off + 16] <= static_cast<uint8_t>(PhyMode::Digital)) {
        out.phy_mode = static_cast<PhyMode>(data[off + 16]);
    } else {
        out.phy_mode = PhyMode::Dmt;
    }
    if (len >= off + 19) {
        uint8_t ac = data[off + 17];
        uint8_t vp = data[off + 18];
        out.active_voice_codec = (ac <= static_cast<uint8_t>(VoiceCodec::Codec2_450))
                                     ? static_cast<VoiceCodec>(ac)
                                     : VoiceCodec::None;
        out.voice_codec_policy = (vp <= static_cast<uint8_t>(VoiceCodecPolicy::Codec2_450))
                                     ? static_cast<VoiceCodecPolicy>(vp)
                                     : VoiceCodecPolicy::Auto;
    } else {
        out.active_voice_codec = VoiceCodec::None;
        out.voice_codec_policy = VoiceCodecPolicy::Auto;
    }
    return true;
}

size_t make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len, uint8_t* out, size_t max_len) {
    if (!out || len > kMaxTextPayload || (!text && len) || max_len < 3 + len) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::Text);
    write_u16(out, off, seq);
    if (len) {
        std::memcpy(out + off, text, len);
        off += len;
    }
    return off;
}

size_t make_ble_text_ack_packet(uint16_t seq, uint8_t* out, size_t max_len) {
    if (!out || max_len < 3) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::TextAck);
    write_u16(out, off, seq);
    return off;
}

size_t make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len,
                             uint8_t* out, size_t max_len) {
    if (!out || len > kMaxVoicePayload || (!data && len) || max_len < 3 + len) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::Voice);
    out[off++] = codec_mode;
    out[off++] = seq;
    if (len) {
        std::memcpy(out + off, data, len);
        off += len;
    }
    return off;
}

size_t make_ble_speedtest_packet(SpeedTestState state, uint16_t elapsed_ms,
                                 uint32_t bytes_acked, uint32_t bps,
                                 uint32_t rx_bytes, uint32_t rx_bps,
                                 uint8_t phase, uint8_t* out, size_t max_len) {
    if (!out || max_len < kSpeedTestPacketBytes) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::SpeedTest);
    out[off++] = static_cast<uint8_t>(state);
    write_u16(out, off, elapsed_ms);
    write_u32(out, off, bytes_acked);
    write_u32(out, off, bps);
    write_u32(out, off, rx_bytes);
    write_u32(out, off, rx_bps);
    out[off++] = phase;
    return off;
}

size_t make_ble_call_state_packet(CallState call_state, VoiceCodec active_codec,
                                  VoiceCodecPolicy codec_policy, uint8_t* out, size_t max_len) {
    if (!out || max_len < kCallStatePacketBytes) return 0;
    out[0] = static_cast<uint8_t>(BleMsgType::CallControl);
    out[1] = static_cast<uint8_t>(call_state);
    out[2] = static_cast<uint8_t>(active_codec);
    out[3] = static_cast<uint8_t>(codec_policy);
    return kCallStatePacketBytes;
}

size_t make_ble_bulk_packet(uint16_t seq, const uint8_t* data, size_t len, uint8_t* out, size_t max_len) {
    if (!out || len > kMaxBulkPayload || (!data && len) || max_len < 3 + len) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::BulkData);
    write_u16(out, off, seq);
    if (len) {
        std::memcpy(out + off, data, len);
        off += len;
    }
    return off;
}

size_t make_ble_bulk_ack_packet(uint16_t seq, uint8_t* out, size_t max_len) {
    if (!out || max_len < 3) return 0;
    size_t off = 0;
    out[off++] = static_cast<uint8_t>(BleMsgType::BulkAck);
    write_u16(out, off, seq);
    return off;
}

std::vector<uint8_t> make_ble_text_packet(uint16_t seq, const uint8_t* text, size_t len) {
    if (len > kMaxTextPayload || (!text && len)) return {};
    std::vector<uint8_t> out(3 + len);
    out.resize(make_ble_text_packet(seq, text, len, out.data(), out.size()));
    return out;
}

std::vector<uint8_t> make_ble_text_ack_packet(uint16_t seq) {
    std::vector<uint8_t> out(3);
    out.resize(make_ble_text_ack_packet(seq, out.data(), out.size()));
    return out;
}

std::vector<uint8_t> make_ble_voice_packet(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len) {
    if (len > kMaxVoicePayload || (!data && len)) return {};
    std::vector<uint8_t> out(3 + len);
    out.resize(make_ble_voice_packet(codec_mode, seq, data, len, out.data(), out.size()));
    return out;
}

std::vector<uint8_t> make_ble_speedtest_packet(SpeedTestState state, uint16_t elapsed_ms,
                                               uint32_t bytes_acked, uint32_t bps,
                                               uint32_t rx_bytes, uint32_t rx_bps,
                                               uint8_t phase) {
    std::vector<uint8_t> out(kSpeedTestPacketBytes);
    out.resize(make_ble_speedtest_packet(state, elapsed_ms, bytes_acked, bps,
                                         rx_bytes, rx_bps, phase, out.data(), out.size()));
    return out;
}

} // namespace spldsl

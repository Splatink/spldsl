#include "spldsl/g994_1.hpp"

#include <cmath>
#include <cstring>

namespace spldsl::g994 {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;

// 256-entry Q15 sine lookup table in SRAM for fast zero-flash DPSK synthesis.
static int16_t SPLDSL_RAM_DATA("g994_sin") g_sin_lut[256];
static bool g_sin_inited = false;

void init_sin_lut() {
    if (g_sin_inited) return;
    for (int i = 0; i < 256; ++i) {
        float a = kTwoPi * static_cast<float>(i) / 256.0f;
        int32_t v = static_cast<int32_t>(std::lround(std::sin(a) * 32767.0f));
        if (v > 32767) v = 32767;
        if (v < -32767) v = -32767;
        g_sin_lut[i] = static_cast<int16_t>(v);
    }
    g_sin_inited = true;
}

} // namespace

const char* state_name(State s) {
    switch (s) {
        case State::Idle:       return "Idle";
        case State::R_TonesReq: return "R-TONES-REQ";
        case State::C_Tones:    return "C-TONES";
        case State::R_Silent1:  return "R-SILENT1";
        case State::R_Tone1:    return "R-TONE1";
        case State::C_Galf1:    return "C-GALF1";
        case State::R_Flag1:    return "R-FLAG1";
        case State::C_Flag1:    return "C-FLAG1";
        case State::Tx_CLR:     return "CLR";
        case State::Tx_CL:      return "CL";
        case State::Tx_Ack1_CL: return "ACK(1)-CL";
        case State::Tx_MS:      return "MS";
        case State::Tx_Ack1_MS: return "ACK(1)-MS";
        case State::C_Flags2:   return "C-FLAG2";
        case State::C_Galf2:    return "C-GALF2";
        case State::C_Silent2:  return "C-SILENT2";
        case State::R_Flags2:   return "R-FLAG2";
        case State::Complete:   return "Complete";
        case State::Failed:     return "Failed";
        default:                return "Unknown";
    }
}

namespace {
inline uint8_t bit_reverse8(uint8_t v) {
    v = static_cast<uint8_t>((v & 0xF0u) >> 4 | (v & 0x0Fu) << 4);
    v = static_cast<uint8_t>((v & 0xCCu) >> 2 | (v & 0x33u) << 2);
    v = static_cast<uint8_t>((v & 0xAAu) >> 1 | (v & 0x55u) << 1);
    return v;
}
} // namespace

uint16_t crc16_hdlc(const uint8_t* data, size_t len) {
    // G.994.1 Section 8.3 / ISO 3309: G(x)=x^16+x^12+x^5+1, register preset to
    // all ones, data octets clocked LSB first, FCS is the ones complement.
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; ++b) {
            uint8_t bit = static_cast<uint8_t>((byte >> b) & 1u);
            uint8_t fb = static_cast<uint8_t>(((crc >> 15) & 1u) ^ bit);
            crc = static_cast<uint16_t>(crc << 1);
            if (fb) crc ^= 0x1021u;
        }
    }
    return static_cast<uint16_t>(crc ^ 0xFFFFu);
}

size_t build_message(MsgType type, bool supports_g992_2_a, bool supports_rs16,
                     uint8_t* out, size_t max_len, bool select_r_ack1) {
    if (!out || max_len < 16) return 0;
    size_t pos = 0;
    out[pos++] = static_cast<uint8_t>(type);
    out[pos++] = 0x01; // revision 1

    // MR, ACK, NAK and REQ messages carry only message type and revision.
    if (type == MsgType::MR || type == MsgType::ACK1 || type == MsgType::ACK2 ||
        type == MsgType::NAK_EF || type == MsgType::NAK_NR || type == MsgType::NAK_NS ||
        type == MsgType::NAK_CD || type == MsgType::REQ_MS || type == MsgType::REQ_MR ||
        type == MsgType::REQ_CLR) {
        return pos;
    }

    const bool is_ms = (type == MsgType::MS);
    if (!is_ms) {
        // CL and CLR carry the 8-octet Vendor ID field (Section 9.3.3).
        static constexpr uint8_t kVendorId[8] = {0xB5, 0x00, 'S', 'P', 'L', 'D', 0x00, 0x01};
        if (pos + 8 > max_len) return 0;
        std::memcpy(out + pos, kVendorId, 8);
        pos += 8;
    }

    // Identification parameter field: NPar(1), then SPar(1); both empty but delimited.
    out[pos++] = 0x80; // ID NPar(1) last octet, no parameters
    out[pos++] = 0x80; // ID SPar(1) last octet, no parameters

    // Standard information field NPar(1): bit 3 (0x04) silent period shall be set
    // in CL/CLR messages (Table 10 Note 2); MS has no service parameters.
    out[pos++] = is_ms ? 0x80u : 0x84u;
    // Standard SPar(1): bit 4 (0x08) selects G.992.2 Annex A/B.
    uint8_t spar1 = 0x80u | (supports_g992_2_a ? kSPar1_G992_2_AB : 0x00u);
    out[pos++] = spar1;

    if (supports_g992_2_a) {
        // G.992.2 Annex A/B NPar(2).  Bit 8 = end of Par(2) block; bit 7 = end of
        // NPar(2) (no SPar(2) octets follow when both are set).
        uint8_t npar2 = 0xC0u;
        if (is_ms) {
            // ATU-C MS selects exactly one of R-ACK1/R-ACK2 (ITU-T G.994.1 Table 11.7).
            npar2 |= select_r_ack1 ? kNPar2_G992_2_RAck1 : kNPar2_G992_2_RAck2;
            if (supports_rs16) npar2 |= kNPar2_G992_2_Rs16;
        } else {
            // CL / CLR: R-ACK1 and R-ACK2 are always set, as is Fast Retrain.
            npar2 |= kNPar2_G992_2_RAck1 | kNPar2_G992_2_RAck2 | kNPar2_G992_2_FastRetrain;
            if (supports_rs16) npar2 |= kNPar2_G992_2_Rs16;
        }
        out[pos++] = npar2;
    }
    return pos;
}

namespace {
struct BlockBits {
    uint8_t bits[128] = {};
    size_t count = 0;
};

// Read an NPar/SPar level-1 block delimited by bit 8.
bool read_level1_block(const uint8_t* data, size_t len, size_t& pos, BlockBits* out_bits) {
    while (pos < len) {
        uint8_t o = data[pos++];
        if (out_bits) {
            for (int b = 0; b < 7; ++b) {
                if (o & (1u << b)) {
                    if (out_bits->count < sizeof(out_bits->bits))
                        out_bits->bits[out_bits->count++] = static_cast<uint8_t>(b + 1);
                }
            }
        }
        if (o & 0x80u) return true;
    }
    return false;
}

// Read and skip a Level-2 Par(2) block (NPar(2), optional SPar(2), NPar(3)).
bool read_par2_block(const uint8_t* data, size_t len, size_t& pos, uint8_t* first_npar2 = nullptr) {
    bool end_par2 = false;
    bool got_npar2 = false;
    while (pos < len) {
        uint8_t o = data[pos++];
        if (!got_npar2) {
            if (first_npar2) *first_npar2 = o;
            got_npar2 = true;
        }
        if (o & 0x80u) end_par2 = true;
        if (o & 0x40u) break; // bit7 terminates NPar(2)
    }
    if (!got_npar2) return false;
    if (end_par2) return true; // NPar(2) only, no SPar(2)

    uint8_t spar2_bits[128] = {};
    size_t n_spar2 = 0;
    while (pos < len) {
        uint8_t o = data[pos++];
        if (o & 0x80u) end_par2 = true;
        for (int b = 0; b < 6; ++b) {
            if (o & (1u << b)) {
                if (n_spar2 < sizeof(spar2_bits)) spar2_bits[n_spar2++] = static_cast<uint8_t>(b + 1);
            }
        }
        if (o & 0x40u) break; // bit7 terminates SPar(2)
    }
    // Skip the NPar(3) block associated with each set SPar(2) bit.
    for (size_t i = 0; i < n_spar2 && pos < len; ++i) {
        while (pos < len) {
            uint8_t o = data[pos++];
            if (o & 0x80u) {
                end_par2 = true;
                // Last octet of Par(2) block if there are no further NPar(3) blocks.
                if (i + 1 == n_spar2) return true;
            }
            if (o & 0x40u) break;
        }
    }
    (void)end_par2;
    return true;
}
} // namespace

ParsedMessage parse_message(const uint8_t* data, size_t len) {
    ParsedMessage m{};
    if (!data || len < 2) return m;

    uint8_t code = data[0];
    switch (code) {
        case 0x00: m.type = MsgType::MS; break;
        case 0x01: m.type = MsgType::MR; break;
        case 0x02: m.type = MsgType::CL; break;
        case 0x03: m.type = MsgType::CLR; break;
        case 0x10: m.type = MsgType::ACK1; break;
        case 0x11: m.type = MsgType::ACK2; break;
        case 0x20: m.type = MsgType::NAK_EF; break;
        case 0x21: m.type = MsgType::NAK_NR; break;
        case 0x22: m.type = MsgType::NAK_NS; break;
        case 0x23: m.type = MsgType::NAK_CD; break;
        case 0x34: m.type = MsgType::REQ_MS; break;
        case 0x35: m.type = MsgType::REQ_MR; break;
        case 0x37: m.type = MsgType::REQ_CLR; break;
        default:   m.type = MsgType::Unknown; return m;
    }
    m.revision = data[1];

    if (m.type == MsgType::ACK1 || m.type == MsgType::ACK2 ||
        m.type == MsgType::MR || m.type == MsgType::NAK_EF || m.type == MsgType::NAK_NR ||
        m.type == MsgType::NAK_NS || m.type == MsgType::NAK_CD ||
        m.type == MsgType::REQ_MS || m.type == MsgType::REQ_MR || m.type == MsgType::REQ_CLR) {
        m.valid = true;
        return m;
    }

    size_t pos = 2;
    if (m.type == MsgType::CL || m.type == MsgType::CLR) {
        if (len < pos + 8) return m;
        m.is_spldsl_peer = (data[pos + 2] == 'S' && data[pos + 3] == 'P' &&
                            data[pos + 4] == 'L' && data[pos + 5] == 'D');
        pos += 8;
    }
    // MS does not carry the Vendor ID field (Table 12).

    // Identification field parameter blocks: NPar(1) and SPar(1), plus their Par(2).
    BlockBits id_spar1{};
    if (!read_level1_block(data, len, pos, nullptr)) return m;
    if (!read_level1_block(data, len, pos, &id_spar1)) return m;
    for (size_t i = 0; i < id_spar1.count && pos < len; ++i) {
        if (!read_par2_block(data, len, pos)) return m;
    }

    // Standard information field: NPar(1), then SPar(1).
    BlockBits std_spar1{};
    if (!read_level1_block(data, len, pos, nullptr)) return m;
    if (!read_level1_block(data, len, pos, &std_spar1)) return m;

    bool got_g992 = false;
    // Par(2) blocks appear in the same order as the set SPar(1) bits (bit 1 first).
    for (size_t i = 0; i < std_spar1.count && pos < len; ++i) {
        uint8_t bit = std_spar1.bits[i];
        uint8_t npar2 = 0;
        if (!read_par2_block(data, len, pos, &npar2)) return m;
        if (bit == 4) { // G.992.2 Annex A/B
            got_g992 = true;
            m.supports_g992_2_a = (npar2 & (kNPar2_G992_2_Rs16 | kNPar2_G992_2_RAck1 |
                                            kNPar2_G992_2_RAck2 | kNPar2_G992_2_FastRetrain)) ||
                                  true; // SPar(1) bit itself indicates support
            m.supports_rs16 = (npar2 & kNPar2_G992_2_Rs16) != 0;
            m.supports_r_ack1 = (npar2 & kNPar2_G992_2_RAck1) != 0;
            m.supports_r_ack2 = (npar2 & kNPar2_G992_2_RAck2) != 0;
            m.supports_fast_retrain = (npar2 & kNPar2_G992_2_FastRetrain) != 0;
        }
    }
    if (got_g992) m.supports_g992_2_a = true;
    m.valid = true;
    return m;
}

size_t hdlc_encode_bits(const uint8_t* payload, size_t payload_len,
                        uint8_t* out_bits, size_t max_bits,
                        size_t leading_flags, size_t trailing_flags) {
    if (!out_bits || !payload || payload_len == 0) return 0;
    size_t n = 0;
    auto emit_octet = [&](uint8_t byte) {
        for (int b = 0; b < 8 && n < max_bits; ++b)
            out_bits[n++] = static_cast<uint8_t>((byte >> b) & 1u);
    };
    auto emit_escaped = [&](uint8_t byte) {
        if (byte == kHdlcFlag || byte == 0x7D) {
            emit_octet(0x7D);
            emit_octet(static_cast<uint8_t>(byte ^ 0x20u));
        } else {
            emit_octet(byte);
        }
    };

    for (size_t i = 0; i < leading_flags; ++i) emit_octet(kHdlcFlag);
    for (size_t i = 0; i < payload_len; ++i) emit_escaped(payload[i]);

    uint16_t fcs = crc16_hdlc(payload, payload_len);
    // Figure 4 FCS mapping: the 16 FCS bits are transmitted MSB (bit 15) first.
    // On-wire octets are assembled LSB first, so reverse each FCS octet's bit order.
    emit_escaped(bit_reverse8(static_cast<uint8_t>(fcs >> 8)));
    emit_escaped(bit_reverse8(static_cast<uint8_t>(fcs & 0xFFu)));

    for (size_t i = 0; i < trailing_flags; ++i) emit_octet(kHdlcFlag);
    return n;
}

void HdlcDecoder::reset() {
    shift_reg_ = 0;
    cur_byte_ = 0;
    bit_in_byte_ = 0;
    escaped_ = false;
    escaped_flag_abort_ = false;
    in_frame_ = false;
    frame_len_ = 0;
    flag_count_ = 0;
    galf_count_ = 0;
    crc_errors_ = 0;
}

bool HdlcDecoder::push_bit(uint8_t bit, uint8_t* out_frame, size_t max_len, size_t& out_len) {
    bit &= 1u;
    shift_reg_ = static_cast<uint8_t>((shift_reg_ >> 1) | (bit << 7));

    // Check GALF (0x81) in the raw bit stream.
    if (shift_reg_ == kHdlcGalf) {
        ++galf_count_;
    }

    if (shift_reg_ == kHdlcFlag) {
        ++flag_count_;
        bool complete = false;
        if (in_frame_ && frame_len_ >= 4 && !escaped_) {
            size_t payload_len = frame_len_ - 2;
            uint8_t fcs_w0 = frame_buf_[payload_len];
            uint8_t fcs_w1 = frame_buf_[payload_len + 1];
            uint16_t rx_fcs = static_cast<uint16_t>(
                (static_cast<uint16_t>(bit_reverse8(fcs_w0)) << 8) |
                static_cast<uint16_t>(bit_reverse8(fcs_w1)));
            uint16_t calc_fcs = crc16_hdlc(frame_buf_, payload_len);
            if (rx_fcs == calc_fcs && payload_len <= max_len) {
                std::memcpy(out_frame, frame_buf_, payload_len);
                out_len = payload_len;
                complete = true;
            } else {
                ++crc_errors_;
            }
        } else if (in_frame_ && frame_len_ >= 4 && escaped_) {
            // 7D 7E aborts the frame (Section 8.4).
            ++crc_errors_;
        }
        in_frame_ = true;
        frame_len_ = 0;
        cur_byte_ = 0;
        bit_in_byte_ = 0;
        escaped_ = false;
        return complete;
    }

    if (!in_frame_) return false;

    cur_byte_ |= static_cast<uint8_t>(bit << bit_in_byte_);
    if (++bit_in_byte_ < 8) return false;
    uint8_t octet = cur_byte_;
    cur_byte_ = 0;
    bit_in_byte_ = 0;

    if (escaped_) {
        escaped_ = false;
        if (octet == kHdlcFlag) {
            // 7D 7E abort.
            in_frame_ = false;
            frame_len_ = 0;
            return false;
        }
        octet = static_cast<uint8_t>(octet ^ 0x20u);
    } else if (octet == 0x7D) {
        escaped_ = true;
        return false;
    }

    if (frame_len_ < sizeof(frame_buf_)) {
        frame_buf_[frame_len_++] = octet;
    } else {
        in_frame_ = false;
        frame_len_ = 0;
    }
    return false;
}

void DpskModulator::init(bool is_atu_c) {
    init_sin_lut();
    samples_per_block_ = is_atu_c ? kDsBlock : kUsBlock;
    const auto* tones = is_atu_c ? kDownstreamCarriers : kUpstreamCarriers;
    for (size_t n = 0; n < samples_per_block_; ++n) {
        int32_t acc = 0;
        for (size_t c = 0; c < 3; ++c)
            acc += g_sin_lut[(n * tones[c] * 256 / samples_per_block_) & 255];
        waveform_[n] = static_cast<int16_t>(acc / 4);
    }
    reset();
}

void DpskModulator::reset() {
    polarity_ = 1;
}

size_t SPLDSL_RAM_FUNC(DpskModulator::synthesize_block)(bool silent, bool phase_flip,
                                                       int16_t* out, size_t capacity) {
    if (!out || capacity < samples_per_block_) return 0;
    if (phase_flip) polarity_ = -polarity_;
    const int sign = silent ? 0 : polarity_;
    for (size_t n = 0; n < samples_per_block_; ++n) out[n] = waveform_[n] * sign;
    return samples_per_block_;
}

void DpskDemodulator::init(bool rx_is_atu_c) {
    const auto* tones = rx_is_atu_c ? kUpstreamCarriers : kDownstreamCarriers;
    for (size_t c = 0; c < 3; ++c) {
        for (size_t n = 0; n < kRxBlock; ++n) {
            float angle = kTwoPi * tones[c] * n / kRxBlock;
            cos_q15_[c][n] = static_cast<int16_t>(std::lround(std::cos(angle) * 32767));
            sin_q15_[c][n] = static_cast<int16_t>(std::lround(std::sin(angle) * 32767));
        }
    }
    reset();
}

void DpskDemodulator::reset() {
    std::memset(history_, 0, sizeof(history_));
    std::memset(sum_, 0, sizeof(sum_));
    std::memset(previous_, 0, sizeof(previous_));
    std::memset(score_, 0, sizeof(score_));
    std::memset(carrier_power_, 0, sizeof(carrier_power_));
    last_power_ = 0;
    last_dot_ = 0;
    std::memset(last_carrier_power_, 0, sizeof(last_carrier_power_));
    phase_ = active_phase_ = 0;
}

bool SPLDSL_RAM_FUNC(DpskDemodulator::process_block)(const int16_t* samples, size_t count,
                                                     BaudResult& result) {
    if (!samples || count != kRxBlock) return false;
    // Each block spans an integer number of cycles on all three carriers.
    // Slide an eight-block integration window, testing one timing phase per call.
    int32_t dot = 0, power = 0;
    for (size_t c = 0; c < 3; ++c) {
        int32_t i = 0, q = 0;
        for (size_t n = 0; n < count; ++n) {
            int32_t x = samples[n] >> 6;
            i += x * cos_q15_[c][n];
            q += x * sin_q15_[c][n];
        }
        int32_t c_pwr = 0;
        for (size_t j = 2*c; j < 2*c + 2; ++j) {
            int32_t block = (j & 1 ? q : i) >> 15;
            sum_[j] += block - history_[phase_][j];
            history_[phase_][j] = block;
            int32_t value = sum_[j] >> 5;
            dot += value * previous_[phase_][j];
            int32_t v2 = value * value;
            power += v2;
            c_pwr += v2;
            previous_[phase_][j] = value;
        }
        carrier_power_[phase_][c] = c_pwr;
    }
    dot_[phase_] = dot;
    power_[phase_] = power;
    score_[phase_] += (std::abs(dot) - score_[phase_]) >> 4;
    if (++phase_ < kBlocksPerSymbol) return false;
    phase_ = 0;
    for (size_t p = 0; p < kBlocksPerSymbol; ++p) {
        if (score_[p] > score_[active_phase_] + score_[active_phase_] / 8) active_phase_ = p;
    }
    last_power_ = static_cast<uint32_t>(power_[active_phase_] > 0 ? power_[active_phase_] : 0);
    last_dot_ = dot_[active_phase_];
    for (size_t c = 0; c < 3; ++c)
        last_carrier_power_[c] = static_cast<uint32_t>(carrier_power_[active_phase_][c] > 0 ? carrier_power_[active_phase_][c] : 0);
    result.signal_power = static_cast<float>(power_[active_phase_]);
    result.tone_present = power_[active_phase_] > 250;
    result.metric = static_cast<float>(dot_[active_phase_]);
    result.bit = dot_[active_phase_] < 0;
    return true;
}

void HandshakeSession::init(bool is_atu_c) {
    is_atu_c_ = is_atu_c;
    reset();
}

void HandshakeSession::reset() {
    hdlc_.reset();
    state_ = is_atu_c_ ? State::Idle : State::R_TonesReq;
    state_bauds_ = 0;
    total_bauds_ = 0;
    tone_detect_bauds_ = 0;
    phase_flip_detects_ = 0;
    silent_detect_bauds_ = 0;
    flag_start_count_ = 0;
    galf_start_count_ = 0;
    rx_valid_frames_ = 0;
    tx_frames_ = 0;
    ack_tail_ = 0;
    cleardown_bauds_ = 0;
    negotiated_g992_2_a_ = false;
    negotiated_rs16_ = false;
    negotiated_r_ack1_ = false;
    peer_supports_r_ack1_ = false;
    peer_supports_r_ack2_ = false;
    peer_is_spldsl_ = false;
    cl_ack_wait_ = 0;
    ms_backoff_ = 0;
    tx_bit_len_ = 0;
    tx_bit_pos_ = 0;
    tx_repeat_ = false;
}

void HandshakeSession::enter_state(State next) {
    state_ = next;
    state_bauds_ = 0;
    tone_detect_bauds_ = 0;
    phase_flip_detects_ = 0;
    silent_detect_bauds_ = 0;
    flag_start_count_ = hdlc_.flag_count();
    galf_start_count_ = hdlc_.galf_count();
    tx_bit_len_ = 0;
    tx_bit_pos_ = 0;
    tx_repeat_ = false;

    if (next == State::Tx_CL) cl_ack_wait_ = 0;
    if (next == State::Tx_MS) { ack_tail_ = 0; ms_backoff_ = 0; }
    if (next == State::C_Flags2 || next == State::R_Flags2) cleardown_bauds_ = 0;
    if (next == State::C_Galf1 || next == State::C_Galf2) {
        load_tx_octet_stream(kHdlcGalf);
    } else if (next == State::R_Flag1 || next == State::C_Flag1 ||
               next == State::C_Flags2 || next == State::R_Flags2) {
        load_tx_octet_stream(kHdlcFlag);
    } else if (next == State::Tx_CLR) {
        load_tx_message(MsgType::CLR);
    } else if (next == State::Tx_CL) {
        load_tx_message(MsgType::CL);
    } else if (next == State::Tx_Ack1_CL || next == State::Tx_Ack1_MS) {
        load_tx_message(MsgType::ACK1);
    } else if (next == State::Tx_MS) {
        load_tx_message(MsgType::MS);
    } else if (next == State::C_Silent2) {
        tx_bit_len_ = 0;
        tx_bit_pos_ = 0;
        tx_repeat_ = false;
    }
}

void HandshakeSession::load_tx_octet_stream(uint8_t octet) {
    tx_bit_len_ = 8;
    tx_bit_pos_ = 0;
    tx_repeat_ = true;
    for (int b = 0; b < 8; ++b) {
        tx_bits_[b] = static_cast<uint8_t>((octet >> b) & 1u);
    }
}

void HandshakeSession::load_tx_message(MsgType type) {
    uint8_t msg[64] = {};
    const bool use_rs16 = (type == MsgType::MS) ? negotiated_rs16_ : true;
    const bool use_r_ack1 = (type == MsgType::MS) ? negotiated_r_ack1_ : false;
    size_t msg_len = build_message(type, true, use_rs16, msg, sizeof(msg), use_r_ack1);
    tx_bit_len_ = hdlc_encode_bits(msg, msg_len, tx_bits_, sizeof(tx_bits_), 4, 3);
    tx_bit_pos_ = 0;
    tx_repeat_ = true;
    ++tx_frames_;
}

bool HandshakeSession::next_tx_bit() {
    if (tx_bit_len_ == 0) return false;
    bool bit = tx_bits_[tx_bit_pos_] != 0;
    if (++tx_bit_pos_ >= tx_bit_len_) {
        if (tx_repeat_) tx_bit_pos_ = 0;
        else tx_bit_pos_ = tx_bit_len_ - 1;
    }
    return bit;
}

void HandshakeSession::step_baud(const DpskDemodulator::BaudResult& rx,
                                 bool& out_tx_silent, bool& out_tx_phase_flip) {
    ++state_bauds_;
    ++total_bauds_;
    out_tx_silent = true;
    out_tx_phase_flip = false;

    if (rx.tone_present) {
        ++tone_detect_bauds_;
        silent_detect_bauds_ = 0;
        if (rx.bit == 1) ++phase_flip_detects_;
    } else {
        tone_detect_bauds_ = 0;
        ++silent_detect_bauds_;
    }

    // Feed demodulated bit into HDLC decoder whenever tone is present.
    uint8_t rx_frame[96] = {};
    size_t rx_frame_len = 0;
    bool got_frame = false;
    ParsedMessage parsed{};
    if (rx.tone_present) {
        got_frame = hdlc_.push_bit(rx.bit, rx_frame, sizeof(rx_frame), rx_frame_len);
        if (got_frame) {
            parsed = parse_message(rx_frame, rx_frame_len);
            if (parsed.valid) ++rx_valid_frames_;
        }
    }

    if (is_atu_c_) {
        // ===================== ATU-C (Master / Central Office) =====================
        switch (state_) {
            case State::Idle:
                // Wait for ATU-R R-TONES-REQ (16 ms phase-reversed A43 upstream tones).
                out_tx_silent = true;
                if (tone_detect_bauds_ >= 24) {
                    enter_state(State::C_Tones);
                }
                break;

            case State::C_Tones:
                // Send unmodulated C-TONES; wait for R-SILENT1 then R-TONE1, or direct R-TONE1.
                out_tx_silent = false;
                out_tx_phase_flip = false;
                // Wait until ATU-R goes silent (R-SILENT1) OR sends steady unmodulated R-TONE1.
                if (state_bauds_ >= 80 && silent_detect_bauds_ >= 16) {
                    enter_state(State::R_Silent1);
                } else if (state_bauds_ >= 200 && tone_detect_bauds_ >= 40) {
                    enter_state(State::C_Galf1);
                }
                break;

            case State::R_Silent1:
                // Keep sending C-TONES while ATU-R is in R-SILENT1; when R-TONE1 arrives -> C-GALF1.
                out_tx_silent = false;
                out_tx_phase_flip = false;
                if (tone_detect_bauds_ >= 16) {
                    enter_state(State::C_Galf1);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::C_Galf1:
                // Send DPSK GALFs (0x81) until we detect >= 2 HDLC flags (R-FLAG1) from ATU-R.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if ((hdlc_.flag_count() - flag_start_count_) >= 2) {
                    enter_state(State::C_Flag1);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::C_Flag1:
                // Send HDLC flags (0x7E) until we receive CLR or MS from ATU-R.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::CLR) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    peer_supports_r_ack1_ = parsed.supports_r_ack1;
                    peer_supports_r_ack2_ = parsed.supports_r_ack2;
                    negotiated_r_ack1_ = peer_supports_r_ack1_ && !peer_supports_r_ack2_;
                    peer_is_spldsl_ = parsed.is_spldsl_peer;
                    enter_state(State::Tx_CL);
                } else if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                    negotiated_g992_2_a_ = true;
                    negotiated_rs16_ = parsed.supports_rs16;
                    negotiated_r_ack1_ = parsed.supports_r_ack1 && !parsed.supports_r_ack2;
                    enter_state(State::Tx_Ack1_MS);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::Tx_CL:
                // Send Capabilities List (CL) until ATU-R responds with ACK(1) after at least 1 frame sent.
                // After ACK(1), send flags briefly (~180 bauds / 333 ms) so an ATU-R that initiates
                // Transaction A (MS) immediately after ACK(1) does not collide with an ATU-C MS.
                out_tx_silent = false;
                if (cl_ack_wait_ > 0) {
                    out_tx_phase_flip = ((kHdlcFlag >> ((cl_ack_wait_ - 1) & 7)) & 1) != 0;
                    if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                        negotiated_g992_2_a_ = true;
                        negotiated_rs16_ = parsed.supports_rs16;
                        negotiated_r_ack1_ = parsed.supports_r_ack1 && !parsed.supports_r_ack2;
                        enter_state(State::Tx_Ack1_MS);
                    } else if (++cl_ack_wait_ >= 180) {
                        enter_state(State::Tx_MS);
                    }
                } else {
                    out_tx_phase_flip = next_tx_bit();
                    if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                        negotiated_g992_2_a_ = true;
                        negotiated_rs16_ = parsed.supports_rs16;
                        negotiated_r_ack1_ = parsed.supports_r_ack1 && !parsed.supports_r_ack2;
                        enter_state(State::Tx_Ack1_MS);
                    } else if (state_bauds_ >= tx_bit_len_ && got_frame && parsed.valid && parsed.type == MsgType::ACK1) {
                        cl_ack_wait_ = 1;
                    } else if (state_bauds_ > 4000) {
                        enter_state(State::Idle);
                    }
                }
                break;

            case State::Tx_MS:
                // Send Mode Select (MS -> G.992.2 Annex A); wait until at least 1 full MS frame has been
                // transmitted so we don't accept a stale ACK(1) from the previous CL transaction.
                out_tx_silent = false;
                if (ms_backoff_ > 0) {
                    out_tx_phase_flip = ((kHdlcFlag >> ((ms_backoff_ - 1) & 7)) & 1) != 0;
                    if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                        negotiated_g992_2_a_ = true;
                        negotiated_rs16_ = parsed.supports_rs16;
                        negotiated_r_ack1_ = parsed.supports_r_ack1 && !parsed.supports_r_ack2;
                        enter_state(State::Tx_Ack1_MS);
                    } else if (--ms_backoff_ == 0) {
                        tx_bit_pos_ = 0;
                    }
                } else {
                    out_tx_phase_flip = next_tx_bit();
                    if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                        negotiated_g992_2_a_ = true;
                        negotiated_rs16_ = parsed.supports_rs16;
                        negotiated_r_ack1_ = parsed.supports_r_ack1 && !parsed.supports_r_ack2;
                        enter_state(State::Tx_Ack1_MS);
                    } else if (got_frame && parsed.valid && parsed.type == MsgType::NAK_CD) {
                        ms_backoff_ = 180;
                    } else if (state_bauds_ >= tx_bit_len_ && got_frame && parsed.valid && parsed.type == MsgType::ACK1) {
                        ack_tail_ = 1;
                    }
                }
                if (ack_tail_ && ++ack_tail_ >= 20) {
                    // Continue transmitting flags briefly, then 4 octets of Galf (C-GALF2).
                    enter_state(State::C_Flags2);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::Tx_Ack1_MS:
                // ATU-C Transaction A response: send ACK(1) for ATU-R's MS, then cleardown.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= tx_bit_len_ && tx_bit_len_ > 0) {
                    enter_state(State::C_Flags2);
                }
                break;

            case State::C_Flags2:
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= 48) enter_state(State::C_Galf2);
                break;

            case State::C_Galf2:
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= 32) enter_state(State::C_Silent2);
                break;

            case State::C_Silent2:
                out_tx_silent = true;
                // Stay silent for the cleardown interval (~89 ms: clears ATU-R R-SILENT2
                // without delaying C-PILOT1A past a commercial router's R-REVERB1 start).
                if (state_bauds_ >= 48) {
                    negotiated_g992_2_a_ = true;
                    enter_state(State::Complete);
                }
                break;

            case State::Complete:
            case State::Failed:
            default:
                out_tx_silent = true;
                break;
        }
    } else {
        // ===================== ATU-R (Slave / CPE) =====================
        switch (state_) {
            case State::Idle:
                enter_state(State::R_TonesReq);
                break;

            case State::R_TonesReq:
                // Transmit A43 upstream tones with 180 deg phase reversal every nine symbols.
                out_tx_silent = false;
                out_tx_phase_flip = ((state_bauds_ % 9) == 0);
                if (tone_detect_bauds_ >= 24) { // Detected C-TONES from ATU-C
                    enter_state(State::R_Silent1);
                }
                break;

            case State::R_Silent1:
                // Bench silence interval before R-TONE1.
                out_tx_silent = true;
                if (state_bauds_ >= 80) {
                    enter_state(State::R_Tone1);
                }
                break;

            case State::R_Tone1:
                // Send unmodulated upstream A43 tones until we detect >= 2 GALFs (C-GALF1) from ATU-C.
                out_tx_silent = false;
                out_tx_phase_flip = false;
                if ((hdlc_.galf_count() - galf_start_count_) >= 2) {
                    enter_state(State::R_Flag1);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::R_Flag1:
                // Send HDLC flags (0x7E) until we detect >= 2 HDLC flags (C-FLAG1) from ATU-C.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if ((hdlc_.flag_count() - flag_start_count_) >= 2) {
                    enter_state(State::Tx_CLR);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::Tx_CLR:
                // Send CLR until we receive CL from ATU-C.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::CL) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    peer_is_spldsl_ = parsed.is_spldsl_peer;
                    enter_state(State::Tx_Ack1_CL);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::Tx_Ack1_CL:
                // Send ACK(1) for CL until we receive MS from ATU-C.
                out_tx_silent = false;
                // Do not repeat the CL acknowledgement during mode selection.
                // A repeated ACK could be mistaken for acceptance of MS.
                out_tx_phase_flip = state_bauds_ <= tx_bit_len_ ? next_tx_bit()
                    : ((kHdlcFlag >> ((state_bauds_ - tx_bit_len_ - 1) & 7)) & 1);
                if (got_frame && parsed.valid && parsed.supports_g992_2_a && parsed.type == MsgType::MS) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    enter_state(State::Tx_Ack1_MS);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::Tx_Ack1_MS:
                // Send ACK(1) for MS for one full frame, then continue flags while
                // the ATU-C initiates the cleardown procedure.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= tx_bit_len_ && tx_bit_len_ > 0) {
                    enter_state(State::R_Flags2);
                }
                break;

            case State::R_Flags2:
                if (cleardown_bauds_ > 0) {
                    // Hold brief R-SILENT2 cleardown silence (~74 ms) after seeing C-GALF2
                    // so ATU-C finishes C-GALF2 and is inside C-SILENT2 before we enter
                    // G.992.2 WaitPilot (prevents C-GALF2 tone 64 false-triggering C-PILOT1).
                    out_tx_silent = true;
                    if (++cleardown_bauds_ >= 40) {
                        negotiated_g992_2_a_ = true;
                        enter_state(State::Complete);
                    }
                    break;
                }
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                // Detecting Galfs or silence from ATU-C ends our flags after a bounded time.
                if ((hdlc_.galf_count() - galf_start_count_) >= 2) {
                    out_tx_silent = true;
                    cleardown_bauds_ = 1;
                } else if (silent_detect_bauds_ >= 8 || state_bauds_ >= 220) {
                    negotiated_g992_2_a_ = true;
                    enter_state(State::Complete);
                }
                break;

            case State::Complete:
            case State::Failed:
            default:
                out_tx_silent = true;
                break;
        }
    }
}

} // namespace spldsl::g994

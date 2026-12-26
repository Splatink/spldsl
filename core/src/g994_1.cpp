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
        case State::Complete:   return "Complete";
        case State::Failed:     return "Failed";
        default:                return "Unknown";
    }
}

uint16_t crc16_hdlc(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 1u) {
                crc = static_cast<uint16_t>((crc >> 1) ^ 0x8408u);
            } else {
                crc >>= 1;
            }
        }
    }
    return static_cast<uint16_t>(crc ^ 0xFFFFu);
}

size_t build_message(MsgType type, bool supports_g992_2_a, bool supports_rs16,
                     uint8_t* out, size_t max_len) {
    if (!out || max_len < 16) return 0;
    size_t pos = 0;
    out[pos++] = static_cast<uint8_t>(type);

    if (type == MsgType::ACK1 || type == MsgType::ACK2) {
        // Minimal ACK(1) message: just the 1-octet message type code (Table 5/G.994.1).
        return pos;
    }

    // Identification field (Section 9.3):
    // Revision number (1 octet): 0x01
    out[pos++] = 0x01;
    // Vendor ID (8 octets): ITU-T T.35 country code (2B) + provider (4B) + vendor-specific (2B)
    static constexpr uint8_t kVendorId[8] = {0xB5, 0x00, 'S', 'P', 'L', 'D', 0x00, 0x01};
    std::memcpy(out + pos, kVendorId, 8);
    pos += 8;

    // Identification field NPar(1) & SPar(1) (bit 8 = 1 marks last octet in block).
    // NPar(1) = 0x80 (no optional ID flags), SPar(1) = 0x80 (no sub-parameters).
    out[pos++] = 0x80;
    out[pos++] = 0x80;

    // Standard Information Field (Section 9.4):
    // NPar(1): bit 8 = 1 (last octet), bit 1 = 1 (Standard info present / G.992 family).
    out[pos++] = 0x81;
    // SPar(1): bit 8 = 1 (last octet), bit 4 (0x08) = G.992.2 Annex A/B.
    uint8_t spar1 = 0x80u | (supports_g992_2_a ? kSPar1_G992_2_AB : 0x00u);
    out[pos++] = spar1;

    if (supports_g992_2_a) {
        // Level 2 parameters for G.992.2 Annex A/B (Table 11.7):
        // Bit 8 = 1 (last Par(2) block), Bit 7 = 1 (last octet of NPar(2)/SPar(2)).
        uint8_t npar2 = 0xC0u | kNPar2_G992_2_RAck1 | kNPar2_G992_2_FastRetrain;
        if (supports_rs16) npar2 |= kNPar2_G992_2_Rs16;
        out[pos++] = npar2;
        out[pos++] = 0xC0u; // SPar(2): no Level 3 parameters
    }

    return pos;
}

ParsedMessage parse_message(const uint8_t* data, size_t len) {
    ParsedMessage m{};
    if (!data || len < 1) return m;

    uint8_t code = data[0];
    switch (code) {
        case 0x00: m.type = MsgType::MS; break;
        case 0x01: m.type = MsgType::MR; break;
        case 0x02: m.type = MsgType::CL; break;
        case 0x03: m.type = MsgType::CLR; break;
        case 0x10: m.type = MsgType::ACK1; break;
        case 0x11: m.type = MsgType::ACK2; break;
        default:   m.type = MsgType::Unknown; return m;
    }

    if (m.type == MsgType::ACK1 || m.type == MsgType::ACK2) {
        m.valid = true;
        return m;
    }

    // Must have at least MsgType(1) + Rev(1) + Vendor(8) + ID NPar(1) + ID SPar(1) = 12 bytes.
    if (len < 12) return m;
    m.revision = data[1];

    // Skip Identification field NPar(1) and SPar(1) blocks (bit 8 = 1 terminates each block).
    size_t pos = 10;
    while (pos < len && (data[pos] & 0x80u) == 0) ++pos;
    if (pos >= len) return m;
    ++pos; // Past ID NPar(1)
    while (pos < len && (data[pos] & 0x80u) == 0) ++pos;
    if (pos >= len) return m;
    ++pos; // Past ID SPar(1)

    m.valid = true;
    if (pos >= len) return m;

    // Parse Standard Information Field: NPar(1), then SPar(1), then Par(2) blocks.
    while (pos < len && (data[pos] & 0x80u) == 0) ++pos;
    if (pos >= len) return m;
    ++pos; // Past Std NPar(1)

    // SPar(1) Octet 1: bit 4 (0x08) is G.992.2 Annex A/B.
    if (pos >= len) return m;
    uint8_t spar1_oct1 = data[pos];
    // Count how many SPar(1) bits before bit 4 (bits 1..3) are set so we can skip their Par(2) blocks
    // when interoperating with a multi-mode CPE (like Cisco 877 advertising G.992.1 + G.992.2 + G.992.3).
    uint8_t prior_par2_blocks = 0;
    for (int b = 0; b < 3; ++b) {
        if (spar1_oct1 & (1u << b)) ++prior_par2_blocks;
    }
    m.supports_g992_2_a = (spar1_oct1 & kSPar1_G992_2_AB) != 0;

    // Advance past remaining SPar(1) octets.
    while (pos < len && (data[pos] & 0x80u) == 0) ++pos;
    if (pos >= len) return m;
    ++pos;

    if (!m.supports_g992_2_a) return m;

    // Skip Par(2) blocks belonging to SPar(1) bits 1..3 (e.g. G.992.1 Annex A/B/C).
    // Each Par(2) block consists of NPar(2) (bit 7=1 ends) + SPar(2) (bit 7=1 ends).
    for (uint8_t blk = 0; blk < prior_par2_blocks && pos < len; ++blk) {
        while (pos < len && (data[pos] & 0x40u) == 0) ++pos;
        if (pos < len) ++pos;
        while (pos < len && (data[pos] & 0x40u) == 0) ++pos;
        if (pos < len) ++pos;
    }

    if (pos < len) {
        uint8_t npar2 = data[pos];
        m.supports_rs16 = (npar2 & kNPar2_G992_2_Rs16) != 0;
    }
    return m;
}

size_t hdlc_encode_bits(const uint8_t* payload, size_t payload_len,
                        uint8_t* out_bits, size_t max_bits,
                        size_t leading_flags, size_t trailing_flags) {
    if (!out_bits || !payload || payload_len == 0) return 0;
    size_t n = 0;

    auto emit_raw_byte = [&](uint8_t byte) {
        for (int b = 0; b < 8 && n < max_bits; ++b) {
            out_bits[n++] = static_cast<uint8_t>((byte >> b) & 1u);
        }
    };

    uint8_t ones = 0;
    auto emit_stuffed_byte = [&](uint8_t byte) {
        for (int b = 0; b < 8 && n < max_bits; ++b) {
            uint8_t bit = static_cast<uint8_t>((byte >> b) & 1u);
            out_bits[n++] = bit;
            if (bit) {
                ++ones;
                if (ones == 5 && n < max_bits) {
                    out_bits[n++] = 0; // Zero-bit stuffing
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    };

    for (size_t i = 0; i < leading_flags; ++i) emit_raw_byte(kHdlcFlag);
    for (size_t i = 0; i < payload_len; ++i) emit_stuffed_byte(payload[i]);

    uint16_t fcs = crc16_hdlc(payload, payload_len);
    emit_stuffed_byte(static_cast<uint8_t>(fcs & 0xFFu));
    emit_stuffed_byte(static_cast<uint8_t>((fcs >> 8) & 0xFFu));

    for (size_t i = 0; i < trailing_flags; ++i) emit_raw_byte(kHdlcFlag);
    return n;
}

void HdlcDecoder::reset() {
    shift_reg_ = 0;
    cur_byte_ = 0;
    bit_in_byte_ = 0;
    ones_run_ = 0;
    in_frame_ = false;
    frame_len_ = 0;
    flag_count_ = 0;
    galf_count_ = 0;
    crc_errors_ = 0;
}

bool HdlcDecoder::push_bit(uint8_t bit, uint8_t* out_frame, size_t max_len, size_t& out_len) {
    bit &= 1u;
    shift_reg_ = static_cast<uint8_t>((shift_reg_ >> 1) | (bit << 7));

    // Check for GALF (0x81) or FLAG (0x7E) in the raw bit stream.
    if (shift_reg_ == kHdlcGalf) {
        ++galf_count_;
    }

    if (shift_reg_ == kHdlcFlag) {
        ++flag_count_;
        bool complete = false;
        if (in_frame_ && frame_len_ >= 3) {
            // Verify CRC-16-CCITT (last 2 bytes are FCS, little-endian).
            size_t payload_len = frame_len_ - 2;
            uint16_t rx_fcs = static_cast<uint16_t>(frame_buf_[payload_len]) |
                              (static_cast<uint16_t>(frame_buf_[payload_len + 1]) << 8);
            uint16_t calc_fcs = crc16_hdlc(frame_buf_, payload_len);
            if (rx_fcs == calc_fcs && payload_len <= max_len) {
                std::memcpy(out_frame, frame_buf_, payload_len);
                out_len = payload_len;
                complete = true;
            } else {
                ++crc_errors_;
            }
        }
        in_frame_ = true;
        frame_len_ = 0;
        cur_byte_ = 0;
        bit_in_byte_ = 0;
        ones_run_ = 0;
        return complete;
    }

    if (!in_frame_) return false;

    // HDLC abort (7 consecutive ones).
    if (ones_run_ >= 6 && bit == 1) {
        in_frame_ = false;
        frame_len_ = 0;
        ones_run_ = 0;
        return false;
    }

    // Remove stuffed zero after five consecutive ones.
    if (ones_run_ == 5 && bit == 0) {
        ones_run_ = 0;
        return false;
    }

    if (bit) {
        ++ones_run_;
    } else {
        ones_run_ = 0;
    }

    cur_byte_ |= static_cast<uint8_t>(bit << bit_in_byte_);
    if (++bit_in_byte_ == 8) {
        if (frame_len_ < sizeof(frame_buf_)) {
            frame_buf_[frame_len_++] = cur_byte_;
        } else {
            in_frame_ = false;
            frame_len_ = 0;
        }
        cur_byte_ = 0;
        bit_in_byte_ = 0;
    }
    return false;
}

void DpskModulator::init(bool is_atu_c, uint32_t sample_rate_hz) {
    init_sin_lut();
    is_atu_c_ = is_atu_c;
    sample_rate_hz_ = sample_rate_hz;
    samples_per_baud_ = sample_rate_hz / kBaudRateHz;
    const uint8_t* tones = is_atu_c ? kDownstreamCarriers : kUpstreamCarriers;
    for (int i = 0; i < 3; ++i) {
        double freq = static_cast<double>(tones[i]) * static_cast<double>(kToneSpacingHz);
        double inc = (freq / static_cast<double>(sample_rate_hz)) * 4294967296.0;
        phase_inc_[i] = static_cast<uint32_t>(std::llround(inc));
    }
    reset();
}

void DpskModulator::reset() {
    phase_acc_[0] = 0;
    phase_acc_[1] = 0;
    phase_acc_[2] = 0;
    polarity_ = 1;
}

size_t SPLDSL_RAM_FUNC(DpskModulator::synthesize_baud)(bool silent, bool phase_flip, int16_t* out_q15, size_t max_samples) {
    size_t n = (samples_per_baud_ < max_samples) ? samples_per_baud_ : max_samples;
    if (phase_flip) polarity_ = static_cast<int8_t>(-polarity_);

    if (silent) {
        std::memset(out_q15, 0, n * sizeof(int16_t));
        for (int i = 0; i < 3; ++i) {
            phase_acc_[i] += phase_inc_[i] * static_cast<uint32_t>(n);
        }
        return n;
    }

    uint32_t p0 = phase_acc_[0], p1 = phase_acc_[1], p2 = phase_acc_[2];
    const uint32_t i0 = phase_inc_[0], i1 = phase_inc_[1], i2 = phase_inc_[2];
    const int32_t pol = polarity_;
    for (size_t s = 0; s < n; ++s) {
        int32_t acc = static_cast<int32_t>(g_sin_lut[p0 >> 24]) +
                      static_cast<int32_t>(g_sin_lut[p1 >> 24]) +
                      static_cast<int32_t>(g_sin_lut[p2 >> 24]);
        p0 += i0; p1 += i1; p2 += i2;
        int32_t v = (acc * pol) >> 2;
        if (v > 32767) v = 32767;
        else if (v < -32767) v = -32767;
        out_q15[s] = static_cast<int16_t>(v);
    }
    phase_acc_[0] = p0; phase_acc_[1] = p1; phase_acc_[2] = p2;
    return n;
}

void DpskDemodulator::init(bool rx_is_atu_c, uint32_t rx_sample_rate_hz) {
    rx_is_atu_c_ = rx_is_atu_c;
    rx_sample_rate_hz_ = rx_sample_rate_hz;
    samples_per_baud_ = rx_sample_rate_hz / kBaudRateHz;
    if (samples_per_baud_ > kMaxBaudSamples) samples_per_baud_ = kMaxBaudSamples;
    const uint8_t* tones = rx_is_atu_c ? kUpstreamCarriers : kDownstreamCarriers;
    for (int c = 0; c < 3; ++c) {
        float freq = static_cast<float>(tones[c]) * kToneSpacingHz;
        float w = kTwoPi * freq / static_cast<float>(rx_sample_rate_hz);
        for (size_t s = 0; s < samples_per_baud_; ++s) {
            cos_q15_[c][s] = static_cast<int16_t>(std::lround(std::cos(w * static_cast<float>(s)) * 32767.0f));
            sin_q15_[c][s] = static_cast<int16_t>(std::lround(std::sin(w * static_cast<float>(s)) * 32767.0f));
        }
        float cycles = freq * (static_cast<float>(samples_per_baud_) / static_cast<float>(rx_sample_rate_hz));
        float phi = kTwoPi * (cycles - std::floor(cycles));
        rot_cos_q15_[c] = static_cast<int32_t>(std::lround(std::cos(phi) * 32767.0f));
        rot_sin_q15_[c] = static_cast<int32_t>(std::lround(std::sin(phi) * 32767.0f));
    }
    reset();
}

void DpskDemodulator::reset() {
    for (int i = 0; i < 3; ++i) {
        prev_b_i_[i] = 0;
        prev_b_q_[i] = 0;
        prev_sym_i_[0][i] = 0; prev_sym_q_[0][i] = 0;
        prev_sym_i_[1][i] = 0; prev_sym_q_[1][i] = 0;
    }
    eye_score_[0] = 0;
    eye_score_[1] = 0;
    active_phase_ = 0;
    has_prev_ = false;
}

DpskDemodulator::BaudResult SPLDSL_RAM_FUNC(DpskDemodulator::process_baud)(const int16_t* samples, size_t count) {
    BaudResult res{};
    if (!samples || count == 0) return res;
    if (count > samples_per_baud_) count = samples_per_baud_;

    const size_t half = count / 2;
    int32_t cur_a_i[3] = {}, cur_a_q[3] = {};
    int32_t cur_b_i[3] = {}, cur_b_q[3] = {};

    // Pre-shift samples by >> 6 so 120 * (x >> 6) * 32767 <= 2.0e9 < INT32_MAX (zero shift in inner loop!).
    int16_t xs[kMaxBaudSamples];
    for (size_t s = 0; s < count; ++s) xs[s] = static_cast<int16_t>(samples[s] >> 6);

    // Compute I/Q correlation separately on first half [0..half) and second half [half..count).
    for (int c = 0; c < 3; ++c) {
        const int16_t* cs = cos_q15_[c];
        const int16_t* sn = sin_q15_[c];
        int32_t ai = 0, aq = 0, bi = 0, bq = 0;
        for (size_t s = 0; s < half; ++s) {
            int32_t x = xs[s];
            ai += x * cs[s];
            aq += x * sn[s];
        }
        for (size_t s = half; s < count; ++s) {
            int32_t x = xs[s];
            bi += x * cs[s];
            bq += x * sn[s];
        }
        cur_a_i[c] = ai >> 15;
        cur_a_q[c] = aq >> 15;
        cur_b_i[c] = bi >> 15;
        cur_b_q[c] = bq >> 15;
    }

    // Form two candidate full-baud phasors:
    // Phase 0: aligned to [cur_A + cur_B]
    // Phase 1: straddled [prev_B_rotated + cur_A] (shifted by half a baud = 125 us)
    int32_t sym_i[2][3] = {}, sym_q[2][3] = {};
    int64_t pow_p[2] = {};
    for (int c = 0; c < 3; ++c) {
        sym_i[0][c] = cur_a_i[c] + cur_b_i[c];
        sym_q[0][c] = cur_a_q[c] + cur_b_q[c];
        pow_p[0] += static_cast<int64_t>(sym_i[0][c]) * sym_i[0][c] +
                    static_cast<int64_t>(sym_q[0][c]) * sym_q[0][c];

        // Rotate prev_B forward by 1 full baud so its reference phase matches cur_A!
        int32_t cp = rot_cos_q15_[c];
        int32_t sp = rot_sin_q15_[c];
        int32_t pb_i = (prev_b_i_[c] * cp + prev_b_q_[c] * sp) >> 15;
        int32_t pb_q = (-prev_b_i_[c] * sp + prev_b_q_[c] * cp) >> 15;
        sym_i[1][c] = pb_i + cur_a_i[c];
        sym_q[1][c] = pb_q + cur_a_q[c];
        pow_p[1] += static_cast<int64_t>(sym_i[1][c]) * sym_i[1][c] +
                    static_cast<int64_t>(sym_q[1][c]) * sym_q[1][c];
    }

    // At 480 kHz RX on ATU-R, Tone 56 (241.5 kHz) beats with its Nyquist image (238.5 kHz),
    // and Tone 64 (276 kHz) is heavily attenuated by the 2-stage 10k/22pF RC filter + Zone-2 folding.
    // Demodulate clean Zone-1 Tone 40 (172.5 kHz) at 480 kHz (ATU-C still transmits all 3 A43 tones!).
    const bool tone40_only = (!rx_is_atu_c_ && rx_sample_rate_hz_ == 480000u);

    int64_t dot[2] = {};
    if (has_prev_) {
        for (int p = 0; p < 2; ++p) {
            for (int c = 0; c < 3; ++c) {
                if (tone40_only && c != 0) continue;
                int32_t cp = rot_cos_q15_[c];
                int32_t sp = rot_sin_q15_[c];
                int32_t rot_i = (prev_sym_i_[p][c] * cp + prev_sym_q_[p][c] * sp) >> 15;
                int32_t rot_q = (-prev_sym_i_[p][c] * sp + prev_sym_q_[p][c] * cp) >> 15;
                dot[p] += static_cast<int64_t>(sym_i[p][c]) * rot_i +
                          static_cast<int64_t>(sym_q[p][c]) * rot_q;
            }
            int64_t mag = (dot[p] < 0) ? -dot[p] : dot[p];
            eye_score_[p] = (eye_score_[p] * 31 + mag) >> 5;
        }
        // Switch active phase only with strong hysteresis (50%) so it never chatters mid-HDLC-frame!
        int other = active_phase_ ^ 1;
        if (eye_score_[other] > eye_score_[active_phase_] + (eye_score_[active_phase_] >> 1)) {
            active_phase_ = other;
        }
    }

    for (int c = 0; c < 3; ++c) {
        prev_b_i_[c] = cur_b_i[c];
        prev_b_q_[c] = cur_b_q[c];
        prev_sym_i_[0][c] = sym_i[0][c]; prev_sym_q_[0][c] = sym_q[0][c];
        prev_sym_i_[1][c] = sym_i[1][c]; prev_sym_q_[1][c] = sym_q[1][c];
    }
    has_prev_ = true;

    int64_t best_pow = (pow_p[0] > pow_p[1]) ? pow_p[0] : pow_p[1];
    res.signal_power = static_cast<float>(best_pow);
    res.tone_present = (best_pow > 250);
    res.metric = static_cast<float>(dot[active_phase_]);
    res.bit = (dot[active_phase_] < 0) ? 1u : 0u;
    return res;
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
    negotiated_g992_2_a_ = false;
    negotiated_rs16_ = false;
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

    if (next == State::C_Galf1) {
        load_tx_octet_stream(kHdlcGalf);
    } else if (next == State::R_Flag1 || next == State::C_Flag1) {
        load_tx_octet_stream(kHdlcFlag);
    } else if (next == State::Tx_CLR) {
        load_tx_message(MsgType::CLR);
    } else if (next == State::Tx_CL) {
        load_tx_message(MsgType::CL);
    } else if (next == State::Tx_Ack1_CL || next == State::Tx_Ack1_MS) {
        load_tx_message(MsgType::ACK1);
    } else if (next == State::Tx_MS) {
        load_tx_message(MsgType::MS);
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
    size_t msg_len = build_message(type, true, true, msg, sizeof(msg));
    tx_bit_len_ = hdlc_encode_bits(msg, msg_len, tx_bits_, sizeof(tx_bits_), 4, 4);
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
                if (tone_detect_bauds_ >= 24) { // >= 6 ms of upstream A43 tones
                    enter_state(State::C_Tones);
                }
                break;

            case State::C_Tones:
                // Send unmodulated C-TONES; wait for R-SILENT1 then R-TONE1, or direct R-TONE1.
                out_tx_silent = false;
                out_tx_phase_flip = false;
                // Wait until ATU-R goes silent (R-SILENT1) OR sends steady unmodulated R-TONE1 after >= 60 ms.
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
                // Send HDLC flags (0x7E) until we receive CLR from ATU-R.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (got_frame && parsed.valid && parsed.type == MsgType::CLR) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    enter_state(State::Tx_CL);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::Tx_CL:
                // Send Capabilities List (CL) until ATU-R responds with ACK(1) after at least 1 frame sent.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= tx_bit_len_ && got_frame && parsed.valid && parsed.type == MsgType::ACK1) {
                    enter_state(State::Tx_MS);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
                }
                break;

            case State::Tx_MS:
                // Send Mode Select (MS -> G.992.2 Annex A); wait until at least 1 full MS frame has been
                // transmitted so we don't accept a stale ACK(1) from the previous CL transaction.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= tx_bit_len_ && got_frame && parsed.valid && parsed.type == MsgType::ACK1) {
                    negotiated_g992_2_a_ = true;
                    enter_state(State::Complete);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::Idle);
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
                // Transmit A43 upstream tones with 180 deg phase reversal every 64 bauds (16 ms).
                out_tx_silent = false;
                out_tx_phase_flip = ((state_bauds_ % 64) == 0);
                if (tone_detect_bauds_ >= 24) { // Detected C-TONES from ATU-C
                    enter_state(State::R_Silent1);
                }
                break;

            case State::R_Silent1:
                // Go silent for 50 ms (200 bauds) per G.994.1, then transmit R-TONE1.
                out_tx_silent = true;
                if (state_bauds_ >= 80) { // 20 ms fast bench silence (within G.994.1 50 ms window)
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
                if (got_frame && parsed.valid && parsed.type == MsgType::CL) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    enter_state(State::Tx_Ack1_CL);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::Tx_Ack1_CL:
                // Send ACK(1) for CL until we receive MS from ATU-C.
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (got_frame && parsed.valid && parsed.type == MsgType::MS) {
                    negotiated_g992_2_a_ = parsed.supports_g992_2_a;
                    negotiated_rs16_ = parsed.supports_rs16;
                    enter_state(State::Tx_Ack1_MS);
                } else if (state_bauds_ > 4000) {
                    enter_state(State::R_TonesReq);
                }
                break;

            case State::Tx_Ack1_MS:
                // Send ACK(1) for MS for 2 full frames (~40 ms), then transition to Complete!
                out_tx_silent = false;
                out_tx_phase_flip = next_tx_bit();
                if (state_bauds_ >= tx_bit_len_ * 2 && tx_bit_len_ > 0) {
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

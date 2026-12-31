#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl::g994 {

// ITU-T G.994.1 (G.hs) Carrier Set A43 (4.3125 kHz signalling family, Annex A / G.992.2).
constexpr float kToneSpacingHz = 4312.5f;
constexpr size_t kBlocksPerSymbol = 8;
constexpr float kBaudRateHz = kToneSpacingHz / kBlocksPerSymbol;
constexpr float kRxRateHz = kToneSpacingHz * 103; // 103 samples per block at nominal 444187.5 Hz.
constexpr size_t kRxBlock = 103;
constexpr size_t kDsBlock = 256;
constexpr size_t kUsBlock = 128;

// Carrier indices N (frequency = N * 4312.5 Hz).
constexpr uint8_t kUpstreamCarriers[3]   = {9, 17, 25};   // 38.8125, 73.3125, 107.8125 kHz
constexpr uint8_t kDownstreamCarriers[3] = {40, 56, 64};  // 172.5000, 241.5000, 276.0000 kHz

// HDLC framing octets (ITU-T G.994.1 Section 8).
constexpr uint8_t kHdlcFlag = 0x7E;
constexpr uint8_t kHdlcGalf = 0x81; // Ones-complement of 0x7E

// G.994.1 Message Type codes (Table 5/G.994.1).
enum class MsgType : uint8_t {
    MS     = 0x00, // Mode Select
    MR     = 0x01, // Mode Request
    CL     = 0x02, // Capabilities List
    CLR    = 0x03, // Capabilities List Request
    ACK1   = 0x10, // Acknowledge (1)
    ACK2   = 0x11, // Acknowledge (2)
    NAK_EF = 0x20,
    NAK_NR = 0x21,
    NAK_NS = 0x22,
    NAK_CD = 0x23,
    REQ_MS = 0x34,
    REQ_MR = 0x35,
    REQ_CLR = 0x37,
    Unknown = 0xFF,
};

// G.994.1 Standard Information Field bit positions (ITU-T G.994.1 Table 11).
// SPar(1) Octet 1: bit 4 (0x08) = G.992.2 Annex A/B.
constexpr uint8_t kSPar1_G992_2_AB = 0x08;
// NPar(2) Octet 1 for G.992.2 Annex A/B (Table 11.7):
constexpr uint8_t kNPar2_G992_2_RAck1       = 0x01;
constexpr uint8_t kNPar2_G992_2_RAck2       = 0x02;
constexpr uint8_t kNPar2_G992_2_Dbm         = 0x04;
constexpr uint8_t kNPar2_G992_2_FastRetrain = 0x08;
constexpr uint8_t kNPar2_G992_2_Rs16        = 0x10;

// G.994.1 Handshake state machine states (Section 10).
enum class State : uint8_t {
    Idle = 0,
    // Physical startup (tones / flags)
    R_TonesReq,    // ATU-R sending R-TONES-REQ (16 ms phase-reversed A43 upstream tones)
    C_Tones,       // ATU-C sending C-TONES (unmodulated A43 downstream tones)
    R_Silent1,     // ATU-R silent 50 ms after detecting C-TONES
    R_Tone1,       // ATU-R sending R-TONE1 (unmodulated A43 upstream tones)
    C_Galf1,       // ATU-C sending C-GALF1 (DPSK 0x81)
    R_Flag1,       // ATU-R sending R-FLAG1 (DPSK 0x7E)
    C_Flag1,       // ATU-C sending C-FLAG1 (DPSK 0x7E)
    // Transaction phase (HDLC frames)
    Tx_CLR,        // ATU-R sends CLR, waits for CL
    Tx_CL,         // ATU-C sends CL, waits for ACK1
    Tx_Ack1_CL,    // ATU-R sends ACK(1) for CL, waits for MS
    Tx_MS,         // ATU-C sends MS (G.992.2 Annex A), waits for ACK1
    Tx_Ack1_MS,    // ATU-R sends ACK(1) for MS, then waits for cleardown
    C_Flags2,      // ATU-C cleardown: flags after ACK(1)
    C_Galf2,       // ATU-C cleardown: 4 octets of Galf
    C_Silent2,     // ATU-C cleardown: silence terminating the session
    R_Flags2,      // ATU-R cleardown: flags after ACK(1) / before GALF2
    Complete,      // Handshake succeeded -> enter G.992.2 Initialization
    Failed,        // Timed out or unsupported mode
};

const char* state_name(State s);

// CRC-16-CCITT (ITU-T G.994.1 Section 8.2 / V.42: poly 0x8408 reflected, init 0xFFFF, xorout 0xFFFF).
uint16_t crc16_hdlc(const uint8_t* data, size_t len);

// Build a G.994.1 message payload (before HDLC flags/stuffing/CRC).
// Supports CLR, CL, MS (selecting G.992.2 Annex A), and ACK(1).
size_t build_message(MsgType type, bool supports_g992_2_a, bool supports_rs16,
                     uint8_t* out, size_t max_len, bool select_r_ack1 = false);

struct ParsedMessage {
    MsgType type = MsgType::Unknown;
    uint8_t revision = 0;
    bool supports_g992_2_a = false;
    bool supports_rs16 = false;
    bool supports_r_ack1 = false;
    bool supports_r_ack2 = false;
    bool supports_fast_retrain = false;
    bool is_spldsl_peer = false;
    bool valid = false;
};

// Parse a G.994.1 message payload (after HDLC destuffing & CRC verification).
ParsedMessage parse_message(const uint8_t* data, size_t len);

// HDLC bit-stuffed frame encoder (prepends flags, appends CRC-16, appends trailing flags).
// Produces a packed bit stream (LSB-first per byte) or individual bits in `out_bits` (0 or 1).
size_t hdlc_encode_bits(const uint8_t* payload, size_t payload_len,
                        uint8_t* out_bits, size_t max_bits,
                        size_t leading_flags = 4, size_t trailing_flags = 4);

// Incremental HDLC bit-stream decoder (detects 0x7E flags, 0x81 GALFs, destuffs, verifies CRC-16).
class HdlcDecoder {
public:
    void reset();

    // Feed one demodulated bit (0 or 1). Returns true when a valid CRC-checked frame is complete.
    bool push_bit(uint8_t bit, uint8_t* out_frame, size_t max_len, size_t& out_len);

    uint32_t flag_count() const { return flag_count_; }
    uint32_t galf_count() const { return galf_count_; }
    uint32_t crc_errors() const { return crc_errors_; }

private:
    uint8_t shift_reg_ = 0;
    uint8_t cur_byte_ = 0;
    uint8_t bit_in_byte_ = 0;
    bool escaped_ = false;
    bool escaped_flag_abort_ = false;
    bool in_frame_ = false;
    uint8_t frame_buf_[96] = {};
    size_t frame_len_ = 0;
    uint32_t flag_count_ = 0;
    uint32_t galf_count_ = 0;
    uint32_t crc_errors_ = 0;
};

// Multi-carrier 539.0625-baud DBPSK Modulator for G.994.1 Carrier Set A43.
// Generates Q15 baseband samples at any configured sample rate (1.104 MHz for ATU-C, 552 kHz for ATU-R).
class DpskModulator {
public:
    void init(bool is_atu_c);
    void reset();

    // One carrier period block. Reverse polarity only on a symbol boundary.
    size_t synthesize_block(bool silent, bool phase_flip, int16_t* out_q15, size_t max_samples);

    size_t samples_per_block() const { return samples_per_block_; }

private:
    int16_t waveform_[kDsBlock] = {};
    size_t samples_per_block_ = kDsBlock;
    int8_t polarity_ = 1;          // +1 or -1 (180 deg DPSK state)
};

// Multi-carrier 539.0625-baud DBPSK Demodulator for G.994.1 Carrier Set A43.
class DpskDemodulator {
public:
    void init(bool rx_is_atu_c);
    void reset();

    struct BaudResult {
        bool tone_present = false;
        uint8_t bit = 0;        // 1 = 180 deg phase flip, 0 = 0 deg
        float signal_power = 0.0f;
        float metric = 0.0f;    // Positive = 0 deg (bit 0), negative = 180 deg (bit 1)
    };

    // Correlate one block and deliver one differential decision per eight blocks.
    bool process_block(const int16_t* samples, size_t count, BaudResult& result);

    uint32_t last_power() const { return last_power_; }
    int32_t last_dot() const { return last_dot_; }
    uint32_t last_carrier_power(size_t c) const { return c < 3 ? last_carrier_power_[c] : 0; }
    uint8_t active_phase() const { return static_cast<uint8_t>(active_phase_); }

private:
    int16_t cos_q15_[3][kRxBlock] = {};
    int16_t sin_q15_[3][kRxBlock] = {};
    int32_t history_[kBlocksPerSymbol][6] = {};
    int32_t sum_[6] = {};
    int32_t previous_[kBlocksPerSymbol][6] = {};
    int32_t dot_[kBlocksPerSymbol] = {};
    int32_t power_[kBlocksPerSymbol] = {};
    int32_t score_[kBlocksPerSymbol] = {};
    int32_t carrier_power_[kBlocksPerSymbol][3] = {};
    uint32_t last_power_ = 0;
    int32_t last_dot_ = 0;
    uint32_t last_carrier_power_[3] = {};
    size_t phase_ = 0;
    size_t active_phase_ = 0;
};

// Complete G.994.1 Handshake Controller (runs one DBPSK symbol per step).
class HandshakeSession {
public:
    void init(bool is_atu_c);
    void reset();

    // Advance by one symbol given RX demodulator result.
    // Outputs whether TX should be silent and whether to flip phase (DPSK bit = 1).
    void step_baud(const DpskDemodulator::BaudResult& rx, bool& out_tx_silent, bool& out_tx_phase_flip);

    State state() const { return state_; }
    bool is_complete() const { return state_ == State::Complete; }
    bool negotiated_g992_2_a() const { return negotiated_g992_2_a_; }
    bool negotiated_rs16() const { return negotiated_rs16_; }
    bool negotiated_r_ack1() const { return negotiated_r_ack1_; }
    bool peer_is_spldsl() const { return peer_is_spldsl_; }
    uint32_t bauds_in_state() const { return state_bauds_; }
    uint32_t rx_valid_frames() const { return rx_valid_frames_; }
    uint32_t tx_frames() const { return tx_frames_; }
    uint32_t rx_flag_count() const { return hdlc_.flag_count(); }
    uint32_t rx_galf_count() const { return hdlc_.galf_count(); }
    uint32_t rx_crc_errors() const { return hdlc_.crc_errors(); }

private:
    void enter_state(State next);
    void load_tx_message(MsgType type);
    void load_tx_octet_stream(uint8_t octet);
    bool next_tx_bit();

    bool is_atu_c_ = true;
    State state_ = State::Idle;
    uint32_t ack_tail_ = 0;
    uint32_t cleardown_bauds_ = 0;
    uint32_t state_bauds_ = 0;
    uint32_t total_bauds_ = 0;
    uint32_t tone_detect_bauds_ = 0;
    uint32_t phase_flip_detects_ = 0;
    uint32_t silent_detect_bauds_ = 0;
    uint32_t flag_start_count_ = 0;
    uint32_t galf_start_count_ = 0;
    uint32_t rx_valid_frames_ = 0;
    uint32_t tx_frames_ = 0;
    bool negotiated_g992_2_a_ = false;
    bool negotiated_rs16_ = false;
    bool negotiated_r_ack1_ = false;
    bool peer_supports_r_ack1_ = false;
    bool peer_supports_r_ack2_ = false;
    bool peer_is_spldsl_ = false;
    uint32_t cl_ack_wait_ = 0;
    uint32_t ms_backoff_ = 0;

    HdlcDecoder hdlc_;
    uint8_t tx_bits_[1024] = {};
    size_t tx_bit_len_ = 0;
    size_t tx_bit_pos_ = 0;
    bool tx_repeat_ = false;
};

} // namespace spldsl::g994

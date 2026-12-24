#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"

namespace spldsl {

enum class MacFrameType : uint8_t {
    Dial = 0,      // Master -> Slave handshake beacon
    DialAck = 1,   // Slave -> Master handshake ACK
    Train = 2,     // Master -> Slave training burst (step 0..3)
    TrainAck = 3,  // Slave -> Master training ACK
    Data = 4,      // Showtime synchronous TDD payload (Voice + ARQ Text)
};

struct PendingText {
    uint16_t seq = 0;
    std::vector<uint8_t> data;
    size_t offset = 0;
    size_t last_chunk_len = 0;
    uint8_t frag_idx = 0;
    uint64_t last_sent_us = 0;
    uint8_t retries = 0;
    bool deferred = false;
};

struct VoicePacket {
    uint8_t codec_mode = 0;
    uint8_t seq = 0;
    std::vector<uint8_t> data;
};

// ADSL-style Dialing -> Training -> Showtime MAC + Synchronous TDD + ARQ Text + Voice.
class MacTdd {
public:
    static constexpr uint8_t kTrainingSteps = 4;

    explicit MacTdd(const ModemConfig& cfg = {});

    void set_config(const ModemConfig& cfg);
    const ModemConfig& config() const { return cfg_; }

    void enqueue_text(uint16_t seq, const uint8_t* data, size_t len);
    void enqueue_voice(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len);

    // Build next over-the-wire MAC frame for the current handshake/showtime phase.
    std::vector<uint8_t> build_tx_frame(uint64_t now_us, PhyTier& out_tx_tier);

    // Process a successfully demodulated MAC frame from the wire.
    // Returns true if this frame belongs to our active session and should trigger a Slave reply / Master next-turn.
    bool on_rx_frame(const uint8_t* frame, size_t len, PhyTier rx_tier, float rx_snr_db,
                     uint64_t now_us,
                     const std::function<void(uint16_t seq, const uint8_t*, size_t)>& on_text,
                     const std::function<void(uint16_t seq)>& on_text_ack,
                     const std::function<void(uint8_t mode, uint8_t seq, const uint8_t*, size_t)>& on_voice);

    void on_rx_failure(uint64_t now_us);
    void check_timeout(uint64_t now_us);

    LinkState link_state() const { return link_state_; }
    PhyTier active_tier() const { return cfg_.active_tier; }
    uint8_t session_id() const { return session_id_; }
    uint8_t train_step() const { return train_step_; }
    uint16_t rtt_ms() const { return rtt_ms_; }
    uint32_t tx_frames_total() const { return tx_frames_total_; }
    uint32_t rx_frames_total() const { return rx_frames_total_; }
    uint32_t crc_errors_total() const { return crc_errors_total_; }

private:
    void reset_to_dialing();

    ModemConfig cfg_;
    LinkState link_state_ = LinkState::Dialing;
    uint8_t session_id_ = 1;
    uint8_t train_step_ = 0;

    std::deque<PendingText> text_queue_;
    std::deque<VoicePacket> voice_queue_;
    uint16_t last_rx_text_seq_ = 0xFFFF;
    uint16_t rx_text_seq_ = 0xFFFF;
    uint8_t rx_text_next_frag_ = 0;
    std::vector<uint8_t> rx_text_buf_;
    bool has_pending_text_ack_ = false;
    uint16_t pending_text_ack_seq_ = 0;

    uint64_t last_rx_valid_us_ = 0;
    uint64_t last_ping_sent_us_ = 0;
    uint8_t unanswered_dials_ = 0;
    uint8_t ping_id_ = 0;
    uint8_t last_rx_ping_id_ = 0;
    uint16_t rtt_ms_ = 0;
    uint32_t tx_frames_total_ = 0;
    uint32_t rx_frames_total_ = 0;
    uint32_t crc_errors_total_ = 0;
};

} // namespace spldsl

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/phy_dmt.hpp"

namespace spldsl {

enum class MacFrameType : uint8_t {
    Dial = 0,      // Master -> Slave handshake beacon
    DialAck = 1,   // Slave -> Master handshake ACK
    Train = 2,     // Master -> Slave channel sounding & bit-loading exchange (steps 0..4)
    TrainAck = 3,  // Slave -> Master channel sounding & bit-loading ACK
    Data = 4,      // Showtime synchronous TDD-DMT payload (Voice + ARQ Text)
    BitSwap = 5,   // Master -> Slave atomic Showtime bit-loading update (SRA, robust BPSK)
    BitSwapAck = 6,// Slave -> Master atomic Showtime bit-loading ACK (SRA, robust BPSK)
    NetData = 7,   // Showtime raw 53-byte ATM cell transport (DMT multi-cell or CSS fragmented cell)
};

struct PendingText {
    uint16_t seq = 0;
    uint8_t data[kMaxTextPayload] = {};
    uint8_t len = 0;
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
    uint16_t len = 0;
    uint8_t data[kMaxVoicePayload] = {};
};

template <typename T, size_t Capacity>
class FixedQueue {
public:
    bool empty() const { return count_ == 0; }
    size_t size() const { return count_; }
    void clear() { head_ = tail_ = count_ = 0; }
    T& front() { return buf_[head_]; }
    const T& front() const { return buf_[head_]; }
    void pop_front() {
        if (count_ == 0) return;
        head_ = (head_ + 1) % Capacity;
        --count_;
    }
    T& push_back_slot() {
        if (count_ == Capacity) pop_front();
        T& slot = buf_[tail_];
        tail_ = (tail_ + 1) % Capacity;
        ++count_;
        return slot;
    }

private:
    T buf_[Capacity] = {};
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
};

struct SpeedTestStatus {
    SpeedTestState state = SpeedTestState::Idle;
    uint16_t elapsed_ms = 0;
    uint32_t bytes_acked = 0; // Phase 1 TX bytes acknowledged
    uint32_t bps = 0;         // Phase 1 TX goodput (bps)
    uint32_t rx_bytes = 0;    // Phase 2 RX bytes received
    uint32_t rx_bps = 0;      // Phase 2 RX goodput (bps)
    uint8_t phase = 0;        // 0 = TX, 1 = RX
};

// SPLDSL Offline -> Dialing -> Training (Sounding, Bit-Loading & Verification) -> Showtime MAC.
class MacTdd {
public:
    static constexpr uint8_t kSoundingSteps = 32; // Steps 0..31: wideband channel sounding (trimmed linear NSR)
    static constexpr uint8_t kBitloadStep = 32;   // Step 32: exchange negotiated bit-loading tables + margin
    static constexpr uint8_t kVerifySteps = 6;    // Steps 33..38: bit-loaded PRBS verification bursts
    static constexpr uint8_t kTrainingSteps = kSoundingSteps + 1 + kVerifySteps;
    static constexpr uint8_t kCssTrainingSteps = 2;     // Steps 0..1: quick CSS link verification before Showtime
    static constexpr uint64_t kSpeedTestDurationUs = 12000000; // 12 s total (6 s TX + 6 s RX)
    static constexpr uint64_t kSpeedTestPhaseUs = 6000000;     // 6 s per direction
    static constexpr size_t kAtmCellBytes = 53;

    using RawAtmRxCallback = void (*)(const uint8_t cell[kAtmCellBytes], void* user);
    using RawAtmTxCallback = bool (*)(uint8_t out_cell[kAtmCellBytes], void* user);

    explicit MacTdd(const ModemConfig& cfg = {});

    // Attach optional raw 53-byte ATM cell callbacks for TCP/IP/PPPoE transport in Showtime.
    void set_raw_atm_callbacks(RawAtmRxCallback rx_cb, RawAtmTxCallback tx_cb, void* user = nullptr) {
        raw_atm_rx_cb_ = rx_cb;
        raw_atm_tx_cb_ = tx_cb;
        raw_atm_user_ = user;
    }

    // Returns true if this update reset the session and requires a line reset.
    bool set_config(const ModemConfig& cfg);
    void retrain();
    const ModemConfig& config() const { return cfg_; }

    void enqueue_text(uint16_t seq, const uint8_t* data, size_t len);
    void enqueue_voice(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len);

    // Pico-to-Pico copper wire speedtest (zero BLE traffic in the data path).
    void start_speedtest(uint64_t now_us);
    void stop_speedtest(uint64_t now_us, SpeedTestState reason = SpeedTestState::Stopped);
    SpeedTestStatus speedtest_status(uint64_t now_us);
    bool speedtest_running() const { return st_state_ == SpeedTestState::Running; }

    // Build next over-the-wire MAC frame. Sets `out_use_bitload` = true during Showtime.
    size_t build_tx_frame(uint64_t now_us, bool& out_use_bitload, uint8_t* out_buf, size_t max_len);
    std::vector<uint8_t> build_tx_frame(uint64_t now_us, bool& out_use_bitload);

    // Process a successfully demodulated MAC frame from the wire.
    bool on_rx_frame(const uint8_t* frame, size_t len, const float snr_per_tone_db[kDmtNumTones],
                     uint64_t now_us,
                     const std::function<void(uint16_t seq, const uint8_t*, size_t)>& on_text,
                     const std::function<void(uint16_t seq)>& on_text_ack,
                     const std::function<void(uint8_t mode, uint8_t seq, const uint8_t*, size_t)>& on_voice);

    void on_rx_failure(uint64_t now_us);
    void on_reply_timeout();
    void check_timeout(uint64_t now_us);

    LinkState link_state() const { return link_state_; }
    PhyMode phy_mode() const { return phy_mode_; }

    // Status LED inputs: last link failure and Showtime/data timing.
    // failure_seq increments on every new failure so a display can detect replacements
    // even when the same code repeats. failure_code: 0 = none,
    // 1 = handshake gave up, 2 = training failed, 3 = Showtime dropped within 2 s,
    // 4 = stable Showtime lost.
    uint8_t last_failure_code() const { return last_failure_code_; }
    uint32_t last_failure_seq() const { return failure_seq_; }
    uint64_t last_failure_us() const { return last_failure_us_; }
    uint64_t showtime_since_us() const { return showtime_since_us_; }
    uint64_t last_data_activity_us() const { return last_data_activity_us_; }

    void set_phy_mode(PhyMode mode);
    uint8_t session_id() const { return session_id_; }
    uint8_t train_step() const { return train_step_; }
    uint16_t rtt_ms() const { return rtt_ms_; }
    uint32_t tx_frames_total() const { return tx_frames_total_; }
    uint32_t rx_frames_total() const { return rx_frames_total_; }
    uint32_t crc_errors_total() const { return crc_errors_total_; }
    uint32_t voice_tx_frames_total() const { return voice_tx_frames_total_; }
    uint32_t voice_rx_frames_total() const { return voice_rx_frames_total_; }
    uint32_t voice_drops_total() const { return voice_drops_total_; }

    VoiceCodec active_voice_codec() const { return active_voice_codec_; }
    VoiceCodecPolicy active_voice_codec_policy() const {
        return (cfg_.role == NodeRole::Slave) ? peer_voice_policy_ : cfg_.voice_codec_policy;
    }

    const uint8_t* tx_bits_per_tone() const { return tx_bits_; }
    const uint8_t* rx_bits_per_tone() const { return rx_bits_; }

    uint8_t active_snr_margin_db() const {
        return (cfg_.role == NodeRole::Slave) ? peer_snr_margin_db_ : cfg_.snr_margin_db;
    }
    uint8_t active_max_mod_bits() const {
        return (cfg_.role == NodeRole::Slave) ? peer_max_mod_bits_ : cfg_.max_mod_bits;
    }
    uint32_t active_tone_mask() const {
        return (cfg_.role == NodeRole::Slave) ? peer_tone_mask_ : cfg_.tone_mask;
    }

private:
    // Why the session dropped. Only Timeout drops (and a peer starting a brand-new
    // session while we are in Showtime) are reported as failures; deliberate local
    // resets (retrain, admin/config changes) are not.
    enum class ResetReason : uint8_t {
        Initial,
        Timeout,
        UserRequest,
        NewPeerSession,
    };

    void reset_to_dialing(ResetReason reason, uint64_t now_us);
    void emit_failure(uint8_t code, uint64_t now_us);
    void classify_drop(LinkState prev, ResetReason reason, uint64_t now_us);
    bool showtime_dropped_young(uint64_t now_us) const;
    void accumulate_sounding(const float snr_per_tone_db[kDmtNumTones]);
    void finalize_rx_bit_loading();
    bool propose_bit_swap_rx(uint8_t out_bits[kDmtNumTones], bool emergency);
    VoiceCodec select_auto_voice_codec(uint64_t now_us, bool crc_stress) const;
    bool update_active_voice_codec(uint64_t now_us, bool crc_stress);

    ModemConfig cfg_;
    uint8_t peer_snr_margin_db_ = 4;
    uint8_t peer_max_mod_bits_ = 6;
    uint32_t peer_tone_mask_ = kDefaultToneMask;
    VoiceCodec active_voice_codec_ = VoiceCodec::None;
    VoiceCodec peer_voice_codec_ = VoiceCodec::None;
    VoiceCodecPolicy peer_voice_policy_ = VoiceCodecPolicy::Auto;
    uint64_t last_codec_change_us_ = 0;
    LinkState link_state_ = LinkState::Idle;
    PhyMode phy_mode_ = PhyMode::Dmt;
    uint8_t session_id_ = 1;
    uint8_t train_step_ = 0;

    // Status LED failure tracking (see last_failure_code()).
    bool peer_contact_ = false;          // True once any valid peer frame was received.
    uint8_t last_failure_code_ = 0;
    uint32_t failure_seq_ = 0;
    uint64_t last_failure_us_ = 0;
    uint64_t showtime_since_us_ = 0;     // Showtime entry time (0 when not in Showtime)
    uint64_t last_data_activity_us_ = 0; // Last Showtime payload TX/RX (0 = never)

    // Per-tone bit-loading tables negotiated during Training & updated via Showtime Bit-Swap (SRA).
    uint8_t tx_bits_[kDmtNumTones] = {};
    uint8_t rx_bits_[kDmtNumTones] = {};
    uint8_t pending_rx_bits_[kDmtNumTones] = {};
    uint8_t snr_hist_[kSoundingSteps][kDmtNumTones] = {}; // 0.25 dB Q2 per-tone sounding history
    float showtime_snr_ema_[kDmtNumTones] = {};
    uint8_t snr_samples_ = 0;
    uint8_t train_margin_db_ = 0;
    uint8_t verify_attempts_ = 0;
    uint16_t showtime_rx_since_swap_ = 0;
    uint8_t showtime_crc_streak_ = 0;
    uint8_t missed_replies_ = 0;
    bool peer_requests_swap_ = false;
    bool bit_swap_pending_ = false;
    bool pending_bitswap_ack_ = false;
    uint8_t bit_swap_seq_ = 0;

    FixedQueue<PendingText, 16> text_queue_;
    FixedQueue<VoicePacket, 16> voice_queue_;
    uint16_t last_rx_text_seq_ = 0xFFFF;
    uint16_t rx_text_seq_ = 0xFFFF;
    uint8_t rx_text_next_frag_ = 0;
    uint8_t rx_text_buf_[kMaxTextPayload] = {};
    size_t rx_text_len_ = 0;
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
    uint32_t voice_tx_frames_total_ = 0;
    uint32_t voice_rx_frames_total_ = 0;
    uint32_t voice_drops_total_ = 0;

    // Pico-to-Pico bidirectional wire speedtest state (Phase 1: TX, Phase 2: RX).
    SpeedTestState st_state_ = SpeedTestState::Idle;
    uint64_t st_start_us_ = 0;
    uint64_t st_end_us_ = 0;
    uint32_t st_bytes_acked_ = 0;
    uint32_t st_rx_bytes_ = 0;
    uint8_t st_seq_ = 0;
    uint8_t st_in_flight_seq_ = 0;
    uint16_t st_in_flight_len_ = 0;
    uint8_t st_last_rx_seq_ = 0;
    uint8_t pending_st_ack_seq_ = 0;
    bool peer_requests_st_rx_ = false;

    // Optional raw 53-byte ATM cell transport (supports DMT multi-cell and CSS sub-cell fragmentation).
    RawAtmRxCallback raw_atm_rx_cb_ = nullptr;
    RawAtmTxCallback raw_atm_tx_cb_ = nullptr;
    void* raw_atm_user_ = nullptr;
    uint8_t atm_tx_frag_[kAtmCellBytes] = {};
    uint8_t atm_tx_frag_pos_ = 0;
    uint8_t atm_rx_frag_[kAtmCellBytes] = {};
    uint8_t atm_rx_frag_pos_ = 0;
};

} // namespace spldsl

#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/g992_2_phy.hpp"
#include "spldsl/g994_1.hpp"

namespace spldsl::g992 {

// Detailed ITU-T G.992.2 / G.994.1 initialization and Showtime states.
enum class InitState : uint8_t {
    Offline = 0,
    // Phase 1: ITU-T G.994.1 (G.hs) Handshake
    G994_Handshake,
    // Phase 2: Transceiver Training
    Quiet2,        // C-QUIET2 / R-QUIET2
    Pilot1,        // C-PILOT1 (ATU-C sends tone 64; ATU-R acquires)
    Reverb1,       // C-REVERB1 / R-REVERB1 (AGC, echo canceller training, coarse FEQ)
    Segue1,        // C-SEGUE1 / R-SEGUE1 (10-symbol inverted REVERB boundary)
    // Phase 3: Channel Analysis
    Rates1,        // C-RATES1 / R-RATES1 (rate options)
    Msg1,          // C-MSG1 / R-MSG1 (48-bit config message)
    Medley,        // C-MEDLEY / R-MEDLEY (wideband per-tone SNR estimation)
    Segue2,        // C-SEGUE2 / R-SEGUE2 (10-symbol boundary)
    // Phase 4: Exchange
    Rates2,        // C-RATES2 / R-RATES2 (selected rate option)
    Msg2,          // C-MSG2 / R-MSG2 (48-bit final framing confirmation)
    BitsAndGains,  // C-B&G / R-B&G (per-tone bit-loading & 12-bit fine gains)
    Segue3,        // C-SEGUE3 / R-SEGUE3 (10-symbol Showtime entry boundary)
    // Phase 5: Showtime (69-symbol superframes, RS FEC, ATM TC)
    Showtime,
};

const char* init_state_name(InitState s);

// User-plane ATM PVC (VPI=0, VCI=35) sub-frame types carried inside 48-byte ATM payloads
// for Pico-to-Pico CLI text/ping/speedtest (ignored as standard user PVC by a Cisco 877).
//
// Text cells fragment long CLI messages across cells (kMaxTextPayload = 64 bytes needs two
// 42-byte fragments). Payload layout:
//   Text    : [tag][seq_lo][seq_hi][frag_len][nfrag][data...]
//             seq carries the message id in bits 0..8 and the fragment index in bits 9..10.
//   TextAck : [tag][seq_lo][seq_hi] (message id, fragments stripped)
//   PingReq/PingReply : [tag][id]
//   SpeedData : [tag][tx_bytes_lo] (bulk filler; receiver counts payload bytes)
//   SpeedCtl : [tag][action: 0=stop, 1=start] (coordinates a peer-run bandwidth test)
enum class AtmUserTag : uint8_t {
    Text      = 0x01,
    TextAck   = 0x02,
    PingReq   = 0x03,
    PingReply = 0x04,
    SpeedData = 0x05,
    SpeedCtl  = 0x06,
};

struct G992Config {
    bool is_atu_c = true;            // true = ATU-C (RP2350 Master), false = ATU-R (RP2350 Slave)
    // Optional caller-owned storage for one period of the narrow-band training signal.
    int16_t* medley_cache = nullptr;
    size_t medley_capacity = 0;
    bool rx_414k = false;            // true on Pico hardware: 414 kHz 96-pt Zone-1 FDD
    bool admin_up = true;
    uint8_t target_snr_margin_db = 6; // ITU-T G.992.2 default target margin = 6 dB
    uint8_t max_bits_per_tone = 6;    // Max QAM bits/tone (2..8; default 6 = 64-QAM)
    uint8_t rs_parity_bytes = 4;      // Reed-Solomon parity bytes per codeword (0, 2, 4, 8, 16)
    bool echo_cancel_enabled = true;  // Frequency-domain echo cancellation for simultaneous FDD
    uint32_t speedtest_duration_us = 12000000; // Wire bandwidth test duration (12 s default; shortened in tests)
};

struct G992Telemetry {
    InitState init_state = InitState::Offline;
    g994::State g994_state = g994::State::Idle;
    LinkState link_state = LinkState::Idle;
    bool is_atu_c = true;
    uint32_t tx_bitrate_bps = 0;      // Negotiated Showtime TX payload bitrate (bps)
    uint32_t rx_bitrate_bps = 0;      // Negotiated Showtime RX payload bitrate (bps)
    uint8_t tx_active_tones = 0;
    uint8_t rx_active_tones = 0;
    uint8_t max_mod_bits = 0;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f;
    uint32_t superframes_tx = 0;
    uint32_t superframes_rx = 0;
    uint32_t crc8_errors = 0;
    uint32_t rs_corrected_bytes = 0;
    uint32_t rs_uncorrectable = 0;
    uint32_t atm_rx_cells = 0;
    uint32_t atm_idle_cells = 0;
    uint32_t atm_hec_errors = 0;
    bool atm_sync = false;
    uint8_t bits_tx[kDsNumTones] = {};
    uint8_t bits_rx[kDsNumTones] = {};
    uint8_t snr_per_tone_q2[kDsNumTones] = {}; // 0.25 dB units
};

// Callback for decoded user-plane packets (compatible with SPLDSL CLI/SerialConsole host packets).
using HostRxCallback = void (*)(const uint8_t* data, size_t len, void* user);

// Experimental A43 and G.lite full-duplex transceiver.
//
// Operates in two sample-synchronous phases:
// 1. G.994.1 Handshake: step_g994_block() called every 1/4312.5 seconds.
// 2. G.992.2 DMT Init & Showtime: step_dmt_symbol() called every 246.377 us (4058.8235 sym/s).
class G992Modem {
public:
    void init(const G992Config& cfg, HostRxCallback rx_cb = nullptr, void* rx_user = nullptr);
    void reset();
    void retrain();
    void set_config(const G992Config& cfg);
    const G992Config& config() const { return cfg_; }

    // True while in G.994.1 (539.0625 baud DPSK) phase; false when in G.992.2 DMT phase (or Offline).
    bool in_g994_phase() const { return state_ == InitState::G994_Handshake; }
    bool is_showtime() const { return state_ == InitState::Showtime; }
    InitState state() const { return state_; }
    InitState tx_state() const { return tx_state_; }
    InitState rx_state() const { return rx_state_; }

    // One eighth of an A43 symbol. RX 103 samples, TX 256 (C) or 128 (R).
    size_t step_g994_block(const int16_t* rx_samples, size_t rx_count,
                          int16_t* out_tx_q15, size_t max_tx);

    // --- Phase 2..5: G.992.2 DMT (246.377 us per DMT symbol) ---
    // RX takes 102 samples at 414 kHz, 68 at 276 kHz or 272 at 1.104 MHz.
    // `out_tx_q15`: writes 272 samples @ 1.104 MHz (ATU-C DS) OR 68 samples @ 276 kHz (ATU-R US).
    size_t step_dmt_symbol(const int16_t* rx_samples, size_t rx_count,
                           int16_t* out_tx_q15, size_t max_tx);

    // Host/CLI TX commands (text, ping, speedtest, config).
    void on_host_tx_write(const uint8_t* data, size_t len, uint64_t now_us = 0);

    // Time-driven housekeeping for the host-facing services (ARQ text retransmissions and
    // bandwidth-test duration/reporting). Call once per Core 1 loop iteration with a
    // monotonic microsecond clock; it never touches the real-time symbol path.
    void tick(uint64_t now_us);

    // Queue a user ATM cell payload (48 bytes) on VPI=0, VCI=35.
    bool enqueue_user_cell(const uint8_t payload[kAtmPayloadBytes]);

    // Process one complete 53-byte ATM cell from the user PVC. The production Showtime RX
    // path calls this from decode_showtime_symbol(); it is public so native tests can
    // exercise ARQ duplicate handling and re-ACK behaviour without a full wire simulation.
    void handle_rx_atm_cell(const uint8_t cell[kAtmCellBytes]);

    // User-cell TX queue observation/drain. The Showtime TX scheduler drains the queue
    // internally; these accessors let tests count queued ACK cells and simulate cell loss.
    size_t pending_user_cells() const;
    bool take_user_cell(uint8_t out_payload[kAtmPayloadBytes]);

    SpeedTestState speedtest_state() const { return speedtest_state_; }

    // User-cell queue capacity (usable depth is one less; the ring distinguishes full/empty
    // by sacrificing one slot). Exposed so tests can saturate the peer's ACK path.
    static constexpr size_t kUserCellQueueDepth = 8;

    // Populate telemetry snapshot (both native G992Telemetry and legacy StatsSnapshot for SerialConsole).
    G992Telemetry telemetry() const;
    StatsSnapshot to_stats_snapshot() const;

    // Access negotiated tables for inspection/testing.
    const uint8_t* tx_bits_table() const { return bits_tx_; }
    const uint8_t* rx_bits_table() const { return bits_rx_; }
    const g994::HandshakeSession& g994_session() const { return g994_session_; }

    // Description of the receive band that to_stats_snapshot() packs into StatsSnapshot
    // slots 0..num_tones-1, so slot i corresponds to G.992.2 tone (first_tone + i).
    // Tone spacing is sample_rate_hz / fft_n, which is 4312.5 Hz on both profiles.
    struct RxBand {
        uint32_t sample_rate_hz = 0;
        uint32_t fft_n = 0;
        uint16_t first_tone = 0;
        uint16_t num_tones = 0;
        uint16_t pilot_tone = 0;
    };
    RxBand rx_band() const;

    // Sampling-clock offset in ppm measured from the MEDLEY phase slope. Returns 0.0
    // until an estimate exists (before MEDLEY completes, or on the non-414 kHz profile),
    // so callers must not present that as a measurement.
    float clock_drift_ppm() const;

    uint32_t diag_cp_offset = 0;

private:
    void enter_tx_state(InitState next);
    void enter_rx_state(InitState next);
    void update_overall_state();
    void build_reverb_patterns();
    void load_init_msg_bits(const uint8_t* bytes, size_t num_bits);
    void build_rates1_msg(uint8_t* out, size_t& out_bits) const;
    void build_msg1(uint8_t* out, size_t& out_bits) const;
    void build_rates2_msg(uint8_t* out, size_t& out_bits) const;
    void build_msg2(uint8_t* out, size_t& out_bits) const;
    void build_bg_msg(uint8_t* out, size_t& out_bits) const;
    void parse_bg_msg(const uint8_t* bits, size_t num_bits);
    void compute_rx_bit_loading();

    // DMT symbol TX & RX helpers
    void synthesize_dmt_tx(const ComplexF* tones, bool with_cp, int16_t* out_tx);
    void analyze_dmt_rx(const int16_t* rx_samples, size_t rx_count, bool with_cp,
                        ComplexF* out_tones);
    void encode_showtime_symbol(ComplexF* tones);
    void decode_showtime_symbol(const ComplexF* rx_tones);

    // TX/RX band helpers (abstracts ATU-C vs ATU-R symmetry)
    size_t tx_num_tones() const { return cfg_.is_atu_c ? kDsNumTones : kUsNumTones; }
    size_t tx_first_tone() const {
        if (!cfg_.is_atu_c) return kUsFirstTone;
        return (cfg_.rx_414k && g994_session_.peer_is_spldsl()) ? kRx414DsFirstTone : kDsFirstTone;
    }
    size_t tx_last_tone() const {
        if (!cfg_.is_atu_c) return cfg_.rx_414k && g994_session_.peer_is_spldsl() ? kRx414UsLastTone : kUsLastTone;
        return (cfg_.rx_414k && g994_session_.peer_is_spldsl()) ? kRx414DsLastTone : kDsLastTone;
    }
    size_t tx_pilot_tone() const { return cfg_.is_atu_c ? kDsPilotTone : kUsPilotTone; }

    size_t rx_num_tones() const { return cfg_.is_atu_c ? kUsNumTones : kDsNumTones; }
    size_t rx_first_tone() const {
        if (cfg_.is_atu_c) return kUsFirstTone;
        return cfg_.rx_414k ? kRx414DsFirstTone : kDsFirstTone;
    }
    size_t rx_last_tone() const {
        if (cfg_.is_atu_c) return cfg_.rx_414k && g994_session_.peer_is_spldsl() ? kRx414UsLastTone : kUsLastTone;
        if (cfg_.rx_414k) return kRx414DsLastTone;
        return kDsLastTone;
    }
    size_t rx_pilot_tone() const { return cfg_.is_atu_c ? kUsPilotTone : kDsPilotTone; }
    size_t rx_sym_len() const { return cfg_.rx_414k ? kRx414SymLen : kUsSymLen; }

    G992Config cfg_{};
    HostRxCallback rx_cb_ = nullptr;
    void* rx_user_ = nullptr;

    InitState state_ = InitState::Offline;
    InitState tx_state_ = InitState::Offline;
    InitState rx_state_ = InitState::Offline;
    uint32_t tx_syms_ = 0;
    uint32_t rx_syms_ = 0;
    bool rx_feq_valid_ = false;
    bool rx_bits_ready_ = false;
    bool tx_bits_ready_ = false;

    bool handshake_silent_ = true;
    // Phase 1: G.994.1
    g994::DpskModulator g994_mod_;
    g994::DpskDemodulator g994_demod_;
    g994::HandshakeSession g994_session_;

    // DMT DSP state
    ComplexF reverb_tx_[kDsNumTones] = {};
    ComplexF reverb_rx_[kDsNumTones] = {};
    int16_t last_tx_276k_[kUsSymLen] = {}; // Decimated local TX for time-domain echo cancellation
    int16_t last_tx_full_[kDsSymLen] = {}; // Full-rate local TX (used if RX is 1.104 MHz)
    int16_t pilot_wave_[kDsSymLen] = {};
    bool cached_medley_ = false;
    int16_t reverb_wave_[kDsSymLen] = {};
    int16_t reverb_reference_[kRx414FftN] = {};
    ComplexF timing_ref_[kRx414NumTones] = {};
    ComplexF sample_phase_[kRx414NumTones] = {};
    float drift_per_symbol_ = 0;
    float timing_error_ = 0;
    int32_t best_reverb_corr_ = 0;
    int16_t fir_hist_[10] = {};            // 11-tap band-split FIR state for 414 kHz Zone-1 FDD
    int16_t rx_hist_[kRx414SymLen * 2] = {};  // 2-symbol RX sliding window for CP alignment (68 or 102)
    int64_t cp_corr_acc_[kUsSymLen] = {};  // CP autocorrelation accumulator for offsets 1..rx_sym_len
    size_t rx_sym_offset_ = kUsSymLen;        // Aligned symbol start in rx_hist_ (rx_sym_len = current symbol)
    bool medley_slip_one_ = false;
    ComplexF feq_[kDsNumTones] = {};       // 1-tap FEQ used during init (matched filter for REVERB/SEGUE/MSG)
    ComplexF feq_showtime_[kDsNumTones] = {}; // Alias-free 1-tap FEQ learned from MEDLEY for Showtime
    ComplexF h_est_[kDsNumTones] = {};     // Estimated channel H[k]
    ComplexF medley_h_acc_[kDsNumTones] = {}; // Orthogonal PRBS channel accumulator during MEDLEY
    float snr_acc_sig_[kDsNumTones] = {};
    float snr_acc_err_[kDsNumTones] = {};
    float snr_db_tone_[kDsNumTones] = {};
    uint32_t medley_syms_rx_ = 0;
    uint32_t medley_sym_idx_tx_ = 0;
    // The 9-bit PRBS repeats after 511 QAM pairs. Index the active
    // bins directly while preserving the full-band phase progression.
    ComplexF medley_pattern_[511] = {};
    size_t medley_tx_pos_ = 0;
    size_t medley_rx_pos_ = 0;
    TimeEchoCanceller tdec_;

    // Initialization message TX/RX bit buffers (1 bit/DMT symbol repetition across active tones)
    static constexpr size_t kMaxInitMsgBits = 512; // SPLDSL compact bit allocation, 128 nibbles
    uint8_t init_tx_bits_[kMaxInitMsgBits] = {};
    size_t init_tx_len_ = 0;
    size_t init_tx_pos_ = 0;
    uint8_t init_rx_bits_[kMaxInitMsgBits] = {};
    size_t init_rx_len_ = 0;
    uint32_t segue_detect_count_ = 0;
    uint32_t pilot_detect_count_ = 0;

    // Negotiated Showtime bit-loading & gains
    uint8_t bits_tx_[kDsNumTones] = {};
    uint8_t bits_rx_[kDsNumTones] = {};
    uint16_t gain_tx_[kDsNumTones] = {};
    uint16_t gain_rx_[kDsNumTones] = {};
    size_t tx_bytes_per_sym_ = 0;
    size_t rx_bytes_per_sym_ = 0;
    uint8_t rs_r_ = 4;

    // Showtime framing, RS FEC, scrambler, and ATM TC
    uint8_t sf_sym_tx_ = 0; // 0..68 (68 = sync symbol)
    uint8_t sf_sym_rx_ = 0;
    ShowtimeScrambler23 tx_scram_;
    ShowtimeScrambler23 rx_scram_;
    uint8_t tx_crc8_ = 0;
    uint8_t rx_crc8_ = 0;
    AtmScrambler43 atm_tx_scram_;
    AtmCellDelineator atm_rx_delin_;

    // Byte-stream FIFOs bridging ATM 53-byte cells <-> DMT symbols
    uint8_t tx_atm_cell_[kAtmCellBytes] = {};
    size_t tx_atm_pos_ = kAtmCellBytes;

    // Small user cell ring buffer (8 cells = 384 user bytes)
    uint8_t user_tx_q_[kUserCellQueueDepth][kAtmPayloadBytes] = {};
    size_t user_tx_head_ = 0;
    size_t user_tx_tail_ = 0;
    size_t user_tx_count_ = 0;

    // --- Reliable CLI text (ARQ) over the user PVC ---
    // Messages of up to kMaxTextPayload (64) bytes are fragmented into ATM text cells of
    // kTextFragBytes (42) payload bytes. The sender keeps one message in flight and waits
    // for the peer's TextAck; unacknowledged messages are retransmitted up to
    // kTextArqMaxRetries times, then reported to the host as BleMsgType::TextFail. The
    // receiver reassembles fragments in order, delivers each message once and re-ACKs
    // duplicates (delivery is at-least-once across retrains).
    static constexpr size_t kTextFragBytes = 42;             // 48B ATM payload - [tag][seq:2][len][nfrag] header (+1B pad)
    static constexpr size_t kTextMaxFrags = (kMaxTextPayload + kTextFragBytes - 1) / kTextFragBytes;
    static constexpr uint64_t kTextArqRetryUs = 150000;      // ~9 Showtime superframes (17 ms each)
    static constexpr uint8_t kTextArqMaxRetries = 4;         // bounded: 5 attempts total
    static constexpr size_t kTextQDepth = 4;
    struct ArqText {
        uint16_t seq = 0;
        uint8_t len = 0;
        uint8_t nfrag = 0;
        uint8_t data[kMaxTextPayload] = {};
    };
    ArqText text_q_[kTextQDepth] = {};
    size_t text_q_head_ = 0;
    size_t text_q_tail_ = 0;
    size_t text_q_count_ = 0;
    ArqText arq_inflight_{};
    bool arq_inflight_active_ = false;
    uint8_t arq_retries_ = 0;
    uint64_t arq_deadline_us_ = 0;
    // Receiver reassembly state (one message at a time; out-of-order fragments are dropped
    // and recovered by the sender's bounded retransmissions).
    uint8_t rx_text_buf_[kMaxTextPayload] = {};
    size_t rx_text_len_ = 0;
    uint8_t rx_text_next_frag_ = 0;
    uint16_t rx_text_seq_ = 0xFFFF;
    uint16_t last_rx_text_seq_ = 0xFFFF;

    void arq_send_inflight_cells();
    void arq_clear_inflight(bool requeue);

    // Telemetry & link-loss tracking
    uint32_t sf_tx_total_ = 0;
    uint32_t unsynced_frames_ = 0;
    uint32_t sf_rx_total_ = 0;
    uint32_t crc8_errors_ = 0;
    uint32_t rs_corrected_ = 0;
    uint32_t rs_uncorr_ = 0;
    uint32_t los_syms_ = 0;
    float avg_snr_db_ = 0.0f;
    float avg_atten_db_ = 0.0f;
    int8_t last_scope_[kScopeSamples] = {};
    uint8_t last_spectrum_[kSpectrumBins] = {};
    uint16_t last_ping_id_ = 0;
    // --- Wire bandwidth test (full-duplex: both directions run for the whole duration) ---
    // The initiator also sends a SpeedCtl(start) cell so the peer runs its side; both ends
    // report Running progress and a terminal Complete/NoAcks/Stopped/LinkLost status to
    // their consoles via BleMsgType::SpeedTest packets.
    static constexpr uint64_t kSpeedTestReportUs = 500000; // progress report interval
    SpeedTestState speedtest_state_ = SpeedTestState::Idle;
    uint64_t speedtest_start_us_ = 0;
    uint64_t speedtest_end_us_ = 0;    // timestamp the running test stopped (terminal states)
    uint64_t speedtest_last_report_us_ = 0;
    uint8_t speedtest_rereports_ = 0; // bounded re-report after a terminal state (ring-buffer loss)
    bool speedtest_peer_start_ = false; // SpeedCtl cell received; started by tick() with a timestamp
    bool speedtest_peer_stop_ = false;
    bool speedtest_link_lost_ = false;  // set by reset() while Running; reported by tick()
    uint32_t speedtest_tx_bytes_ = 0;
    uint32_t speedtest_rx_bytes_ = 0;

    void speedtest_report(uint64_t now_us, SpeedTestState state);
    void speedtest_begin(uint64_t now_us);
};

} // namespace spldsl::g992

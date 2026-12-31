#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/g992_2_phy.hpp"
#include "spldsl/g994_1.hpp"
#include "spldsl/config.hpp"

namespace spldsl::g992 {

// Detailed ITU-T G.992.2 initialization states.  Transmit and receive progress
// independently so the full-duplex state timeline can be tracked by telemetry.
enum class InitState : uint8_t {
    Offline = 0,
    G994_Handshake,
    Quiet2,
    Pilot1,
    Pilot1A,
    Quiet3A,
    Reverb1,
    Pilot2,
    Ect,
    Reverb2,
    Quiet5,
    Pilot3,
    Reverb3,
    Segue1,
    Rates1,
    Crc1,
    Msg1,
    Crc2,
    Medley,
    Reverb4,
    Segue2,
    RatesRA,
    CrcRA1,
    MsgRA,
    CrcRA2,
    ReverbRA,
    Msg2,
    Crc3,
    Rates2,
    Crc4,
    BG,
    Crc5,
    Reverb5,
    Reverb6,
    SegueRA,
    Segue3,
    Segue4,
    Segue5,
    Showtime,
};

const char* init_state_name(InitState s);

// User-plane ATM PVC (VPI=0, VCI=35) sub-frame types carried inside 48-byte ATM payloads.
enum class AtmUserTag : uint8_t {
    Text      = 0x01,
    TextAck   = 0x02,
    PingReq   = 0x03,
    PingReply = 0x04,
    SpeedData = 0x05,
    SpeedCtl  = 0x06,
};

enum class DropReason : uint8_t {
    None = 0,
    SyncLoss = 1,
    AtmNoSync = 2,
    InitTimeout = 3,
    BadParams = 4,
    UserRetrain = 5,
};

const char* drop_reason_name(DropReason r);

struct G992Config {
    bool is_atu_c = true;
    int16_t* medley_cache = nullptr;
    int8_t* medley_cache_i8 = nullptr;
    size_t medley_capacity = 0;
    bool rx_414k = false;
    bool tx_552k = false; // 2x oversampled ATU-R TX (552 kHz, 128-pt IFFT) to eliminate 276 kHz image
    bool admin_up = true;
    uint8_t target_snr_margin_db = 6;
    uint8_t max_bits_per_tone = 6;
    uint8_t rs_parity_bytes = 4;
    bool echo_cancel_enabled = true;
    uint32_t speedtest_duration_us = 12000000;
};

struct G992Telemetry {
    InitState init_state = InitState::Offline;
    g994::State g994_state = g994::State::Idle;
    LinkState link_state = LinkState::Idle;
    bool is_atu_c = true;
    bool narrow_profile = false;
    uint32_t tx_bitrate_bps = 0;
    uint32_t rx_bitrate_bps = 0;
    uint8_t tx_active_tones = 0;
    uint8_t rx_active_tones = 0;
    uint8_t max_mod_bits = 0;
    uint8_t k_tx = 0;
    uint8_t r_tx = 0;
    uint8_t k_rx = 0;
    uint8_t r_rx = 0;
    uint16_t bits_per_sym_tx = 0;
    uint16_t bits_per_sym_rx = 0;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f;
    uint8_t peer_att_db = 0;
    uint8_t peer_margin_db = 0;
    uint32_t superframes_tx = 0;
    uint32_t superframes_rx = 0;
    uint32_t crc8_errors = 0;
    uint32_t rs_corrected_bytes = 0;
    uint32_t rs_uncorrectable = 0;
    uint32_t atm_rx_cells = 0;
    uint32_t atm_idle_cells = 0;
    uint32_t atm_hec_errors = 0;
    bool atm_sync = false;
    uint32_t rx_sync_fails = 0;
    DropReason last_drop_reason = DropReason::None;
    uint8_t bits_tx[kDsNumTones] = {};
    uint8_t bits_rx[kDsNumTones] = {};
    uint8_t snr_per_tone_q2[kDsNumTones] = {};
};

using HostRxCallback = void (*)(const uint8_t* data, size_t len, void* user);
using RawAtmRxCallback = void (*)(const uint8_t cell[kAtmCellBytes], void* user);
using RawAtmTxCallback = bool (*)(uint8_t out_cell[kAtmCellBytes], void* user);

class G992Modem {
public:
    void init(const G992Config& cfg, HostRxCallback rx_cb = nullptr, void* rx_user = nullptr);
    void set_raw_atm_callbacks(RawAtmRxCallback rx_cb, RawAtmTxCallback tx_cb, void* user = nullptr) {
        raw_atm_rx_cb_ = rx_cb;
        raw_atm_tx_cb_ = tx_cb;
        raw_atm_user_ = user;
    }
    void reset();
    void retrain();
    void set_config(const G992Config& cfg);
    const G992Config& config() const { return cfg_; }

    bool in_g994_phase() const { return state_ == InitState::G994_Handshake; }
    bool is_showtime() const { return state_ == InitState::Showtime; }
    InitState state() const { return state_; }
    InitState tx_state() const { return tx_state_; }
    InitState rx_state() const { return rx_state_; }

    // Current DMT symbol sample counts.  These change when the cyclic prefix is
    // introduced (C-RATES1 on downstream, R-REVERB3 on upstream).
    size_t tx_symbol_samples() const;
    size_t rx_symbol_samples() const;
    bool tx_uses_cp() const { return tx_cp_; }
    bool rx_uses_cp() const { return rx_cp_; }

    size_t step_g994_block(const int16_t* rx_samples, size_t rx_count,
                          int16_t* out_tx_q15, size_t max_tx);
    size_t step_dmt_symbol(const int16_t* rx_samples, size_t rx_count,
                           int16_t* out_tx_q15, size_t max_tx);
    // Provide a hardware-aligned 414 kHz local TX echo reference for the next
    // step_dmt_symbol() call. When supplied by the HAL, TX caches stay active
    // and internal TX->414 kHz resampling is bypassed.
    void set_echo_reference(const int16_t* tx_414, size_t count);
    void set_profile_clock(uint64_t (*now_us_fn)()) { prof_now_us_ = now_us_fn; }
    uint32_t prof_us(size_t idx) const { return idx < 4 ? prof_us_[idx] : 0; }
    bool uses_echo_canceller() const {
        return cfg_.echo_cancel_enabled && !(cfg_.is_atu_c && cfg_.rx_414k && !narrow_profile());
    }
    uint8_t init_crc_pass() const { return init_crc_pass_; }
    uint8_t init_crc_fail() const { return init_crc_fail_; }
    uint16_t diag_bits_tx() const { return bits_per_sym_tx_; }
    uint16_t diag_bits_rx() const { return bits_per_sym_rx_; }
    float diag_corr() const { return diag_corr_; }
    uint32_t diag_preamble_ok() const { return diag_preamble_ok_; }
    uint32_t diag_rms_pre() const { return diag_rms_pre_; }
    uint32_t diag_rms_post() const { return diag_rms_post_; }
    int8_t diag_echo_lag() const { return diag_echo_lag_; }
    uint16_t diag_echo_rms() const { return diag_echo_rms_; }

    // Status LED and auto-mode probing hooks
    uint64_t showtime_since_us() const { return showtime_since_us_; }
    uint8_t last_failure_code() const { return last_failure_code_; }
    uint32_t last_failure_seq() const { return last_failure_seq_; }
    uint64_t last_data_activity_us() const { return last_data_activity_us_; }
    DropReason last_drop_reason() const { return last_drop_reason_; }
    bool has_peer_activity() const;

    void on_host_tx_write(const uint8_t* data, size_t len, uint64_t now_us = 0);
    void tick(uint64_t now_us);
    bool enqueue_user_cell(const uint8_t payload[kAtmPayloadBytes]);
    void handle_rx_atm_cell(const uint8_t cell[kAtmCellBytes]);
    size_t pending_user_cells() const;
    bool take_user_cell(uint8_t out_payload[kAtmPayloadBytes]);
    SpeedTestState speedtest_state() const { return speedtest_state_; }

    static constexpr size_t kUserCellQueueDepth = 8;

    G992Telemetry telemetry() const;
    StatsSnapshot to_stats_snapshot() const;
    StatsSnapshot to_stats_snapshot(const G992Telemetry& t) const;
    const uint8_t* tx_bits_table() const { return bits_tx_; }
    const uint8_t* rx_bits_table() const { return bits_rx_; }
    const g994::HandshakeSession& g994_session() const { return g994_session_; }
    const g994::DpskDemodulator& g994_demod() const { return g994_demod_; }
    const TimeEchoCanceller& tdec() const { return tdec_; }

    struct RxBand {
        uint32_t sample_rate_hz = 0;
        uint32_t fft_n = 0;
        uint16_t first_tone = 0;
        uint16_t num_tones = 0;
        uint16_t pilot_tone = 0;
    };
    RxBand rx_band() const;
    float clock_drift_ppm() const;
    uint32_t diag_cp_offset = 0;

private:
    enum class CPhase : uint8_t {
        None = 0,
        WaitReverb1, Reverb1, Quiet3, Ect, Reverb2, WaitSegue1, Segue1, Reverb3,
        Segue2, MsgRates1, Medley, Reverb4, Segue3, MsgRA, ReverbRA, SegueRA,
        Msg2, Reverb5, Segue4, BG, Reverb6, Segue5, Showtime
    };
    enum class RPhase : uint8_t {
        None = 0,
        WaitPilot, Quiet2, Reverb1, Quiet3, Ect, Reverb2, Segue1, Reverb3, Segue2,
        MsgRates1, Medley, Reverb4, Segue3, MsgRA, ReverbRA, ReverbRAHold,
        SegueRA, Msg2, Reverb5, Reverb5Hold, Segue4, BG, Reverb6, Segue5, Showtime
    };

    struct RateOption {
        uint8_t ds_bi = 2;
        uint8_t us_bi = 1;
        uint8_t r_ds = 4, s_ds = 1, i_ds = 1;
        uint8_t r_us = 4, s_us = 1, i_us = 1;
    };

    void enter_tx_state(InitState next);
    void enter_rx_state(InitState next);
    void update_overall_state();
    void build_reverb_patterns();
    void precompute_medley_cache();
    void precompute_qpsk_ds_cache();
    void build_rate_options();
    void reset_showtime_state();
    void init_rx_frontend();
    void analyze_rx(const int16_t* rx_samples, size_t rx_count, ComplexF* out_tones);
    void process_rx_414_cp_window(ComplexF* out_tones);
    void synthesize_dmt_tx(const ComplexF* tones, int16_t* out_tx);
    void train_reverb(const ComplexF* rx_tones, float alpha, bool invert = false);
    float sync_correlation(const ComplexF* rx_tones, bool use_feq) const;
    uint8_t demod_sync_bit(const ComplexF* rx_tones) const;
    uint8_t demod_qpsk_byte_ds(const ComplexF* rx_tones);
    uint8_t demod_qpsk_byte_us(const ComplexF* rx_tones);
    void modulate_qpsk_byte_ds(uint8_t byte, ComplexF* tones) const;
    void modulate_qpsk_byte_us(uint8_t byte, ComplexF* tones) const;
    void compute_snr_block(const ComplexF* rx_tones, uint32_t medley_index, bool downstream);
    void finish_medley_snr(bool downstream);
    void reset_timing_corrector();
    void update_drift_step();
    void update_medley_drift(uint32_t span, bool refine);
    void allocate_bits(const float* snr_db, size_t first, size_t last,
                       size_t pilot, uint8_t max_bits, size_t target_bits,
                       uint8_t* bits_out, uint16_t* gain_out, size_t* active_tones,
                       uint8_t* max_mod = nullptr) const;
    void parse_c_rates(const uint8_t* data, RateOption out[4]) const;
    void build_c_rates(uint8_t out[120]) const;
    void build_r_rates1(uint8_t out[44]) const;
    void build_msg1_bits(uint8_t bits[48]) const;
    void build_c_msg1_bits(uint8_t bits[48]) const;
    void build_r_msg1_bits(uint8_t bits[48]) const;
    void parse_bg_upstream(const uint8_t* bytes);
    void build_bg_upstream(uint8_t* bytes);
    void parse_bg_downstream(const uint8_t* bytes);
    void build_bg_downstream(uint8_t* bytes);
    void apply_final_showtime_params();
    void encode_showtime_symbol(ComplexF* tones);
    void encode_showtime_symbol_ds_fast(int16_t* out_tx_q15);
    void decode_showtime_symbol(const ComplexF* rx_tones);
    void build_showtime_sync_expected();
    uint8_t next_bearer_byte();
    uint8_t sync_byte_for_df(uint8_t df) const;
    void process_atu_c_rx(const ComplexF* rx_tones);
    void process_atu_r_rx(const ComplexF* rx_tones);
    void step_atu_c_tx(ComplexF* tx_tones);
    void step_atu_r_tx(ComplexF* tx_tones);

    // DMT band helpers
    bool narrow_profile() const { return cfg_.rx_414k && g994_session_.peer_is_spldsl(); }
    size_t tx_num_tones() const { return cfg_.is_atu_c ? kDsNumTones : kUsNumTones; }
    size_t tx_first_tone() const {
        if (!cfg_.is_atu_c) return narrow_profile() ? kUsFirstTone : kUsFirstTone;
        return narrow_profile() ? kRx414DsFirstTone : kDsFirstTone;
    }
    size_t tx_last_tone() const {
        if (!cfg_.is_atu_c) return narrow_profile() ? kRx414UsLastTone : kUsLastTone;
        return narrow_profile() ? kRx414DsLastTone : kDsLastTone;
    }
    size_t tx_pilot_tone() const { return cfg_.is_atu_c ? kDsPilotTone : kNoPilotTone; }
    size_t rx_num_tones() const { return cfg_.is_atu_c ? kUsNumTones : kDsNumTones; }
    size_t rx_first_tone() const {
        if (cfg_.is_atu_c) return kUsFirstTone;
        return narrow_profile() ? kRx414DsFirstTone : kDsFirstTone;
    }
    size_t rx_last_tone() const {
        if (cfg_.is_atu_c) return narrow_profile() ? kRx414UsLastTone : kUsLastTone;
        return narrow_profile() ? kRx414DsLastTone : kDsLastTone;
    }
    size_t rx_pilot_tone() const { return cfg_.is_atu_c ? kNoPilotTone : kDsPilotTone; }
    bool rate_uses_cp(InitState st) const;
    uint16_t effective_r(bool downstream, uint8_t opt) const;

    G992Config cfg_{};
    HostRxCallback rx_cb_ = nullptr;
    void* rx_user_ = nullptr;

    InitState state_ = InitState::Offline;
    InitState tx_state_ = InitState::Offline;
    InitState rx_state_ = InitState::Offline;
    bool tx_cp_ = false;
    bool rx_cp_ = false;

    // G.994.1
    g994::DpskModulator g994_mod_;
    g994::DpskDemodulator g994_demod_;
    g994::HandshakeSession g994_session_;
    int16_t tx_cache_[kDsSymLen] = {};
    int16_t reverb_cache_[4][kDsSymLen] = {};
    bool reverb_cache_valid_[4] = {};
    int16_t showtime_sync_cache_[kDsSymLen] = {};
    bool showtime_sync_cache_valid_ = false;
    bool medley_cache_valid_ = false;
    bool medley_cache_is_narrow_ = false;
    bool tx_qpsk_byte_active_ = false;
    uint8_t tx_qpsk_byte_val_ = 0;
    int16_t qpsk_lo_cache_[16][kDsFftN] = {};
    int16_t qpsk_hi_cache_[16][kDsFftN] = {};
    bool qpsk_cache_valid_ = false;
    bool qpsk_cache_is_narrow_ = false;
    int8_t tx_sync_sign_ = 0; // +1 = +reverb, -1 = -reverb, 2 = showtime sync, 0 = normal synthesis
    uint8_t tx_cache_kind_ = 0;
    bool tx_cache_cp_ = false;
    uint64_t (*prof_now_us_)() = nullptr;
    uint32_t prof_us_[4] = {};
    uint8_t init_crc_pass_ = 0;
    uint8_t init_crc_fail_ = 0;
    float diag_corr_ = 0.0f;
    uint32_t diag_preamble_ok_ = 0;
    uint32_t diag_rms_pre_ = 0;
    uint32_t diag_rms_post_ = 0;
    int8_t diag_echo_lag_ = 0;
    uint16_t diag_echo_rms_ = 0;
    bool handshake_silent_ = true;

    // DMT front-end buffers
    ComplexF reverb_tx_[kDsNumTones] = {};
    ComplexF reverb_rx_[kDsNumTones] = {};
    ComplexF showtime_sync_rx_[kDsNumTones] = {};
    int16_t sync_ref_414_[kRx414FftN] = {};
    int16_t sync_ref_414_q_[kRx414FftN] = {};
    int16_t last_tx_276k_[kUsSymLen] = {};
    int16_t last_tx_full_[kDsSymLen] = {};
    int16_t last_tx_414_[kRx414SymLen + 8] = {};
    size_t last_tx_414_len_ = 0;
    bool external_echo_ref_ = false;
    int16_t rx_414_fifo_[256] = {};
    int16_t echo_414_fifo_[256] = {};
    size_t rx_414_fifo_len_ = 0;
    bool rx_414_skip_symbol_ = false;
    bool rx_414_extra_symbol_ = false;
    float dc_est_ = 0.0f;
    int16_t fir_hist_[10] = {};
    int16_t raw_hist_[4 * kRx414SymLen] = {};
    int16_t rx_hist_[4 * kRx414SymLen] = {};
    int32_t rx_sym_offset_ = 0;
    int64_t cp_corr_acc_[kRx414SymLen + 1] = {};
    uint8_t cp_acquire_syms_ = 0;
    uint8_t cp_train_syms_ = 0;
    bool cp_locked_ = false;
    bool cp_track_init_ = false;
    int16_t cleaned_buf_[kDsSymLen] = {};
    ComplexF h_est_[kDsNumTones] = {};
    float h_ref_m2_[kDsNumTones] = {};
    ComplexF feq_[kDsNumTones] = {};
    ComplexF feq_showtime_[kDsNumTones] = {};
    ComplexF feq_scaled_[kDsNumTones] = {};
    float snr_acc_sig_[kDsNumTones] = {};
    float snr_acc_err_[kDsNumTones] = {};
    float snr_db_tone_[kDsNumTones] = {};
    ComplexF medley_h_acc_[kDsNumTones] = {};
    ComplexF medley_h_[kDsNumTones] = {};
    uint32_t medley_rx_index_ = 0;
    uint32_t medley_total_ = 0;
    float drift_per_symbol_ = 0;
    float timing_error_ = 0;
    ComplexF sample_phase_[kRx414NumTones] = {};
    ComplexF timing_ref_[kDsNumTones] = {};
    ComplexF timing_corr_[kRx414NumTones] = {};
    ComplexF drift_step_[kRx414NumTones] = {};
    bool medley_drift_ref_valid_ = false;
    uint32_t medley_drift_next_ = 0;
    uint32_t c_reverb3_drift_syms_ = 0;
    bool r_rates_preamble_locked_ = false;
    int8_t r_preamble_last_bit_ = -1;
    uint8_t r_preamble_run_ = 0;
    TimeEchoCanceller tdec_;

    // Initialization training / messaging state
    bool c_reverb1_seen_ = false;
    bool c_messages_started_ = false;
    uint32_t c_sync_timer_ = 0;
    uint32_t c_state_syms_ = 0;
    RPhase r_phase_ = RPhase::None;
    CPhase c_phase_ = CPhase::None;
    uint32_t r_phase_syms_ = 0;
    uint32_t tx_syms_ = 0;
    uint32_t rx_syms_ = 0;
    uint32_t init_total_syms_ = 0;
    RPhase r_rx_phase_ = RPhase::None;
    uint32_t r_rx_syms_ = 0;
    uint8_t c_segue_confirm_ = 0;
    uint8_t r_tx_msg_[512] = {};
    size_t r_tx_msg_len_ = 0;
    size_t r_tx_msg_pos_ = 0;
    bool r_tx_reverb_ra_hold_ = false;
    bool r_tx_reverb5_hold_ = false;
    bool c_tx_reverb4_hold_ = false;
    bool c_tx_reverb_ra_hold_ = false;
    bool c_tx_reverb5_hold_ = false;
    uint16_t c_rx_bg_stage_ = 0;
    uint16_t r_rx_bg_stage_ = 0;
    bool r_pilot1_seen_ = false;
    bool peer_r_ack2_ = true;
    bool have_r_crc_ra2_ = false;
    bool have_r_crc4_ = false;
    bool have_r_crc5_ = false;
    bool have_c_crc2_ = false;
    bool have_c_crc_ra2_ = false;
    bool have_c_crc5_ = false;
    bool have_c_crc3_seg_ = false;
    uint32_t holdoff_syms_ = 0;
    int8_t holdoff_stage_ = 0;

    // Received/decoded initialization messages
    RateOption rates_c1_[4] = {};
    RateOption rates_cra_[4] = {};
    RateOption rates_r1_[4] = {};
    uint8_t sel_ds_opt_ = 0;
    uint8_t sel_us_opt_ = 0;
    uint8_t peer_max_bits_ = 8;
    uint8_t c_msg1_max_bits_ = 8;
    uint16_t r_msg_ra_bmax_ = 0;
    uint8_t r_msg_ra_k_ = 0, r_msg_ra_r_ = 0, r_msg_ra_ncloaded_ = 0;
    uint8_t r_msg_ra_att_ = 0, r_msg_ra_margin_ = 0;
    uint8_t r_rates_ra_byte_ = 0;
    uint8_t r_rates2_byte_ = 0;
    uint8_t c_rates2_byte_ = 0;
    uint8_t r_msg2_bmax_ = 0;
    uint8_t c_msg2_bmax_ = 0;
    uint8_t att_est_ = 0;
    uint8_t margin_est_ = 0;

    static constexpr size_t kMaxMsgBits = 1200;
    uint8_t init_tx_bits_[kMaxMsgBits] = {};
    size_t init_tx_len_ = 0;
    size_t init_tx_pos_ = 0;
    uint8_t init_rx_bits_[kMaxMsgBits] = {};
    size_t init_rx_count_ = 0;
    uint8_t init_rx_bytes_[512] = {};
    size_t init_rx_byte_count_ = 0;
    uint8_t msg_stage_ = 0;
    uint32_t msg_symbol_index_ = 0;
    bool msg_error_ = false;

    // Rate/framing parameters (negotiated)
    uint8_t bits_tx_[kDsNumTones] = {};
    uint8_t bits_rx_[kDsNumTones] = {};
    uint16_t gain_tx_[kDsNumTones] = {};
    uint16_t gain_rx_[kDsNumTones] = {};
    float gain_tx_f_[kDsNumTones] = {};
    float gain_rx_f_[kDsNumTones] = {};
    float inv_gain_rx_[kDsNumTones] = {};
    uint8_t tx_loaded_k_[kDsNumTones] = {};
    uint8_t tx_loaded_nb_[kDsNumTones] = {};
    float tx_loaded_gain_[kDsNumTones] = {};
    int32_t tx_loaded_gain_q4_[kDsNumTones] = {};
    int32_t tx_pilot_gain_q4_ = 0;
    uint8_t tx_loaded_count_ = 0;
    uint8_t rx_loaded_k_[kDsNumTones] = {};
    uint8_t rx_loaded_nb_[kDsNumTones] = {};
    float rx_loaded_inv_gain_[kDsNumTones] = {};
    float rx_loaded_gain_[kDsNumTones] = {};
    uint8_t rx_loaded_count_ = 0;
    uint16_t gsync_tx_ = kNominalGainQ11;
    uint16_t gsync_rx_ = kNominalGainQ11;
    void record_drop(DropReason reason);
    void retrain_with_reason(DropReason reason);
    void update_rate_options_ra();

    uint8_t k_tx_ = 1, k_rx_ = 1;
    uint8_t r_tx_ = 4, r_rx_ = 4;
    uint16_t bits_per_sym_tx_ = 0, bits_per_sym_rx_ = 0;
    uint8_t bytes_per_sym_tx_ = 0, bytes_per_sym_rx_ = 0;
    bool tx_params_ready_ = false, rx_params_ready_ = false;
    uint64_t now_us_ = 0;
    uint64_t showtime_since_us_ = 0;
    uint64_t last_data_activity_us_ = 0;
    uint8_t last_failure_code_ = 0;
    uint32_t last_failure_seq_ = 0;
    DropReason last_drop_reason_ = DropReason::None;
    bool g994_heard_peer_ = false;

    // Showtime framing
    uint8_t sf_sym_tx_ = 0;
    uint8_t sf_sym_rx_ = 0;
    ShowtimeScrambler23 tx_scram_;
    ShowtimeScrambler23 rx_scram_;
    uint8_t tx_crc_running_ = 0;
    uint8_t tx_crc_prev_ = 0;
    uint8_t rx_crc_running_ = 0;
    uint8_t rx_crc_expected_next_ = 0;
    bool rx_have_prev_crc_ = false;
    bool rx_showtime_locked_ = false;
    uint32_t rx_sync_fail_ = 0;
    uint32_t tx_sf_index_ = 0;
    AtmScrambler43 atm_tx_scram_;
    AtmCellDelineator atm_rx_delin_;
    uint8_t tx_atm_cell_[kAtmCellBytes] = {};
    size_t tx_atm_pos_ = kAtmCellBytes;

    // User cell queue
    void fill_next_tx_atm_cell();
    RawAtmRxCallback raw_atm_rx_cb_ = nullptr;
    RawAtmTxCallback raw_atm_tx_cb_ = nullptr;
    void* raw_atm_user_ = nullptr;
    uint8_t user_tx_q_[kUserCellQueueDepth][kAtmPayloadBytes] = {};
    size_t user_tx_head_ = 0;
    size_t user_tx_tail_ = 0;
    size_t user_tx_count_ = 0;

    // Reliable CLI text (ARQ) over user PVC
    static constexpr size_t kTextFragBytes = 42;
    static constexpr size_t kTextMaxFrags = (kMaxTextPayload + kTextFragBytes - 1) / kTextFragBytes;
    static constexpr uint64_t kTextArqRetryUs = 150000;
    static constexpr uint8_t kTextArqMaxRetries = 4;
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
    uint32_t showtime_acq_syms_ = 0;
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
    static constexpr uint64_t kSpeedTestReportUs = 500000;
    SpeedTestState speedtest_state_ = SpeedTestState::Idle;
    uint64_t speedtest_start_us_ = 0;
    uint64_t speedtest_end_us_ = 0;
    uint64_t speedtest_last_report_us_ = 0;
    uint8_t speedtest_rereports_ = 0;
    bool speedtest_peer_start_ = false;
    bool speedtest_peer_stop_ = false;
    bool speedtest_link_lost_ = false;
    uint32_t speedtest_tx_bytes_ = 0;
    uint32_t speedtest_rx_bytes_ = 0;
    void speedtest_report(uint64_t now_us, SpeedTestState state);
    void speedtest_begin(uint64_t now_us);
};

} // namespace spldsl::g992

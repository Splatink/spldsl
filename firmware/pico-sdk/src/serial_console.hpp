#pragma once

#include <cstddef>
#include <cstdint>
#include "config_store.hpp"
#include "modem_audio.hpp"
#include "net_types.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/cpe_net.hpp"
#include "spldsl/dslam_net.hpp"
#include "spldsl/g992_2_modem.hpp"

namespace spldsl {

struct PhyCounters {
    uint32_t fail_stages[7] = {};
    uint32_t g994_pwr[4] = {}; // [0]=total power, [1..3]=per-carrier power
    uint32_t adc_overs = 0;
    uint32_t tx_stalls = 0;
    uint32_t tx_dur_us = 0;
    uint32_t demod_us = 0;
    // Worst-case per-symbol processing time observed on Core 1 (G.992.2 DMT symbol budget
    // is 246.377 us) and the number of RX ring resyncs caused by missing that budget.
    uint32_t demod_max_us = 0;
    uint32_t rx_slips = 0;
    ModemConfig live_cfg = {};

    // Active runtime operating mode (Glite, Spldsl, or Css — resolved from Auto on Slave).
    OperatingMode active_mode = OperatingMode::Glite;

    // Receive band behind StatsSnapshot::snr_per_tone / bits_per_tone, which are packed
    // into slots 0..rx_num_tones-1 so that slot i is G.992.2 tone (rx_first_tone + i).
    // Tone spacing is rx_sample_rate_hz / rx_fft_n. Zero in SPLDSL/CSS TDD modes.
    uint32_t rx_sample_rate_hz = 0;
    uint32_t rx_fft_n = 0;
    uint16_t rx_first_tone = 0;
    uint16_t rx_num_tones = 0;
    uint16_t rx_pilot_tone = 0;

    // G.992.2 / G.994.1 Layer-1 telemetry (populated when active_mode == OperatingMode::Glite).
    g992::InitState g992_init_state = g992::InitState::Offline;
    g994::State g994_state = g994::State::Idle;
    bool g992_narrow = false;
    bool g992_atm_sync = false;
    uint8_t g992_tx_active_tones = 0;
    uint8_t g992_rx_active_tones = 0;
    uint8_t g992_k_tx = 0;
    uint8_t g992_r_tx = 0;
    uint8_t g992_k_rx = 0;
    uint8_t g992_r_rx = 0;
    uint16_t g992_bits_tx = 0;
    uint16_t g992_bits_rx = 0;
    uint8_t g992_peer_att_db = 0;
    uint8_t g992_peer_margin_db = 0;
    uint32_t g992_crc8_errors = 0;
    uint32_t g992_rs_corrected = 0;
    uint32_t g992_rs_uncorrectable = 0;
    uint32_t g992_atm_rx_cells = 0;
    uint32_t g992_atm_idle_cells = 0;
    uint32_t g992_atm_hec_errors = 0;
    uint32_t g992_rx_sync_fails = 0;
    uint32_t g992_echo_rms_pre = 0;
    uint32_t g992_echo_rms_post = 0;
    int32_t g992_echo_drift_words = 0;
    g992::DropReason g992_drop_reason = g992::DropReason::None;
};

struct SpeedTestSample {
    uint16_t elapsed_ms = 0;
    uint32_t bytes_acked = 0;
    uint32_t bps = 0;
    uint32_t rx_bytes = 0;
    uint32_t rx_bps = 0;
    uint8_t phase = 0;
    SpeedTestState state = SpeedTestState::Idle;
};

class SerialConsole {
public:
    enum class CliMode : uint8_t {
        User,     // hostname>
        Exec,     // hostname#
        Config,   // hostname(config)#
        ConfigIf, // hostname(config-if)#  (dsl 0 or wlan 0)
    };

    enum class ConfigIfTarget : uint8_t {
        Dsl0 = 0,
        Wlan0 = 1,
        Lan0 = 2,
    };

    enum class MonitorView : uint8_t {
        None = 0,
        Interface = 1,
        Tones = 2,
        Scope = 3,
        Spectrum = 4,
        Counters = 5,
    };

    using OutputFn = void (*)(const uint8_t* data, size_t len, void* user);
    using TxPacketFn = bool (*)(const uint8_t* data, size_t len, void* user);
    using RebootFn = void (*)(void* user);

    SerialConsole(const char* default_node_name, NodeRole default_role,
                  OutputFn output_fn, TxPacketFn tx_fn, void* user = nullptr);

    // Feed a single incoming byte from USB CDC.
    void on_rx_byte(uint8_t b, uint64_t now_us);

    // Notify console of USB disconnect (closes active CLI session cleanly).
    void on_usb_disconnected();

    // Feed incoming telemetry snapshot from Core 1.
    void on_stats_update(const StatsSnapshot& snap, const PhyCounters& phy, uint64_t now_us);

    // Feed incoming RX packet from Core 1 (Text, TextAck, Voice, SpeedTest).
    void on_rx_packet(const uint8_t* data, size_t len, uint64_t now_us);

    // Periodic tick from Core 0 (handles ping/retrain timeouts and USB disconnect).
    void tick(uint64_t now_us, bool usb_connected);

    // Attach optional non-volatile storage backend (e.g. Pico flash sector).
    void set_config_store(ConfigStoreOps ops) { store_ops_ = ops; }

    // Attach optional Master DSLAM / Wi-Fi networking backend (Core 0).
    void set_net_ops(NetOps ops) { net_ops_ = ops; }

    // Feed an incoming ICMP / ICMPv6 Echo Reply from Wi-Fi WAN, LAN, or PPPoE peer for CLI `ping`.
    void on_icmp_reply(uint32_t src_ip, uint16_t id, uint16_t seq, uint8_t ttl, uint64_t now_us);
    void on_icmp6_reply(const ipv6::Ipv6Addr& src_ip, uint16_t id, uint16_t seq, uint8_t hop_limit, uint64_t now_us);

    // Feed an asynchronous networking log message (e.g. %WLAN-5-UP, %PPPOE-5-SESSION_UP).
    void on_net_log(const char* msg, uint64_t now_us);

    // Attach optional hardware reboot callback (e.g. Pico watchdog_reboot).
    void set_reboot_handler(RebootFn fn, void* user = nullptr) {
        reboot_fn_ = fn;
        reboot_user_ = user;
    }

    // Attach optional tone output callback (e.g. GPIO14 passive piezo PWM on Master).
    void set_audio_output(ModemAudio::ToneOutputFn fn, void* user = nullptr) {
        audio_.set_output(fn, user);
    }

    ModemAudio& audio() { return audio_; }
    const ModemAudio& audio() const { return audio_; }

    // Apply a previously loaded startup-config at boot (before CLI starts).
    void apply_persisted_config(const PersistedConfig& cfg);

    // Explicit session control (also usable by tests).
    void start_session(uint64_t now_us, bool show_banner = true);
    void end_session();

    // Inspection accessors.
    bool session_active() const { return session_active_; }
    CliMode cli_mode() const { return cli_mode_; }
    MonitorView monitor_view() const { return monitor_view_; }
    bool ping_running() const { return ping_active_; }
    bool ip_ping_running() const { return ip_ping_active_; }
    bool dial_running() const { return dial_active_; }
    bool retrain_test_running() const { return retrain_test_active_; }
    const ModemConfig& dsl_config() const { return dsl_cfg_; }
    const WifiConfig& wifi_config() const { return wifi_cfg_; }
    const dslam::DslamConfig& dslam_config() const { return dslam_cfg_; }
    const cpe::CpeConfig& cpe_config() const { return cpe_cfg_; }
    ConfigIfTarget config_if() const { return config_if_; }
    const char* hostname() const { return hostname_; }
    bool speedtest_running() const { return st_running_; }
    size_t event_count() const { return log_count_; }
    size_t message_count() const { return msg_count_; }

private:
    static constexpr size_t kMaxHostname = 24;
    static constexpr size_t kMaxLogEntries = 48;
    static constexpr size_t kMaxLogText = 64;
    static constexpr size_t kMaxChatEntries = 24;
    static constexpr size_t kMaxCliLine = 96;
    static constexpr size_t kMaxCliHistory = 16;
    static constexpr uint16_t kChatSeqMask = 0x01FFu; // 0..511 reserved for Text; 512..1023 for BulkData

    enum class MsgStatus : uint8_t {
        Received = 0,
        Sending = 1,
        Delivered = 2,
        Failed = 3,
        Unconfirmed = 4,
    };

    struct LogEntry {
        uint32_t uptime_sec = 0;
        char text[kMaxLogText] = {};
    };

    struct ChatEntry {
        uint32_t uptime_sec = 0;
        uint16_t seq = 0;
        uint8_t payload_len = 0;
        bool mine = false;
        MsgStatus status = MsgStatus::Received;
        char text[kMaxTextPayload + 1] = {};
    };

    struct ThroughputBucket {
        uint64_t time_us = 0;
        uint16_t bytes = 0;
        bool is_tx = false;
    };

    // Low-level output helpers
    void write_raw(const uint8_t* data, size_t len);
    void write_str(const char* s);
    void write_fmt(const char* fmt, ...);

    // State & telemetry helpers
    void add_log(uint64_t now_us, const char* fmt, ...);
    void record_throughput(uint64_t now_us, size_t bytes, bool is_tx);
    void compute_throughput_kbps(uint64_t now_us, float& tx_kbps, float& rx_kbps) const;
    void smooth_stats(const StatsSnapshot& snap, uint64_t now_us);
    void format_uptime(uint32_t sec, char* out, size_t out_len) const;
    static const char* link_state_name(LinkState st);
    static const char* modulation_name(uint8_t max_bits);
    static const char* speedtest_state_name(SpeedTestState st, bool linked);
    static const char* role_name(NodeRole role);

    // Modem actions
    bool action_retrain(uint64_t now_us);
    bool action_apply_config(uint64_t now_us, const char* log_reason);
    bool action_speedtest(bool start, uint64_t now_us);
    bool action_send_text(const char* text, uint64_t now_us, uint16_t* out_seq = nullptr);

    // CLI methods (Cisco IOS-like)
    void handle_cli_byte(uint8_t b, uint64_t now_us);
    void handle_cli_key(int key, uint64_t now_us);
    void cli_print_prompt();
    void cli_redraw_line();
    void cli_execute_line(const char* line, uint64_t now_us, size_t indent);
    void cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_execute_config(const char* const* toks, size_t ntoks, uint64_t now_us, CliMode mode);
    void cli_print_interfaces(const ModemConfig& cfg, const dslam::DslamConfig& dslam,
                              const cpe::CpeConfig& cpe, bool brief);
    void cli_print_wlan_interface(const WifiConfig& wifi, bool brief);
    void cli_print_lan_interface(const cpe::CpeConfig& cpe, bool brief);
    void cli_print_config_block(const char* host, const ModemConfig& cfg,
                                const WifiConfig& wifi, const dslam::DslamConfig& dslam,
                                const cpe::CpeConfig& cpe, bool brief);
    void cli_print_wlan_status(bool brief, bool counters);
    void cli_print_usb_status(bool brief, bool counters);
    void cli_print_lan_status(bool brief);
    PersistedConfig make_persisted_state() const;
    void cli_start_ip_ping(uint32_t dst_ip, uint8_t count, uint64_t now_us);
    void cli_start_ipv6_ping(const ipv6::Ipv6Addr& dst_ip, uint8_t count, uint64_t now_us);
    void cli_send_next_ip_ping(uint64_t now_us);
    void cli_finish_ip_ping(uint64_t now_us, bool aborted);
    void cli_execute_dial(uint64_t now_us);
    void cli_execute_show(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_execute_test(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_execute_monitor(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_enter_monitor(MonitorView view, uint64_t now_us);
    void cli_exit_monitor(bool print_prompt);
    void cli_render_monitor(uint64_t now_us);
    void cli_handle_monitor_key(int key, uint64_t now_us);
    void cli_start_ping(uint8_t count, uint64_t now_us);
    void cli_send_next_ping(uint64_t now_us);
    void cli_finish_ping(uint64_t now_us, bool aborted);
    void cli_finish_dial(uint64_t now_us, bool aborted, bool acked);
    void cli_handle_question(uint64_t now_us);
    void cli_handle_tab();
    void cli_push_history(const char* line);
    void cli_async_notify(const char* fmt, ...);

    // Special decoded key codes for ESC/CSI sequences
    enum SpecialKey : int {
        kKeyUp = 0x100,
        kKeyDown = 0x101,
        kKeyRight = 0x102,
        kKeyLeft = 0x103,
        kKeyHome = 0x104,
        kKeyEnd = 0x105,
        kKeyDelete = 0x106,
        kKeyEsc = 0x107,
    };
    int decode_escape_byte(uint8_t b);

    // Callbacks & identity
    OutputFn output_fn_ = nullptr;
    TxPacketFn tx_fn_ = nullptr;
    void* user_ = nullptr;
    ConfigStoreOps store_ops_ = {};
    NetOps net_ops_ = {};
    RebootFn reboot_fn_ = nullptr;
    void* reboot_user_ = nullptr;
    char default_node_name_[kMaxHostname + 1] = {};
    char hostname_[kMaxHostname + 1] = {};
    NodeRole default_role_ = NodeRole::Master;
    ModemConfig dsl_cfg_ = {};
    WifiConfig wifi_cfg_ = {};
    dslam::DslamConfig dslam_cfg_ = {};
    cpe::CpeConfig cpe_cfg_ = {};
    ConfigIfTarget config_if_ = ConfigIfTarget::Dsl0;

    // Session & timing
    bool session_active_ = false;
    uint64_t boot_us_ = 0;

    // ANSI escape sequence decoder state
    uint8_t esc_state_ = 0; // 0=none, 1=got ESC, 2=got CSI '['
    uint8_t esc_param_ = 0;

    // Telemetry state
    bool has_stats_ = false;
    StatsSnapshot raw_stats_ = {};
    StatsSnapshot smooth_stats_ = {};
    uint64_t last_stats_us_ = 0;
    LinkState last_link_state_ = LinkState::Idle;
    PhyCounters phy_ = {};
    void clear_counters();
    PhyCounters counter_base_phy_{};
    uint32_t counter_base_tx_ = 0;
    uint32_t counter_base_rx_ = 0;
    uint32_t counter_base_crc_ = 0;
    uint32_t counter_base_fec_ = 0;

    // Live payload throughput ring (1-second sliding window)
    static constexpr size_t kTpBuckets = 64;
    ThroughputBucket tp_buckets_[kTpBuckets] = {};
    size_t tp_head_ = 0;

    // Speedtest state
    bool st_running_ = false;
    bool st_has_report_ = false;
    SpeedTestSample st_latest_ = {};

    // Event log ring
    LogEntry logs_[kMaxLogEntries] = {};
    size_t log_head_ = 0;
    size_t log_count_ = 0;

    // ARQ chat messages ring
    ChatEntry msgs_[kMaxChatEntries] = {};
    size_t msg_head_ = 0;
    size_t msg_count_ = 0;
    uint16_t next_text_seq_ = 1;
    char chat_status_[40] = "ARQ ready";

    // CLI state
    enum class Dialog { None, Configure, Copy, Erase, Save, Reload, Logging, Counters };
    Dialog dialog_ = Dialog::None;
    void cli_answer(const char* line, uint64_t now_us);
    bool cli_save(uint64_t now_us);
    void cli_page(size_t rows);
    void cli_filter(const char* operation, const char* pattern);
    bool last_cr_ = false;
    bool overflow_ = false;
    uint8_t terminal_length_ = 24;
    // Buffer a single show command so the network and modem stay live at --More--.
#if PICO_ON_DEVICE
    static char output_[4096]; // One CDC console per device, in scratch X.
#else
    char output_[4096] = {};
#endif
    size_t output_len_ = 0;
    size_t output_pos_ = 0;
    bool collecting_ = false;
    bool truncated_ = false;
    uint32_t saved_crc_ = 0;
    CliMode cli_mode_ = CliMode::User;
    MonitorView monitor_view_ = MonitorView::None;
    bool cli_term_monitor_ = true;
    char cli_line_[kMaxCliLine + 1] = {};
    size_t cli_len_ = 0;
    size_t cli_cursor_ = 0;
    char cli_history_[kMaxCliHistory][kMaxCliLine + 1] = {};
    size_t cli_hist_count_ = 0;
    size_t cli_hist_head_ = 0;
    int cli_hist_pos_ = -1;

    // Active blocking Cisco-style `ping` state. Probes use the transceiver's dedicated
    // G.992.2 ATM echo path (BleMsgType::Ping / PingReq / PingReply), so they never appear
    // as chat messages on the peer and never consume ARQ message sequence numbers.
    bool ping_active_ = false;
    bool ping_waiting_ack_ = false;
    uint8_t ping_total_ = 0;
    uint8_t ping_sent_ = 0;
    uint8_t ping_ok_ = 0;
    uint8_t ping_id_ = 0;
    uint64_t ping_sent_us_ = 0;
    uint64_t ping_next_send_us_ = 0;
    uint32_t ping_rtt_min_ms_ = 0;
    uint32_t ping_rtt_max_ms_ = 0;
    uint32_t ping_rtt_sum_ms_ = 0;

    // Active blocking Cisco-style ICMP / ICMPv6 `ping` state.
    bool ip_ping_active_ = false;
    bool ip_ping_waiting_ = false;
    bool ip_ping_is_v6_ = false;
    uint32_t ip_ping_dst_ = 0;
    ipv6::Ipv6Addr ip_ping_dst6_{};
    uint8_t ip_ping_total_ = 0;
    uint8_t ip_ping_sent_ = 0;
    uint8_t ip_ping_ok_ = 0;
    uint16_t ip_ping_id_ = 0x5350;
    uint16_t ip_ping_seq_ = 0;
    uint64_t ip_ping_sent_us_ = 0;
    uint64_t ip_ping_next_send_us_ = 0;
    uint32_t ip_ping_rtt_min_ms_ = 0;
    uint32_t ip_ping_rtt_max_ms_ = 0;
    uint32_t ip_ping_rtt_sum_ms_ = 0;

    // Active blocking Cisco-style `dial` state (Slave -> Master OTE ring)
    bool dial_active_ = false;
    bool dial_acked_ = false;
    uint16_t dial_seq_ = 0;
    uint64_t dial_start_us_ = 0;
    uint64_t dial_ack_us_ = 0;
    uint8_t dial_dots_printed_ = 0;

    // Active `test retrain` state
    bool retrain_test_active_ = false;
    bool retrain_saw_non_showtime_ = false;
    uint64_t retrain_start_us_ = 0;

    // Master GPIO14 passive-piezo audio driver (Core 0)
    ModemAudio audio_;
};

} // namespace spldsl

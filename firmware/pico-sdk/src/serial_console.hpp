#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"

namespace spldsl {

struct PhyCounters {
    uint32_t fail_stages[7] = {};
    uint32_t tx_stalls = 0;
    uint32_t tx_dur_us = 0;
    uint32_t demod_us = 0;
    ModemConfig live_cfg = {};
};

struct SpeedTestSample {
    uint16_t elapsed_ms = 0;
    uint32_t bytes_acked = 0;
    uint32_t bps = 0;
    SpeedTestState state = SpeedTestState::Idle;
};

class SerialConsole {
public:
    enum class Mode : uint8_t {
        Slip = 0,
        Tui = 1,
        Cli = 2,
    };

    enum class TuiPage : uint8_t {
        Monitor = 0,
        Diagnostics = 1,
        EventLog = 2,
        Messages = 3,
        Speedtest = 4,
    };

    enum class CliMode : uint8_t {
        Exec = 0,       // hostname#
        Config = 1,     // hostname(config)#
        ConfigIf = 2,   // hostname(config-if)#
    };

    using OutputFn = void (*)(const uint8_t* data, size_t len, void* user);
    using TxPacketFn = bool (*)(const uint8_t* data, size_t len, void* user);

    SerialConsole(const char* default_node_name, NodeRole default_role,
                  OutputFn output_fn, TxPacketFn tx_fn, void* user = nullptr);

    // Feed a single incoming byte from USB CDC.
    void on_rx_byte(uint8_t b, uint64_t now_us);

    // Notify console of USB disconnect (resets cleanly to SLIP mode for next session).
    void on_usb_disconnected();

    // Feed incoming telemetry snapshot & raw bytes from Core 1.
    void on_stats_update(const StatsSnapshot& snap, const uint8_t* raw, size_t raw_len,
                         const PhyCounters& phy, uint64_t now_us);

    // Feed incoming RX packet from Core 1 (Text, TextAck, Voice, SpeedTest).
    void on_rx_packet(const uint8_t* data, size_t len, uint64_t now_us);

    // Periodic tick from Core 0 (handles TUI refresh and 1 Hz SLIP log emission).
    void tick(uint64_t now_us, bool usb_connected);

    // Explicit mode switches (also usable by tests).
    void enter_tui(uint64_t now_us);
    void enter_cli(uint64_t now_us, bool show_banner = true);
    void enter_slip();

    // Inspection accessors.
    Mode mode() const { return mode_; }
    TuiPage tui_page() const { return tui_page_; }
    CliMode cli_mode() const { return cli_mode_; }
    const ModemConfig& dsl_config() const { return dsl_cfg_; }
    const char* hostname() const { return hostname_; }
    bool speedtest_running() const { return st_running_; }
    bool scope_paused() const { return scope_paused_; }
    bool scope_zoomed() const { return scope_zoomed_; }
    uint8_t scope_samples() const { return scope_samples_; }
    bool show_snr() const { return show_snr_; }
    bool show_bits() const { return show_bits_; }
    size_t event_count() const { return log_count_; }
    size_t message_count() const { return msg_count_; }

private:
    static constexpr size_t kMaxHostname = 24;
    static constexpr size_t kMaxSlipBuf = 280;
    static constexpr size_t kMaxLogEntries = 48;
    static constexpr size_t kMaxLogText = 64;
    static constexpr size_t kMaxChatEntries = 24;
    static constexpr size_t kMaxSpeedSamples = 48;
    static constexpr size_t kMaxCliLine = 96;
    static constexpr size_t kMaxCliHistory = 16;
    static constexpr uint16_t kChatSeqMask = 0x03FFu;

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
    void slip_send_byte(uint8_t b);
    void slip_send_frame(uint8_t channel, const uint8_t* data, size_t len);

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

    // Modem actions shared by TUI and CLI
    bool action_retrain(uint64_t now_us);
    bool action_apply_config(uint64_t now_us, const char* log_reason);
    bool action_speedtest(bool start, uint64_t now_us);
    bool action_send_text(const char* text, uint64_t now_us, uint16_t* out_seq = nullptr);

    // SLIP parser helper (shared across modes for seamless auto-switch back to SLIP)
    bool feed_slip_byte(uint8_t b);

    // TUI methods
    void handle_tui_byte(uint8_t b, uint64_t now_us);
    void handle_tui_key(int key, uint64_t now_us);
    void handle_tui_compose_key(int key, uint64_t now_us);
    void render_tui(uint64_t now_us);
    void render_tui_header();
    void render_tui_summary();
    void render_tui_monitor();
    void render_tui_scope(int rows);
    void render_tui_tones(int rows);
    void render_tui_diagnostics();
    void render_tui_event_log();
    void render_tui_messages();
    void render_tui_speedtest();
    void render_tui_help_overlay();
    void render_tui_footer(uint64_t now_us);
    void dump_event_log_csv();

    // CLI methods (Cisco IOS-like)
    void handle_cli_byte(uint8_t b, uint64_t now_us);
    void handle_cli_key(int key, uint64_t now_us);
    void cli_print_prompt();
    void cli_redraw_line();
    void cli_execute_line(const char* line, uint64_t now_us);
    void cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_execute_config(const char* const* toks, size_t ntoks, uint64_t now_us, bool iface_mode);
    void cli_execute_show(const char* const* toks, size_t ntoks, uint64_t now_us);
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
    char default_node_name_[kMaxHostname + 1] = {};
    char hostname_[kMaxHostname + 1] = {};
    NodeRole default_role_ = NodeRole::Master;
    ModemConfig dsl_cfg_ = {};

    // Mode & timing
    Mode mode_ = Mode::Slip;
    uint64_t boot_us_ = 0;
    uint64_t session_start_us_ = 0;
    uint64_t last_tui_render_us_ = 0;
    uint64_t last_slip_log_us_ = 0;
    bool tui_dirty_ = true;

    // SLIP receiver state
    uint8_t slip_buf_[kMaxSlipBuf] = {};
    size_t slip_len_ = 0;
    bool slip_in_frame_ = false;
    bool slip_in_esc_ = false;

    // ANSI escape sequence decoder state
    uint8_t esc_state_ = 0; // 0=none, 1=got ESC, 2=got CSI '['
    uint8_t esc_param_ = 0;

    // Telemetry state
    bool has_stats_ = false;
    StatsSnapshot raw_stats_ = {};
    StatsSnapshot smooth_stats_ = {};
    StatsSnapshot captured_scope_ = {};
    uint64_t last_stats_us_ = 0;
    LinkState last_link_state_ = LinkState::Idle;
    PhyCounters phy_ = {};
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
    SpeedTestSample st_samples_[kMaxSpeedSamples] = {};
    size_t st_sample_count_ = 0;

    // Event log ring
    LogEntry logs_[kMaxLogEntries] = {};
    size_t log_head_ = 0;
    size_t log_count_ = 0;
    size_t log_scroll_ = 0;

    // ARQ chat messages ring
    ChatEntry msgs_[kMaxChatEntries] = {};
    size_t msg_head_ = 0;
    size_t msg_count_ = 0;
    uint16_t next_text_seq_ = 1;
    char chat_status_[40] = "ARQ ready";

    // TUI state
    TuiPage tui_page_ = TuiPage::Monitor;
    bool scope_paused_ = false;
    bool scope_zoomed_ = false;
    uint8_t scope_samples_ = 64; // 16, 32, or 64
    bool show_snr_ = true;
    bool show_bits_ = true;
    uint8_t monitor_focus_ = 0; // 0 = scope, 1 = tones
    int8_t scope_cursor_ = -1;  // -1 = off, 0..scope_samples_-1
    int8_t tone_cursor_ = -1;   // -1 = off, 0..31
    bool tui_help_open_ = false;
    bool tui_csv_open_ = false;
    bool tui_composing_ = false;
    char compose_buf_[kMaxTextPayload + 1] = {};
    size_t compose_len_ = 0;

    // CLI state
    CliMode cli_mode_ = CliMode::Exec;
    bool cli_term_monitor_ = true;
    char cli_line_[kMaxCliLine + 1] = {};
    size_t cli_len_ = 0;
    size_t cli_cursor_ = 0;
    char cli_history_[kMaxCliHistory][kMaxCliLine + 1] = {};
    size_t cli_hist_count_ = 0;
    size_t cli_hist_head_ = 0;
    int cli_hist_pos_ = -1;
};

} // namespace spldsl

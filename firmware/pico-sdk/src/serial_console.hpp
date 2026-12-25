#pragma once

#include <cstddef>
#include <cstdint>
#include "config_store.hpp"
#include "modem_audio.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"

namespace spldsl {

struct PhyCounters {
    uint32_t fail_stages[7] = {};
    uint32_t tx_stalls = 0;
    uint32_t tx_dur_us = 0;
    uint32_t demod_us = 0;
    uint32_t voice_tx_frames = 0;
    uint32_t voice_rx_frames = 0;
    uint32_t voice_drops = 0;
    ModemConfig live_cfg = {};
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
        Exec = 0,       // hostname#
        Config = 1,     // hostname(config)#
        ConfigIf = 2,   // hostname(config-if)#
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
    using CallStateFn = void (*)(CallState state, VoiceCodec active_codec,
                                 VoiceCodecPolicy policy, void* user);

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

    // Attach optional hardware reboot callback (e.g. Pico watchdog_reboot).
    void set_reboot_handler(RebootFn fn, void* user = nullptr) {
        reboot_fn_ = fn;
        reboot_user_ = user;
    }

    // Attach optional call/codec state change callback (used to notify CDC 1 host client).
    void set_call_state_handler(CallStateFn fn, void* user = nullptr) {
        call_state_fn_ = fn;
        call_state_user_ = user;
    }

    // Handle a CallControl action from the host data client (0=hangup, 1=call, 2=answer, 3=query).
    void on_host_call_control(uint8_t action, uint64_t now_us);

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
    bool dial_running() const { return dial_active_; }
    CallState call_state() const { return call_state_; }
    VoiceCodec active_voice_codec() const { return has_stats_ ? raw_stats_.active_voice_codec : VoiceCodec::None; }
    bool retrain_test_running() const { return retrain_test_active_; }
    const ModemConfig& dsl_config() const { return dsl_cfg_; }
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
    void set_call_state(CallState next, uint64_t now_us);
    void notify_call_state();
    bool action_call_start(uint64_t now_us);
    bool action_call_answer(uint64_t now_us);
    bool action_call_hangup(uint64_t now_us);

    // CLI methods (Cisco IOS-like)
    void handle_cli_byte(uint8_t b, uint64_t now_us);
    void handle_cli_key(int key, uint64_t now_us);
    void cli_print_prompt();
    void cli_redraw_line();
    void cli_execute_line(const char* line, uint64_t now_us);
    void cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us);
    void cli_execute_config(const char* const* toks, size_t ntoks, uint64_t now_us, bool iface_mode);
    void cli_print_config_block(const char* host, const ModemConfig& cfg, bool brief);
    void cli_execute_dial(const char* const* toks, size_t ntoks, uint64_t now_us);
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
    RebootFn reboot_fn_ = nullptr;
    void* reboot_user_ = nullptr;
    CallStateFn call_state_fn_ = nullptr;
    void* call_state_user_ = nullptr;
    CallState call_state_ = CallState::Idle;
    VoiceCodec last_reported_voice_codec_ = VoiceCodec::None;
    VoiceCodecPolicy last_reported_voice_policy_ = VoiceCodecPolicy::Auto;
    char default_node_name_[kMaxHostname + 1] = {};
    char hostname_[kMaxHostname + 1] = {};
    NodeRole default_role_ = NodeRole::Master;
    ModemConfig dsl_cfg_ = {};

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
    CliMode cli_mode_ = CliMode::Exec;
    MonitorView monitor_view_ = MonitorView::None;
    bool cli_term_monitor_ = true;
    char cli_line_[kMaxCliLine + 1] = {};
    size_t cli_len_ = 0;
    size_t cli_cursor_ = 0;
    char cli_history_[kMaxCliHistory][kMaxCliLine + 1] = {};
    size_t cli_hist_count_ = 0;
    size_t cli_hist_head_ = 0;
    int cli_hist_pos_ = -1;

    // Active blocking Cisco-style `ping` state
    bool ping_active_ = false;
    bool ping_waiting_ack_ = false;
    uint8_t ping_total_ = 0;
    uint8_t ping_sent_ = 0;
    uint8_t ping_ok_ = 0;
    uint16_t ping_seq_ = 0;
    uint64_t ping_sent_us_ = 0;
    uint64_t ping_next_send_us_ = 0;
    uint32_t ping_rtt_min_ms_ = 0;
    uint32_t ping_rtt_max_ms_ = 0;
    uint32_t ping_rtt_sum_ms_ = 0;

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

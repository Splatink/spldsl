#include "serial_console.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace spldsl {

namespace {

constexpr uint8_t kSlipEnd = 0xC0;
constexpr uint8_t kSlipEsc = 0xDB;
constexpr uint8_t kSlipEscEnd = 0xDC;
constexpr uint8_t kSlipEscEsc = 0xDD;

constexpr uint8_t kChanRx = 0x01;
constexpr uint8_t kChanStats = 0x02;
constexpr uint8_t kChanTx = 0x03;
constexpr uint8_t kChanLog = 0x04;

// ANSI escape helpers
constexpr const char* kAnsiReset = "\x1b[0m";
constexpr const char* kAnsiBold = "\x1b[1m";
constexpr const char* kAnsiDim = "\x1b[2m";
constexpr const char* kAnsiReverse = "\x1b[7m";
constexpr const char* kAnsiRed = "\x1b[31m";
constexpr const char* kAnsiGreen = "\x1b[32m";
constexpr const char* kAnsiYellow = "\x1b[33m";
constexpr const char* kAnsiBlue = "\x1b[34m";
constexpr const char* kAnsiCyan = "\x1b[36m";
constexpr const char* kAnsiWhite = "\x1b[37m";
constexpr const char* kAnsiBrightBlue = "\x1b[94m";
constexpr const char* kAnsiBrightCyan = "\x1b[96m";
constexpr const char* kAnsiBrightYellow = "\x1b[93m";
constexpr const char* kAnsiBrightGreen = "\x1b[92m";
constexpr const char* kAnsiBrightRed = "\x1b[91m";
constexpr const char* kAnsiBgBlue = "\x1b[44m";
constexpr const char* kAnsiBgDark = "\x1b[100m";
constexpr const char* kAnsiClearEol = "\x1b[K";
constexpr const char* kAnsiClearBelow = "\x1b[J";

constexpr float kSmoothingMs = 1000.0f;
constexpr uint32_t kSpeedTestMs = 12000;

float blend_val(float a, float b, float alpha) {
    if (!std::isfinite(a)) return b;
    return a + alpha * (b - a);
}

void format_fixed1(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x10 = static_cast<int>(std::lround(v * 10.0f));
    const char* sign = (x10 < 0) ? "-" : "";
    int abs10 = (x10 < 0) ? -x10 : x10;
    std::snprintf(out, n, "%s%d.%d", sign, abs10 / 10, abs10 % 10);
}

void format_fixed2(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x100 = static_cast<int>(std::lround(v * 100.0f));
    const char* sign = (x100 < 0) ? "-" : "";
    int abs100 = (x100 < 0) ? -x100 : x100;
    std::snprintf(out, n, "%s%d.%02d", sign, abs100 / 100, abs100 % 100);
}

void format_fixed3(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x1000 = static_cast<int>(std::lround(v * 1000.0f));
    const char* sign = (x1000 < 0) ? "-" : "";
    int abs1000 = (x1000 < 0) ? -x1000 : x1000;
    std::snprintf(out, n, "%s%d.%03d", sign, abs1000 / 1000, abs1000 % 1000);
}

} // namespace

SerialConsole::SerialConsole(const char* default_node_name, NodeRole default_role,
                             OutputFn output_fn, TxPacketFn tx_fn, void* user)
    : output_fn_(output_fn),
      tx_fn_(tx_fn),
      user_(user),
      default_role_(default_role) {
    const char* name = (default_node_name && default_node_name[0]) ? default_node_name : "SPLDSL-PICO";
    std::snprintf(default_node_name_, sizeof(default_node_name_), "%s", name);
    std::snprintf(hostname_, sizeof(hostname_), "%s", name);
    dsl_cfg_.role = default_role;
    phy_.live_cfg = dsl_cfg_;
}

void SerialConsole::write_raw(const uint8_t* data, size_t len) {
    if (output_fn_ && data && len > 0) {
        output_fn_(data, len, user_);
    }
}

void SerialConsole::write_str(const char* s) {
    if (!s) return;
    write_raw(reinterpret_cast<const uint8_t*>(s), std::strlen(s));
}

void SerialConsole::write_fmt(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        size_t len = static_cast<size_t>(n);
        if (len >= sizeof(buf)) len = sizeof(buf) - 1;
        write_raw(reinterpret_cast<const uint8_t*>(buf), len);
    }
}

void SerialConsole::slip_send_byte(uint8_t b) {
    if (b == kSlipEnd) {
        const uint8_t seq[2] = {kSlipEsc, kSlipEscEnd};
        write_raw(seq, 2);
    } else if (b == kSlipEsc) {
        const uint8_t seq[2] = {kSlipEsc, kSlipEscEsc};
        write_raw(seq, 2);
    } else {
        write_raw(&b, 1);
    }
}

void SerialConsole::slip_send_frame(uint8_t channel, const uint8_t* data, size_t len) {
    write_raw(&kSlipEnd, 1);
    slip_send_byte(channel);
    for (size_t i = 0; i < len; ++i) {
        slip_send_byte(data[i]);
    }
    write_raw(&kSlipEnd, 1);
}

const char* SerialConsole::link_state_name(LinkState st) {
    switch (st) {
        case LinkState::Idle:     return "Offline";
        case LinkState::Dialing:  return "Dialing";
        case LinkState::Training: return "Training";
        case LinkState::Showtime: return "Showtime";
    }
    return "Unknown";
}

const char* SerialConsole::modulation_name(uint8_t max_bits) {
    switch (max_bits) {
        case 0: return "Off";
        case 1: return "BPSK";
        case 2: return "QPSK";
        case 4: return "16-QAM";
        case 6: return "64-QAM";
        default: return "--";
    }
}

const char* SerialConsole::speedtest_state_name(SpeedTestState st, bool linked) {
    switch (st) {
        case SpeedTestState::Running:  return "Testing wire";
        case SpeedTestState::Complete: return "Complete";
        case SpeedTestState::Stopped:  return "Stopped";
        case SpeedTestState::LinkLost: return "Link lost";
        case SpeedTestState::NoAcks:   return "No acknowledgments";
        default: return linked ? "Ready" : "Waiting for link";
    }
}

const char* SerialConsole::role_name(NodeRole role) {
    switch (role) {
        case NodeRole::Master: return "Master";
        case NodeRole::Slave:  return "Slave";
        default:               return "Auto";
    }
}

void SerialConsole::format_uptime(uint32_t sec, char* out, size_t out_len) const {
    uint32_t h = sec / 3600u;
    uint32_t m = (sec / 60u) % 60u;
    uint32_t s = sec % 60u;
    std::snprintf(out, out_len, "%02lu:%02lu:%02lu",
                  static_cast<unsigned long>(h),
                  static_cast<unsigned long>(m),
                  static_cast<unsigned long>(s));
}

void SerialConsole::add_log(uint64_t now_us, const char* fmt, ...) {
    LogEntry& e = logs_[log_head_];
    e.uptime_sec = static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL);
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(e.text, sizeof(e.text), fmt, ap);
    va_end(ap);
    log_head_ = (log_head_ + 1) % kMaxLogEntries;
    if (log_count_ < kMaxLogEntries) ++log_count_;
    if (mode_ == Mode::Tui && tui_page_ == TuiPage::EventLog) {
        tui_dirty_ = true;
    }
}

void SerialConsole::record_throughput(uint64_t now_us, size_t bytes, bool is_tx) {
    if (bytes == 0) return;
    ThroughputBucket& b = tp_buckets_[tp_head_];
    b.time_us = now_us;
    b.bytes = static_cast<uint16_t>(std::min<size_t>(bytes, 65535));
    b.is_tx = is_tx;
    tp_head_ = (tp_head_ + 1) % kTpBuckets;
}

void SerialConsole::compute_throughput_kbps(uint64_t now_us, float& tx_kbps, float& rx_kbps) const {
    uint32_t tx_bytes = 0;
    uint32_t rx_bytes = 0;
    for (size_t i = 0; i < kTpBuckets; ++i) {
        const auto& b = tp_buckets_[i];
        if (b.bytes == 0 || b.time_us == 0) continue;
        if (now_us >= b.time_us && (now_us - b.time_us) <= 1000000ULL) {
            if (b.is_tx) tx_bytes += b.bytes;
            else rx_bytes += b.bytes;
        }
    }
    tx_kbps = (static_cast<float>(tx_bytes) * 8.0f) / 1000.0f;
    rx_kbps = (static_cast<float>(rx_bytes) * 8.0f) / 1000.0f;
}

void SerialConsole::smooth_stats(const StatsSnapshot& snap, uint64_t now_us) {
    if (!has_stats_ || snap.link_state != LinkState::Showtime) {
        smooth_stats_ = snap;
        last_stats_us_ = now_us;
        return;
    }
    float dt_ms = (now_us > last_stats_us_) ? static_cast<float>(now_us - last_stats_us_) * 0.001f : 250.0f;
    float alpha = 1.0f - std::exp(-dt_ms / kSmoothingMs);
    last_stats_us_ = now_us;

    StatsSnapshot prev = smooth_stats_;
    smooth_stats_ = snap;
    smooth_stats_.snr_db = blend_val(prev.snr_db, snap.snr_db, alpha);
    smooth_stats_.signal_vpp_mv = blend_val(prev.signal_vpp_mv, snap.signal_vpp_mv, alpha);
    smooth_stats_.dc_offset_mv = blend_val(prev.dc_offset_mv, snap.dc_offset_mv, alpha);
    smooth_stats_.noise_floor_db = blend_val(prev.noise_floor_db, snap.noise_floor_db, alpha);
    smooth_stats_.rc_rise_time_us = blend_val(prev.rc_rise_time_us, snap.rc_rise_time_us, alpha);
    smooth_stats_.clock_drift_ppm = blend_val(prev.clock_drift_ppm, snap.clock_drift_ppm, alpha);
    smooth_stats_.attenuation_db = blend_val(prev.attenuation_db, snap.attenuation_db, alpha);
    smooth_stats_.preamble_noise_mv = blend_val(prev.preamble_noise_mv, snap.preamble_noise_mv, alpha);
    float rtt_blend = blend_val(static_cast<float>(prev.rtt_ms), static_cast<float>(snap.rtt_ms), alpha);
    smooth_stats_.rtt_ms = static_cast<uint16_t>(std::lround(std::max(0.0f, rtt_blend)));
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        float a = static_cast<float>(prev.snr_per_tone[i]);
        float b = static_cast<float>(snap.snr_per_tone[i]);
        int v = static_cast<int>(std::lround(blend_val(a, b, alpha)));
        smooth_stats_.snr_per_tone[i] = static_cast<uint8_t>(std::clamp(v, 0, 255));
    }
}

bool SerialConsole::action_retrain(uint64_t now_us) {
    if (st_running_) return false;
    const uint8_t pkt[3] = {static_cast<uint8_t>(BleMsgType::Config), 1, 0};
    bool ok = tx_fn_ ? tx_fn_(pkt, sizeof(pkt), user_) : false;
    add_log(now_us, ok ? "Retrain requested" : "Retrain failed");
    tui_dirty_ = true;
    return ok;
}

bool SerialConsole::action_apply_config(uint64_t now_us, const char* log_reason) {
    uint16_t tdd_ms = static_cast<uint16_t>(std::clamp<uint32_t>(dsl_cfg_.tdd_slot_us / 1000u, 50u, 500u));
    uint16_t st_ms = static_cast<uint16_t>(std::clamp<uint32_t>(dsl_cfg_.stats_interval_us / 1000u, 100u, 2000u));
    uint8_t pkt[15];
    pkt[0] = static_cast<uint8_t>(BleMsgType::Config);
    pkt[1] = 2; // Extended full DSL config update
    pkt[2] = static_cast<uint8_t>(dsl_cfg_.role);
    pkt[3] = dsl_cfg_.admin_up ? 1 : 0;
    pkt[4] = dsl_cfg_.snr_margin_db;
    pkt[5] = dsl_cfg_.max_mod_bits;
    pkt[6] = dsl_cfg_.sra_enabled ? 1 : 0;
    pkt[7] = static_cast<uint8_t>(dsl_cfg_.tone_mask & 0xFFu);
    pkt[8] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 8) & 0xFFu);
    pkt[9] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 16) & 0xFFu);
    pkt[10] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 24) & 0xFFu);
    pkt[11] = static_cast<uint8_t>(tdd_ms & 0xFFu);
    pkt[12] = static_cast<uint8_t>((tdd_ms >> 8) & 0xFFu);
    pkt[13] = static_cast<uint8_t>(st_ms & 0xFFu);
    pkt[14] = static_cast<uint8_t>((st_ms >> 8) & 0xFFu);
    bool ok = tx_fn_ ? tx_fn_(pkt, sizeof(pkt), user_) : false;
    if (ok && log_reason) {
        add_log(now_us, "%s", log_reason);
    }
    tui_dirty_ = true;
    return ok;
}

bool SerialConsole::action_speedtest(bool start, uint64_t now_us) {
    bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    if (start && !linked) return false;
    const uint8_t pkt[2] = {
        static_cast<uint8_t>(BleMsgType::SpeedTest),
        static_cast<uint8_t>(start ? 1 : 0),
    };
    bool ok = tx_fn_ ? tx_fn_(pkt, sizeof(pkt), user_) : false;
    if (start && ok) {
        st_running_ = true;
        st_has_report_ = true;
        st_latest_ = {0, 0, 0, SpeedTestState::Running};
        st_sample_count_ = 1;
        st_samples_[0] = st_latest_;
        add_log(now_us, "Bandwidth test started");
    } else if (!start && ok) {
        st_running_ = false;
        add_log(now_us, "Bandwidth test stop requested");
    }
    tui_dirty_ = true;
    return ok;
}

bool SerialConsole::action_send_text(const char* text, uint64_t now_us, uint16_t* out_seq) {
    if (!text || !text[0]) return false;
    bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    if (!linked || st_running_) return false;
    size_t len = std::strlen(text);
    if (len > kMaxTextPayload) len = kMaxTextPayload;

    uint16_t seq = next_text_seq_;
    next_text_seq_ = static_cast<uint16_t>((next_text_seq_ + 1u) & kChatSeqMask);

    uint8_t pkt[3 + kMaxTextPayload];
    pkt[0] = static_cast<uint8_t>(BleMsgType::Text);
    pkt[1] = static_cast<uint8_t>(seq & 0xFFu);
    pkt[2] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
    std::memcpy(pkt + 3, text, len);

    bool ok = tx_fn_ ? tx_fn_(pkt, 3 + len, user_) : false;

    ChatEntry& e = msgs_[msg_head_];
    e.uptime_sec = static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL);
    e.seq = seq;
    e.payload_len = static_cast<uint8_t>(len);
    e.mine = true;
    e.status = ok ? MsgStatus::Sending : MsgStatus::Failed;
    std::memcpy(e.text, text, len);
    e.text[len] = '\0';
    msg_head_ = (msg_head_ + 1) % kMaxChatEntries;
    if (msg_count_ < kMaxChatEntries) ++msg_count_;

    if (ok) {
        std::snprintf(chat_status_, sizeof(chat_status_), "Sending #%u", static_cast<unsigned>(seq));
    } else {
        std::snprintf(chat_status_, sizeof(chat_status_), "Send failed #%u", static_cast<unsigned>(seq));
    }
    if (out_seq) *out_seq = seq;
    tui_dirty_ = true;
    return ok;
}

bool SerialConsole::feed_slip_byte(uint8_t b) {
    if (b == kSlipEnd) {
        bool valid_tx = (slip_len_ >= 2 && slip_buf_[0] == kChanTx);
        if (valid_tx && tx_fn_) {
            tx_fn_(slip_buf_ + 1, slip_len_ - 1, user_);
        }
        slip_len_ = 0;
        slip_in_esc_ = false;
        slip_in_frame_ = !valid_tx; // Opening END starts a frame; closing END finishes it
        return valid_tx;
    }
    if (slip_in_esc_) {
        slip_in_esc_ = false;
        uint8_t dec = (b == kSlipEscEnd) ? kSlipEnd : (b == kSlipEscEsc) ? kSlipEsc : b;
        if (slip_len_ < kMaxSlipBuf) slip_buf_[slip_len_++] = dec;
        return false;
    }
    if (b == kSlipEsc) {
        slip_in_esc_ = true;
        return false;
    }
    if (slip_len_ < kMaxSlipBuf) {
        slip_buf_[slip_len_++] = b;
    }
    return false;
}

void SerialConsole::on_rx_byte(uint8_t b, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;

    // 0xC0 (SLIP END) is never valid UTF-8/ASCII keyboard input — always feed SLIP parser.
    if (b == kSlipEnd || slip_in_frame_) {
        bool got_valid_slip = feed_slip_byte(b);
        if (got_valid_slip && mode_ != Mode::Slip) {
            enter_slip();
        }
        // If we saw an opening 0xC0 followed by a non-SLIP-channel byte in TUI/CLI, abort SLIP.
        if (mode_ != Mode::Slip && slip_len_ == 1 && slip_buf_[0] != kChanTx) {
            slip_in_frame_ = false;
            slip_len_ = 0;
            slip_in_esc_ = false;
        }
        return;
    }

    if (mode_ == Mode::Slip) {
        // Auto-switch from SLIP to TUI on interactive terminal keypress (Enter, Ctrl-L, ESC, ?, printable ASCII).
        if (b == '\r' || b == '\n' || b == 0x0C || b == 0x1B || (b >= 0x20 && b <= 0x7E)) {
            slip_len_ = 0;
            slip_in_frame_ = false;
            slip_in_esc_ = false;
            enter_tui(now_us);
            return;
        }
        return;
    }

    if (mode_ == Mode::Tui) {
        handle_tui_byte(b, now_us);
    } else {
        handle_cli_byte(b, now_us);
    }
}

void SerialConsole::on_usb_disconnected() {
    slip_len_ = 0;
    slip_in_frame_ = false;
    slip_in_esc_ = false;
    esc_state_ = 0;
    tui_composing_ = false;
    tui_help_open_ = false;
    tui_csv_open_ = false;
    mode_ = Mode::Slip;
}

void SerialConsole::on_stats_update(const StatsSnapshot& snap, const uint8_t* raw, size_t raw_len,
                                    const PhyCounters& phy, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;
    phy_ = phy;
    bool prev_had = has_stats_;
    LinkState prev_link = last_link_state_;
    raw_stats_ = snap;
    smooth_stats(snap, now_us);
    has_stats_ = true;
    last_link_state_ = snap.link_state;

    if (!scope_paused_) {
        captured_scope_ = snap;
    }

    if (!prev_had || prev_link != snap.link_state) {
        bool linked = (snap.link_state == LinkState::Showtime);
        std::snprintf(chat_status_, sizeof(chat_status_), "%s", linked ? "ARQ ready" : "Waiting for link");
        if (!linked && st_running_) {
            st_running_ = false;
            st_latest_.state = SpeedTestState::LinkLost;
        }
        if (!linked) {
            scope_paused_ = false;
        }
        add_log(now_us, "Link -> %s", link_state_name(snap.link_state));
        if (mode_ == Mode::Cli && cli_term_monitor_) {
            cli_async_notify("%%DSL-5-LINK: Interface dsl 0 changed state to %s",
                             link_state_name(snap.link_state));
        }
    }

    if (mode_ == Mode::Slip) {
        if (raw && raw_len > 0) {
            slip_send_frame(kChanStats, raw, raw_len);
        }
    } else if (mode_ == Mode::Tui) {
        tui_dirty_ = true;
    }
}

void SerialConsole::on_rx_packet(const uint8_t* data, size_t len, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;
    if (!data || len < 2) return;

    if (mode_ == Mode::Slip) {
        slip_send_frame(kChanRx, data, len);
    }

    auto type = static_cast<BleMsgType>(data[0]);
    if (type == BleMsgType::SpeedTest && len >= 12) {
        SpeedTestSample s;
        s.state = static_cast<SpeedTestState>(data[1]);
        s.elapsed_ms = static_cast<uint16_t>(data[2]) | (static_cast<uint16_t>(data[3]) << 8);
        s.bytes_acked = static_cast<uint32_t>(data[4]) | (static_cast<uint32_t>(data[5]) << 8) |
                        (static_cast<uint32_t>(data[6]) << 16) | (static_cast<uint32_t>(data[7]) << 24);
        s.bps = static_cast<uint32_t>(data[8]) | (static_cast<uint32_t>(data[9]) << 8) |
                (static_cast<uint32_t>(data[10]) << 16) | (static_cast<uint32_t>(data[11]) << 24);

        bool was_running = st_running_;
        st_running_ = (s.state == SpeedTestState::Running);
        st_has_report_ = true;
        if (!was_running && st_running_) {
            st_sample_count_ = 0;
        }
        if (st_sample_count_ > 0 && s.elapsed_ms < st_samples_[st_sample_count_ - 1].elapsed_ms) {
            st_sample_count_ = 0;
        }
        if (st_sample_count_ > 0 && s.elapsed_ms == st_samples_[st_sample_count_ - 1].elapsed_ms) {
            st_samples_[st_sample_count_ - 1] = s;
        } else if (st_sample_count_ < kMaxSpeedSamples) {
            st_samples_[st_sample_count_++] = s;
        } else {
            // Shift left by 1
            for (size_t i = 1; i < kMaxSpeedSamples; ++i) st_samples_[i - 1] = st_samples_[i];
            st_samples_[kMaxSpeedSamples - 1] = s;
        }
        st_latest_ = s;

        if (was_running && !st_running_) {
            char kbps_s[16];
            format_fixed1(kbps_s, sizeof(kbps_s), static_cast<float>(s.bps) / 1000.0f);
            bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
            add_log(now_us, "Bandwidth test %s (%s kbps)",
                    speedtest_state_name(s.state, linked), kbps_s);
            if (mode_ == Mode::Cli && cli_term_monitor_) {
                cli_async_notify("%%SPEEDTEST-6-DONE: %s, %s kbps (%lu B in %u ms)",
                                 speedtest_state_name(s.state, linked), kbps_s,
                                 static_cast<unsigned long>(s.bytes_acked),
                                 static_cast<unsigned>(s.elapsed_ms));
            }
        }
        tui_dirty_ = true;
        return;
    }

    if (len < 3) return;

    if (type == BleMsgType::Text) {
        size_t plen = len - 3;
        if (plen > kMaxTextPayload) plen = kMaxTextPayload;
        record_throughput(now_us, plen, false);

        ChatEntry& e = msgs_[msg_head_];
        e.uptime_sec = static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL);
        e.seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
        e.payload_len = static_cast<uint8_t>(plen);
        e.mine = false;
        e.status = MsgStatus::Received;
        std::memcpy(e.text, data + 3, plen);
        e.text[plen] = '\0';
        msg_head_ = (msg_head_ + 1) % kMaxChatEntries;
        if (msg_count_ < kMaxChatEntries) ++msg_count_;

        add_log(now_us, "Message received (#%u)", static_cast<unsigned>(e.seq));
        if (mode_ == Mode::Cli && cli_term_monitor_) {
            cli_async_notify("%%ARQ-6-RX: #%u \"%s\"", static_cast<unsigned>(e.seq), e.text);
        }
        tui_dirty_ = true;
    } else if (type == BleMsgType::TextAck) {
        uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
        for (size_t i = 0; i < msg_count_; ++i) {
            size_t idx = (msg_head_ + kMaxChatEntries - 1 - i) % kMaxChatEntries;
            ChatEntry& e = msgs_[idx];
            if (e.mine && e.seq == seq && e.status == MsgStatus::Sending) {
                e.status = MsgStatus::Delivered;
                record_throughput(now_us, e.payload_len, true);
                std::snprintf(chat_status_, sizeof(chat_status_), "Delivered #%u", static_cast<unsigned>(seq));
                add_log(now_us, "Message acknowledged #%u", static_cast<unsigned>(seq));
                if (mode_ == Mode::Cli && cli_term_monitor_) {
                    cli_async_notify("%%ARQ-6-ACK: Message #%u delivered", static_cast<unsigned>(seq));
                }
                tui_dirty_ = true;
                break;
            }
        }
    } else if (type == BleMsgType::Voice) {
        record_throughput(now_us, len - 3, false);
    }
}

void SerialConsole::tick(uint64_t now_us, bool usb_connected) {
    if (boot_us_ == 0) boot_us_ = now_us;
    if (!usb_connected) {
        if (mode_ != Mode::Slip) on_usb_disconnected();
        return;
    }

    if (mode_ == Mode::Slip) {
        if (now_us - last_slip_log_us_ >= 1000000ULL) {
            last_slip_log_us_ = now_us;
            char log_line[256];
            int snr_x10 = static_cast<int>(raw_stats_.snr_db * 10.0f);
            int n = std::snprintf(
                log_line, sizeof(log_line),
                "%s link=%d tones=%u maxb=%u tx_bps=%lu rx_bps=%lu tx=%lu rx=%lu crc=%lu(ns=%lu,hc=%lu,tr=%lu,pc=%lu,st=%lu) snr=%d.%ddB rtt=%ums txu=%lu dmu=%lu",
                default_node_name_,
                static_cast<int>(raw_stats_.link_state),
                static_cast<unsigned>(raw_stats_.active_tones),
                static_cast<unsigned>(raw_stats_.max_mod_bits),
                static_cast<unsigned long>(raw_stats_.tx_bitrate_bps),
                static_cast<unsigned long>(raw_stats_.rx_bitrate_bps),
                static_cast<unsigned long>(raw_stats_.tx_frames_total),
                static_cast<unsigned long>(raw_stats_.rx_frames_total),
                static_cast<unsigned long>(raw_stats_.crc_errors_total),
                static_cast<unsigned long>(phy_.fail_stages[2]),
                static_cast<unsigned long>(phy_.fail_stages[3]),
                static_cast<unsigned long>(phy_.fail_stages[5]),
                static_cast<unsigned long>(phy_.fail_stages[6]),
                static_cast<unsigned long>(phy_.tx_stalls),
                snr_x10 / 10, (snr_x10 < 0 ? -(snr_x10 % 10) : (snr_x10 % 10)),
                static_cast<unsigned>(raw_stats_.rtt_ms),
                static_cast<unsigned long>(phy_.tx_dur_us),
                static_cast<unsigned long>(phy_.demod_us));
            if (n > 0 && static_cast<size_t>(n) < sizeof(log_line)) {
                slip_send_frame(kChanLog, reinterpret_cast<const uint8_t*>(log_line), static_cast<size_t>(n));
            }
        }
        return;
    }

    if (mode_ == Mode::Tui && !tui_csv_open_) {
        if (tui_dirty_ && (now_us - last_tui_render_us_) >= 250000ULL) {
            render_tui(now_us);
        } else if ((now_us - last_tui_render_us_) >= 1000000ULL) {
            // Refresh uptime clock at least 1 Hz
            render_tui(now_us);
        }
    }
}

void SerialConsole::enter_tui(uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;
    if (session_start_us_ == 0) session_start_us_ = now_us;
    Mode prev = mode_;
    mode_ = Mode::Tui;
    esc_state_ = 0;
    tui_composing_ = false;
    tui_help_open_ = false;
    tui_csv_open_ = false;
    // Enter alternate screen buffer, hide cursor, clear screen
    write_str("\x1b[?1049h\x1b[?25l\x1b[2J\x1b[H");
    if (prev == Mode::Slip) {
        add_log(now_us, "Serial TUI started");
    }
    tui_dirty_ = true;
    render_tui(now_us);
}

void SerialConsole::enter_cli(uint64_t now_us, bool show_banner) {
    if (boot_us_ == 0) boot_us_ = now_us;
    if (session_start_us_ == 0) session_start_us_ = now_us;
    Mode prev = mode_;
    mode_ = Mode::Cli;
    esc_state_ = 0;
    cli_len_ = 0;
    cli_cursor_ = 0;
    cli_line_[0] = '\0';
    cli_hist_pos_ = -1;
    if (prev == Mode::Tui) {
        // Leave alternate screen buffer and restore cursor
        write_str("\x1b[?25h\x1b[?1049l");
    } else {
        write_str("\x1b[?25h");
    }
    if (show_banner) {
        write_fmt("\r\n%sSPLDSL Mini-ADSL Console%s (%s, %s)\r\n"
                  "Type '?' for help, 'configure terminal' for DSL line settings, 'tui' for TUI.\r\n\r\n",
                  kAnsiBold, kAnsiReset, hostname_, role_name(dsl_cfg_.role));
    }
    cli_print_prompt();
}

void SerialConsole::enter_slip() {
    if (mode_ == Mode::Tui) {
        write_str("\x1b[?25h\x1b[?1049l");
    } else if (mode_ == Mode::Cli) {
        write_str("\r\nReturning to binary SLIP mode (Web Serial)...\r\n");
    }
    mode_ = Mode::Slip;
    esc_state_ = 0;
    tui_composing_ = false;
    tui_help_open_ = false;
    tui_csv_open_ = false;
}

int SerialConsole::decode_escape_byte(uint8_t b) {
    if (esc_state_ == 0) {
        if (b == 0x1B) {
            esc_state_ = 1;
            esc_param_ = 0;
            return -1;
        }
        return static_cast<int>(b);
    }
    if (esc_state_ == 1) {
        if (b == '[' || b == 'O') {
            esc_state_ = 2;
            esc_param_ = 0;
            return -1;
        }
        esc_state_ = 0;
        if (b == 0x1B) return kKeyEsc;
        return static_cast<int>(b);
    }
    if (esc_state_ == 2) {
        if (b >= '0' && b <= '9') {
            esc_param_ = static_cast<uint8_t>(esc_param_ * 10u + (b - '0'));
            return -1;
        }
        esc_state_ = 0;
        switch (b) {
            case 'A': return kKeyUp;
            case 'B': return kKeyDown;
            case 'C': return kKeyRight;
            case 'D': return kKeyLeft;
            case 'H': return kKeyHome;
            case 'F': return kKeyEnd;
            case '~':
                if (esc_param_ == 3) return kKeyDelete;
                if (esc_param_ == 1 || esc_param_ == 7) return kKeyHome;
                if (esc_param_ == 4 || esc_param_ == 8) return kKeyEnd;
                return -1;
            default:
                return -1;
        }
    }
    esc_state_ = 0;
    return -1;
}

// ============================================================================
// TUI Input Handling
// ============================================================================

void SerialConsole::handle_tui_byte(uint8_t b, uint64_t now_us) {
    // Lone ESC closes help/zoom/compose if pressed twice or immediately handled on next key
    int key = decode_escape_byte(b);
    if (key < 0) return;

    if (tui_composing_) {
        handle_tui_compose_key(key, now_us);
    } else {
        handle_tui_key(key, now_us);
    }
    if (mode_ == Mode::Tui && !tui_csv_open_) {
        render_tui(now_us);
    }
}

void SerialConsole::handle_tui_compose_key(int key, uint64_t now_us) {
    if (key == kKeyEsc || key == 0x03) { // ESC or Ctrl-C cancels compose
        tui_composing_ = false;
        compose_len_ = 0;
        compose_buf_[0] = '\0';
        write_str("\x1b[?25l");
        return;
    }
    if (key == '\r' || key == '\n') {
        if (compose_len_ > 0) {
            compose_buf_[compose_len_] = '\0';
            action_send_text(compose_buf_, now_us);
        }
        tui_composing_ = false;
        compose_len_ = 0;
        compose_buf_[0] = '\0';
        write_str("\x1b[?25l");
        return;
    }
    if (key == 0x7F || key == 0x08) { // Backspace
        if (compose_len_ > 0) {
            compose_buf_[--compose_len_] = '\0';
        }
        return;
    }
    if (key >= 0x20 && key <= 0x7E && compose_len_ < kMaxTextPayload) {
        compose_buf_[compose_len_++] = static_cast<char>(key);
        compose_buf_[compose_len_] = '\0';
    }
}

void SerialConsole::handle_tui_key(int key, uint64_t now_us) {
    if (tui_csv_open_) {
        tui_csv_open_ = false;
        write_str("\x1b[2J\x1b[H");
        return;
    }
    if (tui_help_open_) {
        if (key == '?' || key == 'h' || key == 'H' || key == kKeyEsc || key == ' ' || key == '\r' || key == 'q') {
            tui_help_open_ = false;
        }
        return;
    }

    switch (key) {
        case '1': tui_page_ = TuiPage::Monitor; scope_zoomed_ = false; return;
        case '2': tui_page_ = TuiPage::Diagnostics; scope_zoomed_ = false; return;
        case '3': tui_page_ = TuiPage::EventLog; scope_zoomed_ = false; log_scroll_ = 0; return;
        case '4': tui_page_ = TuiPage::Messages; scope_zoomed_ = false; return;
        case '5': tui_page_ = TuiPage::Speedtest; scope_zoomed_ = false; return;

        case 'c':
        case 'C':
        case ':':
            enter_cli(now_us, true);
            return;

        case 'q':
        case 'Q':
            enter_slip();
            return;

        case '?':
        case 'h':
        case 'H':
            tui_help_open_ = true;
            return;

        case 'r':
        case 'R':
            action_retrain(now_us);
            return;

        case 't':
        case 'T':
            action_speedtest(!st_running_, now_us);
            return;

        case 'm':
        case 'M':
            tui_page_ = TuiPage::Messages;
            scope_zoomed_ = false;
            if (has_stats_ && raw_stats_.link_state == LinkState::Showtime && !st_running_) {
                tui_composing_ = true;
                compose_len_ = 0;
                compose_buf_[0] = '\0';
            }
            return;

        case 0x0C: // Ctrl-L force full redraw
            write_str("\x1b[2J\x1b[H");
            tui_dirty_ = true;
            return;

        default:
            break;
    }

    // Page-specific controls
    if (tui_page_ == TuiPage::Monitor) {
        switch (key) {
            case ' ':
                if (has_stats_ && raw_stats_.link_state == LinkState::Showtime) {
                    scope_paused_ = !scope_paused_;
                    if (!scope_paused_) captured_scope_ = raw_stats_;
                }
                return;
            case 'z':
            case 'Z':
                scope_zoomed_ = !scope_zoomed_;
                return;
            case kKeyEsc:
                if (scope_zoomed_) scope_zoomed_ = false;
                else {
                    scope_cursor_ = -1;
                    tone_cursor_ = -1;
                }
                return;
            case 's':
            case 'S':
                scope_samples_ = (scope_samples_ == 64) ? 16 : (scope_samples_ == 16) ? 32 : 64;
                if (scope_cursor_ >= scope_samples_) scope_cursor_ = static_cast<int8_t>(scope_samples_ - 1);
                return;
            case 'n':
            case 'N':
                if (!show_bits_) show_bits_ = true;
                show_snr_ = !show_snr_;
                return;
            case 'b':
            case 'B':
                if (!show_snr_) show_snr_ = true;
                show_bits_ = !show_bits_;
                return;
            case '\t':
                monitor_focus_ = static_cast<uint8_t>(monitor_focus_ ^ 1u);
                return;
            case kKeyLeft:
                if (monitor_focus_ == 0 || scope_zoomed_) {
                    if (scope_cursor_ < 0) scope_cursor_ = static_cast<int8_t>(scope_samples_ / 2);
                    else if (scope_cursor_ > 0) --scope_cursor_;
                } else {
                    if (tone_cursor_ < 0) tone_cursor_ = 16;
                    else if (tone_cursor_ > 0) --tone_cursor_;
                }
                return;
            case kKeyRight:
                if (monitor_focus_ == 0 || scope_zoomed_) {
                    if (scope_cursor_ < 0) scope_cursor_ = static_cast<int8_t>(scope_samples_ / 2);
                    else if (scope_cursor_ + 1 < scope_samples_) ++scope_cursor_;
                } else {
                    if (tone_cursor_ < 0) tone_cursor_ = 16;
                    else if (tone_cursor_ < 31) ++tone_cursor_;
                }
                return;
            default:
                break;
        }
    } else if (tui_page_ == TuiPage::EventLog) {
        if (key == kKeyUp && log_scroll_ > 0) --log_scroll_;
        else if (key == kKeyDown && log_scroll_ + 12 < log_count_) ++log_scroll_;
        else if (key == 'x' || key == 'X') {
            log_count_ = 0;
            log_head_ = 0;
            log_scroll_ = 0;
            add_log(now_us, "Event log cleared");
        } else if (key == 'e' || key == 'E') {
            dump_event_log_csv();
        }
    } else if (tui_page_ == TuiPage::Messages) {
        if (key == '\r' || key == '\n') {
            if (has_stats_ && raw_stats_.link_state == LinkState::Showtime && !st_running_) {
                tui_composing_ = true;
                compose_len_ = 0;
                compose_buf_[0] = '\0';
            }
        }
    } else if (tui_page_ == TuiPage::Speedtest) {
        if (key == '\r' || key == '\n' || key == ' ') {
            action_speedtest(!st_running_, now_us);
        }
    }
}

// ============================================================================
// TUI Rendering (80x24+ ANSI/VT100, mirrors WebUI)
// ============================================================================

void SerialConsole::render_tui(uint64_t now_us) {
    last_tui_render_us_ = now_us;
    tui_dirty_ = false;

    // Move home without full clear to avoid flicker
    write_str("\x1b[H");
    render_tui_header();
    render_tui_summary();

    if (tui_csv_open_) {
        tui_csv_open_ = false;
        write_str("\x1b[2J\x1b[H");
        return;
    }
    if (tui_help_open_) {
        render_tui_help_overlay();
    } else {
        switch (tui_page_) {
            case TuiPage::Monitor:     render_tui_monitor(); break;
            case TuiPage::Diagnostics: render_tui_diagnostics(); break;
            case TuiPage::EventLog:    render_tui_event_log(); break;
            case TuiPage::Messages:    render_tui_messages(); break;
            case TuiPage::Speedtest:   render_tui_speedtest(); break;
        }
    }

    render_tui_footer(now_us);
    write_str(kAnsiClearBelow);
    if (tui_composing_) {
        write_str("\x1b[?25h");
    } else {
        write_str("\x1b[?25l");
    }
}

void SerialConsole::render_tui_header() {
    // Row 1: Brand + Tabs + Node/CLI hint
    write_fmt("%s%s spldsl %s %s%-13s%s ",
              kAnsiBgBlue, kAnsiBold, kAnsiReset,
              kAnsiCyan, hostname_, kAnsiReset);

    const char* tab_names[5] = {"1:Mon", "2:Diag", "3:Log", "4:Msg", "5:Speed"};
    for (int i = 0; i < 5; ++i) {
        bool active = (static_cast<int>(tui_page_) == i);
        if (active) {
            write_fmt("%s%s %s %s ", kAnsiReverse, kAnsiBold, tab_names[i], kAnsiReset);
        } else {
            write_fmt("%s%s%s ", kAnsiDim, tab_names[i], kAnsiReset);
        }
    }
    write_fmt("%s[c]CLI%s%s\r\n", kAnsiBrightYellow, kAnsiReset, kAnsiClearEol);
}

void SerialConsole::render_tui_summary() {
    // Row 2: Summary strip (Link, SNR, Raw TX, Raw RX, RTT, RX Err, Retrain)
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;
    const char* link_col = linked ? kAnsiBrightGreen
                                  : (has_stats_ && raw_stats_.link_state != LinkState::Idle)
                                        ? kAnsiBrightYellow
                                        : kAnsiBrightRed;

    char snr_s[12] = "--", tx_s[12] = "--", rx_s[12] = "--", err_s[12] = "--";
    char rtt_s[12] = "--";
    if (linked) {
        format_fixed1(snr_s, sizeof(snr_s), s.snr_db);
        format_fixed1(tx_s, sizeof(tx_s), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f);
        format_fixed1(rx_s, sizeof(rx_s), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
        std::snprintf(rtt_s, sizeof(rtt_s), "%u", static_cast<unsigned>(s.rtt_ms));
        uint32_t attempts = raw_stats_.rx_frames_total + raw_stats_.crc_errors_total;
        if (attempts > 0) {
            format_fixed2(err_s, sizeof(err_s),
                          100.0f * static_cast<float>(raw_stats_.crc_errors_total) / static_cast<float>(attempts));
        }
    }

    const char* state_str = !dsl_cfg_.admin_up
                                ? "AdminDn"
                                : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle);
    write_fmt(" %s%-8s%s | SNR:%s%5s%sdB | TX:%s%5s%sk | RX:%s%5s%sk | RTT:%3sms | Err:%4s%% [r]%s\r\n",
              link_col, state_str, kAnsiReset,
              kAnsiBold, snr_s, kAnsiReset,
              kAnsiBold, tx_s, kAnsiReset,
              kAnsiBold, rx_s, kAnsiReset,
              rtt_s, err_s, kAnsiClearEol);
    write_fmt("%s--------------------------------------------------------------------------------%s%s\r\n",
              kAnsiDim, kAnsiReset, kAnsiClearEol);
}

void SerialConsole::render_tui_scope(int rows) {
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& d = captured_scope_;

    char vpp_s[12] = "--", bias_s[12] = "--";
    if (linked) {
        format_fixed3(vpp_s, sizeof(vpp_s), d.signal_vpp_mv / 1000.0f);
        format_fixed3(bias_s, sizeof(bias_s), d.dc_offset_mv / 1000.0f);
    }

    const char* focus_mark = (monitor_focus_ == 0 || scope_zoomed_) ? ">" : " ";
    write_fmt("%s%sWire voltage%s (250kHz ADC) Vpp:%sV DC:%sV [%u smp][s] %s%s%s [Space] [z]%s\r\n",
              focus_mark, kAnsiBold, kAnsiReset, vpp_s, bias_s,
              static_cast<unsigned>(scope_samples_),
              scope_paused_ ? kAnsiBrightYellow : kAnsiDim,
              scope_paused_ ? "PAUSED" : "LIVE  ",
              kAnsiReset, kAnsiClearEol);

    constexpr int kPlotW = 64;
    if (!linked) {
        for (int r = 0; r < rows; ++r) {
            if (r == rows / 2) {
                write_fmt("      |%26s%-12s%26s|%s\r\n", "",
                          link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle),
                          "", kAnsiClearEol);
            } else {
                write_fmt("      |%64s|%s\r\n", "", kAnsiClearEol);
            }
        }
        return;
    }

    // Map samples to plot columns
    int col_y[kPlotW];
    for (int x = 0; x < kPlotW; ++x) {
        int sidx = (x * (scope_samples_ - 1)) / (kPlotW - 1);
        float v = (1.0f + static_cast<float>(d.scope[sidx]) / 127.0f) * 1.65f;
        float norm = std::clamp(v / 3.3f, 0.0f, 1.0f);
        int y = static_cast<int>(std::lround((1.0f - norm) * static_cast<float>(rows - 1)));
        col_y[x] = std::clamp(y, 0, rows - 1);
    }
    int bias_y = static_cast<int>(std::lround((1.0f - std::clamp(d.dc_offset_mv / 3300.0f, 0.0f, 1.0f)) *
                                              static_cast<float>(rows - 1)));
    int cursor_x = -1;
    if (scope_cursor_ >= 0 && scope_cursor_ < scope_samples_) {
        cursor_x = (scope_cursor_ * (kPlotW - 1)) / std::max(1, scope_samples_ - 1);
    }

    for (int r = 0; r < rows; ++r) {
        const char* ylabel = "     ";
        if (r == 0) ylabel = "3.3 V";
        else if (r == rows / 2) ylabel = "1.65V";
        else if (r == rows - 1) ylabel = "0.0 V";

        write_fmt("%s%s%s|", kAnsiDim, ylabel, kAnsiReset);
        for (int x = 0; x < kPlotW; ++x) {
            bool on_wave = (col_y[x] == r);
            bool on_cursor = (x == cursor_x);
            if (on_wave && on_cursor) {
                write_fmt("%s@%s", kAnsiBold, kAnsiReset);
            } else if (on_wave) {
                write_fmt("%s*%s", kAnsiBrightCyan, kAnsiReset);
            } else if (on_cursor) {
                write_fmt("%s|%s", kAnsiWhite, kAnsiReset);
            } else if (r == bias_y) {
                write_fmt("%s-%s", kAnsiDim, kAnsiReset);
            } else {
                write_raw(reinterpret_cast<const uint8_t*>(" "), 1);
            }
        }
        write_fmt("|%s\r\n", kAnsiClearEol);
    }

    if (scope_cursor_ >= 0 && scope_cursor_ < scope_samples_) {
        float v = (1.0f + static_cast<float>(d.scope[scope_cursor_]) / 127.0f) * 1.65f;
        char vs[12];
        format_fixed3(vs, sizeof(vs), v);
        write_fmt("      Sample %2d: %s%s V%s  (Left/Right: inspect, Esc: clear)%s\r\n",
                  static_cast<int>(scope_cursor_), kAnsiBrightCyan, vs, kAnsiReset, kAnsiClearEol);
    }
}

void SerialConsole::render_tui_tones(int rows) {
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;
    const char* focus_mark = (monitor_focus_ == 1) ? ">" : " ";

    write_fmt("%s%sTone analysis%s %u tones | %s max | %s[n]SNR%s %s[b]Bits%s | [Tab]Focus%s\r\n",
              focus_mark, kAnsiBold, kAnsiReset,
              static_cast<unsigned>(linked ? raw_stats_.active_tones : 0),
              linked ? modulation_name(raw_stats_.max_mod_bits) : "--",
              show_snr_ ? kAnsiBrightBlue : kAnsiDim, kAnsiReset,
              show_bits_ ? kAnsiBrightYellow : kAnsiDim, kAnsiReset,
              kAnsiClearEol);

    if (!linked) {
        for (int r = 0; r < rows; ++r) {
            write_fmt("      |%64s|%s\r\n", "", kAnsiClearEol);
        }
        return;
    }

    float max_snr = 36.0f;
    for (size_t i = 0; i < kDmtNumTones; ++i) {
        float db = static_cast<float>(s.snr_per_tone[i]) * 0.25f;
        if (db > max_snr) max_snr = db;
    }
    max_snr = std::ceil(max_snr / 6.0f) * 6.0f;

    for (int r = 0; r < rows; ++r) {
        float row_db = max_snr * (1.0f - static_cast<float>(r) / static_cast<float>(rows));
        float row_bits = 6.0f * (1.0f - static_cast<float>(r) / static_cast<float>(rows));
        int db_lbl = static_cast<int>(std::lround(row_db));
        if (r == 0 || r == rows / 2 || r == rows - 1) {
            write_fmt("%s%3ddB%s|", kAnsiDim, db_lbl, kAnsiReset);
        } else {
            write_str("     |");
        }

        for (int t = 0; t < 32; ++t) {
            float db = static_cast<float>(s.snr_per_tone[t]) * 0.25f;
            uint8_t bits = raw_stats_.bits_per_tone[t];
            bool is_pilot = (t == static_cast<int>(kDmtPilotToneA) || t == static_cast<int>(kDmtPilotToneB));
            bool is_cur = (t == tone_cursor_);
            bool bit_mark = show_bits_ && bits > 0 &&
                            static_cast<int>(std::lround((1.0f - static_cast<float>(bits) / 6.0f) *
                                                         static_cast<float>(rows - 1))) == r;
            bool snr_bar = show_snr_ && (db >= row_db - (max_snr / static_cast<float>(rows)) * 0.5f) && db > 0.5f;

            if (bit_mark) {
                write_fmt("%s%c%s ", is_cur ? kAnsiReverse : kAnsiBrightYellow,
                          static_cast<char>('0' + bits), kAnsiReset);
            } else if (snr_bar) {
                const char* col = is_cur ? kAnsiReverse
                                         : is_pilot ? kAnsiCyan
                                                    : (bits > 0 ? kAnsiBrightBlue : kAnsiDim);
                write_fmt("%s#%s ", col, kAnsiReset);
            } else if (is_cur) {
                write_fmt("%s|%s ", kAnsiWhite, kAnsiReset);
            } else {
                write_str("  ");
            }
        }
        write_fmt("|%d%s\r\n", static_cast<int>(std::lround(row_bits)), kAnsiClearEol);
    }

    // Tone axis or inspection readout
    if (tone_cursor_ >= 0 && tone_cursor_ < 32) {
        int t = tone_cursor_;
        float freq_khz = (static_cast<float>(t) * 250.0f) / 64.0f;
        float db = static_cast<float>(s.snr_per_tone[t]) * 0.25f;
        char fs[12], ds[12];
        format_fixed2(fs, sizeof(fs), freq_khz);
        format_fixed1(ds, sizeof(ds), db);
        bool is_pilot = (t == static_cast<int>(kDmtPilotToneA) || t == static_cast<int>(kDmtPilotToneB));
        if (is_pilot) {
            write_fmt("      T%-2d %s kHz | %s dB | Pilot tone  (Left/Right: inspect)%s\r\n",
                      t, fs, ds, kAnsiClearEol);
        } else {
            write_fmt("      T%-2d %s kHz | %s dB | %u bits (%s)  (Left/Right: inspect)%s\r\n",
                      t, fs, ds, static_cast<unsigned>(raw_stats_.bits_per_tone[t]),
                      modulation_name(raw_stats_.bits_per_tone[t]), kAnsiClearEol);
        }
    } else {
        write_fmt("      %sT0      T4      T8(P)   T12     T16     T20     T24(P)  T28   T31%s%s\r\n",
                  kAnsiDim, kAnsiReset, kAnsiClearEol);
    }
}

void SerialConsole::render_tui_monitor() {
    if (scope_zoomed_) {
        render_tui_scope(scope_cursor_ >= 0 ? 15 : 16);
    } else {
        render_tui_scope(scope_cursor_ >= 0 ? 6 : 7);
        render_tui_tones(6);
    }
}

void SerialConsole::render_tui_diagnostics() {
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;

    auto fmt_or = [&](char* buf, size_t n, float v, int dec, const char* unit) {
        if (!linked || !std::isfinite(v)) {
            std::snprintf(buf, n, "--");
            return;
        }
        char num[16];
        if (dec == 0) std::snprintf(num, sizeof(num), "%d", static_cast<int>(std::lround(v)));
        else if (dec == 1) format_fixed1(num, sizeof(num), v);
        else format_fixed2(num, sizeof(num), v);
        std::snprintf(buf, n, "%s %s", num, unit);
    };

    char vpp[20], bias[20], rise[20], drift[20], atten[20], pnoise[20], floor_s[20], snr[20];
    char raw_tx[20], raw_rx[20], tx_dur[20], demod[20], rtt[20], err_rate[20];
    fmt_or(vpp, sizeof(vpp), s.signal_vpp_mv, 0, "mV");
    fmt_or(bias, sizeof(bias), s.dc_offset_mv, 0, "mV");
    fmt_or(rise, sizeof(rise), s.rc_rise_time_us, 1, "us");
    fmt_or(drift, sizeof(drift), s.clock_drift_ppm, 1, "ppm");
    fmt_or(atten, sizeof(atten), s.attenuation_db, 1, "dB");
    fmt_or(pnoise, sizeof(pnoise), s.preamble_noise_mv, 1, "mVrms");
    fmt_or(floor_s, sizeof(floor_s), s.noise_floor_db, 1, "dBFS");
    fmt_or(snr, sizeof(snr), s.snr_db, 1, "dB");
    fmt_or(raw_tx, sizeof(raw_tx), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f, 1, "kbps");
    fmt_or(raw_rx, sizeof(raw_rx), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f, 1, "kbps");
    fmt_or(tx_dur, sizeof(tx_dur), static_cast<float>(phy_.tx_dur_us) / 1000.0f, 2, "ms");
    fmt_or(demod, sizeof(demod), static_cast<float>(phy_.demod_us) / 1000.0f, 2, "ms");
    fmt_or(rtt, sizeof(rtt), static_cast<float>(s.rtt_ms), 0, "ms");

    uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
    uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;
    uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
    uint32_t fec_c = raw_stats_.fec_corrected_total - counter_base_fec_;
    uint32_t attempts = rx_f + crc_e;
    if (linked && attempts > 0) {
        fmt_or(err_rate, sizeof(err_rate), 100.0f * static_cast<float>(crc_e) / static_cast<float>(attempts), 2, "%");
    } else {
        std::snprintf(err_rate, sizeof(err_rate), "--");
    }

    write_fmt(" %sLINE DIAGNOSTICS — Mini-ADSL DMT (%s)%s%s\r\n\r\n",
              kAnsiBold, role_name(dsl_cfg_.role), kAnsiReset, kAnsiClearEol);

    write_fmt(" %sPhysical layer%s                        %sModulation & timing%s%s\r\n",
              kAnsiCyan, kAnsiReset, kAnsiCyan, kAnsiReset, kAnsiClearEol);
    write_fmt("  Peak-to-peak    : %-16s   Data tones      : %u%s\r\n",
              vpp, static_cast<unsigned>(linked ? raw_stats_.active_tones : 0), kAnsiClearEol);
    write_fmt("  Line DC bias    : %-16s   Max. modulation : %s%s\r\n",
              bias, linked ? modulation_name(raw_stats_.max_mod_bits) : "--", kAnsiClearEol);
    write_fmt("  Edge rise time  : %-16s   Raw TX          : %s%s\r\n", rise, raw_tx, kAnsiClearEol);
    write_fmt("  Clock drift     : %-16s   Raw RX          : %s%s\r\n", drift, raw_rx, kAnsiClearEol);
    write_fmt("  Est. attenuation: %-16s   TX duration     : %s%s\r\n", atten, tx_dur, kAnsiClearEol);
    write_fmt("  Preamble noise  : %-16s   RX demodulation : %s%s\r\n", pnoise, demod, kAnsiClearEol);
    write_fmt("  Quiet floor     : %-16s   Round trip      : %s%s\r\n", floor_s, rtt, kAnsiClearEol);
    write_fmt("  Signal-to-noise : %-16s   RX error rate   : %s%s\r\n\r\n", snr, err_rate, kAnsiClearEol);

    write_fmt(" %sTransport & PHY counters%s%s\r\n", kAnsiCyan, kAnsiReset, kAnsiClearEol);
    write_fmt("  TX frames : %-10lu   RX frames : %-10lu   FEC bits  : %lu%s\r\n",
              static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
              static_cast<unsigned long>(fec_c), kAnsiClearEol);
    write_fmt("  RX errors : %-10lu   TX stalls : %-10lu   Fail(ns=%lu hc=%lu tr=%lu pc=%lu)%s\r\n",
              static_cast<unsigned long>(crc_e),
              static_cast<unsigned long>(phy_.tx_stalls),
              static_cast<unsigned long>(phy_.fail_stages[2]),
              static_cast<unsigned long>(phy_.fail_stages[3]),
              static_cast<unsigned long>(phy_.fail_stages[5]),
              static_cast<unsigned long>(phy_.fail_stages[6]),
              kAnsiClearEol);
}

void SerialConsole::render_tui_event_log() {
    write_fmt(" %sEVENT LOG%s (%u entries)   [Up/Down]Scroll  [e]Export CSV  [x]Clear%s\r\n\r\n",
              kAnsiBold, kAnsiReset, static_cast<unsigned>(log_count_), kAnsiClearEol);

    if (log_count_ == 0) {
        write_fmt("  %s(no events recorded yet)%s%s\r\n", kAnsiDim, kAnsiReset, kAnsiClearEol);
        return;
    }

    constexpr size_t kMaxRows = 14;
    size_t shown = 0;
    for (size_t i = log_scroll_; i < log_count_ && shown < kMaxRows; ++i, ++shown) {
        // Show newest first (matches WebUI)
        size_t idx = (log_head_ + kMaxLogEntries - 1 - i) % kMaxLogEntries;
        char ts[12];
        format_uptime(logs_[idx].uptime_sec, ts, sizeof(ts));
        write_fmt("  %s%s%s  %s%s\r\n", kAnsiDim, ts, kAnsiReset, logs_[idx].text, kAnsiClearEol);
    }
}

void SerialConsole::render_tui_messages() {
    write_fmt(" %sMESSAGES (ARQ)%s   Status: %s%-22s%s   [Enter/m]Compose%s\r\n\r\n",
              kAnsiBold, kAnsiReset, kAnsiCyan, chat_status_, kAnsiReset, kAnsiClearEol);

    constexpr size_t kMaxRows = 12;
    size_t start = (msg_count_ > kMaxRows) ? (msg_count_ - kMaxRows) : 0;
    if (msg_count_ == 0) {
        write_fmt("  %s(no messages yet — press Enter or 'm' to compose when in Showtime)%s%s\r\n",
                  kAnsiDim, kAnsiReset, kAnsiClearEol);
    } else {
        for (size_t i = start; i < msg_count_; ++i) {
            size_t oldest = (msg_head_ + kMaxChatEntries - msg_count_) % kMaxChatEntries;
            const ChatEntry& e = msgs_[(oldest + i) % kMaxChatEntries];
            char ts[12];
            format_uptime(e.uptime_sec, ts, sizeof(ts));
            const char* tag_col = e.mine ? kAnsiBrightBlue : kAnsiBrightGreen;
            const char* tag = e.mine ? "TX" : "RX";
            const char* st_str = "";
            if (e.mine) {
                switch (e.status) {
                    case MsgStatus::Sending:     st_str = " [sending]"; break;
                    case MsgStatus::Delivered:   st_str = " [delivered]"; break;
                    case MsgStatus::Failed:      st_str = " [failed]"; break;
                    case MsgStatus::Unconfirmed: st_str = " [unconfirmed]"; break;
                    default: break;
                }
            }
            write_fmt("  %s%s%s %s[%s]%s #%u: %s%s%s%s\r\n",
                      kAnsiDim, ts, kAnsiReset,
                      tag_col, tag, kAnsiReset,
                      static_cast<unsigned>(e.seq), e.text,
                      (e.status == MsgStatus::Delivered) ? kAnsiGreen : kAnsiDim,
                      st_str, kAnsiClearEol);
        }
    }

    write_fmt("\r\n%s", kAnsiClearEol);
    if (tui_composing_) {
        write_fmt(" %sSend>%s %s%s\r\n", kAnsiBrightYellow, kAnsiReset, compose_buf_, kAnsiClearEol);
    } else {
        write_fmt(" %sPress [Enter] or [m] to write a message (max 64 bytes).%s%s\r\n",
                  kAnsiDim, kAnsiReset, kAnsiClearEol);
    }
}

void SerialConsole::render_tui_speedtest() {
    bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const char* label = speedtest_state_name(st_has_report_ ? st_latest_.state : SpeedTestState::Idle, linked);
    const char* action = st_running_ ? "[t/Enter] Stop test" : st_has_report_ ? "[t/Enter] Retest" : "[t/Enter] Run test";

    write_fmt(" %sBANDWIDTH TEST (Pico-to-Pico Wire)%s   %s%s%s%s\r\n\r\n",
              kAnsiBold, kAnsiReset,
              linked ? kAnsiBrightYellow : kAnsiDim, action, kAnsiReset, kAnsiClearEol);

    if (st_has_report_) {
        char kbps[16], sec_s[16], kb_s[16];
        format_fixed1(kbps, sizeof(kbps), static_cast<float>(st_latest_.bps) / 1000.0f);
        format_fixed1(sec_s, sizeof(sec_s), static_cast<float>(st_latest_.elapsed_ms) / 1000.0f);
        format_fixed1(kb_s, sizeof(kb_s), static_cast<float>(st_latest_.bytes_acked) / 1000.0f);
        write_fmt("  Goodput : %s%s kbps%s   Status: %s   Elapsed: %s s   Acked: %s kB%s\r\n\r\n",
                  kAnsiBrightGreen, kbps, kAnsiReset, label, sec_s, kb_s, kAnsiClearEol);
    } else {
        write_fmt("  Goodput : -- kbps   Status: %s%s\r\n\r\n", label, kAnsiClearEol);
    }

    // ASCII sparkline chart over 12s test window
    constexpr int kRows = 8;
    constexpr int kCols = 48;
    uint32_t peak = 1;
    for (size_t i = 0; i < st_sample_count_; ++i) {
        if (st_samples_[i].bps > peak) peak = st_samples_[i].bps;
    }

    uint32_t col_bps[kCols] = {};
    for (size_t i = 0; i < st_sample_count_; ++i) {
        int col = static_cast<int>((static_cast<uint64_t>(st_samples_[i].elapsed_ms) * (kCols - 1)) / kSpeedTestMs);
        col = std::clamp(col, 0, kCols - 1);
        col_bps[col] = st_samples_[i].bps;
    }
    // Fill forward between samples for a smooth bar graph
    uint32_t last = 0;
    int max_col = -1;
    if (st_sample_count_ > 0) {
        max_col = static_cast<int>((static_cast<uint64_t>(st_samples_[st_sample_count_ - 1].elapsed_ms) * (kCols - 1)) /
                                   kSpeedTestMs);
        max_col = std::clamp(max_col, 0, kCols - 1);
    }
    for (int c = 0; c <= max_col; ++c) {
        if (col_bps[c] > 0) last = col_bps[c];
        else col_bps[c] = last;
    }

    for (int r = 0; r < kRows; ++r) {
        uint32_t thresh = static_cast<uint32_t>(
            (static_cast<uint64_t>(peak) * static_cast<uint64_t>(kRows - r)) / static_cast<uint64_t>(kRows));
        if (r == 0 || r == kRows - 1) {
            write_fmt("  %4luk|", static_cast<unsigned long>(thresh / 1000u));
        } else {
            write_str("       |");
        }
        for (int c = 0; c < kCols; ++c) {
            if (c <= max_col && col_bps[c] >= thresh && col_bps[c] > 0) {
                write_fmt("%s#%s", kAnsiBrightBlue, kAnsiReset);
            } else {
                write_str(" ");
            }
        }
        write_fmt("|%s\r\n", kAnsiClearEol);
    }
    write_fmt("       +------------------------------------------------+%s\r\n", kAnsiClearEol);
    write_fmt("        0s                    6s                     12s%s\r\n", kAnsiClearEol);
}

void SerialConsole::render_tui_help_overlay() {
    write_fmt(" %sKEYBOARD SHORTCUTS (press any key to close)%s%s\r\n\r\n",
              kAnsiBold, kAnsiReset, kAnsiClearEol);
    write_fmt("  Navigation : [1] Monitor  [2] Diagnostics  [3] Event Log  [4] Messages  [5] Speed%s\r\n", kAnsiClearEol);
    write_fmt("  Modes      : [c] or [:] Cisco-like CLI     [q] Exit to SLIP (Web Serial)%s\r\n", kAnsiClearEol);
    write_fmt("  Actions    : [r] Retrain DMT link          [t] Start/Stop Bandwidth Test%s\r\n", kAnsiClearEol);
    write_fmt("               [m] Compose ARQ message       [Ctrl-L] Force redraw%s\r\n", kAnsiClearEol);
    write_fmt("  Monitor    : [Space] Pause/Resume scope    [s] Cycle 16/32/64 samples%s\r\n", kAnsiClearEol);
    write_fmt("               [z] Zoom scope                [n] Toggle SNR   [b] Toggle Bits%s\r\n", kAnsiClearEol);
    write_fmt("               [Tab] Switch Scope/Tones      [Left/Right] Inspect sample/tone%s\r\n", kAnsiClearEol);
    write_fmt("  Event Log  : [Up/Down] Scroll              [e] Dump CSV     [x] Clear log%s\r\n", kAnsiClearEol);
}

void SerialConsole::render_tui_footer(uint64_t now_us) {
    uint32_t up_sec = static_cast<uint32_t>((now_us - session_start_us_) / 1000000ULL);
    char up_s[12];
    format_uptime(up_sec, up_s, sizeof(up_s));

    float tx_k = 0.0f, rx_k = 0.0f;
    compute_throughput_kbps(now_us, tx_k, rx_k);
    char pay_s[12];
    format_fixed2(pay_s, sizeof(pay_s), tx_k + rx_k);

    write_fmt("%s--------------------------------------------------------------------------------%s%s\r\n",
              kAnsiDim, kAnsiReset, kAnsiClearEol);
    write_fmt(" %s | %lu TX / %lu RX | Payload %s kbps | %s[c]CLI [r]Retrain [?]Help [q]SLIP%s%s",
              up_s,
              static_cast<unsigned long>(raw_stats_.tx_frames_total),
              static_cast<unsigned long>(raw_stats_.rx_frames_total),
              pay_s,
              kAnsiDim, kAnsiReset, kAnsiClearEol);
}

void SerialConsole::dump_event_log_csv() {
    // Temporarily leave alt-screen? Better: print CSV cleanly in CLI mode or clear screen in TUI.
    write_str("\x1b[2J\x1b[H");
    write_str("Time,Event\r\n");
    for (size_t i = 0; i < log_count_; ++i) {
        size_t oldest = (log_head_ + kMaxLogEntries - log_count_) % kMaxLogEntries;
        const LogEntry& e = logs_[(oldest + i) % kMaxLogEntries];
        char ts[12];
        format_uptime(e.uptime_sec, ts, sizeof(ts));
        write_fmt("%s,\"%s\"\r\n", ts, e.text);
    }
    write_str("\r\n(CSV printed — press any key to return to TUI)\r\n");
    tui_csv_open_ = true;
}

} // namespace spldsl

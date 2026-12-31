#include "serial_console.hpp"
#include "spldsl/version.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace spldsl {

#if PICO_ON_DEVICE
char SerialConsole::output_[4096] __attribute__((section(".scratch_x.console")));
#endif

namespace {

constexpr const char* kAnsiReset = "\x1b[0m";
constexpr const char* kAnsiBold = "\x1b[1m";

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
    dsl_cfg_.operating_mode = (default_role == NodeRole::Slave)
                                  ? OperatingMode::Auto
                                  : OperatingMode::Glite;
    dsl_cfg_.phy_mode = PhyMode::Dmt;
    if (default_role == NodeRole::Slave) {
        wifi_cfg_.admin_up = true;
        std::snprintf(wifi_cfg_.ssid, sizeof(wifi_cfg_.ssid), "SPLDSL-CPE");
        std::snprintf(wifi_cfg_.psk, sizeof(wifi_cfg_.psk), "spldsl1234");
    }
    phy_.live_cfg = dsl_cfg_;
    phy_.active_mode = OperatingMode::Glite;
    saved_crc_ = make_persisted_state().crc32;
}

PersistedConfig SerialConsole::make_persisted_state() const {
    if (default_role_ == NodeRole::Slave) {
        return PersistedConfig::from_slave_state(hostname_, dsl_cfg_, wifi_cfg_, cpe_cfg_);
    }
    return PersistedConfig::from_state(hostname_, dsl_cfg_, wifi_cfg_, dslam_cfg_);
}

void SerialConsole::apply_persisted_config(const PersistedConfig& cfg) {
    if (!cfg.is_valid()) return;
    if (cfg.hostname[0]) {
        std::snprintf(hostname_, sizeof(hostname_), "%s", cfg.hostname);
    }
    dsl_cfg_ = cfg.to_modem_config();
    wifi_cfg_ = cfg.to_wifi_config();
    dslam_cfg_ = cfg.to_dslam_config();
    cpe_cfg_ = cfg.to_cpe_config();
    // Node role is fixed per board at build time.
    dsl_cfg_.role = default_role_;
    if (default_role_ == NodeRole::Master && dsl_cfg_.operating_mode == OperatingMode::Auto) {
        dsl_cfg_.operating_mode = OperatingMode::Glite;
    }
    if (dsl_cfg_.operating_mode == OperatingMode::Css) {
        dsl_cfg_.phy_mode = PhyMode::Css;
    } else if (dsl_cfg_.operating_mode == OperatingMode::Spldsl) {
        dsl_cfg_.phy_mode = PhyMode::Dmt;
    }
    if (dsl_cfg_.operating_mode == OperatingMode::Glite && dsl_cfg_.max_mod_bits < 2) {
        dsl_cfg_.max_mod_bits = 2;
    }
    phy_.live_cfg = dsl_cfg_;
    phy_.active_mode = (dsl_cfg_.operating_mode == OperatingMode::Auto)
                           ? OperatingMode::Glite
                           : dsl_cfg_.operating_mode;
    saved_crc_ = make_persisted_state().crc32;
}

void SerialConsole::on_net_log(const char* msg, uint64_t now_us) {
    if (!msg || !msg[0]) return;
    add_log(now_us, "%s", msg);
    if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None &&
        !ping_active_ && !ip_ping_active_ && !dial_active_) {
        cli_async_notify("%s", msg);
    }
}

void SerialConsole::on_icmp_reply(uint32_t src_ip, uint16_t id, uint16_t seq, uint8_t /*ttl*/, uint64_t now_us) {
    if (!ip_ping_active_ || !ip_ping_waiting_ || ip_ping_is_v6_) return;
    if (src_ip != ip_ping_dst_ || id != ip_ping_id_ || seq != ip_ping_seq_) return;
    ip_ping_waiting_ = false;
    ++ip_ping_ok_;
    uint32_t rtt_ms = (now_us >= ip_ping_sent_us_)
                          ? static_cast<uint32_t>((now_us - ip_ping_sent_us_) / 1000ULL)
                          : 0;
    if (ip_ping_ok_ == 1 || rtt_ms < ip_ping_rtt_min_ms_) ip_ping_rtt_min_ms_ = rtt_ms;
    if (rtt_ms > ip_ping_rtt_max_ms_) ip_ping_rtt_max_ms_ = rtt_ms;
    ip_ping_rtt_sum_ms_ += rtt_ms;
    if (monitor_view_ == MonitorView::None) write_str("!");
    if (ip_ping_sent_ >= ip_ping_total_) {
        cli_finish_ip_ping(now_us, false);
        if (session_active_ && monitor_view_ == MonitorView::None) cli_print_prompt();
    } else {
        ip_ping_next_send_us_ = now_us + 250000ULL;
    }
}

void SerialConsole::on_icmp6_reply(const ipv6::Ipv6Addr& src_ip, uint16_t id, uint16_t seq, uint8_t /*hop_limit*/, uint64_t now_us) {
    if (!ip_ping_active_ || !ip_ping_waiting_ || !ip_ping_is_v6_) return;
    if (src_ip != ip_ping_dst6_ || id != ip_ping_id_ || seq != ip_ping_seq_) return;
    ip_ping_waiting_ = false;
    ++ip_ping_ok_;
    uint32_t rtt_ms = (now_us >= ip_ping_sent_us_)
                          ? static_cast<uint32_t>((now_us - ip_ping_sent_us_) / 1000ULL)
                          : 0;
    if (ip_ping_ok_ == 1 || rtt_ms < ip_ping_rtt_min_ms_) ip_ping_rtt_min_ms_ = rtt_ms;
    if (rtt_ms > ip_ping_rtt_max_ms_) ip_ping_rtt_max_ms_ = rtt_ms;
    ip_ping_rtt_sum_ms_ += rtt_ms;
    if (monitor_view_ == MonitorView::None) write_str("!");
    if (ip_ping_sent_ >= ip_ping_total_) {
        cli_finish_ip_ping(now_us, false);
        if (session_active_ && monitor_view_ == MonitorView::None) cli_print_prompt();
    } else {
        ip_ping_next_send_us_ = now_us + 250000ULL;
    }
}

void SerialConsole::write_raw(const uint8_t* data, size_t len) {
    if (collecting_) {
        const size_t n = std::min(len, sizeof(output_) - 1 - output_len_);
        std::memcpy(output_ + output_len_, data, n);
        output_len_ += n;
        truncated_ |= n != len;
        return;
    }
    if (output_fn_ && data && len > 0) {
        output_fn_(data, len, user_);
    }
}

void SerialConsole::write_str(const char* s) {
    if (!s) return;
    write_raw(reinterpret_cast<const uint8_t*>(s), std::strlen(s));
}

void SerialConsole::write_fmt(const char* fmt, ...) {
    char buf[1024];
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
        case 3: return "8-QAM";
        case 4: return "16-QAM";
        case 5: return "32-QAM";
        case 6: return "64-QAM";
        case 7: return "128-QAM";
        case 8: return "256-QAM";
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
    if (!has_stats_ || snap.link_state != LinkState::Showtime ||
        smooth_stats_.link_state != LinkState::Showtime || smooth_stats_.phy_mode != snap.phy_mode) {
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
    return ok;
}

bool SerialConsole::action_apply_config(uint64_t now_us, const char* log_reason) {
    uint16_t tdd_ms = static_cast<uint16_t>(std::clamp<uint32_t>(dsl_cfg_.tdd_slot_us / 1000u, 50u, 500u));
    uint16_t st_ms = static_cast<uint16_t>(std::clamp<uint32_t>(dsl_cfg_.stats_interval_us / 1000u, 100u, 2000u));
    uint8_t pkt[cfgpkt::kTotalBytes];
    std::memset(pkt, 0, sizeof(pkt));
    pkt[0] = static_cast<uint8_t>(BleMsgType::Config);
    pkt[1] = 2; // Extended full DSL config update
    pkt[cfgpkt::kRole] = static_cast<uint8_t>(dsl_cfg_.role);
    pkt[cfgpkt::kAdminUp] = dsl_cfg_.admin_up ? 1 : 0;
    pkt[cfgpkt::kSnrMarginDb] = dsl_cfg_.snr_margin_db;
    pkt[cfgpkt::kMaxModBits] = dsl_cfg_.max_mod_bits;
    pkt[cfgpkt::kSraEnabled] = dsl_cfg_.sra_enabled ? 1 : 0;
    pkt[cfgpkt::kToneMask + 0] = static_cast<uint8_t>(dsl_cfg_.tone_mask & 0xFFu);
    pkt[cfgpkt::kToneMask + 1] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 8) & 0xFFu);
    pkt[cfgpkt::kToneMask + 2] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 16) & 0xFFu);
    pkt[cfgpkt::kToneMask + 3] = static_cast<uint8_t>((dsl_cfg_.tone_mask >> 24) & 0xFFu);
    pkt[cfgpkt::kTddSlotMs] = static_cast<uint8_t>(tdd_ms & 0xFFu);
    pkt[cfgpkt::kTddSlotMs + 1] = static_cast<uint8_t>((tdd_ms >> 8) & 0xFFu);
    pkt[cfgpkt::kStatsIntervalMs] = static_cast<uint8_t>(st_ms & 0xFFu);
    pkt[cfgpkt::kStatsIntervalMs + 1] = static_cast<uint8_t>((st_ms >> 8) & 0xFFu);
    pkt[cfgpkt::kPhyMode] = static_cast<uint8_t>(dsl_cfg_.phy_mode);
    pkt[cfgpkt::kVoicePolicy] = static_cast<uint8_t>(dsl_cfg_.voice_codec_policy);
    pkt[cfgpkt::kOperatingMode] = static_cast<uint8_t>(dsl_cfg_.operating_mode);
    bool ok = tx_fn_ ? tx_fn_(pkt, sizeof(pkt), user_) : false;
    if (ok && log_reason) {
        add_log(now_us, "%s", log_reason);
    }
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
        st_latest_ = {0, 0, 0, 0, 0, 0, SpeedTestState::Running};
        add_log(now_us, phy_.active_mode == OperatingMode::Glite
                            ? "Bandwidth test started (12s full-duplex)"
                            : "Bandwidth test started (6s TX + 6s RX)");
    } else if (!start && ok) {
        st_running_ = false;
        add_log(now_us, "Bandwidth test stop requested");
    }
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
    return ok;
}

void SerialConsole::on_rx_byte(uint8_t b, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;

    if (b == '\n' && last_cr_) {
        last_cr_ = false;
        return;
    }
    last_cr_ = b == '\r';
    if (!session_active_) {
        if (b == '\r' || b == '\n' || b == 0x0C || b == 0x1B || (b >= 0x20 && b <= 0x7E)) {
            start_session(now_us, true);
        }
        return;
    }

    if (ping_active_) {
        if (ping_waiting_ack_ && now_us >= ping_sent_us_ + 2000000ULL) {
            ping_waiting_ack_ = false;
            if (monitor_view_ == MonitorView::None) write_str(".");
            if (ping_sent_ >= ping_total_) {
                cli_finish_ping(now_us, false);
            } else {
                ping_next_send_us_ = now_us + 250000ULL;
            }
        } else if (!ping_waiting_ack_ && ping_sent_ < ping_total_ && now_us >= ping_next_send_us_) {
            cli_send_next_ping(now_us);
        }
    }
    if (dial_active_) {
        if (!dial_acked_ && now_us >= dial_start_us_ + 2000000ULL) {
            if (monitor_view_ == MonitorView::None) write_str(".");
            cli_finish_dial(now_us, false, false);
        } else if (dial_acked_) {
            uint64_t elapsed_ms = (now_us >= dial_ack_us_) ? ((now_us - dial_ack_us_) / 1000ULL) : 0;
            uint8_t target_dots = static_cast<uint8_t>(std::min<uint64_t>(6ULL, elapsed_ms / 1000ULL + 1ULL));
            while (dial_dots_printed_ < target_dots) {
                if (monitor_view_ == MonitorView::None) write_str(".");
                ++dial_dots_printed_;
            }
            if (elapsed_ms >= 6000ULL) {
                cli_finish_dial(now_us, false, true);
            }
        }
    }
    if (retrain_test_active_ && now_us >= retrain_start_us_ + 15000000ULL) {
        retrain_test_active_ = false;
        add_log(now_us, "Retrain test FAIL (timeout)");
        if (monitor_view_ == MonitorView::None) {
            cli_async_notify("%%TEST-4-RETRAIN: FAIL (did not reach Showtime within 15 s; state=%s)",
                             link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle));
        }
    }

    handle_cli_byte(b, now_us);
}

void SerialConsole::on_usb_disconnected() {
    last_cr_ = false;
    esc_state_ = 0;
    monitor_view_ = MonitorView::None;
    ping_active_ = false;
    ping_waiting_ack_ = false;
    ip_ping_active_ = false;
    ip_ping_waiting_ = false;
    dial_active_ = false;
    dial_acked_ = false;
    retrain_test_active_ = false;
    cli_mode_ = CliMode::User;
    session_active_ = false;
}

void SerialConsole::on_stats_update(const StatsSnapshot& snap, const PhyCounters& phy, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;
    phy_ = phy;
    bool prev_had = has_stats_;
    LinkState prev_link = last_link_state_;
    raw_stats_ = snap;
    smooth_stats(snap, now_us);
    has_stats_ = true;
    last_link_state_ = snap.link_state;

    if (!prev_had || prev_link != snap.link_state) {
        audio_.on_link_state_change(snap.link_state, now_us);
        bool linked = (snap.link_state == LinkState::Showtime);
        std::snprintf(chat_status_, sizeof(chat_status_), "%s", linked ? "ARQ ready" : "Waiting for link");
        if (!linked && st_running_) {
            st_running_ = false;
            st_latest_.state = SpeedTestState::LinkLost;
        }
        add_log(now_us, "Link -> %s", link_state_name(snap.link_state));
        if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
            cli_async_notify("%%DSL-5-LINK: Interface dsl 0 changed state to %s",
                             link_state_name(snap.link_state));
        }
    }

    if (retrain_test_active_) {
        if (snap.link_state != LinkState::Showtime) {
            retrain_saw_non_showtime_ = true;
        } else if (retrain_saw_non_showtime_ || (now_us >= retrain_start_us_ + 500000ULL)) {
            retrain_test_active_ = false;
            uint32_t elapsed_ms = static_cast<uint32_t>((now_us - retrain_start_us_) / 1000ULL);
            char tx_k[16], rx_k[16], snr_s[16];
            format_fixed1(tx_k, sizeof(tx_k), static_cast<float>(snap.tx_bitrate_bps) / 1000.0f);
            format_fixed1(rx_k, sizeof(rx_k), static_cast<float>(snap.rx_bitrate_bps) / 1000.0f);
            format_fixed1(snr_s, sizeof(snr_s), snap.snr_db);
            add_log(now_us, "Retrain test PASS (%lu ms)", static_cast<unsigned long>(elapsed_ms));
            if (session_active_ && monitor_view_ == MonitorView::None) {
                cli_async_notify("%%TEST-6-RETRAIN: PASS in %lu ms (Showtime, %u tones, TX %s / RX %s kbps, SNR %s dB)",
                                 static_cast<unsigned long>(elapsed_ms),
                                 static_cast<unsigned>(snap.active_tones), tx_k, rx_k, snr_s);
            }
        }
    }

    if (session_active_ && monitor_view_ != MonitorView::None) {
        cli_render_monitor(now_us);
    }
}

void SerialConsole::on_rx_packet(const uint8_t* data, size_t len, uint64_t now_us) {
    if (boot_us_ == 0) boot_us_ = now_us;
    if (!data || len < 2) return;

    if (session_active_) {
        if (ping_active_) {
            if (ping_waiting_ack_ && now_us >= ping_sent_us_ + 2000000ULL) {
                ping_waiting_ack_ = false;
                if (monitor_view_ == MonitorView::None) write_str(".");
                if (ping_sent_ >= ping_total_) {
                    cli_finish_ping(now_us, false);
                } else {
                    ping_next_send_us_ = now_us + 250000ULL;
                }
            } else if (!ping_waiting_ack_ && ping_sent_ < ping_total_ && now_us >= ping_next_send_us_) {
                cli_send_next_ping(now_us);
            }
        }
        if (ip_ping_active_) {
            if (ip_ping_waiting_ && now_us >= ip_ping_sent_us_ + 1000000ULL) {
                ip_ping_waiting_ = false;
                if (monitor_view_ == MonitorView::None) write_str(".");
                if (ip_ping_sent_ >= ip_ping_total_) {
                    cli_finish_ip_ping(now_us, false);
                    if (session_active_ && monitor_view_ == MonitorView::None) cli_print_prompt();
                } else {
                    ip_ping_next_send_us_ = now_us + 250000ULL;
                }
            } else if (!ip_ping_waiting_ && ip_ping_sent_ < ip_ping_total_ && now_us >= ip_ping_next_send_us_) {
                cli_send_next_ip_ping(now_us);
            }
        }
        if (dial_active_) {
            if (!dial_acked_ && now_us >= dial_start_us_ + 2000000ULL) {
                if (monitor_view_ == MonitorView::None) write_str(".");
                cli_finish_dial(now_us, false, false);
            } else if (dial_acked_) {
                uint64_t elapsed_ms = (now_us >= dial_ack_us_) ? ((now_us - dial_ack_us_) / 1000ULL) : 0;
                uint8_t target_dots = static_cast<uint8_t>(std::min<uint64_t>(6ULL, elapsed_ms / 1000ULL + 1ULL));
                while (dial_dots_printed_ < target_dots) {
                    if (monitor_view_ == MonitorView::None) write_str(".");
                    ++dial_dots_printed_;
                }
                if (elapsed_ms >= 6000ULL) {
                    cli_finish_dial(now_us, false, true);
                }
            }
        }
        if (retrain_test_active_ && now_us >= retrain_start_us_ + 15000000ULL) {
            retrain_test_active_ = false;
            add_log(now_us, "Retrain test FAIL (timeout)");
            if (monitor_view_ == MonitorView::None) {
                cli_async_notify("%%TEST-4-RETRAIN: FAIL (did not reach Showtime within 15 s; state=%s)",
                                 link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle));
            }
        }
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
        if (len >= 21) {
            s.rx_bytes = static_cast<uint32_t>(data[12]) | (static_cast<uint32_t>(data[13]) << 8) |
                         (static_cast<uint32_t>(data[14]) << 16) | (static_cast<uint32_t>(data[15]) << 24);
            s.rx_bps = static_cast<uint32_t>(data[16]) | (static_cast<uint32_t>(data[17]) << 8) |
                       (static_cast<uint32_t>(data[18]) << 16) | (static_cast<uint32_t>(data[19]) << 24);
            s.phase = data[20];
        } else {
            s.rx_bytes = 0;
            s.rx_bps = 0;
            s.phase = (s.elapsed_ms >= kSpeedTestMs / 2) ? 1u : 0u;
        }

        bool was_running = st_running_;
        st_running_ = (s.state == SpeedTestState::Running);
        st_has_report_ = true;
        st_latest_ = s;

        if (was_running && !st_running_) {
            char tx_k[16], rx_k[16];
            format_fixed1(tx_k, sizeof(tx_k), static_cast<float>(s.bps) / 1000.0f);
            format_fixed1(rx_k, sizeof(rx_k), static_cast<float>(s.rx_bps) / 1000.0f);
            bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
            add_log(now_us, "Bandwidth test %s (TX %s / RX %s kbps)",
                    speedtest_state_name(s.state, linked), tx_k, rx_k);
            if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
                cli_async_notify("%%SPEEDTEST-6-DONE: %s, TX %s kbps (%lu B) / RX %s kbps (%lu B) in %u ms",
                                 speedtest_state_name(s.state, linked),
                                 tx_k, static_cast<unsigned long>(s.bytes_acked),
                                 rx_k, static_cast<unsigned long>(s.rx_bytes),
                                 static_cast<unsigned>(s.elapsed_ms));
            }
        }
        return;
    }

    // Dedicated G.992.2 ATM echo-probe reply (2 bytes). The peer's transceiver answers
    // PingReq directly, so a probe never becomes a chat message on the peer and this is
    // the only place the initiator sees it. Stale/unsolicited ids are ignored.
    if (type == BleMsgType::Ping && len >= 2) {
        if (ping_active_ && ping_waiting_ack_ && data[1] == ping_id_) {
            ping_waiting_ack_ = false;
            uint32_t rtt_ms = static_cast<uint32_t>((now_us - ping_sent_us_) / 1000ULL);
            if (ping_ok_ == 0 || rtt_ms < ping_rtt_min_ms_) ping_rtt_min_ms_ = rtt_ms;
            if (rtt_ms > ping_rtt_max_ms_) ping_rtt_max_ms_ = rtt_ms;
            ping_rtt_sum_ms_ += rtt_ms;
            ++ping_ok_;
            if (session_active_ && monitor_view_ == MonitorView::None) {
                write_str("!");
            }
            if (ping_sent_ >= ping_total_) {
                cli_finish_ping(now_us, false);
            } else {
                ping_next_send_us_ = now_us + 350000ULL;
            }
        }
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

        if (std::strcmp(e.text, "/dial") == 0) {
            if (dsl_cfg_.role == NodeRole::Master) {
                audio_.play_ote_ring(now_us);
            }
            add_log(now_us, "Incoming OTE ring from peer (#%u)", static_cast<unsigned>(e.seq));
            if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
                cli_async_notify("%%DIAL-6-RING: Incoming OTE ring (#%u)",
                                 static_cast<unsigned>(e.seq));
            }
        } else {
            add_log(now_us, "Message received (#%u)", static_cast<unsigned>(e.seq));
            if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
                cli_async_notify("%%ARQ-6-RX: #%u \"%s\"", static_cast<unsigned>(e.seq), e.text);
            }
        }
    } else if (type == BleMsgType::TextAck) {
        uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
        if (dial_active_ && !dial_acked_ && seq == dial_seq_) {
            dial_acked_ = true;
            dial_ack_us_ = now_us;
            dial_dots_printed_ = 1;
            if (session_active_ && monitor_view_ == MonitorView::None) {
                write_str(".");
            }
            return;
        }
        for (size_t i = 0; i < msg_count_; ++i) {
            size_t idx = (msg_head_ + kMaxChatEntries - 1 - i) % kMaxChatEntries;
            ChatEntry& e = msgs_[idx];
            if (e.mine && e.seq == seq && e.status == MsgStatus::Sending) {
                e.status = MsgStatus::Delivered;
                record_throughput(now_us, e.payload_len, true);
                std::snprintf(chat_status_, sizeof(chat_status_), "Delivered #%u", static_cast<unsigned>(seq));
                add_log(now_us, "Message acknowledged #%u", static_cast<unsigned>(seq));
                if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
                    cli_async_notify("%%ARQ-6-ACK: Message #%u delivered", static_cast<unsigned>(seq));
                }
                break;
            }
        }
    } else if (type == BleMsgType::TextFail) {
        // The modem's ARQ exhausted its bounded retransmissions for this message.
        uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
        for (size_t i = 0; i < msg_count_; ++i) {
            size_t idx = (msg_head_ + kMaxChatEntries - 1 - i) % kMaxChatEntries;
            ChatEntry& e = msgs_[idx];
            if (e.mine && e.seq == seq && e.status == MsgStatus::Sending) {
                e.status = MsgStatus::Failed;
                std::snprintf(chat_status_, sizeof(chat_status_), "Failed #%u", static_cast<unsigned>(seq));
                add_log(now_us, "Message #%u not acknowledged (ARQ retries exhausted)",
                        static_cast<unsigned>(seq));
                if (session_active_ && cli_term_monitor_ && monitor_view_ == MonitorView::None) {
                    cli_async_notify("%%ARQ-5-FAIL: Message #%u not acknowledged after retries",
                                     static_cast<unsigned>(seq));
                }
                break;
            }
        }
    } else if (type == BleMsgType::Voice) {
        record_throughput(now_us, len - 3, false);
    }
}

void SerialConsole::tick(uint64_t now_us, bool usb_connected) {
    if (boot_us_ == 0) boot_us_ = now_us;
    audio_.tick(now_us);
    if (!usb_connected) {
        if (session_active_) on_usb_disconnected();
        return;
    }

    if (session_active_) {
        if (ping_active_) {
            if (ping_waiting_ack_ && now_us >= ping_sent_us_ + 2000000ULL) {
                ping_waiting_ack_ = false;
                if (monitor_view_ == MonitorView::None) write_str(".");
                if (ping_sent_ >= ping_total_) {
                    cli_finish_ping(now_us, false);
                } else {
                    ping_next_send_us_ = now_us + 250000ULL;
                }
            } else if (!ping_waiting_ack_ && ping_sent_ < ping_total_ && now_us >= ping_next_send_us_) {
                cli_send_next_ping(now_us);
            }
        }
        if (ip_ping_active_) {
            if (ip_ping_waiting_ && now_us >= ip_ping_sent_us_ + 1000000ULL) {
                ip_ping_waiting_ = false;
                if (monitor_view_ == MonitorView::None) write_str(".");
                if (ip_ping_sent_ >= ip_ping_total_) {
                    cli_finish_ip_ping(now_us, false);
                    if (session_active_ && monitor_view_ == MonitorView::None) cli_print_prompt();
                } else {
                    ip_ping_next_send_us_ = now_us + 250000ULL;
                }
            } else if (!ip_ping_waiting_ && ip_ping_sent_ < ip_ping_total_ && now_us >= ip_ping_next_send_us_) {
                cli_send_next_ip_ping(now_us);
            }
        }
        if (dial_active_) {
            if (!dial_acked_ && now_us >= dial_start_us_ + 2000000ULL) {
                if (monitor_view_ == MonitorView::None) write_str(".");
                cli_finish_dial(now_us, false, false);
            } else if (dial_acked_) {
                uint64_t elapsed_ms = (now_us >= dial_ack_us_) ? ((now_us - dial_ack_us_) / 1000ULL) : 0;
                uint8_t target_dots = static_cast<uint8_t>(std::min<uint64_t>(6ULL, elapsed_ms / 1000ULL + 1ULL));
                while (dial_dots_printed_ < target_dots) {
                    if (monitor_view_ == MonitorView::None) write_str(".");
                    ++dial_dots_printed_;
                }
                if (elapsed_ms >= 6000ULL) {
                    cli_finish_dial(now_us, false, true);
                }
            }
        }
        if (retrain_test_active_ && now_us >= retrain_start_us_ + 15000000ULL) {
            retrain_test_active_ = false;
            add_log(now_us, "Retrain test FAIL (timeout)");
            if (monitor_view_ == MonitorView::None) {
                cli_async_notify("%%TEST-4-RETRAIN: FAIL (did not reach Showtime within 15 s; state=%s)",
                                 link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle));
            }
        }
    }
}

void SerialConsole::start_session(uint64_t now_us, bool show_banner) {
    if (boot_us_ == 0) boot_us_ = now_us;
    session_active_ = true;
    dialog_ = Dialog::None;
    cli_mode_ = CliMode::User;
    cli_hist_count_ = cli_hist_head_ = 0;
    output_len_ = output_pos_ = 0;
    overflow_ = false;
    terminal_length_ = 24;
    cli_term_monitor_ = true;
    esc_state_ = 0;
    cli_len_ = 0;
    cli_cursor_ = 0;
    cli_line_[0] = '\0';
    cli_hist_pos_ = -1;
    write_str("\x1b[?25h");
    if (show_banner) {
        write_fmt("\r\n%sSPLDSL Console " SPLDSL_BUILD_VERSION "%s (%s, %s)\r\n"
                  "Type '?' for help or 'enable' for privileged EXEC.\r\n\r\n",
                  kAnsiBold, kAnsiReset, hostname_, role_name(dsl_cfg_.role));
    }
    cli_print_prompt();
}

void SerialConsole::end_session() {
    if (monitor_view_ != MonitorView::None) {
        monitor_view_ = MonitorView::None;
        write_str("\x1b[?25h");
    }
    ping_active_ = false;
    ping_waiting_ack_ = false;
    ip_ping_active_ = false;
    ip_ping_waiting_ = false;
    dial_active_ = false;
    dial_acked_ = false;
    retrain_test_active_ = false;
    cli_mode_ = CliMode::User;
    if (session_active_) {
        write_str("\r\nConsole session closed. Press Enter to reconnect.\r\n");
    }
    session_active_ = false;
    esc_state_ = 0;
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

} // namespace spldsl

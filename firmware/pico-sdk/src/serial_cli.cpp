#include "serial_console.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace spldsl {

namespace {

struct CmdHelp {
    const char* name;
    const char* desc;
};

constexpr CmdHelp kExecCmds[] = {
    {"clear",     "Reset counters, logs, messages, or retrain dsl 0"},
    {"configure", "Enter global configuration mode (configure terminal)"},
    {"copy",      "Copy running-config to startup-config"},
    {"dial",      "Phone the Master over dsl 0 with OTE ring (Slave only)"},
    {"erase",     "Erase saved startup-config from flash"},
    {"exit",      "Close the current console session"},
    {"help",      "Description of the interactive help system"},
    {"monitor",   "Live real-time ANSI monitor (interface|tones|scope|spectrum|counters)"},
    {"no",        "Negate a command (no terminal monitor)"},
    {"ping",      "Send ARQ echo probes over dsl 0 (ping [1-20])"},
    {"reboot",    "Reboot the Pico hardware"},
    {"reload",    "Halt and perform a cold restart"},
    {"send",      "Send an ARQ text message over dsl 0"},
    {"show",      "Show running system and DSL interface information"},
    {"terminal",  "Set terminal line parameters (terminal [no] monitor)"},
    {"test",      "Run wire diagnostic tests (bandwidth|line|retrain|tones)"},
    {"write",     "Save running-config to flash (write memory)"},
};

constexpr CmdHelp kCopySubCmds[] = {
    {"running-config", "Copy from current system configuration"},
};

constexpr CmdHelp kCopyDstCmds[] = {
    {"startup-config", "Copy to startup configuration in flash"},
};

constexpr CmdHelp kWriteSubCmds[] = {
    {"memory", "Save running-config to flash startup-config"},
};

constexpr CmdHelp kEraseSubCmds[] = {
    {"startup-config", "Erase startup-config from flash"},
};

constexpr CmdHelp kConfigCmds[] = {
    {"do",        "Run an EXEC command from configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit configuration mode"},
    {"hostname",  "Set system network name"},
    {"interface", "Select interface to configure (DSL0 | Ethernet0)"},
    {"ip",        "Global IP configuration (ip default-gateway <ip>)"},
    {"no",        "Negate a configuration setting (hostname|ip|service)"},
    {"service",   "Modify use of network based services (service dhcp)"},
};

constexpr CmdHelp kGlobalIpSubCmds[] = {
    {"default-gateway", "Specify default gateway advertised via DHCP Option 3"},
};

constexpr CmdHelp kGlobalServiceSubCmds[] = {
    {"dhcp", "Enable built-in DHCPv4 server on Ethernet0"},
};

constexpr CmdHelp kConfigNoCmds[] = {
    {"hostname", "Reset system network name to default"},
    {"ip",       "Negate a global IP setting (no ip default-gateway)"},
    {"service",  "Disable a network service (no service dhcp)"},
};

constexpr CmdHelp kConfigIfCmds[] = {
    {"default",  "Restore all dsl 0 line settings to defaults"},
    {"do",       "Run an EXEC command from interface configuration mode"},
    {"dsl",      "Configure ADSL/DMT line parameters (role, margin, mod, sra, tones...)"},
    {"end",      "Exit configuration mode to EXEC"},
    {"exit",     "Exit interface configuration mode"},
    {"no",       "Negate a setting (no shutdown, no dsl sra, no dsl tone <k>)"},
    {"shutdown", "Administratively shut down interface dsl 0 (High-Z)"},
};

constexpr CmdHelp kConfigIfNoCmds[] = {
    {"dsl",      "Negate a DSL parameter (no dsl sra | no dsl tone <2-29>)"},
    {"shutdown", "Administratively bring up interface dsl 0"},
};

constexpr CmdHelp kConfigIfEthCmds[] = {
    {"default",  "Restore Ethernet0 settings to defaults"},
    {"do",       "Run an EXEC command from interface configuration mode"},
    {"end",      "Exit configuration mode to EXEC"},
    {"exit",     "Exit interface configuration mode"},
    {"ip",       "Interface Internet Protocol config commands (ip address)"},
    {"no",       "Negate a command or set its defaults (no ip address, no shutdown)"},
    {"shutdown", "Shutdown the selected interface"},
};

constexpr CmdHelp kConfigIfEthNoCmds[] = {
    {"ip",       "Negate an IP setting (no ip address)"},
    {"shutdown", "Administratively bring up interface Ethernet0"},
};

constexpr CmdHelp kIpSubCmds[] = {
    {"address", "Set the IP address of Ethernet0 (<ip> <mask> or <ip>/<prefix>)"},
};

constexpr CmdHelp kConfigIfNoDslCmds[] = {
    {"sra",  "Disable Showtime Seamless Rate Adaptation (bit-swap)"},
    {"tone", "Mask out a DMT data tone (2-29)"},
};

constexpr CmdHelp kDslSubCmds[] = {
    {"max-modulation",    "Cap max constellation per tone (bpsk|qpsk|16qam|64qam)"},
    {"phy",               "Set PHY mode on Master (dmt|css|digital — default dmt)"},
    {"role",              "Set node role (master|slave)"},
    {"sra",               "Enable Showtime Seamless Rate Adaptation (bit-swap)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"target-snr-margin", "Set target SNR margin in dB (0-12)"},
    {"tdd-timeout",       "Set TDD retry timeout ceiling in ms (50-500)"},
    {"tone",              "Enable a tone or all tones (2-29|all)"},
    {"tone-range",        "Set active DMT tone band (<first 2-29> <last 2-29>)"},
};

constexpr CmdHelp kPhyOptCmds[] = {
    {"css",     "Force Chirp Spread Spectrum (SF4)"},
    {"digital", "Force direct PIO digital (3.125 Mbps, clean link)"},
    {"dmt",     "Use TDD-DMT / OFDM (default)"},
};

constexpr CmdHelp kShowSubCmds[] = {
    {"bandwidth",      "Show Pico-to-Pico wire bandwidth test status"},
    {"dsl",            "Show DMT physical layer (tones|scope|spectrum)"},
    {"interfaces",     "Show interface status, brief summary, or counters"},
    {"ip",             "Show IP information (interface brief | dhcp binding)"},
    {"logging",        "Show session syslog buffer (brief|csv)"},
    {"messages",       "Show ARQ text message history (brief)"},
    {"running-config", "Show current operating configuration (brief)"},
    {"startup-config", "Show saved flash configuration (brief)"},
    {"version",        "Show firmware and Mini-ADSL PHY information (brief)"},
};

constexpr CmdHelp kShowIpSubCmds[] = {
    {"dhcp",      "Show DHCP server bindings"},
    {"interface", "Show IP interface status and configuration"},
};

constexpr CmdHelp kShowIpIfSubCmds[] = {
    {"brief", "Brief summary of IP status and configuration"},
};

constexpr CmdHelp kShowIpDhcpSubCmds[] = {
    {"binding", "Show DHCP address leases"},
};

constexpr CmdHelp kShowIfSubCmds[] = {
    {"brief",    "Display compact one-line interface status summary"},
    {"counters", "Display MAC/PHY frame, CRC, FEC, stall and Ethernet counters"},
    {"dsl",      "Display interface dsl 0 details (dsl 0 [brief|counters])"},
    {"ethernet", "Display interface ethernet 0 details (ethernet 0 [brief|counters])"},
};

constexpr CmdHelp kShowIfDslOptCmds[] = {
    {"brief",    "Display compact one-line interface status summary"},
    {"counters", "Display MAC/PHY frame, CRC, FEC, stall and timing counters"},
};

constexpr CmdHelp kShowDslSubCmds[] = {
    {"scope",    "Show wire voltage capture waveform (16|32|64 samples)"},
    {"spectrum", "Show 32-bin baseband frequency spectrum (brief)"},
    {"tones",    "Show per-tone SNR (dB) and bit-loading table (brief)"},
};

constexpr CmdHelp kBriefOptCmds[] = {
    {"brief", "Display compact summary output"},
};

constexpr CmdHelp kShowLogSubCmds[] = {
    {"brief", "Show last 5 syslog entries"},
    {"csv",   "Export syslog entries as CSV"},
};

constexpr CmdHelp kClearSubCmds[] = {
    {"counters", "Clear relative frame, CRC and FEC counters"},
    {"dsl",      "Reset and retrain DSL line (clear dsl)"},
    {"logging",  "Clear session syslog buffer"},
    {"messages", "Clear ARQ message history"},
};

constexpr CmdHelp kTestSubCmds[] = {
    {"bandwidth", "Start or stop 12 s bidirectional wire bandwidth test"},
    {"line",      "Run differential copper-line electrical & SNR qualification check"},
    {"retrain",   "Trigger and time a full DMT channel-sounding retrain to Showtime"},
    {"tones",     "Qualify per-tone SNR margin and active DMT carrier loading"},
};

constexpr CmdHelp kTestBwSubCmds[] = {
    {"start", "Start 12 s bidirectional wire bandwidth test"},
    {"stop",  "Stop active wire bandwidth test"},
};

constexpr CmdHelp kMonitorSubCmds[] = {
    {"counters",  "Live MAC/PHY frame, CRC, FEC, stall and timing counters"},
    {"interface", "Live interface dsl 0 physical, modulation & transport monitor"},
    {"scope",     "Live wire voltage capture waveform (64 samples)"},
    {"spectrum",  "Live 32-bin baseband frequency spectrum"},
    {"tones",     "Live per-tone SNR (dB) and bit-loading bar chart"},
};

constexpr CmdHelp kTerminalSubCmds[] = {
    {"monitor", "Enable console async notifications"},
    {"no",      "Disable console async notifications (terminal no monitor)"},
};

constexpr CmdHelp kConfigureSubCmds[] = {
    {"terminal", "Configure from the terminal"},
};

constexpr CmdHelp kInterfaceSubCmds[] = {
    {"DSL0",      "Select interface DSL0 (copper wireline modem)"},
    {"Ethernet0", "Select interface Ethernet0 (USB CDC-NCM adapter)"},
};

bool iequals(const char* a, const char* b) {
    while (*a && *b) {
        if (std::tolower(static_cast<unsigned char>(*a)) !=
            std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

bool iprefix(const char* prefix, const char* full) {
    while (*prefix) {
        if (*full == '\0') return false;
        if (std::tolower(static_cast<unsigned char>(*prefix)) !=
            std::tolower(static_cast<unsigned char>(*full))) {
            return false;
        }
        ++prefix;
        ++full;
    }
    return true;
}

// Returns >=0 for unique/exact match index, -1 for no match, -2 for ambiguous.
int match_cmd(const char* tok, const CmdHelp* list, size_t count) {
    if (!tok || !tok[0]) return -1;
    int match_idx = -1;
    int matches = 0;
    for (size_t i = 0; i < count; ++i) {
        if (iequals(tok, list[i].name)) return static_cast<int>(i);
        if (iprefix(tok, list[i].name)) {
            match_idx = static_cast<int>(i);
            ++matches;
        }
    }
    if (matches == 1) return match_idx;
    if (matches > 1) return -2;
    return -1;
}

size_t tokenize(char* buf, const char* toks[], size_t max_toks) {
    size_t n = 0;
    char* p = buf;
    while (*p && n < max_toks) {
        while (*p == ' ' || *p == '\t') ++p;
        if (!*p) break;
        toks[n++] = p;
        while (*p && *p != ' ' && *p != '\t') ++p;
        if (*p) *p++ = '\0';
    }
    return n;
}

size_t count_enabled_data_tones(uint32_t mask) {
    size_t c = 0;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
        if ((mask >> k) & 1u) ++c;
    }
    return c;
}

// Parse Cisco IOS interface name.
// Returns 1 for DSL0 ("DSL0", "dsl 0", "d0", "d 0"),
//         2 for Ethernet0 ("Ethernet0", "ethernet 0", "eth0", "eth 0", "e0", "e 0"),
//         0 otherwise.
int parse_iface_name(const char* const* toks, size_t ntoks, size_t& consumed) {
    consumed = 0;
    if (ntoks == 0 || !toks[0] || !toks[0][0]) return 0;
    const char* t = toks[0];
    size_t len = std::strlen(t);
    bool has_zero_suffix = (len >= 2 && t[len - 1] == '0');
    char base[16] = {};
    size_t blen = has_zero_suffix ? (len - 1) : len;
    if (blen == 0 || blen >= sizeof(base)) return 0;
    std::memcpy(base, t, blen);
    base[blen] = '\0';

    int kind = 0;
    if (iprefix(base, "dsl")) kind = 1;
    else if (iprefix(base, "ethernet")) kind = 2;
    if (kind == 0) return 0;

    if (has_zero_suffix) {
        consumed = 1;
        return kind;
    }
    if (ntoks >= 2 && std::strcmp(toks[1], "0") == 0) {
        consumed = 2;
        return kind;
    }
    if (ntoks == 1) {
        consumed = 1;
        return kind;
    }
    return kind;
}

void format_cisco_mac(const uint8_t mac[6], char* out, size_t out_len) {
    std::snprintf(out, out_len, "%02x%02x.%02x%02x.%02x%02x",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

const char* mod_cli_name(uint8_t max_bits) {
    switch (max_bits) {
        case 1: return "bpsk";
        case 2: return "qpsk";
        case 4: return "16qam";
        case 6: return "64qam";
        default: return "64qam";
    }
}

void fmt1(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x10 = static_cast<int>(std::lround(v * 10.0f));
    const char* sign = (x10 < 0) ? "-" : "";
    int abs10 = (x10 < 0) ? -x10 : x10;
    std::snprintf(out, n, "%s%d.%d", sign, abs10 / 10, abs10 % 10);
}

void fmt2(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x100 = static_cast<int>(std::lround(v * 100.0f));
    const char* sign = (x100 < 0) ? "-" : "";
    int abs100 = (x100 < 0) ? -x100 : x100;
    std::snprintf(out, n, "%s%d.%02d", sign, abs100 / 100, abs100 % 100);
}

void fmt3(char* out, size_t n, float v) {
    if (!std::isfinite(v)) {
        std::snprintf(out, n, "--");
        return;
    }
    int x1000 = static_cast<int>(std::lround(v * 1000.0f));
    const char* sign = (x1000 < 0) ? "-" : "";
    int abs1000 = (x1000 < 0) ? -x1000 : x1000;
    std::snprintf(out, n, "%s%d.%03d", sign, abs1000 / 1000, abs1000 % 1000);
}

// Estimate copper loop length from excess path loss above the ~5.1 dB bench
// front-end baseline (DAC + 10 kOhm / 44 pF RC + ADC), assuming ~6.5 dB/km
// for 0.5 mm (24 AWG) twisted pair at the ~60 kHz DMT band center.
constexpr float kBenchBaselineAttenDb = 5.1f;
constexpr float kCopperLossDbPerKm = 6.5f;

void format_est_line_length(char* out, size_t n, float atten_db, bool valid) {
    if (!valid || !std::isfinite(atten_db) || atten_db <= 0.0f) {
        std::snprintf(out, n, "--");
        return;
    }
    float excess_db = atten_db - kBenchBaselineAttenDb;
    if (excess_db < 0.1f) {
        std::snprintf(out, n, "< 15 m");
        return;
    }
    float km = excess_db / kCopperLossDbPerKm;
    if (km < 1.0f) {
        int meters = static_cast<int>(std::lround(km * 1000.0f));
        std::snprintf(out, n, "~%d m", meters);
    } else {
        int tenths = static_cast<int>(std::lround(km * 10.0f));
        std::snprintf(out, n, "~%d.%d km", tenths / 10, tenths % 10);
    }
}

} // namespace

void SerialConsole::cli_print_prompt() {
    switch (cli_mode_) {
        case CliMode::Exec:        write_fmt("%s#", hostname_); break;
        case CliMode::Config:      write_fmt("%s(config)#", hostname_); break;
        case CliMode::ConfigIf:    write_fmt("%s(config-if)#", hostname_); break;
        case CliMode::ConfigIfEth: write_fmt("%s(config-if)#", hostname_); break;
    }
}

void SerialConsole::cli_redraw_line() {
    write_str("\r\x1b[K");
    cli_print_prompt();
    if (cli_len_ > 0) {
        write_raw(reinterpret_cast<const uint8_t*>(cli_line_), cli_len_);
    }
    if (cli_cursor_ < cli_len_) {
        write_fmt("\x1b[%uD", static_cast<unsigned>(cli_len_ - cli_cursor_));
    }
}

void SerialConsole::cli_async_notify(const char* fmt, ...) {
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    write_fmt("\r\x1b[K%s\r\n", buf);
    cli_redraw_line();
}

void SerialConsole::cli_push_history(const char* line) {
    if (!line || !line[0]) return;
    if (cli_hist_count_ > 0) {
        size_t last = (cli_hist_head_ + kMaxCliHistory - 1) % kMaxCliHistory;
        if (std::strcmp(cli_history_[last], line) == 0) return;
    }
    std::snprintf(cli_history_[cli_hist_head_], sizeof(cli_history_[cli_hist_head_]), "%s", line);
    cli_hist_head_ = (cli_hist_head_ + 1) % kMaxCliHistory;
    if (cli_hist_count_ < kMaxCliHistory) ++cli_hist_count_;
}

void SerialConsole::handle_cli_byte(uint8_t b, uint64_t now_us) {
    int key = decode_escape_byte(b);
    if (key < 0) return;
    handle_cli_key(key, now_us);
}

void SerialConsole::handle_cli_key(int key, uint64_t now_us) {
    if (monitor_view_ != MonitorView::None) {
        cli_handle_monitor_key(key, now_us);
        return;
    }

    // Cisco IOS blocking mode during active `ping` or `dial`:
    // Ignore normal input; only Ctrl-C (0x03) or Cisco escape Ctrl-Shift-6 (0x1E) aborts.
    if (ping_active_ || dial_active_) {
        if (key == 0x03 || key == 0x1E) {
            if (ping_active_) {
                cli_finish_ping(now_us, true);
            }
            if (dial_active_) {
                cli_finish_dial(now_us, true, dial_acked_);
            }
            cli_len_ = 0;
            cli_cursor_ = 0;
            cli_line_[0] = '\0';
            cli_hist_pos_ = -1;
            cli_print_prompt();
        }
        return;
    }

    if (key == '?') {
        bool in_send = iprefix("send ", cli_line_);
        if (!in_send) {
            cli_handle_question(now_us);
            return;
        }
    }

    if (key == '\t') {
        cli_handle_tab();
        return;
    }

    if (key == '\r' || key == '\n') {
        write_str("\r\n");
        cli_line_[cli_len_] = '\0';
        char line_copy[kMaxCliLine + 1];
        std::memcpy(line_copy, cli_line_, cli_len_ + 1);
        cli_len_ = 0;
        cli_cursor_ = 0;
        cli_line_[0] = '\0';
        cli_hist_pos_ = -1;

        char* s = line_copy;
        while (*s == ' ' || *s == '\t') ++s;
        size_t slen = std::strlen(s);
        while (slen > 0 && (s[slen - 1] == ' ' || s[slen - 1] == '\t')) s[--slen] = '\0';

        if (slen > 0) {
            cli_push_history(s);
            cli_execute_line(s, now_us);
        }
        if (session_active_ && monitor_view_ == MonitorView::None && !ping_active_ && !dial_active_) {
            cli_print_prompt();
        }
        return;
    }

    if (key == 0x03) { // Ctrl-C
        write_str("^C\r\n");
        if (ping_active_) {
            cli_finish_ping(now_us, true);
        }
        if (retrain_test_active_) {
            retrain_test_active_ = false;
            write_str("Retrain test aborted.\r\n");
        }
        if (st_running_) {
            action_speedtest(false, now_us);
            write_str("Stopping active bandwidth test...\r\n");
        }
        cli_len_ = 0;
        cli_cursor_ = 0;
        cli_line_[0] = '\0';
        cli_hist_pos_ = -1;
        cli_print_prompt();
        return;
    }

    if (key == 0x1A) { // Ctrl-Z: exit config mode to EXEC
        write_str("^Z\r\n");
        if (cli_mode_ != CliMode::Exec) {
            cli_mode_ = CliMode::Exec;
            add_log(now_us, "Configured from console");
        }
        cli_len_ = 0;
        cli_cursor_ = 0;
        cli_line_[0] = '\0';
        cli_hist_pos_ = -1;
        cli_print_prompt();
        return;
    }

    if (key == 0x0C) { // Ctrl-L
        write_str("\x1b[2J\x1b[H");
        cli_redraw_line();
        return;
    }

    if (key == 0x15) { // Ctrl-U
        cli_len_ = 0;
        cli_cursor_ = 0;
        cli_line_[0] = '\0';
        cli_redraw_line();
        return;
    }

    if (key == 0x17) { // Ctrl-W
        while (cli_cursor_ > 0 && cli_line_[cli_cursor_ - 1] == ' ') {
            std::memmove(cli_line_ + cli_cursor_ - 1, cli_line_ + cli_cursor_, cli_len_ - cli_cursor_ + 1);
            --cli_cursor_;
            --cli_len_;
        }
        while (cli_cursor_ > 0 && cli_line_[cli_cursor_ - 1] != ' ') {
            std::memmove(cli_line_ + cli_cursor_ - 1, cli_line_ + cli_cursor_, cli_len_ - cli_cursor_ + 1);
            --cli_cursor_;
            --cli_len_;
        }
        cli_redraw_line();
        return;
    }

    if (key == 0x01 || key == kKeyHome) {
        cli_cursor_ = 0;
        cli_redraw_line();
        return;
    }

    if (key == 0x05 || key == kKeyEnd) {
        cli_cursor_ = cli_len_;
        cli_redraw_line();
        return;
    }

    if (key == kKeyLeft) {
        if (cli_cursor_ > 0) {
            --cli_cursor_;
            write_str("\x1b[D");
        }
        return;
    }

    if (key == kKeyRight) {
        if (cli_cursor_ < cli_len_) {
            ++cli_cursor_;
            write_str("\x1b[C");
        }
        return;
    }

    if (key == kKeyUp) {
        if (cli_hist_count_ == 0) return;
        if (cli_hist_pos_ + 1 < static_cast<int>(cli_hist_count_)) {
            ++cli_hist_pos_;
            size_t idx = (cli_hist_head_ + kMaxCliHistory - 1 - static_cast<size_t>(cli_hist_pos_)) % kMaxCliHistory;
            std::snprintf(cli_line_, sizeof(cli_line_), "%s", cli_history_[idx]);
            cli_len_ = std::strlen(cli_line_);
            cli_cursor_ = cli_len_;
            cli_redraw_line();
        }
        return;
    }

    if (key == kKeyDown) {
        if (cli_hist_pos_ < 0) return;
        --cli_hist_pos_;
        if (cli_hist_pos_ < 0) {
            cli_len_ = 0;
            cli_cursor_ = 0;
            cli_line_[0] = '\0';
        } else {
            size_t idx = (cli_hist_head_ + kMaxCliHistory - 1 - static_cast<size_t>(cli_hist_pos_)) % kMaxCliHistory;
            std::snprintf(cli_line_, sizeof(cli_line_), "%s", cli_history_[idx]);
            cli_len_ = std::strlen(cli_line_);
            cli_cursor_ = cli_len_;
        }
        cli_redraw_line();
        return;
    }

    if (key == 0x7F || key == 0x08) {
        if (cli_cursor_ > 0) {
            std::memmove(cli_line_ + cli_cursor_ - 1, cli_line_ + cli_cursor_, cli_len_ - cli_cursor_ + 1);
            --cli_cursor_;
            --cli_len_;
            cli_redraw_line();
        }
        return;
    }

    if (key == kKeyDelete) {
        if (cli_cursor_ < cli_len_) {
            std::memmove(cli_line_ + cli_cursor_, cli_line_ + cli_cursor_ + 1, cli_len_ - cli_cursor_);
            --cli_len_;
            cli_redraw_line();
        }
        return;
    }

    if (key >= 0x20 && key <= 0x7E && cli_len_ < kMaxCliLine) {
        if (cli_cursor_ == cli_len_) {
            cli_line_[cli_len_++] = static_cast<char>(key);
            cli_line_[cli_len_] = '\0';
            ++cli_cursor_;
            uint8_t c = static_cast<uint8_t>(key);
            write_raw(&c, 1);
        } else {
            std::memmove(cli_line_ + cli_cursor_ + 1, cli_line_ + cli_cursor_, cli_len_ - cli_cursor_ + 1);
            cli_line_[cli_cursor_++] = static_cast<char>(key);
            ++cli_len_;
            cli_redraw_line();
        }
    }
}

namespace {

template <size_t N>
void set_list(const CmdHelp (&arr)[N], const CmdHelp*& out_list, size_t& out_count) {
    out_list = arr;
    out_count = N;
}

void resolve_cli_completions(SerialConsole::CliMode mode, const char* const* toks, size_t n,
                             bool trailing_space, const CmdHelp*& list, size_t& count,
                             const char*& prefix) {
    list = nullptr;
    count = 0;
    prefix = "";

    const size_t pos = trailing_space ? n : (n > 0 ? n - 1 : 0);
    if (!trailing_space && n > 0) prefix = toks[n - 1];

    // Support `do <exec-cmd>` completion in Config / ConfigIf / ConfigIfEth modes
    if ((mode == SerialConsole::CliMode::Config ||
         mode == SerialConsole::CliMode::ConfigIf ||
         mode == SerialConsole::CliMode::ConfigIfEth) &&
        pos >= 1 && iprefix(toks[0], "do")) {
        resolve_cli_completions(SerialConsole::CliMode::Exec, toks + 1, n - 1, trailing_space, list, count, prefix);
        return;
    }

    if (pos == 0) {
        switch (mode) {
            case SerialConsole::CliMode::Exec:        set_list(kExecCmds, list, count); break;
            case SerialConsole::CliMode::Config:      set_list(kConfigCmds, list, count); break;
            case SerialConsole::CliMode::ConfigIf:    set_list(kConfigIfCmds, list, count); break;
            case SerialConsole::CliMode::ConfigIfEth: set_list(kConfigIfEthCmds, list, count); break;
        }
        return;
    }

    if (mode == SerialConsole::CliMode::Exec) {
        int m = match_cmd(toks[0], kExecCmds, sizeof(kExecCmds) / sizeof(kExecCmds[0]));
        if (m < 0) return;
        const char* cmd = kExecCmds[m].name;

        if (std::strcmp(cmd, "show") == 0) {
            if (pos == 1) {
                set_list(kShowSubCmds, list, count);
            } else {
                int sm = match_cmd(toks[1], kShowSubCmds, sizeof(kShowSubCmds) / sizeof(kShowSubCmds[0]));
                if (sm < 0) return;
                const char* sub = kShowSubCmds[sm].name;
                if (std::strcmp(sub, "interfaces") == 0) {
                    if (pos == 2) {
                        set_list(kShowIfSubCmds, list, count);
                    } else if (pos == 4 && iprefix(toks[2], "dsl") && std::strcmp(toks[3], "0") == 0) {
                        set_list(kShowIfDslOptCmds, list, count);
                    }
                } else if (std::strcmp(sub, "ip") == 0) {
                    if (pos == 2) set_list(kShowIpSubCmds, list, count);
                    else if (pos == 3 && iprefix(toks[2], "interface")) set_list(kShowIpIfSubCmds, list, count);
                    else if (pos == 3 && iprefix(toks[2], "dhcp")) set_list(kShowIpDhcpSubCmds, list, count);
                } else if (std::strcmp(sub, "dsl") == 0) {
                    if (pos == 2) {
                        set_list(kShowDslSubCmds, list, count);
                    } else if (pos == 3 && (iprefix(toks[2], "tones") || iprefix(toks[2], "spectrum"))) {
                        set_list(kBriefOptCmds, list, count);
                    }
                } else if (std::strcmp(sub, "logging") == 0 && pos == 2) {
                    set_list(kShowLogSubCmds, list, count);
                } else if ((std::strcmp(sub, "messages") == 0 ||
                            std::strcmp(sub, "running-config") == 0 ||
                            std::strcmp(sub, "startup-config") == 0 ||
                            std::strcmp(sub, "version") == 0) && pos == 2) {
                    set_list(kBriefOptCmds, list, count);
                }
            }
        } else if (std::strcmp(cmd, "clear") == 0 && pos == 1) {
            set_list(kClearSubCmds, list, count);
        } else if (std::strcmp(cmd, "test") == 0) {
            if (pos == 1) set_list(kTestSubCmds, list, count);
            else if (pos == 2 && iprefix(toks[1], "bandwidth")) set_list(kTestBwSubCmds, list, count);
        } else if (std::strcmp(cmd, "monitor") == 0 && pos == 1) {
            set_list(kMonitorSubCmds, list, count);
        } else if (std::strcmp(cmd, "configure") == 0 && pos == 1) {
            set_list(kConfigureSubCmds, list, count);
        } else if (std::strcmp(cmd, "terminal") == 0 && pos == 1) {
            set_list(kTerminalSubCmds, list, count);
        } else if (std::strcmp(cmd, "write") == 0 && pos == 1) {
            set_list(kWriteSubCmds, list, count);
        } else if (std::strcmp(cmd, "copy") == 0) {
            if (pos == 1) set_list(kCopySubCmds, list, count);
            else if (pos == 2 && iprefix(toks[1], "running-config")) set_list(kCopyDstCmds, list, count);
        } else if (std::strcmp(cmd, "erase") == 0 && pos == 1) {
            set_list(kEraseSubCmds, list, count);
        }
        return;
    }

    if (mode == SerialConsole::CliMode::Config) {
        if (pos == 1 && iprefix(toks[0], "interface")) {
            set_list(kInterfaceSubCmds, list, count);
        } else if (pos == 1 && iprefix(toks[0], "ip")) {
            set_list(kGlobalIpSubCmds, list, count);
        } else if (pos == 1 && iprefix(toks[0], "service")) {
            set_list(kGlobalServiceSubCmds, list, count);
        } else if (pos == 1 && iprefix(toks[0], "no")) {
            set_list(kConfigNoCmds, list, count);
        } else if (pos == 2 && iprefix(toks[0], "no") && iprefix(toks[1], "ip")) {
            set_list(kGlobalIpSubCmds, list, count);
        } else if (pos == 2 && iprefix(toks[0], "no") && iprefix(toks[1], "service")) {
            set_list(kGlobalServiceSubCmds, list, count);
        }
        return;
    }

    if (mode == SerialConsole::CliMode::ConfigIfEth) {
        if (pos == 1 && iprefix(toks[0], "ip")) {
            set_list(kIpSubCmds, list, count);
        } else if (pos == 1 && iprefix(toks[0], "no")) {
            set_list(kConfigIfEthNoCmds, list, count);
        } else if (pos == 2 && iprefix(toks[0], "no") && iprefix(toks[1], "ip")) {
            set_list(kIpSubCmds, list, count);
        }
        return;
    }

    // ConfigIf (dsl 0)
    if (pos == 1 && iprefix(toks[0], "dsl")) {
        set_list(kDslSubCmds, list, count);
    } else if (pos == 2 && iprefix(toks[0], "dsl") && iprefix(toks[1], "phy")) {
        set_list(kPhyOptCmds, list, count);
    } else if (pos == 1 && iprefix(toks[0], "no")) {
        set_list(kConfigIfNoCmds, list, count);
    } else if (pos == 2 && iprefix(toks[0], "no") && iprefix(toks[1], "dsl")) {
        set_list(kConfigIfNoDslCmds, list, count);
    }
}

} // namespace

void SerialConsole::cli_handle_question(uint64_t /*now_us*/) {
    write_str("?\r\n");

    char copy[kMaxCliLine + 1];
    std::memcpy(copy, cli_line_, cli_len_ + 1);
    bool trailing_space = (cli_len_ > 0 && (cli_line_[cli_len_ - 1] == ' ' || cli_line_[cli_len_ - 1] == '\t'));
    const char* toks[10];
    size_t n = tokenize(copy, toks, 10);

    const CmdHelp* list = nullptr;
    size_t count = 0;
    const char* prefix = "";
    resolve_cli_completions(cli_mode_, toks, n, trailing_space, list, count, prefix);

    if (list) {
        bool any = false;
        for (size_t i = 0; i < count; ++i) {
            if (iprefix(prefix, list[i].name)) {
                write_fmt("  %-18s %s\r\n", list[i].name, list[i].desc);
                any = true;
            }
        }
        if (!any) write_str("  % Unrecognized command\r\n");
    } else {
        write_str("  <cr>\r\n");
    }
    cli_redraw_line();
}

void SerialConsole::cli_handle_tab() {
    char copy[kMaxCliLine + 1];
    std::memcpy(copy, cli_line_, cli_len_ + 1);
    bool trailing_space = (cli_len_ > 0 && (cli_line_[cli_len_ - 1] == ' ' || cli_line_[cli_len_ - 1] == '\t'));
    if (trailing_space) return;

    const char* toks[10];
    size_t n = tokenize(copy, toks, 10);
    if (n == 0) return;

    const CmdHelp* list = nullptr;
    size_t count = 0;
    const char* word = "";
    resolve_cli_completions(cli_mode_, toks, n, false, list, count, word);
    if (!list) return;

    int matches = 0;
    int last_idx = -1;
    for (size_t i = 0; i < count; ++i) {
        if (iprefix(word, list[i].name)) {
            ++matches;
            last_idx = static_cast<int>(i);
        }
    }
    if (matches == 1 && last_idx >= 0) {
        size_t wlen = std::strlen(word);
        const char* rest = list[last_idx].name + wlen;
        size_t rlen = std::strlen(rest);
        if (cli_len_ + rlen + 1 <= kMaxCliLine) {
            std::memcpy(cli_line_ + cli_len_, rest, rlen);
            cli_len_ += rlen;
            cli_line_[cli_len_++] = ' ';
            cli_line_[cli_len_] = '\0';
            cli_cursor_ = cli_len_;
            cli_redraw_line();
        }
    } else if (matches > 1) {
        write_str("\r\n");
        for (size_t i = 0; i < count; ++i) {
            if (iprefix(word, list[i].name)) {
                write_fmt("  %s", list[i].name);
            }
        }
        write_str("\r\n");
        cli_redraw_line();
    }
}

void SerialConsole::cli_execute_line(const char* line, uint64_t now_us) {
    // Ignore Cisco IOS '!' comment lines (allows pasting `show running-config` output).
    if (line[0] == '!') return;

    // Handle `send <rest of line>` before tokenizing so spaces inside messages are preserved.
    if (cli_mode_ == CliMode::Exec) {
        const char* p = line;
        while (*p && *p != ' ' && *p != '\t') ++p;
        size_t first_len = static_cast<size_t>(p - line);
        char first[16] = {};
        if (first_len > 0 && first_len < sizeof(first)) {
            std::memcpy(first, line, first_len);
            if (iprefix(first, "send") && first_len >= 2) {
                while (*p == ' ' || *p == '\t') ++p;
                if (!*p) {
                    write_str("% Incomplete command. Usage: send <message>\r\n");
                    return;
                }
                uint16_t seq = 0;
                if (action_send_text(p, now_us, &seq)) {
                    write_fmt("Queued ARQ message #%u (%u bytes).\r\n",
                              static_cast<unsigned>(seq),
                              static_cast<unsigned>(std::min<size_t>(std::strlen(p), kMaxTextPayload)));
                } else {
                    write_str("% Cannot send message (link must be in Showtime and bandwidth test idle).\r\n");
                }
                return;
            }
        }
    }

    char copy[kMaxCliLine + 1];
    std::snprintf(copy, sizeof(copy), "%s", line);
    const char* toks[10];
    size_t n = tokenize(copy, toks, 10);
    if (n == 0) return;

    if (cli_mode_ == CliMode::Exec) {
        cli_execute_exec(toks, n, now_us);
    } else {
        cli_execute_config(toks, n, now_us, cli_mode_);
    }
}

void SerialConsole::clear_counters() {
    counter_base_tx_ = raw_stats_.tx_frames_total;
    counter_base_rx_ = raw_stats_.rx_frames_total;
    counter_base_crc_ = raw_stats_.crc_errors_total;
    counter_base_fec_ = raw_stats_.fec_corrected_total;
    counter_base_phy_ = phy_;
}

void SerialConsole::cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us) {
    int m = match_cmd(toks[0], kExecCmds, sizeof(kExecCmds) / sizeof(kExecCmds[0]));
    if (m == -2) {
        write_fmt("%% Ambiguous command: \"%s\"\r\n", toks[0]);
        return;
    }
    if (m < 0) {
        write_fmt("%% Invalid input detected at '%s'. Type '?' for help.\r\n", toks[0]);
        return;
    }

    const char* cmd = kExecCmds[m].name;
    if (std::strcmp(cmd, "exit") == 0) {
        end_session();
        return;
    }
    if (std::strcmp(cmd, "help") == 0) {
        write_str("SPLDSL Cisco IOS-like Console help:\r\n"
                  "  Type '?' at any prompt for context-sensitive command help.\r\n"
                  "  Use Tab for command completion and Up/Down for command history.\r\n"
                  "  Global config: hostname, interface DSL0|Ethernet0, ip default-gateway, [no] service dhcp.\r\n"
                  "  Use 'show ip interface brief' or 'show interfaces', 'exit' to close session.\r\n");
        return;
    }
    if (std::strcmp(cmd, "dial") == 0) {
        cli_execute_dial(toks + 1, ntoks - 1, now_us);
        return;
    }
    if (std::strcmp(cmd, "show") == 0) {
        cli_execute_show(toks + 1, ntoks - 1, now_us);
        return;
    }
    if (std::strcmp(cmd, "write") == 0) {
        if (ntoks >= 2 && !iprefix(toks[1], "memory")) {
            write_fmt("%% Invalid input detected at '%s'. Usage: write [memory]\r\n", toks[1]);
            return;
        }
        if (!store_ops_.save) {
            write_str("% Non-volatile flash storage is not available on this target.\r\n");
            return;
        }
        write_str("Building configuration...\r\n");
        PersistedConfig snap = PersistedConfig::from_state(hostname_, dsl_cfg_, net_cfg_);
        if (store_ops_.save(snap, store_ops_.user)) {
            add_log(now_us, "Configuration saved to flash");
            write_str("[OK]\r\n");
        } else {
            write_str("% Error writing startup-config to flash.\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "erase") == 0) {
        if (ntoks < 2 || !iprefix(toks[1], "startup-config")) {
            write_str("% Usage: erase startup-config\r\n");
            return;
        }
        if (!store_ops_.erase) {
            write_str("% Non-volatile flash storage is not available on this target.\r\n");
            return;
        }
        write_str("Erasing startup-config from flash... ");
        if (store_ops_.erase(store_ops_.user)) {
            add_log(now_us, "Startup-config erased");
            write_str("[OK]\r\n");
        } else {
            write_str("[FAILED]\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "copy") == 0) {
        if (ntoks < 3 || !iprefix(toks[1], "running-config") || !iprefix(toks[2], "startup-config")) {
            write_str("% Usage: copy running-config startup-config\r\n");
            return;
        }
        if (!store_ops_.save) {
            write_str("% Non-volatile flash storage is not available on this target.\r\n");
            return;
        }
        write_str("Building configuration...\r\n");
        PersistedConfig snap = PersistedConfig::from_state(hostname_, dsl_cfg_, net_cfg_);
        if (store_ops_.save(snap, store_ops_.user)) {
            add_log(now_us, "Configuration saved to flash");
            write_str("[OK]\r\n");
        } else {
            write_str("% Error writing startup-config to flash.\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "reboot") == 0 || std::strcmp(cmd, "reload") == 0) {
        if (!reboot_fn_) {
            write_str("% Hardware reboot is not available on this target.\r\n");
            return;
        }
        write_str(std::strcmp(cmd, "reload") == 0 ? "Proceeding with reload...\r\n" : "Rebooting system...\r\n");
        reboot_fn_(reboot_user_);
        return;
    }
    if (std::strcmp(cmd, "configure") == 0) {
        if (ntoks >= 2 && !iprefix(toks[1], "terminal")) {
            write_fmt("%% Invalid input detected at '%s'.\r\n", toks[1]);
            return;
        }
        cli_mode_ = CliMode::Config;
        write_str("Enter configuration commands, one per line. End with CNTL/Z or 'end'.\r\n");
        return;
    }
    if (std::strcmp(cmd, "ping") == 0) {
        const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
        if (!linked || st_running_) {
            write_str("% Cannot run ping (link must be in Showtime and bandwidth test idle).\r\n");
            return;
        }
        if (ping_active_) {
            write_str("% Ping already in progress (Ctrl-C to abort).\r\n");
            return;
        }
        int count = 5;
        if (ntoks >= 2) {
            count = std::atoi(toks[1]);
            if (count < 1 || count > 20) {
                write_str("% Ping count must be between 1 and 20.\r\n");
                return;
            }
        }
        cli_start_ping(static_cast<uint8_t>(count), now_us);
        return;
    }
    if (std::strcmp(cmd, "test") == 0) {
        cli_execute_test(toks + 1, ntoks - 1, now_us);
        return;
    }
    if (std::strcmp(cmd, "monitor") == 0) {
        cli_execute_monitor(toks + 1, ntoks - 1, now_us);
        return;
    }
    if (std::strcmp(cmd, "clear") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Use 'clear ?'.\r\n");
            return;
        }
        int sm = match_cmd(toks[1], kClearSubCmds, sizeof(kClearSubCmds) / sizeof(kClearSubCmds[0]));
        if (sm < 0) {
            write_fmt("%% %s: \"%s\"\r\n", sm == -2 ? "Ambiguous command" : "Invalid input", toks[1]);
            return;
        }
        const char* sub = kClearSubCmds[sm].name;
        if (std::strcmp(sub, "counters") == 0) {
            clear_counters();
            add_log(now_us, "Counters cleared");
            write_str("Counters cleared.\r\n");
        } else if (std::strcmp(sub, "logging") == 0) {
            log_count_ = 0;
            log_head_ = 0;
            write_str("Syslog buffer cleared.\r\n");
        } else if (std::strcmp(sub, "messages") == 0) {
            msg_count_ = 0;
            msg_head_ = 0;
            write_str("Message history cleared.\r\n");
        } else if (std::strcmp(sub, "dsl") == 0) {
            if (!dsl_cfg_.admin_up) {
                write_str("% Interface dsl 0 is administratively down (use 'no shutdown' in interface dsl 0).\r\n");
            } else if (action_retrain(now_us)) {
                write_str("DSL line retrain initiated.\r\n");
            } else {
                write_str("% Cannot retrain while bandwidth test is running.\r\n");
            }
        }
        return;
    }
    if (std::strcmp(cmd, "terminal") == 0) {
        if (ntoks >= 2 && iprefix(toks[1], "monitor")) {
            cli_term_monitor_ = true;
            write_str("Console async notifications enabled.\r\n");
        } else if (ntoks >= 3 && iprefix(toks[1], "no") && iprefix(toks[2], "monitor")) {
            cli_term_monitor_ = false;
            write_str("Console async notifications disabled.\r\n");
        } else {
            write_str("% Usage: terminal monitor | terminal no monitor\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "no") == 0) {
        if (ntoks >= 3 && iprefix(toks[1], "terminal") && iprefix(toks[2], "monitor")) {
            cli_term_monitor_ = false;
            write_str("Console async notifications disabled.\r\n");
        } else {
            write_str("% Usage: no terminal monitor\r\n");
        }
        return;
    }
}

void SerialConsole::cli_execute_config(const char* const* toks, size_t ntoks, uint64_t now_us, CliMode mode) {
    const CmdHelp* list = kConfigCmds;
    size_t count = sizeof(kConfigCmds) / sizeof(kConfigCmds[0]);
    if (mode == CliMode::ConfigIf) {
        list = kConfigIfCmds;
        count = sizeof(kConfigIfCmds) / sizeof(kConfigIfCmds[0]);
    } else if (mode == CliMode::ConfigIfEth) {
        list = kConfigIfEthCmds;
        count = sizeof(kConfigIfEthCmds) / sizeof(kConfigIfEthCmds[0]);
    }

    int m = match_cmd(toks[0], list, count);
    if (m == -2) {
        write_fmt("%% Ambiguous command: \"%s\"\r\n", toks[0]);
        return;
    }
    if (m < 0) {
        write_fmt("%% Invalid input detected at '%s'. Type '?' for help.\r\n", toks[0]);
        return;
    }

    const char* cmd = list[m].name;
    if (std::strcmp(cmd, "end") == 0) {
        cli_mode_ = CliMode::Exec;
        add_log(now_us, "Configured from console");
        return;
    }
    if (std::strcmp(cmd, "exit") == 0) {
        cli_mode_ = (mode == CliMode::Config) ? CliMode::Exec : CliMode::Config;
        return;
    }
    if (std::strcmp(cmd, "do") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Usage: do <exec-command>\r\n");
            return;
        }
        cli_execute_exec(toks + 1, ntoks - 1, now_us);
        return;
    }

    // Global config commands
    if (mode == CliMode::Config) {
        if (std::strcmp(cmd, "hostname") == 0) {
            if (ntoks < 2) {
                write_str("% Incomplete command. Usage: hostname <name>\r\n");
                return;
            }
            std::snprintf(hostname_, sizeof(hostname_), "%s", toks[1]);
            add_log(now_us, "Hostname changed to %s", hostname_);
            return;
        }
        if (std::strcmp(cmd, "interface") == 0) {
            size_t consumed = 0;
            int ik = parse_iface_name(toks + 1, ntoks - 1, consumed);
            if (ik == 1) {
                cli_mode_ = CliMode::ConfigIf;
            } else if (ik == 2) {
                cli_mode_ = CliMode::ConfigIfEth;
            } else {
                write_str("% Available interfaces: interface DSL0 | interface Ethernet0\r\n");
            }
            return;
        }
        if (std::strcmp(cmd, "service") == 0) {
            if (ntoks >= 2 && iprefix(toks[1], "dhcp")) {
                net_cfg_.dhcp_enabled = true;
                apply_net_config(now_us, "DHCPv4 server service enabled");
                write_str("DHCPv4 server enabled on Ethernet0.\r\n");
            } else {
                write_str("% Usage: service dhcp\r\n");
            }
            return;
        }
        if (std::strcmp(cmd, "ip") == 0) {
            if (ntoks >= 3 && iprefix(toks[1], "default-gateway")) {
                uint32_t gw = 0;
                if (!parse_ipv4(toks[2], gw)) {
                    write_str("% Invalid IPv4 address. Usage: ip default-gateway <a.b.c.d>\r\n");
                    return;
                }
                net_cfg_.gateway = gw;
                char gw_s[16];
                format_ipv4(gw, gw_s, sizeof(gw_s));
                apply_net_config(now_us, "Default gateway updated");
                write_fmt("Default gateway set to %s.\r\n", gw_s);
            } else {
                write_str("% Usage: ip default-gateway <a.b.c.d>\r\n");
            }
            return;
        }
        if (std::strcmp(cmd, "no") == 0) {
            if (ntoks >= 2 && iprefix(toks[1], "hostname")) {
                std::snprintf(hostname_, sizeof(hostname_), "%s", default_node_name_);
                add_log(now_us, "Hostname reset to %s", hostname_);
            } else if (ntoks >= 3 && iprefix(toks[1], "service") && iprefix(toks[2], "dhcp")) {
                net_cfg_.dhcp_enabled = false;
                apply_net_config(now_us, "DHCPv4 server service disabled");
                write_str("DHCPv4 server disabled.\r\n");
            } else if (ntoks >= 3 && iprefix(toks[1], "ip") && iprefix(toks[2], "default-gateway")) {
                net_cfg_.gateway = 0;
                apply_net_config(now_us, "Default gateway cleared");
                write_str("Default gateway cleared.\r\n");
            } else {
                write_str("% Usage: no hostname | no service dhcp | no ip default-gateway\r\n");
            }
            return;
        }
        return;
    }

    // Interface Ethernet0 configuration commands (USB CDC-NCM)
    if (mode == CliMode::ConfigIfEth) {
        if (std::strcmp(cmd, "default") == 0) {
            net_cfg_ = NetConfig::default_for_role(dsl_cfg_.role);
            apply_net_config(now_us, "Ethernet0 reset to defaults");
            write_str("Interface Ethernet0 settings restored to defaults.\r\n");
            return;
        }
        if (std::strcmp(cmd, "shutdown") == 0) {
            net_cfg_.admin_up = false;
            apply_net_config(now_us, "Ethernet0 administratively shut down");
            write_str("Interface Ethernet0 shut down.\r\n");
            return;
        }
        if (std::strcmp(cmd, "no") == 0) {
            if (ntoks >= 2 && iprefix(toks[1], "shutdown")) {
                net_cfg_.admin_up = true;
                apply_net_config(now_us, "Ethernet0 brought up");
                write_str("Interface Ethernet0 enabled.\r\n");
                return;
            }
            if (ntoks >= 3 && iprefix(toks[1], "ip") && iprefix(toks[2], "address")) {
                net_cfg_.ip_addr = 0;
                apply_net_config(now_us, "Ethernet0 IPv4 address cleared");
                write_str("Interface Ethernet0 IPv4 address cleared.\r\n");
                return;
            }
            write_str("% Usage: no shutdown | no ip address\r\n");
            return;
        }
        if (std::strcmp(cmd, "ip") == 0) {
            if (ntoks < 2 || !iprefix(toks[1], "address")) {
                write_str("% Usage: ip address <a.b.c.d> <mask> | ip address <a.b.c.d>/<1-30>\r\n");
                return;
            }
            if (ntoks < 3) {
                write_str("% Usage: ip address <a.b.c.d> <mask> | ip address <a.b.c.d>/<1-30>\r\n");
                return;
            }
            uint32_t ip = 0, mask = 0;
            const char* slash = std::strchr(toks[2], '/');
            if (slash) {
                char ip_part[24];
                size_t ip_len = static_cast<size_t>(slash - toks[2]);
                if (ip_len == 0 || ip_len >= sizeof(ip_part)) {
                    write_str("% Invalid IPv4/CIDR address.\r\n");
                    return;
                }
                std::memcpy(ip_part, toks[2], ip_len);
                ip_part[ip_len] = '\0';
                if (!parse_ipv4(ip_part, ip) || !parse_cidr_prefix(slash + 1, mask)) {
                    write_str("% Invalid IPv4/CIDR address. Example: ip address 10.77.0.1 255.255.255.0\r\n");
                    return;
                }
            } else {
                if (ntoks < 4 || !parse_ipv4(toks[2], ip) || !parse_ipv4(toks[3], mask) ||
                    !is_valid_netmask(mask)) {
                    write_str("% Invalid IPv4 address or subnet mask. Example: ip address 10.77.0.1 255.255.255.0\r\n");
                    return;
                }
            }
            if (ip == 0 || ip == 0xFFFFFFFFu || (ip & ~mask) == 0 || (ip & ~mask) == ~mask) {
                write_str("% Address must be a valid unicast host IP within the subnet.\r\n");
                return;
            }
            net_cfg_.ip_addr = ip;
            net_cfg_.netmask = mask;
            char ip_s[16], mask_s[16];
            format_ipv4(ip, ip_s, sizeof(ip_s));
            format_ipv4(mask, mask_s, sizeof(mask_s));
            apply_net_config(now_us, "Ethernet0 IPv4 address updated");
            write_fmt("Interface Ethernet0 IPv4 address set to %s %s%s\r\n",
                      ip_s, mask_s,
                      net_cfg_.dhcp_enabled ? " (DHCP lease reset; host will renew)." : ".");
            return;
        }
        return;
    }

    // Interface dsl 0 configuration commands
    if (std::strcmp(cmd, "shutdown") == 0) {
        dsl_cfg_.admin_up = false;
        action_apply_config(now_us, "dsl 0 administratively shut down");
        write_str("Interface dsl 0 shut down (line set to High-Z).\r\n");
        return;
    }
    if (std::strcmp(cmd, "default") == 0) {
        NodeRole keep_role = dsl_cfg_.role;
        dsl_cfg_ = ModemConfig{};
        dsl_cfg_.role = keep_role;
        action_apply_config(now_us, "dsl 0 reset to defaults");
        write_str("Interface dsl 0 settings restored to defaults (retraining).\r\n");
        return;
    }
    if (std::strcmp(cmd, "no") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Use: no shutdown | no dsl sra | no dsl tone <2-29>\r\n");
            return;
        }
        if (iprefix(toks[1], "shutdown")) {
            dsl_cfg_.admin_up = true;
            action_apply_config(now_us, "dsl 0 brought up");
            write_str("Interface dsl 0 enabled (dialing).\r\n");
            return;
        }
        if (iprefix(toks[1], "dsl") && ntoks >= 3) {
            if (iprefix(toks[2], "sra")) {
                dsl_cfg_.sra_enabled = false;
                action_apply_config(now_us, "SRA disabled");
                write_str("Showtime SRA (bit-swapping) disabled.\r\n");
                return;
            }
            if (iprefix(toks[2], "tone") && ntoks >= 4) {
                if (dsl_cfg_.role == NodeRole::Slave) {
                    write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
                    return;
                }
                int k = std::atoi(toks[3]);
                if (k < static_cast<int>(kDmtFirstTone) || k > static_cast<int>(kDmtLastTone) ||
                    k == static_cast<int>(kDmtPilotToneA) || k == static_cast<int>(kDmtPilotToneB)) {
                    write_str("% Tone must be a data tone in 2..29 (excluding pilots 8 and 24).\r\n");
                    return;
                }
                uint32_t next_mask = dsl_cfg_.tone_mask & ~(1u << k);
                if (count_enabled_data_tones(next_mask) < 8) {
                    write_str("% At least 8 data tones must remain enabled.\r\n");
                    return;
                }
                dsl_cfg_.tone_mask = next_mask;
                action_apply_config(now_us, "DSL tone masked");
                write_fmt("Tone T%d disabled (%u data tones active, retraining).\r\n",
                          k, static_cast<unsigned>(count_enabled_data_tones(dsl_cfg_.tone_mask)));
                return;
            }
        }
        write_str("% Usage: no shutdown | no dsl sra | no dsl tone <2-29>\r\n");
        return;
    }

    if (std::strcmp(cmd, "dsl") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Use 'dsl ?'.\r\n");
            return;
        }
        int dm = match_cmd(toks[1], kDslSubCmds, sizeof(kDslSubCmds) / sizeof(kDslSubCmds[0]));
        if (dm < 0) {
            write_fmt("%% %s: \"%s\"\r\n", dm == -2 ? "Ambiguous command" : "Invalid input", toks[1]);
            return;
        }
        const char* sub = kDslSubCmds[dm].name;

        if (std::strcmp(sub, "role") == 0) {
            if (ntoks < 3) {
                write_str("% Usage: dsl role <master|slave>\r\n");
                return;
            }
            if (iprefix(toks[2], "master")) {
                dsl_cfg_.role = NodeRole::Master;
                action_apply_config(now_us, "Role set to Master");
                write_str("DSL role set to Master (retraining).\r\n");
            } else if (iprefix(toks[2], "slave")) {
                dsl_cfg_.role = NodeRole::Slave;
                action_apply_config(now_us, "Role set to Slave");
                write_str("DSL role set to Slave (retraining).\r\n");
            } else {
                write_str("% Usage: dsl role <master|slave>\r\n");
            }
            return;
        }
        if (std::strcmp(sub, "target-snr-margin") == 0) {
            if (dsl_cfg_.role == NodeRole::Slave) {
                write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
                return;
            }
            if (ntoks < 3) {
                write_str("% Usage: dsl target-snr-margin <0-12>\r\n");
                return;
            }
            int db = std::atoi(toks[2]);
            if (db < 0 || db > 12) {
                write_str("% Target SNR margin must be between 0 and 12 dB.\r\n");
                return;
            }
            dsl_cfg_.snr_margin_db = static_cast<uint8_t>(db);
            action_apply_config(now_us, "SNR margin updated");
            write_fmt("Target SNR margin set to %d dB (retraining).\r\n", db);
            return;
        }
        if (std::strcmp(sub, "max-modulation") == 0) {
            if (dsl_cfg_.role == NodeRole::Slave) {
                write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
                return;
            }
            if (ntoks < 3) {
                write_str("% Usage: dsl max-modulation <bpsk|qpsk|16qam|64qam>\r\n");
                return;
            }
            uint8_t bits = 0;
            if (iprefix(toks[2], "bpsk") || std::strcmp(toks[2], "1") == 0) bits = 1;
            else if (iprefix(toks[2], "qpsk") || std::strcmp(toks[2], "2") == 0) bits = 2;
            else if (iprefix(toks[2], "16qam") || iprefix(toks[2], "16-qam") || std::strcmp(toks[2], "4") == 0) bits = 4;
            else if (iprefix(toks[2], "64qam") || iprefix(toks[2], "64-qam") || std::strcmp(toks[2], "6") == 0) bits = 6;
            else {
                write_str("% Usage: dsl max-modulation <bpsk|qpsk|16qam|64qam>\r\n");
                return;
            }
            dsl_cfg_.max_mod_bits = bits;
            action_apply_config(now_us, "Max modulation updated");
            write_fmt("Max modulation capped at %s (retraining).\r\n", modulation_name(bits));
            return;
        }
        if (std::strcmp(sub, "phy") == 0) {
            if (dsl_cfg_.role == NodeRole::Slave) {
                write_str("% PHY mode is Master-authoritative; configure on Master.\r\n");
                return;
            }
            if (ntoks < 3) {
                write_str("% Usage: dsl phy <dmt|css|digital>\r\n");
                return;
            }
            int pm = match_cmd(toks[2], kPhyOptCmds, sizeof(kPhyOptCmds) / sizeof(kPhyOptCmds[0]));
            if (pm < 0) {
                write_fmt("%% %s: \"%s\". Usage: dsl phy <dmt|css|digital>\r\n",
                          pm == -2 ? "Ambiguous PHY mode" : "Invalid PHY mode", toks[2]);
                return;
            }
            PhyMode mode = PhyMode::Dmt;
            if (std::strcmp(kPhyOptCmds[pm].name, "css") == 0) mode = PhyMode::Css;
            else if (std::strcmp(kPhyOptCmds[pm].name, "digital") == 0) mode = PhyMode::Digital;
            dsl_cfg_.phy_mode = mode;
            action_apply_config(now_us, "PHY mode updated");
            write_fmt("DSL PHY mode set to %s (retraining).\r\n", phy_mode_cli_name(mode));
            return;
        }
        if (std::strcmp(sub, "sra") == 0) {
            if (ntoks >= 3) {
                write_str("% Usage: dsl sra (use 'no dsl sra' to disable)\r\n");
                return;
            }
            dsl_cfg_.sra_enabled = true;
            action_apply_config(now_us, "SRA enabled");
            write_str("Showtime SRA (bit-swapping) enabled.\r\n");
            return;
        }
        if (std::strcmp(sub, "tone") == 0) {
            if (dsl_cfg_.role == NodeRole::Slave) {
                write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
                return;
            }
            if (ntoks < 3) {
                write_str("% Usage: dsl tone <2-29|all>\r\n");
                return;
            }
            if (iprefix(toks[2], "all")) {
                dsl_cfg_.tone_mask = kDefaultToneMask;
                action_apply_config(now_us, "All DMT tones enabled");
                write_str("All 26 data tones enabled (retraining).\r\n");
                return;
            }
            int k = std::atoi(toks[2]);
            if (k < static_cast<int>(kDmtFirstTone) || k > static_cast<int>(kDmtLastTone) ||
                k == static_cast<int>(kDmtPilotToneA) || k == static_cast<int>(kDmtPilotToneB)) {
                write_str("% Tone must be a data tone in 2..29 (excluding pilots 8 and 24).\r\n");
                return;
            }
            dsl_cfg_.tone_mask |= (1u << k);
            action_apply_config(now_us, "DSL tone enabled");
            write_fmt("Tone T%d enabled (%u data tones active, retraining).\r\n",
                      k, static_cast<unsigned>(count_enabled_data_tones(dsl_cfg_.tone_mask)));
            return;
        }
        if (std::strcmp(sub, "tone-range") == 0) {
            if (dsl_cfg_.role == NodeRole::Slave) {
                write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
                return;
            }
            if (ntoks < 4) {
                write_str("% Usage: dsl tone-range <first 2-29> <last 2-29>\r\n");
                return;
            }
            int lo = std::atoi(toks[2]);
            int hi = std::atoi(toks[3]);
            if (lo < static_cast<int>(kDmtFirstTone) || hi > static_cast<int>(kDmtLastTone) || lo > hi) {
                write_str("% Tone range must be within 2..29 with first <= last.\r\n");
                return;
            }
            uint32_t mask = 0;
            for (int k = lo; k <= hi; ++k) mask |= (1u << k);
            if (count_enabled_data_tones(mask) < 8) {
                write_str("% Range must include at least 8 data tones (excluding pilots 8 & 24).\r\n");
                return;
            }
            dsl_cfg_.tone_mask = mask;
            action_apply_config(now_us, "DSL tone-range updated");
            write_fmt("Active tone band set to T%d..T%d (%u data tones, retraining).\r\n",
                      lo, hi, static_cast<unsigned>(count_enabled_data_tones(mask)));
            return;
        }
        if (std::strcmp(sub, "tdd-timeout") == 0) {
            if (ntoks < 3) {
                write_str("% Usage: dsl tdd-timeout <50-500> (ms)\r\n");
                return;
            }
            int ms = std::atoi(toks[2]);
            if (ms < 50 || ms > 500) {
                write_str("% TDD timeout must be between 50 and 500 ms.\r\n");
                return;
            }
            dsl_cfg_.tdd_slot_us = static_cast<uint32_t>(ms) * 1000u;
            action_apply_config(now_us, "TDD timeout updated");
            write_fmt("TDD retry timeout ceiling set to %d ms.\r\n", ms);
            return;
        }
        if (std::strcmp(sub, "stats-interval") == 0) {
            if (ntoks < 3) {
                write_str("% Usage: dsl stats-interval <100-2000> (ms)\r\n");
                return;
            }
            int ms = std::atoi(toks[2]);
            if (ms < 100 || ms > 2000) {
                write_str("% Stats interval must be between 100 and 2000 ms.\r\n");
                return;
            }
            dsl_cfg_.stats_interval_us = static_cast<uint32_t>(ms) * 1000u;
            action_apply_config(now_us, "Stats interval updated");
            write_fmt("Telemetry stats interval set to %d ms.\r\n", ms);
            return;
        }
    }
}

void SerialConsole::cli_execute_show(const char* const* toks, size_t ntoks, uint64_t now_us) {
    if (ntoks == 0) {
        write_str("% Incomplete command. Use 'show ?'.\r\n");
        return;
    }
    int m = match_cmd(toks[0], kShowSubCmds, sizeof(kShowSubCmds) / sizeof(kShowSubCmds[0]));
    if (m == -2) {
        write_fmt("%% Ambiguous command: \"%s\"\r\n", toks[0]);
        return;
    }
    if (m < 0) {
        write_fmt("%% Invalid input detected at '%s'.\r\n", toks[0]);
        return;
    }

    const char* sub = kShowSubCmds[m].name;
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;

    if (std::strcmp(sub, "version") == 0) {
        char up[16];
        format_uptime(static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL), up, sizeof(up));
        bool brief = (ntoks >= 2 && iprefix(toks[1], "brief"));
        if (brief) {
            write_fmt("SPLDSL Mini-ADSL | %s (%s) | up %s | %u/26 tones | %s\r\n",
                      hostname_, role_name(dsl_cfg_.role), up,
                      static_cast<unsigned>(raw_stats_.active_tones),
                      modulation_name(raw_stats_.max_mod_bits));
            return;
        }
        write_fmt("SPLDSL Mini-ADSL (TDD-DMT / CSS / Direct PIO Digital) Firmware\r\n"
                  "  Hostname     : %s (default: %s)\r\n"
                  "  Node Role    : %s\r\n"
                  "  Uptime       : %s\r\n"
                  "  Default PHY  : DMT 250 kHz, 64-pt Q15 FFT, 12-sample CP, 26 data tones + 2 pilots\r\n"
                  "  Optional PHYs: CSS-SF4 (31.25 kHz chirps), Direct PIO Digital (3.125 Mbps, Master CLI)\r\n"
                  "  Modulation   : Off / BPSK / QPSK / 16-QAM / 64-QAM / CSS-SF4 / PIO-3.1M\r\n"
                  "  Console      : USB CDC-ACM (Cisco IOS-like CLI) + CDC-NCM (USB Ethernet)\r\n",
                  hostname_, default_node_name_, role_name(dsl_cfg_.role), up);
        return;
    }

    if (std::strcmp(sub, "ip") == 0) {
        if (ntoks >= 3 && iprefix(toks[1], "interface") && iprefix(toks[2], "brief")) {
            char ip_s[16];
            if (net_cfg_.ip_addr != 0) format_ipv4(net_cfg_.ip_addr, ip_s, sizeof(ip_s));
            else std::snprintf(ip_s, sizeof(ip_s), "unassigned");
            const char* dsl_status = !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down");
            const char* dsl_proto = (!dsl_cfg_.admin_up || !linked) ? "down" : "up";
            const char* eth_status = !net_cfg_.admin_up ? "administratively down"
                                                        : (phy_.usb_net_connected ? "up" : "down");
            const char* eth_proto = (!net_cfg_.admin_up || !phy_.usb_net_connected) ? "down" : "up";
            write_str("Interface              IP-Address      OK? Method Status                Protocol\r\n");
            write_fmt("%-22s %-15s YES %-6s %-21s %s\r\n",
                      "DSL0", "unassigned", "unset", dsl_status, dsl_proto);
            write_fmt("%-22s %-15s YES %-6s %-21s %s\r\n",
                      "Ethernet0", ip_s, "manual", eth_status, eth_proto);
            return;
        }
        if (ntoks >= 3 && iprefix(toks[1], "dhcp") && iprefix(toks[2], "binding")) {
            write_str("IP address          Client-ID/              Lease expiration        Type\r\n"
                      "                    Hardware address\r\n");
            if (phy_.dhcp_lease_active && net_cfg_.ip_addr != 0) {
                char ip_s[16], mac_s[20];
                format_ipv4(net_cfg_.ip_addr, ip_s, sizeof(ip_s));
                format_cisco_mac(phy_.dhcp_leased_mac, mac_s, sizeof(mac_s));
                write_fmt("%-19s %-23s %-23s Automatic\r\n", ip_s, mac_s, "120s");
            }
            return;
        }
        write_str("% Usage: show ip interface brief | show ip dhcp binding\r\n");
        return;
    }

    if (std::strcmp(sub, "interfaces") == 0) {
        // Parse optional `DSL0` or `Ethernet0`, followed by optional `brief` or `counters`
        bool show_dsl = true;
        bool show_eth = true;
        size_t idx = 1;
        size_t consumed = 0;
        int ik = parse_iface_name(toks + idx, ntoks - idx, consumed);
        if (ik == 1) {
            show_eth = false;
            idx += consumed;
        } else if (ik == 2) {
            show_dsl = false;
            idx += consumed;
        }
        bool brief = false;
        bool counters = false;
        if (idx < ntoks) {
            int om = match_cmd(toks[idx], kShowIfDslOptCmds, sizeof(kShowIfDslOptCmds) / sizeof(kShowIfDslOptCmds[0]));
            if (om < 0) {
                write_fmt("%% %s: \"%s\"\r\n", om == -2 ? "Ambiguous command" : "Invalid input", toks[idx]);
                return;
            }
            if (std::strcmp(kShowIfDslOptCmds[om].name, "brief") == 0) brief = true;
            else counters = true;
        }

        if (brief) {
            write_str("Interface  Role    Status      Protocol  TX-Rate   RX-Rate   SNR     Atten   Mode\r\n");
            if (show_dsl) {
                char tx_k[16], rx_k[16], snr[16], atten[16];
                fmt1(tx_k, sizeof(tx_k), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f);
                fmt1(rx_k, sizeof(rx_k), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
                fmt1(snr, sizeof(snr), s.snr_db);
                fmt1(atten, sizeof(atten), s.attenuation_db);
                const char* admin_s = !dsl_cfg_.admin_up ? "admin-down" : (linked ? "up" : "down");
                const char* proto_s = !dsl_cfg_.admin_up ? "down" : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle);
                const bool is_css = has_stats_ && raw_stats_.phy_mode == PhyMode::Css;
                const bool is_digital = has_stats_ && raw_stats_.phy_mode == PhyMode::Digital;
                char tones_col[12];
                if (is_digital) std::snprintf(tones_col, sizeof(tones_col), "DIG");
                else if (is_css) std::snprintf(tones_col, sizeof(tones_col), "CSS");
                else std::snprintf(tones_col, sizeof(tones_col), "%2u/26", static_cast<unsigned>(raw_stats_.active_tones));
                write_fmt(is_digital ? "%-10s %-7s %-11s %-9s %6sk   %6sk   %7s %7s %s\r\n"
                                     : "%-10s %-7s %-11s %-9s %6sk   %6sk   %5sdB %5sdB %s\r\n",
                          "dsl 0", role_name(dsl_cfg_.role), admin_s, proto_s,
                          tx_k, rx_k, is_digital ? "N/A" : snr, is_digital ? "N/A" : atten, tones_col);
            }
            if (show_eth) {
                char ip_s[16];
                if (net_cfg_.ip_addr != 0) format_ipv4(net_cfg_.ip_addr, ip_s, sizeof(ip_s));
                else std::snprintf(ip_s, sizeof(ip_s), "unassigned");
                const char* eth_admin = !net_cfg_.admin_up ? "admin-down" : (phy_.usb_net_connected ? "up" : "down");
                const char* eth_proto = (!net_cfg_.admin_up || !phy_.usb_net_connected) ? "down" : "up";
                write_fmt("%-10s %-7s %-11s %-9s IP=%-15s DHCP=%s%s\r\n",
                          "Ethernet0", "USB-NCM", eth_admin, eth_proto,
                          ip_s,
                          net_cfg_.dhcp_enabled ? "on" : "off",
                          phy_.dhcp_lease_active ? "(leased)" : "");
            }
            return;
        }

        if (counters) {
            if (show_dsl) {
                uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
                uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;
                uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
                uint32_t fec_c = raw_stats_.fec_corrected_total - counter_base_fec_;
                write_fmt("dsl 0 MAC / PHY Counters:\r\n"
                          "  TX frames      : %lu\r\n"
                          "  RX frames      : %lu\r\n"
                          "  CRC errors     : %lu\r\n"
                          "  FEC corrected  : %lu bits\r\n"
                          "  ADC overflows  : %lu\r\n"
                          "  TX DMA stalls  : %lu\r\n"
                          "  PHY fail stages: no_sync=%lu hdr_crc=%lu truncated=%lu payload_crc=%lu\r\n"
                          "  Timing         : last_tx=%lu us, last_demod=%lu us\r\n",
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(crc_e), static_cast<unsigned long>(fec_c),
                          static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs),
                          static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls),
                          static_cast<unsigned long>(phy_.fail_stages[2] - counter_base_phy_.fail_stages[2]),
                          static_cast<unsigned long>(phy_.fail_stages[3] - counter_base_phy_.fail_stages[3]),
                          static_cast<unsigned long>(phy_.fail_stages[5] - counter_base_phy_.fail_stages[5]),
                          static_cast<unsigned long>(phy_.fail_stages[6] - counter_base_phy_.fail_stages[6]),
                          static_cast<unsigned long>(phy_.tx_dur_us),
                          static_cast<unsigned long>(phy_.demod_us));
            }
            if (show_eth) {
                write_fmt("Ethernet0 (USB CDC-NCM) Counters:\r\n"
                          "     %lu packets input, %lu bytes\r\n"
                          "     %lu packets output, %lu bytes, %lu drops\r\n",
                          static_cast<unsigned long>(phy_.eth_rx_frames - counter_base_phy_.eth_rx_frames),
                          static_cast<unsigned long>(phy_.eth_rx_bytes - counter_base_phy_.eth_rx_bytes),
                          static_cast<unsigned long>(phy_.eth_tx_frames - counter_base_phy_.eth_tx_frames),
                          static_cast<unsigned long>(phy_.eth_tx_bytes - counter_base_phy_.eth_tx_bytes),
                          static_cast<unsigned long>(phy_.eth_drops - counter_base_phy_.eth_drops));
            }
            return;
        }

        if (show_dsl) {
            char snr[16], vpp[16], bias[16], rise[16], drift[16], atten[16], pnoise[16], floor_s[16], len_s[16];
            char tx_k[16], rx_k[16], tx_d[16], dmu[16], err_p[16], pay_s[16];
            fmt1(snr, sizeof(snr), s.snr_db);
            fmt1(vpp, sizeof(vpp), s.signal_vpp_mv);
            fmt1(bias, sizeof(bias), s.dc_offset_mv);
            fmt1(rise, sizeof(rise), s.rc_rise_time_us);
            fmt1(drift, sizeof(drift), s.clock_drift_ppm);
            fmt1(atten, sizeof(atten), s.attenuation_db);
            fmt1(pnoise, sizeof(pnoise), s.preamble_noise_mv);
            fmt1(floor_s, sizeof(floor_s), s.noise_floor_db);
            format_est_line_length(len_s, sizeof(len_s), s.attenuation_db, has_stats_ && linked);
            fmt1(tx_k, sizeof(tx_k), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f);
            fmt1(rx_k, sizeof(rx_k), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
            fmt2(tx_d, sizeof(tx_d), static_cast<float>(phy_.tx_dur_us) / 1000.0f);
            fmt2(dmu, sizeof(dmu), static_cast<float>(phy_.demod_us) / 1000.0f);
            uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
            uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;
            uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
            uint32_t fec_c = raw_stats_.fec_corrected_total - counter_base_fec_;
            uint32_t att = rx_f + crc_e;
            if (att > 0) fmt2(err_p, sizeof(err_p), 100.0f * static_cast<float>(crc_e) / static_cast<float>(att));
            else std::snprintf(err_p, sizeof(err_p), "0.00");

            float ptx = 0.0f, prx = 0.0f;
            compute_throughput_kbps(now_us, ptx, prx);
            fmt2(pay_s, sizeof(pay_s), ptx + prx);

            const ModemConfig& eff = has_stats_ ? phy_.live_cfg : dsl_cfg_;
            const PhyMode active_phy = has_stats_ ? raw_stats_.phy_mode : PhyMode::Dmt;
            const char* max_mod_s = (active_phy == PhyMode::Digital) ? "PIO-3.1M"
                                    : (active_phy == PhyMode::Css)   ? "CSS-SF4"
                                                                     : modulation_name(raw_stats_.max_mod_bits);
            write_fmt("dsl 0 is %s, line protocol is %s (%s, PHY: %s)\r\n",
                      !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down"),
                      !dsl_cfg_.admin_up ? "down" : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle),
                      role_name(dsl_cfg_.role),
                      phy_mode_display_name(active_phy));
            write_fmt("  Line profile%s: phy=%s margin=%udB max-mod=%s SRA=%s tones=%u/26 tdd=%lums\r\n",
                      dsl_cfg_.role == NodeRole::Slave ? " (from Master)" : "",
                      phy_mode_cli_name(dsl_cfg_.role == NodeRole::Slave ? active_phy : dsl_cfg_.phy_mode),
                      static_cast<unsigned>(eff.snr_margin_db),
                      modulation_name(eff.max_mod_bits),
                      dsl_cfg_.sra_enabled ? "on" : "off",
                      static_cast<unsigned>(count_enabled_data_tones(eff.tone_mask)),
                      static_cast<unsigned long>(dsl_cfg_.tdd_slot_us / 1000u));
            if (active_phy != PhyMode::Digital) {
                write_fmt("  Physical layer:\r\n"
                          "    Peak-to-peak     : %s mV        Line DC bias   : %s mV\r\n"
                          "    Edge rise time   : %s us        Clock drift    : %s ppm\r\n"
                          "    Est. attenuation : %s dB        Preamble noise : %s mV RMS\r\n"
                          "    Est. line length : %-12s Quiet floor    : %s dBFS\r\n"
                          "    Signal-to-noise  : %s dB\r\n",
                          vpp, bias, rise, drift, atten, pnoise, len_s, floor_s, snr);
            } else {
                write_str("  Analog measurements unavailable in Digital PIO mode.\r\n");
            }
            write_fmt("  Modulation & timing:\r\n"
                      "    Active PHY       : %-12s  Max modulation : %s\r\n"
                      "    Data tones       : %-12u  Raw TX / RX    : %s / %s kbps\r\n"
                      "    TX duration      : %s ms        RX demod       : %s ms\r\n",
                      phy_mode_display_name(active_phy),
                      max_mod_s,
                      static_cast<unsigned>(raw_stats_.active_tones),
                      tx_k, rx_k, tx_d, dmu);
            write_fmt("  Transport:\r\n"
                      "    Payload rate     : %s kbps      Round trip     : %u ms\r\n"
                      "    TX/RX frames     : %lu / %lu    FEC bits       : %lu\r\n"
                      "    RX errors        : %lu (%s%%)\r\n",
                      pay_s, static_cast<unsigned>(s.rtt_ms),
                      static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                      static_cast<unsigned long>(fec_c),
                      static_cast<unsigned long>(crc_e), err_p);
        }
        if (show_eth) {
            char mac_s[20];
            format_cisco_mac(phy_.usb_mac, mac_s, sizeof(mac_s));
            const char* eth_status = !net_cfg_.admin_up ? "administratively down"
                                                        : (phy_.usb_net_connected ? "up" : "down");
            const char* eth_proto = (!net_cfg_.admin_up || !phy_.usb_net_connected) ? "down" : "up";
            write_fmt("Ethernet0 is %s, line protocol is %s\r\n"
                      "  Hardware is USB CDC-NCM, address is %s\r\n",
                      eth_status, eth_proto, mac_s);
            if (net_cfg_.ip_addr != 0) {
                char ip_s[16];
                format_ipv4(net_cfg_.ip_addr, ip_s, sizeof(ip_s));
                write_fmt("  Internet address is %s/%u\r\n",
                          ip_s, static_cast<unsigned>(netmask_to_prefix_len(net_cfg_.netmask)));
            } else {
                write_str("  Internet protocol processing disabled\r\n");
            }
            write_fmt("  MTU 1500 bytes, BW 12000 Kbit/sec, DLY 1000 usec\r\n"
                      "  Encapsulation ARPA, DHCP server %s (%u active %s)\r\n"
                      "     %lu packets input, %lu bytes\r\n"
                      "     %lu packets output, %lu bytes, %lu drops\r\n",
                      net_cfg_.dhcp_enabled ? "enabled" : "disabled",
                      phy_.dhcp_lease_active ? 1u : 0u,
                      phy_.dhcp_lease_active ? "lease" : "leases",
                      static_cast<unsigned long>(phy_.eth_rx_frames - counter_base_phy_.eth_rx_frames),
                      static_cast<unsigned long>(phy_.eth_rx_bytes - counter_base_phy_.eth_rx_bytes),
                      static_cast<unsigned long>(phy_.eth_tx_frames - counter_base_phy_.eth_tx_frames),
                      static_cast<unsigned long>(phy_.eth_tx_bytes - counter_base_phy_.eth_tx_bytes),
                      static_cast<unsigned long>(phy_.eth_drops - counter_base_phy_.eth_drops));
        }
        return;
    }

    if (std::strcmp(sub, "dsl") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Use 'show dsl tones|scope|spectrum'.\r\n");
            return;
        }
        int dm = match_cmd(toks[1], kShowDslSubCmds, sizeof(kShowDslSubCmds) / sizeof(kShowDslSubCmds[0]));
        if (dm < 0) {
            write_fmt("%% %s: \"%s\"\r\n", dm == -2 ? "Ambiguous command" : "Invalid input", toks[1]);
            return;
        }
        const char* dsub = kShowDslSubCmds[dm].name;
        if (has_stats_ && (raw_stats_.phy_mode == PhyMode::Digital ||
                           (raw_stats_.phy_mode == PhyMode::Css && std::strcmp(dsub, "tones") == 0))) {
            write_fmt("%% %s unavailable on %s.\r\n", dsub, phy_mode_display_name(raw_stats_.phy_mode));
            return;
        }
        if (std::strcmp(dsub, "tones") == 0) {
            const uint32_t eff_mask = has_stats_ ? phy_.live_cfg.tone_mask : dsl_cfg_.tone_mask;
            bool brief = (ntoks >= 3 && iprefix(toks[2], "brief"));
            if (brief) {
                char bmap[kDmtLastTone - kDmtFirstTone + 2] = {};
                size_t loaded = 0;
                float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
                size_t allowed = 0;
                for (size_t t = kDmtFirstTone; t <= kDmtLastTone; ++t) {
                    bool is_pilot = (t == kDmtPilotToneA || t == kDmtPilotToneB);
                    bool masked = (!is_pilot && (((eff_mask >> t) & 1u) == 0u));
                    uint8_t bits = raw_stats_.bits_per_tone[t];
                    char ch = is_pilot ? 'P' : (masked ? 'x' : (bits ? static_cast<char>('0' + bits) : '.'));
                    bmap[t - kDmtFirstTone] = ch;
                    if (!is_pilot && !masked) {
                        ++allowed;
                        float db = static_cast<float>(s.snr_per_tone[t]) * 0.25f;
                        if (db < min_snr) min_snr = db;
                        if (db > max_snr) max_snr = db;
                        sum_snr += db;
                        if (bits > 0) ++loaded;
                    }
                }
                char min_s[12], avg_s[12], max_s[12], rate_s[12];
                fmt1(min_s, sizeof(min_s), allowed ? min_snr : 0.0f);
                fmt1(avg_s, sizeof(avg_s), allowed ? (sum_snr / static_cast<float>(allowed)) : 0.0f);
                fmt1(max_s, sizeof(max_s), allowed ? max_snr : 0.0f);
                fmt1(rate_s, sizeof(rate_s), static_cast<float>(dmt_raw_bitrate(raw_stats_.bits_per_tone)) / 1000.0f);
                write_fmt("T%02u-T%02u [%s]  loaded=%u/%u  SNR=%s/%s/%s dB  raw=%s kbps\r\n",
                          static_cast<unsigned>(kDmtFirstTone), static_cast<unsigned>(kDmtLastTone),
                          bmap, static_cast<unsigned>(loaded), static_cast<unsigned>(allowed),
                          min_s, avg_s, max_s, rate_s);
                return;
            }
            write_fmt("Tone  Freq(kHz)  SNR(dB)  Bits  Mod     Bar\r\n");
            for (size_t t = 0; t < kDmtNumTones; ++t) {
                float freq = (static_cast<float>(t) * 250.0f) / 64.0f;
                float db = static_cast<float>(s.snr_per_tone[t]) * 0.25f;
                uint8_t bits = raw_stats_.bits_per_tone[t];
                bool is_pilot = (t == kDmtPilotToneA || t == kDmtPilotToneB);
                bool masked = (t >= kDmtFirstTone && t <= kDmtLastTone && !is_pilot &&
                               (((eff_mask >> t) & 1u) == 0u));
                char fs[12], ds[12];
                fmt2(fs, sizeof(fs), freq);
                fmt1(ds, sizeof(ds), db);
                int bar_len = std::clamp(static_cast<int>(db * 0.5f), 0, 24);
                char bar[25];
                std::memset(bar, is_pilot ? '=' : (masked ? 'x' : (bits ? '#' : '.')), static_cast<size_t>(bar_len));
                bar[bar_len] = '\0';
                write_fmt("T%-2u   %7s    %5s    %-4u  %-6s  %s\r\n",
                          static_cast<unsigned>(t), fs, ds,
                          static_cast<unsigned>(bits),
                          is_pilot ? "Pilot" : (masked ? "Masked" : modulation_name(bits)),
                          bar);
            }
            return;
        }
        if (std::strcmp(dsub, "scope") == 0) {
            uint8_t cnt = 64;
            if (ntoks >= 3) {
                int req = std::atoi(toks[2]);
                if (req == 16 || req == 32 || req == 64) cnt = static_cast<uint8_t>(req);
            }
            char vpp[12], bias[12];
            fmt3(vpp, sizeof(vpp), raw_stats_.signal_vpp_mv / 1000.0f);
            fmt3(bias, sizeof(bias), raw_stats_.dc_offset_mv / 1000.0f);
            write_fmt("Wire voltage capture (%u samples, 250 kHz ADC)  Vpp=%s V  DC bias=%s V\r\n",
                      static_cast<unsigned>(cnt), vpp, bias);
            constexpr int kRows = 9;
            constexpr int kCols = 64;
            int col_y[kCols];
            for (int x = 0; x < kCols; ++x) {
                int sidx = (x * (cnt - 1)) / (kCols - 1);
                float v = (1.0f + static_cast<float>(raw_stats_.scope[sidx]) / 127.0f) * 1.65f;
                int y = static_cast<int>(std::lround((1.0f - std::clamp(v / 3.3f, 0.0f, 1.0f)) * (kRows - 1)));
                col_y[x] = std::clamp(y, 0, kRows - 1);
            }
            for (int r = 0; r < kRows; ++r) {
                const char* yl = (r == 0) ? "3.3V " : (r == kRows / 2) ? "1.65V" : (r == kRows - 1) ? "0.0V " : "     ";
                write_fmt("%s|", yl);
                for (int x = 0; x < kCols; ++x) {
                    write_str(col_y[x] == r ? "*" : " ");
                }
                write_str("|\r\n");
            }
            return;
        }
        if (std::strcmp(dsub, "spectrum") == 0) {
            bool brief = (ntoks >= 3 && iprefix(toks[2], "brief"));
            if (brief) {
                static constexpr char kLevels[] = " .:-=+*#%@";
                char spark[kSpectrumBins + 1] = {};
                uint8_t peak_mag = 0;
                size_t peak_bin = 0;
                for (size_t i = 0; i < kSpectrumBins; ++i) {
                    uint8_t mag = raw_stats_.spectrum[i];
                    if (mag > peak_mag) { peak_mag = mag; peak_bin = i; }
                    size_t lvl = std::min<size_t>(9, static_cast<size_t>(mag) / 26u);
                    spark[i] = kLevels[lvl];
                }
                char fpk[12];
                fmt2(fpk, sizeof(fpk), (static_cast<float>(peak_bin) * 250.0f) / 64.0f);
                write_fmt("Spectrum 0-125kHz [%s]  peak=bin %u (%s kHz, mag %u)\r\n",
                          spark, static_cast<unsigned>(peak_bin), fpk, static_cast<unsigned>(peak_mag));
                return;
            }
            write_str("Bin   Freq(kHz)  Mag   Bar\r\n");
            for (size_t i = 0; i < kSpectrumBins; ++i) {
                float freq = (static_cast<float>(i) * 250.0f) / 64.0f;
                char fs[12];
                fmt2(fs, sizeof(fs), freq);
                uint8_t mag = raw_stats_.spectrum[i];
                int blen = std::clamp(static_cast<int>(mag) / 8, 0, 32);
                char bar[33];
                std::memset(bar, '#', static_cast<size_t>(blen));
                bar[blen] = '\0';
                write_fmt("%-3u   %7s    %3u   %s\r\n",
                          static_cast<unsigned>(i), fs, static_cast<unsigned>(mag), bar);
            }
            return;
        }
        return;
    }

    if (std::strcmp(sub, "bandwidth") == 0) {
        const char* label = speedtest_state_name(st_has_report_ ? st_latest_.state : SpeedTestState::Idle, linked);
        if (!st_has_report_) {
            write_fmt("Bandwidth test: %s (run 'test bandwidth start' when in Showtime)\r\n", label);
            return;
        }
        char tx_k[16], rx_k[16], sec_s[16], tx_kb[16], rx_kb[16];
        fmt1(tx_k, sizeof(tx_k), static_cast<float>(st_latest_.bps) / 1000.0f);
        fmt1(rx_k, sizeof(rx_k), static_cast<float>(st_latest_.rx_bps) / 1000.0f);
        fmt1(sec_s, sizeof(sec_s), static_cast<float>(st_latest_.elapsed_ms) / 1000.0f);
        fmt1(tx_kb, sizeof(tx_kb), static_cast<float>(st_latest_.bytes_acked) / 1000.0f);
        fmt1(rx_kb, sizeof(rx_kb), static_cast<float>(st_latest_.rx_bytes) / 1000.0f);
        const char* phase_s = (st_latest_.state == SpeedTestState::Running)
                                  ? (st_latest_.phase ? " (RX phase)" : " (TX phase)")
                                  : "";
        write_fmt("Bandwidth test status : %s%s\r\n"
                  "  TX Goodput          : %s kbps (%lu bps, %s kB / %lu bytes)\r\n"
                  "  RX Goodput          : %s kbps (%lu bps, %s kB / %lu bytes)\r\n"
                  "  Elapsed             : %s s\r\n",
                  label, phase_s,
                  tx_k, static_cast<unsigned long>(st_latest_.bps), tx_kb, static_cast<unsigned long>(st_latest_.bytes_acked),
                  rx_k, static_cast<unsigned long>(st_latest_.rx_bps), rx_kb, static_cast<unsigned long>(st_latest_.rx_bytes),
                  sec_s);
        return;
    }

    if (std::strcmp(sub, "messages") == 0) {
        bool brief = (ntoks >= 2 && iprefix(toks[1], "brief"));
        size_t start_i = (brief && msg_count_ > 5) ? (msg_count_ - 5) : 0;
        write_fmt("ARQ Messages (%u stored%s, status: %s):\r\n",
                  static_cast<unsigned>(msg_count_),
                  brief ? ", last 5" : "",
                  chat_status_);
        for (size_t i = start_i; i < msg_count_; ++i) {
            size_t oldest = (msg_head_ + kMaxChatEntries - msg_count_) % kMaxChatEntries;
            const ChatEntry& e = msgs_[(oldest + i) % kMaxChatEntries];
            char ts[12];
            format_uptime(e.uptime_sec, ts, sizeof(ts));
            const char* st_s = e.mine ? (e.status == MsgStatus::Delivered ? "delivered"
                                         : e.status == MsgStatus::Sending ? "sending"
                                         : "failed")
                                      : "received";
            write_fmt("  %s [%s] #%-4u (%s): %s\r\n",
                      ts, e.mine ? "TX" : "RX", static_cast<unsigned>(e.seq), st_s, e.text);
        }
        return;
    }

    if (std::strcmp(sub, "logging") == 0) {
        bool csv = (ntoks >= 2 && iprefix(toks[1], "csv"));
        bool brief = (ntoks >= 2 && iprefix(toks[1], "brief"));
        if (csv) {
            write_str("Time,Event\r\n");
            for (size_t i = 0; i < log_count_; ++i) {
                size_t oldest = (log_head_ + kMaxLogEntries - log_count_) % kMaxLogEntries;
                const LogEntry& e = logs_[(oldest + i) % kMaxLogEntries];
                char ts[12];
                format_uptime(e.uptime_sec, ts, sizeof(ts));
                write_fmt("%s,\"%s\"\r\n", ts, e.text);
            }
        } else {
            size_t start_i = (brief && log_count_ > 5) ? (log_count_ - 5) : 0;
            write_fmt("Syslog logging: %s (buffer: %u/%u entries%s)\r\n",
                      cli_term_monitor_ ? "console monitor enabled" : "console monitor disabled",
                      static_cast<unsigned>(log_count_), static_cast<unsigned>(kMaxLogEntries),
                      brief ? ", last 5" : "");
            for (size_t i = start_i; i < log_count_; ++i) {
                size_t oldest = (log_head_ + kMaxLogEntries - log_count_) % kMaxLogEntries;
                const LogEntry& e = logs_[(oldest + i) % kMaxLogEntries];
                char ts[12];
                format_uptime(e.uptime_sec, ts, sizeof(ts));
                write_fmt("  %s  %s\r\n", ts, e.text);
            }
        }
        return;
    }

    if (std::strcmp(sub, "running-config") == 0) {
        bool brief = (ntoks >= 2 && iprefix(toks[1], "brief"));
        write_str("Building configuration...\r\n\r\n");
        cli_print_config_block(hostname_, dsl_cfg_, net_cfg_, brief);
        return;
    }

    if (std::strcmp(sub, "startup-config") == 0) {
        if (!store_ops_.load) {
            write_str("% Non-volatile flash storage is not available on this target.\r\n");
            return;
        }
        PersistedConfig saved{};
        if (!store_ops_.load(saved, store_ops_.user)) {
            write_str("startup-config is not present\r\n");
            return;
        }
        bool brief = (ntoks >= 2 && iprefix(toks[1], "brief"));
        const char* host = saved.hostname[0] ? saved.hostname : default_node_name_;
        cli_print_config_block(host, saved.to_modem_config(), saved.to_net_config(), brief);
        return;
    }
}

void SerialConsole::cli_print_config_block(const char* host, const ModemConfig& cfg,
                                           const NetConfig& net_cfg, bool brief) {
    const ModemConfig def{};
    const NetConfig ndef = NetConfig::default_for_role(cfg.role);
    write_str("!\r\n");
    if (!brief || net_cfg.dhcp_enabled != ndef.dhcp_enabled) {
        write_fmt("%sservice dhcp\r\n!\r\n", net_cfg.dhcp_enabled ? "" : "no ");
    }
    if (!brief || std::strcmp(host, default_node_name_) != 0) {
        write_fmt("hostname %s\r\n!\r\n", host);
    }
    write_str("interface DSL0\r\n");
    write_fmt(" dsl role %s\r\n", cfg.role == NodeRole::Slave ? "slave" : "master");
    if (cfg.role != NodeRole::Slave) {
        if (!brief || cfg.snr_margin_db != def.snr_margin_db) {
            write_fmt(" dsl target-snr-margin %u\r\n", static_cast<unsigned>(cfg.snr_margin_db));
        }
        if (!brief || cfg.max_mod_bits != def.max_mod_bits) {
            write_fmt(" dsl max-modulation %s\r\n", mod_cli_name(cfg.max_mod_bits));
        }
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
            if (((cfg.tone_mask >> k) & 1u) == 0u) {
                write_fmt(" no dsl tone %u\r\n", static_cast<unsigned>(k));
            }
        }
    }
    if (!brief || cfg.sra_enabled != def.sra_enabled) {
        write_fmt(" %sdsl sra\r\n", cfg.sra_enabled ? "" : "no ");
    }
    if (cfg.role != NodeRole::Slave && (!brief || cfg.phy_mode != def.phy_mode)) {
        write_fmt(" dsl phy %s\r\n", phy_mode_cli_name(cfg.phy_mode));
    }
    if (!brief || cfg.tdd_slot_us != def.tdd_slot_us) {
        write_fmt(" dsl tdd-timeout %lu\r\n", static_cast<unsigned long>(cfg.tdd_slot_us / 1000u));
    }
    if (!brief || cfg.stats_interval_us != def.stats_interval_us) {
        write_fmt(" dsl stats-interval %lu\r\n", static_cast<unsigned long>(cfg.stats_interval_us / 1000u));
    }
    if (!brief || !cfg.admin_up) {
        write_fmt(" %sshutdown\r\n", cfg.admin_up ? "no " : "");
    }
    const bool eth_non_default = (net_cfg.ip_addr != ndef.ip_addr) ||
                                 (net_cfg.netmask != ndef.netmask) ||
                                 (net_cfg.admin_up != ndef.admin_up);
    if (!brief || eth_non_default) {
        write_str("!\r\ninterface Ethernet0\r\n");
        if (!brief || net_cfg.ip_addr != ndef.ip_addr || net_cfg.netmask != ndef.netmask) {
            if (net_cfg.ip_addr != 0) {
                char ip_s[16], mask_s[16];
                format_ipv4(net_cfg.ip_addr, ip_s, sizeof(ip_s));
                format_ipv4(net_cfg.netmask, mask_s, sizeof(mask_s));
                write_fmt(" ip address %s %s\r\n", ip_s, mask_s);
            } else {
                write_str(" no ip address\r\n");
            }
        }
        if (!brief || !net_cfg.admin_up) {
            write_fmt(" %sshutdown\r\n", net_cfg.admin_up ? "no " : "");
        }
    }
    if (net_cfg.gateway != 0) {
        char gw_s[16];
        format_ipv4(net_cfg.gateway, gw_s, sizeof(gw_s));
        write_fmt("!\r\nip default-gateway %s\r\n", gw_s);
    }
    write_str("!\r\nend\r\n");
}

void SerialConsole::cli_start_ping(uint8_t count, uint64_t now_us) {
    ping_active_ = true;
    ping_waiting_ack_ = false;
    ping_total_ = count;
    ping_sent_ = 0;
    ping_ok_ = 0;
    ping_rtt_min_ms_ = 0;
    ping_rtt_max_ms_ = 0;
    ping_rtt_sum_ms_ = 0;
    ping_next_send_us_ = now_us;
    write_fmt("Type escape sequence to abort.\r\n"
              "Sending %u, ARQ echo probes over dsl 0, timeout is 2 seconds:\r\n",
              static_cast<unsigned>(count));
    cli_send_next_ping(now_us);
}

void SerialConsole::cli_send_next_ping(uint64_t now_us) {
    ++ping_sent_;
    uint16_t seq = next_text_seq_;
    next_text_seq_ = static_cast<uint16_t>((next_text_seq_ + 1u) & kChatSeqMask);
    ping_seq_ = seq;
    ping_sent_us_ = now_us;
    ping_waiting_ack_ = true;

    char payload[24];
    int plen = std::snprintf(payload, sizeof(payload), "PING %u/%u",
                             static_cast<unsigned>(ping_sent_),
                             static_cast<unsigned>(ping_total_));
    if (plen < 0) plen = 0;
    uint8_t pkt[3 + 24];
    pkt[0] = static_cast<uint8_t>(BleMsgType::Text);
    pkt[1] = static_cast<uint8_t>(seq & 0xFFu);
    pkt[2] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
    std::memcpy(pkt + 3, payload, static_cast<size_t>(plen));
    if (!tx_fn_ || !tx_fn_(pkt, 3u + static_cast<size_t>(plen), user_)) {
        ping_waiting_ack_ = false;
        if (monitor_view_ == MonitorView::None) write_str(".");
        if (ping_sent_ >= ping_total_) {
            cli_finish_ping(now_us, false);
        } else {
            ping_next_send_us_ = now_us + 250000ULL;
        }
    }
}

void SerialConsole::cli_finish_ping(uint64_t now_us, bool aborted) {
    ping_active_ = false;
    ping_waiting_ack_ = false;
    write_str("\r\n");
    uint8_t sent = ping_sent_ > 0 ? ping_sent_ : 1;
    uint32_t pct = (static_cast<uint32_t>(ping_ok_) * 100u) / static_cast<uint32_t>(sent);
    if (ping_ok_ > 0) {
        uint32_t avg = ping_rtt_sum_ms_ / ping_ok_;
        write_fmt("Success rate is %lu percent (%u/%u), round-trip min/avg/max = %lu/%lu/%lu ms%s\r\n",
                  static_cast<unsigned long>(pct),
                  static_cast<unsigned>(ping_ok_), static_cast<unsigned>(ping_sent_),
                  static_cast<unsigned long>(ping_rtt_min_ms_),
                  static_cast<unsigned long>(avg),
                  static_cast<unsigned long>(ping_rtt_max_ms_),
                  aborted ? " (aborted)" : "");
        add_log(now_us, "Ping test %u/%u (avg %lu ms)",
                static_cast<unsigned>(ping_ok_), static_cast<unsigned>(ping_sent_),
                static_cast<unsigned long>(avg));
    } else {
        write_fmt("Success rate is 0 percent (0/%u)%s\r\n",
                  static_cast<unsigned>(ping_sent_),
                  aborted ? " (aborted)" : "");
        add_log(now_us, "Ping test 0/%u (failed)", static_cast<unsigned>(ping_sent_));
    }
    if (!aborted && session_active_ && monitor_view_ == MonitorView::None) {
        cli_print_prompt();
    }
}

void SerialConsole::cli_finish_dial(uint64_t now_us, bool aborted, bool acked) {
    dial_active_ = false;
    dial_acked_ = false;
    write_str("\r\n");
    if (aborted) {
        write_str("Call aborted.\r\n");
        add_log(now_us, "Dial aborted");
    } else if (acked) {
        write_str("Call completed (Master rung).\r\n");
        add_log(now_us, "Dial completed (Master rung)");
    } else {
        write_str("Call failed (no acknowledgment from Master).\r\n");
        add_log(now_us, "Dial failed (no ACK)");
    }
    if (!aborted && session_active_ && monitor_view_ == MonitorView::None) {
        cli_print_prompt();
    }
}

void SerialConsole::cli_execute_test(const char* const* toks, size_t ntoks, uint64_t now_us) {
    if (ntoks == 0) {
        write_str("% Incomplete command. Use 'test ?' (bandwidth | line | retrain | tones).\r\n");
        return;
    }
    int m = match_cmd(toks[0], kTestSubCmds, sizeof(kTestSubCmds) / sizeof(kTestSubCmds[0]));
    if (m == -2) {
        write_fmt("%% Ambiguous command: \"%s\"\r\n", toks[0]);
        return;
    }
    if (m < 0) {
        write_fmt("%% Invalid input detected at '%s'. Use 'test ?'.\r\n", toks[0]);
        return;
    }

    const char* sub = kTestSubCmds[m].name;
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;

    if (std::strcmp(sub, "bandwidth") == 0) {
        bool start = !st_running_;
        if (ntoks >= 2) {
            if (iprefix(toks[1], "start")) start = true;
            else if (iprefix(toks[1], "stop")) start = false;
            else {
                write_fmt("%% Invalid argument '%s'. Use start or stop.\r\n", toks[1]);
                return;
            }
        }
        if (action_speedtest(start, now_us)) {
            write_str(start ? "Bandwidth test started (6 s TX + 6 s RX; 'show bandwidth' or Ctrl-C to stop).\r\n"
                            : "Bandwidth test stop requested.\r\n");
        } else {
            write_str("% Cannot start bandwidth test (link must be in Showtime).\r\n");
        }
        return;
    }

    if (std::strcmp(sub, "retrain") == 0) {
        if (!dsl_cfg_.admin_up) {
            write_str("% Interface dsl 0 is administratively down.\r\n");
            return;
        }
        if (st_running_) {
            write_str("% Cannot run retrain test while bandwidth test is active.\r\n");
            return;
        }
        if (action_retrain(now_us)) {
            retrain_test_active_ = true;
            retrain_saw_non_showtime_ = !linked;
            retrain_start_us_ = now_us;
            write_str("Retrain test started (waiting up to 15 s for Showtime; Ctrl-C to abort)...\r\n");
        } else {
            write_str("% Failed to initiate retrain.\r\n");
        }
        return;
    }

    if (std::strcmp(sub, "line") == 0) {
        if (!has_stats_) {
            write_str("Line Qualification Test: FAIL (no telemetry received yet)\r\n");
            return;
        }
        int fails = 0;
        int warns = 0;
        auto check = [&](const char* name, const char* val, const char* st) {
            if (std::strcmp(st, "FAIL") == 0) ++fails;
            else if (std::strcmp(st, "WARN") == 0) ++warns;
            write_fmt("  %-20s %-18s [%s]\r\n", name, val, st);
        };

        char v[32];
        write_str("Differential Copper Line Qualification Test (dsl 0):\r\n");
        check("Link state", link_state_name(raw_stats_.link_state), linked ? "PASS" : "FAIL");

        char num[16];
        if (raw_stats_.phy_mode != PhyMode::Digital) {
            fmt1(num, sizeof(num), s.signal_vpp_mv);
            std::snprintf(v, sizeof(v), "%s mV", num);
            check("Diff peak-to-peak", v,
                  s.signal_vpp_mv >= 600.0f ? "PASS" : (s.signal_vpp_mv >= 250.0f ? "WARN" : "FAIL"));

            fmt1(num, sizeof(num), s.dc_offset_mv);
            std::snprintf(v, sizeof(v), "%s mV", num);
            float bias_err = std::fabs(s.dc_offset_mv - 1650.0f);
            check("Diff DC balance", v, bias_err <= 150.0f ? "PASS" : (bias_err <= 350.0f ? "WARN" : "FAIL"));

            fmt1(num, sizeof(num), s.snr_db);
            std::snprintf(v, sizeof(v), "%s dB", num);
            check("Line SNR", v, s.snr_db >= 14.0f ? "PASS" : (s.snr_db >= 8.0f ? "WARN" : "FAIL"));

            fmt1(num, sizeof(num), s.attenuation_db);
            std::snprintf(v, sizeof(v), "%s dB", num);
            check("Est. attenuation", v, s.attenuation_db <= 18.0f ? "PASS" : (s.attenuation_db <= 28.0f ? "WARN" : "FAIL"));

            format_est_line_length(v, sizeof(v), s.attenuation_db, linked);
            check("Est. line length", v, "INFO");

            fmt1(num, sizeof(num), s.noise_floor_db);
            std::snprintf(v, sizeof(v), "%s dBFS", num);
            check("Quiet noise floor", v, s.noise_floor_db <= -42.0f ? "PASS" : (s.noise_floor_db <= -32.0f ? "WARN" : "FAIL"));
        }

        if (raw_stats_.phy_mode == PhyMode::Dmt) {
            fmt1(num, sizeof(num), s.clock_drift_ppm);
            std::snprintf(v, sizeof(v), "%s ppm", num);
            check("Clock drift", v, std::fabs(s.clock_drift_ppm) <= 40.0f ? "PASS" : (std::fabs(s.clock_drift_ppm) <= 100.0f ? "WARN" : "FAIL"));

            std::snprintf(v, sizeof(v), "%u / 26", static_cast<unsigned>(raw_stats_.active_tones));
            check("Active data tones", v, raw_stats_.active_tones >= 16 ? "PASS" : (raw_stats_.active_tones >= 8 ? "WARN" : "FAIL"));
        }

        uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
        uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
        uint32_t att = rx_f + crc_e;
        float err_pct = att > 0 ? (100.0f * static_cast<float>(crc_e) / static_cast<float>(att)) : 0.0f;
        fmt2(num, sizeof(num), err_pct);
        std::snprintf(v, sizeof(v), "%s%% (%lu/%lu)", num, static_cast<unsigned long>(crc_e), static_cast<unsigned long>(att));
        check("RX error rate", v, err_pct <= 1.0f ? "PASS" : (err_pct <= 5.0f ? "WARN" : "FAIL"));

        if (raw_stats_.phy_mode != PhyMode::Digital) {
            std::snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls));
            check("TX DMA stalls", v, phy_.tx_stalls == counter_base_phy_.tx_stalls ? "PASS" : "WARN");
            std::snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs));
            check("ADC overflows", v, phy_.adc_overs == counter_base_phy_.adc_overs ? "PASS" : "WARN");
        }

        const char* verdict = (fails > 0) ? "FAIL" : (warns > 0 ? "WARN" : "PASS");
        write_fmt("Result: %s (%d fail, %d warn)\r\n", verdict, fails, warns);
        add_log(now_us, "Line test: %s (%dF/%dW)", verdict, fails, warns);
        return;
    }

    if (std::strcmp(sub, "tones") == 0) {
        if (!has_stats_) {
            write_str("DMT Tone Qualification Test: FAIL (no telemetry received yet)\r\n");
            return;
        }
        if (raw_stats_.phy_mode == PhyMode::Digital) {
            write_str("DMT Tone Qualification Test: N/A (active PHY is Digital PIO; DMT tones not in use)\r\n");
            return;
        }
        if (raw_stats_.phy_mode == PhyMode::Css) {
            write_str("DMT Tone Qualification Test: N/A (active PHY is CSS-SF4; DMT tones not in use)\r\n");
            return;
        }
        const ModemConfig& eff = has_stats_ ? phy_.live_cfg : dsl_cfg_;
        size_t allowed = 0, loaded = 0, zero_bit = 0;
        float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
        size_t min_tone = 0, max_tone = 0;
        uint32_t total_bits = 0;

        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
            if (((eff.tone_mask >> k) & 1u) == 0u) continue;
            ++allowed;
            float db = static_cast<float>(s.snr_per_tone[k]) * 0.25f;
            uint8_t bits = raw_stats_.bits_per_tone[k];
            sum_snr += db;
            if (db < min_snr) { min_snr = db; min_tone = k; }
            if (db > max_snr) { max_snr = db; max_tone = k; }
            if (bits > 0) {
                ++loaded;
                total_bits += bits;
            } else {
                ++zero_bit;
            }
        }

        float avg_snr = allowed > 0 ? (sum_snr / static_cast<float>(allowed)) : 0.0f;
        char min_s[16], avg_s[16], max_s[16], rate_s[16];
        fmt1(min_s, sizeof(min_s), allowed > 0 ? min_snr : 0.0f);
        fmt1(avg_s, sizeof(avg_s), avg_snr);
        fmt1(max_s, sizeof(max_s), allowed > 0 ? max_snr : 0.0f);
        fmt1(rate_s, sizeof(rate_s), static_cast<float>(dmt_raw_bitrate(raw_stats_.bits_per_tone)) / 1000.0f);

        const char* verdict = (!linked || loaded < 8) ? "FAIL"
                            : (zero_bit > 4 || min_snr < 8.0f) ? "WARN" : "PASS";
        write_fmt("DMT Tone Qualification Test (margin target %u dB, cap %s):\r\n"
                  "  Allowed / Loaded : %u / %u data tones (%u unloaded)\r\n"
                  "  SNR min/avg/max  : %s dB (T%u) / %s dB / %s dB (T%u)\r\n"
                  "  Bits per symbol  : %lu bits (%s kbps nominal raw)\r\n"
                  "Result: %s\r\n",
                  static_cast<unsigned>(eff.snr_margin_db),
                  modulation_name(eff.max_mod_bits),
                  static_cast<unsigned>(allowed), static_cast<unsigned>(loaded), static_cast<unsigned>(zero_bit),
                  min_s, static_cast<unsigned>(min_tone), avg_s, max_s, static_cast<unsigned>(max_tone),
                  static_cast<unsigned long>(total_bits), rate_s, verdict);
        add_log(now_us, "Tone test: %s (%u/%u loaded)", verdict,
                static_cast<unsigned>(loaded), static_cast<unsigned>(allowed));
        return;
    }
}

void SerialConsole::cli_execute_dial(const char* const* /*toks*/, size_t ntoks, uint64_t now_us) {
    if (ntoks > 0) {
        write_str("% Usage: dial (takes no arguments; phones the Master over dsl 0).\r\n");
        return;
    }
    if (dsl_cfg_.role != NodeRole::Slave) {
        write_str("% 'dial' is only available on the Slave to phone the Master.\r\n");
        return;
    }
    uint16_t seq = 0;
    if (!action_send_text("/dial", now_us, &seq)) {
        write_str("% Cannot dial Master (link must be in Showtime and bandwidth test idle).\r\n");
        return;
    }
    dial_active_ = true;
    dial_acked_ = false;
    dial_seq_ = seq;
    dial_start_us_ = now_us;
    dial_ack_us_ = 0;
    dial_dots_printed_ = 0;
    write_str("Type escape sequence to abort.\r\n"
              "Dialing Master over dsl 0 (OTE 425 Hz ring):\r\n");
}

void SerialConsole::cli_execute_monitor(const char* const* toks, size_t ntoks, uint64_t now_us) {
    MonitorView view = MonitorView::Interface;
    if (ntoks >= 1) {
        int m = match_cmd(toks[0], kMonitorSubCmds, sizeof(kMonitorSubCmds) / sizeof(kMonitorSubCmds[0]));
        if (m == -2) {
            write_fmt("%% Ambiguous command: \"%s\"\r\n", toks[0]);
            return;
        }
        if (m < 0) {
            write_fmt("%% Invalid input detected at '%s'. Use 'monitor ?'.\r\n", toks[0]);
            return;
        }
        const char* sub = kMonitorSubCmds[m].name;
        if (std::strcmp(sub, "interface") == 0) view = MonitorView::Interface;
        else if (std::strcmp(sub, "tones") == 0) view = MonitorView::Tones;
        else if (std::strcmp(sub, "scope") == 0) view = MonitorView::Scope;
        else if (std::strcmp(sub, "spectrum") == 0) view = MonitorView::Spectrum;
        else if (std::strcmp(sub, "counters") == 0) view = MonitorView::Counters;
    }
    cli_enter_monitor(view, now_us);
}

void SerialConsole::cli_enter_monitor(MonitorView view, uint64_t now_us) {
    monitor_view_ = view;
    write_str("\x1b[?25l\x1b[2J\x1b[H");
    cli_render_monitor(now_us);
}

void SerialConsole::cli_exit_monitor(bool print_prompt) {
    if (monitor_view_ == MonitorView::None) return;
    monitor_view_ = MonitorView::None;
    write_str("\x1b[?25h\r\n");
    if (print_prompt && session_active_) {
        cli_print_prompt();
    }
}

void SerialConsole::cli_handle_monitor_key(int key, uint64_t now_us) {
    switch (key) {
        case 'q':
        case 'Q':
        case 0x03: // Ctrl-C
        case kKeyEsc:
            cli_exit_monitor(true);
            return;
        case '1':
            monitor_view_ = MonitorView::Interface;
            write_str("\x1b[2J");
            cli_render_monitor(now_us);
            return;
        case '2':
            monitor_view_ = MonitorView::Tones;
            write_str("\x1b[2J");
            cli_render_monitor(now_us);
            return;
        case '3':
            monitor_view_ = MonitorView::Scope;
            write_str("\x1b[2J");
            cli_render_monitor(now_us);
            return;
        case '4':
            monitor_view_ = MonitorView::Spectrum;
            write_str("\x1b[2J");
            cli_render_monitor(now_us);
            return;
        case '5':
            monitor_view_ = MonitorView::Counters;
            write_str("\x1b[2J");
            cli_render_monitor(now_us);
            return;
        case 'r':
        case 'R':
            action_retrain(now_us);
            cli_render_monitor(now_us);
            return;
        case 'c':
        case 'C':
            clear_counters();
            add_log(now_us, "Counters cleared");
            cli_render_monitor(now_us);
            return;
        default:
            return;
    }
}

void SerialConsole::cli_render_monitor(uint64_t now_us) {
    const char* view_name = "interface";
    switch (monitor_view_) {
        case MonitorView::Interface: view_name = "interface"; break;
        case MonitorView::Tones:     view_name = "tones"; break;
        case MonitorView::Scope:     view_name = "scope"; break;
        case MonitorView::Spectrum:  view_name = "spectrum"; break;
        case MonitorView::Counters:  view_name = "counters"; break;
        default: return;
    }

    char up[16];
    format_uptime(static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL), up, sizeof(up));
    write_fmt("\x1b[H\x1b[1mSPLDSL Live Monitor [%s] — %s (%s)  Uptime %s\x1b[0m\x1b[K\r\n"
              "------------------------------------------------------------------------\x1b[K\r\n",
              view_name, hostname_, role_name(dsl_cfg_.role), up);

    const char* show_args[2] = {};
    size_t n_args = 1;
    switch (monitor_view_) {
        case MonitorView::Interface: show_args[0] = "interfaces"; break;
        case MonitorView::Tones:     show_args[0] = "dsl"; show_args[1] = "tones"; n_args = 2; break;
        case MonitorView::Scope:     show_args[0] = "dsl"; show_args[1] = "scope"; n_args = 2; break;
        case MonitorView::Spectrum:  show_args[0] = "dsl"; show_args[1] = "spectrum"; n_args = 2; break;
        case MonitorView::Counters:  show_args[0] = "interfaces"; show_args[1] = "counters"; n_args = 2; break;
        default: break;
    }
    cli_execute_show(show_args, n_args, now_us);

    write_str("\x1b[K\r\n------------------------------------------------------------------------\x1b[K\r\n"
              "[1:int 2:tones 3:scope 4:spec 5:cnt | r:retrain c:clear | q/Ctrl-C:quit]\x1b[K\x1b[J");
}

} // namespace spldsl

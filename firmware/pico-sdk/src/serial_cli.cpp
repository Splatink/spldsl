#include "serial_console.hpp"
#include "spldsl/version.hpp"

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

constexpr CmdHelp kUserCmds[] = {
    {"logout", "Exit from the EXEC"},
    {"enable", "Turn on privileged commands"},
    {"exit", "Exit from the EXEC"},
    {"help", "Description of the interactive help system"},
    {"show", "Show running system information"},
    {"terminal", "Set terminal line parameters"},
};

constexpr CmdHelp kExecCmds[] = {
    {"logout", "Exit from the EXEC"},
    {"disable", "Turn off privileged commands"},
    {"clear",     "Reset counters, logs, messages, or retrain dsl 0"},
    {"configure", "Enter global configuration mode (configure terminal)"},
    {"copy",      "Copy running-config to startup-config"},
    {"dial",      "Ring the Master buzzer over DSL0 (Slave only)"},
    {"erase",     "Erase saved startup-config from flash"},
    {"exit",      "Close the current console session"},
    {"help",      "Description of the interactive help system"},
    {"monitor",   "Live real-time ANSI monitor (interface|tones|scope|spectrum|counters)"},
    {"reload",    "Halt and perform a cold restart"},
    {"send",      "Send an ARQ text message over dsl 0"},
    {"show",      "Show running system and DSL interface information"},
    {"terminal",  "Set terminal line parameters"},
    {"test",      "Run wire diagnostic tests"},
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
    {"interface", "Select another interface"},
    {"hostname", "Set system network name"},
    {"service", "Modify use of network based services"},
    {"ip", "Global IP configuration"},
    {"default",  "Restore all dsl 0 line settings to defaults"},
    {"do",       "Run an EXEC command from interface configuration mode"},
    {"dsl",      "Configure SPLDSL line parameters (role, margin, mod, sra, tones...)"},
    {"end",      "Exit configuration mode to EXEC"},
    {"exit",     "Exit interface configuration mode"},
    {"no",       "Negate a setting (no shutdown, no dsl sra, no dsl tone <k>)"},
    {"shutdown", "Administratively shut down interface dsl 0 (High-Z)"},
};

constexpr CmdHelp kConfigIfNoCmds[] = {
    {"hostname", "Restore default system network name"},
    {"service", "Disable a network service"},
    {"ip", "Global IP configuration"},
    {"dsl",      "Negate a DSL parameter (no dsl sra | no dsl tone <2-29>)"},
    {"shutdown", "Administratively bring up interface dsl 0"},
};

constexpr CmdHelp kConfigIfEthCmds[] = {
    {"interface", "Select another interface"},
    {"hostname", "Set system network name"},
    {"service", "Modify use of network based services"},
    {"default",  "Restore Ethernet0 settings to defaults"},
    {"do",       "Run an EXEC command from interface configuration mode"},
    {"end",      "Exit configuration mode to EXEC"},
    {"exit",     "Exit interface configuration mode"},
    {"ip",       "Interface Internet Protocol config commands (ip address)"},
    {"no",       "Negate a command or set its defaults (no ip address, no shutdown)"},
    {"shutdown", "Shutdown the selected interface"},
};

constexpr CmdHelp kConfigIfEthNoCmds[] = {
    {"hostname", "Restore default system network name"},
    {"service", "Disable a network service"},
    {"ip",       "Negate an IP setting (no ip address)"},
    {"shutdown", "Administratively bring up interface Ethernet0"},
};

constexpr CmdHelp kIpSubCmds[] = {
    {"default-gateway", "DHCP default gateway (global configuration)"},
    {"address", "Set the USB host IP address on Ethernet0 (<ip> <mask> or <ip>/<prefix>)"},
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
    {"history", "Display the session command history"},
    {"terminal", "Display terminal settings"},
    {"bandwidth",      "Show Pico-to-Pico wire bandwidth test status"},
    {"dsl",            "Show DMT physical layer (tones|scope|spectrum)"},
    {"interfaces",     "Show interface status, brief summary, or counters"},
    {"ip",             "Show IP information (interface brief | dhcp binding)"},
    {"logging",        "Show session syslog buffer (brief|csv)"},
    {"messages",       "Show ARQ text message history (brief)"},
    {"running-config", "Show current operating configuration (brief)"},
    {"startup-config", "Show saved flash configuration (brief)"},
    {"privilege",      "Show current privilege level"},
    {"version",        "Show firmware and SPLDSL PHY information (brief)"},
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
    {"dsl",       "Test the copper peer over DSL0"},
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
    {"length", "Set number of lines on a screen"},
    {"monitor", "Enable console async notifications"},
    {"no",      "Disable console async notifications (terminal no monitor)"},
};

constexpr CmdHelp kConfigureSubCmds[] = {
    {"terminal", "Configure from the terminal"},
};

constexpr CmdHelp kInterfaceSubCmds[] = {
    {"dsl",      "Select interface DSL0 (copper wireline modem)"},
    {"ethernet", "Select interface Ethernet0 (USB CDC-NCM adapter)"},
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
        case CliMode::User:        write_fmt("%s>", hostname_); break;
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
    if (dialog_ != Dialog::None || output_pos_ < output_len_) return;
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
    if (b == 0x1B && (dialog_ != Dialog::None || output_pos_ < output_len_)) {
        handle_cli_key(b, now_us);
        return;
    }
    int key = decode_escape_byte(b);
    if (key < 0) return;
    handle_cli_key(key, now_us);
}

void SerialConsole::handle_cli_key(int key, uint64_t now_us) {
    if (monitor_view_ != MonitorView::None) {
        cli_handle_monitor_key(key, now_us);
        return;
    }

    if (output_pos_ < output_len_) {
        const bool quit = key == 'q' || key == 'Q' || key == 3 || key == 0x1B;
        if (!quit && key != ' ' && key != '\r' && key != '\n') return;
        write_str("\r\x1b[K");
        if (quit) output_pos_ = output_len_;
        else cli_page(key == ' ' && terminal_length_ > 1 ? terminal_length_ - 1 : 1);
        if (output_pos_ == output_len_) cli_print_prompt();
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

    if (dialog_ == Dialog::None && key == '?') {
        // Once the message starts, preserve literal question marks in the payload.
        const bool in_send = cli_mode_ == CliMode::Exec && cli_cursor_ > 5 && iprefix("send ", cli_line_);
        if (!in_send) {
            cli_handle_question(now_us);
            return;
        }
    }

    if (dialog_ == Dialog::None && key == '\t') {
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

        if (overflow_) {
            overflow_ = false;
            dialog_ = Dialog::None;
            write_str("% Input line too long. Command discarded.\r\n");
        } else if (dialog_ != Dialog::None) {
            cli_answer(s, now_us);
        } else if (slen > 0) {
            cli_push_history(s);
            cli_execute_line(s, now_us, s - line_copy);
        }
        if (dialog_ == Dialog::None && output_pos_ == output_len_ && session_active_ && monitor_view_ == MonitorView::None && !ping_active_ && !dial_active_) {
            cli_print_prompt();
        }
        return;
    }

    if (key == 3 || key == 0x1A || key == 0x1B || key == 0x15) overflow_ = false;
    if (dialog_ != Dialog::None) {
        if (key == 3 || key == 0x1A || key == 0x1B) {
            dialog_ = Dialog::None;
            cli_cursor_ = cli_len_ = 0;
            cli_line_[0] = 0;
            write_str("^C\r\n");
            cli_print_prompt();
        } else if (key == 8 || key == 127) {
            if (cli_len_) {
                cli_line_[--cli_len_] = 0;
                cli_cursor_ = cli_len_;
                write_str("\b \b");
            }
        } else if (key >= 32 && key <= 126) {
            if (cli_len_ == kMaxCliLine) overflow_ = true;
            else {
                cli_line_[cli_len_++] = static_cast<char>(key);
                cli_line_[cli_len_] = 0;
                cli_cursor_ = cli_len_;
                write_fmt("%c", key);
            }
        }
        return;
    }
    if (key == 0x03) { // Ctrl-C
        if (cli_mode_ != CliMode::User) cli_mode_ = CliMode::Exec;
        write_str("^C\r\n");
        if (cli_mode_ != CliMode::User && retrain_test_active_) {
            retrain_test_active_ = false;
            write_str("Retrain test aborted.\r\n");
        }
        if (cli_mode_ != CliMode::User && st_running_) {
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
        if (cli_mode_ != CliMode::Exec && cli_mode_ != CliMode::User) {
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

    if (key == 0x0b) { // Ctrl-K
        cli_len_ = cli_cursor_;
        cli_line_[cli_len_] = 0;
        cli_redraw_line();
        return;
    }
    if (key == 0x12) { // Ctrl-R
        cli_redraw_line();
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

    if (key == kKeyLeft || key == 2) {
        if (cli_cursor_ > 0) {
            --cli_cursor_;
            write_str("\x1b[D");
        }
        return;
    }

    if (key == kKeyRight || key == 6) {
        if (cli_cursor_ < cli_len_) {
            ++cli_cursor_;
            write_str("\x1b[C");
        }
        return;
    }

    if (key == kKeyUp || key == 16) {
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

    if (key == kKeyDown || key == 14) {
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

    if (key == kKeyDelete || key == 4) {
        if (cli_cursor_ < cli_len_) {
            std::memmove(cli_line_ + cli_cursor_, cli_line_ + cli_cursor_ + 1, cli_len_ - cli_cursor_);
            --cli_len_;
            cli_redraw_line();
        }
        return;
    }

    if (key >= 0x20 && key <= 0x7E) {
        if (cli_len_ == kMaxCliLine) { overflow_ = true; return; }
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

using Mode = SerialConsole::CliMode;
constexpr CmdHelp kUserShow[] = {
    {"history", "Display the session command history"},
    {"terminal", "Display terminal settings"},
    {"interfaces", "Interface status and configuration"},
    {"ip", "IP information"},
    {"dsl", "DSL physical layer"},
    {"bandwidth", "Show wire test status"},
    {"privilege", "Show current privilege level"},
    {"version", "System hardware and software status"},
};
constexpr CmdHelp kDo[] = {
    {"show", "Show running system information"},
    {"write", "Save running configuration"},
    {"copy", "Save running configuration to flash"},
    {"clear", "Reset counters, logs, messages, or retrain DSL0"},
    {"test", "Run wire diagnostics"},
    {"terminal", "Set terminal line parameters"},
};
constexpr CmdHelp kRunning[] = {
    {"brief", "Suppress default settings"},
    {"interface", "Show interface configuration"},
};
constexpr CmdHelp kLength[] = {{"<0-255>", "Number of lines, 0 disables paging"}};
constexpr CmdHelp kMonitor[] = {{"monitor", "Disable terminal notifications"}};
constexpr CmdHelp kProbe[] = {{"ping", "Send ARQ probes to the DSL peer"}};
constexpr CmdHelp kCount[] = {{"<1-20>", "Repeat count (default 5)"}};
constexpr CmdHelp kHost[] = {{"WORD", "This system's network name (1-24 characters)"}};
constexpr CmdHelp kAddress[] = {{"A.B.C.D", "IPv4 address"}};
constexpr CmdHelp kMask[] = {{"A.B.C.D", "IP subnet mask"}};
constexpr CmdHelp kNumber[] = {{"0", "Interface number"}};
constexpr CmdHelp kRole[] = {{"master", "Master node"}, {"slave", "Slave node"}};
constexpr CmdHelp kMod[] = {{"bpsk", "1 bit"}, {"qpsk", "2 bits"}, {"16qam", "4 bits"}, {"64qam", "6 bits"}};
constexpr CmdHelp kTone[] = {{"<2-29>", "DMT data tone"}};
constexpr CmdHelp kEnableTone[] = {{"all", "Enable all data tones"}, {"<2-29>", "DMT data tone"}};
constexpr CmdHelp kMargin[] = {{"<0-12>", "Target margin in dB"}};
constexpr CmdHelp kTimeout[] = {{"<50-500>", "TDD timeout in milliseconds"}};
constexpr CmdHelp kInterval[] = {{"<100-2000>", "Statistics interval in milliseconds"}};
constexpr CmdHelp kScope[] = {{"16", "16 samples"}, {"32", "32 samples"}, {"64", "64 samples"}};
constexpr CmdHelp kMessage[] = {{"LINE", "Peer text (1-64 bytes)"}};
constexpr CmdHelp kFilters[] = {{"begin", "Begin with the first matching line"},
    {"exclude", "Exclude matching lines"}, {"include", "Include matching lines"}};
constexpr CmdHelp kPattern[] = {{"LINE", "Case-sensitive text, optional ^ and $ anchors"}};

struct Choices {
    const CmdHelp* items = nullptr;
    size_t count = 0;
    bool complete = true;
    bool pipe = false;
    bool interfaces = false;

    Choices() = default;
    template<size_t N>
    Choices(const CmdHelp (&list)[N], bool done = false)
        : items(list), count(N), complete(done) {}
};

bool numeric(const char* s, int low, int high) {
    if (!*s) return false;
    int value = 0;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        value = value * 10 + (*s - '0');
        if (value > high) return false;
    }
    return value >= low;
}

bool argument(const char* name) {
    return *name == '<' || std::strcmp(name, "WORD") == 0 ||
           std::strcmp(name, "A.B.C.D") == 0 || std::strcmp(name, "LINE") == 0;
}

bool parse_cidr(const char* word, uint32_t& ip, uint32_t& mask) {
    const char* slash = std::strchr(word, '/');
    if (!slash) return false;
    char address[16] = {};
    const size_t len = slash - word;
    if (len >= sizeof(address)) return false;
    std::memcpy(address, word, len);
    return parse_ipv4(address, ip) && numeric(slash+1, 1, 30) && parse_cidr_prefix(slash+1, mask);
}

bool valid_argument(const CmdHelp* list, const char* word) {
    if (list == kHost) {
        const size_t n = std::strlen(word);
        if (!n || n > 24 || !std::isalpha(static_cast<unsigned char>(*word)) || word[n-1] == '-') return false;
        for (; *word; ++word)
            if (!std::isalnum(static_cast<unsigned char>(*word)) && *word != '-') return false;
        return true;
    }
    if (list == kAddress || list == kMask) {
        uint32_t ip;
        return parse_ipv4(word, ip);
    }
    if (list == kLength) return numeric(word, 0, 255);
    if (list == kCount) return numeric(word, 1, 20);
    if (list == kMargin) return numeric(word, 0, 12);
    if (list == kTimeout) return numeric(word, 50, 500);
    if (list == kInterval) return numeric(word, 100, 2000);
    if (list == kTone || list == kEnableTone) return numeric(word, 2, 29);
    return false;
}

// Return legal continuations for a prefix of already resolved words. Execution,
// contextual help and Tab all walk this grammar before invoking a handler.
Choices show_choices(const char* const* t, size_t n, bool user) {
    if (!n) return user ? Choices(kUserShow) : Choices(kShowSubCmds);
    const char* cmd = t[0];
    if (iequals(cmd, "running-config")) {
        if (n == 1) return {kRunning, true};
        if (n == 2 && iequals(t[1], "interface")) {
            Choices c(kInterfaceSubCmds);
            c.interfaces = true;
            return c;
        }
        if (n == 3 && (iequals(t[2], "dsl") || iequals(t[2], "ethernet"))) return kNumber;
    } else if (iequals(cmd, "interfaces")) {
        if (n == 1) {
            Choices c(kShowIfSubCmds, true);
            c.interfaces = true;
            return c;
        }
        if (n == 2 && (iequals(t[1], "dsl") || iequals(t[1], "ethernet"))) return kNumber;
        if ((n == 2 && (iequals(t[1], "DSL0") || iequals(t[1], "Ethernet0"))) ||
            (n == 3 && iequals(t[2], "0"))) return {kShowIfDslOptCmds, true};
    } else if (iequals(cmd, "ip")) {
        if (n == 1) return kShowIpSubCmds;
        if (n == 2) return iequals(t[1], "dhcp") ? Choices(kShowIpDhcpSubCmds) : Choices(kShowIpIfSubCmds);
    } else if (iequals(cmd, "dsl")) {
        if (n == 1) return kShowDslSubCmds;
        if (n == 2) return iequals(t[1], "scope") ? Choices(kScope, true) : Choices(kBriefOptCmds, true);
    } else if (n == 1) {
        if (iequals(cmd, "logging")) return {kShowLogSubCmds, true};
        if (iequals(cmd, "version") || iequals(cmd, "messages") || iequals(cmd, "startup-config"))
            return {kBriefOptCmds, true};
    }
    return {};
}

Choices exec_choices(const char* const* t, size_t n, Mode mode) {
    if (!n) {
        if (mode == Mode::User) return kUserCmds;
        if (mode == Mode::Exec) return kExecCmds;
        return kDo;
    }
    const char* cmd = t[0];
    if (iequals(cmd, "show")) {
        if (iequals(t[n-1], "|")) return kFilters;
        if (n >= 2 && iequals(t[n-2], "|")) return kPattern;
        Choices c = show_choices(t + 1, n - 1, mode == Mode::User);
        c.pipe = c.complete;
        return c;
    }
    if (n == 1) {
        if (iequals(cmd, "terminal")) return kTerminalSubCmds;
        if (iequals(cmd, "copy")) return kCopySubCmds;
        if (iequals(cmd, "erase")) return kEraseSubCmds;
        if (iequals(cmd, "clear")) return kClearSubCmds;
        if (iequals(cmd, "configure")) return {kConfigureSubCmds, true};
        if (iequals(cmd, "monitor")) return {kMonitorSubCmds, true};
        if (iequals(cmd, "write")) return {kWriteSubCmds, true};
        if (iequals(cmd, "test")) return kTestSubCmds;
        if (iequals(cmd, "send")) return kMessage;
    }
    if (n == 2) {
        if (iequals(cmd, "copy")) return kCopyDstCmds;
        if (iequals(cmd, "terminal") && iequals(t[1], "length")) return kLength;
        if (iequals(cmd, "terminal") && iequals(t[1], "no")) return kMonitor;
        if (iequals(cmd, "test") && iequals(t[1], "bandwidth")) return {kTestBwSubCmds, true};
        if (iequals(cmd, "test") && iequals(t[1], "dsl")) return kProbe;
    }
    if (n == 3 && iequals(cmd, "test") && iequals(t[1], "dsl")) return {kCount, true};
    return {};
}

Choices choices(Mode mode, const char* const* t, size_t n) {
    if (mode == Mode::Exec || mode == Mode::User) return exec_choices(t, n, mode);
    if (!n) {
        if (mode == Mode::ConfigIf) return kConfigIfCmds;
        if (mode == Mode::ConfigIfEth) return kConfigIfEthCmds;
        return kConfigCmds;
    }
    if (iequals(t[0], "do")) return exec_choices(t + 1, n - 1, mode);
    if (iequals(t[0], "interface")) {
        if (n == 1) {
            Choices c(kInterfaceSubCmds);
            c.interfaces = true;
            return c;
        }
        if (n == 2 && (iequals(t[1], "dsl") || iequals(t[1], "ethernet"))) return kNumber;
        return {};
    }
    if (n == 1 && iequals(t[0], "hostname")) return kHost;
    const bool neg = iequals(t[0], "no");
    if (neg) {
        if (n == 1) {
            if (mode == Mode::ConfigIf) return kConfigIfNoCmds;
            if (mode == Mode::ConfigIfEth) return kConfigIfEthNoCmds;
            return kConfigNoCmds;
        }
        ++t;
        --n;
    }
    if (n == 1 && iequals(t[0], "service")) return kGlobalServiceSubCmds;
    if (iequals(t[0], "ip")) {
        if (n == 1) return mode == Mode::ConfigIfEth ? Choices(kIpSubCmds) : Choices(kGlobalIpSubCmds);
        if (!neg && n == 2) return kAddress;
        if (!neg && n == 3 && iequals(t[1], "address") && !std::strchr(t[2], '/')) return kMask;
    }
    if (iequals(t[0], "dsl")) {
        if (n == 1) return neg ? Choices(kConfigIfNoDslCmds) : Choices(kDslSubCmds);
        if (n == 2) {
            if (iequals(t[1], "role")) return kRole;
            if (iequals(t[1], "phy")) return kPhyOptCmds;
            if (iequals(t[1], "max-modulation")) return kMod;
            if (iequals(t[1], "tone")) return neg ? Choices(kTone) : Choices(kEnableTone);
            if (iequals(t[1], "target-snr-margin")) return kMargin;
            if (iequals(t[1], "stats-interval")) return kInterval;
            if (iequals(t[1], "tdd-timeout")) return kTimeout;
        }
        if (n < 4 && iequals(t[1], "tone-range")) return kTone;
    }
    return {};
}

struct Parsed {
    const char* words[12] = {};
    size_t size = 0;
    Choices next;
    const char* partial = "";
    size_t offset = 0;
    bool ambiguous = false;

    bool parse(Mode mode, char* buf, bool help) {
        char* p = buf;
        for (;;) {
            next = choices(mode, words, size);
            while (*p == ' ' || *p == '\t') ++p;
            offset = p - buf;
            if (!*p) return true;
            if (size == sizeof(words) / sizeof(words[0])) return false;
            char* word = p;
            if (next.items == kMessage || next.items == kPattern) {
                if (next.items == kMessage && std::strlen(p) > kMaxTextPayload) return false;
                words[size++] = p;
                next = {};
                return true;
            }
            while (*p && *p != ' ' && *p != '\t') ++p;
            if (help && !*p) {
                partial = word;
                return true;
            }
            if (*p) *p++ = 0;
            if (next.pipe && iequals(word, "|")) {
                words[size++] = word;
                continue;
            }
            if (next.interfaces) {
                size_t used = 0;
                const char* token = word;
                int kind = parse_iface_name(&token, 1, used);
                if (kind) {
                    const bool full = word[std::strlen(word)-1] == '0';
                    words[size++] = full ? (kind == 1 ? "DSL0" : "Ethernet0") : (kind == 1 ? "dsl" : "ethernet");
                    continue;
                }
            }
            if (next.items == kAddress && size >= 2 && iequals(words[size-1], "address") && std::strchr(word, '/')) {
                uint32_t ip, mask;
                if (!parse_cidr(word, ip, mask)) return false;
                words[size++] = word;
                continue;
            }
            int match = -1;
            for (size_t i = 0; i < next.count; ++i) {
                const char* name = next.items[i].name;
                const bool arg = argument(name);
                if (arg ? !valid_argument(next.items, word) : !iprefix(word, name)) continue;
                if (next.items == kScope && !iequals(word, name)) continue;
                if (!arg && iequals(word, name)) { match = i; break; }
                if (match >= 0) { ambiguous = true; return false; }
                match = i;
            }
            if (match < 0) return false;
            const char* name = next.items[match].name;
            words[size++] = argument(name) ? word : name;
        }
    }
};
} // namespace

void SerialConsole::cli_handle_question(uint64_t) {
    write_str("?\r\n");
    char copy[kMaxCliLine + 1];
    std::memcpy(copy, cli_line_, cli_cursor_);
    copy[cli_cursor_] = 0;
    Parsed p;
    bool any = false;
    if (p.parse(cli_mode_, copy, true)) {
        for (size_t i = 0; i < p.next.count; ++i) {
            const auto& item = p.next.items[i];
            if (!iprefix(p.partial, item.name)) continue;
            if (*p.partial) write_fmt("  %s", item.name);
            else write_fmt("  %-18s %s\r\n", item.name, item.desc);
            any = true;
        }
        if (*p.partial && any) write_str("\r\n");
        if (p.next.pipe && iprefix(p.partial, "|")) {
            write_str("  |                   Output modifiers\r\n");
            any = true;
        }
        if (p.next.complete && !*p.partial) {
            write_str("  <cr>\r\n");
            any = true;
        }
    }
    if (!any) write_str("% Unrecognized command\r\n");
    cli_redraw_line();
}

void SerialConsole::cli_handle_tab() {
    char copy[kMaxCliLine + 1];
    std::memcpy(copy, cli_line_, cli_cursor_);
    copy[cli_cursor_] = 0;
    Parsed p;
    if (!p.parse(cli_mode_, copy, true) || !*p.partial) return;
    const char* match = nullptr;
    for (size_t i = 0; i < p.next.count; ++i) {
        const char* name = p.next.items[i].name;
        if (argument(name) || !iprefix(p.partial, name)) continue;
        if (match) { write_str("\a"); return; }
        match = name;
    }
    if (!match) { write_str("\a"); return; }
    const char* rest = match + std::strlen(p.partial);
    const size_t extra = std::strlen(rest) + 1;
    if (cli_len_ + extra > kMaxCliLine) return;
    std::memmove(cli_line_ + cli_cursor_ + extra, cli_line_ + cli_cursor_, cli_len_ - cli_cursor_ + 1);
    std::memcpy(cli_line_ + cli_cursor_, rest, extra - 1);
    cli_cursor_ += extra;
    cli_line_[cli_cursor_-1] = ' ';
    cli_len_ += extra;
    cli_redraw_line();
}

void SerialConsole::cli_execute_line(const char* line, uint64_t now_us, size_t indent) {
    if (line[0] == '!') return;
    char copy[kMaxCliLine + 1];
    std::snprintf(copy, sizeof(copy), "%s", line);
    Parsed parsed;
    if (!parsed.parse(cli_mode_, copy, false)) {
        if (parsed.ambiguous) write_fmt("%% Ambiguous command: \"%s\"\r\n", line);
        else {
            const size_t suffix = cli_mode_ == CliMode::Config ? 9 :
                (cli_mode_ == CliMode::Exec || cli_mode_ == CliMode::User ? 1 : 12);
            write_fmt("%*s^\r\n%% Invalid input detected at '^' marker.\r\n",
                      static_cast<int>(std::strlen(hostname_) + suffix + indent + parsed.offset), "");
        }
        return;
    }
    if (!parsed.next.complete) { write_str("% Incomplete command.\r\n"); return; }
    const char* const* t = parsed.words;
    size_t n = parsed.size;
    if (iequals(t[0], "do")) { ++t; --n; }
    else if (cli_mode_ != CliMode::Exec && cli_mode_ != CliMode::User) {
        const size_t i = iequals(t[0], "no") ? 1 : 0;
        if (iequals(t[i], "interface") || iequals(t[i], "hostname") || iequals(t[i], "service") ||
            (iequals(t[i], "ip") && iequals(t[i+1], "default-gateway"))) cli_mode_ = CliMode::Config;
        cli_execute_config(t, n, now_us, cli_mode_);
        return;
    }
    if (iequals(t[0], "show")) {
        const bool filter = n >= 5 && iequals(t[n-3], "|");
        collecting_ = true;
        truncated_ = false;
        output_pos_ = output_len_ = 0;
        cli_execute_show(t+1, n-1-(filter ? 3 : 0), now_us);
        collecting_ = false;
        if (filter) cli_filter(t[n-2], t[n-1]);
        cli_page(terminal_length_ > 1 ? terminal_length_ - 1 : terminal_length_);
        return;
    }
    cli_execute_exec(t, n, now_us);
}

void SerialConsole::clear_counters() {
    counter_base_tx_ = raw_stats_.tx_frames_total;
    counter_base_rx_ = raw_stats_.rx_frames_total;
    counter_base_crc_ = raw_stats_.crc_errors_total;
    counter_base_fec_ = raw_stats_.fec_corrected_total;
    counter_base_phy_ = phy_;
}

void SerialConsole::cli_filter(const char* operation, const char* pattern) {
    const bool begin = iequals(operation, "begin");
    const bool exclude = iequals(operation, "exclude");
    const bool anchor = *pattern == '^';
    if (anchor) ++pattern;
    size_t len = std::strlen(pattern);
    const bool end = len && pattern[len-1] == '$';
    if (end) --len;
    size_t kept = 0;
    for (size_t start = 0; start < output_len_;) {
        size_t stop = start;
        while (stop < output_len_ && output_[stop] != '\n') ++stop;
        const size_t limit = stop > start && output_[stop-1] == '\r' ? stop-1 : stop;
        if (stop < output_len_) ++stop;
        bool match = false;
        for (size_t i = start; i + len <= limit; ++i) {
            if ((!end || i + len == limit) && std::memcmp(output_ + i, pattern, len) == 0) {
                match = true;
                break;
            }
            if (anchor) break;
        }
        if (begin && match) {
            kept = output_len_ - start;
            std::memmove(output_, output_ + start, kept);
            break;
        }
        if (match != exclude) {
            std::memmove(output_ + kept, output_ + start, stop - start);
            kept += stop - start;
        }
        start = stop;
    }
    output_len_ = kept;
}

void SerialConsole::cli_page(size_t rows) {
    const size_t start = output_pos_;
    while (output_pos_ < output_len_) {
        if (output_[output_pos_++] == '\n' && rows && --rows == 0) break;
    }
    write_raw(reinterpret_cast<const uint8_t*>(output_ + start), output_pos_ - start);
    if (output_pos_ < output_len_) write_str(" --More-- ");
    else if (truncated_) write_str("\r\n% Output truncated.\r\n");
}

bool SerialConsole::cli_save(uint64_t now_us) {
    if (!store_ops_.save) {
        write_str("% Non-volatile flash storage is not available on this target.\r\n");
        return false;
    }
    write_str("Building configuration...\r\n");
    PersistedConfig snap = PersistedConfig::from_state(hostname_, dsl_cfg_, net_cfg_);
    if (!store_ops_.save(snap, store_ops_.user)) {
        write_str("% Error writing startup-config to flash.\r\n");
        return false;
    }
    saved_crc_ = snap.crc32;
    add_log(now_us, "Configuration saved to flash");
    write_str("[OK]\r\n");
    return true;
}

void SerialConsole::cli_answer(const char* line, uint64_t now_us) {
    const auto request = dialog_;
    dialog_ = Dialog::None;
    if (request == Dialog::Configure) {
        if (!iprefix(line, "terminal")) { write_str("% Invalid configuration source.\r\n"); return; }
        cli_mode_ = CliMode::Config;
        write_str("Enter configuration commands, one per line.  End with CNTL/Z.\r\n");
    } else if (request == Dialog::Copy) {
        if (*line && !iequals(line, "startup-config")) {
            write_str("% Only startup-config is available.\r\n");
            return;
        }
        cli_save(now_us);
    } else if (request == Dialog::Save) {
        if (*line && iprefix(line, "yes")) {
            if (!cli_save(now_us)) return;
        } else if (!*line || !iprefix(line, "no")) {
            dialog_ = Dialog::Save;
            write_str("Please answer 'yes' or 'no'. [yes/no]: ");
            return;
        }
        dialog_ = Dialog::Reload;
        write_str("Proceed with reload? [confirm]");
    } else if (*line && !iequals(line, "y") && !iequals(line, "yes")) {
        write_str("[cancelled]\r\n");
    } else if (request == Dialog::Reload) {
        write_str("Reloading...\r\n");
        reboot_fn_(reboot_user_);
    } else if (request == Dialog::Erase) {
        if (store_ops_.erase(store_ops_.user)) {
            add_log(now_us, "Startup-config erased");
            write_str("[OK]\r\n");
        } else write_str("% Erase failed.\r\n");
    } else if (request == Dialog::Logging) {
        log_count_ = log_head_ = 0;
    } else if (request == Dialog::Counters) {
        clear_counters();
        add_log(now_us, "Counters cleared");
    }
}

void SerialConsole::cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us) {
    const char* cmd = toks[0];
    if (iequals(cmd, "enable")) {
        cli_mode_ = CliMode::Exec;
        return;
    }
    if (iequals(cmd, "disable")) {
        cli_mode_ = CliMode::User;
        cli_hist_count_ = cli_hist_head_ = 0;
        return;
    }
    if (iequals(cmd, "exit") || iequals(cmd, "logout")) {
        end_session();
        return;
    }
    if (iequals(cmd, "help")) {
        write_str("Help may be requested at any point in a command by entering '?'.\r\n"
                  "Type 'sh?' for matching keywords, 'show ?' for the next argument.\r\n"
                  "Use Tab to complete a keyword and Up/Down to recall commands.\r\n");
        return;
    }
    if (iequals(cmd, "send")) {
        uint16_t seq = 0;
        if (action_send_text(toks[1], now_us, &seq)) {
            write_fmt("Queued ARQ message #%u (%u bytes).\r\n", static_cast<unsigned>(seq),
                      static_cast<unsigned>(std::strlen(toks[1])));
        } else write_str("% Cannot send message (link must be in Showtime and bandwidth test idle).\r\n");
        return;
    }
    if (iequals(cmd, "dial")) {
        cli_execute_dial(now_us);
        return;
    }
    if (iequals(cmd, "write")) {
        cli_save(now_us);
        return;
    }
    if (iequals(cmd, "erase")) {
        if (!store_ops_.erase) { write_str("% Flash storage unavailable.\r\n"); return; }
        dialog_ = Dialog::Erase;
        write_str("Erasing startup-config will remove the saved configuration! Continue? [confirm]");
        return;
    }
    if (iequals(cmd, "copy")) {
        dialog_ = Dialog::Copy;
        write_str("Destination filename [startup-config]? ");
        return;
    }
    if (iequals(cmd, "reload")) {
        if (!reboot_fn_) { write_str("% Hardware reboot is not available on this target.\r\n"); return; }
        if (saved_crc_ != PersistedConfig::from_state(hostname_, dsl_cfg_, net_cfg_).crc32) {
            dialog_ = Dialog::Save;
            write_str("System configuration has been modified. Save? [yes/no]: ");
        } else {
            dialog_ = Dialog::Reload;
            write_str("Proceed with reload? [confirm]");
        }
        return;
    }
    if (iequals(cmd, "configure")) {
        dialog_ = Dialog::Configure;
        if (ntoks == 1) write_str("Configuring from terminal [terminal]? ");
        else cli_answer("terminal", now_us);
        return;
    }
    if (iequals(cmd, "test") && iequals(toks[1], "dsl")) {
        if (!has_stats_ || raw_stats_.link_state != LinkState::Showtime || st_running_) {
            write_str("% Cannot run ping (link must be in Showtime and bandwidth test idle).\r\n");
            return;
        }
        cli_start_ping(ntoks == 4 ? std::atoi(toks[3]) : 5, now_us);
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
        const char* sub = toks[1];
        if (std::strcmp(sub, "counters") == 0) {
            dialog_ = Dialog::Counters;
            write_str("Clear counters on all interfaces [confirm]");
        } else if (std::strcmp(sub, "logging") == 0) {
            dialog_ = Dialog::Logging;
            write_str("Clear logging buffer [confirm]");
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
    if (iequals(cmd, "terminal")) {
        if (iequals(toks[1], "length")) terminal_length_ = std::atoi(toks[2]);
        else cli_term_monitor_ = iequals(toks[1], "monitor");
    }
}

void SerialConsole::cli_execute_config(const char* const* t, size_t n, uint64_t now_us, CliMode mode) {
    const bool neg = iequals(t[0], "no");
    if (neg) { ++t; --n; }
    const char* cmd = t[0];
    if (iequals(cmd, "end")) {
        cli_mode_ = CliMode::Exec;
        add_log(now_us, "Configured from console");
        return;
    }
    if (iequals(cmd, "exit")) {
        cli_mode_ = mode == CliMode::Config ? CliMode::Exec : CliMode::Config;
        return;
    }
    if (mode == CliMode::Config) {
        if (iequals(cmd, "hostname")) {
            std::snprintf(hostname_, sizeof(hostname_), "%s", neg ? default_node_name_ : t[1]);
            add_log(now_us, "Hostname changed to %s", hostname_);
        } else if (iequals(cmd, "interface")) {
            size_t consumed = 0;
            const int kind = parse_iface_name(t+1, n-1, consumed);
            cli_mode_ = kind == 1 ? CliMode::ConfigIf : CliMode::ConfigIfEth;
        } else if (iequals(cmd, "service")) {
            net_cfg_.dhcp_enabled = !neg;
            apply_net_config(now_us, neg ? "DHCP disabled" : "DHCP enabled");
        } else if (iequals(cmd, "ip")) {
            uint32_t gateway = 0;
            if (!neg && !parse_ipv4(t[2], gateway)) return;
            net_cfg_.gateway = gateway;
            apply_net_config(now_us, "Default gateway updated");
        }
        return;
    }
    if (mode == CliMode::ConfigIfEth) {
        if (iequals(cmd, "default")) {
            const auto def = NetConfig::default_for_role(dsl_cfg_.role);
            net_cfg_.ip_addr = def.ip_addr;
            net_cfg_.netmask = def.netmask;
            net_cfg_.admin_up = def.admin_up;
        } else if (iequals(cmd, "shutdown")) {
            net_cfg_.admin_up = neg;
        } else if (neg) {
            net_cfg_.ip_addr = 0;
        } else {
            uint32_t ip = 0, mask = 0;
            const bool valid = n == 3 ? parse_cidr(t[2], ip, mask)
                                      : parse_ipv4(t[2], ip) && parse_ipv4(t[3], mask) && is_valid_netmask(mask);
            if (!valid) {
                write_str("% Invalid IPv4 address or subnet mask.\r\n");
                return;
            }
            if ((ip & ~mask) == 0 || (ip & ~mask) == ~mask) {
                write_str("% Address must be a valid unicast host IP within the subnet.\r\n");
                return;
            }
            net_cfg_.ip_addr = ip;
            net_cfg_.netmask = mask;
        }
        apply_net_config(now_us, "Ethernet0 configuration updated");
        return;
    }

    const ModemConfig previous = dsl_cfg_;
    if (iequals(cmd, "shutdown")) {
        dsl_cfg_.admin_up = neg;
    } else if (iequals(cmd, "default")) {
        dsl_cfg_ = ModemConfig{};
        dsl_cfg_.role = previous.role;
    } else {
        const char* sub = t[1];
        if (iequals(sub, "role")) {
            dsl_cfg_.role = iequals(t[2], "master") ? NodeRole::Master : NodeRole::Slave;
        } else if (iequals(sub, "sra")) {
            dsl_cfg_.sra_enabled = !neg;
        } else if (iequals(sub, "tdd-timeout")) {
            dsl_cfg_.tdd_slot_us = std::atoi(t[2]) * 1000u;
        } else if (iequals(sub, "stats-interval")) {
            dsl_cfg_.stats_interval_us = std::atoi(t[2]) * 1000u;
        } else if (dsl_cfg_.role == NodeRole::Slave) {
            write_str("% Line profile is Master-authoritative; configure on Master.\r\n");
            return;
        } else if (iequals(sub, "target-snr-margin")) {
            dsl_cfg_.snr_margin_db = std::atoi(t[2]);
        } else if (iequals(sub, "max-modulation")) {
            dsl_cfg_.max_mod_bits = iequals(t[2], "bpsk") ? 1 : iequals(t[2], "qpsk") ? 2 :
                                    iequals(t[2], "16qam") ? 4 : 6;
        } else if (iequals(sub, "phy")) {
            dsl_cfg_.phy_mode = iequals(t[2], "css") ? PhyMode::Css :
                                iequals(t[2], "digital") ? PhyMode::Digital : PhyMode::Dmt;
        } else if (iequals(sub, "tone-range") || iequals(sub, "tone")) {
            uint32_t mask = dsl_cfg_.tone_mask;
            if (iequals(sub, "tone-range")) {
                mask = 0;
                const int hi = std::atoi(t[3]);
                for (int k = std::atoi(t[2]); k <= hi; ++k) mask |= 1u << k;
            } else if (iequals(t[2], "all")) {
                mask = kDefaultToneMask;
            } else {
                const int k = std::atoi(t[2]);
                if (k == kDmtPilotToneA || k == kDmtPilotToneB) {
                    write_str("% Pilot tones 8 and 24 cannot be changed.\r\n");
                    return;
                }
                if (neg) mask &= ~(1u << k);
                else mask |= 1u << k;
            }
            if (count_enabled_data_tones(mask) < 8) {
                write_str("% At least 8 data tones must remain enabled.\r\n");
                return;
            }
            dsl_cfg_.tone_mask = mask;
        }
    }
    if (!action_apply_config(now_us, "DSL0 configuration updated")) {
        dsl_cfg_ = previous;
        write_str("% Unable to queue DSL0 configuration. Change discarded.\r\n");
    }
}

void SerialConsole::cli_execute_show(const char* const* toks, size_t ntoks, uint64_t now_us) {
    const char* sub = toks[0];
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;

    if (iequals(sub, "history")) {
        for (size_t i = cli_hist_count_; i; --i) {
            write_fmt("  %s\r\n", cli_history_[(cli_hist_head_ + kMaxCliHistory - i) % kMaxCliHistory]);
        }
        return;
    }
    if (iequals(sub, "terminal")) {
        write_fmt("USB CDC-ACM console\r\nLength: %u lines, history size: %u lines\r\n"
                  "Terminal monitoring is %s\r\n", static_cast<unsigned>(terminal_length_),
                  static_cast<unsigned>(kMaxCliHistory), cli_term_monitor_ ? "enabled" : "disabled");
        return;
    }
    if (iequals(sub, "privilege")) {
        write_fmt("Current privilege level is %u\r\n", cli_mode_ == CliMode::User ? 1u : 15u);
        return;
    }
    if (std::strcmp(sub, "version") == 0) {
        char up[16];
        format_uptime(static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL), up, sizeof(up));
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
        if (brief) {
            write_fmt("SPLDSL " SPLDSL_BUILD_VERSION " | %s (%s) | up %s | %u/26 tones | %s\r\n",
                      hostname_, role_name(dsl_cfg_.role), up,
                      static_cast<unsigned>(raw_stats_.active_tones),
                      modulation_name(raw_stats_.max_mod_bits));
            return;
        }
        write_fmt("SPLDSL Firmware " SPLDSL_BUILD_VERSION " (TDD-DMT / CSS / Direct PIO Digital)\r\n"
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
        if (ntoks >= 3 && iequals(toks[1], "interface") && iequals(toks[2], "brief")) {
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
        if (ntoks >= 3 && iequals(toks[1], "dhcp") && iequals(toks[2], "binding")) {
            write_str("IP address          Client-ID/              Lease duration          Type\r\n"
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
        const bool brief = idx < ntoks && iequals(toks[idx], "brief");
        const bool counters = idx < ntoks && iequals(toks[idx], "counters");

        if (brief) {
            write_str("Interface  Role    Status      State     TX-Rate   RX-Rate   SNR     Atten   Mode\r\n");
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
                          "DSL0", role_name(dsl_cfg_.role), admin_s, proto_s,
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
                write_fmt("DSL0 MAC / PHY Counters:\r\n"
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
            write_fmt("DSL0 is %s, line protocol is %s (%s, %s, PHY: %s)\r\n",
                      !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down"),
                      dsl_cfg_.admin_up && linked ? "up" : "down",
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
                write_fmt("  USB host IPv4 address is %s/%u\r\n",
                          ip_s, static_cast<unsigned>(netmask_to_prefix_len(net_cfg_.netmask)));
            } else {
                write_str("  Host IPv4 address unassigned\r\n");
            }
            write_fmt("  MTU 1500 bytes, USB full-speed (12 Mbit/sec)\r\n"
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
        const char* dsub = toks[1];
        if (has_stats_ && (raw_stats_.phy_mode == PhyMode::Digital ||
                           (raw_stats_.phy_mode == PhyMode::Css && std::strcmp(dsub, "tones") == 0))) {
            write_fmt("%% %s unavailable on %s.\r\n", dsub, phy_mode_display_name(raw_stats_.phy_mode));
            return;
        }
        if (std::strcmp(dsub, "tones") == 0) {
            const uint32_t eff_mask = has_stats_ ? phy_.live_cfg.tone_mask : dsl_cfg_.tone_mask;
            bool brief = (ntoks >= 3 && iequals(toks[2], "brief"));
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
            bool brief = (ntoks >= 3 && iequals(toks[2], "brief"));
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
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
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
        bool csv = (ntoks >= 2 && iequals(toks[1], "csv"));
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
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
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
        write_str("Building configuration...\r\n\r\n");
        if (ntoks >= 3 && iequals(toks[1], "interface")) {
            size_t consumed = 0;
            const int kind = parse_iface_name(toks+2, ntoks-2, consumed);
            cli_print_interfaces(dsl_cfg_, net_cfg_, false, kind);
            write_str("end\r\n");
        } else cli_print_config_block(hostname_, dsl_cfg_, net_cfg_, brief);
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
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
        const char* host = saved.hostname[0] ? saved.hostname : default_node_name_;
        cli_print_config_block(host, saved.to_modem_config(), saved.to_net_config(), brief);
        return;
    }
}

void SerialConsole::cli_print_config_block(const char* host, const ModemConfig& cfg,
                                           const NetConfig& net_cfg, bool brief) {
    const NetConfig ndef = NetConfig::default_for_role(cfg.role);
    write_str("!\r\n");
    if (!brief || net_cfg.dhcp_enabled != ndef.dhcp_enabled) {
        write_fmt("%sservice dhcp\r\n!\r\n", net_cfg.dhcp_enabled ? "" : "no ");
    }
    if (!brief || std::strcmp(host, default_node_name_) != 0) {
        write_fmt("hostname %s\r\n!\r\n", host);
    }
    cli_print_interfaces(cfg, net_cfg, brief, 0);
    if (net_cfg.gateway != 0) {
        char gw_s[16];
        format_ipv4(net_cfg.gateway, gw_s, sizeof(gw_s));
        write_fmt("!\r\nip default-gateway %s\r\n", gw_s);
    }
    if (!brief && !net_cfg.gateway) write_str("!\r\nno ip default-gateway\r\n");
    write_str("!\r\nend\r\n");
}

void SerialConsole::cli_print_interfaces(const ModemConfig& cfg, const NetConfig& net_cfg,
                                         bool brief, int kind) {
    const ModemConfig def{};
    const NetConfig ndef = NetConfig::default_for_role(cfg.role);
    if (kind != 2) {
        write_str("interface DSL0\r\n");
        write_fmt(" dsl role %s\r\n", cfg.role == NodeRole::Slave ? "slave" : "master");
        if (cfg.role != NodeRole::Slave) {
            if (!brief) write_str(" dsl tone all\r\n");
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
    }
    const bool eth_non_default = (net_cfg.ip_addr != ndef.ip_addr) ||
                                 (net_cfg.netmask != ndef.netmask) ||
                                 (net_cfg.admin_up != ndef.admin_up);
    if (kind != 1 && (!brief || eth_non_default)) {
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
    const char* sub = toks[0];
    const bool linked = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
    const StatsSnapshot& s = smooth_stats_;

    if (std::strcmp(sub, "bandwidth") == 0) {
        const bool start = ntoks == 1 ? !st_running_ : iequals(toks[1], "start");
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

        char v[48];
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

void SerialConsole::cli_execute_dial(uint64_t now_us) {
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
        const char* sub = toks[0];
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

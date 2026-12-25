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

constexpr CmdHelp kUserExecCmds[] = {
    {"enable", "Turn on privileged commands"},
    {"exit",   "Exit CLI and return to binary SLIP mode"},
    {"help",   "Description of the interactive help system"},
    {"send",   "Send an ARQ text message over the copper line"},
    {"show",   "Show running system information"},
    {"slip",   "Return to binary SLIP mode (Web Serial)"},
    {"tui",    "Switch to the live graphical TUI monitor"},
};

constexpr CmdHelp kPrivExecCmds[] = {
    {"clear",     "Reset counters, logs, messages, or retrain line"},
    {"configure", "Enter configuration mode"},
    {"disable",   "Turn off privileged commands"},
    {"enable",    "Already in privileged EXEC mode"},
    {"exit",      "Exit privileged EXEC mode"},
    {"help",      "Description of the interactive help system"},
    {"no",        "Negate a command or set its defaults"},
    {"retrain",   "Force DMT channel sounding and bit-loading retrain"},
    {"send",      "Send an ARQ text message over the copper line"},
    {"show",      "Show running system information"},
    {"slip",      "Return to binary SLIP mode (Web Serial)"},
    {"speedtest", "Start or stop Pico-to-Pico wire bandwidth test"},
    {"terminal",  "Set terminal line parameters (monitor)"},
    {"test",      "Run wire diagnostic tests (bandwidth)"},
    {"tui",       "Switch to the live graphical TUI monitor"},
};

constexpr CmdHelp kConfigCmds[] = {
    {"do",        "Run an EXEC command from configuration mode"},
    {"dsl",       "Configure Mini-ADSL DMT parameters (role)"},
    {"end",       "Exit configuration mode to privileged EXEC"},
    {"exit",      "Exit configuration mode"},
    {"hostname",  "Set system network name"},
    {"interface", "Select an interface to configure (dsl 0)"},
    {"tui",       "Switch to the live graphical TUI monitor"},
};

constexpr CmdHelp kConfigIfCmds[] = {
    {"do",      "Run an EXEC command from interface configuration mode"},
    {"dsl",     "Configure interface DSL role (master|slave)"},
    {"end",     "Exit configuration mode to privileged EXEC"},
    {"exit",    "Exit interface configuration mode"},
    {"retrain", "Retrain the DSL interface"},
    {"tui",     "Switch to the live graphical TUI monitor"},
};

constexpr CmdHelp kShowSubCmds[] = {
    {"bandwidth",      "Show Pico-to-Pico wire bandwidth test status"},
    {"counters",       "Show MAC/PHY frame, CRC, FEC and stall counters"},
    {"dsl",            "Show DMT tones, scope waveform, or spectrum"},
    {"interface",      "Show interface status and diagnostics (dsl 0)"},
    {"logging",        "Show session event log (optional: csv)"},
    {"messages",       "Show ARQ text message history"},
    {"running-config", "Show current operating configuration"},
    {"speedtest",      "Show Pico-to-Pico wire bandwidth test status"},
    {"status",         "Show link summary and full line diagnostics"},
    {"version",        "Show firmware and Mini-ADSL PHY information"},
};

constexpr CmdHelp kShowDslSubCmds[] = {
    {"scope",    "Show wire voltage capture waveform (16|32|64 samples)"},
    {"spectrum", "Show 32-bin baseband frequency spectrum"},
    {"tones",    "Show per-tone SNR (dB) and bit-loading table"},
};

constexpr CmdHelp kClearSubCmds[] = {
    {"counters", "Clear relative frame, CRC and FEC counters"},
    {"dsl",      "Retrain DSL line (clear dsl line)"},
    {"logging",  "Clear session event log"},
    {"messages", "Clear ARQ message history"},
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

} // namespace

void SerialConsole::cli_print_prompt() {
    switch (cli_priv_) {
        case CliPrivilege::UserExec: write_fmt("%s>", hostname_); break;
        case CliPrivilege::PrivExec: write_fmt("%s#", hostname_); break;
        case CliPrivilege::Config:   write_fmt("%s(config)#", hostname_); break;
        case CliPrivilege::ConfigIf: write_fmt("%s(config-if)#", hostname_); break;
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
    // Avoid consecutive duplicate entries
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
    // Immediate Cisco IOS '?' context-sensitive help (unless typing inside "send <text>")
    if (key == '?') {
        bool in_send = iprefix("send ", cli_line_) || iprefix("s ", cli_line_);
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

        // Trim leading/trailing spaces
        char* s = line_copy;
        while (*s == ' ' || *s == '\t') ++s;
        size_t slen = std::strlen(s);
        while (slen > 0 && (s[slen - 1] == ' ' || s[slen - 1] == '\t')) s[--slen] = '\0';

        if (slen > 0) {
            cli_push_history(s);
            cli_execute_line(s, now_us);
        }
        if (mode_ == Mode::Cli) {
            cli_print_prompt();
        }
        return;
    }

    if (key == 0x03) { // Ctrl-C
        write_str("^C\r\n");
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

    if (key == 0x1A) { // Ctrl-Z (Cisco IOS: return from config mode to PrivExec)
        write_str("^Z\r\n");
        if (cli_priv_ == CliPrivilege::Config || cli_priv_ == CliPrivilege::ConfigIf) {
            cli_priv_ = CliPrivilege::PrivExec;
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

    if (key == 0x15) { // Ctrl-U kill line
        cli_len_ = 0;
        cli_cursor_ = 0;
        cli_line_[0] = '\0';
        cli_redraw_line();
        return;
    }

    if (key == 0x17) { // Ctrl-W delete previous word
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

    if (key == 0x01 || key == kKeyHome) { // Ctrl-A / Home
        cli_cursor_ = 0;
        cli_redraw_line();
        return;
    }

    if (key == 0x05 || key == kKeyEnd) { // Ctrl-E / End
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

    if (key == 0x7F || key == 0x08) { // Backspace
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

void SerialConsole::cli_handle_question(uint64_t /*now_us*/) {
    write_str("?\r\n");

    char copy[kMaxCliLine + 1];
    std::memcpy(copy, cli_line_, cli_len_ + 1);
    bool trailing_space = (cli_len_ > 0 && (cli_line_[cli_len_ - 1] == ' ' || cli_line_[cli_len_ - 1] == '\t'));
    const char* toks[8];
    size_t n = tokenize(copy, toks, 8);

    const CmdHelp* list = nullptr;
    size_t count = 0;
    const char* prefix = "";

    auto select_top_list = [&]() {
        switch (cli_priv_) {
            case CliPrivilege::UserExec: list = kUserExecCmds; count = sizeof(kUserExecCmds) / sizeof(kUserExecCmds[0]); break;
            case CliPrivilege::PrivExec: list = kPrivExecCmds; count = sizeof(kPrivExecCmds) / sizeof(kPrivExecCmds[0]); break;
            case CliPrivilege::Config:   list = kConfigCmds;   count = sizeof(kConfigCmds) / sizeof(kConfigCmds[0]); break;
            case CliPrivilege::ConfigIf: list = kConfigIfCmds; count = sizeof(kConfigIfCmds) / sizeof(kConfigIfCmds[0]); break;
        }
    };

    if (n == 0 || (n == 1 && !trailing_space)) {
        select_top_list();
        prefix = (n == 1) ? toks[0] : "";
    } else if ((cli_priv_ == CliPrivilege::UserExec || cli_priv_ == CliPrivilege::PrivExec) &&
               iprefix(toks[0], "show")) {
        if (n == 1 || (n == 2 && !trailing_space)) {
            list = kShowSubCmds;
            count = sizeof(kShowSubCmds) / sizeof(kShowSubCmds[0]);
            prefix = (n == 2) ? toks[1] : "";
        } else if (n >= 2 && iprefix(toks[1], "dsl")) {
            list = kShowDslSubCmds;
            count = sizeof(kShowDslSubCmds) / sizeof(kShowDslSubCmds[0]);
            prefix = (!trailing_space && n >= 3) ? toks[2] : "";
        }
    } else if (cli_priv_ == CliPrivilege::PrivExec && iprefix(toks[0], "clear")) {
        list = kClearSubCmds;
        count = sizeof(kClearSubCmds) / sizeof(kClearSubCmds[0]);
        prefix = (n == 2 && !trailing_space) ? toks[1] : "";
    }

    if (list) {
        bool any = false;
        for (size_t i = 0; i < count; ++i) {
            if (iprefix(prefix, list[i].name)) {
                write_fmt("  %-16s %s\r\n", list[i].name, list[i].desc);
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

    const char* toks[8];
    size_t n = tokenize(copy, toks, 8);
    if (n == 0) return;

    const CmdHelp* list = nullptr;
    size_t count = 0;
    const char* word = toks[n - 1];

    if (n == 1) {
        switch (cli_priv_) {
            case CliPrivilege::UserExec: list = kUserExecCmds; count = sizeof(kUserExecCmds) / sizeof(kUserExecCmds[0]); break;
            case CliPrivilege::PrivExec: list = kPrivExecCmds; count = sizeof(kPrivExecCmds) / sizeof(kPrivExecCmds[0]); break;
            case CliPrivilege::Config:   list = kConfigCmds;   count = sizeof(kConfigCmds) / sizeof(kConfigCmds[0]); break;
            case CliPrivilege::ConfigIf: list = kConfigIfCmds; count = sizeof(kConfigIfCmds) / sizeof(kConfigIfCmds[0]); break;
        }
    } else if (n == 2 && (cli_priv_ == CliPrivilege::UserExec || cli_priv_ == CliPrivilege::PrivExec) &&
               iprefix(toks[0], "show")) {
        list = kShowSubCmds;
        count = sizeof(kShowSubCmds) / sizeof(kShowSubCmds[0]);
    } else if (n == 3 && (cli_priv_ == CliPrivilege::UserExec || cli_priv_ == CliPrivilege::PrivExec) &&
               iprefix(toks[0], "show") && iprefix(toks[1], "dsl")) {
        list = kShowDslSubCmds;
        count = sizeof(kShowDslSubCmds) / sizeof(kShowDslSubCmds[0]);
    } else if (n == 2 && cli_priv_ == CliPrivilege::PrivExec && iprefix(toks[0], "clear")) {
        list = kClearSubCmds;
        count = sizeof(kClearSubCmds) / sizeof(kClearSubCmds[0]);
    }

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
    // Handle `send <rest of line>` before tokenizing so spaces inside messages are preserved!
    if (cli_priv_ == CliPrivilege::UserExec || cli_priv_ == CliPrivilege::PrivExec) {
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
                    write_str("% Cannot send message (link must be in Showtime and speedtest idle).\r\n");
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

    if (cli_priv_ == CliPrivilege::UserExec) {
        cli_execute_exec(toks, n, now_us, false);
    } else if (cli_priv_ == CliPrivilege::PrivExec) {
        cli_execute_exec(toks, n, now_us, true);
    } else if (cli_priv_ == CliPrivilege::Config) {
        cli_execute_config(toks, n, now_us, false);
    } else {
        cli_execute_config(toks, n, now_us, true);
    }
}

void SerialConsole::cli_execute_exec(const char* const* toks, size_t ntoks, uint64_t now_us, bool privileged) {
    const CmdHelp* list = privileged ? kPrivExecCmds : kUserExecCmds;
    size_t count = privileged ? (sizeof(kPrivExecCmds) / sizeof(kPrivExecCmds[0]))
                              : (sizeof(kUserExecCmds) / sizeof(kUserExecCmds[0]));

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
    if (std::strcmp(cmd, "enable") == 0) {
        cli_priv_ = CliPrivilege::PrivExec;
        return;
    }
    if (std::strcmp(cmd, "disable") == 0) {
        cli_priv_ = CliPrivilege::UserExec;
        return;
    }
    if (std::strcmp(cmd, "exit") == 0) {
        if (privileged) {
            cli_priv_ = CliPrivilege::UserExec;
        } else {
            enter_slip();
        }
        return;
    }
    if (std::strcmp(cmd, "slip") == 0) {
        enter_slip();
        return;
    }
    if (std::strcmp(cmd, "tui") == 0) {
        enter_tui(now_us);
        return;
    }
    if (std::strcmp(cmd, "help") == 0) {
        write_str("Cisco IOS-like CLI help:\r\n"
                  "  Type '?' at any prompt for context-sensitive command help.\r\n"
                  "  Use Tab for command completion and Up/Down for command history.\r\n"
                  "  Type 'tui' to switch to the live WebUI-style TUI monitor.\r\n"
                  "  Type 'slip' to return to binary SLIP mode for Web Serial.\r\n");
        return;
    }
    if (std::strcmp(cmd, "show") == 0) {
        cli_execute_show(toks + 1, ntoks - 1, now_us);
        return;
    }
    if (std::strcmp(cmd, "configure") == 0) {
        if (ntoks >= 2 && !iprefix(toks[1], "terminal")) {
            write_fmt("%% Invalid input detected at '%s'.\r\n", toks[1]);
            return;
        }
        cli_priv_ = CliPrivilege::Config;
        write_str("Enter configuration commands, one per line. End with CNTL/Z or 'end'.\r\n");
        return;
    }
    if (std::strcmp(cmd, "retrain") == 0) {
        if (action_retrain(now_us)) {
            write_str("DMT line retrain initiated.\r\n");
        } else {
            write_str("% Retrain unavailable while bandwidth test is running.\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "speedtest") == 0 || std::strcmp(cmd, "test") == 0) {
        size_t arg_idx = 1;
        if (std::strcmp(cmd, "test") == 0) {
            if (ntoks < 2 || !iprefix(toks[1], "bandwidth")) {
                write_str("% Usage: test bandwidth [start|stop]\r\n");
                return;
            }
            arg_idx = 2;
        }
        bool start = !st_running_;
        if (ntoks > arg_idx) {
            if (iprefix(toks[arg_idx], "start")) start = true;
            else if (iprefix(toks[arg_idx], "stop")) start = false;
            else {
                write_fmt("%% Invalid argument '%s'. Use start or stop.\r\n", toks[arg_idx]);
                return;
            }
        }
        if (action_speedtest(start, now_us)) {
            write_str(start ? "Bandwidth test started (12 s wire test; 'show speedtest' or Ctrl-C to stop).\r\n"
                            : "Bandwidth test stop requested.\r\n");
        } else {
            write_str("% Cannot start bandwidth test (link must be in Showtime).\r\n");
        }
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
            counter_base_tx_ = raw_stats_.tx_frames_total;
            counter_base_rx_ = raw_stats_.rx_frames_total;
            counter_base_crc_ = raw_stats_.crc_errors_total;
            counter_base_fec_ = raw_stats_.fec_corrected_total;
            add_log(now_us, "Counters cleared");
            write_str("Counters cleared.\r\n");
        } else if (std::strcmp(sub, "logging") == 0) {
            log_count_ = 0;
            log_head_ = 0;
            log_scroll_ = 0;
            write_str("Event log cleared.\r\n");
        } else if (std::strcmp(sub, "messages") == 0) {
            msg_count_ = 0;
            msg_head_ = 0;
            write_str("Message history cleared.\r\n");
        } else if (std::strcmp(sub, "dsl") == 0) {
            if (action_retrain(now_us)) write_str("DSL line retrain initiated.\r\n");
            else write_str("% Cannot retrain while bandwidth test is running.\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "terminal") == 0) {
        if (ntoks >= 2 && iprefix(toks[1], "monitor")) {
            cli_term_monitor_ = true;
            write_str("Console async notifications enabled.\r\n");
        } else {
            write_str("% Usage: terminal monitor\r\n");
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

void SerialConsole::cli_execute_config(const char* const* toks, size_t ntoks, uint64_t now_us, bool iface_mode) {
    const CmdHelp* list = iface_mode ? kConfigIfCmds : kConfigCmds;
    size_t count = iface_mode ? (sizeof(kConfigIfCmds) / sizeof(kConfigIfCmds[0]))
                              : (sizeof(kConfigCmds) / sizeof(kConfigCmds[0]));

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
        cli_priv_ = CliPrivilege::PrivExec;
        add_log(now_us, "Configured from console");
        return;
    }
    if (std::strcmp(cmd, "exit") == 0) {
        cli_priv_ = iface_mode ? CliPrivilege::Config : CliPrivilege::PrivExec;
        return;
    }
    if (std::strcmp(cmd, "tui") == 0) {
        enter_tui(now_us);
        return;
    }
    if (std::strcmp(cmd, "do") == 0) {
        if (ntoks < 2) {
            write_str("% Incomplete command. Usage: do <exec-command>\r\n");
            return;
        }
        cli_execute_exec(toks + 1, ntoks - 1, now_us, true);
        return;
    }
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
        if (ntoks >= 2 && iprefix(toks[1], "dsl") && (ntoks == 2 || std::strcmp(toks[2], "0") == 0)) {
            cli_priv_ = CliPrivilege::ConfigIf;
        } else {
            write_str("% Available interface: interface dsl 0\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "dsl") == 0) {
        if (ntoks >= 3 && iprefix(toks[1], "role")) {
            if (iprefix(toks[2], "master")) {
                action_set_role(NodeRole::Master, now_us);
                write_str("DSL role set to Master (retraining).\r\n");
            } else if (iprefix(toks[2], "slave")) {
                action_set_role(NodeRole::Slave, now_us);
                write_str("DSL role set to Slave (retraining).\r\n");
            } else {
                write_str("% Usage: dsl role <master|slave>\r\n");
            }
        } else {
            write_str("% Usage: dsl role <master|slave>\r\n");
        }
        return;
    }
    if (std::strcmp(cmd, "retrain") == 0) {
        if (action_retrain(now_us)) write_str("DMT line retrain initiated.\r\n");
        else write_str("% Cannot retrain while bandwidth test is running.\r\n");
        return;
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
        write_fmt("SPLDSL Mini-ADSL (TDD-DMT / OFDM) Firmware\r\n"
                  "  Hostname     : %s (default: %s)\r\n"
                  "  Node Role    : %s\r\n"
                  "  Uptime       : %s\r\n"
                  "  Baseband PHY : 250 kHz, 64-pt Q15 FFT, 12-sample CP, 26 data tones + 2 pilots\r\n"
                  "  Modulation   : Off / BPSK / QPSK / 16-QAM / 64-QAM, K=5 Soft Viterbi FEC\r\n"
                  "  Console      : USB CDC (SLIP + ANSI TUI + Cisco IOS-like CLI)\r\n",
                  hostname_, default_node_name_, role_name(phy_.live_role), up);
        return;
    }

    if (std::strcmp(sub, "status") == 0 || std::strcmp(sub, "interface") == 0) {
        char snr[16], vpp[16], bias[16], rise[16], drift[16], atten[16], pnoise[16], floor_s[16];
        char tx_k[16], rx_k[16], tx_d[16], dmu[16], err_p[16], pay_s[16];
        fmt1(snr, sizeof(snr), s.snr_db);
        fmt1(vpp, sizeof(vpp), s.signal_vpp_mv);
        fmt1(bias, sizeof(bias), s.dc_offset_mv);
        fmt1(rise, sizeof(rise), s.rc_rise_time_us);
        fmt1(drift, sizeof(drift), s.clock_drift_ppm);
        fmt1(atten, sizeof(atten), s.attenuation_db);
        fmt1(pnoise, sizeof(pnoise), s.preamble_noise_mv);
        fmt1(floor_s, sizeof(floor_s), s.noise_floor_db);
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

        write_fmt("dsl 0 is %s, line protocol is %s (%s)\r\n",
                  linked ? "up" : "down",
                  link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle),
                  role_name(phy_.live_role));
        write_fmt("  Physical layer:\r\n"
                  "    Peak-to-peak     : %s mV        Line DC bias   : %s mV\r\n"
                  "    Edge rise time   : %s us        Clock drift    : %s ppm\r\n"
                  "    Est. attenuation : %s dB        Preamble noise : %s mV RMS\r\n"
                  "    Quiet floor      : %s dBFS      Signal-to-noise: %s dB\r\n",
                  vpp, bias, rise, drift, atten, pnoise, floor_s, snr);
        write_fmt("  Modulation & timing:\r\n"
                  "    Data tones       : %u            Max modulation : %s\r\n"
                  "    Raw TX           : %s kbps      Raw RX         : %s kbps\r\n"
                  "    TX duration      : %s ms        RX demod       : %s ms\r\n",
                  static_cast<unsigned>(raw_stats_.active_tones),
                  modulation_name(raw_stats_.max_mod_bits),
                  tx_k, rx_k, tx_d, dmu);
        write_fmt("  Transport:\r\n"
                  "    Payload rate     : %s kbps      Round trip     : %u ms\r\n"
                  "    TX/RX frames     : %lu / %lu    FEC bits       : %lu\r\n"
                  "    RX errors        : %lu (%s%%)\r\n",
                  pay_s, static_cast<unsigned>(s.rtt_ms),
                  static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                  static_cast<unsigned long>(fec_c),
                  static_cast<unsigned long>(crc_e), err_p);
        return;
    }

    if (std::strcmp(sub, "counters") == 0) {
        uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
        uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;
        uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
        uint32_t fec_c = raw_stats_.fec_corrected_total - counter_base_fec_;
        write_fmt("MAC / PHY Counters:\r\n"
                  "  TX frames      : %lu\r\n"
                  "  RX frames      : %lu\r\n"
                  "  CRC errors     : %lu\r\n"
                  "  FEC corrected  : %lu bits\r\n"
                  "  TX DMA stalls  : %lu\r\n"
                  "  PHY fail stages: no_sync=%lu hdr_crc=%lu truncated=%lu payload_crc=%lu\r\n"
                  "  Timing         : last_tx=%lu us, last_demod=%lu us\r\n",
                  static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                  static_cast<unsigned long>(crc_e), static_cast<unsigned long>(fec_c),
                  static_cast<unsigned long>(phy_.tx_stalls),
                  static_cast<unsigned long>(phy_.fail_stages[2]),
                  static_cast<unsigned long>(phy_.fail_stages[3]),
                  static_cast<unsigned long>(phy_.fail_stages[5]),
                  static_cast<unsigned long>(phy_.fail_stages[6]),
                  static_cast<unsigned long>(phy_.tx_dur_us),
                  static_cast<unsigned long>(phy_.demod_us));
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
        if (std::strcmp(dsub, "tones") == 0) {
            write_fmt("Tone  Freq(kHz)  SNR(dB)  Bits  Mod     Bar\r\n");
            for (size_t t = 0; t < kDmtNumTones; ++t) {
                float freq = (static_cast<float>(t) * 250.0f) / 64.0f;
                float db = static_cast<float>(s.snr_per_tone[t]) * 0.25f;
                uint8_t bits = raw_stats_.bits_per_tone[t];
                bool is_pilot = (t == kDmtPilotToneA || t == kDmtPilotToneB);
                char fs[12], ds[12];
                fmt2(fs, sizeof(fs), freq);
                fmt1(ds, sizeof(ds), db);
                int bar_len = std::clamp(static_cast<int>(db * 0.5f), 0, 24);
                char bar[25];
                std::memset(bar, is_pilot ? '=' : (bits ? '#' : '.'), static_cast<size_t>(bar_len));
                bar[bar_len] = '\0';
                write_fmt("T%-2u   %7s    %5s    %-4u  %-6s  %s\r\n",
                          static_cast<unsigned>(t), fs, ds,
                          static_cast<unsigned>(bits),
                          is_pilot ? "Pilot" : modulation_name(bits),
                          bar);
            }
            return;
        }
        if (std::strcmp(dsub, "scope") == 0) {
            uint8_t cnt = scope_samples_;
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

    if (std::strcmp(sub, "speedtest") == 0 || std::strcmp(sub, "bandwidth") == 0) {
        const char* label = speedtest_state_name(st_has_report_ ? st_latest_.state : SpeedTestState::Idle, linked);
        if (!st_has_report_) {
            write_fmt("Bandwidth test: %s (run 'speedtest start' when in Showtime)\r\n", label);
            return;
        }
        char kbps[16], sec_s[16], kb_s[16];
        fmt1(kbps, sizeof(kbps), static_cast<float>(st_latest_.bps) / 1000.0f);
        fmt1(sec_s, sizeof(sec_s), static_cast<float>(st_latest_.elapsed_ms) / 1000.0f);
        fmt1(kb_s, sizeof(kb_s), static_cast<float>(st_latest_.bytes_acked) / 1000.0f);
        write_fmt("Bandwidth test status : %s\r\n"
                  "  Goodput             : %s kbps (%lu bps)\r\n"
                  "  Elapsed             : %s s\r\n"
                  "  Acknowledged        : %s kB (%lu bytes)\r\n",
                  label, kbps, static_cast<unsigned long>(st_latest_.bps),
                  sec_s, kb_s, static_cast<unsigned long>(st_latest_.bytes_acked));
        return;
    }

    if (std::strcmp(sub, "messages") == 0) {
        write_fmt("ARQ Messages (%u stored, status: %s):\r\n",
                  static_cast<unsigned>(msg_count_), chat_status_);
        for (size_t i = 0; i < msg_count_; ++i) {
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
            write_fmt("Syslog / Event Log (%u entries):\r\n", static_cast<unsigned>(log_count_));
            for (size_t i = 0; i < log_count_; ++i) {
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
        write_fmt("!\r\n"
                  "hostname %s\r\n"
                  "!\r\n"
                  "interface dsl 0\r\n"
                  " dsl role %s\r\n"
                  " no shutdown\r\n"
                  "!\r\n"
                  "%sterminal monitor\r\n"
                  "!\r\n"
                  "end\r\n",
                  hostname_,
                  phy_.live_role == NodeRole::Slave ? "slave" : "master",
                  cli_term_monitor_ ? "" : "no ");
        return;
    }
}

} // namespace spldsl

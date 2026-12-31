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

constexpr CmdHelp kUserCmdsSlave[] = {
    {"logout", "Exit from the EXEC"},
    {"enable", "Turn on privileged commands"},
    {"exit", "Exit from the EXEC"},
    {"help", "Description of the interactive help system"},
    {"ping", "Send ICMP echo messages to an IPv4 address"},
    {"show", "Show running system information"},
    {"terminal", "Set terminal line parameters"},
};

constexpr CmdHelp kUserCmdsMaster[] = {
    {"logout", "Exit from the EXEC"},
    {"enable", "Turn on privileged commands"},
    {"exit", "Exit from the EXEC"},
    {"help", "Description of the interactive help system"},
    {"ping", "Send ICMP echo messages to an IPv4 address"},
    {"show", "Show running system information"},
    {"terminal", "Set terminal line parameters"},
};

constexpr CmdHelp kExecCmdsSlave[] = {
    {"logout", "Exit from the EXEC"},
    {"disable", "Turn off privileged commands"},
    {"clear",     "Reset counters, logs, messages, PPPoE session, or retrain dsl 0"},
    {"configure", "Enter global configuration mode (configure terminal)"},
    {"copy",      "Copy running-config to startup-config"},
    {"dial",      "Ring the Master buzzer over DSL0 (Slave only)"},
    {"erase",     "Erase saved startup-config from flash"},
    {"exit",      "Close the current console session"},
    {"help",      "Description of the interactive help system"},
    {"monitor",   "Live real-time ANSI monitor (interface|tones|scope|spectrum|counters)"},
    {"ping",      "Send ICMP echo messages to an IPv4 address"},
    {"reload",    "Halt and perform a cold restart"},
    {"send",      "Send an ARQ text message over dsl 0"},
    {"show",      "Show running system, DSL, Wi-Fi, USB, PPPoE, DHCP and NAT information"},
    {"terminal",  "Set terminal line parameters"},
    {"test",      "Run wire diagnostic tests"},
    {"write",     "Save running-config to flash (write memory)"},
};

constexpr CmdHelp kExecCmdsMaster[] = {
    {"logout", "Exit from the EXEC"},
    {"disable", "Turn off privileged commands"},
    {"clear",     "Reset counters, logs, messages, PPPoE session, or retrain dsl 0"},
    {"configure", "Enter global configuration mode (configure terminal)"},
    {"copy",      "Copy running-config to startup-config"},
    {"dial",      "Ring the Master buzzer over DSL0 (Slave only)"},
    {"erase",     "Erase saved startup-config from flash"},
    {"exit",      "Close the current console session"},
    {"help",      "Description of the interactive help system"},
    {"monitor",   "Live real-time ANSI monitor (interface|tones|scope|spectrum|counters)"},
    {"ping",      "Send ICMP echo messages to an IPv4 address"},
    {"reload",    "Halt and perform a cold restart"},
    {"send",      "Send an ARQ text message over dsl 0"},
    {"show",      "Show running system, DSL, Wi-Fi, PPPoE and NAT information"},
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

constexpr CmdHelp kConfigCmdsSlave[] = {
    {"do",        "Run an EXEC command from configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit configuration mode"},
    {"hostname",  "Set system network name"},
    {"interface", "Select interface to configure (DSL0 | Wlan0 | Lan0)"},
    {"no",        "Negate a configuration setting (hostname)"},
};

constexpr CmdHelp kConfigCmdsMaster[] = {
    {"do",        "Run an EXEC command from configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit configuration mode"},
    {"hostname",  "Set system network name"},
    {"interface", "Select interface to configure (DSL0 | Wlan0)"},
    {"no",        "Negate a configuration setting (hostname | username)"},
    {"username",  "Configure local PPPoE subscriber account"},
};

constexpr CmdHelp kConfigNoCmdsSlave[] = {
    {"hostname", "Reset system network name to default"},
};

constexpr CmdHelp kConfigNoCmdsMaster[] = {
    {"hostname", "Reset system network name to default"},
    {"username", "Remove a local PPPoE subscriber account"},
};

constexpr CmdHelp kConfigIfCmdsSlave[] = {
    {"interface",     "Select another interface (DSL0 | Wlan0 | Lan0)"},
    {"hostname",      "Set system network name"},
    {"default",       "Restore all dsl 0 line and PVC/PPPoE settings to defaults"},
    {"do",            "Run an EXEC command from interface configuration mode"},
    {"dsl",           "Configure DSL line parameters (operating-mode, margin, modulation, ...)"},
    {"encapsulation", "Set ATM RFC 2684 encapsulation (auto|llc-snap|vc-mux)"},
    {"end",           "Exit configuration mode to EXEC"},
    {"exit",          "Exit interface configuration mode"},
    {"ipv6",          "Configure IPv6 on DSL0 PPPoE client (ipv6 enable)"},
    {"no",            "Negate a setting (shutdown, dsl, ipv6, pvc, encapsulation, pppoe)"},
    {"pppoe",         "Configure PPPoE client credentials (username <user> password <pass>)"},
    {"pvc",           "Set ATM PVC VPI/VCI for PPPoE (default 8/35)"},
    {"shutdown",      "Administratively shut down interface dsl 0 (High-Z)"},
};

constexpr CmdHelp kConfigIfDslCmdsMaster[] = {
    {"interface",     "Select another interface (DSL0 | Wlan0)"},
    {"hostname",      "Set system network name"},
    {"username",      "Configure local PPPoE subscriber account"},
    {"default",       "Restore all dsl 0 line and PVC settings to defaults"},
    {"do",            "Run an EXEC command from interface configuration mode"},
    {"dsl",           "Configure DSL line parameters (operating-mode, margin, modulation, ...)"},
    {"encapsulation", "Set ATM RFC 2684 encapsulation (auto|llc-snap|vc-mux)"},
    {"end",           "Exit configuration mode to EXEC"},
    {"exit",          "Exit interface configuration mode"},
    {"ipv6",          "Configure IPv6 on DSL0 BRAS (enable | mode | prefix)"},
    {"no",            "Negate a setting (shutdown, dsl, ipv6, pvc, encapsulation, pppoe, ...)"},
    {"pppoe",         "Configure PPPoE BRAS IPv4 pool (local-ip | peer-ip)"},
    {"pvc",           "Set ATM PVC VPI/VCI for PPPoE (default 8/35)"},
    {"shutdown",      "Administratively shut down interface dsl 0 (High-Z)"},
};

constexpr CmdHelp kConfigIfNoCmdsSlave[] = {
    {"hostname",      "Restore default system network name"},
    {"dsl",           "Negate a DSL parameter (no dsl operating-mode | sra)"},
    {"encapsulation", "Restore default ATM encapsulation (auto)"},
    {"ipv6",          "Disable IPv6 on DSL0 PPPoE client (no ipv6 enable)"},
    {"pppoe",         "Restore default PPPoE client credentials"},
    {"pvc",           "Restore default ATM PVC (8/35)"},
    {"shutdown",      "Administratively bring up interface dsl 0"},
};

constexpr CmdHelp kConfigIfDslNoCmdsMaster[] = {
    {"hostname",      "Restore default system network name"},
    {"username",      "Remove a local PPPoE subscriber account"},
    {"dsl",           "Negate a DSL parameter (no dsl operating-mode | sra | tone)"},
    {"encapsulation", "Restore default ATM encapsulation (auto)"},
    {"ipv6",          "Disable IPv6 or restore default IPv6 mode/prefix"},
    {"pppoe",         "Restore default PPPoE local-ip and peer-ip"},
    {"pvc",           "Restore default ATM PVC (8/35)"},
    {"shutdown",      "Administratively bring up interface dsl 0"},
};

constexpr CmdHelp kIpv6IfSubCmdsMaster[] = {
    {"enable", "Enable IPv6 on DSL0 PPPoE BRAS (default ndp-proxy)"},
    {"mode",   "Select upstream IPv6 sharing mode (ndp-proxy | nat66 | ula-only)"},
    {"prefix", "Set ULA /64 prefix for nat66/ula-only/fallback (default fd53:504c:4453:1::/64)"},
};

constexpr CmdHelp kIpv6IfSubCmdsSlave[] = {
    {"enable", "Enable IPv6CP, DHCPv6-PD, and Lan0 SLAAC (default enabled)"},
};

constexpr CmdHelp kIpv6ModeSubCmds[] = {
    {"nat66",     "Delegate ULA /64 and NAT66-masquerade onto Wlan0 global IPv6"},
    {"ndp-proxy", "Share Wlan0 global /64 via DHCPv6-PD + NDP Proxy (default)"},
    {"ula-only",  "Delegate ULA /64 locally without WAN IPv6 forwarding"},
};

constexpr CmdHelp kIpv6PrefixArg[] = {
    {"<X:X::/64>", "IPv6 /64 unicast prefix (e.g. fd53:504c:4453:1::/64)"},
};

constexpr CmdHelp kConfigIfWlanCmds[] = {
    {"interface", "Select another interface (DSL0 | Wlan0)"},
    {"hostname",  "Set system network name"},
    {"username",  "Configure local PPPoE subscriber account"},
    {"default",   "Restore Wlan0 Wi-Fi settings to defaults"},
    {"do",        "Run an EXEC command from interface configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit interface configuration mode"},
    {"no",        "Negate a Wlan0 setting (shutdown, ssid, wpa-psk)"},
    {"shutdown",  "Administratively shut down interface Wlan0"},
    {"ssid",      "Set Wi-Fi uplink SSID (1-32 characters)"},
    {"wpa-psk",   "Set WPA2-PSK passphrase (8-63 characters)"},
};

constexpr CmdHelp kConfigIfWlanNoCmds[] = {
    {"hostname", "Restore default system network name"},
    {"username", "Remove a local PPPoE subscriber account"},
    {"shutdown", "Administratively bring up interface Wlan0"},
    {"ssid",     "Clear configured Wi-Fi SSID"},
    {"wpa-psk",  "Clear WPA2-PSK passphrase (use open network)"},
};

constexpr CmdHelp kConfigIfWlanCmdsSlave[] = {
    {"interface", "Select another interface (DSL0 | Wlan0 | Lan0)"},
    {"hostname",  "Set system network name"},
    {"default",   "Restore Wlan0 SoftAP settings to defaults"},
    {"do",        "Run an EXEC command from interface configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit interface configuration mode"},
    {"no",        "Negate a Wlan0 setting (shutdown, ssid, wpa-psk)"},
    {"shutdown",  "Administratively shut down interface Wlan0 SoftAP"},
    {"ssid",      "Set Wi-Fi SoftAP SSID (1-32 characters)"},
    {"wpa-psk",   "Set SoftAP WPA2-PSK passphrase (8-63 characters)"},
};

constexpr CmdHelp kConfigIfWlanNoCmdsSlave[] = {
    {"hostname", "Restore default system network name"},
    {"shutdown", "Administratively bring up interface Wlan0 SoftAP"},
    {"ssid",     "Clear configured Wi-Fi SoftAP SSID"},
    {"wpa-psk",  "Clear WPA2-PSK passphrase (use open SoftAP)"},
};

constexpr CmdHelp kConfigIfLanCmdsSlave[] = {
    {"interface", "Select another interface (DSL0 | Wlan0 | Lan0)"},
    {"hostname",  "Set system network name"},
    {"default",   "Restore Lan0 IPv4 gateway address to default (192.168.42.1)"},
    {"do",        "Run an EXEC command from interface configuration mode"},
    {"end",       "Exit configuration mode to EXEC"},
    {"exit",      "Exit interface configuration mode"},
    {"ip",        "Configure Lan0 IPv4 gateway address (ip address <A.B.C.D>)"},
    {"no",        "Negate a Lan0 setting (ip address, hostname)"},
};

constexpr CmdHelp kConfigIfLanNoCmdsSlave[] = {
    {"hostname", "Restore default system network name"},
    {"ip",       "Restore default Lan0 IPv4 gateway address (192.168.42.1)"},
};

constexpr CmdHelp kLanIpSubCmds[] = {
    {"address", "Set Lan0 /24 gateway IPv4 address (default 192.168.42.1)"},
};

constexpr CmdHelp kPppoeIfSubCmdsSlave[] = {
    {"username", "Set PPPoE client username and password"},
};

constexpr CmdHelp kEncapSubCmds[] = {
    {"auto",     "Auto-detect RFC 2684 LLC/SNAP or VC-MUX (default)"},
    {"llc-snap", "RFC 2684 Bridged Ethernet LLC/SNAP"},
    {"vc-mux",   "RFC 2684 Bridged Ethernet VC-MUX"},
};

constexpr CmdHelp kPppoeIfSubCmds[] = {
    {"local-ip", "Set PPPoE BRAS gateway IPv4 address (default 100.64.0.1)"},
    {"peer-ip",  "Set IPv4 address assigned to PPPoE peer (default 100.64.0.2)"},
};

constexpr CmdHelp kPasswordKw[] = {
    {"password", "Specify PPPoE subscriber password"},
};

constexpr CmdHelp kConfigIfNoDslBasic[] = {
    {"operating-mode", "Restore default DSL operating mode"},
};

constexpr CmdHelp kConfigIfNoDslSlave[] = {
    {"operating-mode", "Restore default DSL operating mode (auto)"},
    {"sra",            "Disable Showtime Seamless Rate Adaptation (SPLDSL)"},
};

constexpr CmdHelp kConfigIfNoDslSpldslMaster[] = {
    {"operating-mode", "Restore default DSL operating mode (glite)"},
    {"sra",            "Disable Showtime Seamless Rate Adaptation (bit-swap)"},
    {"tone",           "Mask out a SPLDSL DMT data tone (2-29)"},
};

constexpr CmdHelp kDslSubCmdsGlite[] = {
    {"max-modulation",    "Cap max constellation per tone (qpsk..256qam)"},
    {"operating-mode",    "Select DSL modulation standard (glite|spldsl|css|auto)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"target-snr-margin", "Set target SNR margin in dB (0-12)"},
};

constexpr CmdHelp kDslSubCmdsSpldslMaster[] = {
    {"max-modulation",    "Cap max constellation per tone (bpsk|qpsk|16qam|64qam)"},
    {"operating-mode",    "Select DSL modulation standard (glite|spldsl|css)"},
    {"sra",               "Enable Showtime Seamless Rate Adaptation (bit-swap)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"target-snr-margin", "Set target SNR margin in dB (0-12)"},
    {"tdd-timeout",       "Set TDD retry timeout ceiling in ms (50-500)"},
    {"tone",              "Enable a tone or all tones (2-29|all)"},
    {"tone-range",        "Set active DMT tone band (<first 2-29> <last 2-29>)"},
};

constexpr CmdHelp kDslSubCmdsSpldslSlave[] = {
    {"operating-mode",    "Select DSL modulation standard (auto|glite|spldsl|css)"},
    {"sra",               "Enable Showtime Seamless Rate Adaptation (bit-swap)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"tdd-timeout",       "Set TDD retry timeout ceiling in ms (50-500)"},
};

constexpr CmdHelp kDslSubCmdsAutoSlave[] = {
    {"max-modulation",    "Cap max constellation per tone in G.lite (qpsk..256qam)"},
    {"operating-mode",    "Select DSL modulation standard (auto|glite|spldsl|css)"},
    {"sra",               "Enable Showtime Seamless Rate Adaptation (SPLDSL)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"target-snr-margin", "Set target SNR margin in dB for G.lite (0-12)"},
    {"tdd-timeout",       "Set TDD retry timeout ceiling in ms (50-500)"},
};

constexpr CmdHelp kDslSubCmdsCss[] = {
    {"operating-mode",    "Select DSL modulation standard (glite|spldsl|css|auto)"},
    {"stats-interval",    "Set telemetry update interval in ms (100-2000)"},
    {"tdd-timeout",       "Set TDD retry timeout ceiling in ms (50-500)"},
};

constexpr CmdHelp kOpModeMaster[] = {
    {"css",    "SPLDSL Chirp Spread Spectrum (SF4)"},
    {"glite",  "ITU-T G.992.2 Annex A full-duplex G.lite (default)"},
    {"spldsl", "SPLDSL custom TDD-DMT / OFDM (250 kHz)"},
};

constexpr CmdHelp kOpModeSlave[] = {
    {"auto",   "Auto-detect G.lite or SPLDSL/CSS from Master (default)"},
    {"css",    "Lock to SPLDSL Chirp Spread Spectrum (SF4)"},
    {"glite",  "Lock to ITU-T G.992.2 Annex A G.lite"},
    {"spldsl", "Lock to SPLDSL custom TDD-DMT / OFDM (250 kHz)"},
};

constexpr CmdHelp kShowSubCmdsSlave[] = {
    {"atm",            "Show ATM PVC and AAL5 SAR statistics"},
    {"history",        "Display the session command history"},
    {"terminal",       "Display terminal settings"},
    {"bandwidth",      "Show Pico-to-Pico wire bandwidth test status"},
    {"dsl",            "Show DSL physical layer (interface|tones|scope|spectrum)"},
    {"interfaces",     "Show interface status, brief summary, or counters"},
    {"ip",             "Show IPv4 interfaces, DHCP bindings and NAT translations"},
    {"ipv6",           "Show IPv6 interfaces and neighbor cache"},
    {"logging",        "Show session syslog buffer (brief|csv)"},
    {"messages",       "Show ARQ text message history (brief)"},
    {"pppoe",          "Show active PPPoE client session and counters"},
    {"running-config", "Show current operating configuration (brief)"},
    {"startup-config", "Show saved flash configuration (brief)"},
    {"privilege",      "Show current privilege level"},
    {"version",        "Show firmware and SPLDSL PHY information (brief)"},
};

constexpr CmdHelp kShowSubCmdsMaster[] = {
    {"atm",            "Show ATM PVC and AAL5 SAR statistics"},
    {"history",        "Display the session command history"},
    {"terminal",       "Display terminal settings"},
    {"bandwidth",      "Show Pico-to-Pico wire bandwidth test status"},
    {"dsl",            "Show DSL physical layer (interface|tones|scope|spectrum)"},
    {"interfaces",     "Show interface status, brief summary, or counters"},
    {"ip",             "Show IPv4 interface summary and NAT translations"},
    {"ipv6",           "Show IPv6 interfaces, NDP proxy neighbors and NAT66 translations"},
    {"logging",        "Show session syslog buffer (brief|csv)"},
    {"messages",       "Show ARQ text message history (brief)"},
    {"pppoe",          "Show active PPPoE BRAS session and counters"},
    {"running-config", "Show current operating configuration (brief)"},
    {"startup-config", "Show saved flash configuration (brief)"},
    {"privilege",      "Show current privilege level"},
    {"version",        "Show firmware and SPLDSL PHY information (brief)"},
};

constexpr CmdHelp kShowAtmSubCmds[] = {
    {"pvc", "Show configured ATM PVC, AAL5 counters and discovered PVCs"},
};

constexpr CmdHelp kShowPppoeSubCmds[] = {
    {"session", "Show active PPPoE BRAS session state and counters"},
};

constexpr CmdHelp kShowIpSubCmds[] = {
    {"interface", "Show IPv4 interface summary (brief)"},
    {"nat",       "Show IPv4 NAPT translations"},
};

constexpr CmdHelp kShowIpSubCmdsSlave[] = {
    {"dhcp",      "Show DHCPv4 server lease bindings"},
    {"interface", "Show IPv4 interface summary (brief)"},
    {"nat",       "Show IPv4 NAPT translations"},
};

constexpr CmdHelp kShowIpDhcpSubCmds[] = {
    {"binding", "Display active DHCPv4 client address leases"},
};

constexpr CmdHelp kShowIpIfSubCmds[] = {
    {"brief", "Display compact IPv4 interface summary"},
};

constexpr CmdHelp kShowIpNatSubCmds[] = {
    {"translations", "Display active IPv4 NAPT translation table"},
};

constexpr CmdHelp kShowIpv6SubCmdsMaster[] = {
    {"interface", "Show IPv6 interface addresses, prefixes and status (brief)"},
    {"nat",       "Show IPv6 NAT66 translations"},
    {"neighbors", "Show IPv6 NDP Proxy downstream neighbor table"},
};

constexpr CmdHelp kShowIpv6SubCmdsSlave[] = {
    {"interface", "Show IPv6 interface addresses, delegated prefix and status (brief)"},
    {"neighbors", "Show Lan0 IPv6 Neighbor Discovery cache"},
};

constexpr CmdHelp kShowIpv6IfSubCmds[] = {
    {"brief", "Display compact IPv6 interface summary"},
};

constexpr CmdHelp kShowIpv6NatSubCmds[] = {
    {"translations", "Display active NAT66 translation table"},
};

constexpr CmdHelp kShowIfSubCmdsSlave[] = {
    {"brief",    "Display compact one-line interface status summary"},
    {"counters", "Display MAC/PHY frame, CRC, FEC, stall and timing counters"},
    {"dsl",      "Display interface dsl 0 details (dsl 0 [brief|counters])"},
    {"lan",      "Display interface lan 0 CPE gateway details (lan 0 [brief])"},
    {"usb",      "Display interface usb 0 USB Ethernet details (usb 0 [brief|counters])"},
    {"wlan",     "Display interface wlan 0 Wi-Fi SoftAP details (wlan 0 [brief|counters])"},
};

constexpr CmdHelp kShowIfSubCmdsMaster[] = {
    {"brief",    "Display compact one-line interface status summary"},
    {"counters", "Display MAC/PHY frame, CRC, FEC, stall and timing counters"},
    {"dsl",      "Display interface dsl 0 details (dsl 0 [brief|counters])"},
    {"wlan",     "Display interface wlan 0 Wi-Fi uplink details (wlan 0 [brief|counters])"},
};

constexpr CmdHelp kShowIfDslOptCmds[] = {
    {"brief",    "Display compact one-line interface status summary"},
    {"counters", "Display MAC/PHY frame, CRC, FEC, stall and timing counters"},
};

constexpr CmdHelp kShowDslSubCmds[] = {
    {"interface", "Show Layer-1 DSL status, framing, margins and error counters"},
    {"scope",     "Show wire voltage capture waveform (16|32|64 samples)"},
    {"spectrum",  "Show baseband frequency spectrum (brief)"},
    {"tones",     "Show per-tone SNR (dB) and bit-loading table (brief)"},
};

constexpr CmdHelp kBriefOptCmds[] = {
    {"brief", "Display compact summary output"},
};

constexpr CmdHelp kShowLogSubCmds[] = {
    {"brief", "Show last 5 syslog entries"},
    {"csv",   "Export syslog entries as CSV"},
};

constexpr CmdHelp kClearSubCmdsSlave[] = {
    {"counters", "Clear relative frame, CRC, FEC and CPE network counters"},
    {"dsl",      "Reset and retrain DSL line (clear dsl)"},
    {"logging",  "Clear session syslog buffer"},
    {"messages", "Clear ARQ message history"},
    {"pppoe",    "Disconnect and redial PPPoE client session (clear pppoe session)"},
};

constexpr CmdHelp kClearSubCmdsMaster[] = {
    {"counters", "Clear relative frame, CRC, FEC and DSLAM counters"},
    {"dsl",      "Reset and retrain DSL line (clear dsl)"},
    {"logging",  "Clear session syslog buffer"},
    {"messages", "Clear ARQ message history"},
    {"pppoe",    "Terminate active PPPoE session (clear pppoe session)"},
};

constexpr CmdHelp kClearPppoeSubCmds[] = {
    {"session", "Disconnect active PPPoE session and send PADT"},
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

constexpr CmdHelp kInterfaceDslOnly[] = {
    {"dsl", "Select interface DSL0 (copper wireline modem)"},
};

constexpr CmdHelp kInterfaceSubCmdsSlave[] = {
    {"dsl",  "Select interface DSL0 (copper wireline modem & ATM PVC)"},
    {"lan",  "Select interface Lan0 (CPE LAN IPv4 gateway for Usb0 + Wlan0)"},
    {"wlan", "Select interface Wlan0 (Wi-Fi SoftAP LAN)"},
};

constexpr CmdHelp kInterfaceSubCmdsMaster[] = {
    {"dsl",  "Select interface DSL0 (copper wireline modem & ATM PVC)"},
    {"wlan", "Select interface Wlan0 (Wi-Fi STA uplink)"},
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

// Parse Cisco IOS interface name.
// Returns 1 for DSL0  ("DSL0",  "dsl 0",  "d0", "d 0"),
//         2 for Wlan0 ("Wlan0", "wlan 0", "w0", "w 0") when allow_wlan is true,
//         3 for Lan0  ("Lan0",  "lan 0",  "l0", "l 0") when allow_lan is true,
//         4 for Usb0  ("Usb0",  "usb 0",  "u0", "u 0") when allow_usb is true,
//         0 otherwise.
int parse_iface_name(const char* const* toks, size_t ntoks, size_t& consumed,
                     bool allow_wlan = false, bool allow_lan = false, bool allow_usb = false) {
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
    else if (allow_wlan && iprefix(base, "wlan")) kind = 2;
    else if (allow_lan && iprefix(base, "lan")) kind = 3;
    else if (allow_usb && iprefix(base, "usb")) kind = 4;
    else return 0;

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

const char* mod_cli_name(uint8_t max_bits) {
    switch (max_bits) {
        case 1: return "bpsk";
        case 2: return "qpsk";
        case 3: return "8qam";
        case 4: return "16qam";
        case 5: return "32qam";
        case 6: return "64qam";
        case 7: return "128qam";
        case 8: return "256qam";
        default: return "64qam";
    }
}

uint8_t parse_mod_cli_bits(const char* s) {
    if (iequals(s, "bpsk"))   return 1;
    if (iequals(s, "qpsk"))   return 2;
    if (iequals(s, "8qam"))   return 3;
    if (iequals(s, "16qam"))  return 4;
    if (iequals(s, "32qam"))  return 5;
    if (iequals(s, "64qam"))  return 6;
    if (iequals(s, "128qam")) return 7;
    if (iequals(s, "256qam")) return 8;
    return 6;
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
        case CliMode::User:     write_fmt("%s>", hostname_); break;
        case CliMode::Exec:     write_fmt("%s#", hostname_); break;
        case CliMode::Config:   write_fmt("%s(config)#", hostname_); break;
        case CliMode::ConfigIf: write_fmt("%s(config-if)#", hostname_); break;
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
    if (ping_active_ || ip_ping_active_ || dial_active_) {
        if (key == 0x03 || key == 0x1E) {
            if (ping_active_) {
                cli_finish_ping(now_us, true);
            }
            if (ip_ping_active_) {
                cli_finish_ip_ping(now_us, true);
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
        // Once free-form text arguments start, preserve literal question marks in payloads/credentials.
        const bool in_send = cli_mode_ == CliMode::Exec && cli_cursor_ > 5 && iprefix("send ", cli_line_);
        const bool in_wlan_secret = cli_mode_ == CliMode::ConfigIf && config_if_ == ConfigIfTarget::Wlan0 &&
                                    ((cli_cursor_ > 5 && iprefix("ssid ", cli_line_)) ||
                                     (cli_cursor_ > 8 && iprefix("wpa-psk ", cli_line_)));
        if (!in_send && !in_wlan_secret) {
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
        if (dialog_ == Dialog::None && output_pos_ == output_len_ && session_active_ &&
            monitor_view_ == MonitorView::None && !ping_active_ && !ip_ping_active_ && !dial_active_) {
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
using IfTarget = SerialConsole::ConfigIfTarget;
constexpr CmdHelp kUserShowSlave[] = {
    {"atm", "Show ATM PVC and AAL5 SAR statistics"},
    {"history", "Display the session command history"},
    {"terminal", "Display terminal settings"},
    {"interfaces", "Interface status and configuration"},
    {"ip", "Show IPv4 interfaces, DHCP bindings and NAT translations"},
    {"ipv6", "Show IPv6 interfaces and neighbor cache"},
    {"dsl", "DSL physical layer"},
    {"pppoe", "Show active PPPoE client session and counters"},
    {"bandwidth", "Show wire test status"},
    {"privilege", "Show current privilege level"},
    {"version", "System hardware and software status"},
};
constexpr CmdHelp kUserShowMaster[] = {
    {"atm", "Show ATM PVC and AAL5 SAR statistics"},
    {"history", "Display the session command history"},
    {"terminal", "Display terminal settings"},
    {"interfaces", "Interface status and configuration"},
    {"ip", "Show IPv4 interface summary and NAT translations"},
    {"ipv6", "Show IPv6 interfaces, NDP proxy neighbors and NAT66 translations"},
    {"dsl", "DSL physical layer"},
    {"pppoe", "Show active PPPoE BRAS session and counters"},
    {"bandwidth", "Show wire test status"},
    {"privilege", "Show current privilege level"},
    {"version", "System hardware and software status"},
};
constexpr CmdHelp kDoSlave[] = {
    {"show", "Show running system information"},
    {"ping", "Send ICMP echo messages to an IPv4 address"},
    {"write", "Save running configuration"},
    {"copy", "Save running configuration to flash"},
    {"clear", "Reset counters, logs, messages, PPPoE session, or retrain DSL0"},
    {"test", "Run wire diagnostics"},
    {"terminal", "Set terminal line parameters"},
};
constexpr CmdHelp kDoMaster[] = {
    {"show", "Show running system information"},
    {"ping", "Send ICMP echo messages to an IPv4 address"},
    {"write", "Save running configuration"},
    {"copy", "Save running configuration to flash"},
    {"clear", "Reset counters, logs, messages, PPPoE session, or retrain DSL0"},
    {"test", "Run wire diagnostics"},
    {"terminal", "Set terminal line parameters"},
};
constexpr CmdHelp kPingRepeat[] = {{"repeat", "Specify repeat count (1-20)"}};
constexpr CmdHelp kPingTarget[] = {
    {"<A.B.C.D|X:X::X>", "IPv4 or IPv6 destination address"},
    {"ipv6",             "Send ICMPv6 echo messages"},
};
constexpr CmdHelp kIpv4Arg[] = {{"<A.B.C.D>", "IPv4 address"}};
constexpr CmdHelp kIpv6Arg[] = {{"<X:X::X>", "IPv6 address"}};
constexpr CmdHelp kPvcArg[] = {{"<vpi/vci>", "ATM PVC (VPI 0-255 / VCI 32-65535, e.g. 8/35)"}};
constexpr CmdHelp kUserArg[] = {{"WORD", "PPPoE username (1-32 printable non-space characters)"}};
constexpr CmdHelp kPassArg[] = {{"WORD", "PPPoE password (1-32 printable non-space characters)"}};
constexpr CmdHelp kSsidArg[] = {{"LINE", "Wi-Fi SSID (1-32 characters)"}};
constexpr CmdHelp kWpaPskArg[] = {{"LINE", "WPA2-PSK passphrase (8-63 characters)"}};
constexpr CmdHelp kRunning[] = {
    {"brief", "Suppress default settings"},
    {"interface", "Show interface configuration"},
};
constexpr CmdHelp kLength[] = {{"<0-255>", "Number of lines, 0 disables paging"}};
constexpr CmdHelp kMonitor[] = {{"monitor", "Disable terminal notifications"}};
constexpr CmdHelp kProbe[] = {{"ping", "Send echo probes to the DSL peer"}};
constexpr CmdHelp kCount[] = {{"<1-20>", "Repeat count (default 5)"}};
constexpr CmdHelp kHost[] = {{"WORD", "This system's network name (1-24 characters)"}};
constexpr CmdHelp kNumber[] = {{"0", "Interface number"}};
constexpr CmdHelp kModGlite[] = {
    {"qpsk", "2 bits/tone"}, {"8qam", "3 bits/tone"}, {"16qam", "4 bits/tone"},
    {"32qam", "5 bits/tone"}, {"64qam", "6 bits/tone"}, {"128qam", "7 bits/tone"},
    {"256qam", "8 bits/tone"},
};
constexpr CmdHelp kModSpldsl[] = {
    {"bpsk", "1 bit/tone"}, {"qpsk", "2 bits/tone"}, {"16qam", "4 bits/tone"}, {"64qam", "6 bits/tone"},
};
constexpr CmdHelp kMargin[] = {{"<0-12>", "Target margin in dB"}};
constexpr CmdHelp kTddTimeout[] = {{"<50-500>", "TDD retry timeout ceiling in ms"}};
constexpr CmdHelp kToneOrAll[] = {{"<2-29>", "DMT tone index"}, {"all", "Enable all 26 data tones"}};
constexpr CmdHelp kToneIdx[] = {{"<2-29>", "DMT tone index (2-29)"}};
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
           std::strcmp(name, "LINE") == 0;
}

bool parse_pvc_arg(const char* word, uint8_t& out_vpi, uint16_t& out_vci) {
    if (!word) return false;
    const char* slash = std::strchr(word, '/');
    if (!slash || slash == word || slash[1] == '\0' || std::strchr(slash + 1, '/') != nullptr) return false;
    char vpi_s[8] = {};
    const size_t vpi_len = static_cast<size_t>(slash - word);
    if (vpi_len == 0 || vpi_len >= sizeof(vpi_s)) return false;
    std::memcpy(vpi_s, word, vpi_len);
    if ((vpi_len > 1 && vpi_s[0] == '0') || !numeric(vpi_s, 0, 255)) return false;
    const char* vci_s = slash + 1;
    if ((vci_s[0] == '0' && vci_s[1] != '\0') || !numeric(vci_s, 32, 65535)) return false;
    out_vpi = static_cast<uint8_t>(std::atoi(vpi_s));
    out_vci = static_cast<uint16_t>(std::atoi(vci_s));
    return true;
}

bool valid_unicast_ipv4(uint32_t ip) {
    if (ip == 0 || ip == 0xFFFFFFFFu) return false;
    const uint8_t first = static_cast<uint8_t>(ip >> 24);
    if (first == 0 || first == 127 || first >= 224) return false;
    return true;
}

bool valid_argument(const CmdHelp* list, const char* word) {
    if (list == kHost) {
        const size_t n = std::strlen(word);
        if (!n || n > 24 || !std::isalpha(static_cast<unsigned char>(*word)) || word[n-1] == '-') return false;
        for (; *word; ++word)
            if (!std::isalnum(static_cast<unsigned char>(*word)) && *word != '-') return false;
        return true;
    }
    if (list == kUserArg || list == kPassArg) {
        const size_t n = std::strlen(word);
        if (n == 0 || n > dslam::kMaxPppUserLen) return false;
        for (size_t i = 0; i < n; ++i) {
            const unsigned char c = static_cast<unsigned char>(word[i]);
            if (c <= 0x20 || c > 0x7E) return false;
        }
        return true;
    }
    if (list == kIpv4Arg) {
        uint32_t ip = 0;
        return dslam::parse_ipv4(word, ip);
    }
    if (list == kIpv6Arg) {
        ipv6::Ipv6Addr a{};
        return ipv6::parse_ipv6(word, a);
    }
    if (list == kPingTarget) {
        uint32_t ip4 = 0;
        ipv6::Ipv6Addr ip6{};
        return dslam::parse_ipv4(word, ip4) || ipv6::parse_ipv6(word, ip6);
    }
    if (list == kIpv6PrefixArg) {
        ipv6::Ipv6Addr pfx{};
        return ipv6::parse_ipv6_prefix64(word, pfx);
    }
    if (list == kPvcArg) {
        uint8_t vpi = 0;
        uint16_t vci = 0;
        return parse_pvc_arg(word, vpi, vci);
    }
    if (list == kLength) return numeric(word, 0, 255);
    if (list == kCount) return numeric(word, 1, 20);
    if (list == kMargin) return numeric(word, 0, 12);
    if (list == kTddTimeout) return numeric(word, 50, 500);
    if (list == kToneOrAll || list == kToneIdx) return numeric(word, 2, 29);
    if (list == kInterval) return numeric(word, 100, 2000);
    return false;
}

// Return legal continuations for a prefix of already resolved words. Execution,
// contextual help and Tab all walk this grammar before invoking a handler.
Choices show_choices(const char* const* t, size_t n, bool user, bool is_master) {
    if (!n) {
        if (user) return is_master ? Choices(kUserShowMaster) : Choices(kUserShowSlave);
        return is_master ? Choices(kShowSubCmdsMaster) : Choices(kShowSubCmdsSlave);
    }
    const char* cmd = t[0];
    if (iequals(cmd, "running-config")) {
        if (n == 1) return {kRunning, true};
        if (n == 2 && iequals(t[1], "interface")) {
            Choices c = is_master ? Choices(kInterfaceSubCmdsMaster) : Choices(kInterfaceSubCmdsSlave);
            c.interfaces = true;
            return c;
        }
        if (n == 3 && (iequals(t[2], "dsl") || iequals(t[2], "wlan") ||
                       (!is_master && iequals(t[2], "lan")))) return kNumber;
    } else if (iequals(cmd, "interfaces")) {
        if (n == 1) {
            Choices c = is_master ? Choices(kShowIfSubCmdsMaster, true) : Choices(kShowIfSubCmdsSlave, true);
            c.interfaces = true;
            return c;
        }
        if (n == 2 && (iequals(t[1], "dsl") || iequals(t[1], "wlan") ||
                       (!is_master && (iequals(t[1], "lan") || iequals(t[1], "usb"))))) return kNumber;
        if (n == 2 && !is_master && iequals(t[1], "Lan0")) return {kBriefOptCmds, true};
        if (n == 3 && !is_master && iequals(t[1], "lan") && iequals(t[2], "0")) return {kBriefOptCmds, true};
        if ((n == 2 && (iequals(t[1], "DSL0") || iequals(t[1], "Wlan0") ||
                        (!is_master && iequals(t[1], "Usb0")))) ||
            (n == 3 && iequals(t[2], "0"))) return {kShowIfDslOptCmds, true};
    } else if (iequals(cmd, "dsl")) {
        if (n == 1) return kShowDslSubCmds;
        if (iequals(t[1], "interface")) {
            if (n == 2) {
                Choices c(kInterfaceDslOnly, true);
                c.interfaces = true;
                return c;
            }
            if (n == 3 && iequals(t[2], "dsl")) return kNumber;
            return {};
        }
        if (n == 2) return iequals(t[1], "scope") ? Choices(kScope, true) : Choices(kBriefOptCmds, true);
    } else if (iequals(cmd, "atm")) {
        if (n == 1) return kShowAtmSubCmds;
    } else if (iequals(cmd, "pppoe")) {
        if (n == 1) return kShowPppoeSubCmds;
    } else if (iequals(cmd, "ip")) {
        if (n == 1) return is_master ? Choices(kShowIpSubCmds) : Choices(kShowIpSubCmdsSlave);
        if (n == 2 && iequals(t[1], "interface")) return kShowIpIfSubCmds;
        if (n == 2 && iequals(t[1], "nat")) return kShowIpNatSubCmds;
        if (!is_master && n == 2 && iequals(t[1], "dhcp")) return kShowIpDhcpSubCmds;
    } else if (iequals(cmd, "ipv6")) {
        if (n == 1) return is_master ? Choices(kShowIpv6SubCmdsMaster) : Choices(kShowIpv6SubCmdsSlave);
        if (n == 2 && iequals(t[1], "interface")) return {kShowIpv6IfSubCmds, true};
        if (is_master && n == 2 && iequals(t[1], "nat")) return kShowIpv6NatSubCmds;
    } else if (n == 1) {
        if (iequals(cmd, "logging")) return {kShowLogSubCmds, true};
        if (iequals(cmd, "version") || iequals(cmd, "messages") || iequals(cmd, "startup-config"))
            return {kBriefOptCmds, true};
    }
    return {};
}

Choices exec_choices(const char* const* t, size_t n, Mode mode, bool is_master) {
    if (!n) {
        if (mode == Mode::User) return is_master ? Choices(kUserCmdsMaster) : Choices(kUserCmdsSlave);
        if (mode == Mode::Exec) return is_master ? Choices(kExecCmdsMaster) : Choices(kExecCmdsSlave);
        return is_master ? Choices(kDoMaster) : Choices(kDoSlave);
    }
    const char* cmd = t[0];
    if (iequals(cmd, "show")) {
        if (iequals(t[n-1], "|")) return kFilters;
        if (n >= 2 && iequals(t[n-2], "|")) return kPattern;
        Choices c = show_choices(t + 1, n - 1, mode == Mode::User, is_master);
        c.pipe = c.complete;
        return c;
    }
    if (iequals(cmd, "ping")) {
        if (n == 1) return kPingTarget;
        if (iequals(t[1], "ipv6")) {
            if (n == 2) return kIpv6Arg;
            if (n == 3) return {kPingRepeat, true};
            if (n == 4 && iequals(t[3], "repeat")) return kCount;
            return {};
        }
        if (n == 2) return {kPingRepeat, true};
        if (n == 3 && iequals(t[2], "repeat")) return kCount;
        return {};
    }
    if (n == 1) {
        if (iequals(cmd, "terminal")) return kTerminalSubCmds;
        if (iequals(cmd, "copy")) return kCopySubCmds;
        if (iequals(cmd, "erase")) return kEraseSubCmds;
        if (iequals(cmd, "clear")) return is_master ? Choices(kClearSubCmdsMaster) : Choices(kClearSubCmdsSlave);
        if (iequals(cmd, "configure")) return {kConfigureSubCmds, true};
        if (iequals(cmd, "monitor")) return {kMonitorSubCmds, true};
        if (iequals(cmd, "write")) return {kWriteSubCmds, true};
        if (iequals(cmd, "test")) return kTestSubCmds;
        if (iequals(cmd, "send")) return kMessage;
    }
    if (n == 2) {
        if (iequals(cmd, "copy")) return kCopyDstCmds;
        if (iequals(cmd, "clear") && iequals(t[1], "pppoe")) return kClearPppoeSubCmds;
        if (iequals(cmd, "terminal") && iequals(t[1], "length")) return kLength;
        if (iequals(cmd, "terminal") && iequals(t[1], "no")) return kMonitor;
        if (iequals(cmd, "test") && iequals(t[1], "bandwidth")) return {kTestBwSubCmds, true};
        if (iequals(cmd, "test") && iequals(t[1], "dsl")) return kProbe;
    }
    if (n == 3 && iequals(cmd, "test") && iequals(t[1], "dsl")) return {kCount, true};
    return {};
}

Choices choices(Mode mode, NodeRole role, OperatingMode op_mode, IfTarget config_if,
                const char* const* t, size_t n) {
    const bool is_master = (role != NodeRole::Slave);
    if (mode == Mode::Exec || mode == Mode::User) return exec_choices(t, n, mode, is_master);
    if (!n) {
        if (mode == Mode::ConfigIf) {
            if (config_if == IfTarget::Wlan0) {
                return is_master ? Choices(kConfigIfWlanCmds) : Choices(kConfigIfWlanCmdsSlave);
            }
            if (!is_master && config_if == IfTarget::Lan0) {
                return kConfigIfLanCmdsSlave;
            }
            return is_master ? Choices(kConfigIfDslCmdsMaster) : Choices(kConfigIfCmdsSlave);
        }
        return is_master ? Choices(kConfigCmdsMaster) : Choices(kConfigCmdsSlave);
    }
    if (iequals(t[0], "do")) return exec_choices(t + 1, n - 1, mode, is_master);
    if (iequals(t[0], "interface")) {
        if (n == 1) {
            Choices c = is_master ? Choices(kInterfaceSubCmdsMaster) : Choices(kInterfaceSubCmdsSlave);
            c.interfaces = true;
            return c;
        }
        if (n == 2 && (iequals(t[1], "dsl") || iequals(t[1], "wlan") ||
                       (!is_master && iequals(t[1], "lan")))) return kNumber;
        return {};
    }
    if (n == 1 && iequals(t[0], "hostname")) return kHost;
    if (is_master && iequals(t[0], "username")) {
        if (n == 1) return kUserArg;
        if (n == 2) return kPasswordKw;
        if (n == 3 && iequals(t[2], "password")) return kPassArg;
        return {};
    }
    const bool neg = iequals(t[0], "no");
    if (neg) {
        if (n == 1) {
            if (mode == Mode::ConfigIf) {
                if (config_if == IfTarget::Wlan0) {
                    return is_master ? Choices(kConfigIfWlanNoCmds) : Choices(kConfigIfWlanNoCmdsSlave);
                }
                if (!is_master && config_if == IfTarget::Lan0) {
                    return kConfigIfLanNoCmdsSlave;
                }
                return is_master ? Choices(kConfigIfDslNoCmdsMaster) : Choices(kConfigIfNoCmdsSlave);
            }
            return is_master ? Choices(kConfigNoCmdsMaster) : Choices(kConfigNoCmdsSlave);
        }
        ++t;
        --n;
    }
    if (neg && is_master && iequals(t[0], "username")) {
        if (n == 1) return kUserArg;
        return {};
    }
    if (mode == Mode::ConfigIf && config_if == IfTarget::Wlan0) {
        if (!neg && n == 1 && iequals(t[0], "ssid")) return kSsidArg;
        if (!neg && n == 1 && iequals(t[0], "wpa-psk")) return kWpaPskArg;
        return {};
    }
    if (mode == Mode::ConfigIf && !is_master && config_if == IfTarget::Lan0) {
        if (iequals(t[0], "ip")) {
            if (n == 1) return kLanIpSubCmds;
            if (!neg && n == 2 && iequals(t[1], "address")) return kIpv4Arg;
        }
        return {};
    }
    if (mode == Mode::ConfigIf && config_if == IfTarget::Dsl0) {
        if (!neg && n == 1 && iequals(t[0], "pvc")) return kPvcArg;
        if (!neg && n == 1 && iequals(t[0], "encapsulation")) return kEncapSubCmds;
        if (iequals(t[0], "ipv6")) {
            if (is_master) {
                if (n == 1) return kIpv6IfSubCmdsMaster;
                if (!neg && n == 2 && iequals(t[1], "mode")) return kIpv6ModeSubCmds;
                if (!neg && n == 2 && iequals(t[1], "prefix")) return kIpv6PrefixArg;
            } else {
                if (n == 1) return kIpv6IfSubCmdsSlave;
            }
            return {};
        }
        if (iequals(t[0], "pppoe")) {
            if (neg) return {};
            if (is_master) {
                if (n == 1) return kPppoeIfSubCmds;
                if (n == 2 && (iequals(t[1], "local-ip") || iequals(t[1], "peer-ip"))) return kIpv4Arg;
            } else {
                if (n == 1) return kPppoeIfSubCmdsSlave;
                if (n == 2 && iequals(t[1], "username")) return kUserArg;
                if (n == 3 && iequals(t[1], "username")) return kPasswordKw;
                if (n == 4 && iequals(t[1], "username") && iequals(t[3], "password")) return kPassArg;
            }
            return {};
        }
    }
    if (iequals(t[0], "dsl")) {
        if (n == 1) {
            if (neg) {
                if (op_mode == OperatingMode::Spldsl && is_master) return kConfigIfNoDslSpldslMaster;
                if (op_mode == OperatingMode::Spldsl || op_mode == OperatingMode::Auto) return kConfigIfNoDslSlave;
                return kConfigIfNoDslBasic;
            }
            if (op_mode == OperatingMode::Css) return kDslSubCmdsCss;
            if (op_mode == OperatingMode::Spldsl) {
                return is_master ? Choices(kDslSubCmdsSpldslMaster) : Choices(kDslSubCmdsSpldslSlave);
            }
            if (op_mode == OperatingMode::Auto && !is_master) return kDslSubCmdsAutoSlave;
            return kDslSubCmdsGlite;
        }
        if (neg) {
            if (n == 2 && iequals(t[1], "tone") && op_mode == OperatingMode::Spldsl && is_master) return kToneIdx;
            return {};
        }
        if (n == 2) {
            if (iequals(t[1], "operating-mode")) {
                return is_master ? Choices(kOpModeMaster) : Choices(kOpModeSlave);
            }
            if (iequals(t[1], "max-modulation")) {
                return (op_mode == OperatingMode::Spldsl) ? Choices(kModSpldsl) : Choices(kModGlite);
            }
            if (iequals(t[1], "target-snr-margin")) return kMargin;
            if (iequals(t[1], "stats-interval")) return kInterval;
            if (iequals(t[1], "tdd-timeout")) return kTddTimeout;
            if (iequals(t[1], "tone")) return kToneOrAll;
            if (iequals(t[1], "tone-range")) return kToneIdx;
        }
        if (n == 3 && iequals(t[1], "tone-range")) return kToneIdx;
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

    bool parse(Mode mode, NodeRole role, OperatingMode op_mode, IfTarget config_if, char* buf, bool help) {
        const bool is_master = (role != NodeRole::Slave);
        char* p = buf;
        for (;;) {
            next = choices(mode, role, op_mode, config_if, words, size);
            while (*p == ' ' || *p == '\t') ++p;
            offset = p - buf;
            if (!*p) return true;
            if (size == sizeof(words) / sizeof(words[0])) return false;
            char* word = p;
            if (next.items == kMessage || next.items == kPattern ||
                next.items == kSsidArg || next.items == kWpaPskArg) {
                const size_t slen = std::strlen(p);
                if (next.items == kMessage && slen > kMaxTextPayload) return false;
                if (next.items == kSsidArg && (slen == 0 || slen > kMaxWifiSsidLen)) return false;
                if (next.items == kWpaPskArg && (slen < 8 || slen > 63)) return false;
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
                const bool dsl_only = (next.items == kInterfaceDslOnly);
                const bool allow_wlan = !dsl_only;
                const bool allow_lan = !dsl_only && !is_master;
                const bool allow_usb = !dsl_only && !is_master && (next.items == kShowIfSubCmdsSlave);
                size_t used = 0;
                const char* token = word;
                int kind = parse_iface_name(&token, 1, used, allow_wlan, allow_lan, allow_usb);
                if (kind) {
                    const bool full = word[std::strlen(word)-1] == '0';
                    if (kind == 1) words[size++] = full ? "DSL0" : "dsl";
                    else if (kind == 2) words[size++] = full ? "Wlan0" : "wlan";
                    else if (kind == 3) words[size++] = full ? "Lan0" : "lan";
                    else words[size++] = full ? "Usb0" : "usb";
                    continue;
                }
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
    if (p.parse(cli_mode_, dsl_cfg_.role, dsl_cfg_.operating_mode, config_if_, copy, true)) {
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
    if (!p.parse(cli_mode_, dsl_cfg_.role, dsl_cfg_.operating_mode, config_if_, copy, true) || !*p.partial) return;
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
    if (!parsed.parse(cli_mode_, dsl_cfg_.role, dsl_cfg_.operating_mode, config_if_, copy, false)) {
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
        if (iequals(t[i], "interface") || iequals(t[i], "hostname") || iequals(t[i], "username")) {
            cli_mode_ = CliMode::Config;
        }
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
    if (net_ops_.clear_net_counters) {
        net_ops_.clear_net_counters(net_ops_.user);
    }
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
    PersistedConfig snap = make_persisted_state();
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
    if (iequals(cmd, "ping")) {
        const bool explicit_v6 = (ntoks >= 3 && iequals(toks[1], "ipv6"));
        const char* addr_tok = explicit_v6 ? toks[2] : toks[1];
        const size_t rep_idx = explicit_v6 ? 3 : 2;
        uint8_t count = (ntoks >= rep_idx + 2 && iequals(toks[rep_idx], "repeat"))
                            ? static_cast<uint8_t>(std::atoi(toks[rep_idx + 1]))
                            : 5;
        if (explicit_v6) {
            ipv6::Ipv6Addr dst6{};
            if (!ipv6::parse_ipv6(addr_tok, dst6) || dst6.is_zero()) {
                write_str("% Invalid IPv6 address.\r\n");
                return;
            }
            cli_start_ipv6_ping(dst6, count, now_us);
            return;
        }
        uint32_t dst_ip = 0;
        if (dslam::parse_ipv4(addr_tok, dst_ip)) {
            if (dst_ip == 0) {
                write_str("% Invalid IPv4 address.\r\n");
                return;
            }
            cli_start_ip_ping(dst_ip, count, now_us);
            return;
        }
        ipv6::Ipv6Addr dst6{};
        if (ipv6::parse_ipv6(addr_tok, dst6) && !dst6.is_zero()) {
            cli_start_ipv6_ping(dst6, count, now_us);
            return;
        }
        write_str("% Invalid IP address.\r\n");
        return;
    }
    if (iequals(cmd, "reload")) {
        if (!reboot_fn_) { write_str("% Hardware reboot is not available on this target.\r\n"); return; }
        if (saved_crc_ != make_persisted_state().crc32) {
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
        } else if (std::strcmp(sub, "pppoe") == 0) {
            if (net_ops_.clear_pppoe_session) {
                net_ops_.clear_pppoe_session(now_us, net_ops_.user);
                write_str("PPPoE session cleared.\r\n");
            } else {
                write_str("% PPPoE service is not active on this target.\r\n");
            }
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
            if (iequals(t[1], "wlan") || iequals(t[1], "Wlan0")) {
                config_if_ = ConfigIfTarget::Wlan0;
            } else if (default_role_ == NodeRole::Slave &&
                       (iequals(t[1], "lan") || iequals(t[1], "Lan0"))) {
                config_if_ = ConfigIfTarget::Lan0;
            } else {
                config_if_ = ConfigIfTarget::Dsl0;
            }
            cli_mode_ = CliMode::ConfigIf;
        } else if (iequals(cmd, "username") && default_role_ != NodeRole::Slave) {
            if (neg) {
                bool removed = false;
                for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
                    if (dslam_cfg_.accounts[i].active() &&
                        std::strcmp(dslam_cfg_.accounts[i].username, t[1]) == 0) {
                        dslam_cfg_.accounts[i] = dslam::PppAccount{};
                        removed = true;
                        break;
                    }
                }
                if (!removed) {
                    write_fmt("%% User '%s' not found.\r\n", t[1]);
                    return;
                }
            } else {
                int slot = -1;
                for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
                    if (dslam_cfg_.accounts[i].active() &&
                        std::strcmp(dslam_cfg_.accounts[i].username, t[1]) == 0) {
                        slot = static_cast<int>(i);
                        break;
                    }
                    if (!dslam_cfg_.accounts[i].active() && slot < 0) {
                        slot = static_cast<int>(i);
                    }
                }
                if (slot < 0) {
                    write_fmt("%% Maximum %u PPPoE accounts reached.\r\n",
                              static_cast<unsigned>(dslam::kMaxPppAccounts));
                    return;
                }
                std::snprintf(dslam_cfg_.accounts[slot].username,
                              sizeof(dslam_cfg_.accounts[slot].username), "%s", t[1]);
                std::snprintf(dslam_cfg_.accounts[slot].password,
                              sizeof(dslam_cfg_.accounts[slot].password), "%s", t[3]);
            }
            if (net_ops_.apply_dslam_config) {
                net_ops_.apply_dslam_config(dslam_cfg_, net_ops_.user);
            }
            add_log(now_us, "PPPoE account %s %s", t[1], neg ? "removed" : "updated");
        }
        return;
    }

    if (config_if_ == ConfigIfTarget::Wlan0) {
        const WifiConfig prev_wifi = wifi_cfg_;
        if (iequals(cmd, "shutdown")) {
            wifi_cfg_.admin_up = neg;
        } else if (iequals(cmd, "default")) {
            wifi_cfg_ = WifiConfig{};
            if (default_role_ == NodeRole::Slave) {
                wifi_cfg_.admin_up = true;
                std::snprintf(wifi_cfg_.ssid, sizeof(wifi_cfg_.ssid), "SPLDSL-CPE");
                std::snprintf(wifi_cfg_.psk, sizeof(wifi_cfg_.psk), "spldsl1234");
            }
        } else if (iequals(cmd, "ssid")) {
            if (neg) {
                wifi_cfg_.ssid[0] = '\0';
            } else {
                std::snprintf(wifi_cfg_.ssid, sizeof(wifi_cfg_.ssid), "%s", t[1]);
            }
        } else if (iequals(cmd, "wpa-psk")) {
            if (neg) {
                wifi_cfg_.psk[0] = '\0';
            } else {
                std::snprintf(wifi_cfg_.psk, sizeof(wifi_cfg_.psk), "%s", t[1]);
            }
        } else {
            write_str("% Invalid input\r\n");
            return;
        }
        if (net_ops_.apply_wifi_config && !net_ops_.apply_wifi_config(wifi_cfg_, net_ops_.user)) {
            wifi_cfg_ = prev_wifi;
            write_str("% Unable to apply Wlan0 configuration.\r\n");
            return;
        }
        add_log(now_us, "Wlan0 configuration updated");
        return;
    }

    if (config_if_ == ConfigIfTarget::Lan0 && default_role_ == NodeRole::Slave) {
        cpe::CpeConfig next_c = cpe_cfg_;
        if (iequals(cmd, "default") || (neg && iequals(cmd, "ip"))) {
            next_c.lan_ip = cpe::kDefaultLanIp;
        } else if (iequals(cmd, "ip") && n >= 3 && iequals(t[1], "address")) {
            uint32_t ip = 0;
            if (!dslam::parse_ipv4(t[2], ip) || !valid_unicast_ipv4(ip) ||
                (ip & 0xFFu) == 0 || (ip & 0xFFu) == 255) {
                write_str("% Invalid host IPv4 address for Lan0 /24.\r\n");
                return;
            }
            next_c.lan_ip = ip;
        } else {
            write_str("% Invalid input\r\n");
            return;
        }
        cpe_cfg_ = next_c;
        if (net_ops_.apply_cpe_config) {
            net_ops_.apply_cpe_config(cpe_cfg_, net_ops_.user);
        }
        add_log(now_us, "Lan0 IPv4 configuration updated");
        return;
    }

    if (iequals(cmd, "ipv6")) {
        if (default_role_ != NodeRole::Slave) {
            dslam::DslamConfig next_d = dslam_cfg_;
            if (iequals(t[1], "enable")) {
                if (neg) {
                    next_d.ipv6_mode = ipv6::Ipv6Mode::Disabled;
                } else if (next_d.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
                    next_d.ipv6_mode = ipv6::Ipv6Mode::NdpProxy;
                }
            } else if (iequals(t[1], "mode")) {
                if (neg || iequals(t[2], "ndp-proxy")) next_d.ipv6_mode = ipv6::Ipv6Mode::NdpProxy;
                else if (iequals(t[2], "nat66")) next_d.ipv6_mode = ipv6::Ipv6Mode::Nat66;
                else if (iequals(t[2], "ula-only")) next_d.ipv6_mode = ipv6::Ipv6Mode::UlaOnly;
                else {
                    write_str("% Invalid IPv6 mode.\r\n");
                    return;
                }
            } else if (iequals(t[1], "prefix")) {
                if (neg) {
                    next_d.ipv6_ula_prefix = ipv6::kDefaultUlaPrefix;
                } else {
                    ipv6::Ipv6Addr pfx{};
                    if (!ipv6::parse_ipv6_prefix64(t[2], pfx)) {
                        write_str("% Invalid IPv6 /64 unicast prefix.\r\n");
                        return;
                    }
                    next_d.ipv6_ula_prefix = pfx;
                }
            }
            dslam_cfg_ = next_d;
            if (net_ops_.apply_dslam_config) {
                net_ops_.apply_dslam_config(dslam_cfg_, net_ops_.user);
            }
        } else {
            cpe::CpeConfig next_c = cpe_cfg_;
            if (iequals(t[1], "enable")) {
                next_c.ipv6_enabled = !neg;
            }
            cpe_cfg_ = next_c;
            if (net_ops_.apply_cpe_config) {
                net_ops_.apply_cpe_config(cpe_cfg_, net_ops_.user);
            }
        }
        add_log(now_us, "DSL0 IPv6 configuration updated");
        return;
    }

    if (iequals(cmd, "pvc") || iequals(cmd, "encapsulation") || iequals(cmd, "pppoe")) {
        if (default_role_ != NodeRole::Slave) {
            dslam::DslamConfig next_d = dslam_cfg_;
            if (iequals(cmd, "pvc")) {
                if (neg) {
                    next_d.vpi = 8;
                    next_d.vci = 35;
                } else {
                    uint8_t vpi = 0;
                    uint16_t vci = 0;
                    if (!parse_pvc_arg(t[1], vpi, vci)) {
                        write_str("% Invalid PVC (use <vpi 0-255>/<vci 32-65535>).\r\n");
                        return;
                    }
                    next_d.vpi = vpi;
                    next_d.vci = vci;
                }
            } else if (iequals(cmd, "encapsulation")) {
                if (neg || iequals(t[1], "auto")) next_d.encap = dslam::AtmEncap::Auto;
                else if (iequals(t[1], "llc-snap")) next_d.encap = dslam::AtmEncap::LlcSnap;
                else if (iequals(t[1], "vc-mux")) next_d.encap = dslam::AtmEncap::VcMux;
                else {
                    write_str("% Invalid encapsulation.\r\n");
                    return;
                }
            } else if (iequals(cmd, "pppoe")) {
                if (neg) {
                    next_d.local_ip = dslam::kDefaultLocalIp;
                    next_d.peer_ip = dslam::kDefaultPeerIp;
                } else {
                    uint32_t ip = 0;
                    if (!dslam::parse_ipv4(t[2], ip) || !valid_unicast_ipv4(ip)) {
                        write_str("% Invalid unicast IPv4 address.\r\n");
                        return;
                    }
                    if (iequals(t[1], "local-ip")) next_d.local_ip = ip;
                    else if (iequals(t[1], "peer-ip")) next_d.peer_ip = ip;
                    if (next_d.local_ip == next_d.peer_ip) {
                        write_str("% PPPoE local-ip and peer-ip must be different.\r\n");
                        return;
                    }
                }
            }
            dslam_cfg_ = next_d;
            if (net_ops_.apply_dslam_config) {
                net_ops_.apply_dslam_config(dslam_cfg_, net_ops_.user);
            }
        } else {
            cpe::CpeConfig next_c = cpe_cfg_;
            if (iequals(cmd, "pvc")) {
                if (neg) {
                    next_c.vpi = 8;
                    next_c.vci = 35;
                } else {
                    uint8_t vpi = 0;
                    uint16_t vci = 0;
                    if (!parse_pvc_arg(t[1], vpi, vci)) {
                        write_str("% Invalid PVC (use <vpi 0-255>/<vci 32-65535>).\r\n");
                        return;
                    }
                    next_c.vpi = vpi;
                    next_c.vci = vci;
                }
            } else if (iequals(cmd, "encapsulation")) {
                if (neg || iequals(t[1], "auto")) next_c.encap = dslam::AtmEncap::Auto;
                else if (iequals(t[1], "llc-snap")) next_c.encap = dslam::AtmEncap::LlcSnap;
                else if (iequals(t[1], "vc-mux")) next_c.encap = dslam::AtmEncap::VcMux;
                else {
                    write_str("% Invalid encapsulation.\r\n");
                    return;
                }
            } else if (iequals(cmd, "pppoe")) {
                if (neg) {
                    std::snprintf(next_c.username, sizeof(next_c.username), "%s", dslam::kDefaultPppUser);
                    std::snprintf(next_c.password, sizeof(next_c.password), "%s", dslam::kDefaultPppPass);
                } else {
                    std::snprintf(next_c.username, sizeof(next_c.username), "%s", t[2]);
                    std::snprintf(next_c.password, sizeof(next_c.password), "%s", t[4]);
                }
            }
            cpe_cfg_ = next_c;
            if (net_ops_.apply_cpe_config) {
                net_ops_.apply_cpe_config(cpe_cfg_, net_ops_.user);
            }
        }
        add_log(now_us, "DSL0 PVC/PPPoE configuration updated");
        return;
    }

    const ModemConfig previous = dsl_cfg_;
    const OperatingMode default_op = (default_role_ == NodeRole::Slave)
                                         ? OperatingMode::Auto
                                         : OperatingMode::Glite;
    if (iequals(cmd, "shutdown")) {
        dsl_cfg_.admin_up = neg;
    } else if (iequals(cmd, "default")) {
        dsl_cfg_ = ModemConfig{};
        dsl_cfg_.role = default_role_;
        dsl_cfg_.operating_mode = default_op;
        dsl_cfg_.phy_mode = PhyMode::Dmt;
        if (default_role_ != NodeRole::Slave) {
            dslam_cfg_.vpi = 8;
            dslam_cfg_.vci = 35;
            dslam_cfg_.encap = dslam::AtmEncap::Auto;
            dslam_cfg_.local_ip = dslam::kDefaultLocalIp;
            dslam_cfg_.peer_ip = dslam::kDefaultPeerIp;
            dslam_cfg_.ipv6_mode = ipv6::Ipv6Mode::NdpProxy;
            dslam_cfg_.ipv6_ula_prefix = ipv6::kDefaultUlaPrefix;
            if (net_ops_.apply_dslam_config) {
                net_ops_.apply_dslam_config(dslam_cfg_, net_ops_.user);
            }
        } else {
            cpe_cfg_.vpi = 8;
            cpe_cfg_.vci = 35;
            cpe_cfg_.encap = dslam::AtmEncap::Auto;
            cpe_cfg_.ipv6_enabled = true;
            std::snprintf(cpe_cfg_.username, sizeof(cpe_cfg_.username), "%s", dslam::kDefaultPppUser);
            std::snprintf(cpe_cfg_.password, sizeof(cpe_cfg_.password), "%s", dslam::kDefaultPppPass);
            if (net_ops_.apply_cpe_config) {
                net_ops_.apply_cpe_config(cpe_cfg_, net_ops_.user);
            }
        }
    } else {
        const char* sub = t[1];
        if (iequals(sub, "operating-mode")) {
            if (neg) {
                dsl_cfg_.operating_mode = default_op;
            } else if (iequals(t[2], "glite")) {
                dsl_cfg_.operating_mode = OperatingMode::Glite;
            } else if (iequals(t[2], "spldsl")) {
                dsl_cfg_.operating_mode = OperatingMode::Spldsl;
            } else if (iequals(t[2], "css")) {
                dsl_cfg_.operating_mode = OperatingMode::Css;
            } else if (iequals(t[2], "auto") && default_role_ == NodeRole::Slave) {
                dsl_cfg_.operating_mode = OperatingMode::Auto;
            } else {
                write_str("% Invalid input\r\n");
                return;
            }
            if (dsl_cfg_.operating_mode == OperatingMode::Css) {
                dsl_cfg_.phy_mode = PhyMode::Css;
            } else {
                dsl_cfg_.phy_mode = PhyMode::Dmt;
            }
            if (dsl_cfg_.operating_mode == OperatingMode::Glite && dsl_cfg_.max_mod_bits < 2) {
                dsl_cfg_.max_mod_bits = 2;
            } else if (dsl_cfg_.operating_mode == OperatingMode::Spldsl && dsl_cfg_.max_mod_bits > 6) {
                dsl_cfg_.max_mod_bits = 6;
            }
        } else if (iequals(sub, "target-snr-margin")) {
            dsl_cfg_.snr_margin_db = static_cast<uint8_t>(std::atoi(t[2]));
        } else if (iequals(sub, "max-modulation")) {
            dsl_cfg_.max_mod_bits = parse_mod_cli_bits(t[2]);
        } else if (iequals(sub, "stats-interval")) {
            dsl_cfg_.stats_interval_us = static_cast<uint32_t>(std::atoi(t[2])) * 1000u;
        } else if (iequals(sub, "sra")) {
            dsl_cfg_.sra_enabled = !neg;
        } else if (iequals(sub, "tdd-timeout")) {
            dsl_cfg_.tdd_slot_us = static_cast<uint32_t>(std::atoi(t[2])) * 1000u;
        } else if (iequals(sub, "tone")) {
            if (iequals(t[2], "all")) {
                dsl_cfg_.tone_mask = kDefaultToneMask;
            } else {
                int k = std::atoi(t[2]);
                if (k == static_cast<int>(kDmtPilotToneA) || k == static_cast<int>(kDmtPilotToneB)) {
                    write_str("% Pilot tones (8 and 24) cannot be masked.\r\n");
                    return;
                }
                uint32_t bit = 1u << static_cast<unsigned>(k);
                if (neg) dsl_cfg_.tone_mask &= ~bit;
                else dsl_cfg_.tone_mask |= bit;
                dsl_cfg_.tone_mask &= kDefaultToneMask;
            }
        } else if (iequals(sub, "tone-range")) {
            int first = std::atoi(t[2]);
            int last = std::atoi(t[3]);
            if (first > last) {
                write_str("% First tone must be <= last tone.\r\n");
                return;
            }
            uint32_t mask = 0;
            for (int k = first; k <= last; ++k) mask |= (1u << static_cast<unsigned>(k));
            dsl_cfg_.tone_mask = mask & kDefaultToneMask;
        } else {
            write_str("% Invalid input\r\n");
            return;
        }
    }
    if (!action_apply_config(now_us, "DSL0 configuration updated")) {
        dsl_cfg_ = previous;
        write_str("% Unable to queue DSL0 configuration. Change discarded.\r\n");
    } else if (dsl_cfg_.operating_mode != previous.operating_mode) {
        add_log(now_us, "Operating mode set to %s", operating_mode_cli_name(dsl_cfg_.operating_mode));
        cli_async_notify("%%DSL-5-MODE: dsl 0 operating-mode changed to %s; switching transceiver",
                         operating_mode_cli_name(dsl_cfg_.operating_mode));
    } else if ((dsl_cfg_.operating_mode == OperatingMode::Glite ||
                (has_stats_ && phy_.active_mode == OperatingMode::Glite)) &&
               ((dsl_cfg_.snr_margin_db != previous.snr_margin_db) ||
                (dsl_cfg_.max_mod_bits != previous.max_mod_bits))) {
        add_log(now_us, "Line profile change applied; dsl 0 retraining");
        cli_async_notify("%%DSL-5-PROFILE: line profile changed; dsl 0 retraining to apply");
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
    const OperatingMode active_mode = has_stats_
                                          ? phy_.active_mode
                                          : (dsl_cfg_.operating_mode == OperatingMode::Auto
                                                 ? OperatingMode::Glite
                                                 : dsl_cfg_.operating_mode);
    const bool is_glite = (active_mode == OperatingMode::Glite);
    const bool is_css = (active_mode == OperatingMode::Css);

    if (std::strcmp(sub, "version") == 0) {
        char up[16];
        format_uptime(static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL), up, sizeof(up));
        bool brief = (ntoks >= 2 && iequals(toks[1], "brief"));
        if (brief) {
            write_fmt("SPLDSL " SPLDSL_BUILD_VERSION " | %s (%s) | %s | up %s | %u tones | %s\r\n",
                      hostname_, role_name(dsl_cfg_.role),
                      operating_mode_cli_name(active_mode), up,
                      static_cast<unsigned>(raw_stats_.active_tones),
                      is_css ? "CSS-SF4" : modulation_name(raw_stats_.max_mod_bits));
            return;
        }
        write_fmt("SPLDSL Firmware " SPLDSL_BUILD_VERSION " (Multi-Mode G.lite / SPLDSL / CSS)\r\n"
                  "  Hostname     : %s (default: %s)\r\n"
                  "  Node Role    : %s (fixed at build time)\r\n"
                  "  Uptime       : %s\r\n"
                  "  Config Mode  : %s (Active: %s)\r\n"
                  "  G.lite PHY   : ITU-T G.994.1 A43 + G.992.2 Annex A FDD DMT (4312.5 Hz, 2..8 b/t)\r\n"
                  "  SPLDSL PHY   : 250 kHz TDD-DMT (26 data tones, 3906.25 Hz, 1..6 b/t) / CSS-SF4\r\n"
                  "  Console      : USB CDC-ACM (Cisco IOS-like CLI)\r\n",
                  hostname_, default_node_name_, role_name(dsl_cfg_.role), up,
                  operating_mode_cli_name(dsl_cfg_.operating_mode),
                  operating_mode_display_name(active_mode));
        return;
    }

    if (std::strcmp(sub, "interfaces") == 0) {
        const bool is_master = (default_role_ != NodeRole::Slave);
        size_t idx = 1;
        size_t consumed = 0;
        int iface_kind = parse_iface_name(toks + idx, ntoks - idx, consumed, true, !is_master, !is_master);
        if (iface_kind != 0) {
            idx += consumed;
        }
        const bool brief = idx < ntoks && iequals(toks[idx], "brief");
        const bool counters = idx < ntoks && iequals(toks[idx], "counters");

        if (iface_kind == 2) {
            cli_print_wlan_status(brief, counters);
            return;
        }
        if (iface_kind == 3 && !is_master) {
            cli_print_lan_status(brief);
            return;
        }
        if (iface_kind == 4 && !is_master) {
            cli_print_usb_status(brief, counters);
            return;
        }

        if (brief) {
            write_str("Interface  Role    Status      State     TX-Rate   RX-Rate   SNR     Atten   Mode\r\n");
            char tx_k[16], rx_k[16], snr[16], atten[16];
            fmt1(tx_k, sizeof(tx_k), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f);
            fmt1(rx_k, sizeof(rx_k), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
            fmt1(snr, sizeof(snr), s.snr_db);
            fmt1(atten, sizeof(atten), s.attenuation_db);
            const char* admin_s = !dsl_cfg_.admin_up ? "admin-down" : (linked ? "up" : "down");
            const char* proto_s = !dsl_cfg_.admin_up ? "down" : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle);
            char mode_col[18];
            if (is_css) {
                std::snprintf(mode_col, sizeof(mode_col), "CSS-SF4");
            } else if (is_glite) {
                if (phy_.rx_num_tones > 0) {
                    std::snprintf(mode_col, sizeof(mode_col), "G.lite %u/%u",
                                  static_cast<unsigned>(raw_stats_.active_tones),
                                  static_cast<unsigned>(phy_.rx_num_tones));
                } else {
                    std::snprintf(mode_col, sizeof(mode_col), "G.lite");
                }
            } else {
                std::snprintf(mode_col, sizeof(mode_col), "SPLDSL %u/26",
                              static_cast<unsigned>(raw_stats_.active_tones));
            }
            write_fmt("%-10s %-7s %-11s %-9s %6sk   %6sk   %5sdB %5sdB %s\r\n",
                      "DSL0", role_name(dsl_cfg_.role), admin_s, proto_s,
                      tx_k, rx_k, snr, atten, mode_col);
            if (iface_kind == 0) {
                cli_print_wlan_status(true, false);
                if (!is_master) {
                    cli_print_usb_status(true, false);
                    cli_print_lan_status(true);
                }
            }
            return;
        }

        if (counters) {
            uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
            uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;
            uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
            uint32_t fec_c = raw_stats_.fec_corrected_total - counter_base_fec_;
            if (is_glite) {
                const bool showtime = has_stats_ && raw_stats_.link_state == LinkState::Showtime;
                write_fmt("DSL0 G.992.2 (G.lite) MAC / PHY Counters:\r\n"
                          "  TX superframes : %lu\r\n"
                          "  RX superframes : %lu\r\n"
                          "  CRC-8 errors   : %lu\r\n"
                          "  RS corrected   : %lu bytes\r\n"
                          "  RS uncorrect.  : %lu codewords\r\n"
                          "  ATM RX cells   : %lu (idle %lu, HEC errors %lu, %s)\r\n"
                          "  Sync misses    : %lu (last drop: %s)\r\n"
                          "  Echo canceller : pre_rms=%lu, post_rms=%lu, hw_drift=%ld\r\n"
                          "  ADC overruns   : %lu\r\n"
                          "  TX DMA stalls  : %lu\r\n"
                          "  RX ring slips  : %lu\r\n"
                          "  Symbol timing  : last_demod=%lu us, worst_demod=%lu us (DMT budget 246 us)\r\n",
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(phy_.g992_crc8_errors - counter_base_phy_.g992_crc8_errors),
                          static_cast<unsigned long>(phy_.g992_rs_corrected - counter_base_phy_.g992_rs_corrected),
                          static_cast<unsigned long>(phy_.g992_rs_uncorrectable - counter_base_phy_.g992_rs_uncorrectable),
                          static_cast<unsigned long>(phy_.g992_atm_rx_cells - counter_base_phy_.g992_atm_rx_cells),
                          static_cast<unsigned long>(phy_.g992_atm_idle_cells - counter_base_phy_.g992_atm_idle_cells),
                          static_cast<unsigned long>(phy_.g992_atm_hec_errors - counter_base_phy_.g992_atm_hec_errors),
                          phy_.g992_atm_sync ? "SYNC" : "HUNT",
                          static_cast<unsigned long>(phy_.g992_rx_sync_fails),
                          g992::drop_reason_name(phy_.g992_drop_reason),
                          static_cast<unsigned long>(phy_.g992_echo_rms_pre),
                          static_cast<unsigned long>(phy_.g992_echo_rms_post),
                          static_cast<long>(phy_.g992_echo_drift_words),
                          static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs),
                          static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls),
                          static_cast<unsigned long>(phy_.rx_slips - counter_base_phy_.rx_slips),
                          static_cast<unsigned long>(phy_.demod_us),
                          static_cast<unsigned long>(phy_.demod_max_us));
                if (!showtime) {
                    write_fmt("  G.994.1 / Init : init=%s g994=%s flags=%lu galf=%lu valid=%lu crc_err=%lu pwr=%lu (c=%lu,%lu,%lu)\r\n",
                              g992::init_state_name(phy_.g992_init_state),
                              g994::state_name(phy_.g994_state),
                              static_cast<unsigned long>(phy_.fail_stages[3] - counter_base_phy_.fail_stages[3]),
                              static_cast<unsigned long>(phy_.fail_stages[4] - counter_base_phy_.fail_stages[4]),
                              static_cast<unsigned long>(phy_.fail_stages[5] - counter_base_phy_.fail_stages[5]),
                              static_cast<unsigned long>(phy_.fail_stages[6] - counter_base_phy_.fail_stages[6]),
                              static_cast<unsigned long>(phy_.g994_pwr[0]),
                              static_cast<unsigned long>(phy_.g994_pwr[1]),
                              static_cast<unsigned long>(phy_.g994_pwr[2]),
                              static_cast<unsigned long>(phy_.g994_pwr[3]));
                }
            } else {
                write_fmt("DSL0 %s MAC / PHY Counters:\r\n"
                          "  TX frames      : %lu\r\n"
                          "  RX frames      : %lu\r\n"
                          "  CRC errors     : %lu\r\n"
                          "  FEC corrected  : %lu bits\r\n"
                          "  ADC overruns   : %lu\r\n"
                          "  TX DMA stalls  : %lu\r\n"
                          "  RX fail stages : sync=%lu hdr=%lu len=%lu crc=%lu trunc=%lu\r\n"
                          "  Burst timing   : last_tx=%lu us, last_demod=%lu us\r\n",
                          operating_mode_display_name(active_mode),
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(crc_e), static_cast<unsigned long>(fec_c),
                          static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs),
                          static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls),
                          static_cast<unsigned long>(phy_.fail_stages[1] - counter_base_phy_.fail_stages[1]),
                          static_cast<unsigned long>(phy_.fail_stages[2] - counter_base_phy_.fail_stages[2]),
                          static_cast<unsigned long>(phy_.fail_stages[3] - counter_base_phy_.fail_stages[3]),
                          static_cast<unsigned long>(phy_.fail_stages[4] - counter_base_phy_.fail_stages[4]),
                          static_cast<unsigned long>(phy_.fail_stages[5] - counter_base_phy_.fail_stages[5]),
                          static_cast<unsigned long>(phy_.tx_dur_us),
                          static_cast<unsigned long>(phy_.demod_us));
            }
            return;
        }

        {
            char snr[16], drift[16], atten[16], len_s[16];
            char tx_k[16], rx_k[16], tx_d[16], dmu[16], err_p[16], pay_s[16];
            fmt1(snr, sizeof(snr), s.snr_db);
            fmt1(drift, sizeof(drift), s.clock_drift_ppm);
            fmt1(atten, sizeof(atten), s.attenuation_db);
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

            write_fmt("DSL0 is %s, line protocol is %s (%s, %s, %s)\r\n",
                      !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down"),
                      dsl_cfg_.admin_up && linked ? "up" : "down",
                      !dsl_cfg_.admin_up ? "down" : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle),
                      role_name(dsl_cfg_.role),
                      operating_mode_display_name(active_mode));

            if (is_glite) {
                char drift_s[24];
                if (s.clock_drift_ppm != 0.0f) std::snprintf(drift_s, sizeof(drift_s), "%s ppm", drift);
                else std::snprintf(drift_s, sizeof(drift_s), "not yet estimated");

                write_fmt("  Operating mode   : %s (active: %s, init: %s)\r\n"
                          "  Line profile     : margin=%udB max-mod=%s\r\n",
                          operating_mode_cli_name(dsl_cfg_.operating_mode),
                          phy_.g992_narrow ? "414 kHz narrowband" : "Annex A full-band",
                          g992::init_state_name(phy_.g992_init_state),
                          static_cast<unsigned>(eff.snr_margin_db),
                          modulation_name(eff.max_mod_bits));
                write_fmt("  Physical layer:\r\n"
                          "    Signal-to-noise  : %s dB        Clock drift    : %s\r\n"
                          "    Est. attenuation : %s dB        Est. length    : %s\r\n"
                          "    Echo canceller   : pre=%lu post=%lu drift=%ld\r\n",
                          snr, drift_s, atten, len_s,
                          static_cast<unsigned long>(phy_.g992_echo_rms_pre),
                          static_cast<unsigned long>(phy_.g992_echo_rms_post),
                          static_cast<long>(phy_.g992_echo_drift_words));
                char band_s[48];
                if (phy_.rx_num_tones > 0 && phy_.rx_fft_n > 0) {
                    std::snprintf(band_s, sizeof(band_s), "T%u-T%u (%u Hz spacing)",
                                  static_cast<unsigned>(phy_.rx_first_tone),
                                  static_cast<unsigned>(static_cast<uint32_t>(phy_.rx_first_tone) +
                                                        phy_.rx_num_tones - 1u),
                                  static_cast<unsigned>(phy_.rx_sample_rate_hz / phy_.rx_fft_n));
                } else {
                    std::snprintf(band_s, sizeof(band_s), "not yet negotiated");
                }
                write_fmt("  Modulation & framing:\r\n"
                          "    RX band          : %s\r\n"
                          "    Loaded tones     : TX %u / RX %u   Max modulation : %s\r\n"
                          "    Negotiated TX/RX : %s / %s kbps (TX K=%u R=%u, RX K=%u R=%u)\r\n"
                          "    Block exchange   : %s ms        RX demod       : %s ms (max %lu us)\r\n",
                          band_s,
                          static_cast<unsigned>(phy_.g992_tx_active_tones),
                          static_cast<unsigned>(raw_stats_.active_tones),
                          modulation_name(raw_stats_.max_mod_bits),
                          tx_k, rx_k,
                          static_cast<unsigned>(phy_.g992_k_tx), static_cast<unsigned>(phy_.g992_r_tx),
                          static_cast<unsigned>(phy_.g992_k_rx), static_cast<unsigned>(phy_.g992_r_rx),
                          tx_d, dmu, static_cast<unsigned long>(phy_.demod_max_us));
                write_fmt("  ATM TC & Transport:\r\n"
                          "    Payload rate     : %s kbps      ATM sync       : %s\r\n"
                          "    TX/RX superframes: %lu / %lu    RS corrected   : %lu bytes (uncorr %lu)\r\n"
                          "    CRC-8 / HEC err  : %lu / %lu    ATM RX cells   : %lu (idle %lu)\r\n",
                          pay_s, phy_.g992_atm_sync ? "SYNC" : "HUNT",
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(phy_.g992_rs_corrected - counter_base_phy_.g992_rs_corrected),
                          static_cast<unsigned long>(phy_.g992_rs_uncorrectable - counter_base_phy_.g992_rs_uncorrectable),
                          static_cast<unsigned long>(phy_.g992_crc8_errors - counter_base_phy_.g992_crc8_errors),
                          static_cast<unsigned long>(phy_.g992_atm_hec_errors - counter_base_phy_.g992_atm_hec_errors),
                          static_cast<unsigned long>(phy_.g992_atm_rx_cells - counter_base_phy_.g992_atm_rx_cells),
                          static_cast<unsigned long>(phy_.g992_atm_idle_cells - counter_base_phy_.g992_atm_idle_cells));
            } else {
                char vpp[16], dc[16], rise[16], pnoise[16], nfl[16];
                fmt1(vpp, sizeof(vpp), s.signal_vpp_mv);
                fmt1(dc, sizeof(dc), s.dc_offset_mv);
                fmt1(rise, sizeof(rise), s.rc_rise_time_us);
                fmt1(pnoise, sizeof(pnoise), s.preamble_noise_mv);
                fmt1(nfl, sizeof(nfl), s.noise_floor_db);
                write_fmt("  Operating mode   : %s (margin=%udB max-mod=%s sra=%s tdd=%lums)\r\n",
                          operating_mode_cli_name(dsl_cfg_.operating_mode),
                          static_cast<unsigned>(eff.snr_margin_db),
                          is_css ? "CSS-SF4" : modulation_name(eff.max_mod_bits),
                          eff.sra_enabled ? "on" : "off",
                          static_cast<unsigned long>(eff.tdd_slot_us / 1000u));
                write_fmt("  Physical layer:\r\n"
                          "    Signal-to-noise  : %s dB        Clock drift    : %s ppm\r\n"
                          "    Est. attenuation : %s dB        Est. length    : %s\r\n"
                          "    Signal Vpp       : %s mV        DC offset      : %s mV\r\n"
                          "    RC rise time     : %s us        Preamble noise : %s mV (floor %s dB)\r\n",
                          snr, drift, atten, len_s, vpp, dc, rise, pnoise, nfl);
                write_fmt("  Modulation & timing:\r\n"
                          "    Data tones       : %u / 26      Max modulation : %s\r\n"
                          "    Raw TX / RX      : %s / %s kbps\r\n"
                          "    TX burst         : %s ms        RX demod       : %s ms\r\n",
                          static_cast<unsigned>(raw_stats_.active_tones),
                          is_css ? "CSS-SF4" : modulation_name(raw_stats_.max_mod_bits),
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
        }
        if (iface_kind == 0) {
            write_str("\r\n");
            cli_print_wlan_status(false, false);
            if (!is_master) {
                write_str("\r\n");
                cli_print_usb_status(false, false);
                write_str("\r\n");
                cli_print_lan_status(false);
            }
        }
        return;
    }

    if (std::strcmp(sub, "atm") == 0) {
        if (default_role_ != NodeRole::Slave) {
            dslam::DslamStats dst{};
            CoreAtmBridgeCounters br{};
            const bool have = net_ops_.get_dslam_stats && net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
            write_fmt("ATM PVC %u/%u on DSL0 (configured encap: %s, detected: %s)\r\n",
                      static_cast<unsigned>(dslam_cfg_.vpi),
                      static_cast<unsigned>(dslam_cfg_.vci),
                      dslam::atm_encap_name(dslam_cfg_.encap),
                      have ? dslam::atm_encap_name(dst.active_encap) : "n/a");
            if (!have) {
                write_str("  DSLAM ATM service is inactive on this target.\r\n");
                return;
            }
            write_fmt("  Core1->0 bridge  : rx_fwd=%lu rx_ring_drops=%lu tx_sent=%lu tx_ring_drops=%lu\r\n"
                      "  PVC cells        : rx=%lu tx=%lu pvc_mismatch=%lu tx_drops=%lu\r\n"
                      "  AAL5 SAR         : rx_frames=%lu tx_frames=%lu crc_err=%lu len_err=%lu oversize=%lu\r\n",
                      static_cast<unsigned long>(br.rx_fwd),
                      static_cast<unsigned long>(br.rx_ring_drops),
                      static_cast<unsigned long>(br.tx_sent),
                      static_cast<unsigned long>(br.tx_ring_drops),
                      static_cast<unsigned long>(dst.atm_rx_cells),
                      static_cast<unsigned long>(dst.atm_tx_cells),
                      static_cast<unsigned long>(dst.atm_pvc_mismatch),
                      static_cast<unsigned long>(dst.atm_tx_drops),
                      static_cast<unsigned long>(dst.aal5_rx_frames),
                      static_cast<unsigned long>(dst.aal5_tx_frames),
                      static_cast<unsigned long>(dst.aal5_crc_errors),
                      static_cast<unsigned long>(dst.aal5_len_errors),
                      static_cast<unsigned long>(dst.aal5_oversize_drops));
            write_str("  Seen non-idle PVCs:");
            bool any_seen = false;
            for (size_t i = 0; i < dslam::kMaxSeenPvcs; ++i) {
                if (dst.seen_pvcs[i].cells > 0) {
                    write_fmt(" %u/%u(%lu)", static_cast<unsigned>(dst.seen_pvcs[i].vpi),
                              static_cast<unsigned>(dst.seen_pvcs[i].vci),
                              static_cast<unsigned long>(dst.seen_pvcs[i].cells));
                    any_seen = true;
                }
            }
            if (!any_seen) write_str(" none");
            write_str("\r\n");
        } else {
            cpe::CpeStats cst{};
            CoreAtmBridgeCounters br{};
            const bool have = net_ops_.get_cpe_stats && net_ops_.get_cpe_stats(cst, br, now_us, net_ops_.user);
            write_fmt("ATM PVC %u/%u on DSL0 (configured encap: %s, active: %s)\r\n",
                      static_cast<unsigned>(cpe_cfg_.vpi),
                      static_cast<unsigned>(cpe_cfg_.vci),
                      dslam::atm_encap_name(cpe_cfg_.encap),
                      have ? dslam::atm_encap_name(cst.active_encap) : "n/a");
            if (!have) {
                write_str("  CPE ATM service is inactive on this target.\r\n");
                return;
            }
            write_fmt("  Core1->0 bridge  : rx_fwd=%lu rx_ring_drops=%lu tx_sent=%lu tx_ring_drops=%lu\r\n"
                      "  PVC cells        : rx=%lu tx=%lu pvc_mismatch=%lu tx_drops=%lu\r\n"
                      "  AAL5 SAR         : rx_frames=%lu tx_frames=%lu crc_err=%lu len_err=%lu oversize=%lu\r\n",
                      static_cast<unsigned long>(br.rx_fwd),
                      static_cast<unsigned long>(br.rx_ring_drops),
                      static_cast<unsigned long>(br.tx_sent),
                      static_cast<unsigned long>(br.tx_ring_drops),
                      static_cast<unsigned long>(cst.atm_rx_cells),
                      static_cast<unsigned long>(cst.atm_tx_cells),
                      static_cast<unsigned long>(cst.atm_pvc_mismatch),
                      static_cast<unsigned long>(cst.atm_tx_drops),
                      static_cast<unsigned long>(cst.aal5_rx_frames),
                      static_cast<unsigned long>(cst.aal5_tx_frames),
                      static_cast<unsigned long>(cst.aal5_crc_errors),
                      static_cast<unsigned long>(cst.aal5_len_errors),
                      static_cast<unsigned long>(cst.aal5_oversize_drops));
            write_str("  Seen non-idle PVCs:");
            bool any_seen = false;
            for (size_t i = 0; i < dslam::kMaxSeenPvcs; ++i) {
                if (cst.seen_pvcs[i].cells > 0) {
                    write_fmt(" %u/%u(%lu)", static_cast<unsigned>(cst.seen_pvcs[i].vpi),
                              static_cast<unsigned>(cst.seen_pvcs[i].vci),
                              static_cast<unsigned long>(cst.seen_pvcs[i].cells));
                    any_seen = true;
                }
            }
            if (!any_seen) write_str(" none");
            write_str("\r\n");
        }
        return;
    }

    if (std::strcmp(sub, "pppoe") == 0) {
        if (default_role_ != NodeRole::Slave) {
            dslam::DslamStats dst{};
            CoreAtmBridgeCounters br{};
            const bool have = net_ops_.get_dslam_stats && net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
            char lip[16], pip[16];
            dslam::format_ipv4(dslam_cfg_.local_ip, lip, sizeof(lip));
            dslam::format_ipv4(dslam_cfg_.peer_ip, pip, sizeof(pip));
            write_fmt("PPPoE BRAS on DSL0 PVC %u/%u (local %s, peer pool %s)\r\n",
                      static_cast<unsigned>(dslam_cfg_.vpi),
                      static_cast<unsigned>(dslam_cfg_.vci), lip, pip);
            if (!have) {
                write_str("  PPPoE service is inactive on this target.\r\n");
                return;
            }
            char up[16];
            format_uptime(dst.session_uptime_sec, up, sizeof(up));
            write_fmt("  Session state    : %s (id=%u, uptime=%s)\r\n"
                      "  Peer MAC         : %02x:%02x:%02x:%02x:%02x:%02x   Encap: %s\r\n"
                      "  Authenticated    : %s (%s, MRU %u)\r\n"
                      "  Discovery        : PADI=%lu PADO=%lu PADR=%lu PADS=%lu PADT=%lu/%lu\r\n"
                      "  PPP control      : LCP=%lu Auth(ok/fail)=%lu/%lu IPCP=%lu\r\n"
                      "  PPP IPv4         : rx=%lu (max %u B) tx=%lu (max %u B) local_icmp=%lu\r\n",
                      dslam::ppp_state_name(dst.ppp_state),
                      static_cast<unsigned>(dst.session_id), up,
                      dst.peer_mac[0], dst.peer_mac[1], dst.peer_mac[2],
                      dst.peer_mac[3], dst.peer_mac[4], dst.peer_mac[5],
                      dslam::atm_encap_name(dst.active_encap),
                      dst.peer_user[0] ? dst.peer_user : "(none)",
                      dst.auth_proto == dslam::AuthProto::ChapMd5 ? "CHAP-MD5" : "PAP",
                      static_cast<unsigned>(dst.peer_mru),
                      static_cast<unsigned long>(dst.padi_rx),
                      static_cast<unsigned long>(dst.pado_tx),
                      static_cast<unsigned long>(dst.padr_rx),
                      static_cast<unsigned long>(dst.pads_tx),
                      static_cast<unsigned long>(dst.padt_rx),
                      static_cast<unsigned long>(dst.padt_tx),
                      static_cast<unsigned long>(dst.lcp_rx),
                      static_cast<unsigned long>(dst.auth_ok),
                      static_cast<unsigned long>(dst.auth_fail),
                      static_cast<unsigned long>(dst.ipcp_rx),
                      static_cast<unsigned long>(dst.ppp_ip_rx),
                      static_cast<unsigned>(dst.max_ip_rx_len),
                      static_cast<unsigned long>(dst.ppp_ip_tx),
                      static_cast<unsigned>(dst.max_ip_tx_len),
                      static_cast<unsigned long>(dst.ip_local_icmp));
            char pfx_s[48], ll_s[48], pll_s[48], d61[48];
            ipv6::format_ipv6(dst.delegated_prefix, pfx_s, sizeof(pfx_s));
            ipv6::format_ipv6(ipv6::make_link_local(dst.our_iid), ll_s, sizeof(ll_s));
            ipv6::format_ipv6(ipv6::make_link_local(dst.peer_iid), pll_s, sizeof(pll_s));
            if (!dst.ipv6_dns1.is_zero()) ipv6::format_ipv6(dst.ipv6_dns1, d61, sizeof(d61));
            else std::snprintf(d61, sizeof(d61), "-");
            write_fmt("  PPP IPv6         : %s (mode=%s, IPv6CP=%lu, DHCPv6=%lu/%lu, RA=%lu)\r\n"
                      "    Local / Peer LL: %s / %s\r\n"
                      "    Delegated /64  : %s/64 (%s, DNS %s)\r\n"
                      "    Packets rx/tx  : %lu / %lu (fwd out/in=%lu/%lu, drops=%lu)\r\n",
                      dst.ipv6cp_up ? "Up" : (dst.ipv6_mode == ipv6::Ipv6Mode::Disabled ? "Disabled" : "Down"),
                      ipv6::ipv6_mode_name(dst.ipv6_mode),
                      static_cast<unsigned long>(dst.ipv6cp_rx),
                      static_cast<unsigned long>(dst.dhcp6_rx),
                      static_cast<unsigned long>(dst.dhcp6_tx),
                      static_cast<unsigned long>(dst.ra_tx),
                      ll_s, dst.ipv6cp_up ? pll_s : "-",
                      pfx_s, dst.delegated_is_global ? "global" : "ULA", d61,
                      static_cast<unsigned long>(dst.ppp_ipv6_rx),
                      static_cast<unsigned long>(dst.ppp_ipv6_tx),
                      static_cast<unsigned long>(dst.ipv6_fwd_out),
                      static_cast<unsigned long>(dst.ipv6_fwd_in),
                      static_cast<unsigned long>(dst.ipv6_drops));
        } else {
            cpe::CpeStats cst{};
            CoreAtmBridgeCounters br{};
            const bool have = net_ops_.get_cpe_stats && net_ops_.get_cpe_stats(cst, br, now_us, net_ops_.user);
            write_fmt("PPPoE Client on DSL0 PVC %u/%u (user %s)\r\n",
                      static_cast<unsigned>(cpe_cfg_.vpi),
                      static_cast<unsigned>(cpe_cfg_.vci),
                      cpe_cfg_.username);
            if (!have) {
                write_str("  PPPoE client service is inactive on this target.\r\n");
                return;
            }
            char up[16], wip[16], pip[16], dns1[16], dns2[16];
            format_uptime(cst.session_uptime_sec, up, sizeof(up));
            if (cst.wan_ip) dslam::format_ipv4(cst.wan_ip, wip, sizeof(wip));
            else std::snprintf(wip, sizeof(wip), "unassigned");
            if (cst.wan_peer_ip) dslam::format_ipv4(cst.wan_peer_ip, pip, sizeof(pip));
            else std::snprintf(pip, sizeof(pip), "-");
            if (cst.wan_dns1) dslam::format_ipv4(cst.wan_dns1, dns1, sizeof(dns1));
            else std::snprintf(dns1, sizeof(dns1), "-");
            if (cst.wan_dns2) dslam::format_ipv4(cst.wan_dns2, dns2, sizeof(dns2));
            else std::snprintf(dns2, sizeof(dns2), "-");
            write_fmt("  Session state    : %s (id=%u, uptime=%s)\r\n"
                      "  AC Name / MAC    : %s (%02x:%02x:%02x:%02x:%02x:%02x)   Encap: %s\r\n"
                      "  Auth / MRU       : %s, MRU %u\r\n"
                      "  Assigned IP/Peer : %s / %s (DNS %s, %s)\r\n"
                      "  Discovery        : PADI=%lu PADO=%lu PADR=%lu PADS=%lu PADT=%lu/%lu\r\n"
                      "  PPP control      : LCP=%lu Auth(ok/fail)=%lu/%lu IPCP=%lu\r\n"
                      "  PPP IPv4         : rx=%lu (max %u B) tx=%lu (max %u B) local_icmp=%lu\r\n",
                      dslam::ppp_state_name(cst.ppp_state),
                      static_cast<unsigned>(cst.session_id), up,
                      cst.ac_name[0] ? cst.ac_name : "(none)",
                      cst.ac_mac[0], cst.ac_mac[1], cst.ac_mac[2],
                      cst.ac_mac[3], cst.ac_mac[4], cst.ac_mac[5],
                      dslam::atm_encap_name(cst.active_encap),
                      cst.auth_proto == dslam::AuthProto::ChapMd5 ? "CHAP-MD5" : "PAP",
                      static_cast<unsigned>(cst.peer_mru),
                      wip, pip, dns1, dns2,
                      static_cast<unsigned long>(cst.padi_tx),
                      static_cast<unsigned long>(cst.pado_rx),
                      static_cast<unsigned long>(cst.padr_tx),
                      static_cast<unsigned long>(cst.pads_rx),
                      static_cast<unsigned long>(cst.padt_rx),
                      static_cast<unsigned long>(cst.padt_tx),
                      static_cast<unsigned long>(cst.lcp_rx),
                      static_cast<unsigned long>(cst.auth_ok),
                      static_cast<unsigned long>(cst.auth_fail),
                      static_cast<unsigned long>(cst.ipcp_rx),
                      static_cast<unsigned long>(cst.ppp_ip_rx),
                      static_cast<unsigned>(cst.max_ip_rx_len),
                      static_cast<unsigned long>(cst.ppp_ip_tx),
                      static_cast<unsigned>(cst.max_ip_tx_len),
                      static_cast<unsigned long>(cst.ip_local_icmp));
            char pfx_s[48], ll_s[48], pll_s[48], d61[48];
            if (!cst.lan_ipv6_prefix.is_zero()) ipv6::format_ipv6(cst.lan_ipv6_prefix, pfx_s, sizeof(pfx_s));
            else std::snprintf(pfx_s, sizeof(pfx_s), "unassigned");
            ipv6::format_ipv6(ipv6::make_link_local(cst.our_iid), ll_s, sizeof(ll_s));
            ipv6::format_ipv6(ipv6::make_link_local(cst.peer_iid), pll_s, sizeof(pll_s));
            if (!cst.wan_ipv6_dns1.is_zero()) ipv6::format_ipv6(cst.wan_ipv6_dns1, d61, sizeof(d61));
            else std::snprintf(d61, sizeof(d61), "-");
            write_fmt("  PPP IPv6         : %s (IPv6CP=%lu, DHCPv6 tx/rx=%lu/%lu)\r\n"
                      "    Local / Peer LL: %s / %s\r\n"
                      "    Delegated /64  : %s%s (DNS %s)\r\n"
                      "    Packets rx/tx  : %lu / %lu (fwd out/in=%lu/%lu, drops=%lu)\r\n",
                      cst.ipv6cp_up ? "Up" : (cpe_cfg_.ipv6_enabled ? "Down" : "Disabled"),
                      static_cast<unsigned long>(cst.ipv6cp_rx),
                      static_cast<unsigned long>(cst.dhcp6_tx),
                      static_cast<unsigned long>(cst.dhcp6_rx),
                      ll_s, cst.ipv6cp_up ? pll_s : "-",
                      pfx_s, !cst.lan_ipv6_prefix.is_zero() ? "/64" : "", d61,
                      static_cast<unsigned long>(cst.ppp_ipv6_rx),
                      static_cast<unsigned long>(cst.ppp_ipv6_tx),
                      static_cast<unsigned long>(cst.ipv6_fwd_out),
                      static_cast<unsigned long>(cst.ipv6_fwd_in),
                      static_cast<unsigned long>(cst.ipv6_drops));
        }
        return;
    }

    if (std::strcmp(sub, "ipv6") == 0) {
        if (ntoks >= 2 && iequals(toks[1], "interface")) {
            const bool brief = (ntoks >= 3 && iequals(toks[2], "brief"));
            WifiStatus ws{};
            if (net_ops_.get_wifi_status) net_ops_.get_wifi_status(ws, net_ops_.user);
            if (default_role_ != NodeRole::Slave) {
                dslam::DslamStats dst{};
                CoreAtmBridgeCounters br{};
                if (net_ops_.get_dslam_stats) net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
                char w_ll[48], w_g[48], w_pfx[48], w_gw[48], w_d1[48];
                char d_ll[48], d_pfx[48];
                if (!ws.ipv6_ll.is_zero()) ipv6::format_ipv6(ws.ipv6_ll, w_ll, sizeof(w_ll));
                else std::snprintf(w_ll, sizeof(w_ll), "unassigned");
                if (!ws.ipv6_addr.is_zero()) ipv6::format_ipv6(ws.ipv6_addr, w_g, sizeof(w_g));
                else std::snprintf(w_g, sizeof(w_g), "unassigned");
                if (!ws.ipv6_prefix.is_zero()) ipv6::format_ipv6(ws.ipv6_prefix, w_pfx, sizeof(w_pfx));
                else std::snprintf(w_pfx, sizeof(w_pfx), "-");
                if (!ws.ipv6_gateway.is_zero()) ipv6::format_ipv6(ws.ipv6_gateway, w_gw, sizeof(w_gw));
                else std::snprintf(w_gw, sizeof(w_gw), "-");
                if (!ws.ipv6_dns1.is_zero()) ipv6::format_ipv6(ws.ipv6_dns1, w_d1, sizeof(w_d1));
                else std::snprintf(w_d1, sizeof(w_d1), "-");
                ipv6::format_ipv6(ipv6::make_link_local(dst.our_iid), d_ll, sizeof(d_ll));
                ipv6::format_ipv6(dst.delegated_prefix, d_pfx, sizeof(d_pfx));

                const char* w_st = !wifi_cfg_.admin_up ? "administratively down"
                                                       : (ws.state == WifiLinkState::Up ? "up" : "down");
                const char* d_st = !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down");
                if (brief) {
                    write_fmt("Wlan0                      [%s/%s]\r\n"
                              "    %s\r\n"
                              "    %s\r\n"
                              "DSL0(PPPoE)                [%s/%s]\r\n"
                              "    %s (mode %s, PD %s/64 %s)\r\n",
                              w_st, ws.ipv6_up ? "up" : "down",
                              w_ll, w_g,
                              d_st, dst.ipv6cp_up ? "up" : "down",
                              d_ll, ipv6::ipv6_mode_name(dslam_cfg_.ipv6_mode),
                              d_pfx, dst.delegated_is_global ? "global" : "ULA");
                } else {
                    write_fmt("Wlan0 is %s, line protocol is %s\r\n"
                              "  IPv6 is enabled, link-local address is %s\r\n"
                              "  Global unicast address: %s\r\n"
                              "  Upstream /64 prefix   : %s%s   Gateway: %s\r\n"
                              "  DNSv6 server          : %s\r\n"
                              "  IPv6 packets RX / TX  : %lu / %lu\r\n"
                              "DSL0(PPPoE) is %s, IPv6CP is %s (mode %s)\r\n"
                              "  Link-local address    : %s\r\n"
                              "  Delegated /64 prefix  : %s/64 (%s)\r\n"
                              "  NDP Proxy / NAT66     : ndp_active=%lu (NS=%lu NA=%lu) nat66_active=%lu\r\n",
                              w_st, ws.ipv6_up ? "up" : "down",
                              w_ll, w_g,
                              w_pfx, !ws.ipv6_prefix.is_zero() ? "/64" : "", w_gw, w_d1,
                              static_cast<unsigned long>(ws.rx_ipv6_pkts),
                              static_cast<unsigned long>(ws.tx_ipv6_pkts),
                              d_st, dst.ipv6cp_up ? "up" : "down",
                              ipv6::ipv6_mode_name(dslam_cfg_.ipv6_mode),
                              d_ll, d_pfx, dst.delegated_is_global ? "global" : "ULA",
                              static_cast<unsigned long>(dst.ndp_proxy_active),
                              static_cast<unsigned long>(dst.ndp_ns_proxied),
                              static_cast<unsigned long>(dst.ndp_na_tx),
                              static_cast<unsigned long>(dst.nat66_active));
                }
            } else {
                cpe::CpeStats cst{};
                CoreAtmBridgeCounters br{};
                if (net_ops_.get_cpe_stats) net_ops_.get_cpe_stats(cst, br, now_us, net_ops_.user);
                char l_ll[48], l_g[48], l_pfx[48], d_ll[48], d_dns[48];
                ipv6::format_ipv6(cst.lan_ipv6_ll, l_ll, sizeof(l_ll));
                if (!cst.lan_ipv6_addr.is_zero()) ipv6::format_ipv6(cst.lan_ipv6_addr, l_g, sizeof(l_g));
                else std::snprintf(l_g, sizeof(l_g), "unassigned");
                if (!cst.lan_ipv6_prefix.is_zero()) ipv6::format_ipv6(cst.lan_ipv6_prefix, l_pfx, sizeof(l_pfx));
                else std::snprintf(l_pfx, sizeof(l_pfx), "unassigned");
                ipv6::format_ipv6(ipv6::make_link_local(cst.our_iid), d_ll, sizeof(d_ll));
                if (!cst.wan_ipv6_dns1.is_zero()) ipv6::format_ipv6(cst.wan_ipv6_dns1, d_dns, sizeof(d_dns));
                else std::snprintf(d_dns, sizeof(d_dns), "-");

                const char* d_st = !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down");
                if (brief) {
                    write_fmt("Lan0                       [up/%s]\r\n"
                              "    %s\r\n"
                              "    %s\r\n"
                              "DSL0(PPPoE)                [%s/%s]\r\n"
                              "    %s (PD %s%s)\r\n",
                              cpe_cfg_.ipv6_enabled ? "up" : "down",
                              l_ll, l_g,
                              d_st, cst.ipv6cp_up ? "up" : "down",
                              d_ll, l_pfx, !cst.lan_ipv6_prefix.is_zero() ? "/64" : "");
                } else {
                    write_fmt("Lan0 is up, IPv6 is %s\r\n"
                              "  Link-local address    : %s\r\n"
                              "  Global/ULA address    : %s\r\n"
                              "  Advertised /64 prefix : %s%s (SLAAC RA=%lu, RS=%lu, NS=%lu, NA=%lu)\r\n"
                              "  DNSv6 (RDNSS/DHCPv6)  : %s\r\n"
                              "DSL0(PPPoE) is %s, IPv6CP is %s\r\n"
                              "  Link-local address    : %s\r\n"
                              "  Packets rx / tx       : %lu / %lu (fwd out/in=%lu/%lu, drops=%lu)\r\n",
                              cpe_cfg_.ipv6_enabled ? "enabled" : "disabled",
                              l_ll, l_g,
                              l_pfx, !cst.lan_ipv6_prefix.is_zero() ? "/64" : "",
                              static_cast<unsigned long>(cst.lan_ra_tx),
                              static_cast<unsigned long>(cst.lan_rs_rx),
                              static_cast<unsigned long>(cst.lan_ns_rx),
                              static_cast<unsigned long>(cst.lan_na_tx),
                              d_dns,
                              d_st, cst.ipv6cp_up ? "up" : "down",
                              d_ll,
                              static_cast<unsigned long>(cst.ppp_ipv6_rx),
                              static_cast<unsigned long>(cst.ppp_ipv6_tx),
                              static_cast<unsigned long>(cst.ipv6_fwd_out),
                              static_cast<unsigned long>(cst.ipv6_fwd_in),
                              static_cast<unsigned long>(cst.ipv6_drops));
                }
            }
            return;
        }
        if (ntoks >= 2 && iequals(toks[1], "neighbors")) {
            if (default_role_ != NodeRole::Slave) {
                dslam::NdpProxyEntry entries[dslam::kMaxNdpProxyEntries];
                const size_t count = net_ops_.get_ndp_proxy_entries
                                         ? net_ops_.get_ndp_proxy_entries(entries, dslam::kMaxNdpProxyEntries, now_us, net_ops_.user)
                                         : 0;
                if (count == 0) {
                    write_str("No active IPv6 NDP Proxy entries.\r\n");
                    return;
                }
                write_str("IPv6 Address                            Mcast MAC          NS   Out/In    Age\r\n");
                for (size_t i = 0; i < count; ++i) {
                    const auto& e = entries[i];
                    char a6[48];
                    ipv6::format_ipv6(e.addr, a6, sizeof(a6));
                    uint8_t mmac[6];
                    ipv6::make_mcast_mac(ipv6::make_solicited_node_mcast(e.addr), mmac);
                    uint32_t age = (now_us >= e.last_seen_us)
                                       ? static_cast<uint32_t>((now_us - e.last_seen_us) / 1000000ULL)
                                       : 0;
                    write_fmt("%-39s %02x:%02x:%02x:%02x:%02x:%02x  %-4lu %lu/%-5lu %lus\r\n",
                              a6, mmac[0], mmac[1], mmac[2], mmac[3], mmac[4], mmac[5],
                              static_cast<unsigned long>(e.ns_proxied),
                              static_cast<unsigned long>(e.pkts_out),
                              static_cast<unsigned long>(e.pkts_in),
                              static_cast<unsigned long>(age));
                }
            } else {
                cpe::NdpEntry entries[cpe::kMaxNdpEntries];
                const size_t count = net_ops_.get_cpe_ndp_entries
                                         ? net_ops_.get_cpe_ndp_entries(entries, cpe::kMaxNdpEntries, now_us, net_ops_.user)
                                         : 0;
                if (count == 0) {
                    write_str("No active IPv6 neighbors on Lan0.\r\n");
                    return;
                }
                write_str("IPv6 Address                            Hardware Address   Port   Age\r\n");
                for (size_t i = 0; i < count; ++i) {
                    const auto& e = entries[i];
                    char a6[48];
                    ipv6::format_ipv6(e.ip, a6, sizeof(a6));
                    uint32_t age = (now_us >= e.last_seen_us)
                                       ? static_cast<uint32_t>((now_us - e.last_seen_us) / 1000000ULL)
                                       : 0;
                    write_fmt("%-39s %02x:%02x:%02x:%02x:%02x:%02x  %-6s %lus\r\n",
                              a6, e.mac[0], e.mac[1], e.mac[2], e.mac[3], e.mac[4], e.mac[5],
                              cpe::lan_port_name(e.port),
                              static_cast<unsigned long>(age));
                }
            }
            return;
        }
        if (default_role_ != NodeRole::Slave && ntoks >= 2 && iequals(toks[1], "nat")) {
            dslam::DslamStats dst{};
            CoreAtmBridgeCounters br{};
            if (net_ops_.get_dslam_stats) net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
            write_fmt("NAT66 Summary (mode %s): active=%lu fwd_out=%lu fwd_in=%lu drops=%lu\r\n",
                      ipv6::ipv6_mode_name(dslam_cfg_.ipv6_mode),
                      static_cast<unsigned long>(dst.nat66_active),
                      static_cast<unsigned long>(dst.ipv6_fwd_out),
                      static_cast<unsigned long>(dst.ipv6_fwd_in),
                      static_cast<unsigned long>(dst.ipv6_drops));
            if (!net_ops_.get_nat66_entries) return;
            dslam::Nat66Entry entries[16];
            const size_t count = net_ops_.get_nat66_entries(entries, 16, now_us, net_ops_.user);
            if (count == 0) {
                write_str("No active NAT66 translations.\r\n");
                return;
            }
            write_str("Pro Inside local                   MapP  Outside                        Out/In\r\n");
            for (size_t i = 0; i < count; ++i) {
                const auto& e = entries[i];
                const char* pro = (e.next_hdr == 6) ? "tcp" : (e.next_hdr == 17 ? "udp" : "icmp6");
                char il[48], rem[48];
                ipv6::format_ipv6(e.inner_ip, il, sizeof(il));
                ipv6::format_ipv6(e.remote_ip, rem, sizeof(rem));
                write_fmt("%-5s %-28s %-5u %-30s %lu/%lu\r\n",
                          pro, il, static_cast<unsigned>(e.mapped_port), rem,
                          static_cast<unsigned long>(e.pkts_out),
                          static_cast<unsigned long>(e.pkts_in));
            }
            return;
        }
        return;
    }

    if (std::strcmp(sub, "ip") == 0) {
        if (ntoks >= 2 && iequals(toks[1], "interface")) {
            WifiStatus ws{};
            if (net_ops_.get_wifi_status) net_ops_.get_wifi_status(ws, net_ops_.user);
            if (default_role_ != NodeRole::Slave) {
                dslam::DslamStats dst{};
                CoreAtmBridgeCounters br{};
                if (net_ops_.get_dslam_stats) net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
                char wip[16], lip[16], pip[16];
                if (ws.ip != 0) dslam::format_ipv4(ws.ip, wip, sizeof(wip));
                else std::snprintf(wip, sizeof(wip), "unassigned");
                dslam::format_ipv4(dslam_cfg_.local_ip, lip, sizeof(lip));
                dslam::format_ipv4(dslam_cfg_.peer_ip, pip, sizeof(pip));

                write_str("Interface       IP-Address      Method  Status                Protocol\r\n");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "Wlan0", wip, "DHCP",
                          !wifi_cfg_.admin_up ? "administratively down" : (ws.state == WifiLinkState::Up ? "up" : "down"),
                          ws.state == WifiLinkState::Up ? "up" : "down");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "DSL0(PPPoE)", lip, "BRAS",
                          !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down"),
                          dst.ppp_state == dslam::PppState::Up ? "up" : "down");
                if (dst.ppp_state == dslam::PppState::Up) {
                    write_fmt("  PPPoE peer %s (%s) active on PVC %u/%u\r\n",
                              pip, dst.peer_user[0] ? dst.peer_user : "-",
                              static_cast<unsigned>(dslam_cfg_.vpi), static_cast<unsigned>(dslam_cfg_.vci));
                }
            } else {
                UsbNetStatus us{};
                if (net_ops_.get_usb_net_status) net_ops_.get_usb_net_status(us, net_ops_.user);
                cpe::CpeStats cst{};
                CoreAtmBridgeCounters br{};
                if (net_ops_.get_cpe_stats) net_ops_.get_cpe_stats(cst, br, now_us, net_ops_.user);
                char lan_s[16], wan_s[16], peer_s[16];
                dslam::format_ipv4(cpe_cfg_.lan_ip, lan_s, sizeof(lan_s));
                if (cst.wan_ip != 0) dslam::format_ipv4(cst.wan_ip, wan_s, sizeof(wan_s));
                else std::snprintf(wan_s, sizeof(wan_s), "unassigned");
                dslam::format_ipv4(cst.wan_peer_ip, peer_s, sizeof(peer_s));

                write_str("Interface       IP-Address      Method  Status                Protocol\r\n");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "Lan0", lan_s, "manual", "up", "up");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "Usb0", "(bridge Lan0)", "NCM",
                          us.link_up ? "up" : "down", us.link_up ? "up" : "down");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "Wlan0", "(bridge Lan0)", "SoftAP",
                          !wifi_cfg_.admin_up ? "administratively down" : (ws.state == WifiLinkState::Up ? "up" : "down"),
                          ws.state == WifiLinkState::Up ? "up" : "down");
                write_fmt("%-15s %-15s %-7s %-21s %s\r\n",
                          "DSL0(PPPoE)", wan_s, "IPCP",
                          !dsl_cfg_.admin_up ? "administratively down" : (linked ? "up" : "down"),
                          cst.ppp_state == dslam::PppState::Up ? "up" : "down");
                if (cst.ppp_state == dslam::PppState::Up) {
                    write_fmt("  PPPoE peer %s (AC %s) on PVC %u/%u\r\n",
                              peer_s, cst.ac_name[0] ? cst.ac_name : "-",
                              static_cast<unsigned>(cpe_cfg_.vpi), static_cast<unsigned>(cpe_cfg_.vci));
                }
            }
            return;
        }
        if (default_role_ == NodeRole::Slave && ntoks >= 2 && iequals(toks[1], "dhcp")) {
            cpe::DhcpLease leases[cpe::kMaxDhcpLeases];
            const size_t count = net_ops_.get_dhcp_leases
                                     ? net_ops_.get_dhcp_leases(leases, cpe::kMaxDhcpLeases, now_us, net_ops_.user)
                                     : 0;
            if (count == 0) {
                write_str("No active DHCP bindings.\r\n");
                return;
            }
            write_str("IP address       Hardware address   Port   Lease left  Hostname\r\n");
            for (size_t i = 0; i < count; ++i) {
                const auto& l = leases[i];
                char ip_s[16], rem_s[16];
                dslam::format_ipv4(l.ip, ip_s, sizeof(ip_s));
                uint32_t rem_sec = (l.expires_us > now_us)
                                       ? static_cast<uint32_t>((l.expires_us - now_us) / 1000000ULL)
                                       : 0;
                format_uptime(rem_sec, rem_s, sizeof(rem_s));
                write_fmt("%-16s %02x:%02x:%02x:%02x:%02x:%02x  %-6s %-11s %s\r\n",
                          ip_s,
                          l.mac[0], l.mac[1], l.mac[2], l.mac[3], l.mac[4], l.mac[5],
                          cpe::lan_port_name(l.port), rem_s,
                          l.hostname[0] ? l.hostname : "-");
            }
            return;
        }
        if (ntoks >= 2 && iequals(toks[1], "nat")) {
            if (default_role_ != NodeRole::Slave) {
                dslam::DslamStats dst{};
                CoreAtmBridgeCounters br{};
                WifiStatus ws{};
                const bool have = net_ops_.get_dslam_stats && net_ops_.get_dslam_stats(dst, br, now_us, net_ops_.user);
                if (net_ops_.get_wifi_status) net_ops_.get_wifi_status(ws, net_ops_.user);
                write_fmt("NAPT Summary: active=%lu out=%lu in=%lu drops=%lu (mtu=%lu frag=%lu tx=%lu other=%lu) mss_clamped=%lu\r\n",
                          static_cast<unsigned long>(dst.napt_active),
                          static_cast<unsigned long>(dst.napt_out_pkts),
                          static_cast<unsigned long>(dst.napt_in_pkts),
                          static_cast<unsigned long>(dst.napt_drops),
                          static_cast<unsigned long>(dst.napt_drop_mtu),
                          static_cast<unsigned long>(dst.napt_drop_frag),
                          static_cast<unsigned long>(dst.napt_drop_tx_full),
                          static_cast<unsigned long>(dst.napt_drop_other),
                          static_cast<unsigned long>(dst.mss_clamped));
                if (!have || !net_ops_.get_napt_entries) return;
                dslam::NaptEntry entries[24];
                const size_t count = net_ops_.get_napt_entries(entries, 24, now_us, net_ops_.user);
                if (count == 0) {
                    write_str("No active NAT translations.\r\n");
                    return;
                }
                write_str("Pro Inside local          Inside global         Outside               Out/In\r\n");
                for (size_t i = 0; i < count; ++i) {
                    const auto& e = entries[i];
                    const char* pro = (e.proto == 6) ? "tcp" : (e.proto == 17 ? "udp" : "icmp");
                    char il[24], ig[24], out_s[24], ip1[16], ip2[16], ip3[16];
                    dslam::format_ipv4(e.inner_ip, ip1, sizeof(ip1));
                    dslam::format_ipv4(ws.ip, ip2, sizeof(ip2));
                    dslam::format_ipv4(e.remote_ip, ip3, sizeof(ip3));
                    std::snprintf(il, sizeof(il), "%s:%u", ip1, static_cast<unsigned>(e.inner_port));
                    std::snprintf(ig, sizeof(ig), "%s:%u", ip2, static_cast<unsigned>(e.mapped_port));
                    std::snprintf(out_s, sizeof(out_s), "%s:%u", ip3, static_cast<unsigned>(e.remote_port));
                    write_fmt("%-3s %-21s %-21s %-21s %lu/%lu\r\n",
                              pro, il, ig, out_s,
                              static_cast<unsigned long>(e.pkts_out),
                              static_cast<unsigned long>(e.pkts_in));
                }
            } else {
                cpe::CpeStats cst{};
                CoreAtmBridgeCounters br{};
                const bool have = net_ops_.get_cpe_stats && net_ops_.get_cpe_stats(cst, br, now_us, net_ops_.user);
                write_fmt("NAPT Summary: active=%lu out=%lu in=%lu drops=%lu (mtu=%lu frag=%lu tx=%lu other=%lu) mss_clamped=%lu dns_proxy=%lu\r\n",
                          static_cast<unsigned long>(cst.napt_active),
                          static_cast<unsigned long>(cst.napt_out_pkts),
                          static_cast<unsigned long>(cst.napt_in_pkts),
                          static_cast<unsigned long>(cst.napt_drops),
                          static_cast<unsigned long>(cst.napt_drop_mtu),
                          static_cast<unsigned long>(cst.napt_drop_frag),
                          static_cast<unsigned long>(cst.napt_drop_tx_full),
                          static_cast<unsigned long>(cst.napt_drop_other),
                          static_cast<unsigned long>(cst.mss_clamped),
                          static_cast<unsigned long>(cst.dns_proxied));
                if (!have || !net_ops_.get_cpe_napt_entries) return;
                cpe::CpeNaptEntry entries[24];
                const size_t count = net_ops_.get_cpe_napt_entries(entries, 24, now_us, net_ops_.user);
                if (count == 0) {
                    write_str("No active NAT translations.\r\n");
                    return;
                }
                write_str("Pro Inside local          Inside global         Outside               Out/In\r\n");
                for (size_t i = 0; i < count; ++i) {
                    const auto& e = entries[i];
                    const char* pro = (e.proto == 6) ? "tcp" : (e.proto == 17 ? "udp" : "icmp");
                    char il[24], ig[24], out_s[24], ip1[16], ip2[16], ip3[16];
                    dslam::format_ipv4(e.inner_ip, ip1, sizeof(ip1));
                    dslam::format_ipv4(cst.wan_ip, ip2, sizeof(ip2));
                    dslam::format_ipv4(e.remote_ip, ip3, sizeof(ip3));
                    std::snprintf(il, sizeof(il), "%s:%u", ip1, static_cast<unsigned>(e.inner_port));
                    std::snprintf(ig, sizeof(ig), "%s:%u", ip2, static_cast<unsigned>(e.mapped_port));
                    std::snprintf(out_s, sizeof(out_s), "%s:%u", ip3, static_cast<unsigned>(e.remote_port));
                    write_fmt("%-3s %-21s %-21s %-21s %lu/%lu\r\n",
                              pro, il, ig, out_s,
                              static_cast<unsigned long>(e.pkts_out),
                              static_cast<unsigned long>(e.pkts_in));
                }
            }
            return;
        }
    }

    if (std::strcmp(sub, "dsl") == 0) {
        const char* dsub = toks[1];
        if (std::strcmp(dsub, "interface") == 0) {
            char snr[16], atten[16], len_s[16], drift[16], tx_k[16], rx_k[16];
            fmt1(snr, sizeof(snr), s.snr_db);
            fmt1(atten, sizeof(atten), s.attenuation_db);
            format_est_line_length(len_s, sizeof(len_s), s.attenuation_db, has_stats_ && linked);
            fmt1(drift, sizeof(drift), s.clock_drift_ppm);
            fmt1(tx_k, sizeof(tx_k), static_cast<float>(raw_stats_.tx_bitrate_bps) / 1000.0f);
            fmt1(rx_k, sizeof(rx_k), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
            const ModemConfig& eff = has_stats_ ? phy_.live_cfg : dsl_cfg_;
            uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
            uint32_t tx_f = raw_stats_.tx_frames_total - counter_base_tx_;

            write_fmt("DSL0 (%s)\r\n"
                      "  Modem Status     : %s\r\n"
                      "  Configured Mode  : %s\r\n"
                      "  Trained Mode     : %s\r\n",
                      dsl_cfg_.role == NodeRole::Master ? "ATU-C / Master" : "ATU-R / Slave",
                      !dsl_cfg_.admin_up ? "Admin Down" : link_state_name(has_stats_ ? raw_stats_.link_state : LinkState::Idle),
                      operating_mode_cli_name(dsl_cfg_.operating_mode),
                      operating_mode_display_name(active_mode));
            if (is_glite) {
                write_fmt("  Init / Handshake : %s (G.994.1: %s)\r\n"
                          "  Band Profile     : %s (Annex A, 4312.5 Hz spacing)\r\n"
                          "  Last Drop Reason : %s\r\n"
                          "  Speed (kbps)     : TX %s / RX %s (bits/sym: TX %u / RX %u)\r\n"
                          "  Loaded Tones     : TX %u / RX %u (max mod: %s, cap: %s)\r\n"
                          "  Framing (K, R)   : TX K=%u R=%u / RX K=%u R=%u\r\n"
                          "  SNR / Target     : %s dB / %u dB\r\n"
                          "  Attenuation      : %s dB (est. length: %s)\r\n",
                          g992::init_state_name(phy_.g992_init_state),
                          g994::state_name(phy_.g994_state),
                          phy_.g992_narrow ? "414 kHz SPLDSL narrowband" : "Full-band G.992.2 Annex A",
                          g992::drop_reason_name(phy_.g992_drop_reason),
                          tx_k, rx_k,
                          static_cast<unsigned>(phy_.g992_bits_tx), static_cast<unsigned>(phy_.g992_bits_rx),
                          static_cast<unsigned>(phy_.g992_tx_active_tones),
                          static_cast<unsigned>(raw_stats_.active_tones),
                          modulation_name(raw_stats_.max_mod_bits),
                          modulation_name(eff.max_mod_bits),
                          static_cast<unsigned>(phy_.g992_k_tx), static_cast<unsigned>(phy_.g992_r_tx),
                          static_cast<unsigned>(phy_.g992_k_rx), static_cast<unsigned>(phy_.g992_r_rx),
                          snr, static_cast<unsigned>(eff.snr_margin_db),
                          atten, len_s);
                if (dsl_cfg_.role == NodeRole::Master && (phy_.g992_peer_att_db || phy_.g992_peer_margin_db)) {
                    write_fmt("  Far-End (R-MSG)  : atten=%u dB, margin=%u dB\r\n",
                              static_cast<unsigned>(phy_.g992_peer_att_db),
                              static_cast<unsigned>(phy_.g992_peer_margin_db));
                }
                write_fmt("  Clock Drift      : %s\r\n"
                          "  Echo Canceller   : pre_rms=%lu, post_rms=%lu, hw_drift=%ld\r\n"
                          "  ATM TC           : %s, RX cells=%lu (idle=%lu), HEC errors=%lu\r\n"
                          "  Errors & FEC     : CRC-8=%lu, RS corrected=%lu B, RS uncorr=%lu, sync_miss=%lu\r\n"
                          "  Superframes      : TX %lu / RX %lu\r\n"
                          "  Real-time Health : demod=%lu us (worst %lu us / 246 us, hal=%lu us), slips=%lu, stalls=%lu, over=%lu\r\n",
                          s.clock_drift_ppm != 0.0f ? drift : "not yet estimated",
                          static_cast<unsigned long>(phy_.g992_echo_rms_pre),
                          static_cast<unsigned long>(phy_.g992_echo_rms_post),
                          static_cast<long>(phy_.g992_echo_drift_words),
                          phy_.g992_atm_sync ? "SYNC" : "HUNT",
                          static_cast<unsigned long>(phy_.g992_atm_rx_cells - counter_base_phy_.g992_atm_rx_cells),
                          static_cast<unsigned long>(phy_.g992_atm_idle_cells - counter_base_phy_.g992_atm_idle_cells),
                          static_cast<unsigned long>(phy_.g992_atm_hec_errors - counter_base_phy_.g992_atm_hec_errors),
                          static_cast<unsigned long>(phy_.g992_crc8_errors - counter_base_phy_.g992_crc8_errors),
                          static_cast<unsigned long>(phy_.g992_rs_corrected - counter_base_phy_.g992_rs_corrected),
                          static_cast<unsigned long>(phy_.g992_rs_uncorrectable - counter_base_phy_.g992_rs_uncorrectable),
                          static_cast<unsigned long>(phy_.g992_rx_sync_fails),
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(phy_.demod_us),
                          static_cast<unsigned long>(phy_.demod_max_us),
                          static_cast<unsigned long>(phy_.tx_dur_us),
                          static_cast<unsigned long>(phy_.rx_slips - counter_base_phy_.rx_slips),
                          static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls),
                          static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs));
            } else {
                char vpp[16], dc[16], rise[16], pnoise[16], nfl[16];
                fmt1(vpp, sizeof(vpp), s.signal_vpp_mv);
                fmt1(dc, sizeof(dc), s.dc_offset_mv);
                fmt1(rise, sizeof(rise), s.rc_rise_time_us);
                fmt1(pnoise, sizeof(pnoise), s.preamble_noise_mv);
                fmt1(nfl, sizeof(nfl), s.noise_floor_db);
                write_fmt("  Speed (kbps)     : TX %s / RX %s (raw)\r\n"
                          "  Loaded Tones     : %u / 26 (max mod: %s, cap: %s, SRA: %s)\r\n"
                          "  SNR / Target     : %s dB / %u dB\r\n"
                          "  Attenuation      : %s dB (est. length: %s)\r\n"
                          "  Analog Line      : Vpp=%s mV, DC=%s mV, rise=%s us, noise=%s mV, floor=%s dB\r\n"
                          "  Clock Drift      : %s ppm\r\n"
                          "  Frames & Errors  : TX %lu / RX %lu, CRC=%lu, FEC=%lu bits\r\n"
                          "  HAL Counters     : stalls=%lu, adc_over=%lu, tx=%lu us, demod=%lu us\r\n",
                          tx_k, rx_k,
                          static_cast<unsigned>(raw_stats_.active_tones),
                          is_css ? "CSS-SF4" : modulation_name(raw_stats_.max_mod_bits),
                          is_css ? "CSS-SF4" : modulation_name(eff.max_mod_bits),
                          eff.sra_enabled ? "on" : "off",
                          snr, static_cast<unsigned>(eff.snr_margin_db),
                          atten, len_s, vpp, dc, rise, pnoise, nfl, drift,
                          static_cast<unsigned long>(tx_f), static_cast<unsigned long>(rx_f),
                          static_cast<unsigned long>(raw_stats_.crc_errors_total - counter_base_crc_),
                          static_cast<unsigned long>(raw_stats_.fec_corrected_total - counter_base_fec_),
                          static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls),
                          static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs),
                          static_cast<unsigned long>(phy_.tx_dur_us),
                          static_cast<unsigned long>(phy_.demod_us));
            }
            return;
        }
        if (std::strcmp(dsub, "tones") == 0) {
            const bool brief = (ntoks >= 3 && iequals(toks[2], "brief"));
            if (is_css) {
                write_str("% CSS (SF4) uses chirp spread spectrum rather than DMT tones.\r\n");
                return;
            }
            if (!is_glite) {
                // SPLDSL 250 kHz TDD-DMT (tones 2..29, pilots 8 & 24, 3906.25 Hz spacing).
                constexpr float spacing_hz = static_cast<float>(kSampleRateHz) / static_cast<float>(kDmtN);
                size_t loaded = 0, measured = 0;
                float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
                for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                    if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
                    if (raw_stats_.bits_per_tone[k] > 0) ++loaded;
                    const float db = static_cast<float>(s.snr_per_tone[k]) * 0.25f;
                    if (db > 0.0f) {
                        ++measured;
                        if (db < min_snr) min_snr = db;
                        if (db > max_snr) max_snr = db;
                        sum_snr += db;
                    }
                }
                if (brief) {
                    char bmap[kDmtNumTones + 1] = {};
                    size_t bi = 0;
                    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                        if (k == kDmtPilotToneA || k == kDmtPilotToneB) bmap[bi++] = 'P';
                        else bmap[bi++] = raw_stats_.bits_per_tone[k] ? static_cast<char>('0' + raw_stats_.bits_per_tone[k]) : '.';
                    }
                    bmap[bi] = '\0';
                    char min_s[12], avg_s[12], max_s[12], rate_s[12];
                    fmt1(min_s, sizeof(min_s), measured ? min_snr : 0.0f);
                    fmt1(avg_s, sizeof(avg_s), measured ? (sum_snr / static_cast<float>(measured)) : 0.0f);
                    fmt1(max_s, sizeof(max_s), measured ? max_snr : 0.0f);
                    fmt1(rate_s, sizeof(rate_s), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
                    write_fmt("SPLDSL T02-T29  spacing=3.9 kHz  [%s]  loaded=%u/26  SNR=%s/%s/%s dB  rx=%s kbps\r\n",
                              bmap, static_cast<unsigned>(loaded), min_s, avg_s, max_s, rate_s);
                    return;
                }
                write_str("Tone   Freq(kHz)  SNR(dB)  Bits  Mod     Bar\r\n");
                for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                    const bool is_pilot = (k == kDmtPilotToneA || k == kDmtPilotToneB);
                    const float freq = static_cast<float>(k) * spacing_hz / 1000.0f;
                    const float db = static_cast<float>(s.snr_per_tone[k]) * 0.25f;
                    const uint8_t bits = raw_stats_.bits_per_tone[k];
                    char fs[12], ds[12];
                    fmt2(fs, sizeof(fs), freq);
                    fmt1(ds, sizeof(ds), db);
                    const int bar_len = std::clamp(static_cast<int>(db * 0.5f), 0, 24);
                    char bar[25];
                    std::memset(bar, is_pilot ? '=' : (bits ? '#' : '.'), static_cast<size_t>(bar_len));
                    bar[bar_len] = '\0';
                    write_fmt("T%-4u   %7s    %5s    %-4u  %-6s  %s\r\n",
                              static_cast<unsigned>(k), fs, ds, static_cast<unsigned>(bits),
                              is_pilot ? "Pilot" : modulation_name(bits), bar);
                }
                return;
            }
            if (!has_stats_ || phy_.rx_num_tones == 0 || phy_.rx_fft_n == 0) {
                write_str("% Receive band not negotiated yet (no G.992.2 tone telemetry).\r\n");
                return;
            }
            const uint16_t first = phy_.rx_first_tone;
            const uint16_t count = phy_.rx_num_tones;
            const uint16_t pilot = phy_.rx_pilot_tone;
            const float spacing_hz = static_cast<float>(phy_.rx_sample_rate_hz) /
                                     static_cast<float>(phy_.rx_fft_n);

            size_t loaded = 0;
            size_t measured = 0;
            float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
            for (uint16_t i = 0; i < count; ++i) {
                if (raw_stats_.bits_per_tone[i] > 0) ++loaded;
                const float db = static_cast<float>(s.snr_per_tone[i]) * 0.25f;
                if (db > 0.0f) {
                    ++measured;
                    if (db < min_snr) min_snr = db;
                    if (db > max_snr) max_snr = db;
                    sum_snr += db;
                }
            }

            if (brief) {
                char bmap[kDmtNumTones + 1] = {};
                for (uint16_t i = 0; i < count; ++i) {
                    const uint16_t tone = static_cast<uint16_t>(first + i);
                    const uint8_t bits = raw_stats_.bits_per_tone[i];
                    bmap[i] = (tone == pilot) ? 'P'
                             : (bits ? static_cast<char>('0' + std::min<unsigned>(bits, 9u)) : '.');
                }
                bmap[count] = '\0';
                char min_s[12], avg_s[12], max_s[12], rate_s[12], sp_s[12];
                fmt1(min_s, sizeof(min_s), measured ? min_snr : 0.0f);
                fmt1(avg_s, sizeof(avg_s), measured ? (sum_snr / static_cast<float>(measured)) : 0.0f);
                fmt1(max_s, sizeof(max_s), measured ? max_snr : 0.0f);
                fmt1(rate_s, sizeof(rate_s), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
                fmt1(sp_s, sizeof(sp_s), spacing_hz / 1000.0f);
                write_fmt("RX T%03u-T%03u  spacing=%s kHz  [%s]  loaded=%u/%u  SNR=%s/%s/%s dB  rx=%s kbps\r\n",
                          static_cast<unsigned>(first),
                          static_cast<unsigned>(static_cast<uint32_t>(first) + count - 1u),
                          sp_s, bmap,
                          static_cast<unsigned>(loaded), static_cast<unsigned>(count),
                          min_s, avg_s, max_s, rate_s);
                return;
            }

            write_fmt("Tone   Freq(kHz)  SNR(dB)  Bits  Mod      Bar\r\n");
            for (uint16_t i = 0; i < count; ++i) {
                const uint16_t tone = static_cast<uint16_t>(first + i);
                const bool is_pilot = (tone == pilot);
                const float freq = static_cast<float>(tone) * spacing_hz / 1000.0f;
                const float db = static_cast<float>(s.snr_per_tone[i]) * 0.25f;
                const uint8_t bits = raw_stats_.bits_per_tone[i];
                char fs[12], ds[12];
                fmt2(fs, sizeof(fs), freq);
                fmt1(ds, sizeof(ds), db);
                const int bar_len = std::clamp(static_cast<int>(db * 0.5f), 0, 24);
                char bar[25];
                std::memset(bar, is_pilot ? '=' : (bits ? '#' : '.'), static_cast<size_t>(bar_len));
                bar[bar_len] = '\0';
                write_fmt("T%-4u   %7s    %5s    %-4u  %-7s  %s\r\n",
                          static_cast<unsigned>(tone), fs, ds,
                          static_cast<unsigned>(bits),
                          is_pilot ? "Pilot" : modulation_name(bits),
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
            if (is_glite) {
                write_fmt("Echo-cancelled RX capture (%u samples, relative)\r\n",
                          static_cast<unsigned>(cnt));
            } else {
                char vpp[16], dc[16];
                fmt1(vpp, sizeof(vpp), s.signal_vpp_mv);
                fmt1(dc, sizeof(dc), s.dc_offset_mv);
                write_fmt("Wire voltage capture (%u samples, Vpp=%s mV, DC=%s mV)\r\n",
                          static_cast<unsigned>(cnt), vpp, dc);
            }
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
                const char* yl = is_glite
                                     ? ((r == 0) ? "+FS  " : (r == kRows / 2) ? " 0   " : (r == kRows - 1) ? "-FS  " : "     ")
                                     : ((r == 0) ? "3.3V " : (r == kRows / 2) ? "1.6V " : (r == kRows - 1) ? "0.0V " : "     ");
                write_fmt("%s|", yl);
                for (int x = 0; x < kCols; ++x) {
                    write_str(col_y[x] == r ? "*" : " ");
                }
                write_str("|\r\n");
            }
            return;
        }
        if (std::strcmp(dsub, "spectrum") == 0) {
            const bool brief = (ntoks >= 3 && iequals(toks[2], "brief"));
            uint16_t first = 0;
            uint16_t count = kSpectrumBins;
            float spacing_hz = static_cast<float>(kSampleRateHz) / static_cast<float>(kDmtN);
            if (is_glite) {
                if (!has_stats_ || phy_.rx_num_tones == 0 || phy_.rx_fft_n == 0) {
                    write_str("% Receive band not negotiated yet (no G.992.2 spectrum telemetry).\r\n");
                    return;
                }
                first = phy_.rx_first_tone;
                count = phy_.rx_num_tones;
                spacing_hz = static_cast<float>(phy_.rx_sample_rate_hz) /
                             static_cast<float>(phy_.rx_fft_n);
            }
            if (brief) {
                static constexpr char kLevels[] = " .:-=+*#%@";
                char spark[kDmtNumTones + 1] = {};
                uint8_t peak_mag = 0;
                uint16_t peak_bin = 0;
                for (uint16_t i = 0; i < count; ++i) {
                    const uint8_t mag = raw_stats_.spectrum[i];
                    if (mag > peak_mag) { peak_mag = mag; peak_bin = i; }
                    spark[i] = kLevels[std::min<size_t>(9, static_cast<size_t>(mag) / 26u)];
                }
                spark[count] = '\0';
                char fpk[12], sp_s[12];
                fmt2(fpk, sizeof(fpk),
                     static_cast<float>(static_cast<uint32_t>(first) + peak_bin) * spacing_hz / 1000.0f);
                fmt1(sp_s, sizeof(sp_s), spacing_hz / 1000.0f);
                write_fmt("RX spectrum T%03u-T%03u  spacing=%s kHz  [%s]  peak=T%u (%s kHz, mag %u)\r\n",
                          static_cast<unsigned>(first),
                          static_cast<unsigned>(static_cast<uint32_t>(first) + count - 1u),
                          sp_s, spark, static_cast<unsigned>(static_cast<uint32_t>(first) + peak_bin),
                          fpk, static_cast<unsigned>(peak_mag));
                return;
            }
            write_fmt("Tone   Freq(kHz)  Mag   Bar\r\n");
            for (uint16_t i = 0; i < count; ++i) {
                const uint16_t tone = static_cast<uint16_t>(first + i);
                const float freq = static_cast<float>(tone) * spacing_hz / 1000.0f;
                char fs[12];
                fmt2(fs, sizeof(fs), freq);
                const uint8_t mag = raw_stats_.spectrum[i];
                const int blen = std::clamp(static_cast<int>(mag) / 8, 0, 32);
                char bar[33];
                std::memset(bar, '#', static_cast<size_t>(blen));
                bar[blen] = '\0';
                write_fmt("T%-4u   %7s    %3u   %s\r\n",
                          static_cast<unsigned>(tone), fs, static_cast<unsigned>(mag), bar);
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
        // Full-duplex: both directions run for the whole test, so there is no TX/RX phase.
        write_fmt("Bandwidth test status : %s\r\n"
                  "  TX Goodput          : %s kbps (%lu bps, %s kB / %lu bytes)\r\n"
                  "  RX Goodput          : %s kbps (%lu bps, %s kB / %lu bytes)\r\n"
                  "  Elapsed             : %s s\r\n",
                  label,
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
            if (iequals(toks[2], "wlan") || iequals(toks[2], "Wlan0")) {
                cli_print_wlan_interface(wifi_cfg_, false);
            } else if (default_role_ == NodeRole::Slave &&
                       (iequals(toks[2], "lan") || iequals(toks[2], "Lan0"))) {
                cli_print_lan_interface(cpe_cfg_, false);
            } else {
                cli_print_interfaces(dsl_cfg_, dslam_cfg_, cpe_cfg_, false);
            }
            write_str("end\r\n");
        } else cli_print_config_block(hostname_, dsl_cfg_, wifi_cfg_, dslam_cfg_, cpe_cfg_, brief);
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
        cli_print_config_block(host, saved.to_modem_config(),
                               saved.to_wifi_config(), saved.to_dslam_config(), saved.to_cpe_config(), brief);
        return;
    }
}

void SerialConsole::cli_print_wlan_status(bool brief, bool counters) {
    WifiStatus ws{};
    const bool have = net_ops_.get_wifi_status && net_ops_.get_wifi_status(ws, net_ops_.user);
    const bool is_ap = (default_role_ == NodeRole::Slave) || ws.is_ap;
    const char* admin_s = !wifi_cfg_.admin_up ? "admin-down" : (ws.state == WifiLinkState::Up ? "up" : "down");
    char ip_s[16], mask_s[16], gw_s[16], dns1_s[16], dns2_s[16];
    const uint32_t disp_ip = is_ap ? cpe_cfg_.lan_ip : ws.ip;
    if (disp_ip != 0) dslam::format_ipv4(disp_ip, ip_s, sizeof(ip_s));
    else std::snprintf(ip_s, sizeof(ip_s), "unassigned");
    dslam::format_ipv4(is_ap ? cpe::kDefaultLanMask : ws.netmask, mask_s, sizeof(mask_s));
    dslam::format_ipv4(ws.gateway, gw_s, sizeof(gw_s));
    dslam::format_ipv4(ws.dns1, dns1_s, sizeof(dns1_s));
    dslam::format_ipv4(ws.dns2, dns2_s, sizeof(dns2_s));

    if (brief) {
        write_fmt("%-10s %-7s %-11s %-9s %-19s %s\r\n",
                  "Wlan0", is_ap ? "SoftAP" : "Uplink", admin_s,
                  ws.state == WifiLinkState::Up ? "Up" : "Down",
                  ip_s, wifi_cfg_.ssid[0] ? wifi_cfg_.ssid : "(no ssid)");
        return;
    }
    if (counters) {
        if (is_ap) {
            write_fmt("Wlan0 Wi-Fi SoftAP Counters:\r\n"
                      "  Connected STAs   : %u\r\n"
                      "  RX Ethernet frms : %lu\r\n"
                      "  TX Ethernet frms : %lu\r\n"
                      "  TX drops         : %lu\r\n",
                      static_cast<unsigned>(ws.ap_clients),
                      static_cast<unsigned long>(ws.rx_ip_pkts),
                      static_cast<unsigned long>(ws.tx_ip_pkts),
                      static_cast<unsigned long>(ws.tx_drops));
        } else {
            write_fmt("Wlan0 Wi-Fi Uplink Counters:\r\n"
                      "  Connect attempts : %lu\r\n"
                      "  RX IPv4 packets  : %lu\r\n"
                      "  TX IPv4 packets  : %lu\r\n"
                      "  RX IPv6 packets  : %lu\r\n"
                      "  TX IPv6 packets  : %lu\r\n"
                      "  TX drops         : %lu\r\n",
                      static_cast<unsigned long>(ws.connect_attempts),
                      static_cast<unsigned long>(ws.rx_ip_pkts),
                      static_cast<unsigned long>(ws.tx_ip_pkts),
                      static_cast<unsigned long>(ws.rx_ipv6_pkts),
                      static_cast<unsigned long>(ws.tx_ipv6_pkts),
                      static_cast<unsigned long>(ws.tx_drops));
        }
        return;
    }
    if (is_ap) {
        write_fmt("Wlan0 is %s, line protocol is %s\r\n"
                  "  Hardware is CYW43439 Wi-Fi SoftAP, address is %02x:%02x:%02x:%02x:%02x:%02x\r\n"
                  "  SSID             : %s (%s)\r\n"
                  "  Associated STAs  : %u\r\n"
                  "  Bridged LAN      : %s / %s (Lan0)\r\n"
                  "  Frames RX / TX   : %lu / %lu (drops %lu)\r\n",
                  !wifi_cfg_.admin_up ? "administratively down" : (have ? wifi_link_state_name(ws.state) : "down"),
                  ws.state == WifiLinkState::Up ? "up" : "down",
                  ws.mac[0], ws.mac[1], ws.mac[2], ws.mac[3], ws.mac[4], ws.mac[5],
                  wifi_cfg_.ssid[0] ? wifi_cfg_.ssid : "(not configured)",
                  wifi_cfg_.psk[0] ? "WPA2-PSK" : "open",
                  static_cast<unsigned>(ws.ap_clients),
                  ip_s, mask_s,
                  static_cast<unsigned long>(ws.rx_ip_pkts),
                  static_cast<unsigned long>(ws.tx_ip_pkts),
                  static_cast<unsigned long>(ws.tx_drops));
        return;
    }
    write_fmt("Wlan0 is %s, line protocol is %s\r\n"
              "  Hardware is CYW43439 Wi-Fi STA, address is %02x:%02x:%02x:%02x:%02x:%02x\r\n"
              "  SSID             : %s (%s)\r\n"
              "  Signal RSSI      : %ld dBm\r\n"
              "  IPv4 (DHCP)      : %s / %s\r\n"
              "  Gateway          : %s\r\n"
              "  DNS servers      : %s, %s\r\n"
              "  Packets RX / TX  : %lu / %lu (drops %lu)\r\n",
              !wifi_cfg_.admin_up ? "administratively down" : (have ? wifi_link_state_name(ws.state) : "down"),
              ws.state == WifiLinkState::Up ? "up" : "down",
              ws.mac[0], ws.mac[1], ws.mac[2], ws.mac[3], ws.mac[4], ws.mac[5],
              wifi_cfg_.ssid[0] ? wifi_cfg_.ssid : "(not configured)",
              wifi_cfg_.psk[0] ? "WPA2-PSK" : "open",
              static_cast<long>(ws.rssi_dbm),
              ip_s, mask_s, gw_s, dns1_s, dns2_s,
              static_cast<unsigned long>(ws.rx_ip_pkts),
              static_cast<unsigned long>(ws.tx_ip_pkts),
              static_cast<unsigned long>(ws.tx_drops));
    if (!ws.ipv6_ll.is_zero() || !ws.ipv6_addr.is_zero()) {
        char v6a[48], v6ll[48], v6p[48];
        if (!ws.ipv6_addr.is_zero()) ipv6::format_ipv6(ws.ipv6_addr, v6a, sizeof(v6a));
        else std::snprintf(v6a, sizeof(v6a), "unassigned");
        if (!ws.ipv6_ll.is_zero()) ipv6::format_ipv6(ws.ipv6_ll, v6ll, sizeof(v6ll));
        else std::snprintf(v6ll, sizeof(v6ll), "-");
        if (!ws.ipv6_prefix.is_zero()) ipv6::format_ipv6(ws.ipv6_prefix, v6p, sizeof(v6p));
        else std::snprintf(v6p, sizeof(v6p), "-");
        write_fmt("  IPv6 (SLAAC)     : %s (LL %s, prefix %s%s)\r\n"
                  "  IPv6 RX / TX     : %lu / %lu\r\n",
                  v6a, v6ll, v6p, !ws.ipv6_prefix.is_zero() ? "/64" : "",
                  static_cast<unsigned long>(ws.rx_ipv6_pkts),
                  static_cast<unsigned long>(ws.tx_ipv6_pkts));
    }
}

void SerialConsole::cli_print_usb_status(bool brief, bool counters) {
    UsbNetStatus us{};
    if (net_ops_.get_usb_net_status) net_ops_.get_usb_net_status(us, net_ops_.user);
    char ip_s[16];
    dslam::format_ipv4(cpe_cfg_.lan_ip, ip_s, sizeof(ip_s));
    if (brief) {
        write_fmt("%-10s %-7s %-11s %-9s %-19s %s\r\n",
                  "Usb0", "USB-NCM", us.link_up ? "up" : "down",
                  us.link_up ? "Up" : "Down", ip_s, "CDC-NCM Ethernet");
        return;
    }
    if (counters) {
        write_fmt("Usb0 CDC-NCM Ethernet Counters:\r\n"
                  "  RX Ethernet frms : %lu\r\n"
                  "  TX Ethernet frms : %lu\r\n"
                  "  TX drops         : %lu\r\n",
                  static_cast<unsigned long>(us.rx_frames),
                  static_cast<unsigned long>(us.tx_frames),
                  static_cast<unsigned long>(us.tx_drops));
        return;
    }
    write_fmt("Usb0 is %s, line protocol is %s\r\n"
              "  Hardware is TinyUSB CDC-NCM Ethernet (MTU 1500)\r\n"
              "  Host NIC MAC     : %02x:%02x:%02x:%02x:%02x:%02x\r\n"
              "  CPE Gateway MAC  : %02x:%02x:%02x:%02x:%02x:%02x\r\n"
              "  Bridged LAN      : %s / 255.255.255.0 (Lan0)\r\n"
              "  Frames RX / TX   : %lu / %lu (drops %lu)\r\n",
              us.link_up ? "up" : "down", us.link_up ? "up" : "down",
              us.host_mac[0], us.host_mac[1], us.host_mac[2], us.host_mac[3], us.host_mac[4], us.host_mac[5],
              us.dev_mac[0], us.dev_mac[1], us.dev_mac[2], us.dev_mac[3], us.dev_mac[4], us.dev_mac[5],
              ip_s,
              static_cast<unsigned long>(us.rx_frames),
              static_cast<unsigned long>(us.tx_frames),
              static_cast<unsigned long>(us.tx_drops));
}

void SerialConsole::cli_print_lan_status(bool brief) {
    char ip_s[16], pool_lo[16], pool_hi[16];
    dslam::format_ipv4(cpe_cfg_.lan_ip, ip_s, sizeof(ip_s));
    const uint32_t net = cpe_cfg_.lan_ip & cpe::kDefaultLanMask;
    dslam::format_ipv4(net | cpe::kDhcpPoolStart, pool_lo, sizeof(pool_lo));
    dslam::format_ipv4(net | (cpe::kDhcpPoolStart + cpe::kMaxDhcpLeases - 1u), pool_hi, sizeof(pool_hi));
    if (brief) {
        write_fmt("%-10s %-7s %-11s %-9s %-19s %s\r\n",
                  "Lan0", "Gateway", "up", "Up", ip_s, "Usb0 + Wlan0 DHCP/NAT");
        return;
    }
    write_fmt("Lan0 is up, line protocol is up\r\n"
              "  IPv4 Gateway     : %s / 255.255.255.0\r\n"
              "  DHCPv4 Pool      : %s - %s (DNS proxy %s)\r\n"
              "  Member Ports     : Usb0 (CDC-NCM), Wlan0 (CYW43 SoftAP)\r\n",
              ip_s, pool_lo, pool_hi, ip_s);
    if (cpe_cfg_.ipv6_enabled) {
        cpe::CpeStats cst{};
        CoreAtmBridgeCounters br{};
        if (net_ops_.get_cpe_stats && net_ops_.get_cpe_stats(cst, br, 0, net_ops_.user)) {
            char v6ll[48], v6g[48], v6p[48];
            ipv6::format_ipv6(cst.lan_ipv6_ll, v6ll, sizeof(v6ll));
            if (!cst.lan_ipv6_addr.is_zero()) ipv6::format_ipv6(cst.lan_ipv6_addr, v6g, sizeof(v6g));
            else std::snprintf(v6g, sizeof(v6g), "unassigned");
            if (!cst.lan_ipv6_prefix.is_zero()) ipv6::format_ipv6(cst.lan_ipv6_prefix, v6p, sizeof(v6p));
            else std::snprintf(v6p, sizeof(v6p), "pending DHCPv6-PD");
            write_fmt("  IPv6 Gateway     : %s (LL %s)\r\n"
                      "  IPv6 SLAAC /64   : %s%s\r\n",
                      v6g, v6ll, v6p, !cst.lan_ipv6_prefix.is_zero() ? "/64" : "");
        }
    }
}

void SerialConsole::cli_print_config_block(const char* host, const ModemConfig& cfg,
                                           const WifiConfig& wifi, const dslam::DslamConfig& dslam,
                                           const cpe::CpeConfig& cpe, bool brief) {
    write_str("!\r\n");
    if (!brief || std::strcmp(host, default_node_name_) != 0) {
        write_fmt("hostname %s\r\n!\r\n", host);
    }
    if (default_role_ != NodeRole::Slave) {
        bool has_default_user = false;
        bool default_user_matches = false;
        for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
            if (!dslam.accounts[i].active()) continue;
            if (std::strcmp(dslam.accounts[i].username, dslam::kDefaultPppUser) == 0) {
                has_default_user = true;
                default_user_matches = (std::strcmp(dslam.accounts[i].password, dslam::kDefaultPppPass) == 0);
            }
        }
        bool emitted_user = false;
        if (!has_default_user) {
            write_fmt("no username %s\r\n", dslam::kDefaultPppUser);
            emitted_user = true;
        }
        for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
            if (!dslam.accounts[i].active()) continue;
            const bool is_def = (std::strcmp(dslam.accounts[i].username, dslam::kDefaultPppUser) == 0) && default_user_matches;
            if (!brief || !is_def) {
                write_fmt("username %s password %s\r\n",
                          dslam.accounts[i].username, dslam.accounts[i].password);
                emitted_user = true;
            }
        }
        if (emitted_user) write_str("!\r\n");
    }
    cli_print_interfaces(cfg, dslam, cpe, brief);
    write_str("!\r\n");
    cli_print_wlan_interface(wifi, brief);
    if (default_role_ == NodeRole::Slave) {
        write_str("!\r\n");
        cli_print_lan_interface(cpe, brief);
    }
    write_str("!\r\nend\r\n");
}

void SerialConsole::cli_print_wlan_interface(const WifiConfig& wifi, bool brief) {
    const bool is_slave = (default_role_ == NodeRole::Slave);
    write_str("interface Wlan0\r\n");
    if (wifi.ssid[0]) {
        if (!brief || !is_slave || std::strcmp(wifi.ssid, "SPLDSL-CPE") != 0) {
            write_fmt(" ssid %s\r\n", wifi.ssid);
        }
    } else if (is_slave) {
        write_str(" no ssid\r\n");
    }
    if (wifi.psk[0]) {
        if (!brief || !is_slave || std::strcmp(wifi.psk, "spldsl1234") != 0) {
            write_fmt(" wpa-psk %s\r\n", wifi.psk);
        }
    } else if (is_slave) {
        write_str(" no wpa-psk\r\n");
    }
    const bool def_up = is_slave;
    if (!brief || wifi.admin_up != def_up) {
        write_fmt(" %sshutdown\r\n", wifi.admin_up ? "no " : "");
    }
}

void SerialConsole::cli_print_lan_interface(const cpe::CpeConfig& cpe, bool brief) {
    write_str("interface Lan0\r\n");
    if (!brief || cpe.lan_ip != cpe::kDefaultLanIp) {
        char ip_s[16];
        dslam::format_ipv4(cpe.lan_ip, ip_s, sizeof(ip_s));
        write_fmt(" ip address %s\r\n", ip_s);
    }
}

void SerialConsole::cli_print_interfaces(const ModemConfig& cfg, const dslam::DslamConfig& dslam,
                                         const cpe::CpeConfig& cpe, bool brief) {
    ModemConfig def{};
    def.role = default_role_;
    def.operating_mode = (default_role_ == NodeRole::Slave)
                             ? OperatingMode::Auto
                             : OperatingMode::Glite;
    write_str("interface DSL0\r\n");
    // Emit `dsl operating-mode` first so replaying this block under `configure terminal`
    // switches mode before mode-specific commands (sra, tone, max-modulation, tdd-timeout).
    if (!brief || cfg.operating_mode != def.operating_mode) {
        write_fmt(" dsl operating-mode %s\r\n", operating_mode_cli_name(cfg.operating_mode));
    }
    const bool is_master = (default_role_ != NodeRole::Slave);
    const bool allow_margin_mod = (cfg.operating_mode == OperatingMode::Glite) ||
                                  (cfg.operating_mode == OperatingMode::Auto && !is_master) ||
                                  (cfg.operating_mode == OperatingMode::Spldsl && is_master);
    if (allow_margin_mod && (!brief || cfg.snr_margin_db != def.snr_margin_db)) {
        write_fmt(" dsl target-snr-margin %u\r\n", static_cast<unsigned>(cfg.snr_margin_db));
    }
    if (allow_margin_mod && (!brief || cfg.max_mod_bits != def.max_mod_bits)) {
        write_fmt(" dsl max-modulation %s\r\n", mod_cli_name(cfg.max_mod_bits));
    }
    if ((cfg.operating_mode == OperatingMode::Spldsl || cfg.operating_mode == OperatingMode::Auto) &&
        (!brief || cfg.sra_enabled != def.sra_enabled)) {
        write_fmt(" %sdsl sra\r\n", cfg.sra_enabled ? "" : "no ");
    }
    if (cfg.operating_mode == OperatingMode::Spldsl && is_master &&
        (!brief || cfg.tone_mask != def.tone_mask)) {
        if (cfg.tone_mask == kDefaultToneMask) {
            write_str(" dsl tone all\r\n");
        } else {
            write_str(" dsl tone all\r\n");
            for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
                if ((cfg.tone_mask & (1u << k)) == 0) {
                    write_fmt(" no dsl tone %u\r\n", static_cast<unsigned>(k));
                }
            }
        }
    }
    if ((cfg.operating_mode == OperatingMode::Spldsl ||
         cfg.operating_mode == OperatingMode::Css ||
         cfg.operating_mode == OperatingMode::Auto) &&
        (!brief || cfg.tdd_slot_us != def.tdd_slot_us)) {
        write_fmt(" dsl tdd-timeout %lu\r\n", static_cast<unsigned long>(cfg.tdd_slot_us / 1000u));
    }
    if (!brief || cfg.stats_interval_us != def.stats_interval_us) {
        write_fmt(" dsl stats-interval %lu\r\n", static_cast<unsigned long>(cfg.stats_interval_us / 1000u));
    }
    if (is_master) {
        if (!brief || dslam.vpi != 8 || dslam.vci != 35) {
            write_fmt(" pvc %u/%u\r\n", static_cast<unsigned>(dslam.vpi), static_cast<unsigned>(dslam.vci));
        }
        if (!brief || dslam.encap != dslam::AtmEncap::Auto) {
            write_fmt(" encapsulation %s\r\n", dslam::atm_encap_name(dslam.encap));
        }
        char ipbuf[16];
        if (!brief || dslam.local_ip != dslam::kDefaultLocalIp) {
            dslam::format_ipv4(dslam.local_ip, ipbuf, sizeof(ipbuf));
            write_fmt(" pppoe local-ip %s\r\n", ipbuf);
        }
        if (!brief || dslam.peer_ip != dslam::kDefaultPeerIp) {
            dslam::format_ipv4(dslam.peer_ip, ipbuf, sizeof(ipbuf));
            write_fmt(" pppoe peer-ip %s\r\n", ipbuf);
        }
        if (dslam.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
            write_str(" no ipv6 enable\r\n");
        } else {
            if (!brief) write_str(" ipv6 enable\r\n");
            if (!brief || dslam.ipv6_mode != ipv6::Ipv6Mode::NdpProxy) {
                write_fmt(" ipv6 mode %s\r\n", ipv6::ipv6_mode_name(dslam.ipv6_mode));
            }
        }
        const ipv6::Ipv6Addr eff_pfx = dslam.ipv6_ula_prefix.is_zero()
                                           ? ipv6::kDefaultUlaPrefix
                                           : dslam.ipv6_ula_prefix;
        if (!brief || eff_pfx != ipv6::kDefaultUlaPrefix) {
            char pfx_s[48];
            ipv6::format_ipv6(eff_pfx, pfx_s, sizeof(pfx_s));
            write_fmt(" ipv6 prefix %s/64\r\n", pfx_s);
        }
    } else {
        if (!brief || cpe.vpi != 8 || cpe.vci != 35) {
            write_fmt(" pvc %u/%u\r\n", static_cast<unsigned>(cpe.vpi), static_cast<unsigned>(cpe.vci));
        }
        if (!brief || cpe.encap != dslam::AtmEncap::Auto) {
            write_fmt(" encapsulation %s\r\n", dslam::atm_encap_name(cpe.encap));
        }
        if (!brief ||
            std::strcmp(cpe.username, dslam::kDefaultPppUser) != 0 ||
            std::strcmp(cpe.password, dslam::kDefaultPppPass) != 0) {
            write_fmt(" pppoe username %s password %s\r\n", cpe.username, cpe.password);
        }
        if (!brief || !cpe.ipv6_enabled) {
            write_fmt(" %sipv6 enable\r\n", cpe.ipv6_enabled ? "" : "no ");
        }
    }
    if (!brief || !cfg.admin_up) {
        write_fmt(" %sshutdown\r\n", cfg.admin_up ? "no " : "");
    }
}

void SerialConsole::cli_start_ip_ping(uint32_t dst_ip, uint8_t count, uint64_t now_us) {
    if (!net_ops_.send_icmp_echo) {
        write_str("% ICMP ping is not available on this target.\r\n");
        return;
    }
    ip_ping_active_ = true;
    ip_ping_waiting_ = false;
    ip_ping_is_v6_ = false;
    ip_ping_dst_ = dst_ip;
    ip_ping_total_ = count;
    ip_ping_sent_ = 0;
    ip_ping_ok_ = 0;
    ip_ping_id_ = static_cast<uint16_t>((ip_ping_id_ + 1u) | 0x4000u);
    ip_ping_seq_ = 0;
    ip_ping_rtt_min_ms_ = 0;
    ip_ping_rtt_max_ms_ = 0;
    ip_ping_rtt_sum_ms_ = 0;
    ip_ping_next_send_us_ = now_us;
    char ip_s[16];
    dslam::format_ipv4(dst_ip, ip_s, sizeof(ip_s));
    write_fmt("Type escape sequence to abort.\r\n"
              "Sending %u, 60-byte ICMP Echos to %s, timeout is 1 second:\r\n",
              static_cast<unsigned>(count), ip_s);
    cli_send_next_ip_ping(now_us);
}

void SerialConsole::cli_start_ipv6_ping(const ipv6::Ipv6Addr& dst_ip, uint8_t count, uint64_t now_us) {
    if (!net_ops_.send_icmp6_echo) {
        write_str("% ICMPv6 ping is not available on this target.\r\n");
        return;
    }
    ip_ping_active_ = true;
    ip_ping_waiting_ = false;
    ip_ping_is_v6_ = true;
    ip_ping_dst6_ = dst_ip;
    ip_ping_total_ = count;
    ip_ping_sent_ = 0;
    ip_ping_ok_ = 0;
    ip_ping_id_ = static_cast<uint16_t>((ip_ping_id_ + 1u) | 0x4000u);
    ip_ping_seq_ = 0;
    ip_ping_rtt_min_ms_ = 0;
    ip_ping_rtt_max_ms_ = 0;
    ip_ping_rtt_sum_ms_ = 0;
    ip_ping_next_send_us_ = now_us;
    char ip_s[48];
    ipv6::format_ipv6(dst_ip, ip_s, sizeof(ip_s));
    write_fmt("Type escape sequence to abort.\r\n"
              "Sending %u, 80-byte ICMPv6 Echos to %s, timeout is 1 second:\r\n",
              static_cast<unsigned>(count), ip_s);
    cli_send_next_ip_ping(now_us);
}

void SerialConsole::cli_send_next_ip_ping(uint64_t now_us) {
    ++ip_ping_sent_;
    ++ip_ping_seq_;
    ip_ping_sent_us_ = now_us;
    ip_ping_waiting_ = true;
    const bool ok = ip_ping_is_v6_
                        ? (net_ops_.send_icmp6_echo &&
                           net_ops_.send_icmp6_echo(ip_ping_dst6_, ip_ping_id_, ip_ping_seq_, now_us, net_ops_.user))
                        : (net_ops_.send_icmp_echo &&
                           net_ops_.send_icmp_echo(ip_ping_dst_, ip_ping_id_, ip_ping_seq_, now_us, net_ops_.user));
    if (!ok) {
        ip_ping_waiting_ = false;
        if (monitor_view_ == MonitorView::None) write_str(".");
        if (ip_ping_sent_ >= ip_ping_total_) {
            cli_finish_ip_ping(now_us, false);
        } else {
            ip_ping_next_send_us_ = now_us + 250000ULL;
        }
    }
}

void SerialConsole::cli_finish_ip_ping(uint64_t now_us, bool aborted) {
    ip_ping_active_ = false;
    ip_ping_waiting_ = false;
    write_str("\r\n");
    uint8_t sent = ip_ping_sent_ > 0 ? ip_ping_sent_ : 1;
    uint32_t pct = (static_cast<uint32_t>(ip_ping_ok_) * 100u) / static_cast<uint32_t>(sent);
    if (ip_ping_ok_ > 0) {
        uint32_t avg = ip_ping_rtt_sum_ms_ / ip_ping_ok_;
        write_fmt("Success rate is %lu percent (%u/%u), round-trip min/avg/max = %lu/%lu/%lu ms%s\r\n",
                  static_cast<unsigned long>(pct),
                  static_cast<unsigned>(ip_ping_ok_), static_cast<unsigned>(ip_ping_sent_),
                  static_cast<unsigned long>(ip_ping_rtt_min_ms_),
                  static_cast<unsigned long>(avg),
                  static_cast<unsigned long>(ip_ping_rtt_max_ms_),
                  aborted ? " (aborted)" : "");
    } else {
        write_fmt("Success rate is 0 percent (0/%u)%s\r\n",
                  static_cast<unsigned>(ip_ping_sent_),
                  aborted ? " (aborted)" : "");
    }
    (void)now_us;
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
              "Sending %u, DSL echo probes over dsl 0, timeout is 2 seconds:\r\n",
              static_cast<unsigned>(count));
    cli_send_next_ping(now_us);
}

void SerialConsole::cli_send_next_ping(uint64_t now_us) {
    ++ping_sent_;
    // Dedicated G.992.2 ATM echo probe: the peer's transceiver replies with PingReply
    // directly, so the probe never shows up as a chat message on the peer and never
    // consumes an ARQ message sequence number.
    ping_id_ = static_cast<uint8_t>((ping_id_ + 1u) & 0xFFu);
    if (ping_id_ == 0) ping_id_ = 1;
    ping_sent_us_ = now_us;
    ping_waiting_ack_ = true;

    uint8_t pkt[2] = {static_cast<uint8_t>(BleMsgType::Ping), ping_id_};
    if (!tx_fn_ || !tx_fn_(pkt, sizeof(pkt), user_)) {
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
            write_str(start ? "Bandwidth test started (12 s full-duplex, both directions; 'show bandwidth' or Ctrl-C to stop).\r\n"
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
        const bool is_glite = (phy_.active_mode == OperatingMode::Glite);
        int fails = 0;
        int warns = 0;
        auto check = [&](const char* name, const char* val, const char* st) {
            if (std::strcmp(st, "FAIL") == 0) ++fails;
            else if (std::strcmp(st, "WARN") == 0) ++warns;
            write_fmt("  %-20s %-18s [%s]\r\n", name, val, st);
        };

        char v[48];
        write_fmt("%s Copper Line Qualification Test (dsl 0):\r\n",
                  operating_mode_display_name(phy_.active_mode));
        check("Link state", link_state_name(raw_stats_.link_state), linked ? "PASS" : "FAIL");

        char num[16];
        fmt1(num, sizeof(num), s.snr_db);
        std::snprintf(v, sizeof(v), "%s dB", num);
        check("Line SNR", v, s.snr_db >= 14.0f ? "PASS" : (s.snr_db >= 8.0f ? "WARN" : "FAIL"));

        fmt1(num, sizeof(num), s.attenuation_db);
        std::snprintf(v, sizeof(v), "%s dB", num);
        check("Est. attenuation", v, s.attenuation_db <= 18.0f ? "PASS" : (s.attenuation_db <= 28.0f ? "WARN" : "FAIL"));

        format_est_line_length(v, sizeof(v), s.attenuation_db, linked);
        check("Est. line length", v, "INFO");

        if (is_glite) {
            if (raw_stats_.clock_drift_ppm != 0.0f) {
                fmt1(num, sizeof(num), s.clock_drift_ppm);
                std::snprintf(v, sizeof(v), "%s ppm", num);
                check("Clock drift", v,
                      std::fabs(s.clock_drift_ppm) <= 40.0f ? "PASS" : (std::fabs(s.clock_drift_ppm) <= 100.0f ? "WARN" : "FAIL"));
            } else {
                write_str("  Clock drift          not yet estimated [INFO]\r\n");
            }

            if (phy_.rx_num_tones > 0) {
                std::snprintf(v, sizeof(v), "%u / %u",
                              static_cast<unsigned>(raw_stats_.active_tones),
                              static_cast<unsigned>(phy_.rx_num_tones));
                check("Active data tones", v, "INFO");
            } else {
                write_str("  Active data tones    band not yet negotiated [INFO]\r\n");
            }
            check("ATM delineation", phy_.g992_atm_sync ? "SYNC" : "HUNT",
                  phy_.g992_atm_sync ? "PASS" : "FAIL");
        } else {
            fmt1(num, sizeof(num), s.signal_vpp_mv);
            std::snprintf(v, sizeof(v), "%s mV", num);
            check("Signal Vpp", v, s.signal_vpp_mv >= 200.0f ? "PASS" : (s.signal_vpp_mv >= 60.0f ? "WARN" : "FAIL"));
            fmt1(num, sizeof(num), s.dc_offset_mv);
            std::snprintf(v, sizeof(v), "%s mV", num);
            check("DC offset", v, std::fabs(s.dc_offset_mv - 1650.0f) <= 250.0f ? "PASS" : "WARN");
            fmt1(num, sizeof(num), s.clock_drift_ppm);
            std::snprintf(v, sizeof(v), "%s ppm", num);
            check("Clock drift", v,
                  std::fabs(s.clock_drift_ppm) <= 40.0f ? "PASS" : (std::fabs(s.clock_drift_ppm) <= 100.0f ? "WARN" : "FAIL"));
        }

        uint32_t rx_f = raw_stats_.rx_frames_total - counter_base_rx_;
        uint32_t crc_e = raw_stats_.crc_errors_total - counter_base_crc_;
        uint32_t att = rx_f + crc_e;
        float err_pct = att > 0 ? (100.0f * static_cast<float>(crc_e) / static_cast<float>(att)) : 0.0f;
        fmt2(num, sizeof(num), err_pct);
        std::snprintf(v, sizeof(v), "%s%% (%lu/%lu)", num, static_cast<unsigned long>(crc_e), static_cast<unsigned long>(att));
        check("RX error rate", v, err_pct <= 1.0f ? "PASS" : (err_pct <= 5.0f ? "WARN" : "FAIL"));

        std::snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(phy_.tx_stalls - counter_base_phy_.tx_stalls));
        check("TX DMA stalls", v, phy_.tx_stalls == counter_base_phy_.tx_stalls ? "PASS" : "WARN");
        std::snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(phy_.adc_overs - counter_base_phy_.adc_overs));
        check("ADC overruns", v, phy_.adc_overs == counter_base_phy_.adc_overs ? "PASS" : "WARN");
        if (is_glite) {
            std::snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(phy_.rx_slips - counter_base_phy_.rx_slips));
            check("RX ring slips", v, phy_.rx_slips == counter_base_phy_.rx_slips ? "PASS" : "WARN");
            std::snprintf(v, sizeof(v), "%lu us", static_cast<unsigned long>(phy_.demod_max_us));
            check("Worst symbol time", v,
                  phy_.demod_max_us <= 246 ? "PASS" : (phy_.demod_max_us <= 492 ? "WARN" : "FAIL"));
        }

        const char* verdict = (fails > 0) ? "FAIL" : (warns > 0 ? "WARN" : "PASS");
        write_fmt("Result: %s (%d fail, %d warn)\r\n", verdict, fails, warns);
        add_log(now_us, "Line test: %s (%dF/%dW)", verdict, fails, warns);
        return;
    }

    if (std::strcmp(sub, "tones") == 0) {
        if (has_stats_ && phy_.active_mode == OperatingMode::Css) {
            write_str("Tone Qualification Test: N/A (active mode is CSS-SF4)\r\n");
            return;
        }
        const bool is_glite = !has_stats_ || (phy_.active_mode == OperatingMode::Glite);
        if (is_glite) {
            if (!has_stats_ || phy_.rx_num_tones == 0) {
                write_str("G.992.2 Tone Qualification Test: FAIL (receive band not negotiated yet)\r\n");
                return;
            }
            const ModemConfig& eff = has_stats_ ? phy_.live_cfg : dsl_cfg_;
            const uint16_t first = phy_.rx_first_tone;
            const uint16_t count = phy_.rx_num_tones;
            const uint16_t pilot = phy_.rx_pilot_tone;
            size_t allowed = 0, loaded = 0, zero_bit = 0;
            float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
            uint16_t min_tone = first, max_tone = first;

            for (uint16_t i = 0; i < count; ++i) {
                if (static_cast<uint16_t>(first + i) == pilot) continue;
                ++allowed;
                const float db = static_cast<float>(s.snr_per_tone[i]) * 0.25f;
                const uint8_t bits = raw_stats_.bits_per_tone[i];
                sum_snr += db;
                if (db < min_snr) { min_snr = db; min_tone = static_cast<uint16_t>(first + i); }
                if (db > max_snr) { max_snr = db; max_tone = static_cast<uint16_t>(first + i); }
                if (bits > 0) ++loaded;
                else ++zero_bit;
            }

            const float avg_snr = allowed > 0 ? (sum_snr / static_cast<float>(allowed)) : 0.0f;
            char min_s[16], avg_s[16], max_s[16], rate_s[16];
            fmt1(min_s, sizeof(min_s), allowed > 0 ? min_snr : 0.0f);
            fmt1(avg_s, sizeof(avg_s), avg_snr);
            fmt1(max_s, sizeof(max_s), allowed > 0 ? max_snr : 0.0f);
            fmt1(rate_s, sizeof(rate_s), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);

            const char* verdict = (!linked || loaded == 0) ? "FAIL"
                                : (zero_bit > allowed / 2 || min_snr < 8.0f) ? "WARN" : "PASS";
            write_fmt("ITU-T G.992.2 Tone Qualification Test (margin target %u dB, cap %s):\r\n"
                      "  RX band          : T%u-T%u (%u data tones + pilot T%u)\r\n"
                      "  Allowed / Loaded : %u / %u data tones (%u unloaded)\r\n"
                      "  SNR min/avg/max  : %s dB (T%u) / %s dB / %s dB (T%u)\r\n"
                      "  Negotiated RX    : %s kbps payload\r\n"
                      "Result: %s\r\n",
                      static_cast<unsigned>(eff.snr_margin_db),
                      modulation_name(eff.max_mod_bits),
                      static_cast<unsigned>(first),
                      static_cast<unsigned>(static_cast<uint32_t>(first) + count - 1u),
                      static_cast<unsigned>(allowed), static_cast<unsigned>(pilot),
                      static_cast<unsigned>(allowed), static_cast<unsigned>(loaded), static_cast<unsigned>(zero_bit),
                      min_s, static_cast<unsigned>(min_tone), avg_s, max_s, static_cast<unsigned>(max_tone),
                      rate_s, verdict);
            add_log(now_us, "Tone test: %s (%u/%u loaded)", verdict,
                    static_cast<unsigned>(loaded), static_cast<unsigned>(allowed));
        } else {
            const ModemConfig& eff = has_stats_ ? phy_.live_cfg : dsl_cfg_;
            size_t allowed = 0, loaded = 0, zero_bit = 0;
            float min_snr = 999.0f, max_snr = -999.0f, sum_snr = 0.0f;
            uint16_t min_tone = kDmtFirstTone, max_tone = kDmtFirstTone;
            for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
                if (k == kDmtPilotToneA || k == kDmtPilotToneB) continue;
                if ((eff.tone_mask & (1u << k)) == 0) continue;
                ++allowed;
                const float db = static_cast<float>(s.snr_per_tone[k]) * 0.25f;
                const uint8_t bits = raw_stats_.bits_per_tone[k];
                sum_snr += db;
                if (db < min_snr) { min_snr = db; min_tone = static_cast<uint16_t>(k); }
                if (db > max_snr) { max_snr = db; max_tone = static_cast<uint16_t>(k); }
                if (bits > 0) ++loaded;
                else ++zero_bit;
            }
            const float avg_snr = allowed > 0 ? (sum_snr / static_cast<float>(allowed)) : 0.0f;
            char min_s[16], avg_s[16], max_s[16], rate_s[16];
            fmt1(min_s, sizeof(min_s), allowed > 0 ? min_snr : 0.0f);
            fmt1(avg_s, sizeof(avg_s), avg_snr);
            fmt1(max_s, sizeof(max_s), allowed > 0 ? max_snr : 0.0f);
            fmt1(rate_s, sizeof(rate_s), static_cast<float>(raw_stats_.rx_bitrate_bps) / 1000.0f);
            const char* verdict = (!linked || loaded == 0) ? "FAIL"
                                : (zero_bit > allowed / 2 || min_snr < 8.0f) ? "WARN" : "PASS";
            write_fmt("SPLDSL TDD-DMT Tone Qualification Test (margin target %u dB, cap %s):\r\n"
                      "  Allowed / Loaded : %u / %u data tones (%u unloaded)\r\n"
                      "  SNR min/avg/max  : %s dB (T%u) / %s dB / %s dB (T%u)\r\n"
                      "  Raw RX bitrate   : %s kbps\r\n"
                      "Result: %s\r\n",
                      static_cast<unsigned>(eff.snr_margin_db),
                      modulation_name(eff.max_mod_bits),
                      static_cast<unsigned>(allowed), static_cast<unsigned>(loaded), static_cast<unsigned>(zero_bit),
                      min_s, static_cast<unsigned>(min_tone), avg_s, max_s, static_cast<unsigned>(max_tone),
                      rate_s, verdict);
            add_log(now_us, "Tone test: %s (%u/%u loaded)", verdict,
                    static_cast<unsigned>(loaded), static_cast<unsigned>(allowed));
        }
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

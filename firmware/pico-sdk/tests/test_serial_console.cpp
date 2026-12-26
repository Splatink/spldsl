#include "serial_console.hpp"
#include "spldsl/version.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace spldsl;

namespace {

struct Harness {
    std::string out;
    std::vector<std::vector<uint8_t>> tx_packets;

    static void on_out(const uint8_t* data, size_t len, void* user) {
        auto* h = static_cast<Harness*>(user);
        h->out.append(reinterpret_cast<const char*>(data), len);
    }

    static bool on_tx(const uint8_t* data, size_t len, void* user) {
        auto* h = static_cast<Harness*>(user);
        h->tx_packets.emplace_back(data, data + len);
        return true;
    }

    void clear_out() { out.clear(); }
    void clear_tx() { tx_packets.clear(); }
};

void feed_str(SerialConsole& c, const char* s, uint64_t& t_us) {
    while (*s) {
        c.on_rx_byte(static_cast<uint8_t>(*s++), t_us);
        t_us += 1000;
    }
}

StatsSnapshot make_showtime_stats() {
    StatsSnapshot s;
    s.link_state = LinkState::Showtime;
    s.active_tones = 26;
    s.max_mod_bits = 6;
    s.tx_bitrate_bps = 412000;
    s.rx_bitrate_bps = 398000;
    s.snr_db = 26.5f;
    s.attenuation_db = 8.4f;
    s.preamble_noise_mv = 12.3f;
    s.signal_vpp_mv = 2400.0f;
    s.dc_offset_mv = 1650.0f;
    s.noise_floor_db = -58.2f;
    s.rc_rise_time_us = 3.2f;
    s.clock_drift_ppm = 1.5f;
    s.fec_corrected_total = 42;
    s.crc_errors_total = 1;
    s.tx_frames_total = 120;
    s.rx_frames_total = 119;
    s.rtt_ms = 18;
    s.tx_duration_us = 14200;
    s.demod_us = 9100;
    for (size_t i = 0; i < kScopeSamples; ++i) {
        s.scope[i] = static_cast<int8_t>((i % 8 < 4) ? 60 : -60);
    }
    for (size_t i = kDmtFirstTone; i <= kDmtLastTone; ++i) {
        s.snr_per_tone[i] = 104; // 26.0 dB
        s.bits_per_tone[i] = (i == kDmtPilotToneA || i == kDmtPilotToneB) ? 0 : 6;
        s.spectrum[i] = 160;
    }
    return s;
}

void test_ios_workflows() {
    Harness h;
    SerialConsole c("R", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;
    c.on_stats_update(make_showtime_stats(), PhyCounters{}, t);
    auto run = [&](const char* input) {
        h.clear_out();
        feed_str(c, input, t);
        return h.out;
    };
    auto expect = [&](const char* input, const char* text) {
        const auto output = run(input);
        if (output.find(text) == std::string::npos) {
            std::fprintf(stderr, "Expected [%s] in [%s]\n", text, output.c_str());
            assert(false);
        }
    };
    expect("\r\nsh priv\r", "level is 1\r\nR>");
    for (auto cmd : {"conf t\r", "sh run\r", "monitor\r", "test line\r", "wr mem\r", "do enable\r"}) {
        expect(cmd, "Invalid input");
        assert(c.cli_mode() == SerialConsole::CliMode::User);
    }
    expect("show version\r", "SPLDSL Firmware " SPLDSL_BUILD_VERSION " (");
    expect("show version brief extra\r", "Invalid input");
    assert(c.cli_mode() == SerialConsole::CliMode::User);
    expect("\032en\rsh priv\r", "level is 15\r\nR#");
    expect("sh i\r", "Ambiguous command");
    expect("sh ip int\r", "Incomplete command");
    expect("sh ip int br extra\r", "               ^\r\n% Invalid input");
    expect("ping 10.0.0.1\r", "Invalid input");
    expect("test dsl ping 10.0.0.1\r", "Invalid input");
    expect("test dsl ping 2 more\r", "Invalid input");
    expect("send ?\025", "LINE");
    expect("test band s\r", "Ambiguous command");
    assert(h.tx_packets.empty());

    expect("term len 3\rsh run\r", "--More--");
    expect("\r", "--More--");
    expect(" ", "--More--");
    expect("q", "R#");
    expect("term len 0\rsh run | i ^interface\r", "interface DSL0\r\ninterface Ethernet0\r\nR#");
    assert(run("sh run | ex ^interface\r").find("interface DSL0") == std::string::npos);
    expect("sh run | b ^interface Ethernet0\r", "\r\ninterface Ethernet0\r\n ip address");
    expect("sh run int e0\r", "interface Ethernet0");
    assert(h.out.find("interface DSL0") == std::string::npos);
    expect("sh history\r", "sh run int e0");
    expect("sh term\r", "Length: 0 lines");
    expect("conf\r", "[terminal]?");
    expect("\rhostname ?", "WORD");
    assert(h.out.find("<cr>") == std::string::npos);
    expect("Edge ?","<cr>");
    expect("\r", "Edge(config)#");
    expect("int dsl 1\r", "Invalid input");
    expect("int d0\r", "Edge(config-if)#");
    for (auto cmd : {"shutdown extra\r", "dsl target-snr-margin 6junk\r",
                     "dsl tone-range 2 28 extra\r", "dsl stats-interval 999999999999\r",
                     "no dsl tone 3junk\r", "do conf t\r"}) {
        expect(cmd, "Invalid input");
    }
    assert(c.dsl_config().admin_up && h.tx_packets.empty());
    expect("dsl target-snr-margin 5\rno dsl tone 29\r!\rint e0\rshut\r", "Edge(config-if)#");
    assert(c.dsl_config().admin_up && !c.net_config().admin_up);
    expect("ip addr 192.168.10.2//24\r", "Invalid input");
    expect("ip addr 192.168.10.2/24\rdo sh ip int br\r", "192.168.10.2");
    expect("ip default-gateway 192.168.10.1\r", "Edge(config)#");
    expect("end\rsh run\r", "end\r\nEdge#");
    const auto body = h.out.substr(h.out.find("!\r\n"));
    const auto config = body.substr(0, body.find("end\r\n")+5);
    run("conf t\rno hostname\rint d0\rdefault\rno dsl tone 4\rint e0\rdefault\rno ip default-gateway\r");
    assert(run(config.c_str()).find('%') == std::string::npos);
    assert(c.cli_mode() == SerialConsole::CliMode::Exec);
    assert(run("sh run\r").find(config) != std::string::npos);

    bool reboot = false;
    c.set_reboot_handler([](void* u) { *static_cast<bool*>(u) = true; }, &reboot);
    const std::string too_long = "reload" + std::string(100, ' ');
    expect((too_long+"\r").c_str(), "Command discarded");
    expect("reload extra\r", "Invalid input");
    expect("reload\r\n", "Save? [yes/no]");
    expect("yes\r", "not available");
    expect("reload\rn\r", "[confirm]");
    expect("\003", "Edge#");
    assert(!reboot);
    expect("disable\r", "Edge>");
    expect("en\rreload\r", "Save?");
    c.on_usb_disconnected();
    expect("\r\n", "Edge>");
    assert(!reboot);
    bool can_save = false;
    ConfigStoreOps ops{};
    ops.user = &can_save;
    ops.save = [](const PersistedConfig& cfg, void* u) {
        return cfg.is_valid() && *static_cast<bool*>(u);
    };
    c.set_config_store(ops);
    expect("en\rreload\ryes\r", "Error writing");
    assert(!reboot && h.out.find("[confirm]") == std::string::npos);
    can_save = true;
    expect("reload\ry\r", "[OK]");
    assert(!reboot && h.out.find("[confirm]") != std::string::npos);
    expect("\003reload\r", "[confirm]");
    assert(h.out.find("Save?") == std::string::npos);
    expect("\r", "Reloading");
    assert(reboot);

    SerialConsole blocked("R", NodeRole::Master, Harness::on_out, nullptr, &h);
    h.clear_out();
    feed_str(blocked, "\ren\rconf t\rint d0\rshutdown\r", t);
    assert(blocked.dsl_config().admin_up && h.out.find("Change discarded") != std::string::npos);
    std::printf("  [PASS] IOS privileges, grammar, paging, filters, config replay and dialogs\n");
}

void test_console_session_lifecycle() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;

    assert(!console.session_active());

    // Stats update while idle emits no unsolicited binary frames
    h.clear_out();
    auto snap = make_showtime_stats();
    PhyCounters phy;
    phy.tx_dur_us = 14200;
    phy.demod_us = 9100;
    console.on_stats_update(snap, phy, t);
    assert(h.out.empty());

    // Pressing Enter starts the Cisco IOS CLI session at '>'
    h.clear_out();
    console.on_rx_byte('\r', t += 10000);
    assert(console.session_active());
    assert(h.out.find("SPLDSL Console " SPLDSL_BUILD_VERSION) != std::string::npos);
    assert(h.out.find("SPLDSL-PICO-A>") != std::string::npos);

    // `exit` closes session cleanly; pressing Enter reconnects
    h.clear_out();
    feed_str(console, "exit\r", t);
    assert(!console.session_active());
    assert(h.out.find("Console session closed") != std::string::npos);

    h.clear_out();
    console.on_rx_byte('\r', t += 10000);
    assert(console.session_active());
    assert(h.out.find("SPLDSL-PICO-A>") != std::string::npos);

    // USB disconnect closes session and resets mode
    feed_str(console, "en\rconf t\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::Config);
    console.tick(t += 10000, false);
    assert(!console.session_active());
    assert(console.cli_mode() == SerialConsole::CliMode::User);

    std::printf("  [PASS] Console session lifecycle & USB disconnect reset\n");
}

void test_cisco_cli() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy;
    console.on_stats_update(snap, phy, t);

    // Enter privileged EXEC for configuration and diagnostics
    h.clear_out();
    console.on_rx_byte('\r', t += 1000);
    feed_str(console, "enable\rterminal length 0\r", t);
    assert(console.session_active());
    assert(console.cli_mode() == SerialConsole::CliMode::Exec);
    assert(h.out.find("SPLDSL-PICO-A#") != std::string::npos);

    // '?' context help in EXEC (deduplicated Cisco IOS command set)
    h.clear_out();
    console.on_rx_byte('?', t += 1000);
    assert(h.out.find("configure") != std::string::npos);
    assert(h.out.find("show") != std::string::npos);
    assert(h.out.find("ping") == std::string::npos);
    assert(h.out.find("exit") != std::string::npos);
    assert(h.out.find("speedtest") == std::string::npos);
    assert(h.out.find("slip") == std::string::npos);
    assert(h.out.find("\r\n  retrain ") == std::string::npos);

    // `show interfaces` full, `brief`, and `counters`
    h.clear_out();
    feed_str(console, "sh int dsl 0\r", t);
    assert(h.out.find("DSL0 is up, line protocol is up (Showtime") != std::string::npos);
    assert(h.out.find("Line profile:") != std::string::npos);
    assert(h.out.find("Est. attenuation") != std::string::npos);
    assert(h.out.find("Est. line length : ~508 m") != std::string::npos);
    assert(h.out.find("Signal-to-noise  :") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh int br\r", t);
    assert(h.out.find("Interface  Role    Status") != std::string::npos);
    assert(h.out.find("DSL0") != std::string::npos);
    assert(h.out.find("412.0k") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh int dsl 0 counters\r", t);
    assert(h.out.find("DSL0 MAC / PHY Counters:") != std::string::npos);

    phy.adc_overs = 7;
    phy.tx_stalls = 2;
    phy.fail_stages[5] = 3;
    console.on_stats_update(snap, phy, t += 1000);
    feed_str(console, "clear counters\r\r", t);
    ++phy.adc_overs;
    console.on_stats_update(snap, phy, t += 1000);
    h.clear_out();
    feed_str(console, "sh int dsl 0 counters\r", t);
    assert(h.out.find("ADC overflows  : 1") != std::string::npos);
    assert(h.out.find("TX DMA stalls  : 0") != std::string::npos);
    assert(h.out.find("truncated=0") != std::string::npos);
    feed_str(console, "clear counters\r\r", t);

    // `show dsl tones` full & `brief`, `spectrum brief`, `version brief`
    h.clear_out();
    feed_str(console, "sh dsl t\r", t);
    assert(h.out.find("T8") != std::string::npos);
    assert(h.out.find("Pilot") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl t br\r", t);
    assert(h.out.find("T02-T29 [") != std::string::npos);
    assert(h.out.find("loaded=26/26") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl sp br\r", t);
    assert(h.out.find("Spectrum 0-125kHz [") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl sc 32\r", t);
    assert(h.out.find("32 samples") != std::string::npos);

    // Tab completion: "sh\t" -> "show ", "ver\t" -> "version ", "br\t" -> "brief "
    h.clear_out();
    feed_str(console, "sh\tver\tbr\r", t);
    assert(h.out.find("SPLDSL " SPLDSL_BUILD_VERSION " |") != std::string::npos);

    // Bidirectional TX + RX bandwidth test via `test bandwidth start` & `show bandwidth`
    h.clear_tx();
    feed_str(console, "test band start\r", t);
    assert(console.speedtest_running());
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::SpeedTest) &&
           h.tx_packets[0][1] == 1);
    auto rep_done = make_ble_speedtest_packet(SpeedTestState::Complete, 12000, 60000, 80000, 58500, 78000, 1);
    h.clear_out();
    console.on_rx_packet(rep_done.data(), rep_done.size(), t += 100000);
    assert(!console.speedtest_running());
    assert(h.out.find("TX 80.0 kbps") != std::string::npos);
    assert(h.out.find("RX 78.0 kbps") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh band\r", t);
    assert(h.out.find("TX Goodput") != std::string::npos);
    assert(h.out.find("80.0 kbps") != std::string::npos);
    assert(h.out.find("RX Goodput") != std::string::npos);
    assert(h.out.find("78.0 kbps") != std::string::npos);

    // Configure terminal -> hostname -> `!` comment -> interface dsl 0 -> real DSL line settings
    h.clear_tx();
    feed_str(console, "conf t\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::Config);

    // Cisco '!' comments are ignored
    h.clear_out();
    feed_str(console, "! comment line\r", t);
    assert(h.out.find("Invalid") == std::string::npos);

    h.clear_out();
    feed_str(console, "hostname R1-DSL\r", t);
    assert(std::string(console.hostname()) == "R1-DSL");
    assert(h.out.find("R1-DSL(config)#") != std::string::npos);

    feed_str(console, "int dsl 0\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::ConfigIf);

    // Real DSL settings: target SNR margin, max modulation, SRA, tone masking, TDD timeout, shutdown
    feed_str(console, "dsl target-snr-margin 6\r", t);
    assert(console.dsl_config().snr_margin_db == 6);
    assert(!h.tx_packets.empty() && h.tx_packets.back().size() == 17 && h.tx_packets.back()[1] == 2);

    feed_str(console, "dsl max-mod qpsk\r", t);
    assert(console.dsl_config().max_mod_bits == 2);

    feed_str(console, "no dsl sra\r", t);
    assert(!console.dsl_config().sra_enabled);

    feed_str(console, "no dsl tone 29\r", t);
    assert(((console.dsl_config().tone_mask >> 29) & 1u) == 0u);

    feed_str(console, "dsl tdd-timeout 200\r", t);
    assert(console.dsl_config().tdd_slot_us == 200000);

    feed_str(console, "shutdown\r", t);
    assert(!console.dsl_config().admin_up);

    h.clear_out();
    feed_str(console, "do sh run\r", t);
    assert(h.out.find("Building configuration...") != std::string::npos);
    assert(h.out.find("hostname R1-DSL") != std::string::npos);
    assert(h.out.find("dsl target-snr-margin 6") != std::string::npos);
    assert(h.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(h.out.find("no dsl sra") != std::string::npos);
    assert(h.out.find("no dsl tone 29") != std::string::npos);
    assert(h.out.find("dsl tdd-timeout 200") != std::string::npos);
    assert(h.out.find(" shutdown\r\n") != std::string::npos);

    // Restore defaults and verify `show running-config brief` omits default lines
    feed_str(console, "default\r", t);
    assert(console.dsl_config().admin_up);
    assert(console.dsl_config().snr_margin_db == 2);
    assert(console.dsl_config().max_mod_bits == 6);
    assert(console.dsl_config().sra_enabled);
    assert(console.dsl_config().tone_mask == kDefaultToneMask);

    h.clear_out();
    feed_str(console, "do sh run br\r", t);
    assert(h.out.find("hostname R1-DSL") != std::string::npos);
    assert(h.out.find("dsl target-snr-margin") == std::string::npos);

    // Exit to global config and test `no hostname`
    feed_str(console, "exit\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::Config);
    feed_str(console, "no hostname\r", t);
    assert(std::string(console.hostname()) == "SPLDSL-PICO-A");

    // Ctrl-Z returns straight to Exec
    console.on_rx_byte(0x1A, t += 1000);
    assert(console.cli_mode() == SerialConsole::CliMode::Exec);

    // `terminal no monitor` & `terminal monitor` in EXEC
    feed_str(console, "terminal no monitor\r", t);
    feed_str(console, "terminal monitor\r", t);

    // Send ARQ message with spaces
    h.clear_tx();
    feed_str(console, "send hello from cisco cli\r", t);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
    std::string sent_txt(reinterpret_cast<const char*>(h.tx_packets[0].data() + 3), h.tx_packets[0].size() - 3);
    assert(sent_txt == "hello from cisco cli");

    // Close CLI session cleanly
    feed_str(console, "exit\r", t);
    assert(!console.session_active());

    std::printf("  [PASS] Cisco-like CLI (brief views, deduplicated commands, real DSL config, exit)\n");
}

void test_cli_diagnostics_and_monitor() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy;
    console.on_stats_update(snap, phy, t);

    // Enter CLI
    console.on_rx_byte('\r', t += 1000);
    feed_str(console, "enable\rterminal length 0\r", t);
    assert(console.session_active());

    // `test ?` lists deduplicated subcommands (no ping under test)
    h.clear_out();
    feed_str(console, "test ?", t);
    assert(h.out.find("line") != std::string::npos);
    assert(h.out.find("tones") != std::string::npos);
    assert(h.out.find("retrain") != std::string::npos);
    assert(h.out.find("bandwidth") != std::string::npos);
    assert(h.out.find("ping") == std::string::npos);
    console.on_rx_byte(0x15, t += 1000); // Ctrl-U clear line

    // `test line`
    h.clear_out();
    feed_str(console, "test line\r", t);
    assert(h.out.find("Differential Copper Line Qualification Test") != std::string::npos);
    assert(h.out.find("Est. line length") != std::string::npos);
    assert(h.out.find("~508 m") != std::string::npos);
    assert(h.out.find("Result: PASS") != std::string::npos);

    // Bench baseline attenuation reports `< 15 m`
    {
        auto bench = make_showtime_stats();
        bench.attenuation_db = 5.1f;
        bench.link_state = LinkState::Idle; // reset smoother
        console.on_stats_update(bench, phy, t += 10000);
        bench.link_state = LinkState::Showtime;
        console.on_stats_update(bench, phy, t += 10000);
        h.clear_out();
        feed_str(console, "sh int dsl 0\r", t);
        assert(h.out.find("Est. line length : < 15 m") != std::string::npos);
        // Long line attenuation (14.2 dB -> 9.1 dB excess / 6.5 dB/km = 1.4 km)
        bench.attenuation_db = 14.2f;
        bench.link_state = LinkState::Idle;
        console.on_stats_update(bench, phy, t += 10000);
        bench.link_state = LinkState::Showtime;
        console.on_stats_update(bench, phy, t += 10000);
        h.clear_out();
        feed_str(console, "sh int dsl 0\r", t);
        assert(h.out.find("Est. line length : ~1.4 km") != std::string::npos);
        // Restore original showtime snapshot for subsequent assertions
        auto orig = make_showtime_stats();
        orig.link_state = LinkState::Idle;
        console.on_stats_update(orig, phy, t += 10000);
        console.on_stats_update(snap, phy, t += 10000);
    }

    // `test tones`
    h.clear_out();
    feed_str(console, "test tones\r", t);
    assert(h.out.find("DMT Tone Qualification Test") != std::string::npos);
    assert(h.out.find("Result: PASS") != std::string::npos);

    // `test dsl ping 2` -> Cisco IOS blocking mode with inline `!!` and pacing
    h.clear_out();
    h.clear_tx();
    feed_str(console, "test dsl ping 2\r", t);
    assert(console.ping_running());
    assert(h.out.find("Type escape sequence to abort.") != std::string::npos);
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
    // Normal keystrokes are ignored while ping blocks the CLI
    console.on_rx_byte('x', t += 1000);
    assert(console.ping_running());
    uint16_t seq1 = static_cast<uint16_t>(h.tx_packets[0][1]) | (static_cast<uint16_t>(h.tx_packets[0][2]) << 8);
    uint8_t ack1[3] = {static_cast<uint8_t>(BleMsgType::TextAck), static_cast<uint8_t>(seq1 & 0xFF), static_cast<uint8_t>(seq1 >> 8)};
    console.on_rx_packet(ack1, sizeof(ack1), t += 18000);
    assert(console.ping_running());
    assert(h.tx_packets.size() == 1); // Waiting 350 ms pacing before probe #2
    console.tick(t += 360000, true);
    assert(h.tx_packets.size() == 2);
    uint16_t seq2 = static_cast<uint16_t>(h.tx_packets[1][1]) | (static_cast<uint16_t>(h.tx_packets[1][2]) << 8);
    uint8_t ack2[3] = {static_cast<uint8_t>(BleMsgType::TextAck), static_cast<uint8_t>(seq2 & 0xFF), static_cast<uint8_t>(seq2 >> 8)};
    console.on_rx_packet(ack2, sizeof(ack2), t += 22000);
    assert(!console.ping_running());
    assert(h.out.find("!!") != std::string::npos);
    assert(h.out.find("Success rate is 100 percent (2/2)") != std::string::npos);

    // `test retrain` -> transitions Training -> Showtime -> PASS
    h.clear_out();
    h.clear_tx();
    feed_str(console, "test retrain\r", t);
    assert(console.retrain_test_running());
    assert(!h.tx_packets.empty() && h.tx_packets.back()[0] == static_cast<uint8_t>(BleMsgType::Config));
    auto training_snap = snap;
    training_snap.link_state = LinkState::Training;
    console.on_stats_update(training_snap, phy, t += 300000);
    assert(console.retrain_test_running());
    console.on_stats_update(snap, phy, t += 700000);
    assert(!console.retrain_test_running());
    assert(h.out.find("%TEST-6-RETRAIN: PASS") != std::string::npos);

    // Live `monitor` command: enters live view, refreshes on stats, switches tabs 1..5, exits on 'q'
    h.clear_out();
    feed_str(console, "monitor\r", t);
    assert(console.monitor_view() == SerialConsole::MonitorView::Interface);
    assert(h.out.find("SPLDSL Live Monitor [interface]") != std::string::npos);
    assert(h.out.find("DSL0 is up") != std::string::npos);

    // Switch to tones (2), scope (3), spectrum (4), counters (5)
    h.clear_out();
    console.on_rx_byte('2', t += 10000);
    assert(console.monitor_view() == SerialConsole::MonitorView::Tones);
    assert(h.out.find("SPLDSL Live Monitor [tones]") != std::string::npos);

    h.clear_out();
    console.on_rx_byte('5', t += 10000);
    assert(console.monitor_view() == SerialConsole::MonitorView::Counters);
    assert(h.out.find("MAC / PHY Counters:") != std::string::npos);

    // Stats update triggers live refresh
    h.clear_out();
    console.on_stats_update(snap, phy, t += 250000);
    assert(h.out.find("SPLDSL Live Monitor [counters]") != std::string::npos);

    // Quit monitor with 'q'
    h.clear_out();
    console.on_rx_byte('q', t += 10000);
    assert(console.monitor_view() == SerialConsole::MonitorView::None);
    assert(h.out.find("SPLDSL-PICO-A#") != std::string::npos);

    // USB disconnect while in monitor cleanly exits monitor and closes session
    feed_str(console, "monitor scope\r", t);
    assert(console.monitor_view() == SerialConsole::MonitorView::Scope);
    console.tick(t += 10000, false);
    assert(console.monitor_view() == SerialConsole::MonitorView::None);
    assert(!console.session_active());

    std::printf("  [PASS] Expanded test subcommands (line/tones/ping/retrain) & live monitor\n");
}

void test_slave_profile_honesty_and_flash_persistence() {
    struct MockStore {
        bool present = false;
        PersistedConfig saved{};

        static bool load(PersistedConfig& out, void* u) {
            auto* m = static_cast<MockStore*>(u);
            if (!m->present || !m->saved.is_valid()) return false;
            out = m->saved;
            return true;
        }
        static bool save(const PersistedConfig& cfg, void* u) {
            auto* m = static_cast<MockStore*>(u);
            m->saved = cfg;
            m->present = true;
            return true;
        }
        static bool erase(void* u) {
            auto* m = static_cast<MockStore*>(u);
            m->present = false;
            m->saved = PersistedConfig{};
            return true;
        }
    };

    // 1. Slave rejects Master-authoritative profile overrides and displays Master's effective profile
    Harness hs;
    SerialConsole slave("SPLDSL-PICO-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy;
    phy.live_cfg.snr_margin_db = 4;
    phy.live_cfg.max_mod_bits = 2; // Master negotiated QPSK
    phy.live_cfg.tone_mask = kDefaultToneMask;
    slave.on_stats_update(snap, phy, t);

    slave.on_rx_byte('\r', t += 1000);
    feed_str(slave, "enable\rterminal length 0\r", t);
    hs.clear_out();
    feed_str(slave, "sh int dsl 0\r", t);
    assert(hs.out.find("Line profile (from Master): phy=dmt margin=4dB max-mod=QPSK") != std::string::npos);

    feed_str(slave, "conf t\r", t);
    feed_str(slave, "int dsl 0\r", t);
    hs.clear_tx();
    hs.clear_out();
    feed_str(slave, "dsl max-modulation qpsk\r", t);
    assert(hs.out.find("Master-authoritative") != std::string::npos);
    assert(hs.tx_packets.empty()); // Must NOT trigger fake retrain!
    assert(slave.dsl_config().max_mod_bits == 6);

    hs.clear_out();
    feed_str(slave, "dsl target-snr-margin 6\r", t);
    assert(hs.out.find("Master-authoritative") != std::string::npos);
    assert(hs.tx_packets.empty());

    hs.clear_out();
    feed_str(slave, "no dsl tone 29\r", t);
    assert(hs.out.find("Master-authoritative") != std::string::npos);
    assert(hs.tx_packets.empty());

    hs.clear_out();
    feed_str(slave, "do sh run\r", t);
    assert(hs.out.find("dsl role slave") != std::string::npos);
    assert(hs.out.find("dsl max-modulation") == std::string::npos);
    assert(hs.out.find("dsl target-snr-margin") == std::string::npos);

    // 2. Master persistence: write memory -> show startup-config -> reload -> erase startup-config
    Harness hm;
    MockStore store;
    SerialConsole master("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm);
    master.set_config_store(ConfigStoreOps{MockStore::load, MockStore::save, MockStore::erase, &store});
    master.on_stats_update(snap, phy, t);
    master.on_rx_byte('\r', t += 1000);
    feed_str(master, "enable\rterminal length 0\r", t);

    hm.clear_out();
    feed_str(master, "sh start\r", t);
    assert(hm.out.find("startup-config is not present") != std::string::npos);

    assert(master.dsl_config().phy_mode == PhyMode::Dmt);

    feed_str(master, "conf t\r", t);
    feed_str(master, "hostname CO-DSL-1\r", t);
    feed_str(master, "int dsl 0\r", t);
    feed_str(master, "dsl max-mod qpsk\r", t);
    feed_str(master, "dsl target-snr-margin 5\r", t);

    // `dsl phy auto` must be rejected (auto-picking removed).
    hm.clear_out();
    feed_str(master, "dsl phy auto\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);
    assert(master.dsl_config().phy_mode == PhyMode::Dmt);

    feed_str(master, "dsl phy css\r", t);
    feed_str(master, "end\r", t);
    assert(master.dsl_config().phy_mode == PhyMode::Css);

    hm.clear_out();
    feed_str(master, "wr mem\r", t);
    assert(hm.out.find("[OK]") != std::string::npos);
    assert(store.present);

    hm.clear_out();
    feed_str(master, "sh start\r", t);
    assert(hm.out.find("hostname CO-DSL-1") != std::string::npos);
    assert(hm.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(hm.out.find("dsl target-snr-margin 5") != std::string::npos);
    assert(hm.out.find("dsl phy css") != std::string::npos);

    // Simulate reboot into fresh SerialConsole loading persisted config
    Harness hm2;
    SerialConsole rebooted("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm2);
    PersistedConfig loaded{};
    assert(MockStore::load(loaded, &store));
    rebooted.apply_persisted_config(loaded);
    assert(std::string(rebooted.hostname()) == "CO-DSL-1");
    assert(rebooted.dsl_config().max_mod_bits == 2);
    assert(rebooted.dsl_config().snr_margin_db == 5);
    assert(rebooted.dsl_config().phy_mode == PhyMode::Css);

    // Verify Master can select `dsl phy digital` and persist/restore it via v2 config.
    feed_str(master, "conf t\r", t);
    feed_str(master, "int dsl 0\r", t);
    feed_str(master, "dsl phy digital\r", t);
    feed_str(master, "end\r", t);
    assert(master.dsl_config().phy_mode == PhyMode::Digital);
    feed_str(master, "wr mem\r", t);
    assert(MockStore::load(loaded, &store));
    assert(loaded.to_modem_config().phy_mode == PhyMode::Digital);

    // Verify Slave rejects `dsl phy` changes (Master-authoritative only).
    Harness hs_phy;
    SerialConsole slave_phy("SPLDSL-PICO-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs_phy);
    slave_phy.on_rx_byte('\r', t += 1000);
    feed_str(slave_phy, "enable\rterminal length 0\r", t);
    feed_str(slave_phy, "conf t\r", t);
    feed_str(slave_phy, "int dsl 0\r", t);
    hs_phy.clear_out();
    feed_str(slave_phy, "dsl phy css\r", t);
    assert(hs_phy.out.find("Master-authoritative") != std::string::npos);
    hs_phy.clear_out();
    feed_str(slave_phy, "dsl phy digital\r", t);
    assert(hs_phy.out.find("Master-authoritative") != std::string::npos);
    assert(slave_phy.dsl_config().phy_mode == PhyMode::Dmt);

    // Verify CSS telemetry rendering in `show interfaces` and `test tones`
    auto css_snap = snap;
    css_snap.phy_mode = PhyMode::Css;
    css_snap.active_tones = 0;
    css_snap.max_mod_bits = 0;
    css_snap.tx_bitrate_bps = 7812;
    css_snap.rx_bitrate_bps = 7812;
    master.on_stats_update(css_snap, phy, t += 10000);
    hm.clear_out();
    feed_str(master, "sh int dsl 0\r", t);
    assert(hm.out.find("CSS (SF4)") != std::string::npos);
    assert(hm.out.find("CSS-SF4") != std::string::npos);
    hm.clear_out();
    feed_str(master, "test tones\r", t);
    assert(hm.out.find("CSS-SF4") != std::string::npos);

    hm.clear_out();
    feed_str(master, "test line\r", t);
    assert(hm.out.find("Active data tones") == std::string::npos);
    assert(hm.out.find("Diff peak-to-peak") != std::string::npos);

    // Verify Digital telemetry rendering in `show interfaces` and `test tones`
    auto dig_snap = snap;
    dig_snap.phy_mode = PhyMode::Digital;
    dig_snap.active_tones = 0;
    dig_snap.max_mod_bits = 0;
    dig_snap.tx_bitrate_bps = 3125000;
    dig_snap.rx_bitrate_bps = 3125000;
    master.on_stats_update(dig_snap, phy, t += 10000);
    hm.clear_out();
    feed_str(master, "sh int dsl 0\r", t);
    assert(hm.out.find("Digital (PIO)") != std::string::npos);
    assert(hm.out.find("PIO-3.1M") != std::string::npos);
    hm.clear_out();
    feed_str(master, "sh int br\r", t);
    assert(hm.out.find("DIG") != std::string::npos);
    hm.clear_out();
    feed_str(master, "test tones\r", t);
    assert(hm.out.find("Digital PIO") != std::string::npos);

    hm.clear_out();
    feed_str(master, "test line\r", t);
    assert(hm.out.find("Diff peak-to-peak") == std::string::npos);
    assert(hm.out.find("Result: PASS") != std::string::npos);
    feed_str(master, "show dsl scope\r", t);
    assert(hm.out.find("scope unavailable") != std::string::npos);

    // Erase startup-config
    hm.clear_out();
    feed_str(master, "erase start\r\n", t);
    assert(store.present && hm.out.find("[confirm]") != std::string::npos);
    feed_str(master, "n\rerase start\r", t);
    assert(store.present);
    feed_str(master, "\r", t);
    assert(hm.out.find("[OK]") != std::string::npos);
    assert(!store.present);

    hm.clear_out();
    feed_str(master, "sh start\r", t);
    assert(hm.out.find("startup-config is not present") != std::string::npos);

    // 3. Hardware reboot command invokes registered callback
    bool rebooted_flag = false;
    master.set_reboot_handler([](void* u) { *static_cast<bool*>(u) = true; }, &rebooted_flag);
    hm.clear_out();
    feed_str(master, "reload\r\n", t);
    assert(!rebooted_flag && hm.out.find("[confirm]") != std::string::npos);
    feed_str(master, "\r", t);
    assert(rebooted_flag);
    assert(hm.out.find("Reloading...") != std::string::npos);

    std::printf("  [PASS] Slave profile honesty, flash startup-config & reboot\n");
}

void test_eu_greece_audio_and_dialer() {
    struct AudioHarness {
        std::vector<uint16_t> freqs;
        uint16_t last_hz = 0;
        static void on_tone(uint16_t hz, void* u) {
            auto* a = static_cast<AudioHarness*>(u);
            a->last_hz = hz;
            a->freqs.push_back(hz);
        }
        void clear() { freqs.clear(); }
        bool saw(uint16_t hz) const {
            for (uint16_t f : freqs) if (f == hz) return true;
            return false;
        }
    };

    Harness hm, hs;
    AudioHarness ah;
    SerialConsole master("SPLDSL-RP2350-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm);
    SerialConsole slave("SPLDSL-RP2040-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    master.set_audio_output(AudioHarness::on_tone, &ah);

    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy;

    // 1. Handshake audio plays during Dialing (OTE 0.2/0.3/0.7/0.8 s at 425 Hz) & Training, then silent on Showtime
    auto s_dial = snap;
    s_dial.link_state = LinkState::Dialing;
    master.on_stats_update(s_dial, phy, t);
    assert(ah.last_hz == 425); // 0..200 ms ON
    master.tick(t + 300000, false);
    assert(ah.last_hz == 0);   // 200..500 ms OFF
    master.tick(t + 700000, false);
    assert(ah.last_hz == 425); // 500..1200 ms ON
    master.tick(t + 1500000, false);
    assert(ah.last_hz == 0);   // 1200..2000 ms OFF
    t += 1500000;

    ah.clear();
    auto s_train = snap;
    s_train.link_state = LinkState::Training;
    master.on_stats_update(s_train, phy, t += 200000);
    assert(ah.last_hz == 2100); // V.25 2100 Hz answer tone at start of Training
    // Advance into DMT/V.34 warble phase (>920 ms into Training)
    for (int i = 0; i < 110; ++i) {
        t += 10000;
        master.tick(t, false);
    }
    assert(ah.last_hz > 0 && ah.last_hz != 2100);

    // Reaching Showtime immediately silences the speaker
    master.on_stats_update(snap, phy, t += 10000);
    assert(ah.last_hz == 0);
    assert(!master.audio().is_playing());

    // Retrain brings the handshake sound back, then silent again at Showtime
    master.on_stats_update(s_train, phy, t += 10000);
    assert(ah.last_hz == 2100);
    master.on_stats_update(snap, phy, t += 10000);
    assert(ah.last_hz == 0);

    // 2. `audio` command does not exist; Master rejects `dial`
    master.on_rx_byte('\r', t += 1000);
    feed_str(master, "enable\rterminal length 0\r", t);
    hm.clear_out();
    feed_str(master, "audio\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);

    hm.clear_out();
    hm.clear_tx();
    feed_str(master, "dial\r", t);
    assert(hm.out.find("only available on the Slave") != std::string::npos);
    assert(hm.tx_packets.empty());

    // 3. Slave `dial` rejects fake arguments and phones Master with real ARQ `/dial`
    slave.on_stats_update(snap, phy, t);
    slave.on_rx_byte('\r', t += 1000);
    feed_str(slave, "enable\rterminal length 0\r", t);
    hs.clear_out();
    hs.clear_tx();
    feed_str(slave, "dial 210\r", t);
    assert(hs.out.find("Invalid input") != std::string::npos);
    assert(hs.tx_packets.empty());

    hs.clear_out();
    hs.clear_tx();
    feed_str(slave, "dial\r", t);
    assert(slave.dial_running());
    assert(hs.out.find("Type escape sequence to abort.") != std::string::npos);
    assert(hs.out.find("Dialing Master over dsl 0") != std::string::npos);
    assert(hs.tx_packets.size() == 1);
    const auto& pkt = hs.tx_packets[0];
    assert(pkt[0] == static_cast<uint8_t>(BleMsgType::Text));
    assert(std::string(reinterpret_cast<const char*>(pkt.data() + 3), pkt.size() - 3) == "/dial");
    // Normal keystrokes are ignored while dial blocks the CLI
    slave.on_rx_byte('z', t += 1000);
    assert(slave.dial_running());

    // 4. Delivering that exact `/dial` packet to Master rings the Master with OTE cadence (pure 425 Hz, 1s ON / 4s OFF)
    ah.clear();
    hm.clear_out();
    master.on_rx_packet(pkt.data(), pkt.size(), t += 10000);
    assert(hm.out.find("Incoming OTE ring (#") != std::string::npos);
    assert(master.audio().is_playing());
    // Acknowledge `/dial` back to Slave and verify blocking `......` completes after 6 s
    uint8_t dial_ack[3] = {static_cast<uint8_t>(BleMsgType::TextAck), pkt[1], pkt[2]};
    slave.on_rx_packet(dial_ack, sizeof(dial_ack), t += 15000);
    assert(slave.dial_running());
    // Sample first 100 ms of the OTE ring burst
    for (int i = 0; i < 10; ++i) {
        t += 10000;
        master.tick(t, true);
    }
    assert(ah.last_hz == 425);
    // During the 4 s OFF gap (at +1.5 s), speaker is silent and Slave still blocking
    t += 1500000;
    master.tick(t, true);
    slave.tick(t, true);
    assert(ah.last_hz == 0);
    assert(slave.dial_running());
    // After 2 full rings (>=6 s), Master goes silent and Slave finishes with `......`
    t += 5000000;
    master.tick(t, true);
    slave.tick(t, true);
    assert(!master.audio().is_playing());
    assert(ah.last_hz == 0);
    assert(!slave.dial_running());
    assert(hs.out.find("......") != std::string::npos);
    assert(hs.out.find("Call completed (Master rung).") != std::string::npos);

    std::printf("  [PASS] Master handshake audio & Slave-to-Master OTE dial ring\n");
}

void test_ip_config_and_usb_net_cli() {
    Harness hm, hs;
    NetConfig last_net_cfg{};
    int net_cb_count = 0;
    struct NetCtx { NetConfig* last; int* count; } ctx{&last_net_cfg, &net_cb_count};

    SerialConsole master("SPLDSL-RP2350-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm);
    SerialConsole slave("SPLDSL-RP2040-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    master.set_net_config_handler([](const NetConfig& cfg, void* u) {
        auto* c = static_cast<NetCtx*>(u);
        *c->last = cfg;
        ++(*c->count);
    }, &ctx);

    // Role defaults: Master = 10.77.0.1/24, Slave = 10.77.0.2/24, DHCP enabled.
    assert(master.net_config().ip_addr == 0x0A4D0001u);
    assert(slave.net_config().ip_addr == 0x0A4D0002u);
    assert(master.net_config().dhcp_enabled && slave.net_config().dhcp_enabled);

    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy;
    phy.eth_tx_frames = 12;
    phy.eth_rx_frames = 34;
    phy.eth_tx_bytes = 1200;
    phy.eth_rx_bytes = 5600;
    phy.eth_drops = 1;
    phy.usb_mac[0] = 0x02;
    phy.usb_mac[1] = 0x53;
    phy.usb_mac[2] = 0x50;
    phy.usb_mac[3] = 0xAA;
    phy.usb_mac[4] = 0xBB;
    phy.usb_mac[5] = 0xCC;
    phy.usb_net_connected = true;
    phy.dhcp_lease_active = true;
    master.on_stats_update(snap, phy, t);
    master.on_rx_byte('\r', t += 1000);
    feed_str(master, "enable\rterminal length 0\r", t);

    hm.clear_out();
    feed_str(master, "conf t\r", t);
    // `ip` commands are rejected under `interface DSL0`
    feed_str(master, "int DSL0\r", t);
    feed_str(master, "ip address 192.168.50.10/24\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);
    assert(master.net_config().ip_addr == 0x0A4D0001u);

    // `dsl` commands are rejected under `interface Ethernet0`
    hm.clear_out();
    feed_str(master, "exit\r", t);
    feed_str(master, "int e0\r", t);
    feed_str(master, "dsl role slave\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);
    assert(master.dsl_config().role == NodeRole::Master);

    // Valid IP configuration and shutdown/no shutdown under `interface Ethernet0`
    hm.clear_out();
    feed_str(master, "ip address 192.168.50.10 255.255.255.0\r", t);
    assert(master.net_config().ip_addr == 0xC0A8320Au);
    assert(master.net_config().netmask == 0xFFFFFF00u);
    assert(net_cb_count == 1 && last_net_cfg.ip_addr == 0xC0A8320Au);

    feed_str(master, "shutdown\r", t);
    assert(!master.net_config().admin_up);
    feed_str(master, "no shutdown\r", t);
    assert(master.net_config().admin_up);

    // Non-IOS `ip gateway` / `ip dhcp` rejected in interface mode
    hm.clear_out();
    feed_str(master, "ip gateway 192.168.50.1\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);

    // Authentic global config: `ip default-gateway` and `[no] service dhcp`
    feed_str(master, "exit\r", t);
    feed_str(master, "ip default-gateway 192.168.50.1\r", t);
    assert(master.net_config().gateway == 0xC0A83201u);

    feed_str(master, "no service dhcp\r", t);
    assert(!master.net_config().dhcp_enabled);
    feed_str(master, "service dhcp\r", t);
    assert(master.net_config().dhcp_enabled);

    // Invalid netmask rejected without mutating state
    feed_str(master, "int Ethernet0\r", t);
    hm.clear_out();
    feed_str(master, "ip address 192.168.50.99 255.0.255.0\r", t);
    assert(hm.out.find("Invalid") != std::string::npos);
    assert(master.net_config().ip_addr == 0xC0A8320Au);

    // running-config emits authentic pasteable Cisco IOS blocks
    hm.clear_out();
    feed_str(master, "do show running-config brief\r", t);
    assert(hm.out.find("interface DSL0") != std::string::npos);
    assert(hm.out.find("interface Ethernet0") != std::string::npos);
    assert(hm.out.find("ip address 192.168.50.10 255.255.255.0") != std::string::npos);
    assert(hm.out.find("ip default-gateway 192.168.50.1") != std::string::npos);

    // `show ip interface brief`, `show ip dhcp binding`, `show interfaces Ethernet0`, `show interfaces DSL0`
    feed_str(master, "end\r", t);
    hm.clear_out();
    feed_str(master, "sh ip int br\r", t);
    assert(hm.out.find("DSL0") != std::string::npos);
    assert(hm.out.find("Ethernet0") != std::string::npos);
    assert(hm.out.find("192.168.50.10") != std::string::npos);

    hm.clear_out();
    feed_str(master, "sh ip dhcp bind\r", t);
    assert(hm.out.find("192.168.50.10") != std::string::npos);
    assert(hm.out.find("Automatic") != std::string::npos);

    hm.clear_out();
    feed_str(master, "show interfaces Ethernet0\r", t);
    assert(hm.out.find("Ethernet0 is up, line protocol is up") != std::string::npos);
    assert(hm.out.find("DSL0 is") == std::string::npos);
    assert(hm.out.find("0253.50aa.bbcc") != std::string::npos);
    assert(hm.out.find("192.168.50.10/24") != std::string::npos);
    assert(hm.out.find("34 packets input, 5600 bytes") != std::string::npos);
    assert(hm.out.find("12 packets output, 1200 bytes, 1 drops") != std::string::npos);

    hm.clear_out();
    feed_str(master, "show interfaces DSL0\r", t);
    assert(hm.out.find("DSL0 is") != std::string::npos);
    assert(hm.out.find("Ethernet0 is") == std::string::npos);

    // `copy running-config startup-config` persists cleanly
    bool copied = false;
    ConfigStoreOps ops{};
    ops.user = &copied;
    ops.save = [](const PersistedConfig& cfg, void* u) {
        if (!cfg.is_valid() || cfg.ip_addr != 0xC0A8320Au) return false;
        *static_cast<bool*>(u) = true;
        return true;
    };
    master.set_config_store(ops);
    hm.clear_out();
    feed_str(master, "copy running-config startup-config\r\n", t);
    assert(!copied && hm.out.find("Destination filename") != std::string::npos);
    feed_str(master, "\r", t);
    assert(copied && hm.out.find("[OK]") != std::string::npos);

    // PersistedConfig round-trip includes IPv4, mask, gateway & DHCP flag
    PersistedConfig saved = PersistedConfig::from_state("TEST-NODE", master.dsl_config(), master.net_config());
    assert(saved.is_valid());
    NetConfig restored = saved.to_net_config();
    assert(restored == master.net_config());

    // Removed legacy voice commands are rejected
    hm.clear_out();
    feed_str(master, "show voice\r", t);
    assert(hm.out.find("Invalid input") != std::string::npos);

    std::printf("  [PASS] USB Ethernet IP/DHCP CLI & persistence\n");
}

} // namespace

int main() {
    std::printf("Running test_serial_console...\n");
    test_console_session_lifecycle();
    test_ios_workflows();
    test_cisco_cli();
    test_cli_diagnostics_and_monitor();
    test_slave_profile_honesty_and_flash_persistence();
    test_eu_greece_audio_and_dialer();
    test_ip_config_and_usb_net_cli();
    std::printf("ALL test_serial_console PASSED!\n");
    return 0;
}

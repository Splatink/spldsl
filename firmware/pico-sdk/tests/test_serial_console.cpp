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

// ITU-T G.992.2 narrow-band profile receive band used by the fixtures: the ATU-C listens
// on the upstream tones 7..17 at 414 kHz with a 96-point FFT and pilot tone 16.
// to_stats_snapshot() packs that band into slots 0..kRxFixtureTones-1.
constexpr uint16_t kRxFixtureFirstTone = 7;
constexpr uint16_t kRxFixtureTones = 11;
constexpr uint16_t kRxFixturePilot = 16;

StatsSnapshot make_showtime_stats() {
    StatsSnapshot s;
    s.link_state = LinkState::Showtime;
    s.active_tones = kRxFixtureTones - 1; // pilot carries no user bits
    s.max_mod_bits = 6;
    s.tx_bitrate_bps = 412000;
    s.rx_bitrate_bps = 398000;
    s.snr_db = 26.5f;
    s.attenuation_db = 8.4f;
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
    for (uint16_t i = 0; i < kRxFixtureTones; ++i) {
        const uint16_t tone = static_cast<uint16_t>(kRxFixtureFirstTone + i);
        s.snr_per_tone[i] = 104; // 26.0 dB
        s.bits_per_tone[i] = (tone == kRxFixturePilot) ? 0 : 6;
        s.spectrum[i] = 160;
    }
    return s;
}

// PhyCounters carrying the receive band that make_showtime_stats() packs into slots 0..N-1.
PhyCounters make_showtime_phy() {
    PhyCounters phy;
    phy.rx_sample_rate_hz = 414000;
    phy.rx_fft_n = 96;
    phy.rx_first_tone = kRxFixtureFirstTone;
    phy.rx_num_tones = kRxFixtureTones;
    phy.rx_pilot_tone = kRxFixturePilot;
    phy.active_mode = OperatingMode::Glite;
    phy.g992_init_state = g992::InitState::Showtime;
    phy.g994_state = g994::State::Complete;
    phy.g992_narrow = true;
    phy.g992_atm_sync = true;
    phy.g992_tx_active_tones = 15;
    phy.g992_rx_active_tones = 10;
    phy.g992_k_tx = 6;
    phy.g992_r_tx = 4;
    phy.g992_k_rx = 5;
    phy.g992_r_rx = 4;
    phy.g992_bits_tx = 80;
    phy.g992_bits_rx = 72;
    return phy;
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
    expect("sh d\r", "Incomplete command");
    expect("sh int br extra\r", "            ^\r\n% Invalid input");
    expect("sh ip int br\r", "Wlan0");
    expect("ping 10.0.0.1\r", "ICMP ping is not available");
    expect("test dsl ping 10.0.0.1\r", "Invalid input");
    expect("test dsl ping 2 more\r", "Invalid input");
    expect("send ?\025", "LINE");
    expect("test band s\r", "Ambiguous command");
    assert(h.tx_packets.empty());

    expect("term len 3\rsh run\r", "--More--");
    expect("\r", "--More--");
    expect(" ", "--More--");
    expect("q", "R#");
    expect("term len 0\rsh run | i ^interface\r", "interface DSL0\r\ninterface Wlan0\r\nR#");
    assert(run("sh run | ex ^interface\r").find("interface DSL0") == std::string::npos);
    expect("sh run | b ^interface DSL0\r", "\r\ninterface DSL0\r\n dsl operating-mode glite\r\n dsl target-snr-margin");
    expect("sh run int d0\r", "interface DSL0");
    expect("sh run int w0\r", "interface Wlan0");
    expect("sh run int e0\r", "Invalid input");
    expect("sh history\r", "sh run int d0");
    expect("sh term\r", "Length: 0 lines");
    expect("conf\r", "[terminal]?");
    expect("\rhostname ?", "WORD");
    assert(h.out.find("<cr>") == std::string::npos);
    expect("Edge ?","<cr>");
    expect("\r", "Edge(config)#");
    expect("int dsl 1\r", "Invalid input");
    expect("int e0\r", "Invalid input");
    expect("service dhcp\r", "Invalid input");
    expect("ip default-gateway 192.168.10.1\r", "Invalid input");
    expect("int d0\r", "Edge(config-if)#");
    for (auto cmd : {"shutdown extra\r", "dsl target-snr-margin 6junk\r",
                     "dsl stats-interval 999999999999\r",
                     "dsl max-modulation junk\r", "do conf t\r"}) {
        expect(cmd, "Invalid input");
    }
    assert(c.dsl_config().admin_up && h.tx_packets.empty());
    // A target-margin change is applied by an automatic retrain; the console must say so.
    {
        const auto margin_out = run("dsl target-snr-margin 5\r!\rdo sh int br\r");
        assert(margin_out.find("DSL0") != std::string::npos);
        assert(margin_out.find("%DSL-5-PROFILE") != std::string::npos);
    }
    assert(c.dsl_config().admin_up);
    expect("end\rsh run\r", "end\r\nEdge#");
    const auto body = h.out.substr(h.out.find("!\r\n"));
    const auto config = body.substr(0, body.find("end\r\n")+5);
    run("conf t\rno hostname\rint d0\rdefault\r");
    {
        // Replaying the body re-applies the margin change, which legitimately announces
        // the automatic retrain; nothing else may report an error.
        const auto replay = run(config.c_str());
        assert(replay.find("% Unable to queue") == std::string::npos);
        assert(replay.find("% Invalid input") == std::string::npos);
        assert(replay.find("%DSL-5-PROFILE") != std::string::npos);
    }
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
    PhyCounters phy = make_showtime_phy();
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
    assert(h.out.find("ping") != std::string::npos);
    assert(h.out.find("exit") != std::string::npos);
    assert(h.out.find("speedtest") == std::string::npos);
    assert(h.out.find("slip") == std::string::npos);
    assert(h.out.find("\r\n  retrain ") == std::string::npos);

    // `show interfaces` full, `brief`, and `counters`
    h.clear_out();
    feed_str(console, "sh int dsl 0\r", t);
    assert(h.out.find("DSL0 is up, line protocol is up (Showtime") != std::string::npos);
    assert(h.out.find("Line profile     :") != std::string::npos);
    assert(h.out.find("Operating mode   : glite") != std::string::npos);
    assert(h.out.find("Est. attenuation") != std::string::npos);
    assert(h.out.find("Est. length    : ~508 m") != std::string::npos);
    assert(h.out.find("Signal-to-noise  :") != std::string::npos);
    assert(h.out.find("RX band          : T7-T17 (4312 Hz spacing)") != std::string::npos);
    assert(h.out.find("ATM sync       : SYNC") != std::string::npos);
    // Analog levels are not measured by G.lite and must not be fabricated.
    assert(h.out.find("Signal Vpp") == std::string::npos);
    assert(h.out.find("Quiet floor") == std::string::npos);

    // Cisco IOS `show dsl interface [DSL0]`
    h.clear_out();
    feed_str(console, "sh dsl int dsl 0\r", t);
    assert(h.out.find("DSL0 (ATU-C / Master)") != std::string::npos);
    assert(h.out.find("Trained Mode     : ITU-T G.992.2 (G.lite)") != std::string::npos);
    assert(h.out.find("Init / Handshake : Showtime (G.994.1: Complete)") != std::string::npos);
    assert(h.out.find("Framing (K, R)   : TX K=6 R=4 / RX K=5 R=4") != std::string::npos);
    assert(h.out.find("ATM TC           : SYNC") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh int br\r", t);
    assert(h.out.find("Interface  Role    Status") != std::string::npos);
    assert(h.out.find("DSL0") != std::string::npos);
    assert(h.out.find("412.0k") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh int dsl 0 counters\r", t);
    assert(h.out.find("MAC / PHY Counters:") != std::string::npos);

    phy.adc_overs = 7;
    phy.tx_stalls = 2;
    phy.rx_slips = 1;
    phy.demod_max_us = 300;
    console.on_stats_update(snap, phy, t += 1000);
    feed_str(console, "clear counters\r\r", t);
    ++phy.adc_overs;
    ++phy.rx_slips;
    console.on_stats_update(snap, phy, t += 1000);
    h.clear_out();
    feed_str(console, "sh int dsl 0 counters\r", t);
    assert(h.out.find("ADC overruns   : 1") != std::string::npos);
    assert(h.out.find("TX DMA stalls  : 0") != std::string::npos);
    assert(h.out.find("RX ring slips  : 1") != std::string::npos);
    // Worst-case symbol processing is a boot high-water mark against the 246 us budget.
    assert(h.out.find("worst_demod=300 us") != std::string::npos);
    assert(h.out.find("ATM RX cells") != std::string::npos);
    feed_str(console, "clear counters\r\r", t);

    // `show dsl tones` full & `brief`, `spectrum brief`, `version brief`
    h.clear_out();
    feed_str(console, "sh dsl t\r", t);
    assert(h.out.find("T16") != std::string::npos);
    assert(h.out.find("Pilot") != std::string::npos);
    // Tone numbering and frequency must come from the negotiated G.992.2 band, not the
    // legacy 250 kHz 64-point plan.
    assert(h.out.find("T7 ") != std::string::npos);
    assert(h.out.find("30.19") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl t br\r", t);
    assert(h.out.find("RX T007-T017") != std::string::npos);
    assert(h.out.find("loaded=10/11") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl sp br\r", t);
    assert(h.out.find("RX spectrum T007-T017") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl sc 32\r", t);
    assert(h.out.find("32 samples") != std::string::npos);

    // Tab completion: "sh\t" -> "show ", "ver\t" -> "version ", "br\t" -> "brief "
    h.clear_out();
    feed_str(console, "sh\tver\tbr\r", t);
    assert(h.out.find("SPLDSL " SPLDSL_BUILD_VERSION " |") != std::string::npos);

    // Full-duplex bandwidth test via `test bandwidth start` & `show bandwidth`
    h.clear_tx();
    h.clear_out();
    feed_str(console, "test band start\r", t);
    assert(console.speedtest_running());
    assert(h.out.find("12 s full-duplex") != std::string::npos);
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::SpeedTest) &&
           h.tx_packets[0][1] == 1);
    // The modem's Running reports keep `show bandwidth` live while the test runs.
    auto rep_run = make_ble_speedtest_packet(SpeedTestState::Running, 2000, 12000, 48000, 9000, 36000, 0);
    console.on_rx_packet(rep_run.data(), rep_run.size(), t += 1000);
    assert(console.speedtest_running());
    h.clear_out();
    feed_str(console, "sh band\r", t);
    assert(h.out.find("Testing wire") != std::string::npos);
    assert(h.out.find("12.0 kB") != std::string::npos);
    auto rep_done = make_ble_speedtest_packet(SpeedTestState::Complete, 12000, 60000, 80000, 58500, 78000, 1);
    h.clear_out();
    console.on_rx_packet(rep_done.data(), rep_done.size(), t += 100000);
    assert(!console.speedtest_running());
    assert(h.out.find("TX 80.0 kbps") != std::string::npos);
    assert(h.out.find("RX 78.0 kbps") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh band\r", t);
    assert(h.out.find("Complete") != std::string::npos);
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

    // The G.992.2 build applies target SNR margin, max modulation, telemetry interval
    // and admin state. PHY selection, role, SRA, tone masking and the TDD timeout belong to
    // the legacy TDD-DMT modem and must be refused rather than accepted and dropped.
    feed_str(console, "dsl target-snr-margin 6\r", t);
    assert(console.dsl_config().snr_margin_db == 6);
    assert(!h.tx_packets.empty() && h.tx_packets.back().size() == cfgpkt::kTotalBytes && h.tx_packets.back()[1] == 2);

    feed_str(console, "dsl max-mod qpsk\r", t);
    assert(console.dsl_config().max_mod_bits == 2);

    feed_str(console, "dsl stats-interval 400\r", t);
    assert(console.dsl_config().stats_interval_us == 400000);

    // The extended config packet layout is shared with the firmware Core 1 handler through
    // spldsl::cfgpkt. Assert the live fields land at those offsets so the two sides cannot
    // drift apart and silently apply an unrelated byte.
    {
        const auto& p = h.tx_packets.back();
        assert(p.size() == cfgpkt::kTotalBytes);
        assert(p[0] == static_cast<uint8_t>(BleMsgType::Config) && p[1] == 2);
        assert(p[cfgpkt::kAdminUp] == 1);
        assert(p[cfgpkt::kSnrMarginDb] == console.dsl_config().snr_margin_db);
        assert(p[cfgpkt::kMaxModBits] == console.dsl_config().max_mod_bits);
        const uint16_t st = static_cast<uint16_t>(p[cfgpkt::kStatsIntervalMs]) |
                            (static_cast<uint16_t>(p[cfgpkt::kStatsIntervalMs + 1]) << 8);
        assert(st == 400);
    }

    for (auto cmd : {"no dsl sra\r", "dsl sra\r", "dsl tdd-timeout 200\r",
                     "no dsl tone 29\r", "dsl tone 5\r", "dsl tone-range 2 20\r",
                     "dsl phy css\r", "dsl phy dmt\r", "dsl role slave\r",
                     "dsl max-modulation bpsk\r"}) {
        h.clear_out();
        h.clear_tx();
        feed_str(console, cmd, t);
        assert(h.out.find('%') != std::string::npos);
        assert(h.tx_packets.empty());
    }
    assert(console.dsl_config().sra_enabled);
    assert(((console.dsl_config().tone_mask >> 29) & 1u) == 1u);
    assert(console.dsl_config().tdd_slot_us == 120000);

    feed_str(console, "shutdown\r", t);
    assert(!console.dsl_config().admin_up);

    h.clear_out();
    feed_str(console, "do sh run\r", t);
    assert(h.out.find("Building configuration...") != std::string::npos);
    assert(h.out.find("hostname R1-DSL") != std::string::npos);
    assert(h.out.find("dsl target-snr-margin 6") != std::string::npos);
    assert(h.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(h.out.find("dsl stats-interval 400") != std::string::npos);
    assert(h.out.find(" shutdown\r\n") != std::string::npos);
    // Every line `show running-config` emits must be replayable.
    for (auto stale : {"no dsl sra", "no dsl tone", "dsl tdd-timeout",
                       "dsl phy ", " dsl role "}) {
        assert(h.out.find(stale) == std::string::npos);
    }

    // Restore defaults and verify `show running-config brief` omits default lines
    feed_str(console, "default\r", t);
    assert(console.dsl_config().admin_up);
    assert(console.dsl_config().snr_margin_db == 4);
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

    // A full 64-byte message is accepted (the modem fragments it across two ATM cells);
    // 65 bytes is rejected by the grammar before any side effect.
    h.clear_tx();
    {
        const std::string msg64(64, 'Z');
        feed_str(console, ("send " + msg64 + "\r").c_str(), t);
        assert(h.tx_packets.size() == 1);
        assert(h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
        assert(h.tx_packets[0].size() == 3 + 64);
        std::string sent64(reinterpret_cast<const char*>(h.tx_packets[0].data() + 3),
                           h.tx_packets[0].size() - 3);
        assert(sent64 == msg64);
    }
    h.clear_tx();
    h.clear_out();
    {
        const std::string msg65(65, 'Y');
        feed_str(console, ("send " + msg65 + "\r").c_str(), t);
        assert(h.tx_packets.empty());
        assert(h.out.find("Invalid input") != std::string::npos);
    }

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
    PhyCounters phy = make_showtime_phy();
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
    assert(h.out.find("ITU-T G.992.2 (G.lite) Copper Line Qualification Test") != std::string::npos);
    assert(h.out.find("Est. line length") != std::string::npos);
    assert(h.out.find("~508 m") != std::string::npos);
    assert(h.out.find("ATM delineation") != std::string::npos);
    assert(h.out.find("Result: PASS") != std::string::npos);
    assert(h.out.find("Signal Vpp") == std::string::npos);
    assert(h.out.find("Diff DC balance") == std::string::npos);
    assert(h.out.find("Quiet noise floor") == std::string::npos);

    // Before MEDLEY produces a drift estimate, `test line` must say so instead of
    // reporting the zero default as a passing measurement.
    {
        auto no_drift = make_showtime_stats();
        no_drift.clock_drift_ppm = 0.0f;
        console.on_stats_update(no_drift, phy, t += 1000);
        h.clear_out();
        feed_str(console, "test line\r", t);
        assert(h.out.find("Clock drift          not yet estimated") != std::string::npos);
        console.on_stats_update(snap, phy, t += 1000);
    }

    // `test tones` reports the negotiated band rather than the legacy 250 kHz plan.
    h.clear_out();
    feed_str(console, "test tones\r", t);
    assert(h.out.find("ITU-T G.992.2 Tone Qualification Test") != std::string::npos);
    assert(h.out.find("RX band          : T7-T17 (10 data tones + pilot T16)") != std::string::npos);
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
        assert(h.out.find("Est. length    : < 15 m") != std::string::npos);
        // Long line attenuation (14.2 dB -> 9.1 dB excess / 6.5 dB/km = 1.4 km)
        bench.attenuation_db = 14.2f;
        bench.link_state = LinkState::Idle;
        console.on_stats_update(bench, phy, t += 10000);
        bench.link_state = LinkState::Showtime;
        console.on_stats_update(bench, phy, t += 10000);
        h.clear_out();
        feed_str(console, "sh int dsl 0\r", t);
        assert(h.out.find("Est. length    : ~1.4 km") != std::string::npos);
        // Restore original showtime snapshot for subsequent assertions
        auto orig = make_showtime_stats();
        orig.link_state = LinkState::Idle;
        console.on_stats_update(orig, phy, t += 10000);
        console.on_stats_update(snap, phy, t += 10000);
    }

    // `test dsl ping 2` -> Cisco IOS blocking mode over the dedicated G.992.2 ATM echo
    // path: probes carry a ping id, replies are matched by id, and no chat entry is made.
    h.clear_out();
    h.clear_tx();
    feed_str(console, "test dsl ping 2\r", t);
    assert(console.ping_running());
    assert(h.out.find("Type escape sequence to abort.") != std::string::npos);
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Ping));
    assert(h.tx_packets[0].size() == 2);
    const uint8_t ping_id1 = h.tx_packets[0][1];
    // Normal keystrokes are ignored while ping blocks the CLI
    console.on_rx_byte('x', t += 1000);
    assert(console.ping_running());
    uint8_t reply1[2] = {static_cast<uint8_t>(BleMsgType::Ping), ping_id1};
    console.on_rx_packet(reply1, sizeof(reply1), t += 18000);
    assert(console.ping_running());
    assert(h.tx_packets.size() == 1); // Waiting 350 ms pacing before probe #2
    console.tick(t += 360000, true);
    assert(h.tx_packets.size() == 2);
    const uint8_t ping_id2 = h.tx_packets[1][1];
    assert(ping_id2 != ping_id1); // ids advance so stale replies cannot match
    uint8_t reply2[2] = {static_cast<uint8_t>(BleMsgType::Ping), ping_id2};
    console.on_rx_packet(reply2, sizeof(reply2), t += 22000);
    assert(!console.ping_running());
    assert(h.out.find("!!") != std::string::npos);
    assert(h.out.find("Success rate is 100 percent (2/2)") != std::string::npos);
    // Stale/unsolicited probe ids are ignored and never become chat messages.
    {
        const size_t msgs_before = console.message_count();
        uint8_t stale[2] = {static_cast<uint8_t>(BleMsgType::Ping), 0x7F};
        console.on_rx_packet(stale, sizeof(stale), t += 1000);
        assert(console.message_count() == msgs_before);
    }

    // ARQ text failure: after bounded retransmissions the modem reports TextFail and the
    // console marks the message failed instead of leaving it "sending" forever.
    h.clear_out();
    h.clear_tx();
    feed_str(console, "send ack-lost\r", t);
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
    const uint16_t fail_seq = static_cast<uint16_t>(h.tx_packets[0][1]) | (static_cast<uint16_t>(h.tx_packets[0][2]) << 8);
    uint8_t fail_pkt[3] = {static_cast<uint8_t>(BleMsgType::TextFail),
                           static_cast<uint8_t>(fail_seq & 0xFF), static_cast<uint8_t>(fail_seq >> 8)};
    console.on_rx_packet(fail_pkt, sizeof(fail_pkt), t += 700000);
    assert(h.out.find("%ARQ-5-FAIL") != std::string::npos);
    h.clear_out();
    feed_str(console, "sh mes br\r", t);
    assert(h.out.find("failed") != std::string::npos);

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

    // 1. The G.992.2 margin and modulation cap are configured per board (MSG1 advertises them
    // but the peer does not apply the remote value), so both roles may set them locally.
    Harness hs;
    SerialConsole slave("SPLDSL-PICO-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    PhyCounters phy = make_showtime_phy();
    phy.live_cfg.snr_margin_db = 4;
    phy.live_cfg.max_mod_bits = 2;
    phy.live_cfg.tone_mask = kDefaultToneMask;
    slave.on_stats_update(snap, phy, t);

    slave.on_rx_byte('\r', t += 1000);
    feed_str(slave, "enable\rterminal length 0\r", t);
    hs.clear_out();
    feed_str(slave, "sh int dsl 0\r", t);
    assert(hs.out.find("Line profile     : margin=4dB max-mod=QPSK") != std::string::npos);
    assert(hs.out.find("Operating mode   : auto") != std::string::npos);
    // The legacy Master-authoritative claim is gone.
    assert(hs.out.find("Master-authoritative") == std::string::npos);

    feed_str(slave, "conf t\r", t);
    feed_str(slave, "int dsl 0\r", t);
    // Lock Slave to glite explicitly so SPLDSL-only settings are gated off.
    feed_str(slave, "dsl operating-mode glite\r", t);
    assert(slave.dsl_config().operating_mode == OperatingMode::Glite);
    hs.clear_tx();
    hs.clear_out();
    feed_str(slave, "dsl max-modulation qpsk\r", t);
    assert(hs.out.find("%DSL-5-PROFILE") != std::string::npos);
    assert(hs.out.find("% Invalid") == std::string::npos);
    assert(hs.out.find("% Unable") == std::string::npos);
    assert(!hs.tx_packets.empty());
    assert(slave.dsl_config().max_mod_bits == 2);

    hs.clear_tx();
    hs.clear_out();
    feed_str(slave, "dsl target-snr-margin 6\r", t);
    assert(hs.out.find("%DSL-5-PROFILE") != std::string::npos);
    assert(hs.out.find("% Invalid") == std::string::npos);
    assert(hs.out.find("% Unable") == std::string::npos);
    assert(!hs.tx_packets.empty());
    assert(slave.dsl_config().snr_margin_db == 6);

    // SPLDSL-only and removed legacy settings stay refused on Slave in glite mode.
    for (auto cmd : {"no dsl tone 29\r", "dsl phy css\r", "dsl sra\r",
                     "dsl tdd-timeout 100\r", "dsl role master\r"}) {
        hs.clear_out();
        hs.clear_tx();
        feed_str(slave, cmd, t);
        assert(hs.out.find('%') != std::string::npos);
        assert(hs.tx_packets.empty());
    }
    assert(slave.dsl_config().phy_mode == PhyMode::Dmt);
    assert(slave.dsl_config().role == NodeRole::Slave);

    hs.clear_out();
    feed_str(slave, "do sh run\r", t);
    assert(hs.out.find("dsl operating-mode glite") != std::string::npos);
    assert(hs.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(hs.out.find("dsl target-snr-margin 6") != std::string::npos);
    assert(hs.out.find("dsl role") == std::string::npos);
    assert(hs.out.find("dsl phy") == std::string::npos);
    assert(hs.out.find("dsl tone") == std::string::npos);
    assert(hs.out.find("dsl sra") == std::string::npos);
    assert(hs.out.find("dsl tdd-timeout") == std::string::npos);

    // `no dsl operating-mode` restores Slave default (`auto`).
    feed_str(slave, "no dsl operating-mode\r", t);
    assert(slave.dsl_config().operating_mode == OperatingMode::Auto);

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

    // Master rejects `auto` operating-mode and legacy `dsl phy`; accepts `spldsl`, `css`, `glite`.
    for (auto cmd : {"dsl operating-mode auto\r", "dsl phy auto\r", "dsl phy css\r", "dsl phy dmt\r"}) {
        hm.clear_out();
        feed_str(master, cmd, t);
        assert(hm.out.find("Invalid input") != std::string::npos);
    }
    assert(master.dsl_config().operating_mode == OperatingMode::Glite);

    // Switch Master to SPLDSL mode, configure SPLDSL-specific settings, replay, and return to G.lite.
    hm.clear_out();
    hm.clear_tx();
    feed_str(master, "dsl operating-mode spldsl\r", t);
    assert(master.dsl_config().operating_mode == OperatingMode::Spldsl);
    assert(master.dsl_config().phy_mode == PhyMode::Dmt);
    assert(hm.out.find("%DSL-5-MODE") != std::string::npos);
    assert(!hm.tx_packets.empty() && hm.tx_packets.back().size() == cfgpkt::kTotalBytes);
    assert(hm.tx_packets.back()[cfgpkt::kOperatingMode] == static_cast<uint8_t>(OperatingMode::Spldsl));
    feed_str(master, "no dsl sra\rno dsl tone 29\rdsl tdd-timeout 200\r", t);
    assert(!master.dsl_config().sra_enabled);
    assert((master.dsl_config().tone_mask & (1u << 29)) == 0);
    assert(master.dsl_config().tdd_slot_us == 200000);
    {
        PhyCounters phy_tdd = make_showtime_phy();
        phy_tdd.active_mode = OperatingMode::Spldsl;
        phy_tdd.live_cfg = master.dsl_config();
        auto snap_tdd = make_showtime_stats();
        snap_tdd.phy_mode = PhyMode::Dmt;
        master.on_stats_update(snap_tdd, phy_tdd, t += 1000);
        hm.clear_out();
        feed_str(master, "do sh dsl int dsl 0\r", t);
        assert(hm.out.find("Configured Mode  : spldsl") != std::string::npos);
        assert(hm.out.find("Trained Mode     : SPLDSL TDD-DMT") != std::string::npos);
        assert(hm.out.find("Loaded Tones     :") != std::string::npos);
    }
    feed_str(master, "dsl operating-mode css\r", t);
    assert(master.dsl_config().operating_mode == OperatingMode::Css);
    assert(master.dsl_config().phy_mode == PhyMode::Css);
    {
        PhyCounters phy_css = make_showtime_phy();
        phy_css.active_mode = OperatingMode::Css;
        phy_css.live_cfg = master.dsl_config();
        auto snap_css = make_showtime_stats();
        snap_css.phy_mode = PhyMode::Css;
        master.on_stats_update(snap_css, phy_css, t += 1000);
        hm.clear_out();
        feed_str(master, "do sh dsl int dsl 0\r", t);
        assert(hm.out.find("Configured Mode  : css") != std::string::npos);
        assert(hm.out.find("Trained Mode     : SPLDSL CSS (SF4)") != std::string::npos);
    }
    feed_str(master, "no dsl operating-mode\r", t);
    assert(master.dsl_config().operating_mode == OperatingMode::Glite);
    assert(master.dsl_config().phy_mode == PhyMode::Dmt);
    master.on_stats_update(snap, phy, t += 1000);

    feed_str(master, "end\r", t);

    hm.clear_out();
    feed_str(master, "wr mem\r", t);
    assert(hm.out.find("[OK]") != std::string::npos);
    assert(store.present);

    hm.clear_out();
    feed_str(master, "sh start\r", t);
    assert(hm.out.find("hostname CO-DSL-1") != std::string::npos);
    assert(hm.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(hm.out.find("dsl target-snr-margin 5") != std::string::npos);
    // No legacy-only setting may be persisted or echoed back.
    assert(hm.out.find("dsl phy") == std::string::npos);
    assert(hm.out.find("dsl sra") == std::string::npos);
    assert(hm.out.find("dsl tdd-timeout") == std::string::npos);

    // Simulate reboot into fresh SerialConsole loading persisted config
    Harness hm2;
    SerialConsole rebooted("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm2);
    PersistedConfig loaded{};
    assert(MockStore::load(loaded, &store));
    rebooted.apply_persisted_config(loaded);
    assert(std::string(rebooted.hostname()) == "CO-DSL-1");
    assert(rebooted.dsl_config().max_mod_bits == 2);
    assert(rebooted.dsl_config().snr_margin_db == 5);
    assert(rebooted.dsl_config().phy_mode == PhyMode::Dmt);

    // Persisted config keeps operating_mode and mode-specific parameters, while enforcing build-time role.
    Harness hstale;
    SerialConsole stale("SPLDSL-PICO-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hstale);
    PersistedConfig legacy{};
    legacy.hostname[0] = 'O';
    legacy.role = static_cast<uint8_t>(NodeRole::Master);
    legacy.operating_mode = static_cast<uint8_t>(OperatingMode::Glite);
    legacy.max_mod_bits = 1; // BPSK raised to G.lite min when operating_mode == Glite
    legacy.sra_enabled = 0;
    legacy.phy_mode = static_cast<uint8_t>(PhyMode::Dmt);
    legacy.tone_mask = 0x00000FFFu;
    legacy.tdd_slot_us = 400000;
    legacy.finalize_crc();
    assert(legacy.is_valid());
    stale.apply_persisted_config(legacy);
    assert(stale.dsl_config().operating_mode == OperatingMode::Glite);
    assert(stale.dsl_config().max_mod_bits == 2);
    assert(stale.dsl_config().role == NodeRole::Slave); // build-time role wins

    // `test line` in G.lite reports ATM delineation and never fabricates analog readings.
    hm.clear_out();
    feed_str(master, "test line\r", t);
    assert(hm.out.find("Signal Vpp") == std::string::npos);
    assert(hm.out.find("Quiet noise floor") == std::string::npos);
    assert(hm.out.find("ATM delineation") != std::string::npos);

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
    SerialConsole slave("SPLDSL-RP2350-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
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

void test_master_dslam_wifi_cli() {
    struct MockNet {
        WifiConfig wifi{};
        dslam::DslamConfig dslam{};
        WifiStatus ws{};
        dslam::DslamStats dst{};
        CoreAtmBridgeCounters br{};
        uint32_t cleared_sessions = 0;
        uint32_t cleared_counters = 0;
        uint32_t last_ping_dst = 0;
        uint16_t last_ping_id = 0;
        uint16_t last_ping_seq = 0;
        SerialConsole* console = nullptr;
        bool auto_reply_ping = true;
    };

    MockNet mock{};
    mock.ws.state = WifiLinkState::Up;
    mock.ws.admin_up = true;
    mock.ws.rssi_dbm = -54;
    mock.ws.ip = 0xC0A80164u;
    mock.ws.netmask = 0xFFFFFF00u;
    mock.ws.gateway = 0xC0A80101u;
    mock.ws.dns1 = 0x01010101u;
    mock.ws.dns2 = 0x08080808u;
    mock.dst.ppp_state = dslam::PppState::Up;
    mock.dst.session_id = 7;
    std::snprintf(mock.dst.peer_user, sizeof(mock.dst.peer_user), "otenet@otenet.gr");
    mock.dst.seen_pvcs[0] = {8, 35, 42};

    Harness h;
    SerialConsole c("DSLAM-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    mock.console = &c;
    NetOps nops{};
    nops.user = &mock;
    nops.apply_wifi_config = [](const WifiConfig& cfg, void* u) {
        static_cast<MockNet*>(u)->wifi = cfg;
        return true;
    };
    nops.apply_dslam_config = [](const dslam::DslamConfig& cfg, void* u) {
        static_cast<MockNet*>(u)->dslam = cfg;
        return true;
    };
    nops.get_wifi_status = [](WifiStatus& out, void* u) {
        out = static_cast<MockNet*>(u)->ws;
        return true;
    };
    nops.get_dslam_stats = [](dslam::DslamStats& out, CoreAtmBridgeCounters& br, uint64_t, void* u) {
        auto* m = static_cast<MockNet*>(u);
        out = m->dst;
        br = m->br;
        return true;
    };
    nops.get_napt_entries = [](dslam::NaptEntry* out, size_t max_e, uint64_t, void*) -> size_t {
        if (max_e < 1) return 0;
        out[0] = {};
        out[0].used = true;
        out[0].proto = 6;
        out[0].inner_ip = dslam::kDefaultPeerIp;
        out[0].inner_port = 51000;
        out[0].mapped_port = 49152;
        out[0].remote_ip = 0x01010101u;
        out[0].remote_port = 443;
        out[0].pkts_out = 10;
        out[0].pkts_in = 12;
        return 1;
    };
    nops.clear_pppoe_session = [](uint64_t, void* u) { ++static_cast<MockNet*>(u)->cleared_sessions; };
    nops.clear_net_counters = [](void* u) { ++static_cast<MockNet*>(u)->cleared_counters; };
    nops.send_icmp_echo = [](uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void* u) -> bool {
        auto* m = static_cast<MockNet*>(u);
        m->last_ping_dst = dst_ip;
        m->last_ping_id = id;
        m->last_ping_seq = seq;
        if (m->auto_reply_ping && m->console) {
            m->console->on_icmp_reply(dst_ip, id, seq, 57, now_us + 4000ULL);
        }
        return true;
    };
    c.set_net_ops(nops);

    uint64_t t = 1000000ULL;
    c.on_stats_update(make_showtime_stats(), PhyCounters{}, t);
    auto run = [&](const char* input) {
        h.clear_out();
        feed_str(c, input, t);
        return h.out;
    };

    // Open session & enter privileged EXEC
    run("\renable\rterminal length 0\r");

    // Verify default PPPoE credentials (otenet@otenet.gr / otenet)
    assert(std::strcmp(c.dslam_config().accounts[0].username, "otenet@otenet.gr") == 0);
    assert(std::strcmp(c.dslam_config().accounts[0].password, "otenet") == 0);

    // Configure Wlan0 (SSID with spaces, WPA2-PSK, no shutdown) + invalid PSK rejection
    assert(run("conf t\rinterface wlan 1\r").find("Invalid input") != std::string::npos);
    assert(run("interface wlan1\r").find("Invalid input") != std::string::npos);
    assert(run("interface wlan 0\r").find("DSLAM-A(config-if)#") != std::string::npos);
    assert(run("wpa-psk short\r").find("Invalid input") != std::string::npos); // < 8 chars
    assert(run("ssid My Home WiFi\r").find("Invalid") == std::string::npos);
    assert(run("wpa-psk supersecret123\r").find("Invalid") == std::string::npos);
    assert(run("no shutdown\r").find("Invalid") == std::string::npos);
    assert(std::strcmp(c.wifi_config().ssid, "My Home WiFi") == 0);
    assert(std::strcmp(c.wifi_config().psk, "supersecret123") == 0);
    assert(c.wifi_config().admin_up);
    assert(c.dsl_config().admin_up); // Wlan0 command didn't touch DSL0

    // Direct interface switch from Wlan0 -> DSL0 and configure PVC / encap / PPPoE pool
    assert(run("interface dsl 0\r").find("DSLAM-A(config-if)#") != std::string::npos);
    assert(run("pvc 256/35\r").find("Invalid input") != std::string::npos);
    assert(run("pvc 8/31\r").find("Invalid input") != std::string::npos);
    assert(run("pvc 0/38\r").find("Invalid") == std::string::npos);
    assert(run("encapsulation vc-mux\r").find("Invalid") == std::string::npos);
    assert(run("pppoe local-ip 10.77.0.1\r").find("Invalid") == std::string::npos);
    assert(run("pppoe peer-ip 10.77.0.1\r").find("must be different") != std::string::npos);
    assert(run("pppoe peer-ip 10.77.0.2\r").find("Invalid") == std::string::npos);
    assert(c.dslam_config().vpi == 0 && c.dslam_config().vci == 38);
    assert(c.dslam_config().encap == dslam::AtmEncap::VcMux);

    // Global `username` from (config-if)
    assert(run("username labuser password labpass\r").find("DSLAM-A(config)#") != std::string::npos);
    assert(run("no username otenet@otenet.gr\r").find("Invalid") == std::string::npos);
    assert(run("end\r").find("DSLAM-A#") != std::string::npos);

    // Verify show commands
    assert(run("show interfaces wlan 0\r").find("192.168.1.100") != std::string::npos);
    assert(run("show ip interface brief\r").find("192.168.1.100") != std::string::npos);
    assert(run("show atm pvc\r").find("8/35(42)") != std::string::npos);
    assert(run("show pppoe session\r").find("otenet@otenet.gr") != std::string::npos);
    assert(run("show ip nat translations\r").find("100.64.0.2:51000") != std::string::npos);
    assert(run("clear pppoe session\r").find("cleared") != std::string::npos);
    assert(mock.cleared_sessions == 1);

    // Verify ICMP ping (2 probes, mocked instant replies)
    const auto pout = run("ping 1.1.1.1 repeat 2\r");
    assert(pout.find("Sending 2, 60-byte ICMP Echos to 1.1.1.1") != std::string::npos);
    assert(pout.find("!") != std::string::npos);
    t += 300000ULL;
    c.tick(t, true);
    assert(h.out.find("Success rate is 100 percent (2/2)") != std::string::npos);

    // Full running-config replay test with both interfaces + non-default settings + accounts!
    const auto rc_out = run("show running-config\r");
    const auto body = rc_out.substr(rc_out.find("!\r\n"));
    const auto config = body.substr(0, body.find("end\r\n") + 5);
    assert(config.find("no username otenet@otenet.gr") != std::string::npos);
    assert(config.find("username labuser password labpass") != std::string::npos);
    assert(config.find("pvc 0/38") != std::string::npos);
    assert(config.find("ssid My Home WiFi") != std::string::npos);

    // Reset a fresh console and replay the exported running-config body!
    Harness h2;
    SerialConsole c2("DSLAM-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h2);
    feed_str(c2, "\renable\rterminal length 0\rconf t\r", t);
    h2.clear_out();
    feed_str(c2, config.c_str(), t);
    assert(h2.out.find("Invalid input") == std::string::npos);
    assert(c2.cli_mode() == SerialConsole::CliMode::Exec);
    assert(std::strcmp(c2.wifi_config().ssid, "My Home WiFi") == 0);
    assert(std::strcmp(c2.wifi_config().psk, "supersecret123") == 0);
    assert(c2.wifi_config().admin_up);
    assert(c2.dslam_config().vpi == 0 && c2.dslam_config().vci == 38);
    assert(c2.dslam_config().encap == dslam::AtmEncap::VcMux);
    assert(c2.dslam_config().local_ip == 0x0A4D0001u && c2.dslam_config().peer_ip == 0x0A4D0002u);

    // PersistedConfig v7 round-trip!
    PersistedConfig pc = PersistedConfig::from_state("DSLAM-A", c2.dsl_config(), c2.wifi_config(), c2.dslam_config());
    assert(pc.is_valid());
    SerialConsole c3("DSLAM-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h2);
    c3.apply_persisted_config(pc);
    assert(std::strcmp(c3.wifi_config().ssid, "My Home WiFi") == 0);
    assert(c3.dslam_config().vpi == 0 && c3.dslam_config().vci == 38);

    // Verify Master rejects Slave-only CPE commands!
    assert(run("show ip dhcp binding\r").find("Invalid input") != std::string::npos);
    assert(run("show interfaces usb 0\r").find("Invalid input") != std::string::npos);
    assert(run("show interfaces lan 0\r").find("Invalid input") != std::string::npos);
    assert(run("conf t\rinterface lan 0\r").find("Invalid input") != std::string::npos);
    assert(run("interface dsl 0\rpppoe username u password p\r").find("Invalid input") != std::string::npos);
    assert(run("end\r").find("DSLAM-A#") != std::string::npos);

    // Verify Slave CPE networking CLI (Wlan0 SoftAP, Usb0 NCM, Lan0 gateway, PPPoE client, DHCP, NAT, ping)!
    struct MockSlaveNet {
        WifiConfig last_wifi{};
        cpe::CpeConfig last_cpe{};
        WifiStatus ws{};
        UsbNetStatus us{};
        cpe::CpeStats cst{};
        CoreAtmBridgeCounters br{};
        cpe::CpeNaptEntry napt[2]{};
        cpe::DhcpLease leases[2]{};
        int cleared_sessions = 0;
        SerialConsole* console = nullptr;
    } smock;
    smock.ws.is_ap = true;
    smock.ws.state = WifiLinkState::Up;
    smock.ws.admin_up = true;
    smock.ws.ap_clients = 1;
    smock.us.mounted = true;
    smock.us.link_up = true;
    smock.us.rx_frames = 42;
    smock.us.tx_frames = 40;
    smock.cst.ppp_state = dslam::PppState::Up;
    smock.cst.session_id = 7;
    smock.cst.wan_ip = 0x64400002u;
    smock.cst.wan_peer_ip = 0x64400001u;
    smock.cst.wan_dns1 = 0x08080808u;
    std::snprintf(smock.cst.ac_name, sizeof(smock.cst.ac_name), "SPLDSL-RP2350-A");
    smock.cst.seen_pvcs[0] = {8, 35, 99};
    smock.leases[0].used = true;
    smock.leases[0].ip = 0xC0A82A64u;
    smock.leases[0].port = cpe::LanPort::Usb;
    smock.leases[0].expires_us = 9999999999ULL;
    std::snprintf(smock.leases[0].hostname, sizeof(smock.leases[0].hostname), "host-pc");
    smock.napt[0].used = true;
    smock.napt[0].proto = 6;
    smock.napt[0].inner_ip = 0xC0A82A64u;
    smock.napt[0].inner_port = 51234;
    smock.napt[0].remote_ip = 0x01010101u;
    smock.napt[0].remote_port = 443;
    smock.napt[0].mapped_port = 49152;

    Harness hs;
    SerialConsole slave("SPLDSL-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    smock.console = &slave;
    NetOps sops{};
    sops.user = &smock;
    sops.apply_wifi_config = [](const WifiConfig& cfg, void* u) {
        static_cast<MockSlaveNet*>(u)->last_wifi = cfg;
        return true;
    };
    sops.apply_cpe_config = [](const cpe::CpeConfig& cfg, void* u) {
        static_cast<MockSlaveNet*>(u)->last_cpe = cfg;
        return true;
    };
    sops.get_wifi_status = [](WifiStatus& out, void* u) {
        out = static_cast<MockSlaveNet*>(u)->ws;
        return true;
    };
    sops.get_usb_net_status = [](UsbNetStatus& out, void* u) {
        out = static_cast<MockSlaveNet*>(u)->us;
        return true;
    };
    sops.get_cpe_stats = [](cpe::CpeStats& out, CoreAtmBridgeCounters& br, uint64_t, void* u) {
        auto* m = static_cast<MockSlaveNet*>(u);
        out = m->cst;
        br = m->br;
        return true;
    };
    sops.get_cpe_napt_entries = [](cpe::CpeNaptEntry* out, size_t max_e, uint64_t, void* u) -> size_t {
        auto* m = static_cast<MockSlaveNet*>(u);
        if (max_e < 1) return 0;
        out[0] = m->napt[0];
        return 1;
    };
    sops.get_dhcp_leases = [](cpe::DhcpLease* out, size_t max_e, uint64_t, void* u) -> size_t {
        auto* m = static_cast<MockSlaveNet*>(u);
        if (max_e < 1) return 0;
        out[0] = m->leases[0];
        return 1;
    };
    sops.clear_pppoe_session = [](uint64_t, void* u) { ++static_cast<MockSlaveNet*>(u)->cleared_sessions; };
    sops.send_icmp_echo = [](uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void* u) {
        auto* m = static_cast<MockSlaveNet*>(u);
        if (m->console) m->console->on_icmp_reply(dst_ip, id, seq, 64, now_us + 5000);
        return true;
    };
    slave.set_net_ops(sops);

    auto srun = [&](const char* cmd) {
        hs.clear_out();
        feed_str(slave, cmd, t);
        return hs.out;
    };
    feed_str(slave, "\renable\rterminal length 0\r", t);

    // Slave rejects Master-only BRAS commands
    feed_str(slave, "conf t\r", t);
    assert(srun("username foo password bar\r").find("Invalid input") != std::string::npos);
    feed_str(slave, "interface dsl 0\r", t);
    assert(srun("pppoe local-ip 10.0.0.1\r").find("Invalid input") != std::string::npos);
    assert(srun("pppoe peer-ip 10.0.0.2\r").find("Invalid input") != std::string::npos);

    // Slave accepts CPE PVC, encap, PPPoE client creds, Wlan0 SoftAP, and Lan0 gateway IP
    assert(srun("pvc 0/38\r").find("Invalid") == std::string::npos);
    assert(srun("encapsulation vc-mux\r").find("Invalid") == std::string::npos);
    assert(srun("pppoe username alice password secret\r").find("Invalid") == std::string::npos);
    assert(srun("interface wlan 0\r").find("SPLDSL-B(config-if)#") != std::string::npos);
    assert(srun("ssid My CPE AP\r").find("Invalid") == std::string::npos);
    assert(srun("wpa-psk cpepassword99\r").find("Invalid") == std::string::npos);
    assert(srun("interface lan 0\r").find("SPLDSL-B(config-if)#") != std::string::npos);
    assert(srun("ip address 192.168.55.0\r").find("Invalid") != std::string::npos);
    assert(srun("ip address 192.168.55.1\r").find("Invalid") == std::string::npos);
    assert(srun("end\r").find("SPLDSL-B#") != std::string::npos);

    // Slave diagnostics & ICMP ping
    assert(srun("show interfaces brief\r").find("Usb0") != std::string::npos);
    assert(srun("show interfaces usb 0\r").find("CDC-NCM") != std::string::npos);
    assert(srun("show interfaces wlan 0\r").find("SoftAP") != std::string::npos);
    assert(srun("show interfaces lan 0\r").find("192.168.55.1") != std::string::npos);
    assert(srun("show atm pvc\r").find("8/35(99)") != std::string::npos);
    assert(srun("show pppoe session\r").find("SPLDSL-RP2350-A") != std::string::npos);
    assert(srun("show ip interface brief\r").find("100.64.0.2") != std::string::npos);
    assert(srun("show ip dhcp binding\r").find("host-pc") != std::string::npos);
    assert(srun("show ip nat translations\r").find("192.168.42.100:51234") != std::string::npos);
    assert(srun("clear pppoe session\r").find("cleared") != std::string::npos);
    assert(smock.cleared_sessions == 1);
    const auto spout = srun("ping 100.64.0.1 repeat 2\r");
    assert(spout.find("Sending 2, 60-byte ICMP Echos to 100.64.0.1") != std::string::npos);
    assert(spout.find("!") != std::string::npos);
    t += 300000ULL;
    slave.tick(t, true);
    assert(hs.out.find("Success rate is 100 percent (2/2)") != std::string::npos);

    // Slave running-config replay & PersistedConfig round-trip
    const std::string srun_cfg = srun("show running-config\r");
    const size_t sb = srun_cfg.find("!\r\n");
    const size_t se = srun_cfg.find("end\r\n");
    assert(sb != std::string::npos && se != std::string::npos && se > sb);
    const std::string sbody = srun_cfg.substr(sb, se + 5 - sb);

    Harness hs2;
    SerialConsole slave2("SPLDSL-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs2);
    feed_str(slave2, "\renable\rterminal length 0\rconf t\r", t);
    hs2.clear_out();
    feed_str(slave2, sbody.c_str(), t);
    assert(hs2.out.find("Invalid") == std::string::npos);
    assert(slave2.cpe_config().vpi == 0 && slave2.cpe_config().vci == 38);
    assert(slave2.cpe_config().encap == dslam::AtmEncap::VcMux);
    assert(slave2.cpe_config().lan_ip == 0xC0A83701u);
    assert(std::strcmp(slave2.cpe_config().username, "alice") == 0);
    assert(std::strcmp(slave2.wifi_config().ssid, "My CPE AP") == 0);

    PersistedConfig spc = PersistedConfig::from_slave_state("SPLDSL-B", slave2.dsl_config(),
                                                            slave2.wifi_config(), slave2.cpe_config());
    assert(spc.is_valid());
    SerialConsole slave3("SPLDSL-B", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs2);
    slave3.apply_persisted_config(spc);
    assert(slave3.cpe_config().vpi == 0 && slave3.cpe_config().vci == 38);
    assert(slave3.cpe_config().lan_ip == 0xC0A83701u);
    assert(std::strcmp(slave3.cpe_config().username, "alice") == 0);
    assert(std::strcmp(slave3.wifi_config().ssid, "My CPE AP") == 0);

    std::printf("  [PASS] Master DSLAM & Slave CPE CLI, ICMP ping, config replay & role honesty\n");
}

void test_ipv6_cli_and_v7_migration() {
    using namespace spldsl::ipv6;
    uint64_t t = 5000000ULL;

    // 1. PersistedConfig v7 -> v8 automatic migration preserves Wi-Fi creds and defaults IPv6 to NdpProxy!
    PersistedConfigV7 v7{};
    std::snprintf(v7.hostname, sizeof(v7.hostname), "MIGRATE-A");
    v7.role = static_cast<uint8_t>(NodeRole::Master);
    v7.wifi_admin_up = 1;
    std::snprintf(v7.wifi_ssid, sizeof(v7.wifi_ssid), "HomeWiFi");
    std::snprintf(v7.wifi_psk, sizeof(v7.wifi_psk), "supersecret123");
    v7.dslam_vpi = 8;
    v7.dslam_vci = 35;
    std::snprintf(v7.ppp_accounts[0].username, sizeof(v7.ppp_accounts[0].username), "ote@ote.gr");
    std::snprintf(v7.ppp_accounts[0].password, sizeof(v7.ppp_accounts[0].password), "pass123");
    v7.crc32 = PersistedConfig::compute_crc32(reinterpret_cast<const uint8_t*>(&v7),
                                              offsetof(PersistedConfigV7, crc32));

    PersistedConfig migrated{};
    assert(PersistedConfig::migrate_v7(reinterpret_cast<const uint8_t*>(&v7), sizeof(v7), migrated));
    assert(migrated.is_valid());
    assert(migrated.version == PersistedConfig::kVersion);
    assert(std::strcmp(migrated.hostname, "MIGRATE-A") == 0);
    assert(std::strcmp(migrated.wifi_ssid, "HomeWiFi") == 0);
    assert(std::strcmp(migrated.wifi_psk, "supersecret123") == 0);
    assert(migrated.to_dslam_config().ipv6_mode == Ipv6Mode::NdpProxy);
    assert(migrated.to_dslam_config().ipv6_ula_prefix == kDefaultUlaPrefix);

    // 2. Master IPv6 CLI: config, validation, diagnostics, ping (auto & explicit `ping ipv6`), replay
    Harness hm;
    SerialConsole master("DSLAM-V6", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm);
    struct V6Mock {
        SerialConsole* console = nullptr;
        Ipv6Addr last_ping6{};
        int ping6_calls = 0;
    } mock{&master, {}, 0};

    NetOps ops{};
    ops.user = &mock;
    ops.get_wifi_status = [](WifiStatus& out, void*) -> bool {
        out = WifiStatus{};
        out.state = WifiLinkState::Up;
        out.admin_up = true;
        out.ipv6_up = true;
        parse_ipv6("2001:db8:1::10", out.ipv6_addr);
        parse_ipv6("fe80::10", out.ipv6_ll);
        parse_ipv6("2001:db8:1::", out.ipv6_prefix);
        parse_ipv6("fe80::1", out.ipv6_gateway);
        parse_ipv6("2606:4700:4700::1111", out.ipv6_dns1);
        return true;
    };
    ops.get_dslam_stats = [](dslam::DslamStats& out, CoreAtmBridgeCounters&, uint64_t, void*) -> bool {
        out = dslam::DslamStats{};
        out.ppp_state = dslam::PppState::Up;
        out.ipv6cp_up = true;
        out.ipv6_mode = Ipv6Mode::NdpProxy;
        out.delegated_is_global = true;
        parse_ipv6("2001:db8:1::", out.delegated_prefix);
        out.our_iid[7] = 1;
        out.peer_iid[7] = 2;
        return true;
    };
    ops.get_ndp_proxy_entries = [](dslam::NdpProxyEntry* out, size_t max_n, uint64_t now_us, void*) -> size_t {
        if (max_n == 0) return 0;
        out[0] = dslam::NdpProxyEntry{};
        out[0].used = true;
        parse_ipv6("2001:db8:1::cafe", out[0].addr);
        out[0].last_seen_us = now_us;
        out[0].ns_proxied = 3;
        return 1;
    };
    ops.get_nat66_entries = [](dslam::Nat66Entry* out, size_t max_n, uint64_t now_us, void*) -> size_t {
        if (max_n == 0) return 0;
        out[0] = dslam::Nat66Entry{};
        out[0].used = true;
        out[0].next_hdr = 6;
        parse_ipv6("fd53:504c:4453:1::9", out[0].inner_ip);
        parse_ipv6("2606:4700:4700::1111", out[0].remote_ip);
        out[0].mapped_port = 50001;
        out[0].last_used_us = now_us;
        return 1;
    };
    ops.send_icmp6_echo = [](const Ipv6Addr& dst, uint16_t id, uint16_t seq, uint64_t now_us, void* u) -> bool {
        auto* m = static_cast<V6Mock*>(u);
        m->last_ping6 = dst;
        ++m->ping6_calls;
        m->console->on_icmp6_reply(dst, id, seq, 64, now_us + 2000ULL);
        return true;
    };
    master.set_net_ops(ops);

    auto mrun = [&](const char* cmd) {
        hm.clear_out();
        feed_str(master, cmd, t);
        return hm.out;
    };
    feed_str(master, "\renable\rterminal length 0\r", t);

    assert(mrun("show ipv6 interface brief\r").find("2001:db8:1::10") != std::string::npos);
    assert(mrun("show ipv6 interface\r").find("2001:db8:1::/64") != std::string::npos);
    assert(mrun("show ipv6 neighbors\r").find("2001:db8:1::cafe") != std::string::npos);
    assert(mrun("show ipv6 nat translations\r").find("fd53:504c:4453:1::9") != std::string::npos);
    assert(mrun("show pppoe session\r").find("Delegated /64") != std::string::npos);

    // Auto-detected IPv6 ping AND explicit `ping ipv6`
    assert(mrun("ping 2606:4700:4700::1111 repeat 2\r").find("ICMPv6 Echos to 2606:4700:4700::1111") != std::string::npos);
    t += 300000ULL;
    master.tick(t, true);
    assert(hm.out.find("Success rate is 100 percent (2/2)") != std::string::npos);

    assert(mrun("ping ipv6 2001:db8:1::cafe repeat 2\r").find("ICMPv6 Echos to 2001:db8:1::cafe") != std::string::npos);
    t += 300000ULL;
    master.tick(t, true);
    assert(hm.out.find("Success rate is 100 percent (2/2)") != std::string::npos);

    // Master interface dsl 0 IPv6 config + invalid prefix rejection + replay
    feed_str(master, "conf t\rinterface dsl 0\r", t);
    assert(mrun("ipv6 prefix fd12::1/64\r").find("Invalid") != std::string::npos);
    assert(mrun("ipv6 prefix fe80::/64\r").find("Invalid") != std::string::npos);
    assert(mrun("ipv6 prefix fd12:3456:789a:1::/64\r").find("Invalid") == std::string::npos);
    assert(mrun("ipv6 mode nat66\r").find("Invalid") == std::string::npos);
    assert(master.dslam_config().ipv6_mode == Ipv6Mode::Nat66);
    assert(mrun("end\r").find("DSLAM-V6#") != std::string::npos);

    const std::string mcfg = mrun("show running-config\r");
    assert(mcfg.find("ipv6 mode nat66") != std::string::npos);
    assert(mcfg.find("ipv6 prefix fd12:3456:789a:1::/64") != std::string::npos);
    const size_t mb = mcfg.find("!\r\n");
    const size_t me = mcfg.find("end\r\n");
    assert(mb != std::string::npos && me != std::string::npos);
    Harness hm2;
    SerialConsole master2("DSLAM-V6", NodeRole::Master, Harness::on_out, Harness::on_tx, &hm2);
    feed_str(master2, "\renable\rterminal length 0\rconf t\r", t);
    hm2.clear_out();
    feed_str(master2, mcfg.substr(mb, me + 5 - mb).c_str(), t);
    assert(hm2.out.find("Invalid") == std::string::npos);
    assert(master2.dslam_config().ipv6_mode == Ipv6Mode::Nat66);
    Ipv6Addr exp_pfx{};
    assert(parse_ipv6("fd12:3456:789a:1::", exp_pfx));
    assert(master2.dslam_config().ipv6_ula_prefix == exp_pfx);

    // 3. Slave rejects Master-only `ipv6 mode`/`ipv6 prefix` and accepts `no ipv6 enable` + replay!
    Harness hs;
    SerialConsole slave("CPE-V6", NodeRole::Slave, Harness::on_out, Harness::on_tx, &hs);
    auto srun = [&](const char* cmd) {
        hs.clear_out();
        feed_str(slave, cmd, t);
        return hs.out;
    };
    feed_str(slave, "\renable\rterminal length 0\rconf t\rinterface dsl 0\r", t);
    assert(srun("ipv6 mode nat66\r").find("Invalid input") != std::string::npos);
    assert(srun("ipv6 prefix fd12::/64\r").find("Invalid input") != std::string::npos);
    assert(srun("no ipv6 enable\r").find("Invalid") == std::string::npos);
    assert(!slave.cpe_config().ipv6_enabled);
    assert(srun("end\r").find("CPE-V6#") != std::string::npos);
    assert(srun("show ipv6 nat translations\r").find("Invalid input") != std::string::npos);
    const std::string scfg = srun("show running-config\r");
    assert(scfg.find("no ipv6 enable") != std::string::npos);

    std::printf("  [PASS] IPv6 CLI, ping ipv6, config replay & PersistedConfig v7->v8 migration\n");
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
    test_master_dslam_wifi_cli();
    test_ipv6_cli_and_v7_migration();
    std::printf("ALL test_serial_console PASSED!\n");
    return 0;
}

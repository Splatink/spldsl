#include "serial_console.hpp"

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

void test_slip_coexistence() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;

    assert(console.mode() == SerialConsole::Mode::Slip);

    // Send a SLIP TX frame containing an escaped 0xC0 byte: [0xC0][0x03][0x01][0xDB 0xDC][0xC0]
    const uint8_t frame[] = {0xC0, 0x03, 0x01, 0xDB, 0xDC, 0xC0};
    for (uint8_t b : frame) console.on_rx_byte(b, t);
    assert(console.mode() == SerialConsole::Mode::Slip);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0].size() == 2);
    assert(h.tx_packets[0][0] == 0x01 && h.tx_packets[0][1] == 0xC0);

    // Stats update in SLIP mode emits SLIP frame on channel 0x02
    h.clear_out();
    auto snap = make_showtime_stats();
    auto raw = serialize_stats(snap);
    PhyCounters phy;
    phy.tx_dur_us = 14200;
    phy.demod_us = 9100;
    console.on_stats_update(snap, raw.data(), raw.size(), phy, t);
    assert(!h.out.empty());
    assert(static_cast<uint8_t>(h.out.front()) == 0xC0);
    assert(static_cast<uint8_t>(h.out[1]) == 0x02);
    assert(static_cast<uint8_t>(h.out.back()) == 0xC0);

    // Pressing Enter switches from SLIP -> TUI
    h.clear_out();
    console.on_rx_byte('\r', t += 10000);
    assert(console.mode() == SerialConsole::Mode::Tui);
    assert(h.out.find("spldsl") != std::string::npos);
    assert(h.out.find("Showtime") != std::string::npos);

    // Receiving a valid SLIP TX frame while in TUI auto-switches back to SLIP!
    h.clear_tx();
    const uint8_t retrain_slip[] = {0xC0, 0x03, 0x04, 0x01, 0x00, 0xC0};
    for (uint8_t b : retrain_slip) console.on_rx_byte(b, t += 1000);
    assert(console.mode() == SerialConsole::Mode::Slip);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0].size() == 3 && h.tx_packets[0][0] == 0x04 && h.tx_packets[0][1] == 0x01);

    std::printf("  [PASS] SLIP coexistence & auto-switching\n");
}

void test_tui_features() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    auto raw = serialize_stats(snap);
    PhyCounters phy;
    phy.tx_dur_us = 14200;
    phy.demod_us = 9100;
    console.on_stats_update(snap, raw.data(), raw.size(), phy, t);

    // Enter TUI
    console.on_rx_byte('\r', t += 10000);
    assert(console.mode() == SerialConsole::Mode::Tui);
    assert(console.tui_page() == SerialConsole::TuiPage::Monitor);

    // Scope sample cycling 64 -> 16 -> 32 -> 64
    assert(console.scope_samples() == 64);
    console.on_rx_byte('s', t += 1000);
    assert(console.scope_samples() == 16);
    console.on_rx_byte('s', t += 1000);
    assert(console.scope_samples() == 32);
    console.on_rx_byte('s', t += 1000);
    assert(console.scope_samples() == 64);

    // Pause, zoom, SNR/Bits toggles (never both off)
    console.on_rx_byte(' ', t += 1000);
    assert(console.scope_paused());
    console.on_rx_byte('z', t += 1000);
    assert(console.scope_zoomed());
    console.on_rx_byte('z', t += 1000);
    assert(!console.scope_zoomed());

    console.on_rx_byte('n', t += 1000);
    assert(!console.show_snr() && console.show_bits());
    console.on_rx_byte('b', t += 1000);
    assert(console.show_snr() && !console.show_bits());

    // Switch to Diagnostics (2)
    h.clear_out();
    console.on_rx_byte('2', t += 1000);
    assert(console.tui_page() == SerialConsole::TuiPage::Diagnostics);
    assert(h.out.find("LINE DIAGNOSTICS") != std::string::npos);
    assert(h.out.find("Est. attenuation") != std::string::npos);
    assert(h.out.find("64-QAM") != std::string::npos);

    // Retrain (r)
    h.clear_tx();
    console.on_rx_byte('r', t += 1000);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Config));
    assert(h.tx_packets[0][1] == 1);

    // Event log (3) + CSV dump (e)
    h.clear_out();
    console.on_rx_byte('3', t += 1000);
    assert(console.tui_page() == SerialConsole::TuiPage::EventLog);
    assert(h.out.find("Retrain requested") != std::string::npos);
    h.clear_out();
    console.on_rx_byte('e', t += 1000);
    assert(h.out.find("Time,Event\r\n") != std::string::npos);
    // Next key returns to TUI
    h.clear_out();
    console.on_rx_byte(' ', t += 1000);
    assert(h.out.find("EVENT LOG") != std::string::npos);

    // Messages (4) + compose (m) + ACK
    h.clear_tx();
    feed_str(console, "mHello wire!\r", t);
    assert(console.tui_page() == SerialConsole::TuiPage::Messages);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
    uint16_t seq = static_cast<uint16_t>(h.tx_packets[0][1]) | (static_cast<uint16_t>(h.tx_packets[0][2]) << 8);
    auto ack = make_ble_text_ack_packet(seq);
    console.on_rx_packet(ack.data(), ack.size(), t += 10000);
    h.clear_out();
    console.on_rx_byte(0x0C, t += 1000); // Ctrl-L redraw
    assert(h.out.find("[delivered]") != std::string::npos);

    // Speedtest (5) + start (t) + report + stop (t)
    h.clear_tx();
    console.on_rx_byte('5', t += 1000);
    assert(console.tui_page() == SerialConsole::TuiPage::Speedtest);
    console.on_rx_byte('t', t += 1000);
    assert(console.speedtest_running());
    assert(h.tx_packets.size() == 1 && h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::SpeedTest) &&
           h.tx_packets[0][1] == 1);
    auto rep = make_ble_speedtest_packet(SpeedTestState::Running, 4000, 95000, 190000);
    console.on_rx_packet(rep.data(), rep.size(), t += 100000);
    h.clear_out();
    console.on_rx_byte(0x0C, t += 1000);
    assert(h.out.find("190.0 kbps") != std::string::npos);
    console.on_rx_byte('t', t += 1000);
    assert(!console.speedtest_running());

    std::printf("  [PASS] TUI pages, scope/tone controls, retrain, CSV, ARQ chat, speedtest\n");
}

void test_cisco_cli() {
    Harness h;
    SerialConsole console("SPLDSL-PICO-A", NodeRole::Master, Harness::on_out, Harness::on_tx, &h);
    uint64_t t = 1000000;
    auto snap = make_showtime_stats();
    auto raw = serialize_stats(snap);
    PhyCounters phy;
    console.on_stats_update(snap, raw.data(), raw.size(), phy, t);

    // Enter TUI then switch to CLI with 'c' — starts directly at '#' (no useless enable gate!)
    console.on_rx_byte('\r', t += 1000);
    h.clear_out();
    console.on_rx_byte('c', t += 1000);
    assert(console.mode() == SerialConsole::Mode::Cli);
    assert(console.cli_mode() == SerialConsole::CliMode::Exec);
    assert(h.out.find("SPLDSL-PICO-A#") != std::string::npos);

    // '?' context help in EXEC
    h.clear_out();
    console.on_rx_byte('?', t += 1000);
    assert(h.out.find("configure") != std::string::npos);
    assert(h.out.find("show") != std::string::npos);
    assert(h.out.find("tui") != std::string::npos);

    // Show commands with abbreviations work immediately
    h.clear_out();
    feed_str(console, "sh int dsl 0\r", t);
    assert(h.out.find("dsl 0 is up, line protocol is Showtime") != std::string::npos);
    assert(h.out.find("Line profile:") != std::string::npos);
    assert(h.out.find("Est. attenuation") != std::string::npos);
    assert(h.out.find("Signal-to-noise:") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl t\r", t);
    assert(h.out.find("T8") != std::string::npos);
    assert(h.out.find("Pilot") != std::string::npos);

    h.clear_out();
    feed_str(console, "sh dsl sc 32\r", t);
    assert(h.out.find("32 samples") != std::string::npos);

    // Tab completion: "sh\t" -> "show "
    h.clear_out();
    feed_str(console, "sh\tver\r", t);
    assert(h.out.find("SPLDSL Mini-ADSL") != std::string::npos);

    // Configure terminal -> hostname -> interface dsl 0 -> real DSL line settings
    h.clear_tx();
    feed_str(console, "conf t\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::Config);

    h.clear_out();
    feed_str(console, "hostname R1-DSL\r", t);
    assert(std::string(console.hostname()) == "R1-DSL");
    assert(h.out.find("R1-DSL(config)#") != std::string::npos);

    feed_str(console, "int dsl 0\r", t);
    assert(console.cli_mode() == SerialConsole::CliMode::ConfigIf);

    // Real DSL settings: target SNR margin, max modulation, SRA, tone masking, TDD timeout, shutdown
    feed_str(console, "dsl target-snr-margin 6\r", t);
    assert(console.dsl_config().snr_margin_db == 6);
    assert(!h.tx_packets.empty() && h.tx_packets.back().size() == 15 && h.tx_packets.back()[1] == 2);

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
    assert(h.out.find("hostname R1-DSL") != std::string::npos);
    assert(h.out.find("dsl target-snr-margin 6") != std::string::npos);
    assert(h.out.find("dsl max-modulation qpsk") != std::string::npos);
    assert(h.out.find("no dsl sra") != std::string::npos);
    assert(h.out.find("no dsl tone 29") != std::string::npos);
    assert(h.out.find("dsl tdd-timeout 200") != std::string::npos);
    assert(h.out.find(" shutdown\r\n") != std::string::npos);

    // Restore defaults and bring back up
    feed_str(console, "default\r", t);
    assert(console.dsl_config().admin_up);
    assert(console.dsl_config().snr_margin_db == 2);
    assert(console.dsl_config().max_mod_bits == 6);
    assert(console.dsl_config().sra_enabled);
    assert(console.dsl_config().tone_mask == kDefaultToneMask);

    // Ctrl-Z returns straight to Exec
    console.on_rx_byte(0x1A, t += 1000);
    assert(console.cli_mode() == SerialConsole::CliMode::Exec);

    // Send ARQ message with spaces
    h.clear_tx();
    feed_str(console, "send hello from cisco cli\r", t);
    assert(h.tx_packets.size() == 1);
    assert(h.tx_packets[0][0] == static_cast<uint8_t>(BleMsgType::Text));
    std::string sent_txt(reinterpret_cast<const char*>(h.tx_packets[0].data() + 3), h.tx_packets[0].size() - 3);
    assert(sent_txt == "hello from cisco cli");

    // Switch back to TUI from CLI
    feed_str(console, "tui\r", t);
    assert(console.mode() == SerialConsole::Mode::Tui);

    // Switch back to CLI and exit to SLIP
    console.on_rx_byte('c', t += 1000);
    assert(console.mode() == SerialConsole::Mode::Cli);
    feed_str(console, "slip\r", t);
    assert(console.mode() == SerialConsole::Mode::Slip);

    std::printf("  [PASS] Cisco-like CLI (direct #, real DSL line config, show, tui/slip)\n");
}

} // namespace

int main() {
    std::printf("Running test_serial_console...\n");
    test_slip_coexistence();
    test_tui_features();
    test_cisco_cli();
    std::printf("ALL test_serial_console PASSED!\n");
    return 0;
}

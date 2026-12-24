#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "channel_model.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"
#include "virtual_hal.hpp"

using namespace spldsl;
using namespace spldsl::sim;

#define CHECK(cond)                                                                             \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::exit(1);                                                                       \
        }                                                                                       \
    } while (0)

int main() {
    ChannelModel wire(ChannelParams::bench_10cm(), 777);
    VirtualClockHal clock;
    VirtualLineHal lineA(wire), lineB(wire);
    lineA.connect_peer(&lineB);
    lineB.connect_peer(&lineA);

    VirtualBleHal bleA, bleB;

    ModemConfig cfgA;
    cfgA.role = NodeRole::Master;

    ModemConfig cfgB;
    cfgB.role = NodeRole::Slave;

    Modem nodeA(lineA, bleA, clock, cfgA);
    Modem nodeB(lineB, bleB, clock, cfgB);

    std::string received_text_at_B;
    bool ack_received_at_A = false;
    size_t voice_bytes_at_B = 0;
    int voice_bursts_at_B = 0;

    bleB.on_rx_notify = [&](const uint8_t* data, size_t len) {
        if (len >= 3 && data[0] == static_cast<uint8_t>(BleMsgType::Text)) {
            received_text_at_B.assign(reinterpret_cast<const char*>(data + 3), len - 3);
        } else if (len >= 3 && data[0] == static_cast<uint8_t>(BleMsgType::Voice)) {
            voice_bytes_at_B += (len - 3);
            ++voice_bursts_at_B;
        }
    };
    bleA.on_rx_notify = [&](const uint8_t* data, size_t len) {
        if (len >= 3 && data[0] == static_cast<uint8_t>(BleMsgType::TextAck)) {
            ack_received_at_A = true;
        }
    };

    // 1. Handshake (Offline -> Dialing -> Training -> Showtime) + 64B ARQ text + 3x8B coalesced voice!
    const std::string msg1 = "Hello Mini-ADSL DMT over 10k+22pF copper wire with 16-QAM!!12345"; // 64 bytes
    auto ble_txt = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>(msg1.data()), msg1.size());
    nodeA.on_ble_tx_write(ble_txt.data(), ble_txt.size());

    uint8_t dummy_lpc[8] = {180, 0xB0, 0x82, 0x08, 0x20, 0x82, 0x08, 0x20};
    for (uint8_t s = 0; s < 3; ++s) {
        auto ble_v = make_ble_voice_packet(0x02, s, dummy_lpc, sizeof(dummy_lpc));
        nodeA.on_ble_tx_write(ble_v.data(), ble_v.size());
    }

    for (int step = 0; step < 50; ++step) {
        clock.advance_us(30000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(nodeA.stats().max_mod_bits == 6); // 64-QAM loaded on bench channel!
    CHECK(nodeA.stats().tx_bitrate_bps > 300000);
    if (nodeA.stats().crc_errors_total != 0 || nodeB.stats().crc_errors_total != 0) {
        std::cerr << "NodeA crc=" << nodeA.stats().crc_errors_total
                  << " (f2=" << nodeA.fail_stage_count(2) << ",f3=" << nodeA.fail_stage_count(3)
                  << ",f5=" << nodeA.fail_stage_count(5) << ",f6=" << nodeA.fail_stage_count(6) << ")"
                  << " maxb=" << (int)nodeA.stats().max_mod_bits << " snr=" << nodeA.stats().snr_db
                  << " | NodeB crc=" << nodeB.stats().crc_errors_total
                  << " (f2=" << nodeB.fail_stage_count(2) << ",f3=" << nodeB.fail_stage_count(3)
                  << ",f5=" << nodeB.fail_stage_count(5) << ",f6=" << nodeB.fail_stage_count(6) << ")"
                  << " maxb=" << (int)nodeB.stats().max_mod_bits << " snr=" << nodeB.stats().snr_db << "\n";
    }
    CHECK(nodeA.stats().crc_errors_total == 0);
    CHECK(nodeB.stats().crc_errors_total == 0);
    CHECK(received_text_at_B == msg1);
    CHECK(ack_received_at_A);
    CHECK(voice_bytes_at_B == 24);
    CHECK(voice_bursts_at_B == 1);
    std::cout << "[PASS] E2E Bench 64-QAM Showtime (raw=" << nodeA.stats().tx_bitrate_bps
              << " bps, SNR=" << nodeA.stats().snr_db << " dB, 0 CRC errs)\n";

    // 2. Degrade wire to 500m fence + trigger retrain via BLE Config (action=1, role=0 preserves Slave!).
    wire.set_params(ChannelParams::fence_500m_earth());
    uint8_t cfg_retrain[3] = {static_cast<uint8_t>(BleMsgType::Config), 1, 0};
    nodeA.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    nodeB.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    CHECK(nodeA.config().role == NodeRole::Master);
    CHECK(nodeB.config().role == NodeRole::Slave);

    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg2 = "Adaptive DMT retrained on 500m fence!";
    auto ble_txt2 = make_ble_text_packet(2, reinterpret_cast<const uint8_t*>(msg2.data()), msg2.size());
    nodeA.on_ble_tx_write(ble_txt2.data(), ble_txt2.size());

    for (int step = 0; step < 65; ++step) {
        clock.advance_us(60000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(received_text_at_B == msg2);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Retrain on 500m fence (raw=" << nodeA.stats().tx_bitrate_bps
              << " bps, active_tones=" << (int)nodeA.stats().active_tones << ")\n";

    // 2b. Degrade wire to harsh high-RC / low-SNR long line (10 kHz RC, 0.25x atten, 400 mVpp hum)
    //     -> must still lock Showtime by dropping attenuated high tones & falling back to BPSK/QPSK!
    wire.set_params(ChannelParams::harsh_high_rc_long_line());
    nodeA.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    nodeB.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg2b = "Harsh high-RC long-line reach intact!";
    auto ble_txt2b = make_ble_text_packet(3, reinterpret_cast<const uint8_t*>(msg2b.data()), msg2b.size());
    nodeA.on_ble_tx_write(ble_txt2b.data(), ble_txt2b.size());
    for (int step = 0; step < 400; ++step) {
        clock.advance_us(60000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
        if (nodeA.stats().link_state == LinkState::Showtime &&
            nodeB.stats().link_state == LinkState::Showtime &&
            received_text_at_B == msg2b && ack_received_at_A) {
            break;
        }
    }
    if (nodeA.stats().link_state != LinkState::Showtime) {
        std::cerr << "Harsh debug: A state=" << (int)nodeA.stats().link_state
                  << " tx=" << nodeA.stats().tx_frames_total << " rx=" << nodeA.stats().rx_frames_total
                  << " crc=" << nodeA.stats().crc_errors_total
                  << " | B state=" << (int)nodeB.stats().link_state
                  << " tx=" << nodeB.stats().tx_frames_total << " rx=" << nodeB.stats().rx_frames_total
                  << " crc=" << nodeB.stats().crc_errors_total << "\n";
    }
    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(received_text_at_B == msg2b);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Harsh high-RC long line (raw=" << nodeA.stats().tx_bitrate_bps
              << " bps, active_tones=" << (int)nodeA.stats().active_tones
              << ", max=" << (int)nodeA.stats().max_mod_bits << "b/tone)\n";

    // 3. Simulate a 3-second wire unplug -> must return to Offline (Idle) -> replug -> Showtime!
    lineA.connect_peer(nullptr);
    lineB.connect_peer(nullptr);
    for (int step = 0; step < 20; ++step) {
        clock.advance_us(200000);
        nodeA.tick();
        nodeB.tick();
    }
    CHECK(nodeA.stats().link_state == LinkState::Idle);
    CHECK(nodeB.stats().link_state == LinkState::Idle);

    // Replug wire -> reconnect to Showtime -> send seq=1 again!
    wire.set_params(ChannelParams::bench_10cm());
    lineA.connect_peer(&lineB);
    lineB.connect_peer(&lineA);

    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg3 = "Replugged and back in Showtime!";
    auto ble_txt3 = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>(msg3.data()), msg3.size());
    nodeA.on_ble_tx_write(ble_txt3.data(), ble_txt3.size());

    for (int step = 0; step < 55; ++step) {
        clock.advance_us(40000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(received_text_at_B == msg3);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Wire unplug -> Offline -> replug -> Showtime recovery!\n";

    // 4. Pico-to-Pico wire speedtest (initiated via BLE [0x06, 1], zero BLE traffic during transfer!).
    uint32_t st_bps = 0;
    uint32_t st_bytes = 0;
    uint8_t st_state = 0;
    bleA.on_rx_notify = [&](const uint8_t* data, size_t len) {
        if (len >= 12 && data[0] == static_cast<uint8_t>(BleMsgType::SpeedTest)) {
            st_state = data[1];
            st_bytes = static_cast<uint32_t>(data[4]) | (static_cast<uint32_t>(data[5]) << 8) |
                       (static_cast<uint32_t>(data[6]) << 16) | (static_cast<uint32_t>(data[7]) << 24);
            st_bps = static_cast<uint32_t>(data[8]) | (static_cast<uint32_t>(data[9]) << 8) |
                     (static_cast<uint32_t>(data[10]) << 16) | (static_cast<uint32_t>(data[11]) << 24);
        }
    };
    uint8_t start_st[2] = {static_cast<uint8_t>(BleMsgType::SpeedTest), 1};
    nodeA.on_ble_tx_write(start_st, sizeof(start_st));
    for (int step = 0; step < 30; ++step) {
        clock.advance_us(40000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }
    uint8_t stop_st[2] = {static_cast<uint8_t>(BleMsgType::SpeedTest), 0};
    nodeA.on_ble_tx_write(stop_st, sizeof(stop_st));
    CHECK(st_state == static_cast<uint8_t>(SpeedTestState::Stopped));
    CHECK(st_bytes >= 8000);
    CHECK(st_bps >= 50000);
    std::cout << "[PASS] E2E Pico-to-Pico wire speedtest (" << st_bps << " bit/s, " << st_bytes << " B acked)\n";
    // Exercise both 12 and 24 kbps with 60 ms packets.
    size_t packet_bytes = 90;
    unsigned delivered = 0;
    bleB.on_rx_notify = [&](const uint8_t* data, size_t len) {
        if (len < 3 || data[0] != static_cast<uint8_t>(BleMsgType::Voice)) return;
        CHECK(data[1] == 1 && data[2] == delivered);
        for (size_t pos = 3; pos < len; ++delivered) {
            CHECK(data[pos++] == packet_bytes && pos + packet_bytes <= len);
            for (size_t j = 0; j < packet_bytes; ++j) CHECK(data[pos++] == delivered);
        }
    };
    for (size_t size : {90, 180}) {
        packet_bytes = size;
        delivered = 0;
        for (uint8_t seq = 0; seq < 80; ++seq) {
            std::vector<uint8_t> payload(size, seq);
            auto pkt = make_ble_voice_packet(1, seq, payload.data(), payload.size());
            nodeA.on_ble_tx_write(pkt.data(), pkt.size());
            clock.advance_us(60000);
            nodeA.tick();
            nodeB.tick();
            nodeA.tick();
        }
        CHECK(delivered == 80);
        std::cout << "[PASS] Simulated bench stream delivered 80/80 " << size << "-byte packets\n";
    }

    // Drop a Showtime reply. The virtual link has zero processing latency,
    // so the dynamic timeout should hit its 65 ms lower bound.
    lineA.connect_peer(nullptr);
    clock.advance_us(1000);
    nodeA.tick();
    const auto sent = nodeA.stats().tx_frames_total;
    clock.advance_us(64999);
    nodeA.tick();
    CHECK(nodeA.stats().tx_frames_total == sent);
    clock.advance_us(1);
    nodeA.tick();
    CHECK(nodeA.stats().tx_frames_total == sent + 1);
    return 0;
}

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
    cfgA.active_tier = PhyTier::Tier3_Manchester;

    ModemConfig cfgB;
    cfgB.role = NodeRole::Slave;
    cfgB.active_tier = PhyTier::Tier3_Manchester;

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

    // 1. Send a 48-byte fragmented text message + 3x 8-byte LPC voice frames over Tier 3 Manchester.
    const std::string msg1 = "Hello Pico from Web Bluetooth over copper wire!!"; // 48 bytes (> 24 B chunk)
    auto ble_txt = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>(msg1.data()), msg1.size());
    nodeA.on_ble_tx_write(ble_txt.data(), ble_txt.size());

    uint8_t dummy_lpc[8] = {180, 0xB0, 0x82, 0x08, 0x20, 0x82, 0x08, 0x20};
    for (uint8_t s = 0; s < 3; ++s) {
        auto ble_v = make_ble_voice_packet(0x02, s, dummy_lpc, sizeof(dummy_lpc));
        nodeA.on_ble_tx_write(ble_v.data(), ble_v.size());
    }

    for (int step = 0; step < 20; ++step) {
        clock.advance_us(60000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick(); // Pick up Slave's immediate TDD reply
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(received_text_at_B == msg1);
    CHECK(ack_received_at_A);
    CHECK(voice_bytes_at_B == 24); // All 3x 8-byte LPC frames delivered with zero drops!
    CHECK(voice_bursts_at_B == 1); // Coalesced into a single TDD burst!
    std::cout << "[PASS] E2E Dial->Train->Showtime + 48B fragmented ARQ text + 3x8B coalesced voice (Tier 3)\n";

    // 2. Switch both ends to Tier 2 (4-FSK) via BLE Config with role=0 (Auto) — must preserve Slave role!
    wire.set_params(ChannelParams::fence_500m_earth());
    uint8_t cfg_tier2[3] = {static_cast<uint8_t>(BleMsgType::Config), 2, 0};
    nodeA.on_ble_tx_write(cfg_tier2, sizeof(cfg_tier2));
    nodeB.on_ble_tx_write(cfg_tier2, sizeof(cfg_tier2));
    CHECK(nodeA.config().role == NodeRole::Master);
    CHECK(nodeB.config().role == NodeRole::Slave);

    received_text_at_B.clear();
    ack_received_at_A = false;

    const std::string msg2 = "Fence test 500m fragmented!"; // 27 bytes (> 11 B Tier 2 chunk)
    auto ble_txt2 = make_ble_text_packet(2, reinterpret_cast<const uint8_t*>(msg2.data()), msg2.size());
    nodeA.on_ble_tx_write(ble_txt2.data(), ble_txt2.size());

    for (int step = 0; step < 24; ++step) {
        clock.advance_us(110000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().active_tier == PhyTier::Tier2_Fsk4);
    CHECK(received_text_at_B == msg2);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E BLE Config preserves Slave role + Tier 2 (4-FSK) 500m fence fragmented ARQ text!\n";

    // 3. Simulate a 4-second wire disconnect -> timeout to Idle -> reconnect to Showtime -> send seq=1 again!
    clock.advance_us(4000000);
    nodeA.tick();
    nodeB.tick();
    CHECK(nodeA.stats().link_state == LinkState::Idle || nodeA.stats().link_state == LinkState::Dialing);

    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg3 = "Reconnected!";
    auto ble_txt3 = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>(msg3.data()), msg3.size());
    nodeA.on_ble_tx_write(ble_txt3.data(), ble_txt3.size());

    for (int step = 0; step < 24; ++step) {
        clock.advance_us(110000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
    }

    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(received_text_at_B == msg3);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Link timeout -> reconnect -> seq=1 ARQ text recovery!\n";

    return 0;
}

#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_manchester.hpp"
#include <cstdlib>
#include <iostream>
#include <string>
#include <random>

using namespace spldsl;
using Bytes = std::vector<uint8_t>;
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

// Exercise both directions with a repeatable pattern of lost bursts and
// varying turnaround times. Missing requests also suppress the slave reply.
static void test_lossy_link(PhyTier tier) {
    std::mt19937 rng(4711);
    MacTdd nodes[] = {MacTdd({NodeRole::Master, tier}), MacTdd({NodeRole::Slave, tier})};
    uint64_t now = 0;
    for (unsigned len = 1; len <= kMaxTextPayload; ++len) {
        Bytes messages[2];
        int delivered[2] = {}, acked[2] = {};
        for (int i = 0; i < 2; ++i) {
            messages[i].resize(len);
            for (auto& byte : messages[i]) byte = static_cast<uint8_t>(rng());
            nodes[i].enqueue_text(len, messages[i].data(), len);
        }
        auto send = [&](int from) {
            const int to = 1 - from;
            PhyTier selected;
            auto packet = nodes[from].build_tx_frame(now, selected);
            CHECK(selected == tier);
            now += 30000 + rng() % 120000;
            if (rng() % 8 == 0) return false;
            return nodes[to].on_rx_frame(packet.data(), packet.size(), tier, 20, now,
                [&](uint16_t seq, const uint8_t* data, size_t size) {
                    CHECK(seq == len && messages[from] == Bytes(data, data + size));
                    CHECK(++delivered[from] == 1);
                },
                [&](uint16_t seq) {
                    CHECK(seq == len && delivered[to] == 1);
                    CHECK(++acked[to] == 1);
                }, {});
        };
        for (int step = 0; step < 500 && (!acked[0] || !acked[1]); ++step) {
            if (send(0)) send(1);
            else now += 360000;
        }
        CHECK(acked[0] && acked[1]);
    }
}

int main() {
    test_lossy_link(PhyTier::Tier3_Manchester);
    test_lossy_link(PhyTier::Tier2_Fsk4);
    test_lossy_link(PhyTier::Tier1_Dsss);
    MacTdd master, slave({NodeRole::Slave});
    uint64_t now = 0;
    PhyTier tier = master.active_tier();
    std::string received;
    int deliveries = 0, acks = 0;
    auto receive = [&](MacTdd& node, const Bytes& packet) {
        return node.on_rx_frame(packet.data(), packet.size(), tier, 20, now,
            [&](uint16_t, const uint8_t* data, size_t length) {
                received.assign(reinterpret_cast<const char*>(data), length);
                ++deliveries;
            }, [&](uint16_t) { ++acks; }, {});
    };
    auto exchange = [&] {
        now += 100000;
        CHECK(receive(slave, master.build_tx_frame(now, tier)));
        CHECK(receive(master, slave.build_tx_frame(now, tier)));
    };
    auto train = [&] {
        for (int i = 0; i < 5; ++i) exchange();
        CHECK(master.link_state() == LinkState::Showtime);
    };
    train();
    const std::string msg = "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ!!";
    auto enqueue = [&](int seq) {
        master.enqueue_text(seq, reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    };
    enqueue(1);
    exchange();
    uint8_t voice[8] = {};
    master.enqueue_voice(2, 1, voice, sizeof voice);
    auto fragment = master.build_tx_frame(now, tier);
    CHECK(receive(slave, fragment));
    auto lost = slave.build_tx_frame(now, tier);
    auto stale = lost;
    ++stale[1];
    CHECK(!receive(master, stale));
    auto truncated = lost;
    truncated[0] |= 0x10;
    CHECK(!receive(master, truncated));
    now += 400000;
    auto retry = master.build_tx_frame(now, tier);
    CHECK(retry[9] == fragment[20]);
    CHECK(receive(slave, retry));
    CHECK(receive(master, slave.build_tx_frame(now, tier)));
    exchange();
    exchange();
    CHECK(received == msg && deliveries == 1 && acks == 1);

    enqueue(2);
    auto first = master.build_tx_frame(now, tier);
    auto gap = first;
    gap[8] |= 4;
    CHECK(receive(slave, gap));
    CHECK(!(slave.build_tx_frame(now, tier)[0] & 8));
    CHECK(receive(slave, first));
    CHECK(receive(master, slave.build_tx_frame(now, tier)));
    now += 4000000;
    master.check_timeout(now);
    CHECK(master.link_state() == LinkState::Idle);
    train();
    for (int i = 0; i < 3; ++i) exchange();
    CHECK(received == msg && deliveries == 2 && acks == 2);

    // Continuous full voice bursts must still allow text to make progress.
    enqueue(4);
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 3; ++j) master.enqueue_voice(2, j, voice, sizeof voice);
        exchange();
    }
    CHECK(deliveries == 3 && acks == 3);

    master.set_config({NodeRole::Master, PhyTier::Tier1_Dsss});
    slave.set_config({NodeRole::Slave, PhyTier::Tier1_Dsss});
    train();
    enqueue(3);
    for (int i = 0; i < 64; ++i) exchange();
    CHECK(received == msg && deliveries == 4 && acks == 4);

    // Flip a different Manchester length bit in each of the three copies.
    auto wave = PhyManchester::modulate(voice, sizeof voice);
    for (int copy = 0; copy < 3; ++copy) {
        size_t start = (32 + 16 + 8 * copy + copy) * PhyManchester::kSamplesPerBit;
        for (size_t j = 0; j < PhyManchester::kSamplesPerBit; ++j) wave[start + j] ^= 1;
    }
    std::vector<float> samples;
    for (auto bit : wave) samples.push_back(bit ? 1.f : -1.f);
    CHECK(PhyManchester::demodulate(samples.data(), samples.size()).valid);
}

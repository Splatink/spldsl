#include <atomic>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "channel_model.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"
#include "spldsl/phy_digital.hpp"
#include "virtual_hal.hpp"

static std::atomic<size_t> g_alloc_count{0};

void* operator new(std::size_t sz) {
    g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(sz ? sz : 1)) return p;
    throw std::bad_alloc();
}

void operator delete(void* p) noexcept {
    std::free(p);
}

void operator delete(void* p, std::size_t) noexcept {
    std::free(p);
}

using namespace spldsl;
using namespace spldsl::sim;

namespace {

class ZeroAllocLineHal : public ILineHal {
public:
    bool transmit_analog(const int16_t* samples_q15, size_t count) override {
        size_t n = std::min(count, sizeof(tx_buf) / sizeof(tx_buf[0]));
        std::memcpy(tx_buf, samples_q15, n * sizeof(int16_t));
        tx_len = n;
        return n > 0;
    }

    bool transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) override {
        if (!producer || total_samples == 0 || total_samples > kMaxBurstSamples) return false;
        size_t pos = 0;
        while (pos < total_samples) {
            size_t n = producer(ctx, tx_buf + pos, total_samples - pos);
            if (n == 0) break;
            pos += n;
        }
        tx_len = pos;
        return pos > 0;
    }

    void set_line_high_z() override {}
    size_t adc_polls = 0;

    size_t receive_adc(uint16_t* out_adc, size_t max_count) override {
        ++adc_polls;
        if (rx_len == 0) return 0;
        size_t n = std::min(rx_len, max_count);
        std::memcpy(out_adc, rx_buf, n * sizeof(uint16_t));
        rx_len = 0;
        return n;
    }

    int16_t tx_buf[kMaxBurstSamples] = {};
    size_t tx_len = 0;
    uint16_t rx_buf[kMaxBurstSamples] = {};
    size_t rx_len = 0;
};

class ZeroAllocBleHal : public IBleHal {
public:
    bool send_rx_notification(const uint8_t*, size_t) override {
        ++rx_notifies;
        return true;
    }
    bool send_stats_notification(const uint8_t*, size_t) override {
        ++stats_notifies;
        return true;
    }
    size_t rx_notifies = 0;
    size_t stats_notifies = 0;
};

} // namespace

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

    const uint8_t probe_noise[] = {0, 1, 2, 3, 4, 5, 6};
    CHECK(!nodeB.process_rx_digital(probe_noise, 1));
    CHECK(!nodeB.process_rx_digital(probe_noise, sizeof(probe_noise)));
    CHECK(nodeB.stats().crc_errors_total == 0);

    // A settings update mid-turn must not cause another TX before the reply.
    nodeA.tick();
    const auto first_tx = nodeA.stats().tx_frames_total;
    CHECK(first_tx == 1);
    auto live = cfgA;
    live.stats_interval_us = 100000;
    nodeA.set_config(live);
    nodeA.tick();
    CHECK(nodeA.stats().tx_frames_total == first_tx);
    nodeA.set_config(cfgA);
    uint8_t truncated_cfg[] = {static_cast<uint8_t>(BleMsgType::Config), 2,
                               static_cast<uint8_t>(NodeRole::Slave)};
    nodeA.on_ble_tx_write(truncated_cfg, sizeof(truncated_cfg));
    CHECK(nodeA.config().role == NodeRole::Master);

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
        auto ble_v = make_ble_voice_packet(static_cast<uint8_t>(VoiceCodec::Codec2_2400), s, dummy_lpc, sizeof(dummy_lpc));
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

    // 2c. Degrade wire to css_extreme() where DMT completely fails:
    //     First verify Master stays in DMT without auto-switching.
    //     Then explicitly select CSS on Master (Slave stays default DMT) and deliver ARQ text!
    wire.set_params(ChannelParams::css_extreme());
    nodeA.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    nodeB.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    for (int step = 0; step < 30; ++step) {
        clock.advance_us(120000);
        nodeA.tick();
        nodeB.tick();
    }
    CHECK(nodeA.stats().phy_mode == PhyMode::Dmt);
    CHECK(nodeA.stats().link_state != LinkState::Showtime);

    // Explicitly switch Master to CSS (action=2 full config packet with phy_mode=Css).
    ModemConfig css_cfg = nodeA.config();
    css_cfg.phy_mode = PhyMode::Css;
    nodeA.set_config(css_cfg);
    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg2c = "CSS explicit on extreme wire!!"; // 30 bytes -> multi-fragment over CSS
    auto ble_txt2c = make_ble_text_packet(4, reinterpret_cast<const uint8_t*>(msg2c.data()), msg2c.size());
    nodeA.on_ble_tx_write(ble_txt2c.data(), ble_txt2c.size());
    for (int step = 0; step < 300; ++step) {
        clock.advance_us(120000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
        if (nodeA.stats().link_state == LinkState::Showtime &&
            nodeB.stats().link_state == LinkState::Showtime &&
            received_text_at_B == msg2c && ack_received_at_A) {
            break;
        }
    }
    if (nodeA.stats().link_state != LinkState::Showtime || nodeA.stats().phy_mode != PhyMode::Css) {
        std::cerr << "CSS E2E debug: A state=" << (int)nodeA.stats().link_state
                  << " phy=" << (int)nodeA.stats().phy_mode
                  << " tx=" << nodeA.stats().tx_frames_total << " rx=" << nodeA.stats().rx_frames_total
                  << " | B state=" << (int)nodeB.stats().link_state
                  << " phy=" << (int)nodeB.stats().phy_mode
                  << " tx=" << nodeB.stats().tx_frames_total << " rx=" << nodeB.stats().rx_frames_total << "\n";
    }
    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(nodeA.stats().phy_mode == PhyMode::Css);
    CHECK(nodeB.stats().phy_mode == PhyMode::Css);
    CHECK(received_text_at_B == msg2c);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Explicit Master CSS on css_extreme (no auto-fallback; raw="
              << nodeA.stats().tx_bitrate_bps << " bps, SNR=" << nodeA.stats().snr_db << " dB)\n";

    // 2d. Switch Master to Direct PIO Digital on clean bench_10cm() (Slave untouched -> auto-detects).
    wire.set_params(ChannelParams::bench_10cm());
    ModemConfig dig_cfg = nodeA.config();
    dig_cfg.phy_mode = PhyMode::Digital;
    nodeA.set_config(dig_cfg);
    nodeB.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));
    received_text_at_B.clear();
    ack_received_at_A = false;
    const std::string msg2d = "Direct PIO Digital 3.125 Mbps ultra-fast link!";
    auto ble_txt2d = make_ble_text_packet(5, reinterpret_cast<const uint8_t*>(msg2d.data()), msg2d.size());
    nodeA.on_ble_tx_write(ble_txt2d.data(), ble_txt2d.size());
    for (int step = 0; step < 120; ++step) {
        clock.advance_us(100000);
        nodeA.tick();
        nodeB.tick();
        nodeA.tick();
        if (nodeA.stats().link_state == LinkState::Showtime &&
            nodeB.stats().link_state == LinkState::Showtime &&
            received_text_at_B == msg2d && ack_received_at_A) {
            break;
        }
    }
    CHECK(nodeA.stats().link_state == LinkState::Showtime);
    CHECK(nodeB.stats().link_state == LinkState::Showtime);
    CHECK(nodeA.stats().phy_mode == PhyMode::Digital);
    CHECK(nodeA.stats().signal_vpp_mv == 0 && nodeB.stats().signal_vpp_mv == 0);
    CHECK(nodeB.stats().phy_mode == PhyMode::Digital);
    CHECK(nodeA.stats().tx_bitrate_bps == PhyDigital::kRawBitrateBps);
    CHECK(received_text_at_B == msg2d);
    CHECK(ack_received_at_A);
    std::cout << "[PASS] E2E Explicit Master Digital PIO on bench_10cm (raw="
              << nodeA.stats().tx_bitrate_bps << " bps, 44B ARQ text)\n";

    const auto errors = nodeB.stats().crc_errors_total;
    CHECK(!nodeB.process_rx_digital(probe_noise, 1));
    CHECK(nodeB.stats().crc_errors_total == errors + 1);

    // Restore Master to default DMT for the unplug/replug test below.
    ModemConfig dmt_cfg = nodeA.config();
    dmt_cfg.phy_mode = PhyMode::Dmt;
    nodeA.set_config(dmt_cfg);
    nodeB.on_ble_tx_write(cfg_retrain, sizeof(cfg_retrain));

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

    // 5. Verify zero heap allocations across steady-state Modem TX, RX, BLE RX/stats, and tick().
    {
        ZeroAllocLineHal zlineA, zlineB;
        ZeroAllocBleHal zbleA, zbleB;
        VirtualClockHal zclk;
        ModemConfig zcfgA, zcfgB;
        zcfgA.role = NodeRole::Master;
        zcfgB.role = NodeRole::Slave;
        auto zmodA = std::make_unique<Modem>(zlineA, zbleA, zclk, zcfgA);
        auto zmodB = std::make_unique<Modem>(zlineB, zbleB, zclk, zcfgB);

        zcfgA.admin_up = false;
        zmodA->set_config(zcfgA);
        zmodA->tick();
        CHECK(zlineA.adc_polls == 0 && zlineA.tx_len == 0);
        zcfgA.admin_up = true;
        zmodA->set_config(zcfgA);

        auto transfer_q15_to_adc = [](ZeroAllocLineHal& src, ZeroAllocLineHal& dst) {
            if (src.tx_len == 0) return;
            for (size_t i = 0; i < src.tx_len; ++i) {
                int32_t adc = 2048 + (static_cast<int32_t>(src.tx_buf[i]) >> 4);
                if (adc < 0) adc = 0;
                else if (adc > 4095) adc = 4095;
                dst.rx_buf[i] = static_cast<uint16_t>(adc);
            }
            dst.rx_len = src.tx_len;
            src.tx_len = 0;
        };

        // Measure allocations across full Dial -> Training -> Showtime -> Text + Voice + Stats.
        uint8_t txt_pkt[64];
        size_t txt_len = make_ble_text_packet(42, reinterpret_cast<const uint8_t*>("zero-alloc-check"), 16,
                                              txt_pkt, sizeof(txt_pkt));
        uint8_t v_payload[90];
        std::memset(v_payload, 0x5A, sizeof(v_payload));
        uint8_t voice_pkt[128];
        size_t voice_len = make_ble_voice_packet(1, 7, v_payload, sizeof(v_payload),
                                                 voice_pkt, sizeof(voice_pkt));

        // Warm up one-time static PhyDmt tables before counting.
        (void)PhyDmt::estimate_burst_samples(64, nullptr, false);

        const size_t allocs_before = g_alloc_count.load(std::memory_order_relaxed);
        zmodA->on_ble_tx_write(txt_pkt, txt_len);
        zmodA->on_ble_tx_write(voice_pkt, voice_len);
        for (int step = 0; step < 90; ++step) {
            zclk.advance_us(30000);
            zmodA->tick();
            transfer_q15_to_adc(zlineA, zlineB);
            zmodB->tick();
            transfer_q15_to_adc(zlineB, zlineA);
            zmodA->tick();
            if (zmodA->stats().link_state == LinkState::Showtime && zbleB.rx_notifies >= 2) {
                break;
            }
        }
        const size_t allocs_after = g_alloc_count.load(std::memory_order_relaxed);
        CHECK(zmodA->stats().link_state == LinkState::Showtime);
        CHECK(zbleB.rx_notifies >= 2);
        CHECK(zbleA.stats_notifies >= 1);
        CHECK(allocs_after == allocs_before);

        // Verify zero-alloc L2 Ethernet frame delivery in Showtime.
        uint8_t eth_frame[120];
        for (size_t i = 0; i < sizeof(eth_frame); ++i) eth_frame[i] = static_cast<uint8_t>(i * 3u + 1u);
        struct EthCap { bool ok = false; size_t len = 0; uint8_t ref[120] = {}; } cap;
        std::memcpy(cap.ref, eth_frame, sizeof(eth_frame));
        zmodB->set_eth_rx_handler([](const uint8_t* f, size_t n, void* u) {
            auto* c = static_cast<EthCap*>(u);
            c->len = n;
            c->ok = (n == sizeof(c->ref) && std::memcmp(f, c->ref, sizeof(c->ref)) == 0);
        }, &cap);

        const size_t eth_allocs_before = g_alloc_count.load(std::memory_order_relaxed);
        CHECK(zmodA->enqueue_eth_tx(eth_frame, sizeof(eth_frame)));
        for (int step = 0; step < 30 && (!cap.ok || zmodA->eth_tx_busy()); ++step) {
            zclk.advance_us(70000);
            zmodA->tick();
            transfer_q15_to_adc(zlineA, zlineB);
            zmodB->tick();
            transfer_q15_to_adc(zlineB, zlineA);
            zmodA->tick();
        }
        const size_t eth_allocs_after = g_alloc_count.load(std::memory_order_relaxed);
        CHECK(cap.ok && cap.len == sizeof(eth_frame));
        CHECK(!zmodA->eth_tx_busy());
        CHECK(eth_allocs_after == eth_allocs_before);
        std::cout << "[PASS] Zero-allocation Core 1 hot path verified (0 heap allocs across full handshake + Showtime TX/RX + Ethernet)\n";
    }
    return 0;
}

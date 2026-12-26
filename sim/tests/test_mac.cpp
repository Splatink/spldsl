#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_digital.hpp"
#include "spldsl/phy_dmt.hpp"
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <random>
#include <string>

using namespace spldsl;
using Bytes = std::vector<uint8_t>;
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

static void fill_snr(float snr[kDmtNumTones], float base_db) {
    std::memset(snr, 0, sizeof(float) * kDmtNumTones);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        snr[k] = base_db - 0.3f * static_cast<float>(k - kDmtFirstTone);
    }
}

// Exercise both directions with a repeatable pattern of lost bursts and varying turnaround times.
static void test_lossy_link() {
    std::mt19937 rng(4711);
    MacTdd nodes[] = {MacTdd({NodeRole::Master}), MacTdd({NodeRole::Slave})};
    uint64_t now = 0;
    float snr[kDmtNumTones];
    fill_snr(snr, 24.0f);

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
            bool use_bl = false;
            auto packet = nodes[from].build_tx_frame(now, use_bl);
            now += 20000 + rng() % 80000;
            if (rng() % 8 == 0) return false;
            return nodes[to].on_rx_frame(packet.data(), packet.size(), snr, now,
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
            else now += 260000;
        }
        CHECK(acked[0] && acked[1]);
    }
}

int main() {
    test_lossy_link();

    MacTdd master({NodeRole::Master}), slave({NodeRole::Slave});
    uint64_t now = 0;
    float snr_a[kDmtNumTones], snr_b[kDmtNumTones];
    fill_snr(snr_a, 24.0f); // High SNR -> mostly 16-QAM
    fill_snr(snr_b, 14.0f); // Mid SNR -> mostly QPSK/BPSK

    std::string received;
    int deliveries = 0, acks = 0;
    auto receive = [&](MacTdd& node, const Bytes& packet, const float snr[kDmtNumTones]) {
        return node.on_rx_frame(packet.data(), packet.size(), snr, now,
            [&](uint16_t, const uint8_t* data, size_t length) {
                received.assign(reinterpret_cast<const char*>(data), length);
                ++deliveries;
            }, [&](uint16_t) { ++acks; }, {});
    };
    auto exchange = [&] {
        now += 40000;
        bool bl_m = false, bl_s = false;
        CHECK(receive(slave, master.build_tx_frame(now, bl_m), snr_b));
        CHECK(receive(master, slave.build_tx_frame(now, bl_s), snr_a));
    };
    auto train = [&] {
        // 1 Dial + kTrainingSteps (32 sounding + 1 bitload + 4 bit-loaded verify) = 38 exchanges to Showtime.
        for (int i = 0; i < 1 + MacTdd::kTrainingSteps; ++i) exchange();
        CHECK(master.link_state() == LinkState::Showtime);
        // Verify asymmetric bit-loading synchronization: Master TX == Slave RX, Slave TX == Master RX!
        CHECK(std::memcmp(master.tx_bits_per_tone(), slave.rx_bits_per_tone(), kDmtNumTones) == 0);
        CHECK(std::memcmp(slave.tx_bits_per_tone(), master.rx_bits_per_tone(), kDmtNumTones) == 0);
    };
    train();

    const std::string msg = "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ!!";
    auto enqueue = [&](int seq) {
        master.enqueue_text(seq, reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    };
    enqueue(1);
    exchange(); // Full 64B message fits in a single DMT frame!
    exchange(); // ACK returns on next turn
    CHECK(received == msg && deliveries == 1 && acks == 1);

    // Verify stale session & malformed frames are rejected.
    bool bl = false;
    auto lost = slave.build_tx_frame(now, bl);
    auto stale = lost;
    ++stale[1];
    CHECK(!receive(master, stale, snr_a));
    auto truncated = lost;
    truncated[0] |= 0x10;
    CHECK(!receive(master, truncated, snr_a));

    // Disconnect timeout -> Offline (Idle), then retrain -> Showtime!
    now += 3000000;
    master.check_timeout(now);
    slave.check_timeout(now);
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(slave.link_state() == LinkState::Idle);
    train();

    master.start_speedtest(now);
    exchange();
    master.retrain();
    auto interrupted = master.speedtest_status(now);
    CHECK(interrupted.state == SpeedTestState::LinkLost && interrupted.elapsed_ms == 40);
    slave.retrain();
    train();

    // Continuous full voice bursts must still allow text to make progress.
    uint8_t voice[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    enqueue(4);
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) master.enqueue_voice(2, j, voice, sizeof voice);
        exchange();
    }
    CHECK(received == msg && deliveries == 2 && acks == 2);

    // Only the Slave's receive path improves. Its hint must trigger a robust
    // exchange even when the Master has no local changes to request.
    const auto old_rate = dmt_raw_bitrate(master.tx_bits_per_tone());
    std::fill_n(snr_b, kDmtNumTones, 40.0f);
    bool hinted = false;
    for (int i = 0; i < 50 && !hinted; ++i) {
        now += 40000;
        CHECK(receive(slave, master.build_tx_frame(now, bl), snr_b));
        auto reply = slave.build_tx_frame(now, bl);
        hinted = !(reply[0] & 8) && PhyDmt::is_data_tone(reply[4]) && reply[5] == 6;
        CHECK(receive(master, reply, snr_a));
    }
    CHECK(hinted);
    auto request = master.build_tx_frame(now, bl);
    CHECK(!bl && request[0] == static_cast<uint8_t>(MacFrameType::BitSwap));
    auto invalid = request;
    std::fill(invalid.begin() + 8, invalid.end(), 0);
    CHECK(!receive(slave, invalid, snr_b));
    CHECK(receive(slave, request, snr_b));
    auto lost_ack = slave.build_tx_frame(now, bl);
    CHECK(!bl && lost_ack[0] == static_cast<uint8_t>(MacFrameType::BitSwapAck));
    CHECK(dmt_raw_bitrate(master.tx_bits_per_tone()) == old_rate);
    auto wrong_ack = lost_ack;
    ++wrong_ack[6];
    CHECK(!receive(master, wrong_ack, snr_a));
    now += 70000;
    auto retry = master.build_tx_frame(now, bl);
    CHECK(!bl && retry[6] == request[6]);
    CHECK(receive(slave, retry, snr_b));
    auto ack = slave.build_tx_frame(now, bl);
    CHECK(std::equal(ack.begin() + 6, ack.end(), lost_ack.begin() + 6));
    CHECK(receive(master, ack, snr_a));
    CHECK(dmt_raw_bitrate(master.tx_bits_per_tone()) > old_rate);
    CHECK(!std::memcmp(master.tx_bits_per_tone(), slave.rx_bits_per_tone(), kDmtNumTones));

    master.start_speedtest(now);
    auto bulk = master.build_tx_frame(now, bl);
    CHECK(bl && bulk.size() == 1024);
    CHECK(receive(slave, bulk, snr_b));
    CHECK(receive(master, slave.build_tx_frame(now, bl), snr_a));
    CHECK(master.speedtest_status(now).bytes_acked == 1014);
    CHECK(master.speedtest_status(now).phase == 0);
    // Advance smoothly across Phase 1 (TX) into Phase 2 (RX, >= 6 s) without tripping 2.5 s link timeout.
    for (int step = 0; step < 5; ++step) {
        now += 1000000;
        auto mf = master.build_tx_frame(now, bl);
        CHECK(receive(slave, mf, snr_b));
        CHECK(receive(master, slave.build_tx_frame(now, bl), snr_a));
    }
    now += 1100000;
    auto rx_req = master.build_tx_frame(now, bl);
    CHECK(bl && (rx_req[0] & 0x80u) && rx_req.size() == 10);
    CHECK(receive(slave, rx_req, snr_b));
    auto rx_bulk = slave.build_tx_frame(now, bl);
    CHECK(bl && (rx_bulk[0] & 0x80u) && rx_bulk.size() > 100);
    CHECK(receive(master, rx_bulk, snr_a));
    auto st_p2 = master.speedtest_status(now);
    CHECK(st_p2.phase == 1 && st_p2.rx_bytes == rx_bulk.size() - 10 && st_p2.rx_bps > 0);
    for (int step = 0; step < 6; ++step) {
        now += 1000000;
        auto mf = master.build_tx_frame(now, bl);
        CHECK(receive(slave, mf, snr_b));
        CHECK(receive(master, slave.build_tx_frame(now, bl), snr_a));
    }
    auto st_done = master.speedtest_status(now);
    CHECK(st_done.state == SpeedTestState::Complete && st_done.bps > 0 && st_done.rx_bps > 0);
    // A completely undecodable forward path produces no CRC event at the Master.
    for (int i = 0; i < 3; ++i) {
        slave.on_rx_failure(now);
        master.on_reply_timeout();
    }
    exchange();
    CHECK(dmt_raw_bitrate(master.tx_bits_per_tone()) < 513000);
    CHECK(!std::memcmp(master.tx_bits_per_tone(), slave.rx_bits_per_tone(), kDmtNumTones));
    CHECK(master.link_state() == LinkState::Showtime && slave.link_state() == LinkState::Showtime);
    std::fill_n(snr_b, kDmtNumTones, 0.0f);
    for (int i = 0; i < 55; ++i) exchange();
    CHECK(dmt_raw_bitrate(master.tx_bits_per_tone()) == 8 * kSampleRateHz / kDmtSymLen);
    enqueue(7);
    for (int i = 0; i < 6; ++i) {
        now += 70000;
        master.enqueue_voice(2, i, voice, sizeof voice);
        auto mixed = master.build_tx_frame(now, bl);
        CHECK(PhyDmt::estimate_burst_samples(mixed.size(), master.tx_bits_per_tone(), bl)
              <= kMaxBurstSamples - 400);
        CHECK(receive(slave, mixed, snr_b));
        CHECK(receive(master, slave.build_tx_frame(now, bl), snr_a));
    }
    CHECK(deliveries == 3 && acks == 3 && received == msg);

    // Verify automatic +3 dB margin backoff when bit-loaded verification fails!
    {
        MacTdd m2({NodeRole::Master}), s2({NodeRole::Slave});
        uint64_t t = 0;
        float high_snr[kDmtNumTones];
        fill_snr(high_snr, 31.0f); // Mixed profile with some 64-QAM tones near the backoff threshold
        auto ex2 = [&] {
            t += 40000;
            bool bl_m = false, bl_s = false;
            auto mf = m2.build_tx_frame(t, bl_m);
            CHECK(s2.on_rx_frame(mf.data(), mf.size(), high_snr, t, {}, {}, {}));
            auto sf = s2.build_tx_frame(t, bl_s);
            CHECK(m2.on_rx_frame(sf.data(), sf.size(), high_snr, t, {}, {}, {}));
        };
        // Complete Dial + 32 sounding + 1 bitload exchange -> now at first verify step (33).
        for (int i = 0; i < 1 + MacTdd::kSoundingSteps + 1; ++i) ex2();
        CHECK(m2.link_state() == LinkState::Training);
        CHECK(m2.train_step() == MacTdd::kBitloadStep + 1);
        uint32_t initial_bps = dmt_raw_bitrate(m2.rx_bits_per_tone());

        // Drop 2 consecutive bit-loaded verify bursts -> 3rd build_tx_frame must back off to kBitloadStep in BPSK!
        for (int attempt = 0; attempt < 2; ++attempt) {
            t += 180000;
            bool bl_m = false;
            auto mf = m2.build_tx_frame(t, bl_m);
            CHECK(bl_m); // Still bit-loaded verification attempt
            CHECK(mf[6] == MacTdd::kBitloadStep + 1);
        }
        t += 180000;
        bool bl_m = false, bl_s = false;
        auto backoff_frame = m2.build_tx_frame(t, bl_m);
        CHECK(!bl_m); // Backed off to robust BPSK kBitloadStep!
        CHECK(backoff_frame[6] == MacTdd::kBitloadStep);
        CHECK(backoff_frame[7] == 3); // +3 dB margin backoff requested!
        CHECK(s2.on_rx_frame(backoff_frame.data(), backoff_frame.size(), high_snr, t, {}, {}, {}));
        auto backoff_ack = s2.build_tx_frame(t, bl_s);
        CHECK(!bl_s);
        CHECK(backoff_ack[7] == 3);
        CHECK(m2.on_rx_frame(backoff_ack.data(), backoff_ack.size(), high_snr, t, {}, {}, {}));
        CHECK(dmt_raw_bitrate(m2.rx_bits_per_tone()) < initial_bps); // Lower, safer bit-loading!
        CHECK(std::memcmp(m2.tx_bits_per_tone(), s2.rx_bits_per_tone(), kDmtNumTones) == 0);
        CHECK(std::memcmp(s2.tx_bits_per_tone(), m2.rx_bits_per_tone(), kDmtNumTones) == 0);

        // Now pass all 4 verify exchanges -> Showtime!
        for (int i = 0; i < MacTdd::kVerifySteps; ++i) ex2();
        CHECK(m2.link_state() == LinkState::Showtime);

        // Two 20 ms 48 kbps Opus frames (120 B each) coalesce into one Showtime burst (<= 256 B MAC frame).
        uint8_t opus48_a[120], opus48_b[120];
        std::fill_n(opus48_a, sizeof(opus48_a), uint8_t{0xA1});
        std::fill_n(opus48_b, sizeof(opus48_b), uint8_t{0xB2});
        m2.enqueue_voice(0x01, 1, opus48_a, sizeof(opus48_a));
        m2.enqueue_voice(0x01, 2, opus48_b, sizeof(opus48_b));
        t += 40000;
        bool bl_v = false;
        auto vf = m2.build_tx_frame(t, bl_v);
        CHECK(bl_v && vf.size() <= 256);
        size_t rx_voice_len = 0;
        CHECK(s2.on_rx_frame(vf.data(), vf.size(), high_snr, t, {}, {},
                             [&](uint8_t mode, uint8_t, const uint8_t* p, size_t len) {
                                 CHECK(mode == 0x01);
                                 rx_voice_len = len;
                                 CHECK(len == 242 && p[0] == 120 && p[1] == 0xA1 && p[121] == 120 && p[122] == 0xB2);
                             }));
        CHECK(rx_voice_len == 242);
    }

    // Verify Master-authoritative line profile (max_mod_bits, tone_mask, snr_margin_db) propagates to Slave!
    {
        ModemConfig mcfg;
        mcfg.role = NodeRole::Master;
        mcfg.max_mod_bits = 1; // BPSK cap on Master only
        mcfg.snr_margin_db = 4;
        mcfg.tone_mask = kDefaultToneMask & ~(1u << 28) & ~(1u << 29); // Mask T28 and T29
        ModemConfig scfg;
        scfg.role = NodeRole::Slave;
        scfg.max_mod_bits = 6; // Slave defaults to 64-QAM and all tones
        MacTdd m3(mcfg), s3(scfg);
        uint64_t t = 0;
        float clean_snr[kDmtNumTones];
        fill_snr(clean_snr, 35.0f);
        for (int i = 0; i < 1 + MacTdd::kTrainingSteps + 1; ++i) {
            t += 40000;
            bool bl_m = false, bl_s = false;
            auto mf = m3.build_tx_frame(t, bl_m);
            CHECK(s3.on_rx_frame(mf.data(), mf.size(), clean_snr, t, {}, {}, {}));
            auto sf = s3.build_tx_frame(t, bl_s);
            CHECK(m3.on_rx_frame(sf.data(), sf.size(), clean_snr, t, {}, {}, {}));
        }
        CHECK(m3.link_state() == LinkState::Showtime && s3.link_state() == LinkState::Showtime);
        // Both TX and RX directions must obey Master's BPSK cap and tone mask!
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
            CHECK(m3.rx_bits_per_tone()[k] <= 1);
            CHECK(m3.tx_bits_per_tone()[k] <= 1);
            CHECK(s3.rx_bits_per_tone()[k] <= 1);
            CHECK(s3.tx_bits_per_tone()[k] <= 1);
        }
        CHECK(m3.rx_bits_per_tone()[28] == 0 && m3.rx_bits_per_tone()[29] == 0);
        CHECK(m3.tx_bits_per_tone()[28] == 0 && m3.tx_bits_per_tone()[29] == 0);
        CHECK(std::memcmp(m3.tx_bits_per_tone(), s3.rx_bits_per_tone(), kDmtNumTones) == 0);
        CHECK(std::memcmp(s3.tx_bits_per_tone(), m3.rx_bits_per_tone(), kDmtNumTones) == 0);
    }

    // Verify Master does NOT auto-switch PHY on unanswered Dial probes (stays DMT).
    // Verify explicit Master CSS selection + Slave detection -> Showtime + ARQ text + compact Codec2-450.
    {
        ModemConfig mcfg, scfg;
        mcfg.role = NodeRole::Master;
        mcfg.phy_mode = PhyMode::Dmt;
        scfg.role = NodeRole::Slave;
        MacTdd m4(mcfg), s4(scfg);
        uint64_t t = 0;
        bool bl_m = false, bl_s = false;

        for (int i = 0; i < 12; ++i) {
            t += 200000;
            (void)m4.build_tx_frame(t, bl_m);
            CHECK(m4.phy_mode() == PhyMode::Dmt);
        }

        // Explicitly switch Master to CSS.
        mcfg.phy_mode = PhyMode::Css;
        m4.set_config(mcfg);
        t += 200000;
        auto css_dial = m4.build_tx_frame(t, bl_m);
        CHECK(m4.phy_mode() == PhyMode::Css && !bl_m);

        // Slave detects CSS Dial, replies with CSS DialAck, then 2 CSS Train exchanges -> Showtime!
        s4.set_phy_mode(PhyMode::Css);
        CHECK(s4.on_rx_frame(css_dial.data(), css_dial.size(), nullptr, t, {}, {}, {}));
        auto css_dack = s4.build_tx_frame(t, bl_s);
        CHECK(s4.phy_mode() == PhyMode::Css && !bl_s);
        CHECK(m4.on_rx_frame(css_dack.data(), css_dack.size(), nullptr, t, {}, {}, {}));
        for (int i = 0; i < MacTdd::kCssTrainingSteps; ++i) {
            t += 60000;
            auto mf = m4.build_tx_frame(t, bl_m);
            CHECK(!bl_m && s4.on_rx_frame(mf.data(), mf.size(), nullptr, t, {}, {}, {}));
            auto sf = s4.build_tx_frame(t, bl_s);
            CHECK(!bl_s && m4.on_rx_frame(sf.data(), sf.size(), nullptr, t, {}, {}, {}));
        }
        CHECK(m4.link_state() == LinkState::Showtime && m4.phy_mode() == PhyMode::Css);
        // First Data frame brings Slave to Showtime and respects CSS max payload (<= 19 bytes).
        t += 60000;
        const std::string cmsg = "CSS fragmented ARQ text payload test!!";
        m4.enqueue_text(5, reinterpret_cast<const uint8_t*>(cmsg.data()), cmsg.size());
        auto df = m4.build_tx_frame(t, bl_m);
        CHECK(!bl_m && df.size() <= 19);
        CHECK(s4.on_rx_frame(df.data(), df.size(), nullptr, t, {}, {}, {}));
        CHECK(s4.link_state() == LinkState::Showtime && s4.phy_mode() == PhyMode::Css);

        // Compact 2-byte Codec2-450 framing in CSS mode: 7B MAC + 2B voice hdr + 5B payload = 14B <= PhyCss::kMaxPayloadBytes.
        const uint8_t c2_450[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
        m4.enqueue_voice(static_cast<uint8_t>(VoiceCodec::Codec2_450), 7, c2_450, sizeof(c2_450));
        t += 60000;
        auto cvf = m4.build_tx_frame(t, bl_m);
        CHECK(!bl_m && cvf.size() == 14);
        CHECK(m4.active_voice_codec() == VoiceCodec::Codec2_450);
        size_t rx_c2_len = 0;
        CHECK(s4.on_rx_frame(cvf.data(), cvf.size(), nullptr, t, {}, {},
                             [&](uint8_t mode, uint8_t seq, const uint8_t* p, size_t len) {
                                 CHECK(mode == static_cast<uint8_t>(VoiceCodec::Codec2_450));
                                 CHECK(seq == 7);
                                 rx_c2_len = len;
                                 CHECK(std::memcmp(p, c2_450, 5) == 0);
                             }));
        CHECK(rx_c2_len == 5);
        CHECK(m4.voice_tx_frames_total() == 1);
        CHECK(s4.voice_rx_frames_total() == 1);
    }

    // Verify explicit Master Digital PIO selection + Slave detection -> Showtime + full 1024B budget + Opus48!
    {
        ModemConfig mcfg, scfg;
        mcfg.role = NodeRole::Master;
        mcfg.phy_mode = PhyMode::Digital;
        scfg.role = NodeRole::Slave;
        MacTdd m4d(mcfg), s4d(scfg);
        uint64_t t = 0;
        bool bl_m = false, bl_s = false;

        // Master stays locked to Digital even if set_phy_mode is called with something else.
        m4d.set_phy_mode(PhyMode::Css);
        CHECK(m4d.phy_mode() == PhyMode::Digital);

        t += 100000;
        auto dig_dial = m4d.build_tx_frame(t, bl_m);
        CHECK(m4d.phy_mode() == PhyMode::Digital && !bl_m);
        s4d.set_phy_mode(PhyMode::Digital);
        CHECK(s4d.on_rx_frame(dig_dial.data(), dig_dial.size(), nullptr, t, {}, {}, {}));
        auto dig_dack = s4d.build_tx_frame(t, bl_s);
        CHECK(m4d.on_rx_frame(dig_dack.data(), dig_dack.size(), nullptr, t, {}, {}, {}));
        for (int i = 0; i < MacTdd::kDigitalTrainingSteps; ++i) {
            t += 20000;
            auto mf = m4d.build_tx_frame(t, bl_m);
            CHECK(!bl_m && s4d.on_rx_frame(mf.data(), mf.size(), nullptr, t, {}, {}, {}));
            auto sf = s4d.build_tx_frame(t, bl_s);
            CHECK(!bl_s && m4d.on_rx_frame(sf.data(), sf.size(), nullptr, t, {}, {}, {}));
        }
        CHECK(m4d.link_state() == LinkState::Showtime && m4d.phy_mode() == PhyMode::Digital);
        CHECK(m4d.active_voice_codec() == VoiceCodec::Opus48);
        m4d.start_speedtest(t);
        auto stf = m4d.build_tx_frame(t, bl_m);
        CHECK(!bl_m && stf.size() == PhyDigital::kMaxPayloadBytes);
        CHECK(s4d.on_rx_frame(stf.data(), stf.size(), nullptr, t, {}, {}, {}));
        CHECK(s4d.link_state() == LinkState::Showtime && s4d.phy_mode() == PhyMode::Digital);
        CHECK(s4d.active_voice_codec() == VoiceCodec::Opus48);
    }

    // Verify Master-authoritative manual voice codec override propagates without retraining.
    {
        ModemConfig mcfg, scfg;
        mcfg.role = NodeRole::Master;
        scfg.role = NodeRole::Slave;
        MacTdd m5(mcfg), s5(scfg);
        uint64_t t = 0;
        float clean_snr[kDmtNumTones];
        fill_snr(clean_snr, 35.0f);
        for (int i = 0; i < 1 + MacTdd::kTrainingSteps + 1; ++i) {
            t += 40000;
            bool bl_m = false, bl_s = false;
            auto mf = m5.build_tx_frame(t, bl_m);
            CHECK(s5.on_rx_frame(mf.data(), mf.size(), clean_snr, t, {}, {}, {}));
            auto sf = s5.build_tx_frame(t, bl_s);
            CHECK(m5.on_rx_frame(sf.data(), sf.size(), clean_snr, t, {}, {}, {}));
        }
        CHECK(m5.link_state() == LinkState::Showtime && s5.link_state() == LinkState::Showtime);
        CHECK(m5.active_voice_codec() == VoiceCodec::Opus48); // High-SNR DMT selects Opus 48k

        // Override to Codec2-2400 mid-call without dropping Showtime.
        mcfg.voice_codec_policy = VoiceCodecPolicy::Codec2_2400;
        m5.set_config(mcfg);
        CHECK(m5.link_state() == LinkState::Showtime);
        CHECK(m5.active_voice_codec() == VoiceCodec::Codec2_2400);
        t += 40000;
        bool bl_m = false, bl_s = false;
        auto bs = m5.build_tx_frame(t, bl_m);
        CHECK(!bl_m && (bs[0] & 0x07u) == static_cast<uint8_t>(MacFrameType::BitSwap));
        CHECK(s5.on_rx_frame(bs.data(), bs.size(), clean_snr, t, {}, {}, {}));
        CHECK(s5.active_voice_codec() == VoiceCodec::Codec2_2400);
        auto bsa = s5.build_tx_frame(t, bl_s);
        CHECK(m5.on_rx_frame(bsa.data(), bsa.size(), clean_snr, t, {}, {}, {}));
        CHECK(m5.link_state() == LinkState::Showtime);

        // Verify full 1514B L2 Ethernet II frame fragmentation, stop-and-wait ARQ & reassembly.
        uint8_t eth_tx[kMaxEthFrameBytes];
        for (size_t i = 0; i < sizeof(eth_tx); ++i) eth_tx[i] = static_cast<uint8_t>((i * 29u + 7u) & 0xFFu);
        CHECK(m5.enqueue_eth(eth_tx, sizeof(eth_tx)));
        CHECK(m5.eth_tx_busy());
        bool eth_rx_ok = false;
        size_t eth_rx_len = 0;
        for (int i = 0; i < 16 && m5.eth_tx_busy(); ++i) {
            t += 70000;
            auto mf = m5.build_tx_frame(t, bl_m);
            CHECK(s5.on_rx_frame(mf.data(), mf.size(), clean_snr, t, {}, {}, {},
                                 [&](const uint8_t* p, size_t n) {
                                     eth_rx_len = n;
                                     eth_rx_ok = (n == sizeof(eth_tx) &&
                                                  std::memcmp(p, eth_tx, sizeof(eth_tx)) == 0);
                                 }));
            auto sf = s5.build_tx_frame(t, bl_s);
            CHECK(m5.on_rx_frame(sf.data(), sf.size(), clean_snr, t, {}, {}, {}));
        }
        CHECK(eth_rx_ok && eth_rx_len == sizeof(eth_tx));
        CHECK(!m5.eth_tx_busy());
        CHECK(m5.eth_tx_frames_total() == 1 && m5.eth_tx_bytes_total() == sizeof(eth_tx));
        CHECK(s5.eth_rx_frames_total() == 1 && s5.eth_rx_bytes_total() == sizeof(eth_tx));

        // Verify Ethernet lossy retransmit & duplicate suppression on a small 64B frame.
        uint8_t arp_tx[64];
        for (size_t i = 0; i < sizeof(arp_tx); ++i) arp_tx[i] = static_cast<uint8_t>(0xA0u ^ i);
        CHECK(s5.enqueue_eth(arp_tx, sizeof(arp_tx)));
        int m_eth_deliveries = 0;
        t += 70000;
        auto sf1 = s5.build_tx_frame(t, bl_s);
        CHECK(m5.on_rx_frame(sf1.data(), sf1.size(), clean_snr, t, {}, {}, {},
                             [&](const uint8_t* p, size_t n) {
                                 CHECK(n == sizeof(arp_tx) && std::memcmp(p, arp_tx, sizeof(arp_tx)) == 0);
                                 ++m_eth_deliveries;
                             }));
        CHECK(m_eth_deliveries == 1);
        // Drop the Master's ACK so Slave retransmits the same fragment.
        auto lost_ack = m5.build_tx_frame(t, bl_m);
        (void)lost_ack;
        t += 70000;
        auto sf2 = s5.build_tx_frame(t, bl_s);
        CHECK(m5.on_rx_frame(sf2.data(), sf2.size(), clean_snr, t, {}, {}, {},
                             [&](const uint8_t*, size_t) { ++m_eth_deliveries; }));
        CHECK(m_eth_deliveries == 1); // Duplicate suppressed!
        auto mf_ack = m5.build_tx_frame(t, bl_m);
        CHECK(s5.on_rx_frame(mf_ack.data(), mf_ack.size(), clean_snr, t, {}, {}, {}));
        CHECK(!s5.eth_tx_busy());
        CHECK(s5.eth_tx_frames_total() == 1);
    }

    std::cout << "All MAC TDD-DMT unit tests passed!\n";
    return 0;
}

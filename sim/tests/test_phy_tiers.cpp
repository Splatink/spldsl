#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "channel_model.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/fec.hpp"
#include "spldsl/phy_dsss.hpp"
#include "spldsl/phy_fsk.hpp"
#include "spldsl/phy_manchester.hpp"

using namespace spldsl;
using namespace spldsl::sim;

#define CHECK(cond)                                                                             \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::exit(1);                                                                       \
        }                                                                                       \
    } while (0)

static void test_fec_burst_recovery() {
    const std::string msg = "Hello rusty barbed wire fence 12345!";
    auto coded = fec_encode_bits(reinterpret_cast<const uint8_t*>(msg.data()), msg.size());

    // Inject a 6-bit consecutive burst error (simulating an electric fence / static spike).
    for (size_t i = 40; i < 46 && i < coded.size(); ++i) {
        coded[i] ^= 1u;
    }

    uint32_t corrected = 0;
    auto decoded = fec_decode_bits(coded.data(), coded.size(), msg.size(), &corrected);
    CHECK(decoded.size() == msg.size());
    CHECK(std::memcmp(decoded.data(), msg.data(), msg.size()) == 0);
    CHECK(corrected >= 6);
    std::cout << "[PASS] FEC Viterbi + Interleaver recovered 6-bit burst (corrected=" << corrected << ")\n";
}

static void test_tier3_manchester() {
    ChannelModel ch(ChannelParams::copper_200m(), 101);
    const std::string payload = "Tier3 Manchester 200m +50ppm ok!"; // 32 bytes <= kMaxFrameBytes (34)
    auto tx = PhyManchester::modulate(reinterpret_cast<const uint8_t*>(payload.data()), payload.size());
    auto adc = ch.transmit_through_wire(tx.data(), tx.size());

    DcBlocker dc;
    float dc_mv = 0.0f;
    std::vector<float> rx(adc.size());
    dc.process_block(adc.data(), rx.data(), adc.size(), dc_mv);

    auto res = PhyManchester::demodulate(rx.data(), rx.size());
    CHECK(res.valid);
    CHECK(res.payload.size() == payload.size());
    CHECK(std::memcmp(res.payload.data(), payload.data(), payload.size()) == 0);
    std::cout << "[PASS] Tier 3 Manchester 200m copper (SNR=" << res.snr_db
              << " dB, DC=" << dc_mv << " mV, FEC=" << res.fec_corrected << ")\n";
}

static void test_tier2_fsk4_fence() {
    ChannelModel ch(ChannelParams::fence_500m_earth(), 202);
    const std::string payload = "Tier2 4-FSK 500m fence+earth ok!"; // 32 bytes <= kMaxFrameBytes (34)
    auto tx = PhyFsk4::modulate(reinterpret_cast<const uint8_t*>(payload.data()), payload.size());
    auto adc = ch.transmit_through_wire(tx.data(), tx.size());

    DcBlocker dc;
    float dc_mv = 0.0f;
    std::vector<float> rx(adc.size());
    dc.process_block(adc.data(), rx.data(), adc.size(), dc_mv);

    auto res = PhyFsk4::demodulate(rx.data(), rx.size());
    CHECK(res.valid);
    CHECK(res.payload.size() == payload.size());
    CHECK(std::memcmp(res.payload.data(), payload.data(), payload.size()) == 0);
    std::cout << "[PASS] Tier 2 4-FSK 500m fence+earth (SNR=" << res.snr_db
              << " dB, DC=" << dc_mv << " mV, FEC=" << res.fec_corrected << ")\n";
}

static void test_tier1_dsss_survival() {
    ChannelModel ch(ChannelParams::survival_extreme(), 303);
    const std::string payload = "SOS FENCE!";
    auto tx = PhyDsss::modulate(reinterpret_cast<const uint8_t*>(payload.data()), payload.size());
    auto adc = ch.transmit_through_wire(tx.data(), tx.size());

    // Test both even (offset 0) and odd (offset 1) sample alignments!
    for (size_t shift = 0; shift <= 1; ++shift) {
        DcBlocker dc;
        float dc_mv = 0.0f;
        std::vector<float> rx(adc.size() - shift);
        dc.process_block(adc.data() + shift, rx.data(), rx.size(), dc_mv);

        auto res = PhyDsss::demodulate(rx.data(), rx.size());
        CHECK(res.valid);
        CHECK(res.payload.size() == payload.size());
        CHECK(std::memcmp(res.payload.data(), payload.data(), payload.size()) == 0);
        if (shift == 0) {
            std::cout << "[PASS] Tier 1 DSSS survival extreme noise (SNR=" << res.snr_db
                      << " dB, DC=" << dc_mv << " mV, FEC=" << res.fec_corrected << ")\n";
        }
    }
}

static void test_ble_stats_roundtrip() {
    StatsSnapshot s;
    s.link_state = LinkState::Showtime;
    s.active_tier = PhyTier::Tier2_Fsk4;
    s.tx_bitrate_bps = 4000;
    s.rx_bitrate_bps = 4000;
    s.snr_db = 7.25f;
    s.signal_vpp_mv = 610.5f;
    s.dc_offset_mv = 1150.0f;
    s.rc_rise_time_us = 125.0f;
    s.rtt_ms = 52;
    s.scope[10] = -42;
    s.eye_or_diag[20] = 99;
    s.spectrum[5] = 201;

    auto bytes = serialize_stats(s);
    StatsSnapshot out;
    CHECK(deserialize_stats(bytes.data(), bytes.size(), out));
    CHECK(out.link_state == s.link_state);
    CHECK(out.active_tier == s.active_tier);
    CHECK(out.rtt_ms == s.rtt_ms);
    CHECK(out.scope[10] == -42);
    CHECK(out.eye_or_diag[20] == 99);
    CHECK(out.spectrum[5] == 201);
    std::cout << "[PASS] BLE StatsSnapshot binary roundtrip (" << bytes.size() << " bytes)\n";
}

template <typename Phy>
static void test_triggered_capture(size_t payload_size, size_t window) {
    std::vector<uint8_t> payload(payload_size);
    for (size_t i = 0; i < payload.size(); ++i) payload[i] = uint8_t(37 * i + 19);
    auto wave = Phy::modulate(payload.data(), payload.size());
    CHECK(wave.size() <= window);
    for (float drift : {-60.f, 0.f, 60.f}) {
        auto params = ChannelParams::bench_10cm();
        params.clock_drift_ppm = drift;
        ChannelModel wire(params, 1234);
        auto adc = wire.transmit_through_wire(wave.data(), wave.size());
        // ChannelModel includes 24 samples of idle before the first edge.
        // Vary the number of preamble samples lost to trigger latency.
        for (size_t skip = 24; skip <= 36; ++skip) {
            std::vector<uint16_t> capture(adc.begin() + skip, adc.end());
            capture.resize(window, 2048);
            std::vector<float> samples(window);
            float dc_mv;
            DcBlocker dc;
            dc.process_block(capture.data(), samples.data(), window, dc_mv);
            auto result = Phy::demodulate(samples.data(), window, 160);
            CHECK(result.valid && result.payload == payload);
        }
    }
}

int main() {
    test_triggered_capture<PhyManchester>(34, 2880);
    test_triggered_capture<PhyFsk4>(21, 3720);
    test_triggered_capture<PhyDsss>(11, 4608);
    test_fec_burst_recovery();
    test_tier3_manchester();
    test_tier2_fsk4_fence();
    test_tier1_dsss_survival();
    test_ble_stats_roundtrip();
    std::cout << "All PHY & DSP unit tests passed!\n";
    return 0;
}

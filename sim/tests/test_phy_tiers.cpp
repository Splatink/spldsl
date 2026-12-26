#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "channel_model.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/fec.hpp"
#include "spldsl/phy_css.hpp"
#include "spldsl/phy_digital.hpp"
#include "spldsl/phy_dmt.hpp"

using namespace spldsl;
using namespace spldsl::sim;

#define CHECK(cond)                                                                             \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::exit(1);                                                                       \
        }                                                                                       \
    } while (0)

static void test_fft64_q15_roundtrip() {
    ComplexQ15 orig[kDmtN] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        orig[k] = {static_cast<int16_t>((k % 2 ? 1 : -1) * 16000),
                   static_cast<int16_t>((k % 3 ? -1 : 1) * 12000)};
        orig[kDmtN - k] = {orig[k].re, static_cast<int16_t>(-orig[k].im)};
    }
    ComplexQ15 buf[kDmtN];
    std::memcpy(buf, orig, sizeof(buf));
    PhyDmt::fft64_q15(buf, true);
    // Real-valued time-domain check (conjugate symmetry).
    for (size_t n = 0; n < kDmtN; ++n) {
        CHECK(std::abs(buf[n].im) <= 4);
        buf[n].im = 0;
        buf[n].re = static_cast<int16_t>(buf[n].re * 2);
    }
    PhyDmt::fft64_q15(buf, false);
    // Forward FFT scales by 1/64, inverse by 1/64, *2 -> expected 1/32 of orig.
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        CHECK(std::abs(buf[k].re - (orig[k].re / 32)) <= 12);
        CHECK(std::abs(buf[k].im - (orig[k].im / 32)) <= 12);
    }
    std::cout << "[PASS] Q15 64-point FFT/IFFT roundtrip\n";
}

static void test_fec_burst_recovery() {
    const std::string msg = "Hello SPLDSL DMT copper wire 12345678!";
    auto coded = fec_encode_bits(reinterpret_cast<const uint8_t*>(msg.data()), msg.size());

    // Inject a 6-bit consecutive burst error.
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

static void test_adaptive_fec_rates() {
    const std::string msg = "Adaptive K=5 Viterbi FEC: R1/2, R2/3, R3/4, R5/6 verified on 512B!";
    for (FecRate r : {FecRate::R1_2, FecRate::R2_3, FecRate::R3_4, FecRate::R5_6}) {
        auto coded = fec_encode_bits(reinterpret_cast<const uint8_t*>(msg.data()), msg.size(), r);
        CHECK(coded.size() == fec_coded_bit_count(msg.size(), r));
        std::vector<int8_t> llrs(coded.size());
        for (size_t i = 0; i < coded.size(); ++i) llrs[i] = coded[i] ? 100 : -100;
        // Inject bit error(s) (2 for R1/2..R3/4, 1 for R5/6 which has d_free=3).
        llrs[10] = -llrs[10];
        if (r != FecRate::R5_6) llrs[15] = -llrs[15];
        uint32_t corr = 0;
        auto dec = fec_decode_soft(llrs.data(), llrs.size(), msg.size(), &corr, r);
        if (dec.size() != msg.size() || std::memcmp(dec.data(), msg.data(), msg.size()) != 0) {
            std::cerr << "FEC failed for rate=" << static_cast<int>(r) << " corr=" << corr << "\n";
        }
        CHECK(dec.size() == msg.size());
        CHECK(std::memcmp(dec.data(), msg.data(), msg.size()) == 0);
    }
    std::cout << "[PASS] Adaptive FEC soft Viterbi (R1/2, R2/3, R3/4, R5/6)\n";
}

static void test_bit_loading_thresholds() {
    float snr[kDmtNumTones] = {};
    uint8_t bits[kDmtNumTones];
    // Keep other tones active so the eight-bit fallback does not intervene.
    std::fill_n(snr, kDmtNumTones, 20.0f);
    uint8_t previous = 0;
    for (uint8_t b : {1, 2, 4, 6}) {
        snr[2] = PhyDmt::kSnrThresholdDb[b] - 0.01f;
        PhyDmt::compute_bit_loading(snr, bits);
        CHECK(bits[2] == previous);
        snr[2] = PhyDmt::kSnrThresholdDb[b];
        PhyDmt::compute_bit_loading(snr, bits);
        CHECK(bits[2] == b && !bits[kDmtPilotToneA] && !bits[kDmtPilotToneB]);
        previous = b;
    }
}

static void test_bit_loading_pack_roundtrip() {
    uint8_t bits[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (!PhyDmt::is_data_tone(k)) continue;
        static constexpr uint8_t kModes[5] = {0, 1, 2, 4, 6};
        bits[k] = kModes[k % 5];
    }
    uint8_t packed[PhyDmt::kPackedBitloadBytes] = {};
    uint8_t unpacked[kDmtNumTones] = {};
    PhyDmt::pack_bit_loading(bits, packed);
    PhyDmt::unpack_bit_loading(packed, unpacked);
    CHECK(std::memcmp(bits, unpacked, kDmtNumTones) == 0);
    std::cout << "[PASS] Per-tone bit-loading pack/unpack roundtrip (0/1/2/4/6)\n";
}

static void test_dmt_channel(const char* name, const ChannelParams& params, uint32_t seed,
                             const std::string& payload, uint8_t min_expected_max_b) {
    ChannelModel ch(params, seed);
    uint8_t robust[kDmtNumTones];
    PhyDmt::make_robust_profile(robust);

    // 1. Sound channel using 4 robust BPSK training bursts (mirrors MacTdd::kSoundingSteps).
    const std::string probe = "SOUNDING";
    float avg_snr[kDmtNumTones] = {};
    size_t valid_probes = 0;
    DcBlocker dc;
    float dc_mv = 0.0f;
    for (int s = 0; s < 4; ++s) {
        auto probe_tx = PhyDmt::modulate(reinterpret_cast<const uint8_t*>(probe.data()), probe.size(),
                                         robust, false);
        auto probe_adc = ch.transmit_through_wire(probe_tx.data(), probe_tx.size());
        std::vector<float> probe_rx(probe_adc.size());
        dc.reset();
        dc.process_block(probe_adc.data(), probe_rx.data(), probe_adc.size(), dc_mv);
        auto sound_res = PhyDmt::demodulate(probe_rx.data(), probe_rx.size(), robust);
        if (sound_res.valid) {
            for (size_t k = 0; k < kDmtNumTones; ++k) avg_snr[k] += sound_res.snr_per_tone_db[k];
            ++valid_probes;
        }
    }
    CHECK(valid_probes >= 2);
    for (size_t k = 0; k < kDmtNumTones; ++k) avg_snr[k] /= static_cast<float>(valid_probes);

    // 2. Compute adaptive per-tone bit-loading from sounded per-tone SNR.
    uint8_t loaded_bits[kDmtNumTones] = {};
    PhyDmt::compute_bit_loading(avg_snr, loaded_bits);
    uint32_t raw_bps = dmt_raw_bitrate(loaded_bits);
    uint8_t max_b = 0;
    for (size_t k = 0; k < kDmtNumTones; ++k) {
        if (loaded_bits[k] > max_b) max_b = loaded_bits[k];
    }
    CHECK(max_b >= min_expected_max_b);

    // 3. Modulate & demodulate payload using negotiated bit-loading!
    auto tx = PhyDmt::modulate(reinterpret_cast<const uint8_t*>(payload.data()), payload.size(),
                               loaded_bits, true);
    CHECK(tx.size() <= kMaxBurstSamples);
    auto adc = ch.transmit_through_wire(tx.data(), tx.size());
    std::vector<float> rx(adc.size());
    dc.reset();
    dc.process_block(adc.data(), rx.data(), adc.size(), dc_mv);

    auto res = PhyDmt::demodulate(rx.data(), rx.size(), loaded_bits);
    CHECK(res.valid);
    CHECK(res.used_bitload);
    CHECK(res.payload.size() == payload.size());
    CHECK(std::memcmp(res.payload.data(), payload.data(), payload.size()) == 0);
    std::cout << "[PASS] DMT " << name << " (SNR=" << res.snr_db << " dB, raw=" << raw_bps
              << " bps, max=" << (int)max_b << "b/tone, FEC=" << res.fec_corrected << ")\n";
}

static void test_triggered_capture_and_drift() {
    uint8_t bits_64qam[kDmtNumTones] = {};
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (PhyDmt::is_data_tone(k)) bits_64qam[k] = 6;
    }

    std::vector<uint8_t> payload(kMaxFrameBytes);
    for (size_t i = 0; i < payload.size(); ++i) payload[i] = static_cast<uint8_t>(37 * i + 19);

    auto wave = PhyDmt::modulate(payload.data(), payload.size(), bits_64qam, true);
    CHECK(wave.size() <= kMaxBurstSamples);

    for (float drift : {-60.0f, 0.0f, 60.0f}) {
        auto params = ChannelParams::bench_10cm();
        params.clock_drift_ppm = drift;
        ChannelModel wire(params, 1234);
        auto adc = wire.transmit_through_wire(wave.data(), wave.size());
        // Simulate edge/energy trigger losing 0..8 samples of the 12-sample leading CP.
        for (size_t skip = 24; skip <= 30; skip += 2) {
            std::vector<uint16_t> capture(adc.begin() + skip, adc.end());
            capture.resize(kMaxBurstSamples, 2048);
            std::vector<float> samples(capture.size());
            float dc_mv = 0.0f;
            DcBlocker dc;
            dc.process_block(capture.data(), samples.data(), capture.size(), dc_mv);
            auto result = PhyDmt::demodulate(samples.data(), samples.size(), bits_64qam, 160);
            CHECK(result.valid && result.payload == payload);
        }
    }
    std::cout << "[PASS] Triggered capture + ±60 ppm drift with 1024B 64-QAM burst\n";
}

static void test_path_loss() {
    uint8_t bits[kDmtNumTones];
    PhyDmt::make_robust_profile(bits);
    const uint8_t payload[] = {42, 17};
    auto wave = PhyDmt::modulate(payload, sizeof(payload), bits, false);
    for (float gain : {1.0f, 0.5f, 0.25f}) {
        std::vector<float> samples;
        for (auto v : wave) samples.push_back(gain * v / 32768.0f);
        auto result = PhyDmt::demodulate(samples.data(), samples.size(), bits);
        CHECK(result.valid);
        CHECK(std::abs(result.attenuation_db + 20 * std::log10(gain)) < 0.15f);
        CHECK(result.preamble_noise_mv < 1.0f);
    }
}

static void test_ble_stats_roundtrip() {
    StatsSnapshot s;
    s.link_state = LinkState::Showtime;
    s.active_tones = 26;
    s.max_mod_bits = 4;
    s.tx_bitrate_bps = 81250;
    s.rx_bitrate_bps = 81250;
    s.snr_db = 24.5f;
    s.rtt_ms = 28;
    s.scope[10] = -42;
    s.snr_per_tone[5] = 98;
    s.bits_per_tone[5] = 4;
    s.spectrum[5] = 201;

    s.attenuation_db = 6.25f;
    s.preamble_noise_mv = 12.5f;
    s.tx_duration_us = 22334;
    s.demod_us = 7123;
    s.phy_mode = PhyMode::Css;
    s.active_voice_codec = VoiceCodec::Codec2_450;
    s.voice_codec_policy = VoiceCodecPolicy::Opus24;
    auto bytes = serialize_stats(s);
    CHECK(bytes.size() == 233);
    StatsSnapshot out;
    CHECK(deserialize_stats(bytes.data(), bytes.size(), out));
    CHECK(out.attenuation_db == s.attenuation_db && out.preamble_noise_mv == s.preamble_noise_mv);
    CHECK(out.tx_duration_us == s.tx_duration_us && out.demod_us == s.demod_us);
    CHECK(out.phy_mode == PhyMode::Css);
    CHECK(out.active_voice_codec == VoiceCodec::Codec2_450);
    CHECK(out.voice_codec_policy == VoiceCodecPolicy::Opus24);
    CHECK(deserialize_stats(bytes.data(), 231, out) && out.active_voice_codec == VoiceCodec::None && out.voice_codec_policy == VoiceCodecPolicy::Auto);
    CHECK(deserialize_stats(bytes.data(), 230, out) && out.phy_mode == PhyMode::Dmt);
    CHECK(deserialize_stats(bytes.data(), 214, out) && out.demod_us == 0 && out.phy_mode == PhyMode::Dmt);
    s.phy_mode = PhyMode::Digital;
    auto dig_bytes = serialize_stats(s);
    CHECK(deserialize_stats(dig_bytes.data(), dig_bytes.size(), out) && out.phy_mode == PhyMode::Digital);
    CHECK(out.link_state == s.link_state);
    CHECK(out.active_tones == 26);
    CHECK(out.max_mod_bits == 4);
    CHECK(out.tx_bitrate_bps == 81250);
    CHECK(out.rtt_ms == s.rtt_ms);
    CHECK(out.scope[10] == -42);
    CHECK(out.snr_per_tone[5] == 98);
    CHECK(out.bits_per_tone[5] == 4);
    CHECK(out.spectrum[5] == 201);
    std::cout << "[PASS] BLE StatsSnapshot v2 binary roundtrip (" << bytes.size() << " bytes)\n";
}

static void test_css_phy_and_cross_rejection() {
    const std::string msg = "CSS-SF4 wire!!"; // 14 bytes (fits in kMaxPayloadBytes=14)
    auto css_wave = PhyCss::modulate(reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    CHECK(!css_wave.empty() && css_wave.size() <= kMaxBurstSamples - 400);
    CHECK(css_wave.size() == PhyCss::estimate_burst_samples(msg.size()));

    // 1. Clean bench + ±60 ppm clock drift roundtrip.
    for (float drift : {-60.0f, 0.0f, 60.0f}) {
        auto p = ChannelParams::bench_10cm();
        p.clock_drift_ppm = drift;
        ChannelModel ch(p, 901);
        auto adc = ch.transmit_through_wire(css_wave.data(), css_wave.size());
        std::vector<float> rx(adc.size());
        DcBlocker dc;
        float dc_mv = 0.0f;
        dc.process_block(adc.data(), rx.data(), adc.size(), dc_mv);
        auto res = PhyCss::demodulate(rx.data(), rx.size());
        if (!res.valid) {
            std::cerr << "CSS bench drift=" << drift << " fail_stage=" << (int)res.fail_stage
                      << " snr=" << res.snr_db << "\n";
        }
        CHECK(res.valid);
        CHECK(res.payload.size() == msg.size());
        CHECK(std::memcmp(res.payload.data(), msg.data(), msg.size()) == 0);
    }

    // 2. Extreme channel where DMT fails -> CSS decodes cleanly!
    {
        uint8_t robust[kDmtNumTones];
        PhyDmt::make_robust_profile(robust);
        auto dmt_wave = PhyDmt::modulate(reinterpret_cast<const uint8_t*>(msg.data()), msg.size(), robust, false);

        ChannelModel ch_dmt(ChannelParams::css_extreme(), 902);
        auto dmt_adc = ch_dmt.transmit_through_wire(dmt_wave.data(), dmt_wave.size());
        std::vector<float> dmt_rx(dmt_adc.size());
        DcBlocker dc;
        float dc_mv = 0.0f;
        dc.process_block(dmt_adc.data(), dmt_rx.data(), dmt_adc.size(), dc_mv);
        auto dmt_res = PhyDmt::demodulate(dmt_rx.data(), dmt_rx.size(), robust);
        CHECK(!dmt_res.valid); // Confirms DMT fails on css_extreme()!

        ChannelModel ch_css(ChannelParams::css_extreme(), 902);
        auto css_adc = ch_css.transmit_through_wire(css_wave.data(), css_wave.size());
        std::vector<float> css_rx(css_adc.size());
        dc.reset();
        dc.process_block(css_adc.data(), css_rx.data(), css_adc.size(), dc_mv);
        auto css_res = PhyCss::demodulate(css_rx.data(), css_rx.size());
        if (!css_res.valid) {
            std::cerr << "CSS extreme failed at stage=" << (int)css_res.fail_stage
                      << " snr=" << css_res.snr_db << "\n";
        }
        CHECK(css_res.valid);
        CHECK(css_res.payload.size() == msg.size());
        CHECK(std::memcmp(css_res.payload.data(), msg.data(), msg.size()) == 0);
        std::cout << "[PASS] CSS css_extreme (SNR=" << css_res.snr_db
                  << " dB, raw=" << PhyCss::kRawBitrateBps
                  << " bps, FEC=" << css_res.fec_corrected << ", DMT rejected as expected)\n";
    }

    // 3. Cross-rejection: DMT rejects CSS waveform, CSS rejects DMT waveform.
    {
        uint8_t robust[kDmtNumTones];
        PhyDmt::make_robust_profile(robust);
        auto dmt_wave = PhyDmt::modulate(reinterpret_cast<const uint8_t*>(msg.data()), msg.size(), robust, false);

        std::vector<float> css_f(css_wave.size()), dmt_f(dmt_wave.size());
        for (size_t i = 0; i < css_wave.size(); ++i) css_f[i] = static_cast<float>(css_wave[i]) / 32768.0f;
        for (size_t i = 0; i < dmt_wave.size(); ++i) dmt_f[i] = static_cast<float>(dmt_wave[i]) / 32768.0f;

        CHECK(!PhyDmt::demodulate(css_f.data(), css_f.size(), robust).valid);
        CHECK(!PhyCss::demodulate(dmt_f.data(), dmt_f.size()).valid);
        std::cout << "[PASS] DMT <-> CSS waveform cross-rejection verified\n";
    }
}

static void test_digital_phy() {
    const std::string msg = "Direct PIO Digital 3.125 Mbps framed test!";
    std::vector<uint8_t> wire(PhyDigital::kMaxWireBytes);
    size_t wn = PhyDigital::encode_frame(
        reinterpret_cast<const uint8_t*>(msg.data()), msg.size(), wire.data(), wire.size());
    CHECK(wn == PhyDigital::kHeaderBytes + msg.size() + PhyDigital::kCrcBytes);

    std::vector<uint8_t> outer(PhyDigital::kMaxWireBytes);
    const size_t outer_len = PhyDigital::encode_frame(wire.data(), wn, outer.data(), outer.size());
    CHECK(outer_len > wn);
    CHECK(!PhyDigital::capture_complete(outer.data(), outer_len - 1));
    CHECK(PhyDigital::capture_complete(outer.data(), outer_len));

    std::vector<uint8_t> decoded(PhyDigital::kMaxPayloadBytes);
    auto ok = PhyDigital::decode_frame(wire.data(), wn, decoded.data(), decoded.size());
    CHECK(ok.valid && ok.payload_len == msg.size());
    CHECK(std::memcmp(ok.payload, msg.data(), msg.size()) == 0);

    // Leading garbage + false sync bytes before real frame still decodes cleanly.
    std::vector<uint8_t> noisy = {0xFF, 0xA5, 0x5A, 0x00, 0x00, 0x11};
    noisy.insert(noisy.end(), wire.begin(), wire.begin() + wn);
    auto ok2 = PhyDigital::decode_frame(noisy.data(), noisy.size(), decoded.data(), decoded.size());
    CHECK(ok2.valid && ok2.payload_len == msg.size());

    // Error stages: short, no_sync, truncated, bad CRC.
    CHECK(PhyDigital::decode_frame(wire.data(), 2, decoded.data(), decoded.size()).fail_stage == 1);
    uint8_t junk[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    CHECK(PhyDigital::decode_frame(junk, sizeof(junk), decoded.data(), decoded.size()).fail_stage == 2);
    CHECK(PhyDigital::decode_frame(wire.data(), wn - 1, decoded.data(), decoded.size()).fail_stage == 5);
    wire[wn - 1] ^= 0xFF;
    CHECK(PhyDigital::decode_frame(wire.data(), wn, decoded.data(), decoded.size()).fail_stage == 6);
    wire[wn - 1] ^= 0xFF;

    // ChannelModel clean bench pass.
    ChannelModel clean_ch(ChannelParams::bench_10cm(), 777);
    auto rx_clean = clean_ch.transmit_digital_through_wire(wire.data(), wn);
    auto clean_res = PhyDigital::decode_frame(rx_clean.data(), rx_clean.size(), decoded.data(), decoded.size());
    CHECK(clean_res.valid && clean_res.payload_len == msg.size());
    CHECK(std::memcmp(clean_res.payload, msg.data(), msg.size()) == 0);

    // ChannelModel extreme low-RC / high-attenuation link fails digital decoding as expected.
    ChannelModel harsh_ch(ChannelParams::css_extreme(), 778);
    auto rx_harsh = harsh_ch.transmit_digital_through_wire(wire.data(), wn);
    auto harsh_res = PhyDigital::decode_frame(rx_harsh.data(), rx_harsh.size(), decoded.data(), decoded.size());
    CHECK(!harsh_res.valid);

    std::cout << "[PASS] Direct PIO Digital PHY framing, error stages & channel model\n";
}

int main() {
    test_fft64_q15_roundtrip();
    test_fec_burst_recovery();
    test_adaptive_fec_rates();
    CHECK(PhyDmt::select_fec_rate(true, 52, 191) == FecRate::R1_2);
    CHECK(PhyDmt::select_fec_rate(true, 52, 256) == FecRate::R1_2);
    CHECK(PhyDmt::select_fec_rate(true, 52, 257) == FecRate::R2_3);
    CHECK(PhyDmt::select_fec_rate(true, 94, 900) == FecRate::R2_3);
    CHECK(PhyDmt::select_fec_rate(true, 104, 1024) == FecRate::R3_4);
    test_bit_loading_thresholds();
    test_bit_loading_pack_roundtrip();
    test_dmt_channel("bench_10cm", ChannelParams::bench_10cm(), 101,
                     "SPLDSL 64-QAM bench at 10k+22pF RC filter verified!! 1234567890", 6);
    test_dmt_channel("copper_200m", ChannelParams::copper_200m(), 202,
                     "Adaptive bit-loading over 200m frequency-selective copper wire!", 1);
    test_dmt_channel("fence_500m_earth", ChannelParams::fence_500m_earth(), 303,
                     "500m fence + earth + echo!", 1);
    test_dmt_channel("survival_extreme", ChannelParams::survival_extreme(), 404,
                     "SOS low-SNR!", 1);
    test_dmt_channel("harsh_high_rc_long_line", ChannelParams::harsh_high_rc_long_line(), 505,
                     "High-RC long-line reach verified!", 1);
    test_triggered_capture_and_drift();
    test_path_loss();
    test_css_phy_and_cross_rejection();
    test_digital_phy();
    test_ble_stats_roundtrip();
    std::cout << "All DMT PHY & DSP unit tests passed!\n";
    return 0;
}

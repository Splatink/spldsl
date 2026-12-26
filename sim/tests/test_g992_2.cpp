#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "spldsl/g992_2_modem.hpp"
#include "spldsl/g992_2_phy.hpp"
#include "spldsl/g994_1.hpp"

using namespace spldsl;
using namespace spldsl::g992;

namespace {

void test_fft_roundtrip() {
    // 1. 256-point real IFFT -> FFT round-trip (Downstream 128 tones)
    ComplexF tx256[kDsNumTones] = {};
    for (size_t k = kDsFirstTone; k <= kDsLastTone; ++k) {
        tx256[k] = {std::cos(0.3f * k), std::sin(0.7f * k)};
    }
    int16_t td256[kDsFftN] = {};
    real_ifft_256(tx256, td256, 30000.0f);
    ComplexF rx256[kDsNumTones] = {};
    real_fft_256(td256, rx256);

    float max_err = 0.0f;
    for (size_t k = kDsFirstTone; k <= kDsLastTone; ++k) {
        // Real FFT scales by N / 2 relative to IFFT * scale? Let's check exact gain:
        // real_ifft_impl divides by M = N/2; real_fft_impl does not divide -> roundtrip gain = scale * 2?
        // Actually IFFT(X) = (1/N)*sum X[k] e^{+j2pi kn/N} (since complex_fft divides by M=N/2 and pack has 0.5).
        // FFT(x) = sum x[n] e^{-j2pi kn/N} = N * (1/N) * scale * X[k] = scale * X[k].
        float er = rx256[k].re / 30000.0f - tx256[k].re;
        float ei = rx256[k].im / 30000.0f - tx256[k].im;
        float e = std::sqrt(er * er + ei * ei);
        if (e > max_err) max_err = e;
    }
    assert(max_err < 0.02f);

    // 2. 64-point real IFFT -> FFT round-trip (Upstream 32 tones)
    ComplexF tx64[kUsNumTones] = {};
    for (size_t k = kUsFirstTone; k <= kUsLastTone; ++k) {
        tx64[k] = {std::cos(0.5f * k), std::sin(0.9f * k)};
    }
    int16_t td64[kUsFftN] = {};
    real_ifft_64(tx64, td64, 15000.0f);
    ComplexF rx64[kUsNumTones] = {};
    real_fft_64(td64, rx64);

    float max_err64 = 0.0f;
    for (size_t k = kUsFirstTone; k <= kUsLastTone; ++k) {
        float er = rx64[k].re / 15000.0f - tx64[k].re;
        float ei = rx64[k].im / 15000.0f - tx64[k].im;
        float e = std::sqrt(er * er + ei * ei);
        if (e > max_err64) max_err64 = e;
    }
    assert(max_err64 < 0.02f);
    std::printf("  [PASS] 256-pt & 64-pt Real FFT/IFFT round-trip (err256=%.4f, err64=%.4f)\n", max_err, max_err64);
}

void test_qam_constellations() {
    for (uint8_t nb = 2; nb <= 8; ++nb) {
        uint16_t total = static_cast<uint16_t>(1u << nb);
        float energy_sum = 0.0f;
        for (uint16_t v = 0; v < total; ++v) {
            ComplexF pt = qam_encode(nb, v);
            energy_sum += pt.re * pt.re + pt.im * pt.im;
            float err_sq = 0.0f;
            uint16_t dec = qam_decode(nb, pt, &err_sq);
            assert(dec == v);
            assert(err_sq < 1e-5f);
        }
        float avg_e = energy_sum / static_cast<float>(total);
        assert(std::fabs(avg_e - 1.0f) < 1e-3f);
    }
    std::printf("  [PASS] ITU-T G.992.2 QAM constellations (2..8 bits/tone, unit energy)\n");
}

void test_reed_solomon() {
    for (size_t r : {size_t{2}, size_t{4}, size_t{8}, size_t{16}}) {
        const size_t k = 40;
        const size_t n = k + r;
        uint8_t data[k];
        for (size_t i = 0; i < k; ++i) data[i] = static_cast<uint8_t>((i * 37 + 13) & 0xFFu);

        uint8_t cw[k + 16] = {};
        assert(ReedSolomon::encode(data, k, r, cw));

        // Clean decode
        uint8_t rx[k + 16];
        std::memcpy(rx, cw, n);
        assert(ReedSolomon::decode(rx, n, r) == 0);
        assert(std::memcmp(rx, data, k) == 0);

        // Corrupt up to t = r/2 arbitrary bytes
        size_t t = r / 2;
        for (size_t e = 0; e < t; ++e) {
            rx[(e * 7 + 3) % n] ^= static_cast<uint8_t>(0x5Au + e * 17);
        }
        int corr = ReedSolomon::decode(rx, n, r);
        assert(corr == static_cast<int>(t));
        assert(std::memcmp(rx, data, k) == 0);

        // Corrupt t + 1 bytes -> uncorrectable (-1)
        std::memcpy(rx, cw, n);
        for (size_t e = 0; e <= t; ++e) {
            rx[(e * 5 + 1) % n] ^= 0xFFu;
        }
        assert(ReedSolomon::decode(rx, n, r) < 0);
    }
    std::printf("  [PASS] ITU-T G.992.2 Reed-Solomon GF(256)/0x11D (R=2,4,8,16)\n");
}

void test_atm_tc_and_scrambler() {
    // Verify standard idle cell HEC = 0x52.
    uint8_t idle[kAtmCellBytes] = {};
    atm_make_idle_cell(idle);
    assert(idle[4] == 0x52);
    assert(atm_is_idle_cell(idle));

    // Verify scrambler + delineator lock over 10 idle cells + 2 user cells.
    AtmScrambler43 tx_s;
    AtmCellDelineator rx_d;
    tx_s.reset();
    rx_d.reset();

    uint8_t out_cell[kAtmCellBytes] = {};
    int got_user = 0;
    for (int i = 0; i < 12; ++i) {
        uint8_t cell[kAtmCellBytes] = {};
        if (i < 10) {
            atm_make_idle_cell(cell);
        } else {
            uint8_t pay[kAtmPayloadBytes] = {};
            std::snprintf(reinterpret_cast<char*>(pay), sizeof(pay), "HELLO-ATM-%d", i);
            atm_make_cell(kUserVpi, kUserVci, 0, false, pay, cell);
        }
        tx_s.scramble(cell + kAtmHeaderBytes, kAtmPayloadBytes);
        for (size_t b = 0; b < kAtmCellBytes; ++b) {
            if (rx_d.push_byte(cell[b], out_cell)) {
                if (!atm_is_idle_cell(out_cell)) {
                    uint8_t vpi = 0, pti = 0;
                    uint16_t vci = 0;
                    atm_parse_header(out_cell, vpi, vci, pti);
                    assert(vpi == kUserVpi && vci == kUserVci);
                    assert(std::strncmp(reinterpret_cast<const char*>(out_cell + kAtmHeaderBytes), "HELLO-ATM-", 10) == 0);
                    ++got_user;
                }
            }
        }
    }
    assert(rx_d.state() == AtmCellDelineator::State::Sync);
    assert(rx_d.hec_errors() == 0);
    assert(got_user == 2);
    std::printf("  [PASS] ITU-T I.432.1 ATM TC (HEC=0x52, x^43+1 scrambler, delineation SYNC)\n");
}

void test_g994_hdlc_and_messages() {
    uint8_t msg[32] = {};
    size_t mlen = g994::build_message(g994::MsgType::MS, true, true, msg, sizeof(msg));
    assert(mlen >= 16);
    auto p = g994::parse_message(msg, mlen);
    assert(p.valid && p.type == g994::MsgType::MS && p.supports_g992_2_a && p.supports_rs16);

    uint8_t bits[512] = {};
    size_t nbits = g994::hdlc_encode_bits(msg, mlen, bits, sizeof(bits), 4, 4);
    assert(nbits > mlen * 8);

    g994::HdlcDecoder dec;
    dec.reset();
    uint8_t rx[64] = {};
    size_t rx_len = 0;
    bool got = false;
    for (size_t i = 0; i < nbits; ++i) {
        if (dec.push_bit(bits[i], rx, sizeof(rx), rx_len)) {
            got = true;
            break;
        }
    }
    assert(got);
    assert(rx_len == mlen);
    assert(std::memcmp(rx, msg, mlen) == 0);
    assert(dec.crc_errors() == 0);
    std::printf("  [PASS] ITU-T G.994.1 HDLC framing, CRC-16, and G.992.2 Annex A message coding\n");
}

struct RxCapture {
    std::vector<std::string> texts;
    uint32_t text_acks = 0;
    uint32_t pings = 0;
};

void on_host_rx(const uint8_t* data, size_t len, void* user) {
    auto* cap = static_cast<RxCapture*>(user);
    if (!data || len < 1) return;
    auto type = static_cast<BleMsgType>(data[0]);
    if (type == BleMsgType::Text && len > 3) {
        cap->texts.emplace_back(reinterpret_cast<const char*>(data + 3), len - 3);
    } else if (type == BleMsgType::TextAck) {
        ++cap->text_acks;
    } else if (type == BleMsgType::Ping) {
        ++cap->pings;
    }
}

// End-to-end FDD simulation: ATU-C (RP2350) <-> ATU-R (either full-rate Cisco 877 model OR RP2040 276 kHz Zone-2).
void run_e2e_fdd_test(bool rp2040_subnyquist, bool add_echo_and_noise, const char* label) {
    RxCapture cap_c{}, cap_r{};
    G992Modem atu_c, atu_r;

    G992Config cfg_c{};
    cfg_c.is_atu_c = true;
    cfg_c.rx_subnyquist_276k = false;
    cfg_c.target_snr_margin_db = 6;
    cfg_c.max_bits_per_tone = 6;
    cfg_c.rs_parity_bytes = 4;
    cfg_c.echo_cancel_enabled = add_echo_and_noise;

    G992Config cfg_r{};
    cfg_r.is_atu_c = false;
    cfg_r.rx_subnyquist_276k = rp2040_subnyquist;
    cfg_r.target_snr_margin_db = 6;
    cfg_r.max_bits_per_tone = 6;
    cfg_r.rs_parity_bytes = 4;
    cfg_r.echo_cancel_enabled = add_echo_and_noise;

    atu_c.init(cfg_c, on_host_rx, &cap_c);
    atu_r.init(cfg_r, on_host_rx, &cap_r);

    std::mt19937 rng(42);
    std::normal_distribution<float> awgn(0.0f, add_echo_and_noise ? 25.0f : 0.0f);

    // Phase 1: ITU-T G.994.1 (G.hs) Handshake (4000 baud, 250 us per step).
    int16_t tx_c_g994[276] = {};
    int16_t tx_r_g994[69] = {};
    int16_t rx_c_g994[69] = {};
    int16_t rx_r_g994[276] = {};

    int g994_bauds = 0;
    while ((atu_c.in_g994_phase() || atu_r.in_g994_phase()) && g994_bauds < 6000) {
        // Channel: ATU-C TX (1.104 MHz, 276 samples) -> ATU-R RX (either 1.104 MHz or 480 kHz resampled)
        size_t rx_r_n = rp2040_subnyquist ? 120u : 276u;
        for (size_t i = 0; i < rx_r_n; ++i) {
            size_t src_i = rp2040_subnyquist ? ((i * 276) / 120) : i;
            float remote = 0.25f * static_cast<float>(tx_c_g994[src_i]);
            float n = awgn(rng);
            int32_t v = static_cast<int32_t>(std::lround(remote + n));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_r_g994[i] = static_cast<int16_t>(v);
        }
        // Channel: ATU-R TX (276 kHz, 69 samples) -> ATU-C RX (276 kHz, 69 samples)
        for (size_t i = 0; i < 69; ++i) {
            float remote = 0.25f * static_cast<float>(tx_r_g994[i]);
            float n = awgn(rng);
            int32_t v = static_cast<int32_t>(std::lround(remote + n));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_c_g994[i] = static_cast<int16_t>(v);
        }

        if (atu_c.in_g994_phase()) {
            atu_c.step_g994_baud(rx_c_g994, 69, tx_c_g994, 276);
        } else {
            std::memset(tx_c_g994, 0, sizeof(tx_c_g994));
        }
        if (atu_r.in_g994_phase()) {
            atu_r.step_g994_baud(rx_r_g994, rx_r_n, tx_r_g994, 69);
        } else {
            std::memset(tx_r_g994, 0, sizeof(tx_r_g994));
        }
        ++g994_bauds;
    }
    assert(!atu_c.in_g994_phase() && !atu_r.in_g994_phase());

    // Phase 2..5: ITU-T G.992.2 DMT Initialization & Showtime (4058.8235 sym/s).
    int16_t tx_c[kDsSymLen] = {};
    int16_t tx_r[kUsSymLen] = {};
    int16_t rx_c[kUsSymLen] = {};
    int16_t rx_r[kDsSymLen] = {};

    bool sent_user_data = false;
    int dmt_syms = 0;
    int showtime_syms = 0;
    while (dmt_syms < 3000 && showtime_syms < 220) {
        // Simultaneous FDD copper wire model:
        // At X+ node: V_rx = 0.75 * V_local_tx + 0.25 * V_remote_tx + AWGN
        // ATU-C RX @ 276 kHz (68 samples): sees 1/4 of ATU-R TX + 3/4 of ATU-C TX decimated by 4!
        for (size_t i = 0; i < kUsSymLen; ++i) {
            float remote = 0.25f * static_cast<float>(tx_r[i]);
            float echo = add_echo_and_noise ? (0.75f * static_cast<float>(tx_c[i * 4])) : 0.0f;
            int32_t v = static_cast<int32_t>(std::lround(remote + echo + awgn(rng)));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_c[i] = static_cast<int16_t>(v);
        }

        // ATU-R RX: either full-rate 1.104 MHz (272 samples) or RP2040 276 kHz Zone-2 (68 samples, decimated by 4).
        size_t rx_r_n = rp2040_subnyquist ? kUsSymLen : kDsSymLen;
        for (size_t i = 0; i < rx_r_n; ++i) {
            float remote = 0.25f * static_cast<float>(rp2040_subnyquist ? tx_c[i * 4] : tx_c[i]);
            float echo = add_echo_and_noise ? (0.75f * static_cast<float>(rp2040_subnyquist ? tx_r[i] : tx_r[i / 4])) : 0.0f;
            int32_t v = static_cast<int32_t>(std::lround(remote + echo + awgn(rng)));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_r[i] = static_cast<int16_t>(v);
        }

        atu_c.step_dmt_symbol(rx_c, kUsSymLen, tx_c, kDsSymLen);
        atu_r.step_dmt_symbol(rx_r, rx_r_n, tx_r, kUsSymLen);

        if (atu_c.is_showtime() && atu_r.is_showtime()) {
            ++showtime_syms;
            if (!sent_user_data && showtime_syms == 40) {
                // Send text Master -> Slave, text Slave -> Master, and Ping Master -> Slave!
                auto pkt1 = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>("G992.2-DS-OK"), 12);
                auto pkt2 = make_ble_text_packet(2, reinterpret_cast<const uint8_t*>("G992.2-US-OK"), 12);
                uint8_t ping[2] = {static_cast<uint8_t>(BleMsgType::Ping), 7};
                atu_c.on_host_tx_write(pkt1.data(), pkt1.size());
                atu_r.on_host_tx_write(pkt2.data(), pkt2.size());
                atu_c.on_host_tx_write(ping, sizeof(ping));
                sent_user_data = true;
            }
        }
        ++dmt_syms;
    }

    auto tc = atu_c.telemetry();
    auto tr = atu_r.telemetry();
    assert(atu_c.is_showtime());
    assert(atu_r.is_showtime());
    assert(tc.tx_bitrate_bps > 100000);
    assert(tc.rx_bitrate_bps > 60000);
    assert(tc.atm_sync && tr.atm_sync);
    assert(tc.atm_hec_errors == 0 && tr.atm_hec_errors == 0);
    assert(cap_r.texts.size() == 1 && cap_r.texts[0] == "G992.2-DS-OK");
    assert(cap_c.texts.size() == 1 && cap_c.texts[0] == "G992.2-US-OK");
    assert(cap_c.text_acks >= 1 && cap_r.text_acks >= 1);
    assert(cap_c.pings >= 1);

    std::printf("  [PASS] E2E %s: G.994.1=%d bauds, Init=%d syms, DS=%ukbps (%u tones), US=%ukbps (%u tones), SNR=%.1f/%.1f dB, ATM_SYNC=OK\n",
                label, g994_bauds, dmt_syms - showtime_syms,
                tc.tx_bitrate_bps / 1000, tc.tx_active_tones,
                tc.rx_bitrate_bps / 1000, tc.rx_active_tones,
                tc.snr_db, tr.snr_db);
}

} // namespace

int main() {
    std::printf("Running ITU-T G.994.1 + G.992.2 (G.lite) test suite...\n");
    test_fft_roundtrip();
    test_qam_constellations();
    test_reed_solomon();
    test_atm_tc_and_scrambler();
    test_g994_hdlc_and_messages();
    run_e2e_fdd_test(false, false, "RP2350 ATU-C <-> Full-Rate Cisco877 ATU-R (clean)");
    run_e2e_fdd_test(false, true,  "RP2350 ATU-C <-> Full-Rate Cisco877 ATU-R (echo+AWGN)");
    run_e2e_fdd_test(true,  false, "RP2350 ATU-C <-> RP2040 276k Zone-2 ATU-R (clean)");
    run_e2e_fdd_test(true,  true,  "RP2350 ATU-C <-> RP2040 276k Zone-2 ATU-R (echo+AWGN)");
    std::printf("All ITU-T G.992.2 tests PASSED!\n");
    return 0;
}

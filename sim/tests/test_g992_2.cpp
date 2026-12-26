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

int handshake(G992Modem& c, G992Modem& r) {
    int16_t ds[g994::kDsBlock] = {}, us[g994::kUsBlock] = {};
    int16_t rx_c[g994::kRxBlock], rx_r[g994::kRxBlock];
    int blocks = 0;
    while ((c.in_g994_phase() || r.in_g994_phase()) && blocks < 24000) {
        for (size_t n = 0; n < g994::kRxBlock; ++n) {
            int a = ds[n * g994::kDsBlock / g994::kRxBlock];
            int b = us[n * g994::kUsBlock / g994::kRxBlock];
            rx_c[n] = (3*a + b) / 4;
            rx_r[n] = (3*b + a) / 4;
        }
        assert(c.step_g994_block(rx_c, g994::kRxBlock, ds, g994::kDsBlock) == g994::kDsBlock);
        assert(r.step_g994_block(rx_r, g994::kRxBlock, us, g994::kUsBlock) == g994::kUsBlock);
        ++blocks;
    }
    assert(!c.in_g994_phase() && !r.in_g994_phase());
    assert(c.g994_session().peer_is_spldsl() && r.g994_session().peer_is_spldsl());
    return blocks / g994::kBlocksPerSymbol;
}

// End-to-end FDD simulation: ATU-C (RP2350) <-> ATU-R (either full-rate simulated peer OR RP2040 276 kHz Zone-2).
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
    std::normal_distribution<float> noise(0.0f, 25.0f);
    auto awgn = [&](auto& gen) { return add_echo_and_noise ? noise(gen) : 0.0f; };

    int g994_bauds = handshake(atu_c, atu_r);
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
            if (!sent_user_data && showtime_syms >= 40 && atu_c.telemetry().atm_sync && atu_r.telemetry().atm_sync) {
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

void test_fft96() {
    // Generate multi-tone 414 kHz signal (US tone 15 + DS tone 40) and compare real_fft_96 against exact DFT!
    int16_t sig[kRx414FftN] = {};
    for (size_t n = 0; n < kRx414FftN; ++n) {
        double v = 8000.0 * std::cos(2.0 * 3.14159265358979323846 * 15.0 * n / 96.0 + 0.5)
                 + 6000.0 * std::sin(2.0 * 3.14159265358979323846 * 40.0 * n / 96.0 - 0.3);
        sig[n] = static_cast<int16_t>(std::llround(v));
    }
    ComplexF out[kRx414NumTones] = {};
    real_fft_96(sig, out);

    double max_err = 0.0;
    for (size_t k = 1; k < kRx414NumTones; ++k) {
        double dr = 0.0, di = 0.0;
        for (size_t n = 0; n < kRx414FftN; ++n) {
            double ang = 2.0 * 3.14159265358979323846 * static_cast<double>(k * n) / 96.0;
            dr += sig[n] * std::cos(ang);
            di -= sig[n] * std::sin(ang);
        }
        double err = std::hypot(out[k].re - dr, out[k].im - di);
        if (err > max_err) max_err = err;
    }
    std::printf("  [%s] 96-pt Real FFT vs exact DFT (max_err=%.1f, tone15=(%.0f,%.0f), tone40=(%.0f,%.0f))\n",
                (max_err < 1000.0) ? "PASS" : "FAIL", max_err,
                out[15].re, out[15].im, out[40].re, out[40].im);
    assert(max_err < 1000.0);

    // Check headroom at the highest active bin with a near full-scale tone.
    for (size_t n = 0; n < kRx414FftN; ++n)
        sig[n] = static_cast<int16_t>(32767 * std::cos(6.283185307179586 * 47 * n / kRx414FftN));
    real_fft_96(sig, out);
    assert(std::fabs(out[47].re - 32767 * 48) < 1500);
    assert(std::fabs(out[47].im) < 1500);
}

void run_e2e_414k_test(int delay_samples, double sco_ppm, const char* label, bool lose_table = false) {
    G992Config cfg_c{};
    cfg_c.is_atu_c = true;
    std::vector<int16_t> ds_cache(511 * kDsFftN), us_cache(511 * kUsFftN);
    if (delay_samples) {
        cfg_c.medley_cache = ds_cache.data();
        cfg_c.medley_capacity = ds_cache.size();
    }
    cfg_c.rx_414k = true;
    cfg_c.target_snr_margin_db = 6;
    cfg_c.max_bits_per_tone = 6;
    cfg_c.rs_parity_bytes = 4;

    G992Config cfg_r{};
    cfg_r.is_atu_c = false;
    if (delay_samples) {
        cfg_r.medley_cache = us_cache.data();
        cfg_r.medley_capacity = us_cache.size();
    }
    cfg_r.rx_414k = true;
    cfg_r.target_snr_margin_db = 6;
    cfg_r.max_bits_per_tone = 6;
    cfg_r.rs_parity_bytes = 4;

    RxCapture cap_c, cap_r;
    G992Modem atu_c, atu_r;
    atu_c.init(cfg_c, on_host_rx, &cap_c);
    atu_r.init(cfg_r, on_host_rx, &cap_r);

    handshake(atu_c, atu_r);
    // Phase 2..5: 414 kHz Zone-1 FDD with arbitrary timing offset (delay_samples) + crystal drift (sco_ppm) + 75% echo!
    std::mt19937 rng(1234);
    std::normal_distribution<float> awgn(0.0f, 35.0f);
    std::vector<float> wire_c(4096, 0.0f), wire_r(4096, 0.0f); // Continuous 414 kHz streams!
    size_t wr_pos = 512;
    double rd_r_pos = static_cast<double>(512 - kRx414SymLen - delay_samples);
    double rd_c_pos = static_cast<double>(512 - kRx414SymLen - delay_samples);
    const double step_r = 1.0 + sco_ppm * 1e-6;
    const double step_c = 1.0 - sco_ppm * 1e-6;

    // One symbol of propagation latency keeps both sides of the interpolation
    // kernel in the recorded stream. Linear interpolation introduces a deep
    // artificial notch near the downstream band at half-sample delays.
    auto sample = [](const std::vector<float>& wire, double pos) {
        const int center = static_cast<int>(std::floor(pos));
        double sum = 0, norm = 0;
        for (int j = center - 15; j <= center + 16; ++j) {
            double x = 3.141592653589793 * (pos - j);
            double w = (x == 0 ? 1 : std::sin(x) / x) * (1 + std::cos(x / 16));
            sum += wire[j & 4095] * w;
            norm += w;
        }
        return static_cast<float>(sum / norm);
    };

    int16_t tx_c[kDsSymLen] = {}, tx_r[kUsSymLen] = {};
    int16_t rx_c[kRx414SymLen] = {}, rx_r[kRx414SymLen] = {};
    int dmt_syms = 0, showtime_syms = 0;
    bool sent_user = false;
    while (dmt_syms < 2500 && showtime_syms < 600) {
        // Resample tx_c (272 @ 1.104 MHz) -> 102 @ 414 kHz (linear interp) and tx_r (68 @ 276 kHz) -> 102 @ 414 kHz
        for (size_t i = 0; i < kRx414SymLen; ++i) {
            double fc = static_cast<double>(i) * (272.0 / 102.0);
            size_t ic = static_cast<size_t>(fc);
            double frac_c = fc - ic;
            double vc = tx_c[ic] * (1.0 - frac_c) + tx_c[(ic + 1 < kDsSymLen) ? ic + 1 : ic] * frac_c;

            double fr = static_cast<double>(i) * (68.0 / 102.0);
            size_t ir = static_cast<size_t>(fr);
            double frac_r = fr - ir;
            double vr = tx_r[ir] * (1.0 - frac_r) + tx_r[(ir + 1 < kUsSymLen) ? ir + 1 : ir] * frac_r;

            wire_c[(wr_pos + i) & 4095u] = static_cast<float>(vc);
            wire_r[(wr_pos + i) & 4095u] = static_cast<float>(vr);
        }
        for (size_t i = 0; i < kRx414SymLen; ++i) {
            // ATU-C receives 0.75 * local DS + 0.25 * remote US (with delay & SCO)
            double pr = rd_r_pos + i * step_r;
            float rem_r = sample(wire_r, pr);
            float vc = 0.75f * wire_c[(wr_pos + i) & 4095u] + 0.25f * rem_r + awgn(rng);
            int32_t vci = static_cast<int32_t>(std::lround(vc));
            rx_c[i] = static_cast<int16_t>(vci > 32767 ? 32767 : (vci < -32767 ? -32767 : vci));

            // ATU-R receives 0.75 * local US + 0.25 * remote DS (with delay & SCO)
            double pc = rd_c_pos + i * step_c;
            float rem_c = sample(wire_c, pc);
            float vr = 0.75f * wire_r[(wr_pos + i) & 4095u] + 0.25f * rem_c + awgn(rng);
            int32_t vri = static_cast<int32_t>(std::lround(vr));
            rx_r[i] = static_cast<int16_t>(vri > 32767 ? 32767 : (vri < -32767 ? -32767 : vri));
        }
        wr_pos = (wr_pos + kRx414SymLen) & 4095u;
        rd_r_pos += kRx414SymLen * step_r;
        rd_c_pos += kRx414SymLen * step_c;

        // A missing bit allocation must never result in a usable link.
        if (lose_table && atu_c.rx_state() == InitState::BitsAndGains)
            std::memset(rx_c, 0, sizeof(rx_c));
        atu_c.step_dmt_symbol(rx_c, kRx414SymLen, tx_c, kDsSymLen);
        atu_r.step_dmt_symbol(rx_r, kRx414SymLen, tx_r, kUsSymLen);

        if (lose_table) {
            assert(!atu_c.is_showtime());
            if (atu_c.in_g994_phase()) {
                auto failed = atu_c.telemetry();
                assert(failed.link_state == LinkState::Dialing);
                assert(!failed.tx_bitrate_bps && !failed.rx_bitrate_bps);
                return;
            }
        }

        if (atu_c.is_showtime() && atu_r.is_showtime()) {
            ++showtime_syms;
            if (!sent_user && atu_c.telemetry().atm_sync && atu_r.telemetry().atm_sync) {
                auto pkt1 = make_ble_text_packet(1, reinterpret_cast<const uint8_t*>("414K-DS-OK"), 10);
                auto pkt2 = make_ble_text_packet(2, reinterpret_cast<const uint8_t*>("414K-US-OK"), 10);
                atu_c.on_host_tx_write(pkt1.data(), pkt1.size());
                atu_r.on_host_tx_write(pkt2.data(), pkt2.size());
                sent_user = true;
            }
        }
        ++dmt_syms;
    }

    auto tc = atu_c.telemetry();
    auto tr = atu_r.telemetry();
    assert(!lose_table && showtime_syms == 600);
    assert(tc.link_state == LinkState::Showtime && tr.link_state == LinkState::Showtime);
    assert(tc.atm_sync && tr.atm_sync);
    assert(tc.tx_bitrate_bps && tc.tx_bitrate_bps == tr.rx_bitrate_bps);
    assert(tc.rx_bitrate_bps && tc.rx_bitrate_bps == tr.tx_bitrate_bps);
    assert(cap_r.texts.size() == 1 && cap_r.texts[0] == "414K-DS-OK");
    assert(cap_c.texts.size() == 1 && cap_c.texts[0] == "414K-US-OK");
    assert(cap_c.text_acks && cap_r.text_acks);
    std::printf("  [PASS] 414k %s (delay=%d, sco=%.0fppm): state=%d/%d, DS=%ukbps(%ut), US=%ukbps(%ut), SNR=%.1f/%.1fdB, CP=%u/%u, ATM=%d/%d, hec=%u/%u, txt=%zu/%zu\n",
                label, delay_samples, sco_ppm,
                (int)tc.init_state, (int)tr.init_state,
                tc.tx_bitrate_bps / 1000, tc.tx_active_tones,
                tc.rx_bitrate_bps / 1000, tc.rx_active_tones,
                tc.snr_db, tr.snr_db,
                atu_c.diag_cp_offset, atu_r.diag_cp_offset,
                tc.atm_sync ? 1 : 0, tr.atm_sync ? 1 : 0,
                tc.atm_hec_errors, tr.atm_hec_errors,
                cap_r.texts.size(), cap_c.texts.size());

    // Disconnect after synchronization. No stale rates or link-up after LOS.
    std::memset(rx_c, 0, sizeof(rx_c));
    for (size_t i = 0; i < 6 * kSuperframeTotalSyms; ++i)
        atu_c.step_dmt_symbol(rx_c, kRx414SymLen, tx_c, kDsSymLen);
    assert(atu_c.in_g994_phase());
    assert(!atu_c.telemetry().atm_sync && !atu_c.telemetry().tx_bitrate_bps);
}

void test_a43_timing() {
    static_assert(g994::kBaudRateHz == 539.0625f);
    static_assert(g994::kRxRateHz == g994::kRxBlock * g994::kToneSpacingHz);
    for (bool central : {false, true}) {
        g994::DpskDemodulator demod;
        demod.init(central);
        g994::DpskDemodulator::BaudResult result{};
        int16_t block[g994::kRxBlock] = {};
        assert(!demod.process_block(block, g994::kRxBlock - 1, result));
        for (int symbol = 0; symbol < 48; ++symbol) {
            for (size_t n = 0; n < g994::kRxBlock; ++n) {
                double phase = 6.283185307179586 * n / g994::kRxBlock;
                double x = central ? std::sin(9*phase) + std::sin(17*phase) + std::sin(25*phase)
                                   : std::sin(40*phase) + std::sin(56*phase) + std::sin(64*phase);
                block[n] = static_cast<int16_t>((symbol % 3 == 0 ? -2000 : 2000) * x);
            }
            for (size_t i = 0; i < g994::kBlocksPerSymbol; ++i)
                assert(demod.process_block(block, g994::kRxBlock, result) == (i == 7));
            if (symbol > 16) {
                assert(result.tone_present);
                assert(result.bit == (symbol % 3 != 2));
            }
        }
    }
}

} // namespace

int main() {
    std::printf("Running ITU-T G.994.1 + G.992.2 (G.lite) test suite...\n");
    test_fft_roundtrip();
    test_fft96();
    test_a43_timing();
    test_qam_constellations();
    test_reed_solomon();
    test_atm_tc_and_scrambler();
    test_g994_hdlc_and_messages();
    run_e2e_fdd_test(false, false, "RP2350 ATU-C <-> Full-Rate simulated ATU-R (clean)");
    run_e2e_fdd_test(false, true,  "RP2350 ATU-C <-> Full-Rate simulated ATU-R (echo+AWGN)");
    run_e2e_fdd_test(true,  false, "RP2350 ATU-C <-> RP2040 276k Zone-2 ATU-R (clean)");
    run_e2e_fdd_test(true,  true,  "RP2350 ATU-C <-> RP2040 276k Zone-2 ATU-R (echo+AWGN)");
    run_e2e_414k_test(0, 0.0, "missing allocation", true);
    run_e2e_414k_test(0,  0.0,  "aligned+0ppm");
    run_e2e_414k_test(37, 0.0,  "delay37+0ppm");
    run_e2e_414k_test(37, 30.0, "delay37+30ppm");
    run_e2e_414k_test(37, -30.0, "delay37-30ppm");
    std::printf("All ITU-T G.992.2 tests PASSED!\n");
    return 0;
}

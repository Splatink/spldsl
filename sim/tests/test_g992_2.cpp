#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <tuple>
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

    // 3. Fast Q4 integer DS IFFT vs float real_ifft_256 (tones 33..127 active, 0..32 silent)
    ComplexF ds_f[kDsNumTones] = {};
    int32_t ds_q4[kDsNumTones * 2] = {};
    constexpr float kDsScale = 60000.0f;
    const float hpre_q4 = kDsScale * (16.0f / 256.0f);
    for (size_t k = kDsFirstTone; k <= kDsLastTone; ++k) {
        ds_f[k] = {0.8f * std::cos(0.41f * k), 0.8f * std::sin(0.67f * k)};
        ds_q4[2 * k]     = static_cast<int32_t>(std::lround(ds_f[k].re * hpre_q4));
        ds_q4[2 * k + 1] = static_cast<int32_t>(std::lround(ds_f[k].im * hpre_q4));
    }
    int16_t td_ref[kDsFftN] = {}, td_q4[kDsFftN] = {};
    real_ifft_256(ds_f, td_ref, kDsScale);
    real_ifft_256_q4_ds(ds_q4, td_q4);
    int max_q4_diff = 0;
    for (size_t i = 0; i < kDsFftN; ++i) {
        int d = std::abs(static_cast<int>(td_ref[i]) - static_cast<int>(td_q4[i]));
        if (d > max_q4_diff) max_q4_diff = d;
    }
    ComplexF rx_q4[kDsNumTones] = {};
    real_fft_256(td_q4, rx_q4);
    float max_q4_tone_err = 0.0f;
    for (size_t k = kDsFirstTone; k <= kDsLastTone; ++k) {
        float er = rx_q4[k].re / kDsScale - ds_f[k].re;
        float ei = rx_q4[k].im / kDsScale - ds_f[k].im;
        float e = std::sqrt(er * er + ei * ei);
        if (e > max_q4_tone_err) max_q4_tone_err = e;
    }
    std::printf("  [PASS] 256-pt & 64-pt Real FFT/IFFT round-trip (err256=%.4f, err64=%.4f, q4_ds_diff=%d LSB, q4_err=%.4f)\n",
                max_err, max_err64, max_q4_diff, max_q4_tone_err);
    assert(max_q4_diff <= 48);
    assert(max_q4_tone_err < 0.01f);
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
        assert(avg_e > 1.0f);
    }
    std::printf("  [PASS] ITU-T G.992.2 QAM constellations (2..8 bits/tone, raw odd-integer points)\n");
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

        // Corrupt 1 byte -> exercises single-error fast path (especially r == 4)
        std::memcpy(rx, cw, n);
        rx[0] ^= 0x3Cu;
        assert(ReedSolomon::decode(rx, n, r) == 1);
        assert(std::memcmp(rx, data, k) == 0);
        std::memcpy(rx, cw, n);
        rx[n - 1] ^= 0xA5u; // error in parity byte
        assert(ReedSolomon::decode(rx, n, r) == 1);
        assert(std::memcmp(rx, data, k) == 0);

        // Corrupt up to t = r/2 arbitrary bytes
        std::memcpy(rx, cw, n);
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

    // Verify 32-bit split AtmScrambler43 is bit-exact against a 64-bit x^43+1 reference.
    AtmScrambler43 s_tx, s_rx;
    s_tx.reset();
    s_rx.reset();
    uint64_t ref_reg = 0;
    uint8_t buf[256], ref_buf[256];
    for (size_t i = 0; i < sizeof(buf); ++i) {
        buf[i] = static_cast<uint8_t>((i * 73u + 19u) & 0xFFu);
        uint8_t out = 0;
        for (int b = 7; b >= 0; --b) {
            uint8_t in_bit = (buf[i] >> b) & 1u;
            uint8_t fb = static_cast<uint8_t>((ref_reg >> 42) & 1u);
            uint8_t out_bit = in_bit ^ fb;
            ref_reg = ((ref_reg << 1) | out_bit) & ((1ULL << 43) - 1ULL);
            out = static_cast<uint8_t>((out << 1) | out_bit);
        }
        ref_buf[i] = out;
    }
    s_tx.scramble(buf, sizeof(buf));
    assert(std::memcmp(buf, ref_buf, sizeof(buf)) == 0);
    s_rx.descramble(buf, sizeof(buf));
    for (size_t i = 0; i < sizeof(buf); ++i) {
        assert(buf[i] == static_cast<uint8_t>((i * 73u + 19u) & 0xFFu));
    }
    std::printf("  [PASS] ITU-T I.432.1 ATM TC (HEC=0x52, x^43+1 scrambler bit-exact, delineation SYNC)\n");
}

void test_g994_hdlc_and_messages() {
    uint8_t msg[32] = {};
    size_t mlen = g994::build_message(g994::MsgType::MS, true, true, msg, sizeof(msg));
    assert(mlen >= 6);
    auto p = g994::parse_message(msg, mlen);
    assert(p.valid && p.type == g994::MsgType::MS && p.supports_g992_2_a &&
           p.supports_rs16 && p.supports_r_ack2 && !p.supports_r_ack1);

    // Verify R-ACK1-only MS selection (no RS16) for commercial router interop.
    uint8_t msg_rack1[32] = {};
    size_t mlen1 = g994::build_message(g994::MsgType::MS, true, false, msg_rack1, sizeof(msg_rack1), true);
    assert(mlen1 >= 6);
    auto p1 = g994::parse_message(msg_rack1, mlen1);
    assert(p1.valid && p1.type == g994::MsgType::MS && p1.supports_g992_2_a &&
           !p1.supports_rs16 && p1.supports_r_ack1 && !p1.supports_r_ack2);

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

void test_g994_transaction_a_r_ack1() {
    // Emulate a commercial ATU-R (Broadcom G.lite router) that advertises R-ACK1 only
    // (no R-ACK2, no RS16, no SPLDSL NS field) in CLR and initiates Transaction A (MS)
    // immediately after ACKing ATU-C's CL.
    g994::HandshakeSession atu_c;
    atu_c.init(true);
    g994::HdlcDecoder peer_hdlc;
    peer_hdlc.reset();

    // Actual captured commercial CLR & MS frames (G.992.2 Annex A, R-ACK1 only).
    static constexpr uint8_t kPeerClr[] = {
        0x03, 0x01, 0xB5, 0x00, 0x42, 0x44, 0x43, 0x4D,
        0x00, 0x00, 0x80, 0x80, 0x84, 0x89, 0xD1, 0xC1
    };
    static constexpr uint8_t kPeerAck1[] = { 0x11 };
    static constexpr uint8_t kPeerMs[] = { 0x00, 0x01, 0x80, 0x80, 0x80, 0x88, 0xC1 };

    uint8_t clr_bits[512] = {}, ack_bits[128] = {}, ms_bits[256] = {};
    const size_t clr_nb = g994::hdlc_encode_bits(kPeerClr, sizeof(kPeerClr), clr_bits, sizeof(clr_bits), 4, 4);
    const size_t ack_nb = g994::hdlc_encode_bits(kPeerAck1, sizeof(kPeerAck1), ack_bits, sizeof(ack_bits), 2, 2);
    const size_t ms_nb = g994::hdlc_encode_bits(kPeerMs, sizeof(kPeerMs), ms_bits, sizeof(ms_bits), 4, 4);

    enum class PeerStep { RTonesReq, RSilent1, RTone1, RFlags1, SendClr, SendAck, SendMs, Done };
    PeerStep step = PeerStep::RTonesReq;
    size_t step_bauds = 0;
    size_t bit_pos = 0;
    bool got_ack_for_ms = false;

    for (int baud = 0; baud < 6000 && !atu_c.is_complete(); ++baud) {
        g994::DpskDemodulator::BaudResult rx{};
        switch (step) {
            case PeerStep::RTonesReq:
                rx.tone_present = true;
                rx.bit = (step_bauds % 2 == 0) ? 1 : 0;
                if (++step_bauds >= 40) { step = PeerStep::RSilent1; step_bauds = 0; }
                break;
            case PeerStep::RSilent1:
                rx.tone_present = false;
                if (++step_bauds >= 30) { step = PeerStep::RTone1; step_bauds = 0; }
                break;
            case PeerStep::RTone1:
                rx.tone_present = true;
                rx.bit = 0;
                if (++step_bauds >= 80) { step = PeerStep::RFlags1; step_bauds = 0; }
                break;
            case PeerStep::RFlags1:
                rx.tone_present = true;
                rx.bit = (g994::kHdlcFlag >> (step_bauds & 7)) & 1u;
                if (++step_bauds >= 40) { step = PeerStep::SendClr; step_bauds = 0; bit_pos = 0; }
                break;
            case PeerStep::SendClr:
                rx.tone_present = true;
                rx.bit = clr_bits[bit_pos];
                bit_pos = (bit_pos + 1) % clr_nb;
                break;
            case PeerStep::SendAck:
                rx.tone_present = true;
                rx.bit = ack_bits[bit_pos++];
                if (bit_pos >= ack_nb) { step = PeerStep::SendMs; bit_pos = 0; }
                break;
            case PeerStep::SendMs:
                rx.tone_present = true;
                rx.bit = ms_bits[bit_pos];
                bit_pos = (bit_pos + 1) % ms_nb;
                break;
            case PeerStep::Done:
                rx.tone_present = false;
                break;
        }

        bool tx_silent = true;
        bool tx_flip = false;
        atu_c.step_baud(rx, tx_silent, tx_flip);

        if (!tx_silent) {
            uint8_t c_frame[96] = {};
            size_t c_len = 0;
            if (peer_hdlc.push_bit(tx_flip ? 1u : 0u, c_frame, sizeof(c_frame), c_len)) {
                auto cp = g994::parse_message(c_frame, c_len);
                if (cp.valid && cp.type == g994::MsgType::CL && step == PeerStep::SendClr) {
                    step = PeerStep::SendAck;
                    bit_pos = 0;
                } else if (cp.valid && cp.type == g994::MsgType::ACK1 && step == PeerStep::SendMs) {
                    got_ack_for_ms = true;
                    step = PeerStep::Done;
                }
            }
        }
    }

    assert(got_ack_for_ms);
    assert(atu_c.is_complete());
    assert(atu_c.negotiated_g992_2_a());
    assert(atu_c.negotiated_r_ack1());
    assert(!atu_c.negotiated_rs16());
    assert(!atu_c.peer_is_spldsl());
    std::printf("  [PASS] ITU-T G.994.1 Transaction A (commercial ATU-R MS, R-ACK1 only, non-SPLDSL)\n");
}

struct RxCapture {
    std::vector<std::string> texts;
    uint32_t text_acks = 0;
    uint32_t pings = 0;
    uint32_t text_fails = 0;
    // Speedtest status packets reported to the host (state, tx bytes, rx bytes).
    std::vector<std::tuple<SpeedTestState, uint32_t, uint32_t>> speedtests;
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
    } else if (type == BleMsgType::TextFail) {
        ++cap->text_fails;
    } else if (type == BleMsgType::SpeedTest && len >= 21) {
        auto rd32 = [&](size_t off) {
            return static_cast<uint32_t>(data[off]) | (static_cast<uint32_t>(data[off + 1]) << 8) |
                   (static_cast<uint32_t>(data[off + 2]) << 16) | (static_cast<uint32_t>(data[off + 3]) << 24);
        };
        cap->speedtests.emplace_back(static_cast<SpeedTestState>(data[1]), rd32(4), rd32(12));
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

void run_e2e_fdd_test(bool add_echo_and_noise, const char* label) {
    RxCapture cap_c{}, cap_r{};
    G992Modem atu_c, atu_r;

    G992Config cfg_c{};
    cfg_c.is_atu_c = true;
    cfg_c.target_snr_margin_db = 6;
    cfg_c.max_bits_per_tone = 6;
    cfg_c.rs_parity_bytes = 4;
    cfg_c.echo_cancel_enabled = add_echo_and_noise;

    G992Config cfg_r{};
    cfg_r.is_atu_c = false;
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
    int16_t rx_c[kDsSymLen] = {};
    int16_t rx_r[kDsSymLen] = {};

    bool sent_user_data = false;
    int dmt_syms = 0;
    int showtime_syms = 0;
    uint64_t sim_us = 0;
    while (dmt_syms < 60000 && showtime_syms < 900) {
        // Simultaneous FDD copper wire model with the negotiated CP/no-CP block sizes.
        const size_t clen = atu_c.tx_symbol_samples();
        const size_t rlen = atu_r.tx_symbol_samples();
        for (size_t i = 0; i < rlen; ++i) {
            float remote = 0.25f * static_cast<float>(tx_r[i]);
            float echo = 0.0f;
            if (add_echo_and_noise) {
                size_t j = std::min(clen - 1, (i * clen) / (rlen ? rlen : 1));
                echo = 0.75f * static_cast<float>(tx_c[j]);
            }
            int32_t v = static_cast<int32_t>(std::lround(remote + echo + awgn(rng)));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_c[i] = static_cast<int16_t>(v);
        }
        for (size_t i = 0; i < clen; ++i) {
            float remote = 0.25f * static_cast<float>(tx_c[i]);
            float echo = 0.0f;
            if (add_echo_and_noise) {
                size_t j = std::min(rlen - 1, (i * rlen) / (clen ? clen : 1));
                echo = 0.75f * static_cast<float>(tx_r[j]);
            }
            int32_t v = static_cast<int32_t>(std::lround(remote + echo + awgn(rng)));
            if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
            rx_r[i] = static_cast<int16_t>(v);
        }

        atu_c.step_dmt_symbol(rx_c, rlen, tx_c, kDsSymLen);
        atu_r.step_dmt_symbol(rx_r, clen, tx_r, kUsSymLen);
        // Drive the host-facing services (ARQ text scheduling) on the symbol clock.
        sim_us += 246;
        atu_c.tick(sim_us);
        atu_r.tick(sim_us);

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
    assert(tc.crc8_errors == 0 && tr.crc8_errors == 0);
    assert(tc.rs_uncorrectable == 0 && tr.rs_uncorrectable == 0);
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

void run_e2e_414k_test(int delay_samples, double sco_ppm, const char* label,
                       bool lose_table = false, bool tx_552k = false) {
    G992Config cfg_c{};
    cfg_c.is_atu_c = true;
    std::vector<int16_t> ds_cache(511 * kDsFftN), us_cache(511 * (tx_552k ? kUs552FftN : kUsFftN));
    if (delay_samples && !tx_552k) {
        cfg_c.medley_cache = ds_cache.data();
        cfg_c.medley_capacity = ds_cache.size();
    }
    cfg_c.rx_414k = true;
    cfg_c.target_snr_margin_db = 6;
    cfg_c.max_bits_per_tone = 6;
    cfg_c.rs_parity_bytes = 4;

    G992Config cfg_r{};
    cfg_r.is_atu_c = false;
    if (delay_samples && !tx_552k) {
        cfg_r.medley_cache = us_cache.data();
        cfg_r.medley_capacity = us_cache.size();
    }
    cfg_r.rx_414k = true;
    cfg_r.tx_552k = tx_552k;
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
    size_t wr_pos_c = 512, wr_pos_r = 512;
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

    int16_t tx_c[kDsSymLen] = {}, tx_r[kUs552SymLen] = {};
    int16_t rx_c[kRx414SymLen] = {}, rx_r[kRx414SymLen] = {};
    int dmt_syms = 0, showtime_syms = 0;
    bool sent_user = false;
    uint64_t sim_us = 0;
    while (dmt_syms < 70000 && showtime_syms < 600) {
        const size_t clen = atu_c.tx_symbol_samples();
        const size_t rlen = atu_r.tx_symbol_samples();
        const size_t nc414 = clen * 3 / 8; // 272->102, 256->96
        const size_t nr414 = tx_552k ? (rlen * 3 / 4) : (rlen * 3 / 2); // 136->102 or 68->102
        // Resample continuous stream to 414 kHz.
        for (size_t i = 0; i < nc414; ++i) {
            double fc = static_cast<double>(i) * (static_cast<double>(clen) / nc414);
            size_t ic = static_cast<size_t>(fc);
            double frac_c = fc - ic;
            double vc = tx_c[ic] * (1.0 - frac_c) + tx_c[(ic + 1 < clen) ? ic + 1 : ic] * frac_c;
            wire_c[(wr_pos_c + i) & 4095u] = static_cast<float>(vc);
        }
        for (size_t i = 0; i < nr414; ++i) {
            double fr = static_cast<double>(i) * (static_cast<double>(rlen) / nr414);
            size_t ir = static_cast<size_t>(fr);
            double frac_r = fr - ir;
            double vr = tx_r[ir] * (1.0 - frac_r) + tx_r[(ir + 1 < rlen) ? ir + 1 : ir] * frac_r;
            wire_r[(wr_pos_r + i) & 4095u] = static_cast<float>(vr);
        }
        const size_t nrx_c = atu_c.rx_symbol_samples();
        const size_t nrx_r = atu_r.rx_symbol_samples();
        for (size_t i = 0; i < nrx_c; ++i) {
            double pr = rd_r_pos + i * step_r;
            float rem_r = sample(wire_r, pr);
            float vc = 0.75f * wire_c[(wr_pos_c + i) & 4095u] + 0.25f * rem_r + awgn(rng);
            int32_t vci = static_cast<int32_t>(std::lround(vc));
            rx_c[i] = static_cast<int16_t>(vci > 32767 ? 32767 : (vci < -32767 ? -32767 : vci));
        }
        for (size_t i = 0; i < nrx_r; ++i) {
            double pc = rd_c_pos + i * step_c;
            float rem_c = sample(wire_c, pc);
            float vr = 0.75f * wire_r[(wr_pos_r + i) & 4095u] + 0.25f * rem_c + awgn(rng);
            int32_t vri = static_cast<int32_t>(std::lround(vr));
            rx_r[i] = static_cast<int16_t>(vri > 32767 ? 32767 : (vri < -32767 ? -32767 : vri));
        }
        wr_pos_c = (wr_pos_c + nc414) & 4095u;
        wr_pos_r = (wr_pos_r + nr414) & 4095u;
        rd_r_pos += nrx_c * step_r;
        rd_c_pos += nrx_r * step_c;

        // A missing bit allocation must never result in a usable link.
        if (lose_table && atu_c.rx_state() == InitState::BG)
            std::memset(rx_c, 0, sizeof(rx_c));
        atu_c.step_dmt_symbol(rx_c, nrx_c, tx_c, kDsSymLen);
        atu_r.step_dmt_symbol(rx_r, nrx_r, tx_r, tx_552k ? kUs552SymLen : kUsSymLen);
        sim_us += 246;
        atu_c.tick(sim_us);
        atu_r.tick(sim_us);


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
    if (lose_table || showtime_syms != 600)
        std::printf("  [DEBUG] label=%s lose=%d show=%d dmt=%d c=%d/%d r=%d/%d cstate=%d rstate=%d crx=%s rrx=%s\n",
                    label, (int)lose_table, showtime_syms, dmt_syms,
                    (int)tc.tx_bitrate_bps, (int)tc.rx_bitrate_bps,
                    (int)tr.tx_bitrate_bps, (int)tr.rx_bitrate_bps,
                    (int)tc.init_state, (int)tr.init_state,
                    init_state_name(atu_c.rx_state()), init_state_name(atu_r.rx_state()));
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

// ==================== Host-service regression tests (ARQ text, ping, speedtest) ====================

// Clean full-rate FDD wire model: each receiver sees 1/4 of the peer's TX signal.
struct FddWire {
    bool dead = false;
    int16_t tx_c[kDsSymLen] = {};
    int16_t tx_r[kUsSymLen] = {};
    int16_t rx_c[kDsSymLen] = {};
    int16_t rx_r[kDsSymLen] = {};

    void step(G992Modem& c, G992Modem& r) {
        const size_t clen = c.tx_symbol_samples();
        const size_t rlen = r.tx_symbol_samples();
        if (dead) {
            std::memset(rx_c, 0, sizeof(rx_c));
            std::memset(rx_r, 0, sizeof(rx_r));
        } else {
            for (size_t i = 0; i < rlen; ++i)
                rx_c[i] = static_cast<int16_t>(0.25f * static_cast<float>(tx_r[i]));
            for (size_t i = 0; i < clen; ++i)
                rx_r[i] = static_cast<int16_t>(0.25f * static_cast<float>(tx_c[i]));
        }
        c.step_dmt_symbol(rx_c, rlen, tx_c, kDsSymLen);
        r.step_dmt_symbol(rx_r, clen, tx_r, kUsSymLen);
    }
};

// G.994.1 handshake + G.992.2 DMT init until both ends sit in ATM-synced Showtime.
// Returns the simulated microseconds consumed. Drives tick() so host services run.
uint64_t run_dmt_to_showtime(G992Modem& c, G992Modem& r, FddWire& wire, uint64_t sim_us, int max_syms) {
    int dmt = 0, synced = 0;
    while (dmt < max_syms) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        ++dmt;
        if (c.is_showtime() && r.is_showtime() &&
            c.telemetry().atm_sync && r.telemetry().atm_sync) {
            if (++synced >= 20) return sim_us;
        } else {
            synced = 0;
        }
    }
    assert(c.is_showtime() && r.is_showtime());
    return sim_us;
}

uint64_t bring_up_showtime(G992Modem& c, G992Modem& r, FddWire& wire, int max_syms = 60000) {
    handshake(c, r);
    return run_dmt_to_showtime(c, r, wire, 0, max_syms);
}

// 64-byte CLI messages must survive the two-fragment ATM path intact and be ACKed once.
void test_arq_text_fragmentation() {
    RxCapture cap_c{}, cap_r{};
    G992Config cfg_c{}, cfg_r{};
    cfg_c.is_atu_c = true;
    cfg_r.is_atu_c = false;
    G992Modem c, r;
    c.init(cfg_c, on_host_rx, &cap_c);
    r.init(cfg_r, on_host_rx, &cap_r);
    FddWire wire;
    uint64_t sim_us = bring_up_showtime(c, r, wire);

    std::string msg(64, 'x');
    for (size_t i = 0; i < msg.size(); ++i) msg[i] = static_cast<char>('A' + (i % 26));
    auto pkt = make_ble_text_packet(11, reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    c.on_host_tx_write(pkt.data(), pkt.size(), sim_us);

    bool delivered = false, acked = false;
    for (int i = 0; i < 300 && !(delivered && acked); ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        delivered = !cap_r.texts.empty();
        acked = cap_c.text_acks >= 1;
    }
    assert(delivered && cap_r.texts.size() == 1 && cap_r.texts[0] == msg);
    assert(acked && cap_c.text_fails == 0);
    std::printf("  [PASS] ARQ text: 64-byte message fragmented over 2 ATM cells, delivered once + ACKed\n");
}

// A message in flight when the wire dies must survive the retrain (requeued, retransmitted)
// and still be delivered exactly once after the link comes back.
void test_arq_survives_retrain() {
    RxCapture cap_c{}, cap_r{};
    G992Config cfg_c{}, cfg_r{};
    cfg_c.is_atu_c = true;
    cfg_r.is_atu_c = false;
    G992Modem c, r;
    c.init(cfg_c, on_host_rx, &cap_c);
    r.init(cfg_r, on_host_rx, &cap_r);
    FddWire wire;
    uint64_t sim_us = bring_up_showtime(c, r, wire);

    const std::string msg = "retrain-arq";
    auto pkt = make_ble_text_packet(12, reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    c.on_host_tx_write(pkt.data(), pkt.size(), sim_us);
    // Let tick() put the message in flight, then kill the line before the peer can ACK.
    wire.step(c, r);
    sim_us += 246;
    c.tick(sim_us);
    r.tick(sim_us);
    wire.dead = true;
    // ATU-C detects LOS via lost sync symbols (~276 syms); ATU-R falls back to the
    // ATM-delineation watchdog (60 unsynced superframes ~= 4140 syms) because its frozen
    // echo canceller keeps some residual energy on a dead wire. Allow for both.
    for (int i = 0; i < 6000 && !(c.in_g994_phase() && r.in_g994_phase()); ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
    }
    assert(c.in_g994_phase() && r.in_g994_phase());

    // Re-handshake and re-enter Showtime; the requeued message must retransmit and land.
    handshake(c, r);
    wire.dead = false;
    sim_us = run_dmt_to_showtime(c, r, wire, sim_us, 60000);
    bool delivered = false, acked = false;
    for (int i = 0; i < 3000 && !(delivered && acked); ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        delivered = !cap_r.texts.empty();
        acked = cap_c.text_acks >= 1;
    }
    assert(delivered && cap_r.texts.size() == 1 && cap_r.texts[0] == msg);
    assert(acked && cap_c.text_fails == 0);
    std::printf("  [PASS] ARQ text: message in flight across a retrain is requeued, retransmitted and delivered once\n");
}

// With the peer's ACK path saturated (user-cell queue flooded), the sender must give up
// after bounded retransmissions and report BleMsgType::TextFail instead of retrying forever.
void test_arq_bounded_retry_textfail() {
    RxCapture cap_c{}, cap_r{};
    G992Config cfg_c{}, cfg_r{};
    cfg_c.is_atu_c = true;
    cfg_r.is_atu_c = false;
    G992Modem c, r;
    c.init(cfg_c, on_host_rx, &cap_c);
    r.init(cfg_r, on_host_rx, &cap_r);
    FddWire wire;
    uint64_t sim_us = bring_up_showtime(c, r, wire);

    uint8_t junk[kAtmPayloadBytes] = {};
    junk[0] = 0x7E; // unknown user tag: ignored by the receiver, but it occupies the queue
    auto flood = [&] {
        while (r.pending_user_cells() < G992Modem::kUserCellQueueDepth - 1) {
            if (!r.enqueue_user_cell(junk)) break;
        }
    };
    flood();

    const std::string msg = "no-ack-msg";
    auto pkt = make_ble_text_packet(13, reinterpret_cast<const uint8_t*>(msg.data()), msg.size());
    c.on_host_tx_write(pkt.data(), pkt.size(), sim_us);

    bool failed = false;
    for (int i = 0; i < 6000 && !failed; ++i) {
        flood(); // keep the peer's ACK enqueue path saturated
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        failed = cap_c.text_fails >= 1;
    }
    assert(failed);
    // The peer still received the message exactly once (duplicates deduplicated), but its
    // ACKs never made it back, so the sender reported a bounded-retry failure.
    assert(cap_r.texts.size() == 1 && cap_r.texts[0] == msg);
    assert(cap_c.text_acks == 0);
    std::printf("  [PASS] ARQ text: unacknowledged message reported as failed after bounded retransmissions\n");
}

// Duplicate cells of an already-delivered message are never re-delivered, but the ACK is
// re-sent so a sender that lost the original ACK can still complete.
void test_arq_duplicate_handling() {
    RxCapture cap{};
    G992Config cfg{};
    G992Modem m;
    m.init(cfg, on_host_rx, &cap);

    auto make_cell = [](const uint8_t* pay, uint8_t out[kAtmCellBytes]) {
        atm_make_cell(kUserVpi, kUserVci, 0, false, pay, out);
    };
    uint8_t cell[kAtmCellBytes];
    uint8_t drained[kAtmPayloadBytes];

    // A 64-byte message is two fragments: 42 + 22 bytes.
    std::string msg(64, 'q');
    for (size_t i = 0; i < msg.size(); ++i) msg[i] = static_cast<char>('0' + (i % 10));
    uint8_t pay0[kAtmPayloadBytes] = {}, pay1[kAtmPayloadBytes] = {};
    pay0[0] = static_cast<uint8_t>(AtmUserTag::Text);
    pay0[1] = 21; pay0[2] = 0;      // seq 21, fragment 0
    pay0[3] = 42; pay0[4] = 2;
    std::memcpy(pay0 + 5, msg.data(), 42);
    const uint16_t wire_seq1 = static_cast<uint16_t>(21 | (1 << 9));
    pay1[0] = static_cast<uint8_t>(AtmUserTag::Text);
    pay1[1] = static_cast<uint8_t>(wire_seq1 & 0xFFu);
    pay1[2] = static_cast<uint8_t>(wire_seq1 >> 8);
    pay1[3] = 22; pay1[4] = 2;
    std::memcpy(pay1 + 5, msg.data() + 42, 22);

    make_cell(pay0, cell);
    m.handle_rx_atm_cell(cell);
    assert(cap.texts.empty()); // fragment 0 alone must not deliver
    make_cell(pay1, cell);
    m.handle_rx_atm_cell(cell);
    assert(cap.texts.size() == 1 && cap.texts[0] == msg);
    assert(m.pending_user_cells() == 1); // one ACK cell queued
    assert(m.take_user_cell(drained));
    assert(drained[0] == static_cast<uint8_t>(AtmUserTag::TextAck));
    assert(drained[1] == 21 && drained[2] == 0);
    assert(!m.take_user_cell(drained));

    // Full retransmission of the delivered message: no second delivery, ACK re-sent.
    make_cell(pay0, cell);
    m.handle_rx_atm_cell(cell);
    make_cell(pay1, cell);
    m.handle_rx_atm_cell(cell);
    assert(cap.texts.size() == 1);
    assert(m.pending_user_cells() == 2);
    assert(m.take_user_cell(drained) && m.take_user_cell(drained));
    assert(!m.take_user_cell(drained));

    // Out-of-order fragments are dropped until the message restarts at fragment 0.
    uint8_t pay_o0[kAtmPayloadBytes] = {}, pay_o1[kAtmPayloadBytes] = {};
    const uint16_t seq_o = 22;
    const uint16_t wire_o1 = static_cast<uint16_t>(seq_o | (1 << 9));
    pay_o0[0] = static_cast<uint8_t>(AtmUserTag::Text);
    pay_o0[1] = static_cast<uint8_t>(seq_o & 0xFFu);
    pay_o0[2] = 0;
    pay_o0[3] = 42; pay_o0[4] = 2;
    std::memcpy(pay_o0 + 5, msg.data(), 42);
    pay_o1[0] = static_cast<uint8_t>(AtmUserTag::Text);
    pay_o1[1] = static_cast<uint8_t>(wire_o1 & 0xFFu);
    pay_o1[2] = static_cast<uint8_t>(wire_o1 >> 8);
    pay_o1[3] = 22; pay_o1[4] = 2;
    std::memcpy(pay_o1 + 5, msg.data() + 42, 22);
    make_cell(pay_o1, cell);
    m.handle_rx_atm_cell(cell); // fragment 1 first: dropped
    assert(cap.texts.size() == 1 && m.pending_user_cells() == 0);
    make_cell(pay_o0, cell);
    m.handle_rx_atm_cell(cell);
    make_cell(pay_o1, cell);
    m.handle_rx_atm_cell(cell);
    assert(cap.texts.size() == 2 && cap.texts[1] == msg);
    assert(m.pending_user_cells() == 1);

    // A single-cell message (<= 42 bytes) delivers immediately and is ACKed.
    uint8_t pay_s[kAtmPayloadBytes] = {};
    pay_s[0] = static_cast<uint8_t>(AtmUserTag::Text);
    pay_s[1] = 23; pay_s[2] = 0;
    pay_s[3] = 9; pay_s[4] = 1;
    std::memcpy(pay_s + 5, "short-msg", 9);
    make_cell(pay_s, cell);
    m.handle_rx_atm_cell(cell);
    assert(cap.texts.size() == 3 && cap.texts[2] == "short-msg");
    assert(m.pending_user_cells() == 2);
    std::printf("  [PASS] ARQ text: duplicate/out-of-order cells deduplicated, completed messages ACKed\n");
}

// The bandwidth test must report progress and a terminal result to both consoles, carry
// bulk in both directions (full-duplex), and stop cleanly on request.
void test_speedtest_full_duplex() {
    RxCapture cap_c{}, cap_r{};
    G992Config cfg_c{}, cfg_r{};
    cfg_c.is_atu_c = true;
    cfg_r.is_atu_c = false;
    cfg_c.speedtest_duration_us = 250000; // shortened for simulation
    cfg_r.speedtest_duration_us = 250000;
    G992Modem c, r;
    c.init(cfg_c, on_host_rx, &cap_c);
    r.init(cfg_r, on_host_rx, &cap_r);
    FddWire wire;
    uint64_t sim_us = bring_up_showtime(c, r, wire);

    uint8_t start[2] = {static_cast<uint8_t>(BleMsgType::SpeedTest), 1};
    c.on_host_tx_write(start, sizeof(start), sim_us);

    SpeedTestState c_final = SpeedTestState::Running, r_final = SpeedTestState::Running;
    uint32_t c_tx = 0, c_rx = 0, c_bps = 0, c_rx_bps = 0;
    bool c_started = false, r_started = false;
    bool done = false;
    for (int i = 0; i < 4000 && !done; ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        for (const auto& st : cap_c.speedtests) {
            if (std::get<0>(st) == SpeedTestState::Running) c_started = true;
            else {
                c_final = std::get<0>(st);
                c_tx = std::get<1>(st);
                c_rx = std::get<2>(st);
            }
        }
        for (const auto& st : cap_r.speedtests) {
            if (std::get<0>(st) == SpeedTestState::Running) r_started = true;
            else r_final = std::get<0>(st);
        }
        done = (c_final != SpeedTestState::Running) && (r_final != SpeedTestState::Running);
    }
    assert(c_started && r_started);          // initiator ACK + peer participation
    assert(c_final == SpeedTestState::Complete && r_final == SpeedTestState::Complete);
    assert(c_tx > 0 && c_rx > 0);            // bulk flowed in both directions
    assert(c_tx + c_rx > 0);
    std::printf("  [PASS] Bandwidth test: 12 s-style run reported Complete to both consoles (TX %u B, RX %u B)\n",
                c_tx, c_rx);

    // A stopped test reports Stopped and the peer follows via the SpeedCtl cell.
    cap_c.speedtests.clear();
    cap_r.speedtests.clear();
    uint8_t start2[2] = {static_cast<uint8_t>(BleMsgType::SpeedTest), 1};
    c.on_host_tx_write(start2, sizeof(start2), sim_us);
    for (int i = 0; i < 200; ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
    }
    uint8_t stop[2] = {static_cast<uint8_t>(BleMsgType::SpeedTest), 0};
    c.on_host_tx_write(stop, sizeof(stop), sim_us);
    c.tick(sim_us);
    bool c_stopped = false;
    for (int i = 0; i < 400 && !c_stopped; ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        for (const auto& st : cap_c.speedtests) {
            if (std::get<0>(st) == SpeedTestState::Stopped) c_stopped = true;
        }
    }
    assert(c_stopped);
    // The peer's Running test ends when it receives the SpeedCtl(stop) cell.
    bool r_stopped = false;
    for (int i = 0; i < 400 && !r_stopped; ++i) {
        wire.step(c, r);
        sim_us += 246;
        c.tick(sim_us);
        r.tick(sim_us);
        for (const auto& st : cap_r.speedtests) {
            if (std::get<0>(st) == SpeedTestState::Stopped) r_stopped = true;
        }
    }
    assert(r_stopped);
    std::printf("  [PASS] Bandwidth test: stop command reports Stopped locally and on the peer\n");
}

// set_config must retrain automatically when the target margin or bits-per-tone cap
// changes, because G.992.2 only applies them during initialization. Unrelated settings
// (e.g. the bandwidth-test duration knob) must not drop a live Showtime link.
void test_profile_change_retrains() {
    RxCapture cap_c{}, cap_r{};
    G992Config cfg_c{}, cfg_r{};
    cfg_c.is_atu_c = true;
    cfg_r.is_atu_c = false;
    G992Modem c, r;
    c.init(cfg_c, on_host_rx, &cap_c);
    r.init(cfg_r, on_host_rx, &cap_r);
    FddWire wire;
    uint64_t sim_us = bring_up_showtime(c, r, wire);
    assert(c.is_showtime() && r.is_showtime());

    // An unrelated setting must not reset a live link.
    auto cfg = c.config();
    cfg.speedtest_duration_us = 500000;
    c.set_config(cfg);
    assert(c.is_showtime());

    // A margin change forces a fresh G.994.1 handshake instead of silently keeping the
    // old profile until some unrelated retrain.
    cfg.target_snr_margin_db = 9;
    c.set_config(cfg);
    assert(c.config().target_snr_margin_db == 9);
    assert(!c.is_showtime() && c.state() == InitState::G994_Handshake);

    // Same for the bits-per-tone cap.
    auto cfg2 = c.config();
    cfg2.max_bits_per_tone = 4;
    c.set_config(cfg2);
    assert(c.config().max_bits_per_tone == 4);
    assert(!c.is_showtime() && c.state() == InitState::G994_Handshake);
    std::printf("  [PASS] Profile honesty: margin/modulation changes retrain; unrelated settings do not\n");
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
    test_g994_transaction_a_r_ack1();
    run_e2e_fdd_test(false, "RP2350 ATU-C <-> Full-Rate simulated ATU-R (clean)");
    run_e2e_fdd_test(true,  "RP2350 ATU-C <-> Full-Rate simulated ATU-R (echo+AWGN)");
    run_e2e_414k_test(0, 0.0, "missing allocation", true);
    run_e2e_414k_test(0,  0.0,  "aligned+0ppm");
    run_e2e_414k_test(37, 0.0,  "delayed37+0ppm");
    run_e2e_414k_test(37, 30.0, "delayed37+30ppm");
    run_e2e_414k_test(37, 30.0, "delayed37+30ppm+552k", false, true);
    run_e2e_414k_test(71, -30.0, "delayed71-30ppm");
    test_arq_text_fragmentation();
    test_arq_survives_retrain();
    test_arq_bounded_retry_textfail();
    test_arq_duplicate_handling();
    test_speedtest_full_duplex();
    test_profile_change_retrains();
    std::printf("All ITU-T G.992.2 tests PASSED!\n");
    return 0;
}

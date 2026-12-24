#include "spldsl/phy_fsk.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/fec.hpp"

#include <algorithm>
#include <cmath>

namespace spldsl {

namespace {



// 8-symbol sync pattern (16 bits) using distinct 4-FSK tones (0..3).
constexpr uint8_t kFskSyncSyms[8] = {0, 3, 1, 2, 3, 0, 2, 1};
constexpr size_t kFskPreambleSyms = 4; // Alternating 0, 3 for DC settling

void append_fsk_symbol(std::vector<uint8_t>& out, uint8_t sym, unsigned& phase) {
    // All four tones have integer Hz frequencies. Accumulate phase in
    // cycles scaled by the sample rate to avoid a sine call per sample.
    const unsigned step = static_cast<unsigned>(PhyFsk4::kToneFreqs[sym & 3u]);
    for (size_t i = 0; i < PhyFsk4::kSamplesPerSymbol; ++i) {
        out.push_back(phase < kSampleRateHz / 2);
        phase += step;
        if (phase >= kSampleRateHz) phase -= kSampleRateHz;
    }
}

uint8_t detect_symbol(const float* seg, size_t n, float& out_best_pwr, float& out_other_pwr) {
    float p[4];
    for (int t = 0; t < 4; ++t) {
        p[t] = goertzel_power(seg, n, PhyFsk4::kToneFreqs[t]);
    }
    uint8_t best = 0;
    for (uint8_t t = 1; t < 4; ++t) {
        if (p[t] > p[best]) best = t;
    }
    out_best_pwr = p[best];
    float sum_other = 0.0f;
    for (int t = 0; t < 4; ++t) {
        if (t != best) sum_other += p[t];
    }
    out_other_pwr = sum_other / 3.0f;
    return best;
}

} // namespace

constexpr float PhyFsk4::kToneFreqs[4];

std::vector<uint8_t> PhyFsk4::modulate(const uint8_t* payload, size_t len) {
    if (len > kMaxFrameBytes) len = kMaxFrameBytes;

    std::vector<uint8_t> frame;
    frame.reserve(len + 3);
    frame.push_back(static_cast<uint8_t>(len));
    frame.insert(frame.end(), payload, payload + len);
    uint16_t crc = crc16_ccitt(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFFu));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));

    std::vector<uint8_t> coded_bits = fec_encode_bits(frame.data(), frame.size());

    // Pack bits into 2-bit symbols (MSB first).
    std::vector<uint8_t> data_syms;
    data_syms.reserve((coded_bits.size() + 1) / 2);
    for (size_t i = 0; i < coded_bits.size(); i += 2) {
        uint8_t b0 = coded_bits[i];
        uint8_t b1 = (i + 1 < coded_bits.size()) ? coded_bits[i + 1] : 0u;
        data_syms.push_back(static_cast<uint8_t>((b0 << 1) | b1));
    }

    // 3x repeated frame byte length (12 symbols = 24 bits).
    std::vector<uint8_t> len_syms;
    len_syms.reserve(12);
    uint8_t fb = static_cast<uint8_t>(frame.size());
    for (int r = 0; r < 3; ++r) {
        for (int shift = 6; shift >= 0; shift -= 2) {
            len_syms.push_back((fb >> shift) & 3u);
        }
    }

    std::vector<uint8_t> out;
    out.reserve((kFskPreambleSyms + 8 + len_syms.size() + data_syms.size()) * kSamplesPerSymbol);
    unsigned phase = 0;

    for (size_t i = 0; i < kFskPreambleSyms; ++i) {
        append_fsk_symbol(out, (i & 1u) ? 3u : 0u, phase);
    }
    for (uint8_t s : kFskSyncSyms) {
        append_fsk_symbol(out, s, phase);
    }
    for (uint8_t s : len_syms) {
        append_fsk_symbol(out, s, phase);
    }
    for (uint8_t s : data_syms) {
        append_fsk_symbol(out, s, phase);
    }
    return out;
}

PhyRxResult PhyFsk4::demodulate(const float* samples, size_t count, size_t max_sync_offset) {
    PhyRxResult res;
    res.tier = PhyTier::Tier2_Fsk4;

    const size_t sync_samples = 8 * kSamplesPerSymbol;
    if (count < sync_samples + 12 * kSamplesPerSymbol) return res;

    // 1. Coarse + fine sliding sync search (step 4 samples, early-exit after first 2 symbols).
    float best_score = 0.0f;
    size_t best_offset = 0;
    const size_t max_start = std::min(max_sync_offset, count - sync_samples - 12 * kSamplesPerSymbol);

    for (size_t off = 0; off <= max_start; off += 4) {
        float p_best = 0.0f, p_other = 0.0f;
        uint8_t d0 = detect_symbol(samples + off, kSamplesPerSymbol, p_best, p_other);
        uint8_t d1 = detect_symbol(samples + off + kSamplesPerSymbol, kSamplesPerSymbol, p_best, p_other);
        if (d0 != kFskSyncSyms[0] && d1 != kFskSyncSyms[1]) continue;

        float score = 0.0f;
        int matches = 0;
        for (size_t s = 0; s < 8; ++s) {
            uint8_t det = detect_symbol(samples + off + s * kSamplesPerSymbol, kSamplesPerSymbol, p_best, p_other);
            if (det == kFskSyncSyms[s]) {
                ++matches;
                score += p_best / (p_other + 1e-6f);
            }
        }
        if (matches >= 7 && score > best_score) {
            best_score = score;
            best_offset = off;
        }
    }

    if (best_score <= 0.0f) return res;

    // Refine +/- 4 samples around best_offset.
    size_t refine_lo = (best_offset >= 4) ? (best_offset - 4) : 0;
    size_t refine_hi = std::min(max_start, best_offset + 4);
    for (size_t off = refine_lo; off <= refine_hi; ++off) {
        float score = 0.0f;
        int matches = 0;
        for (size_t s = 0; s < 8; ++s) {
            float p_best = 0.0f, p_other = 0.0f;
            uint8_t det = detect_symbol(samples + off + s * kSamplesPerSymbol, kSamplesPerSymbol, p_best, p_other);
            if (det == kFskSyncSyms[s]) {
                ++matches;
                score += p_best / (p_other + 1e-6f);
            }
        }
        if (matches >= 7 && score > best_score) {
            best_score = score;
            best_offset = off;
        }
    }

    size_t pos = best_offset + sync_samples;

    // 2. Decode 3x repeated frame byte count.
    uint8_t len_copies[3] = {0, 0, 0};
    for (int r = 0; r < 3; ++r) {
        uint8_t v = 0;
        for (int k = 0; k < 4; ++k) {
            float pb = 0.0f, po = 0.0f;
            uint8_t sym = detect_symbol(samples + pos, kSamplesPerSymbol, pb, po);
            v = static_cast<uint8_t>((v << 2) | sym);
            pos += kSamplesPerSymbol;
        }
        len_copies[r] = v;
    }
    // Each copy may have a different damaged bit.
    uint8_t frame_bytes = (len_copies[0] & len_copies[1]) |
                          (len_copies[0] & len_copies[2]) |
                          (len_copies[1] & len_copies[2]);

    if (frame_bytes < 3 || frame_bytes > kMaxFrameBytes + 3) return res;

    const size_t expected_coded_bits = (static_cast<size_t>(frame_bytes) * 8 + 6) * 2;
    const size_t expected_syms = (expected_coded_bits + 1) / 2;
    if (pos + expected_syms * kSamplesPerSymbol > count) return res;

    // 3. Demodulate payload symbols + collect average tone energies for diagnostics.
    std::vector<uint8_t> coded_bits;
    coded_bits.reserve(expected_syms * 2);
    double sum_sig_pwr = 0.0;
    double sum_noise_pwr = 0.0;
    float tone_avg[4] = {0, 0, 0, 0};

    for (size_t s = 0; s < expected_syms; ++s) {
        const float* seg = samples + pos + s * kSamplesPerSymbol;
        float p_best = 0.0f, p_other = 0.0f;
        uint8_t sym = detect_symbol(seg, kSamplesPerSymbol, p_best, p_other);
        coded_bits.push_back((sym >> 1) & 1u);
        coded_bits.push_back(sym & 1u);
        sum_sig_pwr += static_cast<double>(p_best);
        sum_noise_pwr += static_cast<double>(p_other);
        tone_avg[sym] += p_best;
    }

    // Store 4-FSK diagnostic energy profile in eye_or_diag (4 blocks of 16 samples).
    float max_tone = std::max({tone_avg[0], tone_avg[1], tone_avg[2], tone_avg[3], 1e-6f});
    for (int t = 0; t < 4; ++t) {
        int8_t level = static_cast<int8_t>(std::clamp((tone_avg[t] / max_tone) * 120.0f, 0.0f, 127.0f));
        for (int k = 0; k < 16; ++k) {
            res.eye_or_diag[t * 16 + k] = level;
        }
    }

    // 4. Viterbi FEC + CRC check.
    uint32_t corrected = 0;
    std::vector<uint8_t> frame = fec_decode_bits(coded_bits.data(), expected_coded_bits, frame_bytes, &corrected);
    if (frame.size() != frame_bytes) return res;

    uint16_t rx_crc = static_cast<uint16_t>(frame[frame_bytes - 2]) |
                      (static_cast<uint16_t>(frame[frame_bytes - 1]) << 8);
    if (rx_crc != crc16_ccitt(frame.data(), frame_bytes - 2)) return res;

    uint8_t payload_len = frame[0];
    if (static_cast<size_t>(payload_len) + 3 != frame_bytes) return res;

    res.valid = true;
    res.payload.assign(frame.begin() + 1, frame.begin() + 1 + payload_len);
    res.fec_corrected = corrected;
    float tone_snr_db = 10.0f * std::log10(static_cast<float>(sum_sig_pwr / (sum_noise_pwr + 1e-7)));
    res.snr_db = tone_snr_db;
    return res;
}

} // namespace spldsl

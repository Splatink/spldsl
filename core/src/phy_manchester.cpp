#include "spldsl/phy_manchester.hpp"
#include "spldsl/fec.hpp"

#include <algorithm>
#include <cmath>

namespace spldsl {

namespace {

// 16-bit sync word with sharp autocorrelation peak.
constexpr uint16_t kSyncWord = 0xD391;
constexpr size_t kPreambleBits = 32; // 4.0 ms alternating 0/1 preamble for reliable edge-trigger + DC settling

// Manchester encoding of a single bit (IEEE 802.3 convention: 0 -> [1, 0], 1 -> [0, 1]).
// Always has a mid-bit transition, strictly DC-balanced, and polarity-resolved via sync word.
void append_manchester_bit(std::vector<uint8_t>& out, uint8_t bit) {
    uint8_t first = bit ? 0u : 1u;
    uint8_t second = bit ? 1u : 0u;
    for (size_t i = 0; i < PhyManchester::kSamplesPerHalfBit; ++i) out.push_back(first);
    for (size_t i = 0; i < PhyManchester::kSamplesPerHalfBit; ++i) out.push_back(second);
}

// Build reference template of the 16-bit sync word (+1 / -1 floats) for matched-filter correlation.
std::vector<float> build_sync_template() {
    std::vector<float> tmpl;
    tmpl.reserve(16 * PhyManchester::kSamplesPerBit);
    for (int b = 15; b >= 0; --b) {
        uint8_t bit = (kSyncWord >> b) & 1u;
        float first = bit ? -1.0f : 1.0f;
        float second = bit ? 1.0f : -1.0f;
        for (size_t i = 0; i < PhyManchester::kSamplesPerHalfBit; ++i) tmpl.push_back(first);
        for (size_t i = 0; i < PhyManchester::kSamplesPerHalfBit; ++i) tmpl.push_back(second);
    }
    return tmpl;
}

} // namespace

std::vector<uint8_t> PhyManchester::modulate(const uint8_t* payload, size_t len) {
    if (len > kMaxFrameBytes) len = kMaxFrameBytes;

    // Frame: [len_byte][payload...][crc_lo][crc_hi]
    std::vector<uint8_t> frame;
    frame.reserve(len + 3);
    frame.push_back(static_cast<uint8_t>(len));
    frame.insert(frame.end(), payload, payload + len);
    uint16_t crc = crc16_ccitt(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFFu));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));

    // Encode header length byte separately (repeated 3x for ultra-reliable length recovery)
    // and FEC-encode the full frame.
    std::vector<uint8_t> coded_bits = fec_encode_bits(frame.data(), frame.size());

    std::vector<uint8_t> samples;
    samples.reserve((kPreambleBits + 16 + 24 + coded_bits.size()) * kSamplesPerBit);

    // 1. Alternating preamble for DC blocker settling & AGC.
    for (size_t i = 0; i < kPreambleBits; ++i) {
        append_manchester_bit(samples, static_cast<uint8_t>(i & 1u));
    }
    // 2. 16-bit sync word.
    for (int b = 15; b >= 0; --b) {
        append_manchester_bit(samples, (kSyncWord >> b) & 1u);
    }
    // 3. 8-bit frame byte count repeated 3x (majority voted at RX).
    uint8_t total_frame_bytes = static_cast<uint8_t>(frame.size());
    for (int r = 0; r < 3; ++r) {
        for (int b = 7; b >= 0; --b) {
            append_manchester_bit(samples, (total_frame_bytes >> b) & 1u);
        }
    }
    // 4. FEC-coded payload + CRC bits.
    for (uint8_t bit : coded_bits) {
        append_manchester_bit(samples, bit);
    }
    return samples;
}

PhyRxResult PhyManchester::demodulate(const float* samples, size_t count, size_t max_sync_offset) {
    PhyRxResult res;
    res.tier = PhyTier::Tier3_Manchester;

    const std::vector<float> sync_tmpl = build_sync_template();
    const size_t tmpl_len = sync_tmpl.size();
    if (count < tmpl_len + 24 * kSamplesPerBit) return res;

    // 1. Correlate against sync word to find exact frame start & polarity.
    float best_corr = 0.0f;
    size_t best_idx = 0;
    float best_polarity = 1.0f;
    float best_energy = 1e-6f;

    const size_t search_limit = std::min(max_sync_offset, count - tmpl_len - 24 * kSamplesPerBit);
    auto eval_sync = [&](size_t i) {
        float dot = 0.0f;
        float energy = 1e-6f;
        for (size_t j = 0; j < tmpl_len; ++j) {
            dot += samples[i + j] * sync_tmpl[j];
            energy += samples[i + j] * samples[i + j];
        }
        float norm_corr = std::fabs(dot) / std::sqrt(energy * static_cast<float>(tmpl_len));
        if (norm_corr > best_corr) {
            best_corr = norm_corr;
            best_idx = i;
            best_polarity = (dot >= 0.0f) ? 1.0f : -1.0f;
            best_energy = energy / static_cast<float>(tmpl_len);
        }
    };

    // Search every sample index (even AND odd) — critical for kSamplesPerHalfBit=2!
    for (size_t i = 0; i <= search_limit; ++i) {
        eval_sync(i);
    }

    if (best_corr < 0.55f) return res;

    // 2. Refine sync position to 0.25-sample fractional accuracy so arbitrary TX/RX clock phase
    // never lands on a sharp transition edge!
    auto sample_interp = [&](double p) -> float {
        if (p < 0.0) return 0.0f;
        size_t i0 = static_cast<size_t>(p);
        if (i0 + 1 >= count) return samples[count - 1];
        float frac = static_cast<float>(p - static_cast<double>(i0));
        return samples[i0] * (1.0f - frac) + samples[i0 + 1] * frac;
    };

    double best_pos = static_cast<double>(best_idx);
    for (int q = -4; q <= 4; ++q) {
        double cand_pos = static_cast<double>(best_idx) + static_cast<double>(q) * 0.25;
        if (cand_pos < 0.0 || cand_pos + static_cast<double>(tmpl_len) >= static_cast<double>(count)) continue;
        float dot = 0.0f;
        float energy = 1e-6f;
        for (size_t j = 0; j < tmpl_len; ++j) {
            float s = sample_interp(cand_pos + static_cast<double>(j));
            dot += s * sync_tmpl[j];
            energy += s * s;
        }
        float norm_corr = std::fabs(dot) / std::sqrt(energy * static_cast<float>(tmpl_len));
        if (norm_corr > best_corr) {
            best_corr = norm_corr;
            best_pos = cand_pos;
            best_polarity = (dot >= 0.0f) ? 1.0f : -1.0f;
            best_energy = energy / static_cast<float>(tmpl_len);
        }
    }

    double pos = best_pos + static_cast<double>(tmpl_len);
    double spb = static_cast<double>(kSamplesPerBit);
    double half = spb * 0.5;

    double sum_sig = 0.0;
    double sum_err = 0.0;
    size_t n_bits_meas = 0;
    double drift_accum = 0.0;

    auto read_bit = [&]() -> uint8_t {
        // Sample cleanly at the interior of each half-bit (avoiding sharp transition edges).
        float h1 = 0.5f * (sample_interp(pos + 0.35) + sample_interp(pos + 1.15)) * best_polarity;
        float h2 = 0.5f * (sample_interp(pos + half + 0.35) + sample_interp(pos + half + 1.15)) * best_polarity;

        // Bit 1 has h2 > h1; Bit 0 has h1 > h2.
        float diff = h2 - h1;
        uint8_t bit = (diff > 0.0f) ? 1u : 0u;

        // Gentle early-late timing nudge around mid-bit transition (tracks up to +/-3750 ppm without slipping).
        float mid_val = sample_interp(pos + half - 0.5) * best_polarity;
        float slope_sign = bit ? 1.0f : -1.0f;
        double nudge = std::clamp(static_cast<double>(-mid_val * slope_sign) * 0.008, -0.015, 0.015);
        pos += spb + nudge;
        drift_accum += nudge;

        // Track SNR via |diff|/2 vs ideal amplitude.
        float amp = std::fabs(diff) * 0.5f;
        float expected_amp = std::sqrt(best_energy);
        float err = amp - expected_amp;
        sum_sig += static_cast<double>(expected_amp * expected_amp);
        sum_err += static_cast<double>(err * err);
        ++n_bits_meas;
        return bit;
    };

    // 3. Decode 3x repeated frame byte length with majority vote.
    uint8_t len_copies[3] = {0, 0, 0};
    for (int r = 0; r < 3; ++r) {
        uint8_t v = 0;
        for (int b = 7; b >= 0; --b) {
            v = static_cast<uint8_t>((v << 1) | read_bit());
        }
        len_copies[r] = v;
    }
    // Each copy may have a different damaged bit.
    uint8_t frame_bytes = (len_copies[0] & len_copies[1]) |
                          (len_copies[0] & len_copies[2]) |
                          (len_copies[1] & len_copies[2]);

    if (frame_bytes < 3 || frame_bytes > kMaxFrameBytes + 3) return res;

    const size_t expected_coded_bits = (static_cast<size_t>(frame_bytes) * 8 + 6) * 2;
    if (pos + static_cast<double>(expected_coded_bits) * spb > static_cast<double>(count) + 4.0) {
        return res;
    }

    // 4. Capture Eye Diagram slice (64 samples aligned to bit boundaries).
    size_t eye_start = static_cast<size_t>(pos);
    float peak = std::sqrt(best_energy) * 1.5f + 1e-4f;
    for (size_t i = 0; i < kEyeSamples; ++i) {
        float s = (eye_start + i < count) ? (samples[eye_start + i] * best_polarity / peak) : 0.0f;
        res.eye_or_diag[i] = static_cast<int8_t>(std::clamp(s * 100.0f, -127.0f, 127.0f));
    }

    // 5. Demodulate coded bits & run Viterbi FEC.
    std::vector<uint8_t> coded_bits(expected_coded_bits);
    for (size_t i = 0; i < expected_coded_bits; ++i) {
        coded_bits[i] = read_bit();
    }

    uint32_t corrected = 0;
    std::vector<uint8_t> frame = fec_decode_bits(coded_bits.data(), coded_bits.size(), frame_bytes, &corrected);
    if (frame.size() != frame_bytes) return res;

    // 6. Verify CRC-16.
    uint16_t rx_crc = static_cast<uint16_t>(frame[frame_bytes - 2]) |
                      (static_cast<uint16_t>(frame[frame_bytes - 1]) << 8);
    uint16_t calc_crc = crc16_ccitt(frame.data(), frame_bytes - 2);
    if (rx_crc != calc_crc) return res;

    uint8_t payload_len = frame[0];
    if (static_cast<size_t>(payload_len) + 3 != frame_bytes) return res;

    res.valid = true;
    res.payload.assign(frame.begin() + 1, frame.begin() + 1 + payload_len);
    res.fec_corrected = corrected;

    // Compute SNR (dB) combining correlation quality & bit amplitude variance.
    float snr_lin = static_cast<float>(sum_sig / (sum_err + 1e-6));
    float corr_snr = (best_corr * best_corr) / std::max(1.0f - best_corr * best_corr, 1e-4f);
    res.snr_db = 10.0f * std::log10(std::min(snr_lin, corr_snr * 4.0f) + 1e-3f);
    if (n_bits_meas > 0) {
        res.clock_drift_ppm = static_cast<float>((drift_accum / (static_cast<double>(n_bits_meas) * spb)) * 1e6);
    }
    return res;
}

} // namespace spldsl

#include "spldsl/phy_dsss.hpp"
#include "spldsl/fec.hpp"

#include <algorithm>
#include <cmath>

namespace spldsl {

namespace {

// 15-chip maximal-length PN sequence (bipolar +/-1) with near-ideal autocorrelation (-1 off-peak, +15 peak).
constexpr int8_t kPnSeq[15] = {1, -1, 1, 1, 1, 1, -1, -1, -1, 1, -1, -1, 1, 1, -1};

// 16-bit sync word spread with the PN sequence (16 * 15 = 240 chips = 240 samples -> +23.8 dB sync gain!).
constexpr uint16_t kDsssSyncWord = 0xB4D3;

void append_dsss_bit(std::vector<uint8_t>& out, uint8_t bit) {
    int8_t sign = bit ? 1 : -1;
    for (size_t c = 0; c < PhyDsss::kChipsPerBit; ++c) {
        uint8_t level = (kPnSeq[c] * sign > 0) ? 1u : 0u;
        for (size_t k = 0; k < PhyDsss::kSamplesPerChip; ++k) {
            out.push_back(level);
        }
    }
}

std::vector<float> build_dsss_sync_template() {
    std::vector<float> tmpl;
    tmpl.reserve(16 * PhyDsss::kSamplesPerBit);
    for (int b = 15; b >= 0; --b) {
        float sign = ((kDsssSyncWord >> b) & 1u) ? 1.0f : -1.0f;
        for (size_t c = 0; c < PhyDsss::kChipsPerBit; ++c) {
            float val = static_cast<float>(kPnSeq[c]) * sign;
            for (size_t k = 0; k < PhyDsss::kSamplesPerChip; ++k) {
                tmpl.push_back(val);
            }
        }
    }
    return tmpl;
}

} // namespace

std::vector<uint8_t> PhyDsss::modulate(const uint8_t* payload, size_t len) {
    // Keep survival bursts bounded so they fit inside kMaxBurstSamples.
    constexpr size_t kMaxSurvivalPayload = 16;
    if (len > kMaxSurvivalPayload) len = kMaxSurvivalPayload;

    std::vector<uint8_t> frame;
    frame.reserve(len + 3);
    frame.push_back(static_cast<uint8_t>(len));
    frame.insert(frame.end(), payload, payload + len);
    uint16_t crc = crc16_ccitt(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFFu));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));

    std::vector<uint8_t> coded_bits = fec_encode_bits(frame.data(), frame.size());

    std::vector<uint8_t> out;
    out.reserve((2 + 16 + 24 + coded_bits.size()) * kSamplesPerBit);

    // 2 training bits for DC settling.
    append_dsss_bit(out, 1);
    append_dsss_bit(out, 0);

    // 16-bit sync word.
    for (int b = 15; b >= 0; --b) {
        append_dsss_bit(out, (kDsssSyncWord >> b) & 1u);
    }

    // 8-bit frame byte count repeated 3x (majority voted at RX for sub-0 dB survival).
    uint8_t fb = static_cast<uint8_t>(frame.size());
    for (int r = 0; r < 3; ++r) {
        for (int b = 7; b >= 0; --b) {
            append_dsss_bit(out, (fb >> b) & 1u);
        }
    }

    // FEC-coded bits.
    for (uint8_t bit : coded_bits) {
        append_dsss_bit(out, bit);
    }
    return out;
}

PhyRxResult PhyDsss::demodulate(const float* samples, size_t count, size_t max_sync_offset) {
    PhyRxResult res;
    res.tier = PhyTier::Tier1_Dsss;

    const std::vector<float> tmpl = build_dsss_sync_template();
    const size_t tmpl_len = tmpl.size();
    if (count < tmpl_len + 24 * kSamplesPerBit) return res;

    // 0. Soft-clip impulse spikes (electric fence / static) at 2x RMS and apply
    // a 2-tap RC matched filter to recover energy smeared into the next sample.
    double total_sq = 0.0;
    for (size_t i = 0; i < count; ++i) total_sq += static_cast<double>(samples[i]) * samples[i];
    float rms = static_cast<float>(std::sqrt(total_sq / static_cast<double>(count) + 1e-9));
    float clip_lim = 2.0f * rms;
    std::vector<float> clipped(count);
    for (size_t i = 0; i < count; ++i) {
        float c0 = std::clamp(samples[i], -clip_lim, clip_lim);
        float c1 = (i + 1 < count) ? std::clamp(samples[i + 1], -clip_lim, clip_lim) : 0.0f;
        clipped[i] = 0.72f * c0 + 0.28f * c1;
    }

    // 1. Sliding matched-filter correlation against the 120-chip sync preamble.
    float best_norm = 0.0f;
    size_t best_idx = 0;
    float best_polarity = 1.0f;
    const size_t max_start = std::min(max_sync_offset, count - tmpl_len - 24 * kSamplesPerBit);

    auto eval_dsss = [&](size_t i) {
        float dot = 0.0f;
        float energy = 1e-6f;
        for (size_t j = 0; j < tmpl_len; ++j) {
            dot += clipped[i + j] * tmpl[j];
            energy += clipped[i + j] * clipped[i + j];
        }
        float norm = std::fabs(dot) / std::sqrt(energy * static_cast<float>(tmpl_len));
        if (norm > best_norm) {
            best_norm = norm;
            best_idx = i;
            best_polarity = (dot >= 0.0f) ? 1.0f : -1.0f;
        }
    };

    // Search every sample index (critical for kSamplesPerChip=1 where peak is 1 sample wide!).
    for (size_t i = 0; i <= max_start; ++i) {
        eval_dsss(i);
    }

    // Because sync is 120 chips, even at -6 dB SNR + RC smearing, normalized correlation exceeds ~0.20.
    if (best_norm < 0.18f) return res;

    // Store correlation peak profile around best_idx into eye_or_diag for nerdy DSSS peak view.
    for (size_t k = 0; k < kEyeSamples; ++k) {
        int offset = static_cast<int>(k) - static_cast<int>(kEyeSamples / 2);
        int idx = static_cast<int>(best_idx) + offset;
        float val = 0.0f;
        if (idx >= 0 && static_cast<size_t>(idx) + tmpl_len <= count) {
            float dot = 0.0f, energy = 1e-6f;
            for (size_t j = 0; j < tmpl_len; ++j) {
                dot += samples[idx + j] * tmpl[j];
                energy += samples[idx + j] * samples[idx + j];
            }
            val = (dot * best_polarity) / std::sqrt(energy * static_cast<float>(tmpl_len));
        }
        res.eye_or_diag[k] = static_cast<int8_t>(std::clamp(val * 120.0f, -127.0f, 127.0f));
    }

    size_t pos = best_idx + tmpl_len;

    auto despread_bit = [&](size_t bit_pos, float& out_corr) -> uint8_t {
        float dot = 0.0f;
        for (size_t c = 0; c < kChipsPerBit; ++c) {
            float chip_sum = 0.0f;
            for (size_t k = 0; k < kSamplesPerChip; ++k) {
                chip_sum += clipped[bit_pos + c * kSamplesPerChip + k];
            }
            dot += chip_sum * static_cast<float>(kPnSeq[c]);
        }
        dot *= best_polarity;
        out_corr = dot;
        return (dot >= 0.0f) ? 1u : 0u;
    };

    // 2. Decode 3x repeated 8-bit frame byte count using soft-combining across all 3 copies!
    uint8_t frame_bytes = 0;
    for (int b = 0; b < 8; ++b) {
        float sum_corr = 0.0f;
        for (int r = 0; r < 3; ++r) {
            float c = 0.0f;
            despread_bit(pos + static_cast<size_t>(r * 8 + b) * kSamplesPerBit, c);
            sum_corr += c;
        }
        frame_bytes = static_cast<uint8_t>((frame_bytes << 1) | (sum_corr >= 0.0f ? 1u : 0u));
    }
    pos += 24 * kSamplesPerBit;

    if (frame_bytes < 3 || frame_bytes > 19) return res;

    const size_t expected_coded_bits = (static_cast<size_t>(frame_bytes) * 8 + 6) * 2;
    if (pos + expected_coded_bits * kSamplesPerBit > count) return res;

    std::vector<float> raw_corrs(expected_coded_bits);
    float max_abs_corr = 1e-6f;
    for (size_t i = 0; i < expected_coded_bits; ++i) {
        float c = 0.0f;
        despread_bit(pos + i * kSamplesPerBit, c);
        raw_corrs[i] = c;
        if (std::fabs(c) > max_abs_corr) max_abs_corr = std::fabs(c);
    }

    std::vector<int8_t> soft_bits(expected_coded_bits);
    for (size_t i = 0; i < expected_coded_bits; ++i) {
        float scaled = (raw_corrs[i] / max_abs_corr) * 127.0f;
        soft_bits[i] = static_cast<int8_t>(std::clamp(scaled, -127.0f, 127.0f));
    }

    uint32_t corrected = 0;
    std::vector<uint8_t> frame = fec_decode_soft(soft_bits.data(), soft_bits.size(), frame_bytes, &corrected);
    if (frame.size() != frame_bytes) return res;

    uint16_t rx_crc = static_cast<uint16_t>(frame[frame_bytes - 2]) |
                      (static_cast<uint16_t>(frame[frame_bytes - 1]) << 8);
    if (rx_crc != crc16_ccitt(frame.data(), frame_bytes - 2)) return res;

    uint8_t payload_len = frame[0];
    if (static_cast<size_t>(payload_len) + 3 != frame_bytes) return res;

    res.valid = true;
    res.payload.assign(frame.begin() + 1, frame.begin() + 1 + payload_len);
    res.fec_corrected = corrected;

    // Convert normalized correlation r into channel SNR estimate: SNR = r^2 / (1 - r^2).
    float r2 = best_norm * best_norm;
    float snr_lin = r2 / std::max(1.0f - r2, 1e-4f);
    res.snr_db = 10.0f * std::log10(snr_lin + 1e-4f);
    return res;
}

} // namespace spldsl

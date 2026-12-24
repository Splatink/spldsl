#include "spldsl/fec.hpp"

#include <algorithm>
#include <array>
#include <limits>

namespace spldsl {

namespace {

// K=7, Rate-1/2 industry-standard convolutional polynomials (octal 171 and 133).
constexpr uint8_t kPoly0 = 0x79; // 0b1111001
constexpr uint8_t kPoly1 = 0x5B; // 0b1011011
constexpr size_t kNumStates = 64; // 2^(K-1)
constexpr size_t kInterleaveCols = 8;

inline uint8_t parity7(uint8_t x) {
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1u;
}

std::vector<uint8_t> interleave(const std::vector<uint8_t>& in) {
    const size_t n = in.size();
    const size_t rows = (n + kInterleaveCols - 1) / kInterleaveCols;
    std::vector<uint8_t> out;
    out.reserve(n);
    for (size_t c = 0; c < kInterleaveCols; ++c) {
        for (size_t r = 0; r < rows; ++r) {
            size_t idx = r * kInterleaveCols + c;
            if (idx < n) out.push_back(in[idx]);
        }
    }
    return out;
}

std::vector<uint8_t> deinterleave(const uint8_t* in, size_t n) {
    const size_t rows = (n + kInterleaveCols - 1) / kInterleaveCols;
    std::vector<uint8_t> out(n, 0);
    size_t pos = 0;
    for (size_t c = 0; c < kInterleaveCols; ++c) {
        for (size_t r = 0; r < rows; ++r) {
            size_t idx = r * kInterleaveCols + c;
            if (idx < n && pos < n) {
                out[idx] = in[pos++];
            }
        }
    }
    return out;
}

} // namespace

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::vector<uint8_t> fec_encode_bits(const uint8_t* bytes, size_t len) {
    const size_t total_in_bits = len * 8 + 6; // +6 tail zero bits to flush trellis
    std::vector<uint8_t> coded;
    coded.reserve(total_in_bits * 2);

    uint8_t state = 0;
    for (size_t i = 0; i < total_in_bits; ++i) {
        uint8_t bit = 0;
        if (i < len * 8) {
            bit = (bytes[i / 8] >> (7 - (i % 8))) & 1u;
        }
        uint8_t reg = static_cast<uint8_t>(((state << 1) | bit) & 0x7Fu);
        coded.push_back(parity7(reg & kPoly0));
        coded.push_back(parity7(reg & kPoly1));
        state = reg & 0x3Fu;
    }

    return interleave(coded);
}

std::vector<uint8_t> fec_decode_bits(const uint8_t* coded_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits) {
    const size_t total_steps = expected_bytes * 8 + 6;
    if (num_coded_bits < total_steps * 2) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return {};
    }

    std::vector<uint8_t> deint = deinterleave(coded_bits, total_steps * 2);

    constexpr uint16_t kInf = 0x7FFF;
    std::array<uint16_t, kNumStates> pm;
    std::array<uint16_t, kNumStates> next_pm;
    pm.fill(kInf);
    pm[0] = 0;

    // Backpointer table: stores predecessor state for each (step, state).
    std::vector<uint8_t> prev_state(total_steps * kNumStates, 0);

    for (size_t t = 0; t < total_steps; ++t) {
        next_pm.fill(kInf);
        const uint8_t r0 = deint[t * 2] & 1u;
        const uint8_t r1 = deint[t * 2 + 1] & 1u;

        for (uint8_t s = 0; s < kNumStates; ++s) {
            if (pm[s] == kInf) continue;
            for (uint8_t bit = 0; bit <= 1; ++bit) {
                uint8_t reg = static_cast<uint8_t>(((s << 1) | bit) & 0x7Fu);
                uint8_t e0 = parity7(reg & kPoly0);
                uint8_t e1 = parity7(reg & kPoly1);
                uint16_t dist = static_cast<uint16_t>((e0 ^ r0) + (e1 ^ r1));
                uint8_t ns = reg & 0x3Fu;
                uint16_t cand = static_cast<uint16_t>(pm[s] + dist);
                if (cand < next_pm[ns]) {
                    next_pm[ns] = cand;
                    prev_state[t * kNumStates + ns] = s;
                }
            }
        }
        pm = next_pm;
    }

    // Trellis was zero-flushed, so trace back from state 0.
    uint8_t cur = 0;
    if (out_corrected_bits) {
        *out_corrected_bits = pm[0];
    }

    std::vector<uint8_t> decoded_bits(total_steps, 0);
    for (size_t t = total_steps; t > 0; --t) {
        size_t idx = t - 1;
        decoded_bits[idx] = cur & 1u;
        cur = prev_state[idx * kNumStates + cur];
    }

    std::vector<uint8_t> out(expected_bytes, 0);
    for (size_t i = 0; i < expected_bytes * 8; ++i) {
        if (decoded_bits[i]) {
            out[i / 8] |= static_cast<uint8_t>(1u << (7 - (i % 8)));
        }
    }
    return out;
}

std::vector<uint8_t> fec_decode_soft(const int8_t* soft_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits) {
    const size_t total_steps = expected_bytes * 8 + 6;
    const size_t total_coded = total_steps * 2;
    if (num_coded_bits < total_coded) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return {};
    }

    // Deinterleave signed soft LLRs.
    const size_t rows = (total_coded + kInterleaveCols - 1) / kInterleaveCols;
    std::vector<int8_t> deint(total_coded, 0);
    size_t pos = 0;
    for (size_t c = 0; c < kInterleaveCols; ++c) {
        for (size_t r = 0; r < rows; ++r) {
            size_t idx = r * kInterleaveCols + c;
            if (idx < total_coded && pos < total_coded) {
                deint[idx] = soft_bits[pos++];
            }
        }
    }

    constexpr int32_t kInf = 0x3FFFFFFF;
    std::array<int32_t, kNumStates> pm;
    std::array<int32_t, kNumStates> next_pm;
    pm.fill(kInf);
    pm[0] = 0;

    std::vector<uint8_t> prev_state(total_steps * kNumStates, 0);

    for (size_t t = 0; t < total_steps; ++t) {
        next_pm.fill(kInf);
        const int32_t s0 = deint[t * 2];
        const int32_t s1 = deint[t * 2 + 1];

        for (uint8_t s = 0; s < kNumStates; ++s) {
            if (pm[s] == kInf) continue;
            for (uint8_t bit = 0; bit <= 1; ++bit) {
                uint8_t reg = static_cast<uint8_t>(((s << 1) | bit) & 0x7Fu);
                int32_t e0 = parity7(reg & kPoly0) ? 127 : -127;
                int32_t e1 = parity7(reg & kPoly1) ? 127 : -127;
                int32_t d0 = e0 - s0;
                int32_t d1 = e1 - s1;
                int32_t dist = (d0 < 0 ? -d0 : d0) + (d1 < 0 ? -d1 : d1);
                uint8_t ns = reg & 0x3Fu;
                int32_t cand = pm[s] + dist;
                if (cand < next_pm[ns]) {
                    next_pm[ns] = cand;
                    prev_state[t * kNumStates + ns] = s;
                }
            }
        }
        pm = next_pm;
    }

    uint8_t cur = 0;
    std::vector<uint8_t> decoded_bits(total_steps, 0);
    for (size_t t = total_steps; t > 0; --t) {
        size_t idx = t - 1;
        decoded_bits[idx] = cur & 1u;
        cur = prev_state[idx * kNumStates + cur];
    }

    if (out_corrected_bits) {
        // Count hard-decision disagreements against re-encoded winning path.
        uint32_t errs = 0;
        uint8_t st = 0;
        for (size_t t = 0; t < total_steps; ++t) {
            uint8_t reg = static_cast<uint8_t>(((st << 1) | decoded_bits[t]) & 0x7Fu);
            uint8_t e0 = parity7(reg & kPoly0);
            uint8_t e1 = parity7(reg & kPoly1);
            if ((deint[t * 2] >= 0 ? 1u : 0u) != e0) ++errs;
            if ((deint[t * 2 + 1] >= 0 ? 1u : 0u) != e1) ++errs;
            st = reg & 0x3Fu;
        }
        *out_corrected_bits = errs;
    }

    std::vector<uint8_t> out(expected_bytes, 0);
    for (size_t i = 0; i < expected_bytes * 8; ++i) {
        if (decoded_bits[i]) {
            out[i / 8] |= static_cast<uint8_t>(1u << (7 - (i % 8)));
        }
    }
    return out;
}

} // namespace spldsl

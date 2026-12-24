#include "spldsl/fec.hpp"
#include "spldsl/config.hpp"

#include <algorithm>
#include <array>

namespace spldsl {

namespace {

// K=5, Rate-1/2 optimal convolutional polynomials (octal 27 and 35, d_free = 7).
// 16 trellis states -> 4-8x faster Viterbi decoding on RP2040/RP2350 with uint16_t traceback!
constexpr uint8_t kPoly0 = 0x17; // 0b10111 (octal 27)
constexpr uint8_t kPoly1 = 0x1D; // 0b11101 (octal 35)
constexpr size_t kTailBits = 4;
constexpr size_t kNumStates = 16; // 2^(K-1)
constexpr size_t kInterleaveCols = 16;

inline uint8_t parity5(uint8_t x) {
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1u;
}

const uint8_t* sym_lut() {
    static uint8_t lut[32];
    static bool init = false;
    if (!init) {
        for (uint8_t reg = 0; reg < 32; ++reg) {
            lut[reg] = static_cast<uint8_t>((parity5(reg & kPoly0) << 1) | parity5(reg & kPoly1));
        }
        init = true;
    }
    return lut;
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

static void SPLDSL_RAM_FUNC(viterbi_trellis_soft)(const int8_t* deint_ptr, size_t steps,
                                                  const uint8_t* lut_ptr, uint16_t* prev_hi_ptr) {
    constexpr int32_t kInf = 0x3FFFFFFF;
    int32_t metrics[2][kNumStates];
    auto* pm = metrics[0];
    auto* next_pm = metrics[1];
    for (size_t s = 0; s < kNumStates; ++s) pm[s] = kInf;
    pm[0] = 0;

    for (size_t t = 0; t < steps; ++t) {
        const int32_t s0 = deint_ptr[t * 2];
        const int32_t s1 = deint_ptr[t * 2 + 1];
        const int32_t bm[4] = {
            (127 + s0) + (127 + s1),
            (127 + s0) + (127 - s1),
            (127 - s0) + (127 + s1),
            (127 - s0) + (127 - s1),
        };
        uint16_t bits = 0;

        // The two predecessors differ in the high bit, which flips both
        // polynomial outputs. Each destination is written exactly once.
        for (size_t ns = 0; ns < kNumStates; ++ns) {
            const size_t lo = ns >> 1;
            const uint8_t sym = lut_ptr[ns];
            const int32_t cost_lo = pm[lo] + bm[sym];
            const int32_t cost_hi = pm[lo + 8] + bm[sym ^ 3u];
            if (cost_hi < cost_lo) bits |= static_cast<uint16_t>(1u << ns);
            next_pm[ns] = std::min(cost_lo, cost_hi);
        }
        prev_hi_ptr[t] = bits;
        std::swap(pm, next_pm);
    }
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

// Standard optimal puncture patterns for K=5 (octal 27, 35) mother code:
// - R1_2 (period 1): c0={1},             c1={1}
// - R2_3 (period 2): c0={1,1},           c1={1,0}
// - R3_4 (period 3): c0={1,1,0},         c1={1,0,1}
// - R5_6 (period 5): c0={1,1,0,1,0},     c1={1,0,1,0,1}
struct PunctureSpec {
    size_t period;
    uint8_t c0_mask; // bit p = keep c0 at step % period == p
    uint8_t c1_mask; // bit p = keep c1 at step % period == p
};

constexpr PunctureSpec puncture_spec(FecRate rate) {
    switch (rate) {
        case FecRate::R2_3: return {2, 0b11,    0b01};    // d_free = 4
        case FecRate::R3_4: return {3, 0b011,   0b101};   // d_free = 4
        case FecRate::R5_6: return {5, 0b10101, 0b01011}; // d_free = 3
        case FecRate::R1_2:
        default:            return {1, 0b1,     0b1};     // d_free = 8
    }
}

size_t fec_coded_bit_count(size_t num_bytes, FecRate rate) {
    const size_t steps = num_bytes * 8 + kTailBits;
    switch (rate) {
        case FecRate::R1_2: return steps * 2;
        case FecRate::R2_3: return steps + ((steps + 1) >> 1);
        case FecRate::R3_4: {
            // Period 3: 4 bits per 3 steps; rem 0->0, 1->2, 2->3
            const size_t full = steps / 3;
            const size_t rem = steps - full * 3;
            return full * 4 + (rem == 0 ? 0 : (rem == 1 ? 2 : 3));
        }
        case FecRate::R5_6: {
            // Period 5: 6 bits per 5 steps; rem 0->0, 1->2, 2->3, 3->4, 4->5
            const size_t full = steps / 5;
            const size_t rem = steps - full * 5;
            return full * 6 + (rem == 0 ? 0 : (rem + 1));
        }
        default: return steps * 2;
    }
}

std::vector<uint8_t> fec_encode_bits(const uint8_t* bytes, size_t len, FecRate rate) {
    const size_t total_in_bits = len * 8 + kTailBits;
    const auto spec = puncture_spec(rate);
    std::vector<uint8_t> coded;
    coded.reserve(fec_coded_bit_count(len, rate));

    const uint8_t* lut = sym_lut();
    uint8_t state = 0;
    size_t p = 0;
    for (size_t i = 0; i < total_in_bits; ++i) {
        uint8_t bit = 0;
        if (i < len * 8) {
            bit = (bytes[i / 8] >> (7 - (i % 8))) & 1u;
        }
        uint8_t reg = static_cast<uint8_t>(((state << 1) | bit) & 0x1Fu);
        uint8_t sym = lut[reg];
        uint8_t c0 = (sym >> 1) & 1u;
        uint8_t c1 = sym & 1u;
        if ((spec.c0_mask >> p) & 1u) coded.push_back(c0);
        if ((spec.c1_mask >> p) & 1u) coded.push_back(c1);
        if (++p == spec.period) p = 0;
        state = reg & 0x0Fu;
    }

    return interleave(coded);
}

std::vector<uint8_t> fec_decode_bits(const uint8_t* coded_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits) {
    const size_t total_steps = expected_bytes * 8 + kTailBits;
    if (num_coded_bits < total_steps * 2) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return {};
    }

    std::vector<uint8_t> deint = deinterleave(coded_bits, total_steps * 2);
    const uint8_t* lut = sym_lut();

    constexpr uint16_t kInf = 0x7FFF;
    std::array<uint16_t, kNumStates> pm;
    std::array<uint16_t, kNumStates> next_pm;
    pm.fill(kInf);
    pm[0] = 0;

    std::vector<uint16_t> prev_hi_bit(total_steps, 0);

    for (size_t t = 0; t < total_steps; ++t) {
        next_pm.fill(kInf);
        const uint8_t r0 = deint[t * 2] & 1u;
        const uint8_t r1 = deint[t * 2 + 1] & 1u;
        uint16_t bits = 0;

        for (uint8_t s = 0; s < kNumStates; ++s) {
            const uint16_t pms = pm[s];
            if (pms == kInf) continue;
            const uint8_t base_reg = static_cast<uint8_t>((s << 1) & 0x1Eu);
            const uint8_t ns0 = base_reg & 0x0Eu;
            const uint8_t sym0 = lut[base_reg];
            const uint16_t c0 = static_cast<uint16_t>(pms + (((sym0 >> 1) ^ r0) & 1u) + ((sym0 ^ r1) & 1u));
            if (c0 < next_pm[ns0]) {
                next_pm[ns0] = c0;
                if (s & 0x08u) bits |= static_cast<uint16_t>(1u << ns0);
                else bits &= static_cast<uint16_t>(~(1u << ns0));
            }
            const uint8_t ns1 = ns0 | 1u;
            const uint8_t sym1 = lut[base_reg | 1u];
            const uint16_t c1 = static_cast<uint16_t>(pms + (((sym1 >> 1) ^ r0) & 1u) + ((sym1 ^ r1) & 1u));
            if (c1 < next_pm[ns1]) {
                next_pm[ns1] = c1;
                if (s & 0x08u) bits |= static_cast<uint16_t>(1u << ns1);
                else bits &= static_cast<uint16_t>(~(1u << ns1));
            }
        }
        prev_hi_bit[t] = bits;
        pm = next_pm;
    }

    uint8_t cur = 0;
    if (out_corrected_bits) *out_corrected_bits = pm[0];

    std::vector<uint8_t> decoded_bits(total_steps, 0);
    for (size_t t = total_steps; t > 0; --t) {
        size_t idx = t - 1;
        decoded_bits[idx] = cur & 1u;
        uint8_t hi = static_cast<uint8_t>((prev_hi_bit[idx] >> cur) & 1u);
        cur = static_cast<uint8_t>((cur >> 1) | (hi << 3));
    }

    std::vector<uint8_t> out(expected_bytes, 0);
    for (size_t i = 0; i < expected_bytes * 8; ++i) {
        if (decoded_bits[i]) {
            out[i / 8] |= static_cast<uint8_t>(1u << (7 - (i % 8)));
        }
    }
    return out;
}

std::vector<uint8_t> SPLDSL_RAM_FUNC(fec_decode_soft)(const int8_t* soft_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits,
                                     FecRate rate) {
    const size_t total_steps = expected_bytes * 8 + kTailBits;
    const size_t tx_coded = fec_coded_bit_count(expected_bytes, rate);
    if (num_coded_bits < tx_coded) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return {};
    }

    // De-interleave the transmitted coded LLRs.
    const size_t rows = (tx_coded + kInterleaveCols - 1) / kInterleaveCols;
    std::vector<int8_t> deint_tx(tx_coded, 0);
    size_t pos = 0;
    for (size_t c = 0; c < kInterleaveCols; ++c) {
        for (size_t r = 0; r < rows; ++r) {
            size_t idx = r * kInterleaveCols + c;
            if (idx < tx_coded && pos < tx_coded) {
                deint_tx[idx] = soft_bits[pos++];
            }
        }
    }

    // Depuncture into full 2*total_steps LLR stream (0 = neutral erasure for punctured bits).
    std::vector<int8_t> deint;
    if (rate == FecRate::R1_2) {
        deint.swap(deint_tx);
    } else {
        const auto spec = puncture_spec(rate);
        deint.assign(total_steps * 2, 0);
        size_t rp = 0;
        size_t p = 0;
        for (size_t i = 0; i < total_steps; ++i) {
            if ((spec.c0_mask >> p) & 1u) deint[i * 2] = deint_tx[rp++];
            if ((spec.c1_mask >> p) & 1u) deint[i * 2 + 1] = deint_tx[rp++];
            if (++p == spec.period) p = 0;
        }
    }

    const uint8_t* lut = sym_lut();
    std::vector<uint16_t> prev_hi_bit(total_steps, 0);
    viterbi_trellis_soft(deint.data(), total_steps, lut, prev_hi_bit.data());

    uint8_t cur = 0;
    std::vector<uint8_t> decoded_bits(total_steps, 0);
    for (size_t t = total_steps; t > 0; --t) {
        size_t idx = t - 1;
        decoded_bits[idx] = cur & 1u;
        uint8_t hi = static_cast<uint8_t>((prev_hi_bit[idx] >> cur) & 1u);
        cur = static_cast<uint8_t>((cur >> 1) | (hi << 3));
    }

    if (out_corrected_bits) {
        uint32_t errs = 0;
        uint8_t st = 0;
        for (size_t t = 0; t < total_steps; ++t) {
            uint8_t reg = static_cast<uint8_t>(((st << 1) | decoded_bits[t]) & 0x1Fu);
            uint8_t sym = lut[reg];
            if (deint[t * 2] != 0 && (deint[t * 2] > 0 ? 1u : 0u) != ((sym >> 1) & 1u)) ++errs;
            if (deint[t * 2 + 1] != 0 && (deint[t * 2 + 1] > 0 ? 1u : 0u) != (sym & 1u)) ++errs;
            st = reg & 0x0Fu;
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

#include "spldsl/fec.hpp"
#include "spldsl/config.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace spldsl {

namespace {

// K=5, Rate-1/2 optimal convolutional polynomials (octal 27 and 35, d_free = 7).
// 16 trellis states -> 4-8x faster Viterbi decoding on RP2040/RP2350 with uint16_t traceback!
constexpr uint8_t kPoly0 = 0x17; // 0b10111 (octal 27)
constexpr uint8_t kPoly1 = 0x1D; // 0b11101 (octal 35)
constexpr size_t kTailBits = 4;
constexpr size_t kNumStates = 16; // 2^(K-1)
constexpr size_t kInterleaveCols = 16;

static constexpr uint8_t SPLDSL_RAM_DATA("fec_sym_lut") kSymLut[32] = {
    0, 3, 2, 1, 3, 0, 1, 2, 1, 2, 3, 0, 2, 1, 0, 3,
    3, 0, 1, 2, 0, 3, 2, 1, 2, 1, 0, 3, 1, 2, 3, 0,
};

const uint8_t* sym_lut() {
    return kSymLut;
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

static inline void init_interleave_col_pos(size_t n, size_t col_pos[kInterleaveCols]) {
    const size_t full_rows = n / kInterleaveCols;
    const size_t rem = n - full_rows * kInterleaveCols;
    size_t offset = 0;
    for (size_t c = 0; c < kInterleaveCols; ++c) {
        col_pos[c] = offset;
        offset += full_rows + (c < rem ? 1u : 0u);
    }
}

// Unrolled radix-2 butterfly K=5 (0x17, 0x1D) soft Viterbi trellis in SRAM.
// Eliminates all branch-metric & LUT memory lookups by exploiting butterfly symmetry:
// for each pair (lo, lo+8) -> (2*lo, 2*lo+1), branch metrics are simply +m and -m
// where m is one of {+d_add, -d_add, +d_sub, -d_sub}.
// Fuses de-interleaving and depuncturing directly into the trellis loop so no
// separate 16 KB de-interleave scratch buffer is needed.
static void SPLDSL_RAM_FUNC(viterbi_trellis_soft_deint)(const int8_t* soft_bits, size_t steps,
                                                        size_t col_pos[kInterleaveCols],
                                                        size_t& col, size_t& p,
                                                        size_t period, uint8_t c0_mask, uint8_t c1_mask,
                                                        uint16_t* prev_hi_ptr) {
    constexpr int32_t kInf = 0x3FFFFFFF;
    int32_t metrics[2][kNumStates];
    auto* pm = metrics[0];
    auto* next_pm = metrics[1];
    pm[0] = 0;
    for (size_t s = 1; s < kNumStates; ++s) pm[s] = kInf;

#define VITERBI_BFLY(LO, M)                                                        \
    do {                                                                           \
        const int32_t a = pm[(LO)];                                                \
        const int32_t b = pm[(LO) + 8];                                            \
        const int32_t m = (M);                                                     \
        const int32_t c00 = a + m;                                                 \
        const int32_t c10 = b - m;                                                 \
        if (c10 < c00) {                                                           \
            next_pm[(LO) * 2] = c10;                                               \
            bits |= (1u << ((LO) * 2));                                            \
        } else {                                                                   \
            next_pm[(LO) * 2] = c00;                                               \
        }                                                                          \
        const int32_t c01 = a - m;                                                 \
        const int32_t c11 = b + m;                                                 \
        if (c11 < c01) {                                                           \
            next_pm[(LO) * 2 + 1] = c11;                                           \
            bits |= (1u << ((LO) * 2 + 1));                                        \
        } else {                                                                   \
            next_pm[(LO) * 2 + 1] = c01;                                           \
        }                                                                          \
    } while (0)

#define VITERBI_STEP(S0, S1)                                                       \
    do {                                                                           \
        const int32_t d_add = (S0) + (S1);                                         \
        const int32_t d_sub = (S0) - (S1);                                         \
        uint32_t bits = 0;                                                         \
        VITERBI_BFLY(0,  d_add);                                                   \
        VITERBI_BFLY(1, -d_sub);                                                   \
        VITERBI_BFLY(2, -d_add);                                                   \
        VITERBI_BFLY(3,  d_sub);                                                   \
        VITERBI_BFLY(4,  d_sub);                                                   \
        VITERBI_BFLY(5, -d_add);                                                   \
        VITERBI_BFLY(6, -d_sub);                                                   \
        VITERBI_BFLY(7,  d_add);                                                   \
        prev_hi_ptr[t] = static_cast<uint16_t>(bits);                              \
        std::swap(pm, next_pm);                                                    \
    } while (0)

    if (period == 1) {
        for (size_t t = 0; t < steps; ++t) {
            const int32_t s0 = soft_bits[col_pos[col]++];
            const int32_t s1 = soft_bits[col_pos[col + 1u]++];
            col = (col + 2u) & (kInterleaveCols - 1u);
            VITERBI_STEP(s0, s1);
        }
    } else {
        for (size_t t = 0; t < steps; ++t) {
            int32_t s0 = 0;
            if ((c0_mask >> p) & 1u) {
                s0 = soft_bits[col_pos[col]++];
                col = (col + 1u) & (kInterleaveCols - 1u);
            }
            int32_t s1 = 0;
            if ((c1_mask >> p) & 1u) {
                s1 = soft_bits[col_pos[col]++];
                col = (col + 1u) & (kInterleaveCols - 1u);
            }
            if (++p == period) p = 0;
            VITERBI_STEP(s0, s1);
        }
    }

#undef VITERBI_STEP
#undef VITERBI_BFLY
}

static void SPLDSL_RAM_FUNC(fec_encode_interleaved_impl)(const uint8_t* bytes, size_t len,
                                                         uint8_t* out, size_t out_len,
                                                         size_t period, uint8_t c0_mask, uint8_t c1_mask) {
    size_t col_pos[kInterleaveCols];
    init_interleave_col_pos(out_len, col_pos);

    uint8_t state = 0;
    size_t p = 0;
    size_t col = 0;
    const size_t data_bits = len * 8;
    const size_t total_in_bits = data_bits + kTailBits;

    for (size_t i = 0; i < total_in_bits; ++i) {
        uint8_t bit = (i < data_bits) ? static_cast<uint8_t>((bytes[i >> 3] >> (7 - (i & 7))) & 1u) : 0u;
        uint8_t reg = static_cast<uint8_t>(((state << 1) | bit) & 0x1Fu);
        uint8_t sym = kSymLut[reg];
        if ((c0_mask >> p) & 1u) {
            out[col_pos[col]++] = static_cast<uint8_t>((sym >> 1) & 1u);
            col = (col + 1u) & (kInterleaveCols - 1u);
        }
        if ((c1_mask >> p) & 1u) {
            out[col_pos[col]++] = static_cast<uint8_t>(sym & 1u);
            col = (col + 1u) & (kInterleaveCols - 1u);
        }
        if (++p == period) p = 0;
        state = reg & 0x0Fu;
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

size_t SPLDSL_RAM_FUNC(fec_encode_bits_into)(const uint8_t* bytes, size_t len, uint8_t* out,
                                             size_t max_out, FecRate rate) {
    const size_t out_len = fec_coded_bit_count(len, rate);
    if (!out || max_out < out_len || (!bytes && len)) return 0;
    const auto spec = puncture_spec(rate);
    fec_encode_interleaved_impl(bytes, len, out, out_len,
                                spec.period, spec.c0_mask, spec.c1_mask);
    return out_len;
}

std::vector<uint8_t> fec_encode_bits(const uint8_t* bytes, size_t len, FecRate rate) {
    const size_t out_len = fec_coded_bit_count(len, rate);
    std::vector<uint8_t> out(out_len);
    fec_encode_bits_into(bytes, len, out.data(), out.size(), rate);
    return out;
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

size_t SPLDSL_RAM_FUNC(fec_decode_soft_into)(const int8_t* soft_bits, size_t num_coded_bits,
                                             size_t expected_bytes, uint8_t* out, size_t max_out,
                                             uint16_t* scratch_traceback, size_t scratch_traceback_cap,
                                             uint32_t* out_corrected_bits, FecRate rate) {
    const size_t total_steps = expected_bytes * 8 + kTailBits;
    const size_t tx_coded = fec_coded_bit_count(expected_bytes, rate);
    if (!soft_bits || !out || !scratch_traceback ||
        num_coded_bits < tx_coded || max_out < expected_bytes ||
        scratch_traceback_cap < total_steps) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return 0;
    }

    size_t col_pos[kInterleaveCols];
    init_interleave_col_pos(tx_coded, col_pos);

    const auto spec = puncture_spec(rate);
    size_t col = 0;
    size_t p = 0;
    viterbi_trellis_soft_deint(soft_bits, total_steps, col_pos, col, p,
                               spec.period, spec.c0_mask, spec.c1_mask, scratch_traceback);

    // Reverse traceback: pack output bytes directly and optionally count corrected hard bits
    // by walking col_pos backwards (zero intermediate de-interleave buffer or re-encode pass).
    std::memset(out, 0, expected_bytes);
    uint8_t cur = 0;
    uint32_t errs = 0;
    const size_t data_bits = expected_bytes * 8;
    const bool count_errs = (out_corrected_bits != nullptr);

    for (size_t t = total_steps; t > 0; --t) {
        const size_t idx = t - 1;
        const uint8_t hi = static_cast<uint8_t>((scratch_traceback[idx] >> cur) & 1u);
        if (count_errs) {
            int8_t l0 = 0;
            int8_t l1 = 0;
            if (spec.period == 1) {
                col = (col - 2u) & (kInterleaveCols - 1u);
                l0 = soft_bits[--col_pos[col]];
                l1 = soft_bits[--col_pos[col + 1u]];
            } else {
                p = (p == 0) ? (spec.period - 1) : (p - 1);
                if ((spec.c1_mask >> p) & 1u) {
                    col = (col - 1u) & (kInterleaveCols - 1u);
                    l1 = soft_bits[--col_pos[col]];
                }
                if ((spec.c0_mask >> p) & 1u) {
                    col = (col - 1u) & (kInterleaveCols - 1u);
                    l0 = soft_bits[--col_pos[col]];
                }
            }
            const uint8_t sym = kSymLut[(hi << 4) | cur];
            if (l0 != 0 && ((l0 > 0 ? 1u : 0u) != ((sym >> 1) & 1u))) ++errs;
            if (l1 != 0 && ((l1 > 0 ? 1u : 0u) != (sym & 1u))) ++errs;
        }
        if (idx < data_bits && (cur & 1u)) {
            out[idx >> 3] |= static_cast<uint8_t>(1u << (7 - (idx & 7)));
        }
        cur = static_cast<uint8_t>((cur >> 1) | (hi << 3));
    }

    if (out_corrected_bits) *out_corrected_bits = errs;
    return expected_bytes;
}

std::vector<uint8_t> fec_decode_soft(const int8_t* soft_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits,
                                     FecRate rate) {
    const size_t total_steps = expected_bytes * 8 + kTailBits;
    const size_t tx_coded = fec_coded_bit_count(expected_bytes, rate);
    if (!soft_bits || num_coded_bits < tx_coded) {
        if (out_corrected_bits) *out_corrected_bits = 0;
        return {};
    }
    std::vector<uint16_t> prev_hi_bit(total_steps);
    std::vector<uint8_t> out(expected_bytes, 0);
    size_t n = fec_decode_soft_into(soft_bits, num_coded_bits, expected_bytes,
                                    out.data(), out.size(),
                                    prev_hi_bit.data(), prev_hi_bit.size(),
                                    out_corrected_bits, rate);
    if (n != expected_bytes) return {};
    return out;
}

} // namespace spldsl

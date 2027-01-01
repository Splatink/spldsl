#pragma once

#include "spldsl/config.hpp"

namespace spldsl::pico {

namespace {

// 32.000 MHz HSTX bit clock (128 MHz clk_sys / 4 exact integer divider, zero fractional jitter).
// 2nd-order error-feedback noise shaping runs at 1 MHz (4x baseband sample rate); each 1 MHz density
// selects a 32-bit 1st-order PDM LUT word (128 bits/sample @ 250 kHz), fed by ping-pong DMA from SRAM.
// RP2350 HSTX generates the complementary TX- output in hardware (HSTX_CTRL_BITx_INV), so 32 PDM bits
// pack into every 32-bit DMA word.
constexpr uint32_t kSigmaDeltaClockHz = 32000000;
constexpr size_t kWordsPerSample = 4;    // 4 * 32 = 128 bits/sample @ 250 kHz (1 MHz sub-sample rate)
constexpr size_t kWakeChirpSamples = 48; // 192 us @ 250 kHz wake-up chirp (matches proven 192 us trigger cushion)
constexpr size_t kLeadInSamples = 20;    // 80 us midscale bias settle
constexpr size_t kTailSamples = 6;       // 24 us midscale tail

// Maximally-distributed 32-bit 1st-order Sigma-Delta PDM patterns for k = 0..32 ones.
constexpr uint32_t make_pdm32(uint32_t k) {
    uint32_t word = 0;
    uint32_t acc = 16; // Half-step phase center
    for (uint32_t b = 0; b < 32; ++b) {
        acc += k;
        if (acc >= 32) {
            acc -= 32;
            word |= (1u << b);
        }
    }
    return word;
}

// Keep PDM LUT in SRAM so Core 1 never stalls on Flash XIP while feeding 32 MHz HSTX TX FIFO.
constexpr uint32_t SPLDSL_RAM_DATA("pdm_lut") kPdm32[33] = {
    make_pdm32(0),  make_pdm32(1),  make_pdm32(2),  make_pdm32(3),
    make_pdm32(4),  make_pdm32(5),  make_pdm32(6),  make_pdm32(7),
    make_pdm32(8),  make_pdm32(9),  make_pdm32(10), make_pdm32(11),
    make_pdm32(12), make_pdm32(13), make_pdm32(14), make_pdm32(15),
    make_pdm32(16), make_pdm32(17), make_pdm32(18), make_pdm32(19),
    make_pdm32(20), make_pdm32(21), make_pdm32(22), make_pdm32(23),
    make_pdm32(24), make_pdm32(25), make_pdm32(26), make_pdm32(27),
    make_pdm32(28), make_pdm32(29), make_pdm32(30), make_pdm32(31),
    make_pdm32(32)
};

// Differential 2-pin complementary PDM expansion (bit 0 = TX+, bit 1 = TX- = !TX+).
// 1 -> 0b01 (TX+=1, TX-=0), 0 -> 0b10 (TX+=0, TX-=1). Two 32-bit words hold 32 bit-pairs (16 per word).
constexpr size_t kDiffWordsPerSample = kWordsPerSample * 2; // 8 x 32-bit words = 128 bit-pairs @ 32 MHz

constexpr uint32_t make_pdm_diff_half(uint32_t pdm32, uint32_t half) {
    uint32_t out = 0;
    uint32_t base = half * 16;
    for (uint32_t i = 0; i < 16; ++i) {
        uint32_t bit = (pdm32 >> (base + i)) & 1u;
        uint32_t pair = bit ? 0x1u : 0x2u; // bit0=TX+, bit1=TX-
        out |= (pair << (2u * i));
    }
    return out;
}

constexpr uint32_t SPLDSL_RAM_DATA("pdm_diff_lut") kPdmDiff64[33][2] = {
    {make_pdm_diff_half(make_pdm32(0),  0), make_pdm_diff_half(make_pdm32(0),  1)},
    {make_pdm_diff_half(make_pdm32(1),  0), make_pdm_diff_half(make_pdm32(1),  1)},
    {make_pdm_diff_half(make_pdm32(2),  0), make_pdm_diff_half(make_pdm32(2),  1)},
    {make_pdm_diff_half(make_pdm32(3),  0), make_pdm_diff_half(make_pdm32(3),  1)},
    {make_pdm_diff_half(make_pdm32(4),  0), make_pdm_diff_half(make_pdm32(4),  1)},
    {make_pdm_diff_half(make_pdm32(5),  0), make_pdm_diff_half(make_pdm32(5),  1)},
    {make_pdm_diff_half(make_pdm32(6),  0), make_pdm_diff_half(make_pdm32(6),  1)},
    {make_pdm_diff_half(make_pdm32(7),  0), make_pdm_diff_half(make_pdm32(7),  1)},
    {make_pdm_diff_half(make_pdm32(8),  0), make_pdm_diff_half(make_pdm32(8),  1)},
    {make_pdm_diff_half(make_pdm32(9),  0), make_pdm_diff_half(make_pdm32(9),  1)},
    {make_pdm_diff_half(make_pdm32(10), 0), make_pdm_diff_half(make_pdm32(10), 1)},
    {make_pdm_diff_half(make_pdm32(11), 0), make_pdm_diff_half(make_pdm32(11), 1)},
    {make_pdm_diff_half(make_pdm32(12), 0), make_pdm_diff_half(make_pdm32(12), 1)},
    {make_pdm_diff_half(make_pdm32(13), 0), make_pdm_diff_half(make_pdm32(13), 1)},
    {make_pdm_diff_half(make_pdm32(14), 0), make_pdm_diff_half(make_pdm32(14), 1)},
    {make_pdm_diff_half(make_pdm32(15), 0), make_pdm_diff_half(make_pdm32(15), 1)},
    {make_pdm_diff_half(make_pdm32(16), 0), make_pdm_diff_half(make_pdm32(16), 1)},
    {make_pdm_diff_half(make_pdm32(17), 0), make_pdm_diff_half(make_pdm32(17), 1)},
    {make_pdm_diff_half(make_pdm32(18), 0), make_pdm_diff_half(make_pdm32(18), 1)},
    {make_pdm_diff_half(make_pdm32(19), 0), make_pdm_diff_half(make_pdm32(19), 1)},
    {make_pdm_diff_half(make_pdm32(20), 0), make_pdm_diff_half(make_pdm32(20), 1)},
    {make_pdm_diff_half(make_pdm32(21), 0), make_pdm_diff_half(make_pdm32(21), 1)},
    {make_pdm_diff_half(make_pdm32(22), 0), make_pdm_diff_half(make_pdm32(22), 1)},
    {make_pdm_diff_half(make_pdm32(23), 0), make_pdm_diff_half(make_pdm32(23), 1)},
    {make_pdm_diff_half(make_pdm32(24), 0), make_pdm_diff_half(make_pdm32(24), 1)},
    {make_pdm_diff_half(make_pdm32(25), 0), make_pdm_diff_half(make_pdm32(25), 1)},
    {make_pdm_diff_half(make_pdm32(26), 0), make_pdm_diff_half(make_pdm32(26), 1)},
    {make_pdm_diff_half(make_pdm32(27), 0), make_pdm_diff_half(make_pdm32(27), 1)},
    {make_pdm_diff_half(make_pdm32(28), 0), make_pdm_diff_half(make_pdm32(28), 1)},
    {make_pdm_diff_half(make_pdm32(29), 0), make_pdm_diff_half(make_pdm32(29), 1)},
    {make_pdm_diff_half(make_pdm32(30), 0), make_pdm_diff_half(make_pdm32(30), 1)},
    {make_pdm_diff_half(make_pdm32(31), 0), make_pdm_diff_half(make_pdm32(31), 1)},
    {make_pdm_diff_half(make_pdm32(32), 0), make_pdm_diff_half(make_pdm32(32), 1)},
};

// SRAM-resident ping-pong 2nd-order Error-Feedback Sigma-Delta PDM generator (1 MHz 4x shaping -> 32 MHz HSTX PDM).
// Linearly interpolates 250 kHz -> 1 MHz (4 sub-steps/sample) with (1 - z^-1)^2 noise shaping.
struct SigmaDeltaTxState {
    const int16_t* samples;
    size_t count;
    size_t pos;       // Virtual sample index across [chirp | lead-in | payload | tail]
    size_t total;
    int32_t prev_x;   // Previous sample scaled to [0..8192] (midscale = 4096)
    int32_t e1;       // 1-step-delayed quantization error
    int32_t e2;       // 2-step-delayed quantization error
};

static size_t SPLDSL_RAM_FUNC(fill_pdm_chunk)(SigmaDeltaTxState& st,
                                                  uint32_t* dst, size_t max_words) {
    size_t w = 0;
    const size_t data_start = kWakeChirpSamples + kLeadInSamples;
    const size_t data_end = data_start + st.count;

    int32_t prev_x = st.prev_x;
    int32_t e1 = st.e1;
    int32_t e2 = st.e2;

    while (st.pos < st.total && w + kWordsPerSample <= max_words) {
        size_t i = st.pos++;
        if (i < kWakeChirpSamples) {
            uint32_t word = ((i >> 1) & 1u) ? kPdm32[32] : kPdm32[0];
            dst[w++] = word;
            dst[w++] = word;
            dst[w++] = word;
            dst[w++] = word;
        } else if (i < data_start || i >= data_end) {
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            prev_x = 4096;
            e1 = 0;
            e2 = 0;
        } else {
            // Map Q15 [-32768..+32767] -> [0..8191] (8192 = 32 * 256, midscale = 4096).
            int32_t cur_x = (static_cast<int32_t>(st.samples[i - data_start]) + 32768) >> 3;
            int32_t dx = cur_x - prev_x;

            // 4 linearly interpolated 1 MHz sub-steps with 2nd-order error-feedback noise shaping:
            // u = x + 2*e1 - e2; k = round(u / 256); e = u - k*256 => Q(z) = X(z) - (1 - z^-1)^2 E(z).
            for (int sub = 1; sub <= 4; ++sub) {
                int32_t xs = prev_x + ((dx * sub) >> 2);
                int32_t u = xs + 2 * e1 - e2;
                int32_t k = (u + 128) >> 8;
                if (k < 0) k = 0;
                else if (k > 32) k = 32;
                int32_t err = u - (k << 8);
                if (err > 256) err = 256;
                else if (err < -256) err = -256;
                e2 = e1;
                e1 = err;
                dst[w++] = kPdm32[k];
            }
            prev_x = cur_x;
        }
    }
    st.prev_x = prev_x;
    st.e1 = e1;
    st.e2 = e2;
    return w;
}

// Streaming variant of fill_pdm_chunk: pulls Q15 baseband samples on demand via `producer`
// into a 256-sample staging buffer so OFDM IFFT synthesis overlaps with HSTX DMA playback.
struct SigmaDeltaStreamState {
    size_t count;
    size_t pos;
    size_t total;
    int32_t prev_x;
    int32_t e1;
    int32_t e2;
    size_t (*producer)(void*, int16_t*, size_t);
    void* producer_ctx;
    int16_t stage[256];
    size_t stage_rd;
    size_t stage_wr;
    bool eof;
};

static size_t SPLDSL_RAM_FUNC(fill_pdm_chunk_stream)(SigmaDeltaStreamState& st,
                                                     uint32_t* dst, size_t max_words) {
    size_t w = 0;
    const size_t data_start = kWakeChirpSamples + kLeadInSamples;
    const size_t data_end = data_start + st.count;

    int32_t prev_x = st.prev_x;
    int32_t e1 = st.e1;
    int32_t e2 = st.e2;

    while (st.pos < st.total && w + kWordsPerSample <= max_words) {
        size_t i = st.pos++;
        if (i < kWakeChirpSamples) {
            uint32_t word = ((i >> 1) & 1u) ? kPdm32[32] : kPdm32[0];
            dst[w++] = word;
            dst[w++] = word;
            dst[w++] = word;
            dst[w++] = word;
        } else if (i < data_start || i >= data_end) {
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            dst[w++] = kPdm32[16];
            prev_x = 4096;
            e1 = 0;
            e2 = 0;
        } else {
            if (st.stage_rd >= st.stage_wr && !st.eof) {
                st.stage_rd = 0;
                st.stage_wr = st.producer(st.producer_ctx, st.stage, 256);
                if (st.stage_wr == 0) st.eof = true;
            }
            int16_t samp = (st.stage_rd < st.stage_wr) ? st.stage[st.stage_rd++] : 0;
            int32_t cur_x = (static_cast<int32_t>(samp) + 32768) >> 3;
            int32_t dx = cur_x - prev_x;

            for (int sub = 1; sub <= 4; ++sub) {
                int32_t xs = prev_x + ((dx * sub) >> 2);
                int32_t u = xs + 2 * e1 - e2;
                int32_t k = (u + 128) >> 8;
                if (k < 0) k = 0;
                else if (k > 32) k = 32;
                int32_t err = u - (k << 8);
                if (err > 256) err = 256;
                else if (err < -256) err = -256;
                e2 = e1;
                e1 = err;
                dst[w++] = kPdm32[k];
            }
            prev_x = cur_x;
        }
    }
    st.prev_x = prev_x;
    st.e1 = e1;
    st.e2 = e2;
    return w;
}

static size_t SPLDSL_RAM_FUNC(fill_pdm_chunk_diff)(SigmaDeltaTxState& st,
                                                   uint32_t* dst, size_t max_words) {
    size_t w = 0;
    const size_t data_start = kWakeChirpSamples + kLeadInSamples;
    const size_t data_end = data_start + st.count;

    int32_t prev_x = st.prev_x;
    int32_t e1 = st.e1;
    int32_t e2 = st.e2;

    while (st.pos < st.total && w + kDiffWordsPerSample <= max_words) {
        size_t i = st.pos++;
        if (i < kWakeChirpSamples) {
            size_t k = ((i >> 1) & 1u) ? 32u : 0u;
            uint32_t w0 = kPdmDiff64[k][0];
            uint32_t w1 = kPdmDiff64[k][1];
            for (int sub = 0; sub < 4; ++sub) {
                dst[w++] = w0;
                dst[w++] = w1;
            }
        } else if (i < data_start || i >= data_end) {
            uint32_t w0 = kPdmDiff64[16][0];
            uint32_t w1 = kPdmDiff64[16][1];
            for (int sub = 0; sub < 4; ++sub) {
                dst[w++] = w0;
                dst[w++] = w1;
            }
            prev_x = 4096;
            e1 = 0;
            e2 = 0;
        } else {
            int32_t cur_x = (static_cast<int32_t>(st.samples[i - data_start]) + 32768) >> 3;
            int32_t dx = cur_x - prev_x;

            for (int sub = 1; sub <= 4; ++sub) {
                int32_t xs = prev_x + ((dx * sub) >> 2);
                int32_t u = xs + 2 * e1 - e2;
                int32_t k = (u + 128) >> 8;
                if (k < 0) k = 0;
                else if (k > 32) k = 32;
                int32_t err = u - (k << 8);
                if (err > 256) err = 256;
                else if (err < -256) err = -256;
                e2 = e1;
                e1 = err;
                dst[w++] = kPdmDiff64[k][0];
                dst[w++] = kPdmDiff64[k][1];
            }
            prev_x = cur_x;
        }
    }
    st.prev_x = prev_x;
    st.e1 = e1;
    st.e2 = e2;
    return w;
}

static size_t SPLDSL_RAM_FUNC(fill_pdm_chunk_stream_diff)(SigmaDeltaStreamState& st,
                                                          uint32_t* dst, size_t max_words) {
    size_t w = 0;
    const size_t data_start = kWakeChirpSamples + kLeadInSamples;
    const size_t data_end = data_start + st.count;

    int32_t prev_x = st.prev_x;
    int32_t e1 = st.e1;
    int32_t e2 = st.e2;

    while (st.pos < st.total && w + kDiffWordsPerSample <= max_words) {
        size_t i = st.pos++;
        if (i < kWakeChirpSamples) {
            size_t k = ((i >> 1) & 1u) ? 32u : 0u;
            uint32_t w0 = kPdmDiff64[k][0];
            uint32_t w1 = kPdmDiff64[k][1];
            for (int sub = 0; sub < 4; ++sub) {
                dst[w++] = w0;
                dst[w++] = w1;
            }
        } else if (i < data_start || i >= data_end) {
            uint32_t w0 = kPdmDiff64[16][0];
            uint32_t w1 = kPdmDiff64[16][1];
            for (int sub = 0; sub < 4; ++sub) {
                dst[w++] = w0;
                dst[w++] = w1;
            }
            prev_x = 4096;
            e1 = 0;
            e2 = 0;
        } else {
            if (st.stage_rd >= st.stage_wr && !st.eof) {
                st.stage_rd = 0;
                st.stage_wr = st.producer(st.producer_ctx, st.stage, 256);
                if (st.stage_wr == 0) st.eof = true;
            }
            int16_t samp = (st.stage_rd < st.stage_wr) ? st.stage[st.stage_rd++] : 0;
            int32_t cur_x = (static_cast<int32_t>(samp) + 32768) >> 3;
            int32_t dx = cur_x - prev_x;

            for (int sub = 1; sub <= 4; ++sub) {
                int32_t xs = prev_x + ((dx * sub) >> 2);
                int32_t u = xs + 2 * e1 - e2;
                int32_t k = (u + 128) >> 8;
                if (k < 0) k = 0;
                else if (k > 32) k = 32;
                int32_t err = u - (k << 8);
                if (err > 256) err = 256;
                else if (err < -256) err = -256;
                e2 = e1;
                e1 = err;
                dst[w++] = kPdmDiff64[k][0];
                dst[w++] = kPdmDiff64[k][1];
            }
            prev_x = cur_x;
        }
    }
    st.prev_x = prev_x;
    st.e1 = e1;
    st.e2 = e2;
    return w;
}

// Maximally-distributed 30-bit 1st-order Sigma-Delta PDM patterns for k = 0..30 ones.
// Used by G.lite HSTX DDR mode (clk_hstx = pll_sys / 4 = 31.050 MHz EVEN divider -> exact 50%
// duty cycle -> 62.100 MHz DDR bit rate, 0 ppm exact, zero odd-divider pulse asymmetry!):
// Each 30-bit HSTX word (N_SHIFTS = 15, SHIFT = 2) emits one 30-bit PDM pattern at 2.070 MHz
// (exact 5x the 414.000 kHz ADC rate: 15 words per 8 ATU-C samples @ 1.104 MHz or per 4 ATU-R
// samples @ 552 kHz = 510 words/DMT symbol, 480 words/G.994.1 block).
constexpr uint32_t make_pdm30(uint32_t k) {
    uint32_t word = 0;
    uint32_t acc = 15;
    for (uint32_t b = 0; b < 30; ++b) {
        acc += k;
        if (acc >= 30) {
            acc -= 30;
            word |= (1u << b);
        }
    }
    return word;
}

constexpr uint32_t SPLDSL_RAM_DATA("pdm30_lut") kPdm30[31] = {
    make_pdm30(0),  make_pdm30(1),  make_pdm30(2),  make_pdm30(3),
    make_pdm30(4),  make_pdm30(5),  make_pdm30(6),  make_pdm30(7),
    make_pdm30(8),  make_pdm30(9),  make_pdm30(10), make_pdm30(11),
    make_pdm30(12), make_pdm30(13), make_pdm30(14), make_pdm30(15),
    make_pdm30(16), make_pdm30(17), make_pdm30(18), make_pdm30(19),
    make_pdm30(20), make_pdm30(21), make_pdm30(22), make_pdm30(23),
    make_pdm30(24), make_pdm30(25), make_pdm30(26), make_pdm30(27),
    make_pdm30(28), make_pdm30(29), make_pdm30(30),
};

// Exact 50% duty-cycle midscale 30-bit HSTX word (15/30 ones = 0x2AAAAAAA).
constexpr uint32_t kMidscaleHstx30Word = make_pdm30(15);

static inline uint32_t hstx_sd1_word30(uint32_t xs, uint32_t& res, const uint32_t* lut) {
    res += xs;
    const uint32_t w = lut[res >> 8];
    res &= 255u;
    return w;
}

// Convert 8 ATU-C Q15 samples (1.104 MHz) -> 15 sub-steps @ 2.070 MHz -> 15 x 30-bit HSTX words.
// Exact 15ths linear interpolation with ZERO shifts/divisions and minimal live registers:
//   u = (s + 32768) >> 7  in [0..511] (midscale 256 -> 15 * 256 = 3840 = 15.000 * 256 exact;
//   max 15 * 511 = 7665, (7665 + 255) >> 8 == 30, never exceeds kPdm30[30]).
// Streaming 1 sample at a time keeps only 2 live sample values so ARM GCC generates zero stack spills.
static inline void hstx_encode_8_1104k(const int16_t* s,
                                       int32_t& prev_u, uint32_t& res,
                                       const uint32_t* lut, uint32_t* dst) {
    int32_t ua = prev_u;
    int32_t ub = (static_cast<int32_t>(s[0]) + 32768) >> 7;
    // m = 1: 0 + 8/15
    dst[0] = hstx_sd1_word30(static_cast<uint32_t>((ua << 3) - ua + (ub << 3)), res, lut);

    // m = 2, 3: 1 + 1/15, 1 + 9/15
    ua = ub; ub = (static_cast<int32_t>(s[1]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d;
        dst[1] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[2] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 4, 5: 2 + 2/15, 2 + 10/15
    ua = ub; ub = (static_cast<int32_t>(s[2]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 1);
        dst[3] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[4] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 6, 7: 3 + 3/15, 3 + 11/15
    ua = ub; ub = (static_cast<int32_t>(s[3]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d + (d << 1);
        dst[5] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[6] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 8, 9: 4 + 4/15, 4 + 12/15
    ua = ub; ub = (static_cast<int32_t>(s[4]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 2);
        dst[7] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[8] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 10, 11: 5 + 5/15, 5 + 13/15
    ua = ub; ub = (static_cast<int32_t>(s[5]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d + (d << 2);
        dst[9]  = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[10] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 12, 13: 6 + 6/15, 6 + 14/15
    ua = ub; ub = (static_cast<int32_t>(s[6]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 1) + (d << 2);
        dst[11] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[12] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    // m = 14, 15: 7 + 7/15, 8 + 0/15
    ua = ub; ub = (static_cast<int32_t>(s[7]) + 32768) >> 7;
    dst[13] = hstx_sd1_word30(static_cast<uint32_t>((ua << 3) + (ub << 3) - ub), res, lut);
    dst[14] = hstx_sd1_word30(static_cast<uint32_t>((ub << 4) - ub), res, lut);
    prev_u = ub;
}

// Single-pass 32-bit variant of hstx_encode_8_1104k that simultaneously copies 8 samples (4 words)
// into the echo reference ring without re-reading source samples from SRAM.
static inline void hstx_encode_8_1104k_ref(const uint32_t* s32, uint32_t* rdst32,
                                           int32_t& prev_u, uint32_t& res,
                                           const uint32_t* lut, uint32_t* dst) {
    uint32_t p0 = s32[0]; rdst32[0] = p0;
    int32_t ua = prev_u;
    int32_t ub = (static_cast<int32_t>(static_cast<int16_t>(p0 & 0xFFFFu)) + 32768) >> 7;
    dst[0] = hstx_sd1_word30(static_cast<uint32_t>((ua << 3) - ua + (ub << 3)), res, lut);

    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p0 >> 16)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d;
        dst[1] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[2] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }

    uint32_t p1 = s32[1]; rdst32[1] = p1;
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p1 & 0xFFFFu)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 1);
        dst[3] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[4] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p1 >> 16)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d + (d << 1);
        dst[5] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[6] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }

    uint32_t p2 = s32[2]; rdst32[2] = p2;
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p2 & 0xFFFFu)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 2);
        dst[7] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[8] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p2 >> 16)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + d + (d << 2);
        dst[9]  = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[10] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }

    uint32_t p3 = s32[3]; rdst32[3] = p3;
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p3 & 0xFFFFu)) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t v = ((ua << 4) - ua) + (d << 1) + (d << 2);
        dst[11] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[12] = hstx_sd1_word30(static_cast<uint32_t>(v + (d << 3)), res, lut);
    }
    ua = ub; ub = (static_cast<int32_t>(static_cast<int16_t>(p3 >> 16)) + 32768) >> 7;
    dst[13] = hstx_sd1_word30(static_cast<uint32_t>((ua << 3) + (ub << 3) - ub), res, lut);
    dst[14] = hstx_sd1_word30(static_cast<uint32_t>((ub << 4) - ub), res, lut);
    prev_u = ub;
}

// Convert 4 ATU-R Q15 samples (552 kHz) -> 15 sub-steps @ 2.070 MHz -> 15 x 30-bit HSTX words.
// Exact 15ths linear interpolation with ZERO multiplies, divisions, or extra shifts.
static inline void hstx_encode_4_552k(const int16_t* s,
                                      int32_t& prev_u, uint32_t& res,
                                      const uint32_t* lut, uint32_t* dst) {
    int32_t ua = prev_u;
    int32_t ub = (static_cast<int32_t>(s[0]) + 32768) >> 7;
    // m = 1, 2, 3: 0 + 4/15, 8/15, 12/15
    {
        const int32_t d4 = (ub - ua) << 2;
        int32_t v = ((ua << 4) - ua) + d4;
        dst[0] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[1] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[2] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
    }
    // m = 4, 5, 6, 7: 1 + 1/15, 5/15, 9/15, 13/15
    ua = ub; ub = (static_cast<int32_t>(s[1]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t d4 = d << 2;
        int32_t v = ((ua << 4) - ua) + d;
        dst[3] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[4] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[5] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[6] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
    }
    // m = 8, 9, 10, 11: 2 + 2/15, 6/15, 10/15, 14/15
    ua = ub; ub = (static_cast<int32_t>(s[2]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t d4 = d << 2;
        int32_t v = ((ua << 4) - ua) + (d << 1);
        dst[7]  = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[8]  = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[9]  = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[10] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
    }
    // m = 12, 13, 14, 15: 3 + 3/15, 7/15, 11/15, 4 + 0/15
    ua = ub; ub = (static_cast<int32_t>(s[3]) + 32768) >> 7;
    {
        const int32_t d = ub - ua;
        const int32_t d4 = d << 2;
        int32_t v = ((ua << 4) - ua) + d + (d << 1);
        dst[11] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[12] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut); v += d4;
        dst[13] = hstx_sd1_word30(static_cast<uint32_t>(v), res, lut);
        dst[14] = hstx_sd1_word30(static_cast<uint32_t>((ub << 4) - ub), res, lut);
    }
    prev_u = ub;
}

static_assert(kSigmaDeltaClockHz == kSampleRateHz * kWordsPerSample * 32);
static_assert(kSigmaDeltaClockHz == kSampleRateHz * kDiffWordsPerSample * 16);

} // namespace
} // namespace spldsl::pico

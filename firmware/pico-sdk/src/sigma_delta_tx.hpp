#pragma once

#include "spldsl/config.hpp"

namespace spldsl::pico {

namespace {

// 32.000 MHz PIO1 bit clock (128 MHz clk_sys / 4 exact integer divider, zero fractional jitter).
// 2nd-order error-feedback noise shaping runs at 1 MHz (4x baseband sample rate); each 1 MHz density
// selects a 32-bit 1st-order PDM LUT word (128 bits/sample @ 250 kHz), fed by ping-pong DMA from SRAM.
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

// Keep PDM LUT in SRAM so Core 1 never stalls on Flash XIP while feeding 32 MHz PIO1 TX FIFO.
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

// SRAM-resident ping-pong 2nd-order Error-Feedback Sigma-Delta PDM generator (1 MHz 4x shaping -> 32 MHz PIO1 PDM).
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
// into a 256-sample staging buffer so OFDM IFFT synthesis overlaps with PIO1 DMA playback.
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

static_assert(kSigmaDeltaClockHz == kSampleRateHz * kWordsPerSample * 32);
static_assert(kSigmaDeltaClockHz == kSampleRateHz * kDiffWordsPerSample * 16);

} // namespace
} // namespace spldsl::pico

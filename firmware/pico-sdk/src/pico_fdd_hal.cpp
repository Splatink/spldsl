#include "spldsl/g994_1.hpp"
#include "pico_fdd_hal.hpp"

#include <cstring>
#include <initializer_list>
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "line_tx.pio.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"

namespace spldsl::pico {

namespace {

// Maximally-distributed 16-bit-pair 1st-order Sigma-Delta PDM patterns for k = 0..16 ones,
// expanded into 32-bit complementary differential pairs (bit0 = TX+, bit1 = TX- = !TX+)
// for PIO `out pins, 2` with autopull at 32 bits!
constexpr uint32_t make_pdm_diff16(uint32_t k) {
    uint32_t out = 0;
    uint32_t acc = 8;
    for (uint32_t b = 0; b < 16; ++b) {
        acc += k;
        uint32_t bit = 0;
        if (acc >= 16) {
            acc -= 16;
            bit = 1;
        }
        uint32_t pair = bit ? 0x1u : 0x2u; // bit0=TX+, bit1=TX-
        out |= (pair << (2u * b));
    }
    return out;
}

constexpr uint32_t SPLDSL_RAM_DATA("pdm16_lut") kPdmDiff16[17] = {
    make_pdm_diff16(0),  make_pdm_diff16(1),  make_pdm_diff16(2),  make_pdm_diff16(3),
    make_pdm_diff16(4),  make_pdm_diff16(5),  make_pdm_diff16(6),  make_pdm_diff16(7),
    make_pdm_diff16(8),  make_pdm_diff16(9),  make_pdm_diff16(10), make_pdm_diff16(11),
    make_pdm_diff16(12), make_pdm_diff16(13), make_pdm_diff16(14), make_pdm_diff16(15),
    make_pdm_diff16(16),
};

} // namespace

PicoFddHal::PicoFddHal(bool is_atu_c, uint tx_pos_gpio, uint tx_neg_gpio, uint rx_pos_gpio)
    : is_atu_c_(is_atu_c),
      tx_pos_gpio_(tx_pos_gpio),
      tx_neg_gpio_(tx_neg_gpio),
      rx_pos_gpio_(rx_pos_gpio),
      adc_input_(rx_pos_gpio - 26) {}

bool PicoFddHal::init() {
    if (inited_) return true;
    pio_offset_ = pio_add_program(pio_, &line_tx_program);
    sm_ = pio_claim_unused_sm(pio_, true);

    pio_sm_config c = line_tx_program_get_default_config(pio_offset_);
    sm_config_set_out_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_set_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_out_shift(&c, true, true, 32); // Shift right, autopull at 32 bits (16 pairs/word)
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

    // 138.0 MHz system clock: div 3.90625 -> 35.328 MHz PDM (2.208 MHz words).
    sm_config_set_clkdiv(&c, 3.90625f);
    pio_sm_init(pio_, sm_, pio_offset_, &c);

    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    adc_select_input(adc_input_);
    adc_set_round_robin(0);

    tx_dma_chan_ = dma_claim_unused_channel(true);
    rx_dma_chan_ = dma_claim_unused_channel(true);

    inited_ = true;
    set_offline();
    return true;
}

void PicoFddHal::deinit() {
    if (!inited_) return;
    set_offline();
    if (tx_dma_chan_ >= 0) {
        dma_channel_unclaim(tx_dma_chan_);
        tx_dma_chan_ = -1;
    }
    if (rx_dma_chan_ >= 0) {
        dma_channel_unclaim(rx_dma_chan_);
        rx_dma_chan_ = -1;
    }
    pio_sm_unclaim(pio_, sm_);
    pio_remove_program(pio_, &line_tx_program, pio_offset_);
    inited_ = false;
}

void PicoFddHal::set_offline() {
    if (running_) {
        dma_channel_abort(tx_dma_chan_);
        dma_channel_abort(rx_dma_chan_);
        running_ = false;
    }
    pio_sm_set_enabled(pio_, sm_, false);
    adc_run(false);
    adc_fifo_drain();

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false);
    }
}

void SPLDSL_RAM_FUNC(PicoFddHal::set_block_sizes)(size_t tx_samples, size_t rx_samples) {
    if (tx_samples > 0) tx_block_samples_ = tx_samples;
    if (!g994_mode_) {
        // TX and RX share the same crystal clock domain in DMT mode; always match
        // the HAL RX block duration exactly to the TX block duration so mismatched
        // tx_cp_/rx_cp_ transitions never overflow the RX ring or stall TX DMA.
        // ATU-C TX is 1.104 MHz (272/256 -> *3/8 = 102/96); ATU-R TX is 552 kHz (136/128 -> *3/4 = 102/96).
        rx_block_samples_ = is_atu_c_ ? (tx_block_samples_ * 3u / 8u)
                                      : (tx_block_samples_ * 3u / 4u);
    } else if (rx_samples > 0) {
        rx_block_samples_ = rx_samples;
    }
}

void PicoFddHal::configure_phase(bool g994_mode) {
    set_offline();
    g994_mode_ = g994_mode;

    if (g994_mode_) {
        tx_block_samples_ = is_atu_c_ ? g994::kDsBlock : g994::kUsBlock;
        words_per_sample_ = is_atu_c_ ? 2u : 4u; // 35.328 MHz PDM (2.208 MHz words) on both endpoints
        rx_block_samples_ = g994::kRxBlock;
    } else {
        tx_block_samples_ = is_atu_c_ ? g992::kDsSymLen : g992::kUs552SymLen; // 272 @ 1.104 MHz / 136 @ 552 kHz
        words_per_sample_ = is_atu_c_ ? 2u : 4u; // 35.328 MHz PDM (2.208 MHz words) on both endpoints
        rx_block_samples_ = g992::kRx414SymLen;  // 102 samples @ 414 kHz (Zone-1 FDD)
    }

    // 138.000 MHz system clock (125 * 1.104 MHz, 0 ppm exact):
    // div 3.90625 -> 35.328 MHz bit-pairs (2.208 MHz words) in both G.994.1 and DMT modes.
    // With the 2-pole RC filter tapped at Line+, 35.328 MHz gives >25 dB SNR while halving
    // Core 1 PDM expansion time (~46 us vs ~93 us) and doubling TX DMA ring slack (7.5 symbols).
    pio_sm_set_clkdiv(pio_, sm_, 3.90625f);

    const float rate = g994_mode_ ? g994::kRxRateHz : g992::kRx414SampleRateHz;
    adc_set_clkdiv(static_cast<uint32_t>(48000000.0f * 256 / rate + 0.5f) / 256.0f - 1.0f);

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        pio_gpio_init(pio_, pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_8MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, true);
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_restart(pio_, sm_);

    // Pre-fill midscale PDM in entire TX ring; position write cursor 1 block ahead of hardware read cursor.
    for (size_t w = 0; w < kTxRingWords; ++w) {
        tx_ring_[w] = kPdmDiff16[8];
    }
    std::memset(tx_ref_ring_, 0, sizeof(tx_ref_ring_));
    std::memset(rx_ring_, 0, sizeof(rx_ring_));
    sd_e1_ = 0;
    prev_xs_ = 8192;
    prev_s_ = 0;
    prev2_s_ = 0;
    tx_wr_idx_ = (g994_mode_ ? 1u : 3u) * tx_block_samples_ * words_per_sample_;
    tx_ref_wr_idx_ = (tx_wr_idx_ >> 1) & (kTxRefSamples - 1u);
    rx_rd_idx_ = 0;
    echo_pos_locked_ = false;
    echo_ref_idx_ = 0;
    echo_ref_rem_ = 0;

    // Hardware-wrapped TX DMA ring (read address wraps every 16384 bytes, never leaves tx_ring_!).
    // Use RP2350 endless transfer count so DMA runs continuously past 60.78 s without stopping.
    const uint32_t endless_count = dma_encode_endless_transfer_count();
    dma_channel_config tx_cfg = dma_channel_get_default_config(tx_dma_chan_);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&tx_cfg, true);
    channel_config_set_write_increment(&tx_cfg, false);
    channel_config_set_ring(&tx_cfg, false, kTxRingBits);
    channel_config_set_dreq(&tx_cfg, pio_get_dreq(pio_, sm_, true));
    dma_channel_configure(tx_dma_chan_, &tx_cfg, &pio_->txf[sm_], tx_ring_, endless_count, false);

    // Hardware-wrapped RX DMA ring (write address wraps every 1024 bytes, never leaves rx_ring_!).
    dma_channel_config rx_cfg = dma_channel_get_default_config(rx_dma_chan_);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    channel_config_set_ring(&rx_cfg, true, kRxRingBits);
    channel_config_set_dreq(&rx_cfg, DREQ_ADC);
    dma_channel_configure(rx_dma_chan_, &rx_cfg, rx_ring_, &adc_hw->fifo, endless_count, false);

    // Pre-load 4 midscale words in PIO TX FIFO, clear flags, and start both continuous ring DMAs!
    for (int i = 0; i < 4; ++i) pio_sm_put(pio_, sm_, kPdmDiff16[8]);
    pio_->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm_);

    adc_fifo_drain();
    adc_hw->fcs = ADC_FCS_EN_BITS | ADC_FCS_DREQ_EN_BITS |
                  (1u << ADC_FCS_THRESH_LSB) | ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS;
    adc_select_input(adc_input_);
    adc_set_round_robin(0);

    dma_channel_start(rx_dma_chan_);
    dma_channel_start(tx_dma_chan_);
    pio_sm_set_enabled(pio_, sm_, true);
    adc_run(true);
    running_ = true;
}

void SPLDSL_RAM_FUNC(PicoFddHal::expand_pdm_16bit_ring)(const int16_t* samples_q15, size_t count,
                                                        bool store_ref) {
    uint32_t residual = static_cast<uint32_t>(sd_e1_);
    uint32_t prev = static_cast<uint32_t>(prev_xs_);
    int32_t prev_s = prev_s_;
    int32_t prev2_s = prev2_s_;
    size_t wr = tx_wr_idx_;
    size_t ref_wr = tx_ref_wr_idx_;
    const uint32_t* lut = kPdmDiff16;
    const size_t wps = words_per_sample_;
    if (wps == 2u) {
        // Master G.994.1 and Master DMT (1.104 MHz -> 2.208 MHz words, 35.328 MHz PDM).
        // 2x-unrolled wrap-split loop cuts Master DMT hal time from ~70 us to ~30-40 us.
        const int16_t* src = samples_q15;
        size_t rem = count;
        while (rem > 0) {
            size_t chunk = (kTxRingWords - wr) >> 1;
            if (store_ref) {
                const size_t ref_chunk = kTxRefSamples - ref_wr;
                if (ref_chunk < chunk) chunk = ref_chunk;
            }
            if (chunk > rem) chunk = rem;
            uint32_t* dst = &tx_ring_[wr];
            int16_t* rdst = &tx_ref_ring_[ref_wr];
            size_t i = 0;
            if (store_ref) {
                for (; i + 1u < chunk; i += 2u) {
                    const uint32_t spair = *reinterpret_cast<const uint32_t*>(src);
                    src += 2;
                    *reinterpret_cast<uint32_t*>(rdst) = spair;
                    rdst += 2;
                    const int32_t s0 = static_cast<int16_t>(spair & 0xFFFFu);
                    const int32_t s1 = static_cast<int16_t>(spair >> 16);
                    const uint32_t x0 = static_cast<uint32_t>(s0 + 32768) >> 2;
                    const uint32_t x1 = static_cast<uint32_t>(s1 + 32768) >> 2;
                    residual += (prev + x0) >> 1;
                    const uint32_t w0 = lut[residual >> 10]; residual &= 1023u;
                    residual += x0;
                    const uint32_t w1 = lut[residual >> 10]; residual &= 1023u;
                    residual += (x0 + x1) >> 1;
                    const uint32_t w2 = lut[residual >> 10]; residual &= 1023u;
                    residual += x1;
                    const uint32_t w3 = lut[residual >> 10]; residual &= 1023u;
                    dst[0] = w0; dst[1] = w1; dst[2] = w2; dst[3] = w3;
                    dst += 4;
                    prev = x1;
                }
                if (i < chunk) {
                    const int32_t s = *src++;
                    *rdst++ = static_cast<int16_t>(s);
                    const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
                    residual += (prev + x) >> 1;
                    dst[0] = lut[residual >> 10]; residual &= 1023u;
                    residual += x;
                    dst[1] = lut[residual >> 10]; residual &= 1023u;
                    prev = x;
                }
                ref_wr = (ref_wr + chunk) & (kTxRefSamples - 1u);
            } else {
                for (; i + 1u < chunk; i += 2u) {
                    const uint32_t spair = *reinterpret_cast<const uint32_t*>(src);
                    src += 2;
                    const int32_t s0 = static_cast<int16_t>(spair & 0xFFFFu);
                    const int32_t s1 = static_cast<int16_t>(spair >> 16);
                    const uint32_t x0 = static_cast<uint32_t>(s0 + 32768) >> 2;
                    const uint32_t x1 = static_cast<uint32_t>(s1 + 32768) >> 2;
                    residual += (prev + x0) >> 1;
                    const uint32_t w0 = lut[residual >> 10]; residual &= 1023u;
                    residual += x0;
                    const uint32_t w1 = lut[residual >> 10]; residual &= 1023u;
                    residual += (x0 + x1) >> 1;
                    const uint32_t w2 = lut[residual >> 10]; residual &= 1023u;
                    residual += x1;
                    const uint32_t w3 = lut[residual >> 10]; residual &= 1023u;
                    dst[0] = w0; dst[1] = w1; dst[2] = w2; dst[3] = w3;
                    dst += 4;
                    prev = x1;
                }
                if (i < chunk) {
                    const int32_t s = *src++;
                    const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
                    residual += (prev + x) >> 1;
                    dst[0] = lut[residual >> 10]; residual &= 1023u;
                    residual += x;
                    dst[1] = lut[residual >> 10]; residual &= 1023u;
                    prev = x;
                }
            }
            wr = (wr + (chunk << 1)) & (kTxRingWords - 1u);
            rem -= chunk;
        }
    } else if (wps == 4u) {
        // Slave G.994.1 & Slave 552 kHz DMT (552 kHz -> 2.208 MHz words, 35.328 MHz PDM).
        // In DMT mode (!g994_mode_), also populate the 1.104 MHz linear echo reference ring
        // (2 ref samples per 552 kHz TX sample = exact 2 PDM words per ref sample).
        const int16_t* src = samples_q15;
        size_t rem = count;
        while (rem > 0) {
            size_t chunk = (kTxRingWords - wr) >> 2;
            if (store_ref) {
                const size_t ref_chunk = (kTxRefSamples - ref_wr) >> 1;
                if (ref_chunk < chunk) chunk = ref_chunk;
            }
            if (chunk > rem) chunk = rem;
            uint32_t* dst = &tx_ring_[wr];
            if (store_ref) {
                int16_t* rdst = &tx_ref_ring_[ref_wr];
                for (size_t i = 0; i < chunk; ++i) {
                    const int32_t s = *src++;
                    rdst[0] = static_cast<int16_t>((prev_s + s) >> 1);
                    rdst[1] = static_cast<int16_t>(s);
                    rdst += 2;
                    prev_s = s;
                    const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
                    const uint32_t m = (prev + x) >> 1;
                    residual += m; const uint32_t w0 = lut[residual >> 10]; residual &= 1023u;
                    residual += m; const uint32_t w1 = lut[residual >> 10]; residual &= 1023u;
                    residual += x; const uint32_t w2 = lut[residual >> 10]; residual &= 1023u;
                    residual += x; const uint32_t w3 = lut[residual >> 10]; residual &= 1023u;
                    dst[0] = w0; dst[1] = w1; dst[2] = w2; dst[3] = w3;
                    dst += 4;
                    prev = x;
                }
                ref_wr = (ref_wr + (chunk << 1)) & (kTxRefSamples - 1u);
            } else {
                for (size_t i = 0; i < chunk; ++i) {
                    const int32_t s = *src++;
                    const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
                    const uint32_t m = (prev + x) >> 1;
                    residual += m; const uint32_t w0 = lut[residual >> 10]; residual &= 1023u;
                    residual += m; const uint32_t w1 = lut[residual >> 10]; residual &= 1023u;
                    residual += x; const uint32_t w2 = lut[residual >> 10]; residual &= 1023u;
                    residual += x; const uint32_t w3 = lut[residual >> 10]; residual &= 1023u;
                    dst[0] = w0; dst[1] = w1; dst[2] = w2; dst[3] = w3;
                    dst += 4;
                    prev = x;
                }
            }
            wr = (wr + (chunk << 2)) & (kTxRingWords - 1u);
            rem -= chunk;
        }
    } else {
        // wps == 8u (Slave DMT: 276 kHz -> 2.208 MHz words, 35.328 MHz PDM).
        // 4-tap Catmull-Rom midpoint (276 -> 552 kHz) suppresses the 203-246 kHz linear
        // interpolation image that otherwise aliases directly into Slave's 160-203 kHz RX band.
        for (size_t i = 0; i < count; ++i) {
            const int32_t s_m1 = prev2_s;
            const int32_t s_0  = prev_s;
            const int32_t s_1  = samples_q15[i];
            const int32_t s_2  = (i + 1u < count) ? static_cast<int32_t>(samples_q15[i + 1u]) : s_1;
            int32_t mid = (9 * (s_0 + s_1) - (s_m1 + s_2) + 8) >> 4;
            if (mid > 32767) mid = 32767; else if (mid < -32767) mid = -32767;

            int16_t* rdst = &tx_ref_ring_[ref_wr];
            rdst[0] = static_cast<int16_t>((s_0 + mid) >> 1);
            rdst[1] = static_cast<int16_t>(mid);
            rdst[2] = static_cast<int16_t>((mid + s_1) >> 1);
            rdst[3] = static_cast<int16_t>(s_1);
            ref_wr = (ref_wr + 4u) & (kTxRefSamples - 1u);

            const uint32_t x_mid = static_cast<uint32_t>(mid + 32768) >> 2;
            const uint32_t x_1   = static_cast<uint32_t>(s_1 + 32768) >> 2;
            const uint32_t q1 = (prev + x_mid) >> 1;
            const uint32_t q3 = (x_mid + x_1) >> 1;
            uint32_t* dst = &tx_ring_[wr];
            // 4 quarter-segments x 2 PDM words = 8 words (smooth 1.104 MHz interpolation).
            residual += q1;    dst[0] = lut[residual >> 10]; residual &= 1023u;
            residual += q1;    dst[1] = lut[residual >> 10]; residual &= 1023u;
            residual += x_mid; dst[2] = lut[residual >> 10]; residual &= 1023u;
            residual += x_mid; dst[3] = lut[residual >> 10]; residual &= 1023u;
            residual += q3;    dst[4] = lut[residual >> 10]; residual &= 1023u;
            residual += q3;    dst[5] = lut[residual >> 10]; residual &= 1023u;
            residual += x_1;   dst[6] = lut[residual >> 10]; residual &= 1023u;
            residual += x_1;   dst[7] = lut[residual >> 10]; residual &= 1023u;
            prev = x_1;
            prev2_s = s_0;
            prev_s = s_1;
            wr = (wr + 8u) & (kTxRingWords - 1u);
        }
    }
    tx_wr_idx_ = wr;
    tx_ref_wr_idx_ = ref_wr;
    sd_e1_ = static_cast<int32_t>(residual);
    prev_xs_ = static_cast<int32_t>(prev);
    prev_s_ = prev_s;
    prev2_s_ = prev2_s;
}

size_t SPLDSL_RAM_FUNC(PicoFddHal::exchange_block)(const int16_t* tx_samples_q15, size_t tx_count,
                                                   int16_t* out_rx_q15, size_t max_rx,
                                                   int16_t* out_echo_q15) {
    if (!running_) return 0;

    // Pre-extract the crystal-locked 414 kHz local TX echo reference from the 1.104 MHz
    // linear TX ring BEFORE writing the next TX block so tx_wr_idx_ can never overwrite
    // the 1-symbol-old echo samples (exact ratio: 682,663 / 256,000 = 2 + 170,663/256,000).
    // The RP2350 ADC clock (414,002.22 Hz) runs +5.37 ppm faster than the 1.104 MHz PIO TX
    // clock (+2.22 samples/s). Whenever the RX ring backlog reaches +8 samples ahead of
    // rx_block_samples_, drain +1 extra ADC sample (and matching +1 echo sample) so the RX
    // ring never overflows over indefinite Showtime runs.
    const uintptr_t rx_base = reinterpret_cast<uintptr_t>(rx_ring_);
    size_t n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;
    if (!g994_mode_ && rx_block_samples_ + 1u <= max_rx) {
        const size_t rx_wr_pre = ((dma_hw->ch[rx_dma_chan_].write_addr - rx_base) >> 1) & (kRxRingSamples - 1u);
        const size_t avail_pre = (rx_wr_pre - rx_rd_idx_) & (kRxRingSamples - 1u);
        if (avail_pre >= rx_block_samples_ + 8u && avail_pre < kRxRingSamples - 16u) {
            n_rx = rx_block_samples_ + 1u;
        }
    }

    uint32_t work_us = 0;
    // Exact 1.104 MHz / f_adc fractional step in Q32:
    // (682,663 / 256,000 - 2) * 2^32 = 2,863,250,014.21 -> 0xAAA9BA5Eu (0.07 ref samples/hr).
    constexpr uint32_t kEchoStepFracQ32 =
        static_cast<uint32_t>(((170663ULL << 32) + 128000ULL) / 256000ULL);
    auto fill_echo = [&](size_t count) {
        uint32_t ei = echo_ref_idx_;
        uint32_t er = echo_ref_rem_;
        const int16_t* ref = tx_ref_ring_;
        int16_t* dst = out_echo_q15;
        constexpr uint32_t kMask = kTxRefSamples - 1u;
        size_t i = 0;
        for (; i + 1u < count; i += 2u) {
            const int32_t a0 = ref[ei];
            const int32_t b0 = ref[(ei + 1u) & kMask];
            const uint32_t ner0 = er + kEchoStepFracQ32;
            const uint32_t ei1 = (ei + 2u + (ner0 < er ? 1u : 0u)) & kMask;
            const int32_t a1 = ref[ei1];
            const int32_t b1 = ref[(ei1 + 1u) & kMask];
            const uint32_t ner1 = ner0 + kEchoStepFracQ32;
            dst[0] = static_cast<int16_t>(a0 + (((b0 - a0) * static_cast<int32_t>(er >> 24)) >> 8));
            dst[1] = static_cast<int16_t>(a1 + (((b1 - a1) * static_cast<int32_t>(ner0 >> 24)) >> 8));
            dst += 2;
            ei = (ei1 + 2u + (ner1 < ner0 ? 1u : 0u)) & kMask;
            er = ner1;
        }
        if (i < count) {
            const int32_t a = ref[ei];
            const int32_t b = ref[(ei + 1u) & kMask];
            *dst++ = static_cast<int16_t>(a + (((b - a) * static_cast<int32_t>(er >> 24)) >> 8));
            const uint32_t next_er = er + kEchoStepFracQ32;
            ei = (ei + 2u + (next_er < er ? 1u : 0u)) & kMask;
            er = next_er;
        }
        echo_ref_idx_ = ei;
        echo_ref_rem_ = er;
    };
    bool echo_filled = false;
    if (out_echo_q15 && !g994_mode_ && echo_pos_locked_) {
        const uint32_t w0 = time_us_32();
        fill_echo(n_rx);
        work_us += time_us_32() - w0;
        echo_filled = true;
    }

    // 2. Write next TX block into the hardware TX ring — NEVER skip a TX block!
    const size_t n_tx = (tx_count < tx_block_samples_) ? tx_count : tx_block_samples_;
    const size_t tx_words = n_tx * words_per_sample_;
    const uintptr_t tx_base = reinterpret_cast<uintptr_t>(tx_ring_);
    const size_t max_queued = g994_mode_ ? (tx_words + (tx_words >> 1))
                                         : (2u * tx_words + (tx_words >> 1));
    while (true) {
        size_t tx_rd = ((dma_hw->ch[tx_dma_chan_].read_addr - tx_base) >> 2) & (kTxRingWords - 1u);
        size_t queued = (tx_wr_idx_ - tx_rd) & (kTxRingWords - 1u);
        if (queued > kTxRingWords - 512u) {
            ++tx_stalls_;
            const size_t new_wr = ((tx_rd + tx_words * 2u) & ~7u) & (kTxRingWords - 1u);
            const size_t delta_w = (new_wr - tx_wr_idx_) & (kTxRingWords - 1u);
            tx_wr_idx_ = new_wr;
            tx_ref_wr_idx_ = (tx_ref_wr_idx_ + (delta_w >> 1)) & (kTxRefSamples - 1u);
            echo_pos_locked_ = false;
            echo_filled = false;
            break;
        }
        if (queued < max_queued) break;
        tight_loop_contents();
    }
    {
        const uint32_t w0 = time_us_32();
        expand_pdm_16bit_ring(tx_samples_q15, n_tx, out_echo_q15 != nullptr && !g994_mode_);
        work_us += time_us_32() - w0;
    }

    if (pio_->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm_))) {
        ++tx_stalls_;
        pio_->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm_);
    }

    // 3. Wait for `n_rx` new ADC samples in hardware RX ring (paced by exact ADC clock!).
    size_t avail = 0;
    size_t tx_rd_snap = 0;
    size_t tx_fifo_snap = 0;
    while (true) {
        size_t rx_wr = ((dma_hw->ch[rx_dma_chan_].write_addr - rx_base) >> 1) & (kRxRingSamples - 1u);
        avail = (rx_wr - rx_rd_idx_) & (kRxRingSamples - 1u);
        if (avail >= n_rx) {
            tx_rd_snap = ((dma_hw->ch[tx_dma_chan_].read_addr - tx_base) >> 2) & (kTxRingWords - 1u);
            tx_fifo_snap = pio_sm_get_tx_fifo_level(pio_, sm_);
            break;
        }
        tight_loop_contents();
    }

    if (adc_hw->fcs & ADC_FCS_OVER_BITS) {
        ++adc_overs_;
        adc_hw->fcs |= ADC_FCS_OVER_BITS;
    }

    bool slipped = false;
    if (avail >= kRxRingSamples - 16u) {
        // The RX ring nearly overflowed: Core 1 missed the 246.377 us symbol budget and the
        // resync discards the backlog. Count it so the console can expose symbol overruns.
        ++rx_slips_;
        n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;
        rx_rd_idx_ = (rx_rd_idx_ + avail - n_rx) & (kRxRingSamples - 1u);
        avail = n_rx;
        echo_pos_locked_ = false;
        echo_filled = false;
        slipped = true;
    }

    const uint32_t w_rx0 = time_us_32();
    {
        size_t rd = rx_rd_idx_;
        int16_t* dst = out_rx_q15;
        size_t rem = n_rx;
        while (rem > 0) {
            size_t chunk = kRxRingSamples - rd;
            if (chunk > rem) chunk = rem;
            const uint16_t* src = &rx_ring_[rd];
            size_t i = 0;
            for (; i + 3u < chunk; i += 4u) {
                dst[0] = static_cast<int16_t>((static_cast<int32_t>(src[0] & 0x0FFFu) - 2048) << 4);
                dst[1] = static_cast<int16_t>((static_cast<int32_t>(src[1] & 0x0FFFu) - 2048) << 4);
                dst[2] = static_cast<int16_t>((static_cast<int32_t>(src[2] & 0x0FFFu) - 2048) << 4);
                dst[3] = static_cast<int16_t>((static_cast<int32_t>(src[3] & 0x0FFFu) - 2048) << 4);
                src += 4;
                dst += 4;
            }
            for (; i < chunk; ++i) {
                *dst++ = static_cast<int16_t>((static_cast<int32_t>(*src++ & 0x0FFFu) - 2048) << 4);
            }
            rd = (rd + chunk) & (kRxRingSamples - 1u);
            rem -= chunk;
        }
        rx_rd_idx_ = rd;
    }

    if (out_echo_q15 && !g994_mode_ && !echo_filled) {
        // Lock echo_ref_idx_ on any non-slip block: tx_ref_ring_ holds 7.53 symbols
        // (> 5-symbol rx_ring_) decoupled from tx_ring_'s 3.76-symbol wrap.
        if (!slipped) {
            const int32_t queued_w = static_cast<int32_t>((tx_wr_idx_ - tx_rd_snap) & (kTxRingWords - 1u));
            const int32_t back_w = queued_w + static_cast<int32_t>(tx_fifo_snap) + 1;
            // 2 DMT TX words per 1.104 MHz ref sample; +12 half-samples = +6 ref samples (+2.25 ADC lead).
            const int64_t pin_h = static_cast<int64_t>(tx_ref_wr_idx_) * 2LL - static_cast<int64_t>(back_w) + 12LL;
            const int64_t now_num = pin_h * 128000LL;
            const int64_t start_num = now_num - static_cast<int64_t>(avail) * 682663LL;
            int64_t start_s = start_num / 256000LL;
            int64_t start_r = start_num % 256000LL;
            if (start_r < 0) {
                --start_s;
                start_r += 256000LL;
            }
            echo_ref_idx_ = static_cast<uint32_t>(start_s) & (kTxRefSamples - 1u);
            echo_ref_rem_ = static_cast<uint32_t>((static_cast<uint64_t>(start_r) << 32) / 256000ULL);
            echo_pos_locked_ = true;
            fill_echo(n_rx);
            echo_drift_words_ = 0;
        } else {
            for (size_t i = 0; i < n_rx; ++i) {
                out_echo_q15[i] = 0;
#if defined(__GNUC__)
                __asm__ volatile("" : : "r"(out_echo_q15) : "memory");
#endif
            }
        }
    } else if (out_echo_q15 && !g994_mode_ && echo_filled) {
        // Measure signed drift in 1.104 MHz ref samples between echo_ref_idx_ (just
        // after consuming n_rx samples) and hardware pin position minus (avail - n_rx).
        const int32_t queued_w = static_cast<int32_t>((tx_wr_idx_ - tx_rd_snap) & (kTxRingWords - 1u));
        const int32_t back_w = queued_w + static_cast<int32_t>(tx_fifo_snap) + 1;
        const int32_t pin_h = static_cast<int32_t>(tx_ref_wr_idx_) * 2 - back_w + 12;
        const int32_t rem_adc = static_cast<int32_t>(avail) - static_cast<int32_t>(n_rx);
        const int32_t expected = (pin_h >> 1) - ((rem_adc * 8 + 1) / 3);
        int32_t diff = static_cast<int32_t>((echo_ref_idx_ - static_cast<uint32_t>(expected)) & (kTxRefSamples - 1u));
        if (diff >= static_cast<int32_t>(kTxRefSamples / 2u)) diff -= static_cast<int32_t>(kTxRefSamples);
        echo_drift_words_ = diff;
    }
    work_us += time_us_32() - w_rx0;
    hal_work_us_ = work_us;

    return n_rx;
}

} // namespace spldsl::pico

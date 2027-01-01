#include "pico_fdd_hal.hpp"
#include "sigma_delta_tx.hpp"
#include "spldsl/g994_1.hpp"

#include <cstring>
#include <initializer_list>
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/regs/dreq.h"
#include "hardware/resets.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "hardware/structs/timer.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"

namespace spldsl::pico {

PicoFddHal::PicoFddHal(bool is_atu_c, uint tx_pos_gpio, uint tx_neg_gpio,
                       uint rx_pos_gpio, uint rx_neg_gpio)
    : is_atu_c_(is_atu_c),
      tx_pos_gpio_(tx_pos_gpio),
      tx_neg_gpio_(tx_neg_gpio),
      rx_pos_gpio_(rx_pos_gpio),
      rx_neg_gpio_(rx_neg_gpio),
      adc_input_(rx_pos_gpio - 26) {}

bool PicoFddHal::init() {
    if (inited_) return true;

    // Configure clk_hstx = pll_sys / 4 = 31.050 MHz EVEN divider (exact 50.0% duty cycle!)
    // -> 62.100 MHz DDR PDM (30 bits/word -> 2.070 MHz word rate = 5x ADC rate, 0 ppm, 0 jitter).
    clock_configure_int_divider(clk_hstx, 0,
                                CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                                kG992SysClockKhz * 1000u, 4u);
    reset_unreset_block_num_wait_blocking(RESET_HSTX);

    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    // Explicitly initialize Line- (GPIO27 / ADC1) High-Z (ISO=0, PDE=0, IE=0) for symmetric loading.
    adc_gpio_init(rx_neg_gpio_);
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
    // Park clk_adc and clk_hstx safely on 48 MHz pll_usb before any pll_sys reconfiguration.
    clock_configure_int_divider(clk_adc, 0,
                                CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                48000000u, 1u);
    clock_configure_int_divider(clk_hstx, 0,
                                CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                48000000u, 1u);
    inited_ = false;
}

void PicoFddHal::set_offline() {
    // Stop peripherals FIRST so DREQ_HSTX and DREQ_ADC stop firing before aborting endless DMA.
    hstx_ctrl_hw->csr = 0;
    adc_run(false);

    if (running_) {
        dma_channel_cleanup(tx_dma_chan_);
        dma_channel_cleanup(rx_dma_chan_);
        running_ = false;
    }

    for (int guard = 0; guard < 1000 && !(adc_hw->cs & ADC_CS_READY_BITS); ++guard) {
        tight_loop_contents();
    }
    while (!adc_fifo_is_empty()) {
        (void)adc_fifo_get();
    }

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_set_function(pin, GPIO_FUNC_NULL);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false);
    }
}

void SPLDSL_RAM_FUNC(PicoFddHal::set_block_sizes)(size_t tx_samples, size_t rx_samples) {
    if (tx_samples > 0) tx_block_samples_ = tx_samples;
    if (!g994_mode_) {
        // TX and RX share the exact same 124.200 MHz pll_sys clock domain in DMT mode
        // (82.800 MHz DDR TX & 414.000 kHz ADC RX = 0.000 ppm locked).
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
        rx_block_samples_ = g994::kRxBlock;
        // G.994.1 A43 requires 444.1875 kHz nominal RX (> 41.4 MHz / 96), so use 48 MHz pll_usb.
        clock_configure_int_divider(clk_adc, 0,
                                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                    48000000u, 1u);
        // Reset ADC cleanly in the new clock domain so ADC_CS_READY is guaranteed valid.
        adc_init();
        adc_select_input(adc_input_);
        adc_set_round_robin(0);
        adc_set_clkdiv(static_cast<uint32_t>(48000000.0f * 256 / g994::kRxRateHz + 0.5f) / 256.0f - 1.0f);
    } else {
        tx_block_samples_ = is_atu_c_ ? g992::kDsSymLen : g992::kUs552SymLen; // 272 @ 1.104 MHz / 136 @ 552 kHz
        rx_block_samples_ = g992::kRx414SymLen;                               // 102 @ 414.000 kHz exact
        // Exact integer lock: clk_adc = 124.200 MHz / 3 = 41.400 MHz -> div 99 (100 cycles) = 414.000 kHz exact!
        // Zero fractional Bresenham jitter and 0.000 ppm relative to HSTX TX.
        clock_configure_int_divider(clk_adc, 0,
                                    CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                                    kG992SysClockKhz * 1000u, 3u);
        // Reset ADC cleanly in the new clock domain so ADC_CS_READY is guaranteed valid.
        adc_init();
        adc_select_input(adc_input_);
        adc_set_round_robin(0);
        adc_set_clkdiv(99.0f);
    }

    // clk_hstx stays locked at 124.200 MHz / 4 = 31.050 MHz (62.100 MHz DDR, exact 50% duty) from init();
    // reset HSTX block to cleanly flush FIFO and shift counter without glitching clk_hstx.
    reset_unreset_block_num_wait_blocking(RESET_HSTX);

    // Configure HSTX DDR complementary outputs on GPIO12 (TX+) & GPIO13 (TX-, hardware INV):
    // 2 bits per clk_hstx cycle (SEL_P = bit 0, SEL_N = bit 1), SHIFT = 2, N_SHIFTS = 15 -> 30 bits/word.
    const uint bit_pos = tx_pos_gpio_ - 12u;
    const uint bit_neg = tx_neg_gpio_ - 12u;
    hstx_ctrl_hw->bit[bit_pos] = (0u << HSTX_CTRL_BIT0_SEL_P_LSB) |
                                 (1u << HSTX_CTRL_BIT0_SEL_N_LSB);
    hstx_ctrl_hw->bit[bit_neg] = (0u << HSTX_CTRL_BIT0_SEL_P_LSB) |
                                 (1u << HSTX_CTRL_BIT0_SEL_N_LSB) |
                                 HSTX_CTRL_BIT0_INV_BITS;
    hstx_ctrl_hw->csr = (15u << HSTX_CTRL_CSR_N_SHIFTS_LSB) |
                        (2u << HSTX_CTRL_CSR_SHIFT_LSB);

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_set_function(pin, GPIO_FUNC_HSTX);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false); // Keep digital input Schmitt triggers off during 62.1 MHz TX
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }

    // Pre-fill exact 50% duty-cycle midscale PDM in entire TX ring.
    for (size_t w = 0; w < kTxRingWords; ++w) {
        tx_ring_[w] = kMidscaleHstx30Word;
    }
    std::memset(tx_ref_ring_, 0, sizeof(tx_ref_ring_));
    std::memset(rx_ring_, 0, sizeof(rx_ring_));
    prev_u_ = 256;
    prev_s_ = 0;
    sd_res_ = 128;

    // Both endpoints emit 15 words per 8 ATU-C samples (or per 4 ATU-R samples):
    // 480 words per G.994.1 block, 510 words per DMT symbol (480 words without CP).
    const size_t tx_words_init = is_atu_c_ ? ((tx_block_samples_ >> 3) * 15u)
                                           : ((tx_block_samples_ >> 2) * 15u);
    tx_wr_idx_ = (g994_mode_ ? 1u : 3u) * tx_words_init;
    tx_ref_wr_idx_ = ((tx_wr_idx_ / 15u) * 8u) & (kTxRefSamples - 1u);
    rx_rd_idx_ = 0;
    echo_pos_locked_ = false;
    echo_ref_idx_ = 0;
    echo_ref_rem_ = 0;

    // High-priority hardware-wrapped TX DMA ring (read address wraps every 16384 bytes).
    const uint32_t endless_count = dma_encode_endless_transfer_count();
    dma_channel_config tx_cfg = dma_channel_get_default_config(tx_dma_chan_);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&tx_cfg, true);
    channel_config_set_write_increment(&tx_cfg, false);
    channel_config_set_ring(&tx_cfg, false, kTxRingBits);
    channel_config_set_dreq(&tx_cfg, DREQ_HSTX);
    channel_config_set_high_priority(&tx_cfg, true);
    dma_channel_configure(tx_dma_chan_, &tx_cfg, &hstx_fifo_hw->fifo, tx_ring_, endless_count, false);

    // High-priority hardware-wrapped RX DMA ring (write address wraps every 1024 bytes).
    dma_channel_config rx_cfg = dma_channel_get_default_config(rx_dma_chan_);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    channel_config_set_ring(&rx_cfg, true, kRxRingBits);
    channel_config_set_dreq(&rx_cfg, DREQ_ADC);
    channel_config_set_high_priority(&rx_cfg, true);
    dma_channel_configure(rx_dma_chan_, &rx_cfg, rx_ring_, &adc_hw->fifo, endless_count, false);

    // Pre-load 4 midscale words into the 8-word HSTX FIFO before enabling DMA & HSTX.
    for (int i = 0; i < 4; ++i) {
        hstx_fifo_hw->fifo = kMidscaleHstx30Word;
    }

    adc_fifo_drain();
    adc_hw->fcs = ADC_FCS_EN_BITS | ADC_FCS_DREQ_EN_BITS |
                  (1u << ADC_FCS_THRESH_LSB) | ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS;
    adc_select_input(adc_input_);
    adc_set_round_robin(0);

    dma_channel_start(rx_dma_chan_);
    dma_channel_start(tx_dma_chan_);
    hstx_ctrl_hw->csr |= HSTX_CTRL_CSR_EN_BITS;
    adc_run(true);
    running_ = true;
}

void SPLDSL_RAM_FUNC(PicoFddHal::expand_pdm_hstx_ring)(const int16_t* samples_q15, size_t count,
                                                       bool store_ref) {
    int32_t prev_u = prev_u_;
    int32_t prev_s = prev_s_;
    uint32_t res = sd_res_;
    size_t wr = tx_wr_idx_;
    size_t ref_wr = tx_ref_wr_idx_;
    const uint32_t* lut = kPdm30;

    if (is_atu_c_) {
        // Master G.994.1 and Master DMT: 1.104 MHz -> 2.070 MHz noise shaping -> 62.100 MHz DDR.
        // 8 samples -> 15 HSTX words; single-pass SRAM loop with inline echo-ref write.
        size_t rem = count >> 3;
        const int16_t* src = samples_q15;
        while (rem > 0) {
            size_t space_blk = (kTxRingWords - wr) / 15u;
            if (store_ref && space_blk > 0) {
                const size_t ref_blk = (kTxRefSamples - ref_wr) >> 3;
                if (ref_blk < space_blk) space_blk = ref_blk;
            }
            if (space_blk > 0) {
                if (space_blk > rem) space_blk = rem;
                uint32_t* dst = &tx_ring_[wr];
                if (store_ref) {
                    uint32_t* rdst32 = reinterpret_cast<uint32_t*>(&tx_ref_ring_[ref_wr]);
                    const uint32_t* src32 = reinterpret_cast<const uint32_t*>(src);
                    for (size_t b = 0; b < space_blk; ++b) {
                        hstx_encode_8_1104k_ref(src32, rdst32, prev_u, res, lut, dst);
                        src32 += 4;
                        rdst32 += 4;
                        dst += 15;
                    }
                    src = reinterpret_cast<const int16_t*>(src32);
                    ref_wr = (ref_wr + (space_blk << 3)) & (kTxRefSamples - 1u);
                } else {
                    for (size_t b = 0; b < space_blk; ++b) {
                        hstx_encode_8_1104k(src, prev_u, res, lut, dst);
                        src += 8;
                        dst += 15;
                    }
                }
                wr = (wr + space_blk * 15u) & (kTxRingWords - 1u);
                rem -= space_blk;
            } else {
                uint32_t tmp[15];
                if (store_ref) {
                    for (size_t j = 0; j < 8u; ++j) {
                        tx_ref_ring_[ref_wr] = src[j];
                        ref_wr = (ref_wr + 1u) & (kTxRefSamples - 1u);
                    }
                }
                hstx_encode_8_1104k(src, prev_u, res, lut, tmp);
                src += 8;
                for (size_t k = 0; k < 15u; ++k) {
                    tx_ring_[wr] = tmp[k];
                    wr = (wr + 1u) & (kTxRingWords - 1u);
                }
                --rem;
            }
        }
    } else {
        // Slave G.994.1 & Slave 552 kHz DMT: 552 kHz -> 2.070 MHz noise shaping -> 62.100 MHz DDR.
        // 4 samples -> 15 HSTX words; zero multiplies/divisions in hot loop.
        size_t rem = count >> 2;
        const int16_t* src = samples_q15;
        while (rem > 0) {
            size_t space_blk = (kTxRingWords - wr) / 15u;
            if (store_ref && space_blk > 0) {
                const size_t ref_blk = (kTxRefSamples - ref_wr) >> 3;
                if (ref_blk < space_blk) space_blk = ref_blk;
            }
            if (space_blk > 0) {
                if (space_blk > rem) space_blk = rem;
                uint32_t* dst = &tx_ring_[wr];
                if (store_ref) {
                    int16_t* rdst = &tx_ref_ring_[ref_wr];
                    for (size_t b = 0; b < space_blk; ++b) {
                        for (size_t j = 0; j < 4u; ++j) {
                            const int32_t s = src[j];
                            rdst[0] = static_cast<int16_t>((prev_s + s) >> 1);
                            rdst[1] = static_cast<int16_t>(s);
                            rdst += 2;
                            prev_s = s;
                        }
                        hstx_encode_4_552k(src, prev_u, res, lut, dst);
                        src += 4;
                        dst += 15;
                    }
                    ref_wr = (ref_wr + (space_blk << 3)) & (kTxRefSamples - 1u);
                } else {
                    for (size_t b = 0; b < space_blk; ++b) {
                        hstx_encode_4_552k(src, prev_u, res, lut, dst);
                        src += 4;
                        dst += 15;
                    }
                }
                wr = (wr + space_blk * 15u) & (kTxRingWords - 1u);
                rem -= space_blk;
            } else {
                uint32_t tmp[15];
                if (store_ref) {
                    for (size_t j = 0; j < 4u; ++j) {
                        const int32_t s = src[j];
                        tx_ref_ring_[ref_wr] = static_cast<int16_t>((prev_s + s) >> 1);
                        tx_ref_ring_[(ref_wr + 1u) & (kTxRefSamples - 1u)] = static_cast<int16_t>(s);
                        ref_wr = (ref_wr + 2u) & (kTxRefSamples - 1u);
                        prev_s = s;
                    }
                }
                hstx_encode_4_552k(src, prev_u, res, lut, tmp);
                src += 4;
                for (size_t k = 0; k < 15u; ++k) {
                    tx_ring_[wr] = tmp[k];
                    wr = (wr + 1u) & (kTxRingWords - 1u);
                }
                --rem;
            }
        }
    }

    tx_wr_idx_ = wr;
    tx_ref_wr_idx_ = ref_wr;
    prev_u_ = prev_u;
    prev_s_ = prev_s;
    sd_res_ = res;
}

size_t SPLDSL_RAM_FUNC(PicoFddHal::exchange_block)(const int16_t* tx_samples_q15, size_t tx_count,
                                                   int16_t* out_rx_q15, size_t max_rx,
                                                   int16_t* out_echo_q15) {
    if (!running_) return 0;

    // 1. Pre-extract the crystal-locked 414.000 kHz local TX echo reference from the 1.104 MHz
    // linear TX ring BEFORE writing the next TX block. Both clk_hstx and clk_adc derive from
    // pll_sys = 124.200 MHz / 3 = 41.400 MHz, so the ratio is EXACTLY 8/3 = 2 + 2/3 (0.000 ppm!).
    const uintptr_t rx_base = reinterpret_cast<uintptr_t>(rx_ring_);
    size_t n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;

    uint32_t work_us = 0;
    // Exact 1.104 MHz / 414.000 kHz step is 8/3 = 2 + 2/3 (0.000 ppm locked!).
    // Every 3 ADC samples advance by EXACTLY 8 ref samples with constant Q8 weights (w0, w1, w2).
    constexpr uint32_t kEchoStepFracQ32 = static_cast<uint32_t>(((2ULL << 32) + 1ULL) / 3ULL);
    auto fill_echo = [&](size_t count) {
        uint32_t ei = echo_ref_idx_;
        uint32_t er = echo_ref_rem_;
        const int16_t* ref = tx_ref_ring_;
        int16_t* dst = out_echo_q15;
        constexpr uint32_t kMask = kTxRefSamples - 1u;
        const uint32_t er1 = er + kEchoStepFracQ32;
        const uint32_t o1 = 2u + (er1 < er ? 1u : 0u);
        const uint32_t er2 = er1 + kEchoStepFracQ32;
        const uint32_t o2 = o1 + 2u + (er2 < er1 ? 1u : 0u);
        const int32_t w0 = static_cast<int32_t>(er >> 24);
        const int32_t w1 = static_cast<int32_t>(er1 >> 24);
        const int32_t w2 = static_cast<int32_t>(er2 >> 24);
        size_t i = 0;
        for (; i + 2u < count; i += 3u) {
            if (ei + 8u < kTxRefSamples) {
                const int16_t* r = ref + ei;
                const int32_t a0 = r[0], b0 = r[1];
                const int32_t a1 = r[o1], b1 = r[o1 + 1u];
                const int32_t a2 = r[o2], b2 = r[o2 + 1u];
                dst[0] = static_cast<int16_t>(a0 + (((b0 - a0) * w0) >> 8));
                dst[1] = static_cast<int16_t>(a1 + (((b1 - a1) * w1) >> 8));
                dst[2] = static_cast<int16_t>(a2 + (((b2 - a2) * w2) >> 8));
            } else {
                const int32_t a0 = ref[ei], b0 = ref[(ei + 1u) & kMask];
                const uint32_t i1 = (ei + o1) & kMask;
                const int32_t a1 = ref[i1], b1 = ref[(i1 + 1u) & kMask];
                const uint32_t i2 = (ei + o2) & kMask;
                const int32_t a2 = ref[i2], b2 = ref[(i2 + 1u) & kMask];
                dst[0] = static_cast<int16_t>(a0 + (((b0 - a0) * w0) >> 8));
                dst[1] = static_cast<int16_t>(a1 + (((b1 - a1) * w1) >> 8));
                dst[2] = static_cast<int16_t>(a2 + (((b2 - a2) * w2) >> 8));
            }
            dst += 3;
            ei = (ei + 8u) & kMask;
        }
        for (; i < count; ++i) {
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
        const uint32_t w0 = timer_hw->timerawl;
        fill_echo(n_rx);
        work_us += timer_hw->timerawl - w0;
        echo_filled = true;
    }

    // 2. Write next TX block into the hardware TX ring — NEVER skip a TX block!
    const size_t n_tx = (tx_count < tx_block_samples_) ? tx_count : tx_block_samples_;
    const size_t tx_words = is_atu_c_ ? ((n_tx >> 3) * 15u) : ((n_tx >> 2) * 15u);
    const uintptr_t tx_base = reinterpret_cast<uintptr_t>(tx_ring_);
    const size_t max_queued = g994_mode_ ? (tx_words + (tx_words >> 1))
                                         : (2u * tx_words + (tx_words >> 1));
    if (tx_words > 0) {
        while (true) {
            size_t tx_rd = ((dma_hw->ch[tx_dma_chan_].read_addr - tx_base) >> 2) & (kTxRingWords - 1u);
            size_t queued = (tx_wr_idx_ - tx_rd) & (kTxRingWords - 1u);
            if (queued > kTxRingWords - 512u) {
                ++tx_stalls_;
                size_t target_wr = (tx_rd + tx_words * 2u) & (kTxRingWords - 1u);
                size_t delta_w = (target_wr - tx_wr_idx_) & (kTxRingWords - 1u);
                delta_w -= (delta_w % 15u);
                tx_wr_idx_ = (tx_wr_idx_ + delta_w) & (kTxRingWords - 1u);
                tx_ref_wr_idx_ = (tx_ref_wr_idx_ + (delta_w / 15u) * 8u) & (kTxRefSamples - 1u);
                echo_pos_locked_ = false;
                echo_filled = false;
                break;
            }
            if (queued < max_queued) break;
            tight_loop_contents();
        }
        const uint32_t w0 = timer_hw->timerawl;
        expand_pdm_hstx_ring(tx_samples_q15, n_tx, out_echo_q15 != nullptr && !g994_mode_);
        work_us += timer_hw->timerawl - w0;
    }

    if (hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS) {
        ++tx_stalls_;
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
            tx_fifo_snap = hstx_fifo_hw->stat & HSTX_FIFO_STAT_LEVEL_BITS;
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

    const uint32_t w_rx0 = timer_hw->timerawl;
    {
        size_t rd = rx_rd_idx_;
        int16_t* dst = out_rx_q15;
        size_t rem = n_rx;
        while (rem > 0) {
            size_t chunk = kRxRingSamples - rd;
            if (chunk > rem) chunk = rem;
            const uint16_t* src = &rx_ring_[rd];
            size_t i = 0;
            if ((rd & 1u) == 0u && (reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) {
                const uint32_t* s32 = reinterpret_cast<const uint32_t*>(src);
                uint32_t* d32 = reinterpret_cast<uint32_t*>(dst);
                for (; i + 1u < chunk; i += 2u) {
                    const uint32_t p = *s32++;
                    const uint32_t v0 = static_cast<uint16_t>((static_cast<int32_t>(p & 0x0FFFu) - 2048) << 4);
                    const uint32_t v1 = static_cast<uint16_t>((static_cast<int32_t>((p >> 16) & 0x0FFFu) - 2048) << 4);
                    *d32++ = v0 | (v1 << 16);
                }
                src = reinterpret_cast<const uint16_t*>(s32);
                dst = reinterpret_cast<int16_t*>(d32);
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
        // Lock echo_ref_idx_ on any non-slip block: 15 HSTX words = 8 ref samples @ 1.104 MHz,
        // and 1 ADC sample @ 414.000 kHz = 8/3 = 40/15 ref samples = exactly 5 HSTX words.
        if (!slipped) {
            const int32_t queued_w = static_cast<int32_t>((tx_wr_idx_ - tx_rd_snap) & (kTxRingWords - 1u));
            const int32_t back_w = queued_w + static_cast<int32_t>(tx_fifo_snap) + 1;
            // +90 fifteenth-samples = +6 ref samples (+2.25 ADC causal lead for FIR echo canceller).
            const int64_t pin_15 = static_cast<int64_t>(tx_ref_wr_idx_) * 15LL - static_cast<int64_t>(back_w) * 8LL + 90LL;
            const int64_t start_15 = pin_15 - static_cast<int64_t>(avail) * 40LL;
            int64_t start_s = start_15 / 15LL;
            int64_t start_r = start_15 % 15LL;
            if (start_r < 0) {
                --start_s;
                start_r += 15LL;
            }
            echo_ref_idx_ = static_cast<uint32_t>(start_s) & (kTxRefSamples - 1u);
            echo_ref_rem_ = static_cast<uint32_t>((static_cast<uint64_t>(start_r) << 32) / 15ULL);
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
        // Measure signed drift in 1.104 MHz ref samples periodically (for CLI telemetry only).
        if ((++echo_drift_div_ & 15u) == 0u) {
            const int32_t queued_w = static_cast<int32_t>((tx_wr_idx_ - tx_rd_snap) & (kTxRingWords - 1u));
            const int32_t back_w = queued_w + static_cast<int32_t>(tx_fifo_snap) + 1;
            const int32_t pin_15 = static_cast<int32_t>(tx_ref_wr_idx_) * 15 - back_w * 8 + 90;
            const int32_t rem_adc = static_cast<int32_t>(avail) - static_cast<int32_t>(n_rx);
            const int32_t expected = (pin_15 / 15) - ((rem_adc * 8 + 1) / 3);
            int32_t diff = static_cast<int32_t>((echo_ref_idx_ - static_cast<uint32_t>(expected)) & (kTxRefSamples - 1u));
            if (diff >= static_cast<int32_t>(kTxRefSamples / 2u)) diff -= static_cast<int32_t>(kTxRefSamples);
            echo_drift_words_ = diff;
        }
    }
    work_us += timer_hw->timerawl - w_rx0;
    hal_work_us_ = work_us;

    return n_rx;
}

} // namespace spldsl::pico

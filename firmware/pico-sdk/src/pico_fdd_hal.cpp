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

// Maximally-distributed 10-bit 1st-order Sigma-Delta PDM patterns for k = 0..10 ones,
// expanded into 20-bit complementary differential pairs (bit0 = TX+, bit1 = TX- = !TX+)
// for PIO `out pins, 2` with autopull at 20 bits!
constexpr uint32_t make_pdm_diff10(uint32_t k) {
    uint32_t out = 0;
    uint32_t acc = 5;
    for (uint32_t b = 0; b < 10; ++b) {
        acc += k;
        uint32_t bit = 0;
        if (acc >= 10) {
            acc -= 10;
            bit = 1;
        }
        uint32_t pair = bit ? 0x1u : 0x2u; // bit0=TX+, bit1=TX-
        out |= (pair << (2u * b));
    }
    return out;
}

constexpr uint32_t SPLDSL_RAM_DATA("pdm10_lut") kPdmDiff10[11] = {
    make_pdm_diff10(0),  make_pdm_diff10(1),  make_pdm_diff10(2),
    make_pdm_diff10(3),  make_pdm_diff10(4),  make_pdm_diff10(5),
    make_pdm_diff10(6),  make_pdm_diff10(7),  make_pdm_diff10(8),
    make_pdm_diff10(9),  make_pdm_diff10(10),
};

} // namespace

PicoFddHal::PicoFddHal(bool is_atu_c, uint tx_pos_gpio, uint tx_neg_gpio, uint rx_pos_gpio)
    : is_atu_c_(is_atu_c),
      tx_pos_gpio_(tx_pos_gpio),
      tx_neg_gpio_(tx_neg_gpio),
      rx_pos_gpio_(rx_pos_gpio),
      adc_input_(rx_pos_gpio - 26) {}

bool PicoFddHal::init() {
    pio_offset_ = pio_add_program(pio_, &line_tx_program);
    sm_ = pio_claim_unused_sm(pio_, true);

    pio_sm_config c = line_tx_program_get_default_config(pio_offset_);
    sm_config_set_out_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_set_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_out_shift(&c, true, true, 20); // Shift right, autopull at 20 bits (10 pairs/word)
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

    // Exact integer PIO divider from 110.400 MHz clk_sys (11.040 MHz bit-pair clock on BOTH boards!):
    // - ATU-C (1.104 MHz baseband): clkdiv = 10 -> 11.040 MHz (10 pairs/sample = 1 word/sample)
    // - ATU-R (276 kHz baseband):   clkdiv = 10 -> 11.040 MHz (40 pairs/sample = 4 words/sample,
    //   1.104 MHz noise-shaping rate keeps local TX quantization noise out of 172..276 kHz DS RX band!)
    const float div = 10.0f;
    words_per_sample_ = is_atu_c_ ? 1u : 4u;
    sm_config_set_clkdiv(&c, div);
    pio_sm_init(pio_, sm_, pio_offset_, &c);

    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    adc_select_input(adc_input_);
    adc_set_round_robin(0);

    tx_dma_chan_ = dma_claim_unused_channel(true);
    rx_dma_chan_ = dma_claim_unused_channel(true);

    set_offline();
    return true;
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

void PicoFddHal::configure_phase(bool g994_mode) {
    set_offline();
    g994_mode_ = g994_mode;

    if (g994_mode_) {
        tx_block_samples_ = is_atu_c_ ? 276u : 69u; // 250 us @ 1.104 MHz / 276 kHz
        rx_block_samples_ = 120u;                   // 250 us @ 480 kHz on BOTH boards (65 kHz local-TX guard!)
    } else {
        tx_block_samples_ = is_atu_c_ ? g992::kDsSymLen : g992::kUsSymLen; // 272 / 68 samples
        rx_block_samples_ = g992::kUsSymLen;                               // 68 samples @ 276 kHz
    }

    // Keep clk_adc on 48.000 MHz pll_usb on both RP2040 and RP2350 (100% within datasheet spec):
    // - 480.000 kHz (both boards during G.994.1): DIV = 99.0 -> 48 MHz / 100 = 480,000.00 Hz (0 ppm)
    // - 276.000 kHz (both boards during G.992.2 DMT): DIV = 172.91304 -> 275,998.38 Hz (-5.8 ppm)
    if (g994_mode_) {
        adc_set_clkdiv(99.0f);
    } else {
        adc_set_clkdiv(48000000.0f / 276000.0f - 1.0f);
    }

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        pio_gpio_init(pio_, pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_8MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, true);
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_restart(pio_, sm_);

    // Pre-fill midscale PDM in entire TX ring; position write cursor 1 block ahead of hardware read cursor.
    for (size_t w = 0; w < kTxRingWords; ++w) tx_ring_[w] = kPdmDiff10[5];
    std::memset(rx_ring_, 0, sizeof(rx_ring_));
    sd_e1_ = 0;
    sd_e2_ = 0;
    tx_wr_idx_ = tx_block_samples_ * words_per_sample_;
    rx_rd_idx_ = 0;

    // Hardware-wrapped TX DMA ring (read address wraps every 8192 bytes, never leaves tx_ring_!).
    dma_channel_config tx_cfg = dma_channel_get_default_config(tx_dma_chan_);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&tx_cfg, true);
    channel_config_set_write_increment(&tx_cfg, false);
    channel_config_set_ring(&tx_cfg, false, kTxRingBits);
    channel_config_set_dreq(&tx_cfg, pio_get_dreq(pio_, sm_, true));
    dma_channel_configure(tx_dma_chan_, &tx_cfg, &pio_->txf[sm_], tx_ring_, 0x0FFFFFFFu, false);

    // Hardware-wrapped RX DMA ring (write address wraps every 512 bytes, never leaves rx_ring_!).
    dma_channel_config rx_cfg = dma_channel_get_default_config(rx_dma_chan_);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    channel_config_set_ring(&rx_cfg, true, kRxRingBits);
    channel_config_set_dreq(&rx_cfg, DREQ_ADC);
    dma_channel_configure(rx_dma_chan_, &rx_cfg, rx_ring_, &adc_hw->fifo, 0x0FFFFFFFu, false);

    // Pre-load 4 midscale words in PIO TX FIFO, clear flags, and start both continuous ring DMAs!
    for (int i = 0; i < 4; ++i) pio_sm_put(pio_, sm_, kPdmDiff10[5]);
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

void SPLDSL_RAM_FUNC(PicoFddHal::expand_pdm_10bit_ring)(const int16_t* samples_q15, size_t count) {
    int32_t e1 = sd_e1_;
    int32_t e2 = sd_e2_;
    size_t wr = tx_wr_idx_;
    const bool four_words = (words_per_sample_ == 4u);

    auto step_pdm = [&](int32_t xs) {
        int32_t u = xs + (e1 << 1) - e2;
        int32_t k = (u + 512) >> 10;
        if (k < 0) k = 0; else if (k > 10) k = 10;
        int32_t err = u - (k << 10);
        if (err > 1024) err = 1024; else if (err < -1024) err = -1024;
        e2 = e1; e1 = err;
        tx_ring_[wr] = kPdmDiff10[k];
        wr = (wr + 1u) & (kTxRingWords - 1u);
    };

    for (size_t i = 0; i < count; ++i) {
        int32_t xs = ((static_cast<int32_t>(samples_q15[i]) + 32768) * 5) >> 5;
        step_pdm(xs);
        if (four_words) {
            step_pdm(xs);
            step_pdm(xs);
            step_pdm(xs);
        }
    }

    tx_wr_idx_ = wr;
    sd_e1_ = e1;
    sd_e2_ = e2;
}

size_t SPLDSL_RAM_FUNC(PicoFddHal::exchange_block)(const int16_t* tx_samples_q15, size_t tx_count,
                                                   int16_t* out_rx_q15, size_t max_rx) {
    if (!running_) return 0;

    // 1. Keep continuous ring transfer counts topped up (seamless re-arm well before expiry).
    if (dma_hw->ch[tx_dma_chan_].transfer_count < 65536u) {
        dma_hw->ch[tx_dma_chan_].transfer_count = 0x0FFFFFFFu;
    }
    if (dma_hw->ch[rx_dma_chan_].transfer_count < 65536u) {
        dma_hw->ch[rx_dma_chan_].transfer_count = 0x0FFFFFFFu;
    }

    // 2. Write next TX block into the hardware TX ring — NEVER skip a TX block!
    // If DMA read cursor overtook write cursor (queued > kTxRingWords/2), snap write cursor ahead cleanly
    // instead of waiting for a full ring wrap (~1.5 ms).
    const size_t n_tx = (tx_count < tx_block_samples_) ? tx_count : tx_block_samples_;
    const size_t tx_words = n_tx * words_per_sample_;
    const uintptr_t tx_base = reinterpret_cast<uintptr_t>(tx_ring_);
    while (true) {
        size_t tx_rd = ((dma_hw->ch[tx_dma_chan_].read_addr - tx_base) >> 2) & (kTxRingWords - 1u);
        size_t queued = (tx_wr_idx_ - tx_rd) & (kTxRingWords - 1u);
        if (queued > kTxRingWords / 2u) {
            tx_wr_idx_ = (tx_rd + tx_words) & (kTxRingWords - 1u);
            break;
        }
        if (queued < tx_words * 2u) break;
        tight_loop_contents();
    }
    expand_pdm_10bit_ring(tx_samples_q15, n_tx);

    if (pio_->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm_))) {
        ++tx_stalls_;
        pio_->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm_);
    }

    // 3. Wait for `rx_block_samples_` new ADC samples in hardware RX ring (paced by exact ADC clock!).
    const uintptr_t rx_base = reinterpret_cast<uintptr_t>(rx_ring_);
    size_t avail = 0;
    while (true) {
        size_t rx_wr = ((dma_hw->ch[rx_dma_chan_].write_addr - rx_base) >> 1) & (kRxRingSamples - 1u);
        avail = (rx_wr - rx_rd_idx_) & (kRxRingSamples - 1u);
        if (avail >= rx_block_samples_) break;
        tight_loop_contents();
    }

    if (adc_hw->fcs & ADC_FCS_OVER_BITS) {
        ++adc_overs_;
        adc_hw->fcs |= ADC_FCS_OVER_BITS;
    }

    // If Core 1 ever fell behind by > 1 block, snap read cursor to latest block to avoid stale latency.
    if (avail >= kRxRingSamples - 16u) {
        size_t rx_wr = ((dma_hw->ch[rx_dma_chan_].write_addr - rx_base) >> 1) & (kRxRingSamples - 1u);
        rx_rd_idx_ = (rx_wr - rx_block_samples_) & (kRxRingSamples - 1u);
    }

    const size_t n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;
    size_t rd = rx_rd_idx_;
    for (size_t i = 0; i < n_rx; ++i) {
        int32_t centered = static_cast<int32_t>(rx_ring_[rd] & 0x0FFFu) - 2048;
        out_rx_q15[i] = static_cast<int16_t>(centered << 4);
        rd = (rd + 1u) & (kRxRingSamples - 1u);
    }
    rx_rd_idx_ = (rx_rd_idx_ + rx_block_samples_) & (kRxRingSamples - 1u);
    return n_rx;
}

} // namespace spldsl::pico

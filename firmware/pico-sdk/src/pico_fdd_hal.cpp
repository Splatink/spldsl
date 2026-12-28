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

    // 110.4 MHz system clock gives 11.04 MHz downstream and 5.52 MHz upstream.
    const float div = is_atu_c_ ? 10.0f : 20.0f;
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

void PicoFddHal::set_block_sizes(size_t tx_samples, size_t rx_samples) {
    if (tx_samples > 0) tx_block_samples_ = tx_samples;
    if (rx_samples > 0) rx_block_samples_ = rx_samples;
}

void PicoFddHal::configure_phase(bool g994_mode) {
    set_offline();
    g994_mode_ = g994_mode;

    if (g994_mode_) {
        tx_block_samples_ = is_atu_c_ ? g994::kDsBlock : g994::kUsBlock;
        words_per_sample_ = 1u;
        rx_block_samples_ = g994::kRxBlock;
    } else {
        tx_block_samples_ = is_atu_c_ ? g992::kDsSymLen : g992::kUsSymLen; // 272 / 68 samples
        words_per_sample_ = is_atu_c_ ? 1u : 2u;
        rx_block_samples_ = g992::kRx414SymLen;                            // 102 samples @ 414 kHz (Zone-1 FDD!)
    }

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
    for (size_t w = 0; w < kTxRingWords; ++w) tx_ring_[w] = kPdmDiff10[5];
    std::memset(rx_ring_, 0, sizeof(rx_ring_));
    sd_e1_ = 0;
    prev_xs_ = 5120;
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
    uint32_t residual = sd_e1_;
    uint32_t prev = prev_xs_;
    size_t wr = tx_wr_idx_;
    // Carry fractional pulse counts to the next word. Each word encodes ten
    // complementary pin pairs. Even at full scale the index cannot exceed 10.
    auto emit = [&](uint32_t x) {
        residual += x;
        tx_ring_[wr] = kPdmDiff10[residual >> 10];
        residual &= 1023u;
        wr = (wr + 1u) & (kTxRingWords - 1u);
    };
    const bool interpolate = words_per_sample_ == 2;
    for (size_t i = 0; i < count; ++i) {
        uint32_t x = ((samples_q15[i] + 32768u) * 5u) >> 5;
        if (interpolate) emit((prev + x) >> 1);
        emit(x);
        prev = x;
    }
    tx_wr_idx_ = wr;
    sd_e1_ = residual;
    prev_xs_ = prev;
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

    if (avail >= kRxRingSamples - 16u) {
        // The RX ring nearly overflowed: Core 1 missed the 246.377 us symbol budget and the
        // resync discards the backlog. Count it so the console can expose symbol overruns.
        ++rx_slips_;
        rx_rd_idx_ = (rx_rd_idx_ + avail - rx_block_samples_) & (kRxRingSamples - 1u);
    }

    const size_t n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;
    size_t rd = rx_rd_idx_;
    for (size_t i = 0; i < n_rx; ++i) {
        int32_t centered = static_cast<int32_t>(rx_ring_[rd] & 0x0FFFu) - 2048;
        out_rx_q15[i] = static_cast<int16_t>(centered * 16);
        rd = (rd + 1u) & (kRxRingSamples - 1u);
    }
    rx_rd_idx_ = (rx_rd_idx_ + rx_block_samples_) & (kRxRingSamples - 1u);

    return n_rx;
}

} // namespace spldsl::pico

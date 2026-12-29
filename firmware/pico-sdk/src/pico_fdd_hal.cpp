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
    pio_offset_ = pio_add_program(pio_, &line_tx_program);
    sm_ = pio_claim_unused_sm(pio_, true);

    pio_sm_config c = line_tx_program_get_default_config(pio_offset_);
    sm_config_set_out_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_set_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_out_shift(&c, true, true, 32); // Shift right, autopull at 32 bits (16 pairs/word)
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

    // 138.0 MHz system clock: div 3.90625 -> 35.328 MHz (G.994.1), div 1.953125 -> 70.656 MHz (DMT).
    sm_config_set_clkdiv(&c, 3.90625f);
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
        words_per_sample_ = is_atu_c_ ? 2u : 4u; // 35.328 MHz PDM (2.208 MHz words) on both endpoints
        rx_block_samples_ = g994::kRxBlock;
    } else {
        tx_block_samples_ = is_atu_c_ ? g992::kDsSymLen : g992::kUsSymLen; // 272 / 68 samples
        words_per_sample_ = is_atu_c_ ? 4u : 16u; // 70.656 MHz PDM (4.416 MHz words) on both endpoints!
        rx_block_samples_ = g992::kRx414SymLen;  // 102 samples @ 414 kHz (Zone-1 FDD)
    }

    // 138.000 MHz system clock (125 * 1.104 MHz, 0 ppm exact):
    // - G.994.1: div 3.90625  (3 + 232/256 exact) -> 35.328 MHz bit-pairs (2.208 MHz words)
    // - G.992.2: div 1.953125 (1 + 244/256 exact) -> 70.656 MHz bit-pairs (4.416 MHz words)
    const float pio_div = g994_mode_ ? 3.90625f : 1.953125f;
    pio_sm_set_clkdiv(pio_, sm_, pio_div);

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
    tx_wr_idx_ = tx_block_samples_ * words_per_sample_;
    rx_rd_idx_ = 0;
    echo_pos_locked_ = false;
    echo_ref_idx_ = 0;
    echo_ref_rem_ = 0;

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

void SPLDSL_RAM_FUNC(PicoFddHal::expand_pdm_16bit_ring)(const int16_t* samples_q15, size_t count) {
    uint32_t residual = static_cast<uint32_t>(sd_e1_);
    uint32_t prev = static_cast<uint32_t>(prev_xs_);
    int32_t prev_s = prev_s_;
    size_t wr = tx_wr_idx_;
    const uint32_t* lut = kPdmDiff16;
    const size_t wps = words_per_sample_;
    if (wps == 2u) {
        for (size_t i = 0; i < count; ++i) {
            uint32_t x = static_cast<uint32_t>(static_cast<int32_t>(samples_q15[i]) + 32768) >> 2;
            uint32_t xm = (prev + x) >> 1;
            residual += xm; tx_ring_[wr] = lut[residual >> 10]; residual &= 1023u;
            wr = (wr + 1u) & (kTxRingWords - 1u);
            residual += x;  tx_ring_[wr] = lut[residual >> 10]; residual &= 1023u;
            wr = (wr + 1u) & (kTxRingWords - 1u);
            prev = x;
        }
    } else if (wps == 4u) {
        // wr is aligned to a multiple of 4 in DMT mode (and even in G.994.1, 138*4 wraps cleanly on 4).
        for (size_t i = 0; i < count; ++i) {
            const int32_t s = samples_q15[i];
            tx_ref_ring_[wr >> 2] = static_cast<int16_t>(s);
            const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
            const int32_t d = static_cast<int32_t>(x) - static_cast<int32_t>(prev);
            const int32_t q = d >> 2;
            uint32_t* dst = &tx_ring_[wr];
            residual += static_cast<uint32_t>(static_cast<int32_t>(prev) + q);
            dst[0] = lut[residual >> 10]; residual &= 1023u;
            residual += static_cast<uint32_t>(static_cast<int32_t>(prev) + (d >> 1));
            dst[1] = lut[residual >> 10]; residual &= 1023u;
            residual += static_cast<uint32_t>(static_cast<int32_t>(x) - q);
            dst[2] = lut[residual >> 10]; residual &= 1023u;
            residual += x;
            dst[3] = lut[residual >> 10]; residual &= 1023u;
            prev = x;
            wr = (wr + 4u) & (kTxRingWords - 1u);
        }
    } else {
        // wps == 16u (Slave DMT: 276 kHz -> 4.416 MHz words, 70.656 MHz PDM bit-pairs!).
        // wr is always a multiple of 16, so dst[0..15] and ref[0..3] never cross ring wrap.
        for (size_t i = 0; i < count; ++i) {
            const int32_t s = samples_q15[i];
            const int32_t ds = s - prev_s;
            const int32_t qs = ds >> 2;
            int16_t* rdst = &tx_ref_ring_[wr >> 2];
            rdst[0] = static_cast<int16_t>(prev_s + qs);
            rdst[1] = static_cast<int16_t>(prev_s + (ds >> 1));
            rdst[2] = static_cast<int16_t>(s - qs);
            rdst[3] = static_cast<int16_t>(s);
            prev_s = s;

            const uint32_t x = static_cast<uint32_t>(s + 32768) >> 2;
            const int32_t diff = static_cast<int32_t>(x) - static_cast<int32_t>(prev);
            int32_t cur = static_cast<int32_t>(prev) << 4;
            uint32_t* dst = &tx_ring_[wr];
            for (int j = 0; j < 16; ++j) {
                cur += diff;
                residual += static_cast<uint32_t>(cur >> 4);
                dst[j] = lut[residual >> 10];
                residual &= 1023u;
            }
            prev = x;
            wr = (wr + 16u) & (kTxRingWords - 1u);
        }
    }
    tx_wr_idx_ = wr;
    sd_e1_ = static_cast<int32_t>(residual);
    prev_xs_ = static_cast<int32_t>(prev);
    prev_s_ = prev_s;
}

size_t SPLDSL_RAM_FUNC(PicoFddHal::exchange_block)(const int16_t* tx_samples_q15, size_t tx_count,
                                                   int16_t* out_rx_q15, size_t max_rx,
                                                   int16_t* out_echo_q15) {
    if (!running_) return 0;

    // 1. Keep continuous ring transfer counts topped up (seamless re-arm well before expiry).
    if (dma_hw->ch[tx_dma_chan_].transfer_count < 65536u) {
        dma_hw->ch[tx_dma_chan_].transfer_count = 0x0FFFFFFFu;
    }
    if (dma_hw->ch[rx_dma_chan_].transfer_count < 65536u) {
        dma_hw->ch[rx_dma_chan_].transfer_count = 0x0FFFFFFFu;
    }

    // Pre-extract the crystal-locked 414 kHz local TX echo reference from the 1.104 MHz
    // linear TX ring BEFORE writing the next TX block so tx_wr_idx_ can never overwrite
    // the 1-symbol-old echo samples (exact ratio: 682,663 / 256,000 = 2 + 170,663/256,000).
    const size_t n_rx = (rx_block_samples_ < max_rx) ? rx_block_samples_ : max_rx;
    auto fill_echo = [&](size_t count) {
        uint32_t ei = echo_ref_idx_;
        uint32_t er = echo_ref_rem_;
        for (size_t i = 0; i < count; ++i) {
            const int32_t a = tx_ref_ring_[ei];
            const int32_t b = tx_ref_ring_[(ei + 1u) & (kTxRefSamples - 1u)];
            const int32_t frac = static_cast<int32_t>((er * 4194u) >> 22); // Q8 in [0..255]
            out_echo_q15[i] = static_cast<int16_t>(a + (((b - a) * frac) >> 8));
            er += 170663u;
            uint32_t adv = 2u;
            if (er >= 256000u) {
                er -= 256000u;
                adv = 3u;
            }
            ei = (ei + adv) & (kTxRefSamples - 1u);
        }
        echo_ref_idx_ = ei;
        echo_ref_rem_ = er;
    };
    bool echo_filled = false;
    uint32_t echo_ref_start = echo_ref_idx_;
    if (out_echo_q15 && !g994_mode_ && echo_pos_locked_) {
        fill_echo(n_rx);
        echo_filled = true;
    }

    // 2. Write next TX block into the hardware TX ring — NEVER skip a TX block!
    // Keep queued <= 1.5 symbols ahead of DMA read so TX write never approaches the
    // 1-symbol-old echo read region in tx_ref_ring_ (4096 words = 3.76 DMT symbols).
    const size_t n_tx = (tx_count < tx_block_samples_) ? tx_count : tx_block_samples_;
    const size_t tx_words = n_tx * words_per_sample_;
    const uintptr_t tx_base = reinterpret_cast<uintptr_t>(tx_ring_);
    const size_t max_queued = tx_words + (tx_words >> 1);
    while (true) {
        size_t tx_rd = ((dma_hw->ch[tx_dma_chan_].read_addr - tx_base) >> 2) & (kTxRingWords - 1u);
        size_t queued = (tx_wr_idx_ - tx_rd) & (kTxRingWords - 1u);
        if (queued > kTxRingWords - tx_words) {
            tx_wr_idx_ = ((tx_rd + tx_words) & ~15u) & (kTxRingWords - 1u);
            break;
        }
        if (queued < max_queued) break;
        tight_loop_contents();
    }
    expand_pdm_16bit_ring(tx_samples_q15, n_tx);

    if (pio_->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm_))) {
        ++tx_stalls_;
        pio_->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm_);
    }

    // 3. Wait for `rx_block_samples_` new ADC samples in hardware RX ring (paced by exact ADC clock!).
    const uintptr_t rx_base = reinterpret_cast<uintptr_t>(rx_ring_);
    size_t avail = 0;
    size_t tx_rd_snap = 0;
    size_t tx_fifo_snap = 0;
    while (true) {
        size_t rx_wr = ((dma_hw->ch[rx_dma_chan_].write_addr - rx_base) >> 1) & (kRxRingSamples - 1u);
        avail = (rx_wr - rx_rd_idx_) & (kRxRingSamples - 1u);
        if (avail >= rx_block_samples_) {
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
        rx_rd_idx_ = (rx_rd_idx_ + avail - rx_block_samples_) & (kRxRingSamples - 1u);
        avail = rx_block_samples_;
        echo_pos_locked_ = false;
        echo_filled = false;
        slipped = true;
    }

    size_t rd = rx_rd_idx_;
    for (size_t i = 0; i < n_rx; ++i) {
        int32_t centered = static_cast<int32_t>(rx_ring_[rd] & 0x0FFFu) - 2048;
        out_rx_q15[i] = static_cast<int16_t>(centered * 16);
        rd = (rd + 1u) & (kRxRingSamples - 1u);
    }
    rx_rd_idx_ = (rx_rd_idx_ + rx_block_samples_) & (kRxRingSamples - 1u);

    if (out_echo_q15 && !g994_mode_ && echo_filled) {
        // Compare crystal-locked cursor against live hardware DMA position (in 1.104 MHz samples).
        const int32_t pin_w = static_cast<int32_t>(tx_rd_snap) - static_cast<int32_t>(tx_fifo_snap) - 1;
        const uint32_t back_s = static_cast<uint32_t>((static_cast<uint64_t>(avail) * 682663ULL) / 256000ULL);
        int32_t exp_s = ((pin_w >> 2) + 6 - static_cast<int32_t>(back_s)) & static_cast<int32_t>(kTxRefSamples - 1u);
        int32_t d = exp_s - static_cast<int32_t>(echo_ref_start);
        if (d > 512) d -= 1024;
        else if (d < -512) d += 1024;
        echo_drift_words_ = d;
    }

    if (out_echo_q15 && !g994_mode_ && !echo_filled) {
        // Only lock echo_ref_idx_ on a fresh, non-late, non-slip ADC edge (avail <= rx_block_samples_ + 1)
        // so tx_rd_snap aligns to <0.05 ADC samples and never locks onto a stale post-slip backlog.
        if (!slipped && avail <= rx_block_samples_ + 1u) {
            const int32_t pin_w = static_cast<int32_t>(tx_rd_snap) - static_cast<int32_t>(tx_fifo_snap) - 1;
            const int64_t now_num = (static_cast<int64_t>(pin_w) + 24LL) * 64000LL; // +6 samples (+2.25 ADC lead)
            const int64_t start_num = now_num - static_cast<int64_t>(avail) * 682663LL;
            int64_t start_s = start_num / 256000LL;
            int64_t start_r = start_num % 256000LL;
            if (start_r < 0) {
                --start_s;
                start_r += 256000LL;
            }
            echo_ref_idx_ = static_cast<uint32_t>(start_s) & (kTxRefSamples - 1u);
            echo_ref_rem_ = static_cast<uint32_t>(start_r);
            echo_pos_locked_ = true;
            fill_echo(n_rx);
        } else {
            std::memset(out_echo_q15, 0, n_rx * sizeof(int16_t));
        }
    }

    return n_rx;
}

} // namespace spldsl::pico

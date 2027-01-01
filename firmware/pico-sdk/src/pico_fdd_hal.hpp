#pragma once

#include <cstddef>
#include <cstdint>
#include "pico/types.h"
#include "spldsl/g992_2_phy.hpp"

namespace spldsl::pico {

// Exact ITU-T G.992.2 PLL_SYS clock: 12 MHz / 2 * 207 / (5 * 2) = 124.200 MHz exact (0 ppm).
// - clk_hstx = pll_sys / 4 = 31.050 MHz EVEN divider (exact 50% duty cycle!) -> 62.100 MHz DDR PDM
//   (30 bits/word -> 2.070 MHz word rate = exact 5x ADC rate, 510 words/DMT symbol, 0 ppm, 0 jitter)
// - clk_adc  = pll_sys / 3 = 41.400 MHz -> div 99 (100 cycles) = 414.000 kHz exact (0 ppm, 0 jitter)
constexpr uint32_t kG992SysClockKhz = 124200;

// Full-Duplex (FDD) Copper Line HAL for ITU-T G.994.1 + G.992.2 (G.lite) on Pico 2 W (RP2350):
// - Uses hardware-wrapped high-priority DMA ring buffers (1 KB RX ring, 16 KB TX ring) for zero-gap
//   continuous full-duplex streaming with hardware-enforced memory bounds.
// - RP2350 HSTX differential 1-bit Sigma-Delta DAC TX on GPIO12 (TX+) & GPIO13 (TX-, hardware INV)
//   at 62.100 MHz DDR (30 bits/word @ 2.070 MHz 1st-order noise shaping, 15 words per 8 ATU-C
//   samples @ 1.104 MHz or per 4 ATU-R samples @ 552 kHz = 510 words/DMT symbol).
// - ADC0 RX (GPIO26 Line+, with GPIO27 Line- explicitly initialized High-Z via adc_gpio_init) at
//   exact crystal-locked 414.000 kHz during G.992.2 DMT (from pll_sys/3 = 41.400 MHz, 0 ppm, 0 jitter)
//   and 444.1875 kHz during G.994.1 A43 (from 48.000 MHz pll_usb).
class PicoFddHal {
public:
    explicit PicoFddHal(bool is_atu_c,
                        uint tx_pos_gpio = 12, uint tx_neg_gpio = 13,
                        uint rx_pos_gpio = 26, uint rx_neg_gpio = 27);

    bool init();
    void deinit();

    // Switch between G.994.1 (539.0625 baud) and G.992.2 DMT (4058.8235 sym/s, 246.377 us).
    void configure_phase(bool g994_mode);
    // Update DMT block samples when the cyclic prefix is introduced/removed.
    void set_block_sizes(size_t tx_samples, size_t rx_samples);

    // Stop TX/RX and put TX pins into High-Z (used when interface is shutdown).
    void set_offline();

    // Perform one simultaneous full-duplex block exchange using hardware ring-buffer DMA:
    // - Expands `tx_samples_q15` into `tx_ring_` ahead of HSTX TX DMA
    // - Waits for `rx_block_samples_` new ADC samples in `rx_ring_`
    // Returns number of RX samples written to `out_rx_q15`.
    size_t exchange_block(const int16_t* tx_samples_q15, size_t tx_count,
                          int16_t* out_rx_q15, size_t max_rx,
                          int16_t* out_echo_q15 = nullptr);

    size_t tx_block_samples() const { return tx_block_samples_; }
    size_t rx_block_samples() const { return rx_block_samples_; }
    uint32_t tx_stall_count() const { return tx_stalls_; }
    uint32_t adc_over_count() const { return adc_overs_; }
    // Number of times the Core 1 loop fell behind the 246.377 us DMT symbol budget and the
    // RX ring resync had to discard samples. Nonzero means symbol processing overran.
    uint32_t rx_slip_count() const { return rx_slips_; }
    int32_t echo_drift_words() const { return echo_drift_words_; }
    uint32_t hal_work_us() const { return hal_work_us_; }

private:
    void expand_pdm_hstx_ring(const int16_t* samples_q15, size_t count, bool store_ref);

    bool is_atu_c_ = true;
    bool g994_mode_ = true;
    bool running_ = false;
    bool inited_ = false;

    uint tx_pos_gpio_;
    uint tx_neg_gpio_;
    uint rx_pos_gpio_;
    uint rx_neg_gpio_;
    uint adc_input_;

    int tx_dma_chan_ = -1;
    int rx_dma_chan_ = -1;

    size_t tx_block_samples_ = 256;
    size_t rx_block_samples_ = 103;

    // 1st-order error-feedback Sigma-Delta state at 2.070 MHz (30-bit LUT, prev_u midscale = 256)
    int32_t prev_u_ = 256;
    int32_t prev_s_ = 0;
    uint32_t sd_res_ = 128;

    // Hardware-wrapped ring buffers (size & alignment MUST be powers of 2!).
    static constexpr size_t kTxRingWords   = 4096; // 16384 bytes (2^14) -> 8.03 DMT symbols @ 62.100 MHz DDR
    static constexpr uint   kTxRingBits    = 14;
    static constexpr size_t kTxRefSamples  = 2048; // 1.104 MHz linear TX reference (~7.53 DMT symbols)
    static constexpr size_t kRxRingSamples = 512;  // 1024 bytes (2^10) -> ~5.0 symbols of slack
    static constexpr uint   kRxRingBits    = 10;

    alignas(16384) uint32_t tx_ring_[kTxRingWords] = {};
    int16_t tx_ref_ring_[kTxRefSamples] = {};
    alignas(1024) uint16_t rx_ring_[kRxRingSamples] = {};
    size_t tx_wr_idx_ = 0;
    size_t tx_ref_wr_idx_ = 0;
    size_t rx_rd_idx_ = 0;
    bool echo_pos_locked_ = false;
    uint32_t echo_ref_idx_ = 0;
    uint32_t echo_ref_rem_ = 0;
    int32_t echo_drift_words_ = 0;
    uint32_t echo_drift_div_ = 0;

    uint32_t tx_stalls_ = 0;
    uint32_t adc_overs_ = 0;
    uint32_t rx_slips_ = 0;
    uint32_t hal_work_us_ = 0;
};

} // namespace spldsl::pico

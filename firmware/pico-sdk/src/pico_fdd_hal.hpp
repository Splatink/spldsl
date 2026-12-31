#pragma once

#include <cstddef>
#include <cstdint>
#include "hardware/pio.h"
#include "spldsl/g992_2_phy.hpp"

namespace spldsl::pico {

// Exact ITU-T G.992.2 system clock (12 MHz XOSC * 69 / 6 = 138.000 MHz exact, 0 ppm).
constexpr uint32_t kG992SysClockKhz = 138000;

// Full-Duplex (FDD) Copper Line HAL for ITU-T G.994.1 + G.992.2 (G.lite) on Pico 2 W:
// - Uses hardware-wrapped DMA ring buffers (512 B RX ring, 8 KB TX ring) for zero-gap continuous
//   full-duplex streaming with hardware-enforced memory bounds (impossible to overrun SRAM).
// - PIO1 differential 1-bit Sigma-Delta DAC TX (GPIO20 TX+, GPIO21 TX-) at 11.040 MHz (ATU-C,
//   10 bit-pairs/sample @ 1.104 MHz) or 5.520 MHz (ATU-R, 20 bit-pairs/sample @ 276 kHz).
// - ADC0 RX (GPIO26 X+) from 48.000 MHz pll_usb at 414 kHz nominal for G.992.2 DMT
//   (and 444.1875 kHz nominal for G.994.1 A43 reception).
class PicoFddHal {
public:
    explicit PicoFddHal(bool is_atu_c,
                        uint tx_pos_gpio = 20, uint tx_neg_gpio = 21,
                        uint rx_pos_gpio = 26);

    bool init();
    void deinit();

    // Switch between G.994.1 (539.0625 baud) and G.992.2 DMT (4058.8235 sym/s, 246.377 us).
    void configure_phase(bool g994_mode);
    // Update DMT block samples when the cyclic prefix is introduced/removed.
    void set_block_sizes(size_t tx_samples, size_t rx_samples);

    // Stop TX/RX and put TX pins into High-Z (used when interface is shutdown).
    void set_offline();

    // Perform one simultaneous full-duplex block exchange using hardware ring-buffer DMA:
    // - Waits for `rx_block_samples_` new ADC samples in `rx_ring_`
    // - Expands `tx_samples_q15` into `tx_ring_` ahead of PIO1 TX DMA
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
    void expand_pdm_16bit_ring(const int16_t* samples_q15, size_t count, bool store_ref);

    bool is_atu_c_ = true;
    bool g994_mode_ = true;
    bool running_ = false;
    bool inited_ = false;

    uint tx_pos_gpio_;
    uint tx_neg_gpio_;
    uint rx_pos_gpio_;
    uint adc_input_;

    PIO pio_ = pio1;
    uint sm_ = 0;
    uint pio_offset_ = 0;
    int tx_dma_chan_ = -1;
    int rx_dma_chan_ = -1;

    size_t tx_block_samples_ = 276;
    size_t rx_block_samples_ = 69;
    size_t words_per_sample_ = 2; // 1 word (10 pairs) @ 1.104 MHz ATU-C; 2 words (20 pairs) @ 276 kHz ATU-R

    // First-order error-feedback Sigma-Delta state (B = 16 pairs/word, midscale = 8192)
    int32_t prev_xs_ = 8192;
    int32_t prev_s_ = 0;
    int32_t prev2_s_ = 0;
    int32_t sd_e1_ = 0;

    // Hardware-wrapped ring buffers (size & alignment MUST be powers of 2!).
    static constexpr size_t kTxRingWords   = 4096; // 16384 bytes (2^14) -> ~3.76 DMT symbols @ 70.656 MHz PDM
    static constexpr uint   kTxRingBits    = 14;
    static constexpr size_t kTxRefSamples  = 2048; // 1.104 MHz linear TX reference (~7.53 DMT symbols, decoupled from TX ring wrap)
    static constexpr size_t kRxRingSamples = 512;  // 1024 bytes (2^10) -> ~5 symbols of slack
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

    uint32_t tx_stalls_ = 0;
    uint32_t adc_overs_ = 0;
    uint32_t rx_slips_ = 0;
    uint32_t hal_work_us_ = 0;
};

} // namespace spldsl::pico

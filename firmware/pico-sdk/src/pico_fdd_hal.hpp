#pragma once

#include <cstddef>
#include <cstdint>
#include "hardware/pio.h"
#include "spldsl/g992_2_phy.hpp"

namespace spldsl::pico {

// Exact ITU-T G.992.2 system clock (12 MHz XOSC * 92 / 10 = 110.400 MHz exact, 0 ppm).
// Valid on both RP2040 (<=133 MHz) and RP2350 (<=150 MHz).
constexpr uint32_t kG992SysClockKhz = 110400;

// Full-Duplex (FDD) Copper Line HAL for ITU-T G.994.1 + G.992.2 (G.lite) on Pico W & Pico 2 W:
// - Uses hardware-wrapped DMA ring buffers (512 B RX ring, 8 KB TX ring) for zero-gap continuous
//   full-duplex streaming with hardware-enforced memory bounds (impossible to overrun SRAM).
// - PIO1 differential 1-bit Sigma-Delta DAC TX (GPIO20 TX+, GPIO21 TX-) at 22.080 MHz (ATU-C,
//   20 bit-pairs/sample @ 1.104 MHz) or 13.800 MHz (ATU-R, 50 bit-pairs/sample @ 276 kHz).
// - ADC0 RX (GPIO26 X+) from 48.000 MHz pll_usb at 276.000 kHz (-5.8 ppm) for G.992.2 DMT
//   (and 480.000 kHz exact for RP2040 ATU-R G.994.1 A43 reception).
class PicoFddHal {
public:
    explicit PicoFddHal(bool is_atu_c,
                        uint tx_pos_gpio = 20, uint tx_neg_gpio = 21,
                        uint rx_pos_gpio = 26);

    bool init();

    // Switch between G.994.1 (4000 baud, 250 us) and G.992.2 DMT (4058.8235 sym/s, 246.377 us).
    void configure_phase(bool g994_mode);

    // Stop TX/RX and put TX pins into High-Z (used when interface is shutdown).
    void set_offline();

    // Perform one simultaneous full-duplex block exchange using hardware ring-buffer DMA:
    // - Waits for `rx_block_samples_` new ADC samples in `rx_ring_`
    // - Expands `tx_samples_q15` into `tx_ring_` ahead of PIO1 TX DMA
    // Returns number of RX samples written to `out_rx_q15`.
    size_t exchange_block(const int16_t* tx_samples_q15, size_t tx_count,
                          int16_t* out_rx_q15, size_t max_rx);

    size_t tx_block_samples() const { return tx_block_samples_; }
    size_t rx_block_samples() const { return rx_block_samples_; }
    uint32_t tx_stall_count() const { return tx_stalls_; }
    uint32_t adc_over_count() const { return adc_overs_; }

private:
    void expand_pdm_10bit_ring(const int16_t* samples_q15, size_t count);

    bool is_atu_c_ = true;
    bool g994_mode_ = true;
    bool running_ = false;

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
    size_t words_per_sample_ = 2; // 2 words (20 pairs) @ 1.104 MHz ATU-C; 5 words (50 pairs) @ 276 kHz ATU-R

    // 2nd-order error-feedback Sigma-Delta state
    int32_t sd_e1_ = 0;
    int32_t sd_e2_ = 0;

    // Hardware-wrapped ring buffers (size & alignment MUST be powers of 2!).
    static constexpr size_t kTxRingWords = 2048; // 8192 bytes (2^13)
    static constexpr uint   kTxRingBits  = 13;
    static constexpr size_t kRxRingSamples = 256; // 512 bytes (2^9)
    static constexpr uint   kRxRingBits    = 9;

    alignas(8192) uint32_t tx_ring_[kTxRingWords] = {};
    alignas(512)  uint16_t rx_ring_[kRxRingSamples] = {};
    size_t tx_wr_idx_ = 0;
    size_t rx_rd_idx_ = 0;

    uint32_t tx_stalls_ = 0;
    uint32_t adc_overs_ = 0;
};

} // namespace spldsl::pico

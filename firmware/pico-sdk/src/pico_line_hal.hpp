#pragma once

#include <cstddef>
#include <cstdint>
#include "hardware/pio.h"
#include "spldsl/config.hpp"
#include "spldsl/hal.hpp"

namespace spldsl::pico {

// Dual-pin Copper Line HAL for Pico W (RP2040) & Pico 2 W (RP2350):
// - TX: GPIO27 -> 10 kOhm -> Copper Line -> 22 pF -> GND
//       Driven by 32.000 MHz DMA-fed PIO1 1-bit Sigma-Delta DAC (OSR=128 @ 250 kHz); switched to High-Z during RX.
// - RX: GPIO26 (ADC0) directly on the Copper Line node, edge/energy-triggered non-blocking ADC DMA @ 250 kHz.
class PicoLineHal : public ILineHal {
public:
    explicit PicoLineHal(uint tx_gpio = 27, uint rx_gpio = 26);
    bool init();

    bool transmit_analog(const int16_t* samples_q15, size_t count) override;
    bool transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) override;
    void set_line_high_z() override;
    size_t receive_adc(uint16_t* out_adc, size_t max_count) override;

    size_t max_sync_offset() const override { return 144; }
    bool capture_in_progress() const override { return dma_active_; }
    void set_rx_window_samples(size_t samples) override;
    uint32_t tx_stall_count() const { return tx_stalls_; }
    uint32_t adc_over_count() const { return adc_overs_; }

private:
    void start_adc_dma();

    uint tx_gpio_;
    uint rx_gpio_;
    uint adc_input_;
    PIO pio_ = pio1;
    uint sm_ = 0;
    uint pio_offset_ = 0;

    int dma_chan_ = -1;
    int tx_dma_chan_ = -1;
    bool dma_active_ = false;
    uint64_t blank_until_us_ = 0;
    size_t last_checked_written_ = 0;
    uint8_t quiet_chunks_ = 0;
    uint32_t tx_stalls_ = 0;
    uint32_t adc_overs_ = 0;

    static constexpr size_t kTxChunkWords = 1024; // 256 baseband samples = 1.024 ms per ping-pong DMA chunk
    uint32_t tx_pdm_buf_[2][kTxChunkWords] = {};

    static constexpr size_t kMaxDmaSamples = kMaxBurstSamples; // 10240 samples @ 250 kHz = 40.96 ms
    size_t rx_window_samples_ = kMaxBurstSamples;
    uint16_t dma_buf_[kMaxDmaSamples] = {};
};

class PicoClockHal : public IClockHal {
public:
    uint64_t now_us() const override;
};

} // namespace spldsl::pico

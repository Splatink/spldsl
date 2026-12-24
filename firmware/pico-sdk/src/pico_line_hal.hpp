#pragma once

#include <cstddef>
#include <cstdint>
#include "hardware/pio.h"
#include "spldsl/hal.hpp"

namespace spldsl::pico {

// Single-pin direct GPIO-to-GPIO HAL for Pico W (RP2040) & Pico 2 W (RP2350).
// Uses zero-stall autopull PIO1 TX (32.000 kHz), post-TX blanking (eliminates self-trigger),
// and tier-sized edge-triggered non-blocking ADC DMA RX on GPIO26 (ADC0).
class PicoLineHal : public ILineHal {
public:
    explicit PicoLineHal(uint line_gpio = 26);
    bool init();

    bool transmit_digital(const uint8_t* samples_01, size_t count) override;
    void set_line_high_z() override;
    size_t receive_adc(uint16_t* out_adc, size_t max_count) override;
    // Triggered on the first wire edges. Longest preamble is 128 samples.
    size_t max_sync_offset() const override { return 160; }
    bool capture_in_progress() const override { return dma_active_; }
    void set_rx_window_samples(size_t samples) override;

private:
    void start_adc_dma();

    uint line_gpio_;
    uint adc_input_;
    PIO pio_ = pio1; // Keep pio0 completely free for CYW43439 BLE/Wi-Fi
    uint sm_ = 0;
    uint pio_offset_ = 0;

    int dma_chan_ = -1;
    bool dma_active_ = false;
    uint64_t blank_until_us_ = 0;
    size_t last_checked_written_ = 0;
    uint8_t quiet_chunks_ = 0;

    static constexpr size_t kMaxDmaSamples = 4608; // 144 ms max @ 32 kHz
    size_t rx_window_samples_ = 2880;              // Default 90 ms for Tier 3 Manchester
    uint16_t dma_buf_[kMaxDmaSamples] = {};
};

class PicoClockHal : public IClockHal {
public:
    uint64_t now_us() const override;
};

} // namespace spldsl::pico

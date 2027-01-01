#pragma once

#include <cstddef>
#include <cstdint>
#include "pico/types.h"
#include "spldsl/config.hpp"
#include "spldsl/hal.hpp"

namespace spldsl::pico {

// Differential TDD Copper Line HAL for Pico 2 W (RP2350):
// Uses RP2350 HSTX on GPIO12 (TX+) & GPIO13 (TX-, hardware INV) at 32.000 MHz exact
// (128 MHz pll_sys / 4, 0 ppm, zero fractional jitter; 32 PDM bits per 32-bit DMA word).
// Both TX pins switch to true High-Z (GPIO_FUNC_NULL, IE=0, pulls off) during RX.
// ADC DMA alternates GPIO26 (ADC0, RX+) and GPIO27 (ADC1, RX-) at 500.000 kS/s total
// (250.000 kS/s per wire, 0 ppm) before digital skew-compensated subtraction.
class PicoLineHal : public ILineHal {
public:
    explicit PicoLineHal(uint tx_pos_gpio = 12, uint tx_neg_gpio = 13,
                         uint rx_pos_gpio = 26, uint rx_neg_gpio = 27);
    bool init();
    void deinit();

    bool transmit_analog(const int16_t* samples_q15, size_t count) override;
    bool transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) override;
    void set_line_high_z() override;
    size_t receive_adc(uint16_t* out_adc, size_t max_count) override;

    size_t max_sync_offset() const override { return 144; }
    bool capture_in_progress() const override { return dma_active_; }
    size_t rx_available_samples() const override;
    size_t read_rx_samples(size_t offset, uint16_t* dst, size_t count) const override;
    void finish_rx_capture() override;
    void set_rx_window_samples(size_t samples) override;
    uint32_t tx_stall_count() const { return tx_stalls_; }
    uint32_t adc_over_count() const { return adc_overs_; }

private:
    void start_adc_dma();
    void enable_hstx_tx();

    uint tx_pos_gpio_;
    uint tx_neg_gpio_;
    uint rx_pos_gpio_;
    uint rx_neg_gpio_;
    uint adc_pos_input_;
    uint adc_neg_input_;

    int dma_chan_ = -1;
    int tx_dma_chan_ = -1;
    bool dma_active_ = false;
    bool inited_ = false;
    uint64_t blank_until_us_ = 0;
    uint64_t last_rx_end_us_ = 0;
    size_t last_checked_written_ = 0;
    uint16_t wake_vpp_ = 0;
    uint8_t quiet_chunks_ = 0;
    uint32_t tx_stalls_ = 0;
    uint32_t adc_overs_ = 0;

    struct DiffSkewState {
        int32_t xp1 = 0, xp2 = 0;
        int32_t yp1 = 0, yp2 = 0;
        int32_t xn1 = 0, xn2 = 0;
    };
    mutable DiffSkewState stream_skew_ = {};
    mutable size_t stream_skew_pos_ = 0;

    static constexpr size_t kTxChunkWords = 512; // 128 baseband samples (4 words/sample via HSTX INV) = 0.512 ms
    uint32_t tx_pdm_buf_[2][kTxChunkWords] = {};

    static constexpr size_t kMaxDmaSamples = kMaxBurstSamples; // 10240 differential pairs @ 250 kHz = 40.96 ms
    size_t rx_window_samples_ = kMaxBurstSamples;
    uint16_t dma_buf_[kMaxDmaSamples * 2]; // Interleaved [RX+(ADC0), RX-(ADC1)] pairs
};

class PicoClockHal : public IClockHal {
public:
    uint64_t now_us() const override;
};

} // namespace spldsl::pico

#pragma once

#include <cstddef>
#include <cstdint>
#include "hardware/pio.h"
#include "spldsl/config.hpp"
#include "spldsl/hal.hpp"

namespace spldsl::pico {

// Differential TDD Copper Line HAL for Pico W (RP2040) & Pico 2 W (RP2350):
// - TX+: GPIO20 -> 10 kOhm -> Line+ node -> 44 pF -> GND
// - TX-: GPIO21 -> 10 kOhm -> Line- node -> 44 pF -> GND
//        Driven in lockstep by 32.000 MHz DMA-fed PIO1 complementary 1-bit Sigma-Delta DAC (OSR=128 @ 250 kHz);
//        both TX pins are switched to High-Z during RX.
// - RX+: GPIO26 (ADC0) directly on Line+ node
// - RX-: GPIO27 (ADC1) directly on Line- node
//        Sampled in round-robin ADC DMA @ 500 kS/s (250 kS/s per wire) and combined differentially.
class PicoLineHal : public ILineHal {
public:
    explicit PicoLineHal(uint tx_pos_gpio = 20, uint tx_neg_gpio = 21,
                         uint rx_pos_gpio = 26, uint rx_neg_gpio = 27);
    bool init();

    bool transmit_analog(const int16_t* samples_q15, size_t count) override;
    bool transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) override;
    void set_line_high_z() override;
    size_t receive_adc(uint16_t* out_adc, size_t max_count) override;

    bool transmit_digital(const uint8_t* bytes, size_t count) override;
    size_t receive_digital(uint8_t* out_bytes, size_t max_count) override;
    void set_digital_mode(bool enabled) override;
    void on_digital_sync_fail() override;

    size_t max_sync_offset() const override { return 144; }
    bool capture_in_progress() const override {
        return digital_mode_ ? (dma_active_ && dig_rx_last_count_ > 0) : dma_active_;
    }
    size_t rx_available_samples() const override;
    size_t read_rx_samples(size_t offset, uint16_t* dst, size_t count) const override;
    void finish_rx_capture() override;
    void set_rx_window_samples(size_t samples) override;
    uint32_t tx_stall_count() const { return tx_stalls_; }
    uint32_t adc_over_count() const { return adc_overs_; }

private:
    void start_adc_dma();

    uint tx_pos_gpio_;
    uint tx_neg_gpio_;
    uint rx_pos_gpio_;
    uint rx_neg_gpio_;
    uint adc_pos_input_;
    uint adc_neg_input_;
    PIO pio_ = pio1;
    uint sm_ = 0;
    uint pio_offset_ = 0;
    uint dig_tx_sm_ = 0;
    uint dig_rx_sm_ = 0;
    uint dig_tx_offset_ = 0;
    uint dig_rx_offset_ = 0;
    bool digital_mode_ = false;
    bool dig_rx_inverted_ = false;
    uint32_t dig_rx_empty_turns_ = 0;
    size_t dig_rx_last_count_ = 0;
    uint64_t dig_rx_last_change_us_ = 0;

    int dma_chan_ = -1;
    int tx_dma_chan_ = -1;
    bool dma_active_ = false;
    uint64_t blank_until_us_ = 0;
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

    static constexpr size_t kTxChunkWords = 1024; // 128 baseband samples (8 diff words/sample) = 0.512 ms per chunk
    uint32_t tx_pdm_buf_[2][kTxChunkWords] = {};

    static constexpr size_t kMaxDmaSamples = kMaxBurstSamples; // 10240 differential pairs @ 250 kHz = 40.96 ms
    static constexpr size_t kDigTxWords = 1044;
    static constexpr size_t kDigRxBufSize = 1048;
    size_t rx_window_samples_ = kMaxBurstSamples;
    union {
        uint16_t dma_buf_[kMaxDmaSamples * 2]; // Interleaved [RX+(ADC0), RX-(ADC1)] pairs
        struct {
            uint32_t dig_tx_words[kDigTxWords];
            uint8_t dig_rx_buf[kDigRxBufSize];
        };
    };
};

class PicoClockHal : public IClockHal {
public:
    uint64_t now_us() const override;
};

} // namespace spldsl::pico

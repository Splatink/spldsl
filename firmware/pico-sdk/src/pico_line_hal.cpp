#include "pico_line_hal.hpp"

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "line_tx.pio.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"

namespace spldsl::pico {

uint64_t PicoClockHal::now_us() const {
    return time_us_64();
}

PicoLineHal::PicoLineHal(uint line_gpio)
    : line_gpio_(line_gpio), adc_input_(line_gpio - 26) {}

void PicoLineHal::set_rx_window_samples(size_t samples) {
    if (samples < 1000) samples = 1000;
    if (samples > kMaxDmaSamples) samples = kMaxDmaSamples;
    if (dma_active_ && samples != rx_window_samples_) set_line_high_z();
    rx_window_samples_ = samples;
}

bool PicoLineHal::init() {
    pio_offset_ = pio_add_program(pio_, &line_tx_program);
    sm_ = pio_claim_unused_sm(pio_, true);
    pio_sm_config c = line_tx_program_get_default_config(pio_offset_);
    sm_config_set_out_pins(&c, line_gpio_, 1);
    sm_config_set_set_pins(&c, line_gpio_, 1);
    sm_config_set_out_shift(&c, true, true, 32); // Shift right, autopull at 32 bits

    float div = static_cast<float>(clock_get_hz(clk_sys)) / static_cast<float>(kSampleRateHz);
    sm_config_set_clkdiv(&c, div);
    pio_sm_init(pio_, sm_, pio_offset_, &c);

    adc_init();
    adc_gpio_init(line_gpio_);
    adc_select_input(adc_input_);
    adc_fifo_setup(true, true, 1, false, false);
    adc_set_clkdiv(1500.0f - 1.0f);

    dma_chan_ = dma_claim_unused_channel(true);
    set_line_high_z();
    return true;
}

void PicoLineHal::start_adc_dma() {
    adc_run(false);
    adc_fifo_drain();

    dma_channel_config cfg = dma_channel_get_default_config(dma_chan_);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, DREQ_ADC);
    dma_channel_configure(dma_chan_, &cfg, dma_buf_, &adc_hw->fifo, rx_window_samples_, true);
    dma_active_ = true;
    last_checked_written_ = 0;
    quiet_chunks_ = 0;
    adc_run(true);
}

void PicoLineHal::set_line_high_z() {
    pio_sm_set_enabled(pio_, sm_, false);
    adc_run(false);
    if (dma_active_) dma_channel_abort(dma_chan_);
    adc_gpio_init(line_gpio_); // High-Z analog input
    adc_select_input(adc_input_);
    adc_fifo_drain();
    dma_active_ = false;
}

bool PicoLineHal::transmit_digital(const uint8_t* samples_01, size_t count) {
    if (!samples_01 || count == 0) return false;

    // 6 ms TDD turnaround guard so peer's 4 ms post-TX blanking has cleanly ended.
    sleep_ms(6);

    adc_run(false);
    if (dma_active_) {
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_fifo_drain();

    pio_gpio_init(pio_, line_gpio_);
    pio_sm_set_consecutive_pindirs(pio_, sm_, line_gpio_, 1, true);
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_restart(pio_, sm_);
    pio_sm_set_enabled(pio_, sm_, true);

    for (size_t i = 0; i < count; i += 32) {
        uint32_t word = 0;
        for (size_t b = 0; b < 32 && (i + b) < count; ++b) {
            if (samples_01[i + b]) word |= (1u << b);
        }
        pio_sm_put_blocking(pio_, sm_, word);
    }

    while (!pio_sm_is_tx_fifo_empty(pio_, sm_)) {
        tight_loop_contents();
    }
    sleep_us(1100); // Drain final 32-bit word (1 ms @ 32 kHz)
    pio_sm_set_enabled(pio_, sm_, false);
    pio_sm_set_consecutive_pindirs(pio_, sm_, line_gpio_, 1, false);
    set_line_high_z();

    // 4 ms post-TX blanking prevents false self-triggering on our own pin release decay!
    blank_until_us_ = time_us_64() + 4000;
    return true;
}

size_t PicoLineHal::receive_adc(uint16_t* out_adc, size_t max_count) {
    if (!out_adc || max_count == 0) return 0;

    if (dma_active_) {
        if (dma_channel_is_busy(dma_chan_)) {
            // Early-stop end-of-burst detection: once the peer finishes TX and releases
            // the wire to High-Z, stop DMA after 8 ms of silence instead of waiting the
            // full 90-128 ms window. Cuts TDD RTT in half for real-time voice!
            size_t remaining = dma_hw->ch[dma_chan_].transfer_count;
            size_t written = (remaining <= rx_window_samples_) ? (rx_window_samples_ - remaining) : 0;
            if (written >= 800 && written >= last_checked_written_ + 128) {
                uint32_t sum_abs_diff = 0;
                uint16_t prev = dma_buf_[written - 128] & 0x0FFFu;
                for (size_t i = written - 127; i < written; ++i) {
                    uint16_t cur = dma_buf_[i] & 0x0FFFu;
                    int32_t d = static_cast<int32_t>(cur) - static_cast<int32_t>(prev);
                    sum_abs_diff += static_cast<uint32_t>(d < 0 ? -d : d);
                    prev = cur;
                }
                last_checked_written_ = written;
                if (sum_abs_diff < 127u * 8u) {
                    ++quiet_chunks_;
                } else {
                    quiet_chunks_ = 0;
                }
                if (quiet_chunks_ >= 2) {
                    dma_channel_abort(dma_chan_);
                    adc_run(false);
                    dma_active_ = false;
                    size_t n = (max_count < written) ? max_count : written;
                    for (size_t i = 0; i < n; ++i) {
                        out_adc[i] = dma_buf_[i] & 0x0FFFu;
                    }
                    return n;
                }
            }
            return 0; // Non-blocking: let BLE poll run at full speed while DMA fills
        }
        dma_active_ = false;
        adc_run(false);
        size_t n = (max_count < rx_window_samples_) ? max_count : rx_window_samples_;
        for (size_t i = 0; i < n; ++i) {
            out_adc[i] = dma_buf_[i] & 0x0FFFu;
        }
        return n;
    }

    // Respect post-TX blanking window so we never self-trigger on our own release transient.
    if (time_us_64() < blank_until_us_) {
        return 0;
    }

    // Fast 120 us edge-trigger: 50/60 Hz hum moves <3 counts, real preamble jumps >400 counts.
    uint16_t min_v = 4095, max_v = 0;
    for (int i = 0; i < 6; ++i) {
        uint16_t v = adc_read();
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        if (i < 5) sleep_us(20);
    }
    if ((max_v - min_v) >= 400) {
        start_adc_dma();
    }
    return 0;
}

} // namespace spldsl::pico

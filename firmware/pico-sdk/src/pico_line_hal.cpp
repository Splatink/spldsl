#include "pico_line_hal.hpp"
#include "sigma_delta_tx.hpp"

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "digital_line.pio.h"
#include "line_tx.pio.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"
#include "spldsl/phy_digital.hpp"

namespace spldsl::pico {

namespace {

inline uint16_t combine_diff_sample(uint16_t raw_pos, uint16_t raw_neg) {
    int32_t p = static_cast<int32_t>(raw_pos & 0x0FFFu);
    int32_t n = static_cast<int32_t>(raw_neg & 0x0FFFu);
    int32_t v = 2048 + ((p - n) >> 1);
    if (v < 0) v = 0;
    else if (v > 4095) v = 4095;
    return static_cast<uint16_t>(v);
}

} // namespace

uint64_t PicoClockHal::now_us() const {
    return time_us_64();
}

PicoLineHal::PicoLineHal(uint tx_pos_gpio, uint tx_neg_gpio, uint rx_pos_gpio, uint rx_neg_gpio)
    : tx_pos_gpio_(tx_pos_gpio),
      tx_neg_gpio_(tx_neg_gpio),
      rx_pos_gpio_(rx_pos_gpio),
      rx_neg_gpio_(rx_neg_gpio),
      adc_pos_input_(rx_pos_gpio - 26),
      adc_neg_input_(rx_neg_gpio - 26) {}

void PicoLineHal::set_rx_window_samples(size_t samples) {
    if (samples < 512) samples = 512;
    if (samples > kMaxDmaSamples) samples = kMaxDmaSamples;
    if (dma_active_ && samples != rx_window_samples_) set_line_high_z();
    rx_window_samples_ = samples;
}

bool PicoLineHal::init() {
    pio_offset_ = pio_add_program(pio_, &line_tx_program);
    sm_ = pio_claim_unused_sm(pio_, true);
    pio_sm_config c = line_tx_program_get_default_config(pio_offset_);
    sm_config_set_out_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_set_pins(&c, tx_pos_gpio_, 2);
    sm_config_set_out_shift(&c, true, true, 32); // Shift right, autopull at 32 bits (16 bit-pairs/word)
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

    float div = static_cast<float>(clock_get_hz(clk_sys)) / static_cast<float>(kSigmaDeltaClockHz);
    sm_config_set_clkdiv(&c, div);
    pio_sm_init(pio_, sm_, pio_offset_, &c);

    // Direct PIO digital UART-framed TX/RX state machines (8x oversampled @ 125 kbps).
    dig_tx_offset_ = pio_add_program(pio_, &digital_tx_program);
    dig_tx_sm_ = pio_claim_unused_sm(pio_, true);
    dig_rx_offset_ = pio_add_program(pio_, &digital_rx_program);
    dig_rx_sm_ = pio_claim_unused_sm(pio_, true);

    const float dig_div = static_cast<float>(clock_get_hz(clk_sys)) /
                          static_cast<float>(PhyDigital::kBaudRate * 8u);

    pio_sm_config tx_c = digital_tx_program_get_default_config(dig_tx_offset_);
    sm_config_set_out_pins(&tx_c, tx_pos_gpio_, 2);
    sm_config_set_out_shift(&tx_c, true, false, 32);
    sm_config_set_fifo_join(&tx_c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&tx_c, dig_div);
    pio_sm_init(pio_, dig_tx_sm_, dig_tx_offset_, &tx_c);

    pio_sm_config rx_c = digital_rx_program_get_default_config(dig_rx_offset_);
    sm_config_set_in_pins(&rx_c, rx_pos_gpio_);
    sm_config_set_jmp_pin(&rx_c, rx_pos_gpio_);
    sm_config_set_in_shift(&rx_c, true, false, 32);
    sm_config_set_fifo_join(&rx_c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&rx_c, dig_div);
    pio_sm_init(pio_, dig_rx_sm_, dig_rx_offset_, &rx_c);

    // Initialize ADC0 (GPIO26, RX+) and ADC1 (GPIO27, RX-) @ 500.000 kS/s round-robin = 250.000 kS/s per wire (0 ppm).
    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    adc_gpio_init(rx_neg_gpio_);
    adc_select_input(adc_pos_input_);
    adc_set_round_robin(0);
    adc_fifo_setup(true, true, 1, false, false);
    adc_set_clkdiv(0.0f); // 48 MHz / 96 cycles = 500,000 conv/s -> 250,000 differential pairs/s exact

    // Claim unused DMA channels for ADC RX and PIO1 Differential Sigma-Delta TX.
    dma_chan_ = dma_claim_unused_channel(true);
    tx_dma_chan_ = dma_claim_unused_channel(true);
    set_line_high_z();
    return true;
}

void PicoLineHal::start_adc_dma() {
    adc_run(false);
    adc_fifo_drain();
    hw_set_bits(&adc_hw->fcs, ADC_FCS_OVER_BITS);
    adc_set_round_robin(0);
    adc_select_input(adc_pos_input_);
    adc_set_round_robin((1u << adc_pos_input_) | (1u << adc_neg_input_));

    dma_channel_config cfg = dma_channel_get_default_config(dma_chan_);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, DREQ_ADC);
    dma_channel_configure(dma_chan_, &cfg, dma_buf_, &adc_hw->fifo, rx_window_samples_ * 2, true);
    dma_active_ = true;
    last_checked_written_ = 0;
    quiet_chunks_ = 0;
    adc_run(true);
}

void PicoLineHal::set_digital_mode(bool enabled) {
    if (enabled == digital_mode_) return;
    if (dma_active_) {
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_run(false);
    adc_set_round_robin(0);
    pio_sm_set_enabled(pio_, dig_rx_sm_, false);
    pio_sm_set_enabled(pio_, dig_tx_sm_, false);
    dig_rx_last_count_ = 0;
    dig_rx_last_change_us_ = 0;
    digital_mode_ = enabled;
    set_line_high_z();
}

void PicoLineHal::on_digital_sync_fail() {
    dig_rx_inverted_ = !dig_rx_inverted_;
#if !PICO_RP2350
    if (digital_mode_) {
        gpio_set_inover(rx_pos_gpio_, dig_rx_inverted_ ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
    }
#endif
}

void PicoLineHal::set_line_high_z() {
    pio_sm_set_enabled(pio_, sm_, false);
    pio_sm_set_enabled(pio_, dig_tx_sm_, false);
    pio_sm_set_enabled(pio_, dig_rx_sm_, false);
    if (dma_active_) {
        // Safe per-channel abort BEFORE stopping ADC (avoids RP2040 DREQ abort stall; never write al1_ctrl = 0!).
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_run(false);
    adc_set_round_robin(0);
    dig_rx_last_count_ = 0;
    dig_rx_last_change_us_ = 0;

    // Switch both TX pins (GPIO20 TX+, GPIO21 TX-) to true High-Z so the differential pair is unloaded during RX.
    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false);
    }

#if !PICO_RP2350
    if (digital_mode_) {
        // Configure RX+ as digital input (no pulls) and RX- as High-Z input-disabled.
        gpio_init(rx_pos_gpio_);
        gpio_set_dir(rx_pos_gpio_, GPIO_IN);
        gpio_disable_pulls(rx_pos_gpio_);
        gpio_set_input_enabled(rx_pos_gpio_, true);
        gpio_set_inover(rx_pos_gpio_, dig_rx_inverted_ ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);

        gpio_init(rx_neg_gpio_);
        gpio_set_dir(rx_neg_gpio_, GPIO_IN);
        gpio_disable_pulls(rx_neg_gpio_);
        gpio_set_input_enabled(rx_neg_gpio_, false);
    } else
#endif
    {
        // Keep IE=0 on RP2350 (avoids RP2350-E9 latch-up through 10 kOhm) and for analog ADC capture.
        gpio_set_inover(rx_pos_gpio_, GPIO_OVERRIDE_NORMAL);
        adc_gpio_init(rx_pos_gpio_);
        adc_gpio_init(rx_neg_gpio_);
        adc_select_input(adc_pos_input_);
        adc_fifo_drain();
    }
}

static bool __not_in_flash_func(stream_sigma_delta_tx_dma)(PIO pio, uint sm, int tx_dma_chan,
                                                           uint32_t tx_buf[2][1024], size_t chunk_words,
                                                           const int16_t* samples_q15, size_t count) {
    SigmaDeltaTxState st{
        samples_q15,
        count,
        0,
        kWakeChirpSamples + kLeadInSamples + count + kTailSamples,
        4096,
        0,
        0,
    };

    size_t n0 = fill_pdm_chunk_diff(st, tx_buf[0], chunk_words);
    if (n0 == 0) return false;

    dma_channel_config cfg = dma_channel_get_default_config(tx_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio, sm, true));
    dma_channel_configure(tx_dma_chan, &cfg, &pio->txf[sm], tx_buf[0], n0, false);

    // Pre-fill 4 midscale complementary words in the 8-word TX FIFO, clear TXSTALL, then start DMA + PIO.
    pio_sm_put(pio, sm, kPdmDiff64[16][0]);
    pio_sm_put(pio, sm, kPdmDiff64[16][1]);
    pio_sm_put(pio, sm, kPdmDiff64[16][0]);
    pio_sm_put(pio, sm, kPdmDiff64[16][1]);
    pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    dma_channel_start(tx_dma_chan);
    pio_sm_set_enabled(pio, sm, true);

    size_t cur = 0;
    while (true) {
        size_t next = cur ^ 1u;
        size_t n_next = fill_pdm_chunk_diff(st, tx_buf[next], chunk_words);
        dma_channel_wait_for_finish_blocking(tx_dma_chan);
        if (n_next == 0) break;
        dma_channel_transfer_from_buffer_now(tx_dma_chan, tx_buf[next], n_next);
        cur = next;
    }

    bool stalled = (pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm))) != 0;
    while (!pio_sm_is_tx_fifo_empty(pio, sm)) {
        tight_loop_contents();
    }
    return stalled;
}

static bool __not_in_flash_func(stream_sigma_delta_tx_dma_stream)(PIO pio, uint sm, int tx_dma_chan,
                                                                  uint32_t tx_buf[2][1024], size_t chunk_words,
                                                                  size_t count,
                                                                  ILineHal::TxSampleProducer producer, void* ctx) {
    SigmaDeltaStreamState st{};
    st.count = count;
    st.pos = 0;
    st.total = kWakeChirpSamples + kLeadInSamples + count + kTailSamples;
    st.prev_x = 4096;
    st.e1 = 0;
    st.e2 = 0;
    st.producer = producer;
    st.producer_ctx = ctx;
    st.stage_rd = 0;
    st.stage_wr = 0;
    st.eof = false;

    size_t n0 = fill_pdm_chunk_stream_diff(st, tx_buf[0], chunk_words);
    if (n0 == 0) return false;

    dma_channel_config cfg = dma_channel_get_default_config(tx_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio, sm, true));
    dma_channel_configure(tx_dma_chan, &cfg, &pio->txf[sm], tx_buf[0], n0, false);

    // Pre-fill 4 midscale complementary words in the 8-word TX FIFO, clear TXSTALL, then start DMA + PIO.
    pio_sm_put(pio, sm, kPdmDiff64[16][0]);
    pio_sm_put(pio, sm, kPdmDiff64[16][1]);
    pio_sm_put(pio, sm, kPdmDiff64[16][0]);
    pio_sm_put(pio, sm, kPdmDiff64[16][1]);
    pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    dma_channel_start(tx_dma_chan);
    pio_sm_set_enabled(pio, sm, true);

    size_t cur = 0;
    while (true) {
        size_t next = cur ^ 1u;
        size_t n_next = fill_pdm_chunk_stream_diff(st, tx_buf[next], chunk_words);
        dma_channel_wait_for_finish_blocking(tx_dma_chan);
        if (n_next == 0) break;
        dma_channel_transfer_from_buffer_now(tx_dma_chan, tx_buf[next], n_next);
        cur = next;
    }

    bool stalled = (pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm))) != 0;
    while (!pio_sm_is_tx_fifo_empty(pio, sm)) {
        tight_loop_contents();
    }
    return stalled;
}

bool PicoLineHal::transmit_analog(const int16_t* samples_q15, size_t count) {
    if (!samples_q15 || count == 0) return false;

    // 500 us TDD turnaround guard so peer's 350 us post-TX blanking has cleanly ended.
    sleep_us(500);

    if (dma_active_) {
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_run(false);
    adc_set_round_robin(0);
    adc_fifo_drain();

    // Connect GPIO20 (TX+) and GPIO21 (TX-) to PIO1 push-pull outputs for 32 MHz differential Sigma-Delta DAC TX.
    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        pio_gpio_init(pio_, pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_8MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, true);
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_restart(pio_, sm_);

    if (stream_sigma_delta_tx_dma(pio_, sm_, tx_dma_chan_, tx_pdm_buf_, kTxChunkWords, samples_q15, count)) {
        ++tx_stalls_;
    }

    sleep_us(8); // Drain final 32-bit word (0.5 us @ 32 MHz) with margin
    pio_sm_set_enabled(pio_, sm_, false);
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, false);
    set_line_high_z();

    // 350 us post-TX blanking prevents false self-triggering on our own High-Z release transient.
    blank_until_us_ = time_us_64() + 350;
    return true;
}

bool PicoLineHal::transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) {
    if (!producer || total_samples == 0) return false;

    // 500 us TDD turnaround guard so peer's 350 us post-TX blanking has cleanly ended.
    sleep_us(500);

    if (dma_active_) {
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_run(false);
    adc_set_round_robin(0);
    adc_fifo_drain();

    // Connect GPIO20 (TX+) and GPIO21 (TX-) to PIO1 push-pull outputs for 32 MHz differential Sigma-Delta DAC TX.
    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        pio_gpio_init(pio_, pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_8MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, true);
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_restart(pio_, sm_);

    if (stream_sigma_delta_tx_dma_stream(pio_, sm_, tx_dma_chan_, tx_pdm_buf_, kTxChunkWords,
                                         total_samples, producer, ctx)) {
        ++tx_stalls_;
    }

    sleep_us(8); // Drain final 32-bit word (0.5 us @ 32 MHz) with margin
    pio_sm_set_enabled(pio_, sm_, false);
    pio_sm_set_consecutive_pindirs(pio_, sm_, tx_pos_gpio_, 2, false);
    set_line_high_z();

    // 350 us post-TX blanking prevents false self-triggering on our own High-Z release transient.
    blank_until_us_ = time_us_64() + 350;
    return true;
}

size_t PicoLineHal::receive_adc(uint16_t* out_adc, size_t max_count) {
    if (!out_adc || max_count == 0) return 0;

    if (dma_active_) {
        if (dma_channel_is_busy(dma_chan_)) {
            // Early-stop end-of-burst detection: once the peer finishes TX and releases
            // TX+/TX- to High-Z, stop DMA after ~768 us of silence instead of waiting full 40.96 ms.
            size_t total_raw = rx_window_samples_ * 2;
            size_t remaining_raw = dma_hw->ch[dma_chan_].transfer_count;
            size_t written = (remaining_raw <= total_raw) ? ((total_raw - remaining_raw) / 2) : 0;
            if (written >= 280 && written >= last_checked_written_ + 96) {
                uint32_t sum_abs_diff = 0;
                uint16_t prev = combine_diff_sample(dma_buf_[(written - 96) * 2], dma_buf_[(written - 96) * 2 + 1]);
                for (size_t i = written - 95; i < written; ++i) {
                    uint16_t cur = combine_diff_sample(dma_buf_[i * 2], dma_buf_[i * 2 + 1]);
                    int32_t d = static_cast<int32_t>(cur) - static_cast<int32_t>(prev);
                    sum_abs_diff += static_cast<uint32_t>(d < 0 ? -d : d);
                    prev = cur;
                }
                last_checked_written_ = written;
                if (sum_abs_diff < 95u * 40u) {
                    ++quiet_chunks_;
                } else {
                    quiet_chunks_ = 0;
                }
                if (quiet_chunks_ >= 2) {
                    dma_channel_abort(dma_chan_);
                    adc_run(false);
                    adc_set_round_robin(0);
                    dma_active_ = false;
                    size_t n = (max_count < written) ? max_count : written;
                    for (size_t i = 0; i < n; ++i) {
                        out_adc[i] = combine_diff_sample(dma_buf_[i * 2], dma_buf_[i * 2 + 1]);
                    }
                    return n;
                }
            }
            return 0;
        }
        dma_active_ = false;
        adc_run(false);
        adc_set_round_robin(0);
        size_t n = (max_count < rx_window_samples_) ? max_count : rx_window_samples_;
        for (size_t i = 0; i < n; ++i) {
            out_adc[i] = combine_diff_sample(dma_buf_[i * 2], dma_buf_[i * 2 + 1]);
        }
        return n;
    }

    // Respect post-TX blanking window so we never self-trigger.
    if (time_us_64() < blank_until_us_) {
        return 0;
    }

    // Fast ~40 us differential energy/slew trigger: rejects common-mode hum & RF glitches, triggers cleanly on chirp.
    adc_set_round_robin(0);
    uint16_t min_v = 4095, max_v = 0;
    uint32_t slew_sum = 0;
    uint16_t prev_v = 0;
    for (int i = 0; i < 8; ++i) {
        adc_select_input(adc_pos_input_);
        uint16_t p = adc_read();
        adc_select_input(adc_neg_input_);
        uint16_t n = adc_read();
        uint16_t v = combine_diff_sample(p, n);
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        if (i > 0) {
            int32_t d = static_cast<int32_t>(v) - static_cast<int32_t>(prev_v);
            slew_sum += static_cast<uint32_t>(d < 0 ? -d : d);
        }
        prev_v = v;
        if (i < 7) sleep_us(1);
    }
    if ((max_v - min_v) >= 400 && slew_sum >= 450) {
        start_adc_dma();
    }
    return 0;
}

bool PicoLineHal::transmit_digital(const uint8_t* bytes, size_t count) {
    if (!bytes || count == 0 || count + 5 > kDigTxWords) return false;

    // 200 us TDD turnaround guard so peer's 100 us post-TX blanking has cleanly ended.
    sleep_us(200);

    if (dma_active_) {
#if !PICO_RP2350
        if (dig_rx_last_count_ == 0) {
            if (++dig_rx_empty_turns_ >= 2) {
                dig_rx_inverted_ = !dig_rx_inverted_;
                dig_rx_empty_turns_ = 0;
            }
        }
#endif
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    pio_sm_set_enabled(pio_, dig_rx_sm_, false);
    adc_run(false);
    adc_set_round_robin(0);
    dig_rx_last_count_ = 0;

    // Encode 2 idle HIGH words, 2 wake preamble bytes (0x55, 0x55), each payload byte as
    // 10 complementary bit-pairs (start=0b10, 8 data, stop=0b01), and 1 trailing idle HIGH word.
    constexpr uint32_t kIdleHighWord = 0x00055555u; // ten 0b01 pairs
    auto encode_byte = [](uint8_t b) -> uint32_t {
        uint32_t w = 0x2u; // start bit = 0b10 (TX+=0, TX-=1)
        for (int bit = 0; bit < 8; ++bit) {
            uint32_t pair = ((b >> bit) & 1u) ? 0x1u : 0x2u; // 1->0b01, 0->0b10
            w |= pair << (2 * (bit + 1));
        }
        w |= 0x1u << 18; // stop bit = 0b01 (TX+=1, TX-=0)
        return w;
    };
    size_t nw = 0;
    dig_tx_words[nw++] = kIdleHighWord;
    dig_tx_words[nw++] = kIdleHighWord;
    dig_tx_words[nw++] = encode_byte(0x55);
    dig_tx_words[nw++] = encode_byte(0x55);
    for (size_t i = 0; i < count; ++i) {
        dig_tx_words[nw++] = encode_byte(bytes[i]);
    }
    dig_tx_words[nw++] = kIdleHighWord;

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        pio_gpio_init(pio_, pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_8MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
    // Pre-drive idle HIGH (TX+=1, TX-=0) before enabling outputs so there is no startup glitch.
    pio_sm_set_pins_with_mask(pio_, dig_tx_sm_, 1u << tx_pos_gpio_,
                              (1u << tx_pos_gpio_) | (1u << tx_neg_gpio_));
    pio_sm_set_consecutive_pindirs(pio_, dig_tx_sm_, tx_pos_gpio_, 2, true);
    pio_sm_clear_fifos(pio_, dig_tx_sm_);
    pio_sm_restart(pio_, dig_tx_sm_);
    pio_sm_exec(pio_, dig_tx_sm_, pio_encode_jmp(dig_tx_offset_));

    dma_channel_config cfg = dma_channel_get_default_config(tx_dma_chan_);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio_, dig_tx_sm_, true));
    dma_channel_configure(tx_dma_chan_, &cfg, &pio_->txf[dig_tx_sm_], dig_tx_words, nw, true);

    pio_sm_set_enabled(pio_, dig_tx_sm_, true);
    dma_channel_wait_for_finish_blocking(tx_dma_chan_);
    while (!pio_sm_is_tx_fifo_empty(pio_, dig_tx_sm_)) {
        tight_loop_contents();
    }
    sleep_us(120); // Drain final bit-pairs from shift register (10 bits @ 125 kbps = 80 us)

    pio_sm_set_enabled(pio_, dig_tx_sm_, false);
    pio_sm_set_consecutive_pindirs(pio_, dig_tx_sm_, tx_pos_gpio_, 2, false);
    set_line_high_z();

    blank_until_us_ = time_us_64() + 100;
    return true;
}

size_t PicoLineHal::receive_digital(uint8_t* out_bytes, size_t max_count) {
    if (!digital_mode_ || !out_bytes || max_count == 0) return 0;

#if PICO_RP2350
    // RP2350-E9 workaround: sample RX+ via ADC0 (IE=0) @ 500 kS/s (exact 4 samples/bit @ 125 kbps)
    // and decode 8N1 UART frames directly without interpolation.
    const uint64_t now_us = time_us_64();
    if (!dma_active_) {
        if (now_us < blank_until_us_) return 0;
        adc_set_round_robin(0);
        adc_select_input(adc_pos_input_);
        uint16_t min_v = 4095, max_v = 0;
        for (int i = 0; i < 8; ++i) {
            uint16_t v = adc_read() & 0x0FFFu;
            if (v < min_v) min_v = v;
            if (v > max_v) max_v = v;
            if (i < 7) sleep_us(2);
        }
        if ((max_v - min_v) >= 250) {
            adc_run(false);
            adc_fifo_drain();
            adc_set_round_robin(0);
            adc_select_input(adc_pos_input_);
            adc_set_clkdiv(0.0f); // 48 MHz / 96 = 500.000 kS/s exact
            dma_channel_config cfg = dma_channel_get_default_config(dma_chan_);
            channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
            channel_config_set_read_increment(&cfg, false);
            channel_config_set_write_increment(&cfg, true);
            channel_config_set_dreq(&cfg, DREQ_ADC);
            dma_channel_configure(dma_chan_, &cfg, dma_buf_, &adc_hw->fifo, kDigAdcMaxSamples, true);
            dma_active_ = true;
            last_checked_written_ = 0;
            quiet_chunks_ = 0;
            adc_run(true);
        }
        return 0;
    }

    size_t remaining = dma_hw->ch[dma_chan_].transfer_count;
    size_t written = (remaining <= kDigAdcMaxSamples) ? (kDigAdcMaxSamples - remaining) : 0;
    bool done = !dma_channel_is_busy(dma_chan_);
    if (!done && written >= last_checked_written_ + 512) {
        size_t start = written - 512;
        uint16_t min_v = 4095, max_v = 0;
        for (size_t i = start; i < written; ++i) {
            uint16_t v = dma_buf_[i] & 0x0FFFu;
            if (v < min_v) min_v = v;
            if (v > max_v) max_v = v;
        }
        last_checked_written_ = written;
        if ((max_v - min_v) < 250) {
            ++quiet_chunks_;
        } else {
            quiet_chunks_ = 0;
        }
        if (quiet_chunks_ >= 2) {
            done = true;
        }
    }
    if (!done) return 0;

    dma_channel_abort(dma_chan_);
    adc_run(false);
    adc_set_round_robin(0);
    dma_active_ = false;
    if (written < 40) return 0;

    uint16_t gmin = 4095, gmax = 0;
    for (size_t i = 0; i < written; ++i) {
        uint16_t v = dma_buf_[i] & 0x0FFFu;
        if (v < gmin) gmin = v;
        if (v > gmax) gmax = v;
    }
    const int32_t mid = (static_cast<int32_t>(gmin) + static_cast<int32_t>(gmax)) >> 1;
    const size_t total_sub = written; // Exact 4x oversampled (2.0 us/sample @ 125 kbps)

    auto bit_at = [&](size_t sub, bool inv) -> uint8_t {
        bool high = (static_cast<int32_t>(dma_buf_[sub] & 0x0FFFu) >= mid);
        return (inv ? !high : high) ? 1u : 0u;
    };

    auto decode_uart = [&](bool inv, uint8_t* dst, size_t cap) -> size_t {
        size_t out_n = 0;
        size_t i = 0;
        // Wait for line to be seen idle HIGH at least once before arming start-bit detection.
        while (i < total_sub && bit_at(i, inv) == 0) ++i;
        while (i < total_sub && out_n < cap) {
            if (bit_at(i, inv) != 0) {
                ++i;
                continue;
            }
            const size_t pos = i + 6; // middle of data bit 0
            if (pos + 32 >= total_sub) break;
            uint8_t val = 0;
            for (int b = 0; b < 8; ++b) {
                val |= static_cast<uint8_t>(bit_at(pos + static_cast<size_t>(b) * 4u, inv) << b);
            }
            const size_t stop_pos = pos + 32; // middle of stop bit
            if (bit_at(stop_pos, inv) == 1) {
                dst[out_n++] = val;
                i = stop_pos + 1;
            } else {
                i = stop_pos;
                while (i < total_sub && bit_at(i, inv) == 0) ++i;
            }
        }
        return out_n;
    };

    auto has_sync = [](const uint8_t* buf, size_t n) -> bool {
        for (size_t i = 0; i + 1 < n; ++i) {
            if (buf[i] == PhyDigital::kSync0 && buf[i + 1] == PhyDigital::kSync1) return true;
        }
        return false;
    };

    bool inv = dig_rx_inverted_;
    size_t n = decode_uart(inv, out_bytes, max_count);
    if (!has_sync(out_bytes, n)) {
        size_t n2 = decode_uart(!inv, out_bytes, max_count);
        if (has_sync(out_bytes, n2)) {
            dig_rx_inverted_ = !inv;
            n = n2;
        }
    }
    return n;
#else
    const uint64_t now_us = time_us_64();
    if (!dma_active_) {
        if (now_us < blank_until_us_) return 0;

        pio_sm_set_enabled(pio_, dig_rx_sm_, false);
        pio_sm_clear_fifos(pio_, dig_rx_sm_);
        pio_sm_restart(pio_, dig_rx_sm_);
        pio_sm_exec(pio_, dig_rx_sm_, pio_encode_jmp(dig_rx_offset_));

        dma_channel_config cfg = dma_channel_get_default_config(dma_chan_);
        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
        channel_config_set_read_increment(&cfg, false);
        channel_config_set_write_increment(&cfg, true);
        channel_config_set_dreq(&cfg, pio_get_dreq(pio_, dig_rx_sm_, false));
        const volatile uint8_t* rxf_top =
            reinterpret_cast<const volatile uint8_t*>(&pio_->rxf[dig_rx_sm_]) + 3;
        dma_channel_configure(dma_chan_, &cfg, dig_rx_buf, rxf_top, kDigRxBufSize, true);

        pio_sm_set_enabled(pio_, dig_rx_sm_, true);
        dma_active_ = true;
        dig_rx_last_count_ = 0;
        dig_rx_last_change_us_ = now_us;
        return 0;
    }

    const size_t remaining = dma_hw->ch[dma_chan_].transfer_count;
    const size_t written = (remaining <= kDigRxBufSize) ? (kDigRxBufSize - remaining) : 0;
    if (written != dig_rx_last_count_) {
        dig_rx_last_count_ = written;
        dig_rx_last_change_us_ = now_us;
    }

    bool done = !dma_channel_is_busy(dma_chan_);
    if (!done && written >= PhyDigital::kHeaderBytes + PhyDigital::kCrcBytes) {
        // Early-complete as soon as a full framed [0xA5][0x5A][len][payload][crc16] is received.
        for (size_t pos = 0; pos + PhyDigital::kHeaderBytes <= written; ++pos) {
            if (dig_rx_buf[pos] != PhyDigital::kSync0 ||
                dig_rx_buf[pos + 1] != PhyDigital::kSync1) {
                continue;
            }
            size_t plen = static_cast<size_t>(dig_rx_buf[pos + 2]) |
                          (static_cast<size_t>(dig_rx_buf[pos + 3]) << 8);
            if (plen >= 1 && plen <= PhyDigital::kMaxPayloadBytes) {
                if (pos + PhyDigital::kHeaderBytes + plen + PhyDigital::kCrcBytes <= written) {
                    done = true;
                    break;
                }
            }
        }
    }
    if (!done && written > 0 && now_us >= dig_rx_last_change_us_ &&
        (now_us - dig_rx_last_change_us_) >= 1600) {
        done = true;
    }
    if (!done && written == 0 && now_us >= dig_rx_last_change_us_ &&
        (now_us - dig_rx_last_change_us_) >= 450000) {
        // No valid bytes received at all (e.g., crossed pair keeps idle inverted): flip RX polarity.
        dig_rx_inverted_ = !dig_rx_inverted_;
        gpio_set_inover(rx_pos_gpio_, dig_rx_inverted_ ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
        dig_rx_last_change_us_ = now_us;
        return 0;
    }
    if (!done) return 0;

    pio_sm_set_enabled(pio_, dig_rx_sm_, false);
    dma_channel_abort(dma_chan_);
    dma_active_ = false;
    dig_rx_last_count_ = 0;

    size_t n = (written < max_count) ? written : max_count;
    if (n > 0) dig_rx_empty_turns_ = 0;
    for (size_t i = 0; i < n; ++i) {
        out_bytes[i] = dig_rx_buf[i];
    }
    return n;
#endif
}

} // namespace spldsl::pico

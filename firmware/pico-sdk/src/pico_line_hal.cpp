#include "pico_line_hal.hpp"
#include "analog_rx.hpp"
#include "sigma_delta_tx.hpp"

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "line_tx.pio.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"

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

// RP2040-E11 ADC nonlinearity compensation (DNL spikes of ~8 LSB at codes 512, 1536, 2560, 3584).
// Re-centers the 4-step INL staircase symmetrically around midscale (2048); compiled out on RP2350.
inline int32_t correct_adc_e11(uint16_t raw) {
    int32_t c = static_cast<int32_t>(raw & 0x0FFFu);
#if !PICO_RP2350
    constexpr int32_t kStep = 8;
    int32_t corr = -2 * kStep;
    if (c >= 512)  corr += (c == 512)  ? (kStep / 2) : kStep;
    if (c >= 1536) corr += (c == 1536) ? (kStep / 2) : kStep;
    if (c >= 2560) corr += (c == 2560) ? (kStep / 2) : kStep;
    if (c >= 3584) corr += (c == 3584) ? (kStep / 2) : kStep;
    c += corr;
#endif
    return c;
}

// 2nd-order Thiran all-pass half-sample delay (d = 1.5 samples, a = [1, 2/5, -1/35])
// on ADC0 (RX+) paired with an exact 2-sample delay on ADC1 (RX-).
// Compensates the 2 us round-robin ADC stagger at 500 kS/s (250 kS/s per wire):
// restores +1.3..1.6 dB differential gain at 94-113 kHz and boosts CMR by 25-95 dB.
template <typename StateT>
inline uint16_t combine_diff_skew(uint16_t raw_pos, uint16_t raw_neg, StateT& st) {
    constexpr int32_t kA1Q16 = 26214;  //  2/5  * 65536
    constexpr int32_t kA2Q16 = -1872;  // -1/35 * 65536
    const int32_t xp = correct_adc_e11(raw_pos) - 2048;
    const int32_t xn = correct_adc_e11(raw_neg) - 2048;
    int32_t yp = ((kA2Q16 * xp + kA1Q16 * st.xp1 - kA1Q16 * st.yp1 - kA2Q16 * st.yp2 + 32768) >> 16) + st.xp2;
    if (yp < -4096) yp = -4096;
    else if (yp > 4096) yp = 4096;
    const int32_t yn = st.xn2;
    st.xp2 = st.xp1; st.xp1 = xp;
    st.yp2 = st.yp1; st.yp1 = yp;
    st.xn2 = st.xn1; st.xn1 = xn;
    int32_t v = 2048 + ((yp - yn) >> 1);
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

    // Initialize ADC0 (GPIO26, RX+) and ADC1 (GPIO27, RX-) @ 500.000 kS/s round-robin = 250.000 kS/s per wire (0 ppm).
    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    adc_gpio_init(rx_neg_gpio_);
    adc_select_input(adc_pos_input_);
    adc_set_round_robin(0);
    adc_fifo_setup(false, false, 1, false, false);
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
    // Enable FIFO/DREQ only for DMA. Clear sticky W1C flags with the
    // configuration write before the first conversion of this capture.
    adc_hw->fcs = ADC_FCS_EN_BITS | ADC_FCS_DREQ_EN_BITS |
                  (1u << ADC_FCS_THRESH_LSB) | ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS;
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
    stream_skew_ = {};
    stream_skew_pos_ = 0;
    adc_run(true);
}

void PicoLineHal::set_line_high_z() {
    pio_sm_set_enabled(pio_, sm_, false);
    if (dma_active_) {
        // Safe per-channel abort BEFORE stopping ADC (avoids RP2040 DREQ abort stall; never write al1_ctrl = 0!).
        dma_channel_abort(dma_chan_);
        dma_active_ = false;
    }
    adc_run(false);
    adc_set_round_robin(0);

    // Switch both TX pins (GPIO20 TX+, GPIO21 TX-) to true High-Z so the differential pair is unloaded during RX.
    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false);
    }

    // Analog DMT/CSS mode: keep RX pins as ADC0/ADC1 (IE=0).
    gpio_set_inover(rx_pos_gpio_, GPIO_OVERRIDE_NORMAL);
    adc_gpio_init(rx_pos_gpio_);
    adc_gpio_init(rx_neg_gpio_);
    adc_select_input(adc_pos_input_);
    adc_fifo_drain();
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

    // Ensure 500 us turnaround guard from the end of the last received burst so the peer's
    // 350 us post-TX blanking has cleanly ended; skip waiting if decoding already used the time.
    if (last_rx_end_us_ != 0) {
        const uint64_t ready_us = last_rx_end_us_ + 500ULL;
        const uint64_t now_us = time_us_64();
        if (now_us < ready_us) {
            sleep_us(ready_us - now_us);
        }
        last_rx_end_us_ = 0;
    }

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

    // Ensure 500 us turnaround guard from the end of the last received burst so the peer's
    // 350 us post-TX blanking has cleanly ended; skip waiting if decoding already used the time.
    if (last_rx_end_us_ != 0) {
        const uint64_t ready_us = last_rx_end_us_ + 500ULL;
        const uint64_t now_us = time_us_64();
        if (now_us < ready_us) {
            sleep_us(ready_us - now_us);
        }
        last_rx_end_us_ = 0;
    }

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
        // Only count overflows while DMA is still consuming samples. After
        // completion the free-running ADC can legitimately fill the FIFO.
        const bool overflow = (adc_hw->fcs & ADC_FCS_OVER_BITS) != 0;
        if (dma_channel_is_busy(dma_chan_)) {
            if (overflow) {
                // A missing conversion can reverse the ADC0/1 pairing mid-burst.
                ++adc_overs_;
                set_line_high_z();
                return 0;
            }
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
                if (quiet_window(sum_abs_diff, wake_vpp_)) {
                    ++quiet_chunks_;
                } else {
                    quiet_chunks_ = 0;
                }
                if (quiet_chunks_ >= 2) {
                    dma_channel_abort(dma_chan_);
                    adc_run(false);
                    adc_set_round_robin(0);
                    dma_active_ = false;
                    last_rx_end_us_ = time_us_64();
                    size_t n = (max_count < written) ? max_count : written;
                    DiffSkewState sk = {};
                    for (size_t i = 0; i < n; ++i) {
                        out_adc[i] = combine_diff_skew(dma_buf_[i * 2], dma_buf_[i * 2 + 1], sk);
                    }
                    return n;
                }
            }
            return 0;
        }
        dma_active_ = false;
        adc_run(false);
        adc_set_round_robin(0);
        last_rx_end_us_ = time_us_64();
        size_t n = (max_count < rx_window_samples_) ? max_count : rx_window_samples_;
        DiffSkewState sk = {};
        for (size_t i = 0; i < n; ++i) {
            out_adc[i] = combine_diff_skew(dma_buf_[i * 2], dma_buf_[i * 2 + 1], sk);
        }
        return n;
    }

    // Respect post-TX blanking window so we never self-trigger.
    if (time_us_64() < blank_until_us_) {
        return 0;
    }

    // Single-shot reads consume RESULT directly and would fill the FIFO.
    adc_fifo_setup(false, false, 1, false, false);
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
    if (wake_detected(max_v - min_v, slew_sum)) {
        wake_vpp_ = max_v - min_v;
        start_adc_dma();
    }
    return 0;
}

size_t PicoLineHal::rx_available_samples() const {
    if (!dma_active_) return 0;
    const size_t total_raw = rx_window_samples_ * 2;
    const size_t remaining_raw = dma_hw->ch[dma_chan_].transfer_count;
    return (remaining_raw <= total_raw) ? ((total_raw - remaining_raw) / 2) : 0;
}

size_t PicoLineHal::read_rx_samples(size_t offset, uint16_t* dst, size_t count) const {
    if (!dst || count == 0 || !dma_active_) return 0;
    const size_t avail = rx_available_samples();
    if (offset >= avail) return 0;
    const size_t n = (count < avail - offset) ? count : (avail - offset);
    if (offset == stream_skew_pos_) {
        for (size_t i = 0; i < n; ++i) {
            const size_t idx = (offset + i) * 2;
            dst[i] = combine_diff_skew(dma_buf_[idx], dma_buf_[idx + 1], stream_skew_);
        }
        stream_skew_pos_ = offset + n;
    } else {
        DiffSkewState tmp = {};
        for (size_t i = 0; i < n; ++i) {
            const size_t idx = (offset + i) * 2;
            dst[i] = combine_diff_skew(dma_buf_[idx], dma_buf_[idx + 1], tmp);
        }
    }
    return n;
}

void PicoLineHal::finish_rx_capture() {
    last_rx_end_us_ = time_us_64();
    set_line_high_z();
}

} // namespace spldsl::pico

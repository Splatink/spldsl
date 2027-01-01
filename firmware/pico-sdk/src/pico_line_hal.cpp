#include "pico_line_hal.hpp"
#include "analog_rx.hpp"
#include "sigma_delta_tx.hpp"

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/regs/dreq.h"
#include "hardware/resets.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "spldsl/config.hpp"

namespace spldsl::pico {

namespace {

// 2nd-order Thiran all-pass half-sample delay (d = 1.5 samples, a = [1, 2/5, -1/35])
// on ADC0 (RX+) paired with an exact 2-sample delay on ADC1 (RX-).
// Compensates the 2 us round-robin ADC stagger at 500 kS/s (250 kS/s per wire):
// restores +1.3..1.6 dB differential gain at 94-113 kHz and boosts CMR by 25-95 dB.
template <typename StateT>
inline uint16_t combine_diff_skew(uint16_t raw_pos, uint16_t raw_neg, StateT& st) {
    constexpr int32_t kA1Q16 = 26214;  //  2/5  * 65536
    constexpr int32_t kA2Q16 = -1872;  // -1/35 * 65536
    const int32_t xp = (raw_pos & 0x0FFF) - 2048;
    const int32_t xn = (raw_neg & 0x0FFF) - 2048;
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
    if (inited_) return true;

    // Configure clk_hstx = 128.000 MHz / 4 = 32.000 MHz exact (0 ppm, zero fractional jitter).
    clock_configure_int_divider(clk_hstx, 0,
                                CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                                clock_get_hz(clk_sys), 4u);
    reset_unreset_block_num_wait_blocking(RESET_HSTX);

    // Ensure clk_adc is on 48.000 MHz pll_usb for exact 500.000 kS/s round-robin (250.000 kS/s/wire, 0 ppm).
    clock_configure_int_divider(clk_adc, 0,
                                CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                48000000u, 1u);

    // Initialize ADC0 (GPIO26, RX+) and ADC1 (GPIO27, RX-).
    adc_init();
    adc_gpio_init(rx_pos_gpio_);
    adc_gpio_init(rx_neg_gpio_);
    adc_select_input(adc_pos_input_);
    adc_set_round_robin(0);
    adc_fifo_setup(false, false, 1, false, false);
    adc_set_clkdiv(0.0f); // 48 MHz / 96 cycles = 500,000 conv/s -> 250,000 differential pairs/s exact

    // Claim unused DMA channels for ADC RX and HSTX Differential Sigma-Delta TX.
    dma_chan_ = dma_claim_unused_channel(true);
    tx_dma_chan_ = dma_claim_unused_channel(true);
    inited_ = true;
    set_line_high_z();
    return true;
}

void PicoLineHal::deinit() {
    if (!inited_) return;
    set_line_high_z();
    if (tx_dma_chan_ >= 0) {
        dma_channel_cleanup(tx_dma_chan_);
        dma_channel_unclaim(tx_dma_chan_);
        tx_dma_chan_ = -1;
    }
    if (dma_chan_ >= 0) {
        dma_channel_unclaim(dma_chan_);
        dma_chan_ = -1;
    }
    // Park clk_hstx safely on 48 MHz pll_usb before any pll_sys reconfiguration.
    clock_configure_int_divider(clk_hstx, 0,
                                CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                48000000u, 1u);
    inited_ = false;
}

void PicoLineHal::enable_hstx_tx() {
    reset_unreset_block_num_wait_blocking(RESET_HSTX);
    // SDR 32.000 MHz complementary output: bit[pos] = normal, bit[neg] = INV (exact hardware complement).
    // N_SHIFTS = 0 (32 shifts/word), SHIFT = 1 (1 bit/cycle) -> 32 PDM bits per 32-bit DMA word.
    const uint bit_pos = tx_pos_gpio_ - 12u;
    const uint bit_neg = tx_neg_gpio_ - 12u;
    hstx_ctrl_hw->bit[bit_pos] = (0u << HSTX_CTRL_BIT0_SEL_P_LSB) |
                                 (0u << HSTX_CTRL_BIT0_SEL_N_LSB);
    hstx_ctrl_hw->bit[bit_neg] = (0u << HSTX_CTRL_BIT0_SEL_P_LSB) |
                                 (0u << HSTX_CTRL_BIT0_SEL_N_LSB) |
                                 HSTX_CTRL_BIT0_INV_BITS;
    hstx_ctrl_hw->csr = (0u << HSTX_CTRL_CSR_N_SHIFTS_LSB) |
                        (1u << HSTX_CTRL_CSR_SHIFT_LSB);

    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_set_function(pin, GPIO_FUNC_HSTX);
        gpio_disable_pulls(pin);
        gpio_set_input_enabled(pin, false); // Keep Schmitt triggers off during 32 MHz TX
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
        gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    }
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
    channel_config_set_high_priority(&cfg, true);
    dma_channel_configure(dma_chan_, &cfg, dma_buf_, &adc_hw->fifo, rx_window_samples_ * 2, true);
    dma_active_ = true;
    last_checked_written_ = 0;
    quiet_chunks_ = 0;
    stream_skew_ = {};
    stream_skew_pos_ = 0;
    adc_run(true);
}

void PicoLineHal::set_line_high_z() {
    hstx_ctrl_hw->csr = 0;
    adc_run(false);
    if (dma_active_) {
        dma_channel_cleanup(dma_chan_);
        dma_active_ = false;
    }
    adc_set_round_robin(0);

    // Switch both TX pins (GPIO12 TX+, GPIO13 TX-) to true High-Z so the differential pair is unloaded during RX.
    for (uint pin : {tx_pos_gpio_, tx_neg_gpio_}) {
        gpio_set_function(pin, GPIO_FUNC_NULL);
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

static bool __not_in_flash_func(stream_sigma_delta_tx_dma)(int tx_dma_chan,
                                                           uint32_t tx_buf[2][512], size_t chunk_words,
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

    size_t n0 = fill_pdm_chunk(st, tx_buf[0], chunk_words);
    if (n0 == 0) return false;

    dma_channel_config cfg = dma_channel_get_default_config(tx_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, DREQ_HSTX);
    channel_config_set_high_priority(&cfg, true);
    dma_channel_configure(tx_dma_chan, &cfg, &hstx_fifo_hw->fifo, tx_buf[0], n0, false);

    // Pre-fill 4 midscale words in the 8-word HSTX FIFO, then start DMA + HSTX.
    for (int i = 0; i < 4; ++i) {
        hstx_fifo_hw->fifo = kPdm32[16];
    }
    dma_channel_start(tx_dma_chan);
    hstx_ctrl_hw->csr |= HSTX_CTRL_CSR_EN_BITS;

    bool stalled = false;
    size_t cur = 0;
    while (true) {
        size_t next = cur ^ 1u;
        size_t n_next = fill_pdm_chunk(st, tx_buf[next], chunk_words);
        dma_channel_wait_for_finish_blocking(tx_dma_chan);
        if (n_next == 0) break;
        if (hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS) stalled = true;
        dma_channel_transfer_from_buffer_now(tx_dma_chan, tx_buf[next], n_next);
        cur = next;
    }

    while (!(hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS)) {
        tight_loop_contents();
    }
    return stalled;
}

static bool __not_in_flash_func(stream_sigma_delta_tx_dma_stream)(int tx_dma_chan,
                                                                  uint32_t tx_buf[2][512], size_t chunk_words,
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

    size_t n0 = fill_pdm_chunk_stream(st, tx_buf[0], chunk_words);
    if (n0 == 0) return false;

    dma_channel_config cfg = dma_channel_get_default_config(tx_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, DREQ_HSTX);
    channel_config_set_high_priority(&cfg, true);
    dma_channel_configure(tx_dma_chan, &cfg, &hstx_fifo_hw->fifo, tx_buf[0], n0, false);

    // Pre-fill 4 midscale words in the 8-word HSTX FIFO, then start DMA + HSTX.
    for (int i = 0; i < 4; ++i) {
        hstx_fifo_hw->fifo = kPdm32[16];
    }
    dma_channel_start(tx_dma_chan);
    hstx_ctrl_hw->csr |= HSTX_CTRL_CSR_EN_BITS;

    bool stalled = false;
    size_t cur = 0;
    while (true) {
        size_t next = cur ^ 1u;
        size_t n_next = fill_pdm_chunk_stream(st, tx_buf[next], chunk_words);
        dma_channel_wait_for_finish_blocking(tx_dma_chan);
        if (n_next == 0) break;
        if (hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS) stalled = true;
        dma_channel_transfer_from_buffer_now(tx_dma_chan, tx_buf[next], n_next);
        cur = next;
    }

    while (!(hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS)) {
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

    enable_hstx_tx();

    if (stream_sigma_delta_tx_dma(tx_dma_chan_, tx_pdm_buf_, kTxChunkWords, samples_q15, count)) {
        ++tx_stalls_;
    }

    sleep_us(4); // Drain final 32-bit word (1.0 us @ 32 MHz) with margin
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

    enable_hstx_tx();

    if (stream_sigma_delta_tx_dma_stream(tx_dma_chan_, tx_pdm_buf_, kTxChunkWords,
                                         total_samples, producer, ctx)) {
        ++tx_stalls_;
    }

    sleep_us(4); // Drain final 32-bit word (1.0 us @ 32 MHz) with margin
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

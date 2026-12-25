#include <cmath>
#include <cstdio>
#include <cstring>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdio.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "tusb.h"
#include "flash_config.hpp"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/cobs.hpp"
#include "spldsl/modem.hpp"

namespace {

constexpr uint kStatusLedGpio = 15;
constexpr uint kBuzzerGpio = 14;

#if SPLDSL_IS_MASTER
constexpr uint16_t kBuzzerPwmWrap = 255; // 8-bit amplitude resolution
constexpr float kBuzzerPwmClkDiv = 20.0f; // 150 MHz / (20 * 256) = 29,296.875 Hz ultrasonic carrier

uint8_t g_sine_lut[256]; // Lives in SRAM so ISR never touches QSPI Flash XIP
uint g_buzzer_slice = 0;
uint g_buzzer_chan = 0;
float g_buzzer_fs_hz = 29296.875f;
volatile uint32_t g_sine_phase = 0;
volatile uint32_t g_sine_inc = 0;

void __not_in_flash_func(buzzer_pwm_wrap_isr)() {
    pwm_clear_irq(g_buzzer_slice);
    uint32_t phase = g_sine_phase + g_sine_inc;
    g_sine_phase = phase;
    pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, g_sine_lut[phase >> 24]);
}

void init_buzzer_pwm() {
    // Soft-clipped warm sine LUT (tanh saturation): rolls off harsh high harmonics
    // while keeping enough 3rd/5th/7th harmonic energy (~1.3-3 kHz) to drive a passive piezo audibly at 425 Hz.
    const double norm = std::tanh(4.0);
    for (int i = 0; i < 256; ++i) {
        double angle = (2.0 * 3.14159265358979323846 * static_cast<double>(i)) / 256.0;
        double shaped = std::tanh(4.0 * std::sin(angle)) / norm;
        int v = static_cast<int>(std::lround(128.0 + 127.0 * shaped));
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        g_sine_lut[i] = static_cast<uint8_t>(v);
    }

    gpio_set_function(kBuzzerGpio, GPIO_FUNC_PWM);
    g_buzzer_slice = pwm_gpio_to_slice_num(kBuzzerGpio);
    g_buzzer_chan = pwm_gpio_to_channel(kBuzzerGpio);
    g_buzzer_fs_hz = static_cast<float>(clock_get_hz(clk_sys)) /
                     (kBuzzerPwmClkDiv * static_cast<float>(kBuzzerPwmWrap + 1));

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, kBuzzerPwmClkDiv);
    pwm_config_set_wrap(&cfg, kBuzzerPwmWrap);
    pwm_init(g_buzzer_slice, &cfg, true);
    pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, 0);

    pwm_clear_irq(g_buzzer_slice);
    pwm_set_irq_enabled(g_buzzer_slice, false);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, buzzer_pwm_wrap_isr);
    irq_set_enabled(PWM_IRQ_WRAP, true);
}

void buzzer_tone_cb(uint16_t freq_hz, void* /*user*/) {
    if (freq_hz < 20 || freq_hz > 10000) {
        pwm_set_irq_enabled(g_buzzer_slice, false);
        pwm_clear_irq(g_buzzer_slice);
        g_sine_inc = 0;
        pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, 0);
        return;
    }
    double inc = static_cast<double>(freq_hz) * (4294967296.0 / static_cast<double>(g_buzzer_fs_hz));
    g_sine_inc = static_cast<uint32_t>(std::llround(inc));
    pwm_clear_irq(g_buzzer_slice);
    pwm_set_irq_enabled(g_buzzer_slice, true);
}
#endif

// Cisco IOS-like serial CLI is handled on Core 0 by SerialConsole.

// Lock-free SPSC packet ring buffer for inter-core communication (Core 0 <-> Core 1).
template <size_t Depth, size_t MaxBytes>
class SpscPacketRing {
public:
    bool push(const uint8_t* data, size_t len) {
        if (!data || len == 0 || len > MaxBytes) return false;
        size_t head = head_;
        size_t next = (head + 1) % Depth;
        if (next == tail_) return false;
        std::memcpy(slots_[head].data, data, len);
        slots_[head].len = static_cast<uint16_t>(len);
        __dmb();
        head_ = next;
        return true;
    }

    bool pop(uint8_t* out, size_t max_len, size_t& out_len) {
        size_t tail = tail_;
        if (tail == head_) return false;
        __dmb();
        uint16_t n = slots_[tail].len;
        if (n > max_len) n = static_cast<uint16_t>(max_len);
        std::memcpy(out, slots_[tail].data, n);
        out_len = n;
        __dmb();
        tail_ = (tail + 1) % Depth;
        return true;
    }

private:
    struct Slot {
        uint8_t data[MaxBytes];
        uint16_t len = 0;
    };
    Slot slots_[Depth] = {};
    volatile size_t head_ = 0;
    volatile size_t tail_ = 0;
};

// Lock-free double-buffered latest-stats mailbox (producer = Core 1, consumer = Core 0).
class StatsMailbox {
public:
    void publish(const spldsl::StatsSnapshot& snap) {
        uint32_t next_idx = active_idx_ ^ 1u;
        snap_[next_idx] = snap;
        __dmb();
        active_idx_ = next_idx;
        ++seq_;
    }

    bool consume(spldsl::StatsSnapshot& out_snap, uint32_t& last_seq) const {
        uint32_t s = seq_;
        if (s == last_seq) return false;
        __dmb();
        uint32_t idx = active_idx_;
        out_snap = snap_[idx];
        __dmb();
        last_seq = s;
        return true;
    }

private:
    spldsl::StatsSnapshot snap_[2] = {};
    volatile uint32_t active_idx_ = 0;
    volatile uint32_t seq_ = 0;
};

// Explicit 24 KB static stack for Core 1.
static uint32_t g_core1_stack[6144]; // 24,576 bytes

spldsl::pico::PicoClockHal g_clock_hal;
spldsl::pico::PicoLineHal g_line_hal(20, 21, 26, 27); // TX+=GPIO20, TX-=GPIO21 (PIO1 diff SD DAC), RX+=GPIO26 (ADC0), RX-=GPIO27 (ADC1)

SpscPacketRing<16, 256> g_c0_to_c1_tx;
SpscPacketRing<16, 256> g_c1_to_c0_rx;
StatsMailbox g_c1_to_c0_stats;
volatile uint8_t g_live_link_state = 0; // LinkState::Idle
volatile uint32_t g_fail_stages[7] = {};
volatile uint32_t g_tx_stalls = 0;
volatile uint32_t g_tx_dur_us = 0;
volatile uint32_t g_demod_us = 0;
volatile uint32_t g_voice_tx_frames = 0;
volatile uint32_t g_voice_rx_frames = 0;
volatile uint32_t g_voice_drops = 0;
volatile uint8_t g_active_snr_margin = 2;
volatile uint8_t g_active_max_mod = 6;
volatile uint32_t g_active_tone_mask = spldsl::kDefaultToneMask;
spldsl::ModemConfig g_boot_modem_cfg = {};

class Core1HostProxy : public spldsl::IBleHal {
public:
    bool send_rx_notification(const uint8_t* data, size_t len) override {
        return g_c1_to_c0_rx.push(data, len);
    }

    bool send_stats_notification(const uint8_t* data, size_t len) override {
        spldsl::StatsSnapshot snap;
        spldsl::deserialize_stats(data, len, snap);
        g_c1_to_c0_stats.publish(snap);
        return true;
    }
};

Core1HostProxy g_core1_host_proxy;

// Core 1: Dedicated real-time TDD-DMT / OFDM modem (PIO1 Sigma-Delta TX, ADC DMA RX, Q15 FFT, Equalizer, FEC).
void core1_entry() {
    multicore_lockout_victim_init();
    g_line_hal.init();

    static spldsl::Modem modem(g_line_hal, g_core1_host_proxy, g_clock_hal, g_boot_modem_cfg);

    static uint8_t tx_buf[256];
    while (true) {
        size_t len = 0;
        while (g_c0_to_c1_tx.pop(tx_buf, sizeof(tx_buf), len)) {
            modem.on_ble_tx_write(tx_buf, len);
        }

        modem.tick();
        g_live_link_state = static_cast<uint8_t>(modem.stats().link_state);
        for (size_t i = 1; i < 7; ++i) g_fail_stages[i] = modem.fail_stage_count(i);
        g_tx_stalls = g_line_hal.tx_stall_count();
        g_tx_dur_us = modem.last_tx_dur_us();
        g_demod_us = modem.last_demod_us();
        g_voice_tx_frames = modem.voice_tx_frames_total();
        g_voice_rx_frames = modem.voice_rx_frames_total();
        g_voice_drops = modem.voice_drops_total();
        g_active_snr_margin = modem.active_snr_margin_db();
        g_active_max_mod = modem.active_max_mod_bits();
        g_active_tone_mask = modem.active_tone_mask();
        tight_loop_contents();
    }
}

void update_status_led(spldsl::LinkState state, uint64_t now_us) {
    uint64_t now_ms = now_us / 1000;
    bool on = false;
    switch (state) {
        case spldsl::LinkState::Idle:     on = false; break;                       // Offline = off
        case spldsl::LinkState::Dialing:  on = ((now_ms / 500) & 1u) != 0; break;  // Dialing = slow blink
        case spldsl::LinkState::Training: on = ((now_ms / 100) & 1u) != 0; break;  // Training = fast blink
        case spldsl::LinkState::Showtime: on = true; break;                        // Showtime = solid on
    }
    gpio_put(kStatusLedGpio, on ? 1 : 0);
}

void usb_output_cb(const uint8_t* data, size_t len, void* /*user*/) {
    if (!stdio_usb_connected() || !data || len == 0) return;
    for (size_t i = 0; i < len; ++i) {
        putchar_raw(data[i]);
    }
    stdio_flush();
}

bool c0_to_c1_tx_cb(const uint8_t* data, size_t len, void* /*user*/) {
    return g_c0_to_c1_tx.push(data, len);
}

void hardware_reboot_cb(void* /*user*/) {
    stdio_flush();
    sleep_ms(50);
    watchdog_reboot(0, 0, 10);
    while (true) {
        tight_loop_contents();
    }
}

void send_cdc1_frame(const uint8_t* pkt, size_t len) {
    if (!tud_cdc_n_connected(1) || !pkt || len == 0 || len > 256) return;
    static uint8_t enc[264];
    size_t n = spldsl::cobs_encode(pkt, len, enc, sizeof(enc) - 1);
    if (n == 0) return;
    enc[n++] = 0x00;
    if (tud_cdc_n_write_available(1) < n) return;
    tud_cdc_n_write(1, enc, n);
    tud_cdc_n_write_flush(1);
}

void call_state_cdc1_cb(spldsl::CallState state, spldsl::VoiceCodec active_codec,
                        spldsl::VoiceCodecPolicy policy, void* /*user*/) {
    uint8_t pkt[spldsl::kCallStatePacketBytes];
    size_t n = spldsl::make_ble_call_state_packet(state, active_codec, policy, pkt, sizeof(pkt));
    if (n > 0) send_cdc1_frame(pkt, n);
}

spldsl::PhyCounters snapshot_phy_counters() {
    spldsl::PhyCounters phy;
    for (size_t i = 1; i < 7; ++i) phy.fail_stages[i] = g_fail_stages[i];
    phy.tx_stalls = g_tx_stalls;
    phy.tx_dur_us = g_tx_dur_us;
    phy.demod_us = g_demod_us;
    phy.voice_tx_frames = g_voice_tx_frames;
    phy.voice_rx_frames = g_voice_rx_frames;
    phy.voice_drops = g_voice_drops;
    phy.live_cfg.snr_margin_db = g_active_snr_margin;
    phy.live_cfg.max_mod_bits = g_active_max_mod;
    phy.live_cfg.tone_mask = g_active_tone_mask;
    return phy;
}

} // namespace

// Core 0: USB CDC Cisco IOS-like CLI and GPIO15 status LED.
int main() {
    tusb_init();
    stdio_init_all();
    stdio_set_translate_crlf(&stdio_usb, false);

    gpio_init(kStatusLedGpio);
    gpio_set_dir(kStatusLedGpio, GPIO_OUT);
    gpio_put(kStatusLedGpio, 0);
#if SPLDSL_IS_MASTER
    init_buzzer_pwm();
#endif

    // Load startup-config from flash (if present) before launching Core 1.
#if SPLDSL_IS_MASTER
    g_boot_modem_cfg.role = spldsl::NodeRole::Master;
#else
    g_boot_modem_cfg.role = spldsl::NodeRole::Slave;
#endif
    g_boot_modem_cfg.stats_interval_us = 250000;

    spldsl::PersistedConfig saved_cfg{};
    bool has_saved_cfg = spldsl::pico::flash_config_load(saved_cfg);
    if (has_saved_cfg) {
        g_boot_modem_cfg = saved_cfg.to_modem_config();
    }

    // Launch real-time DMT modem on Core 1 with explicit 24 KB static stack.
    multicore_launch_core1_with_stack(core1_entry, g_core1_stack, sizeof(g_core1_stack));

    static spldsl::SerialConsole console(
        SPLDSL_NODE_NAME,
#if SPLDSL_IS_MASTER
        spldsl::NodeRole::Master,
#else
        spldsl::NodeRole::Slave,
#endif
        usb_output_cb, c0_to_c1_tx_cb, nullptr);
    console.set_config_store(spldsl::pico::make_flash_config_ops());
    console.set_reboot_handler(hardware_reboot_cb, nullptr);
    console.set_call_state_handler(call_state_cdc1_cb, nullptr);
#if SPLDSL_IS_MASTER
    console.set_audio_output(buzzer_tone_cb, nullptr);
#endif
    if (has_saved_cfg) {
        console.apply_persisted_config(saved_cfg);
    }

    static uint8_t pkt_buf[256];
    static uint8_t cdc1_rx_raw[264];
    static size_t cdc1_rx_len = 0;
    static uint8_t cdc1_decoded[256];
    static spldsl::StatsSnapshot latest_stats;
    uint32_t last_stats_seq = 0;

    while (true) {
        tud_task();
        bool did_work = false;
        uint64_t now = g_clock_hal.now_us();

        // 1. Read incoming bytes from USB CDC 0 (CLI console).
        for (int n = 0; n < 64; ++n) {
            int ch = getchar_timeout_us(0);
            if (ch == PICO_ERROR_TIMEOUT) break;
            did_work = true;
            console.on_rx_byte(static_cast<uint8_t>(ch), now);
        }

        // 1b. Read COBS-framed binary packets from USB CDC 1 ("SPLDSL Data").
        while (tud_cdc_n_available(1)) {
            uint8_t b = 0;
            if (tud_cdc_n_read(1, &b, 1) != 1) break;
            did_work = true;
            if (b == 0x00) {
                if (cdc1_rx_len > 0) {
                    size_t dn = spldsl::cobs_decode(cdc1_rx_raw, cdc1_rx_len,
                                                    cdc1_decoded, sizeof(cdc1_decoded));
                    cdc1_rx_len = 0;
                    if (dn >= 2) {
                        auto t = static_cast<spldsl::BleMsgType>(cdc1_decoded[0]);
                        if (t == spldsl::BleMsgType::Voice) {
                            if (console.call_state() == spldsl::CallState::Active) {
                                g_c0_to_c1_tx.push(cdc1_decoded, dn);
                            }
                        } else if (t == spldsl::BleMsgType::CallControl) {
                            console.on_host_call_control(cdc1_decoded[1], now);
                        } else if (t == spldsl::BleMsgType::Text || t == spldsl::BleMsgType::BulkData) {
                            g_c0_to_c1_tx.push(cdc1_decoded, dn);
                        }
                    }
                }
            } else if (cdc1_rx_len < sizeof(cdc1_rx_raw)) {
                cdc1_rx_raw[cdc1_rx_len++] = b;
            } else {
                cdc1_rx_len = 0; // Overflow: resync on next 0x00 delimiter
            }
        }

        // 2. Forward Core 1 decoded RX packets -> SerialConsole and CDC 1 ("SPLDSL Data").
        size_t len = 0;
        while (g_c1_to_c0_rx.pop(pkt_buf, sizeof(pkt_buf), len)) {
            did_work = true;
            console.on_rx_packet(pkt_buf, len, now);
            if (len >= 1) {
                auto t = static_cast<spldsl::BleMsgType>(pkt_buf[0]);
                if (t == spldsl::BleMsgType::Voice ||
                    t == spldsl::BleMsgType::Text ||
                    t == spldsl::BleMsgType::TextAck ||
                    t == spldsl::BleMsgType::BulkData ||
                    t == spldsl::BleMsgType::BulkAck) {
                    send_cdc1_frame(pkt_buf, len);
                }
            }
        }

        // 3. Forward Core 1 telemetry snapshot -> SerialConsole and CDC 1 ("SPLDSL Data").
        if (g_c1_to_c0_stats.consume(latest_stats, last_stats_seq)) {
            did_work = true;
            console.on_stats_update(latest_stats, snapshot_phy_counters(), now);
            if (tud_cdc_n_connected(1)) {
                size_t sn = spldsl::serialize_stats(latest_stats, pkt_buf, sizeof(pkt_buf));
                if (sn > 0) send_cdc1_frame(pkt_buf, sn);
            }
        }

        // 4. Update GPIO15 status LED and periodic console tick.
        now = g_clock_hal.now_us();
        update_status_led(static_cast<spldsl::LinkState>(g_live_link_state), now);
        console.tick(now, stdio_usb_connected());

        // Yield briefly when idle so Core 0 does not contend with Core 1 on the shared QSPI Flash XIP cache.
        if (!did_work) {
            sleep_us(200);
        }
    }
    return 0;
}

#include <cstdio>
#include <cstring>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#ifdef CYW43_WL_GPIO_SMPS_PIN
#include "pico/cyw43_arch.h"
#endif
#include "tusb.h"
#include "flash_config.hpp"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"
#include "spldsl/status_led.hpp"

namespace {

constexpr uint kStatusLedGpio = 15;
constexpr uint kBuzzerGpio = 14;

#if SPLDSL_IS_MASTER
// 1 MHz PWM tick gives exact 50% square waves from ~16 Hz to 20 kHz with a 16-bit wrap.
// A square wave drives the passive piezo much louder than a shaped sine, so the
// tone callback only reprograms wrap/level — no ISR or LUT needed.
uint g_buzzer_slice = 0;
uint g_buzzer_chan = 0;

void init_buzzer_pwm() {
    gpio_set_function(kBuzzerGpio, GPIO_FUNC_PWM);
    g_buzzer_slice = pwm_gpio_to_slice_num(kBuzzerGpio);
    g_buzzer_chan = pwm_gpio_to_channel(kBuzzerGpio);

    pwm_config cfg = pwm_get_default_config();
    float clkdiv = static_cast<float>(clock_get_hz(clk_sys)) / 1000000.0f;
    pwm_config_set_clkdiv(&cfg, clkdiv);
    pwm_config_set_wrap(&cfg, 999);
    pwm_init(g_buzzer_slice, &cfg, true);
    pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, 0);
}

void buzzer_tone_cb(uint16_t freq_hz, void* /*user*/) {
    if (freq_hz < 20 || freq_hz > 20000) {
        pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, 0);
        return;
    }
    uint32_t period_ticks = 1000000u / static_cast<uint32_t>(freq_hz);
    if (period_ticks < 2) period_ticks = 2;
    if (period_ticks > 65535) period_ticks = 65535;
    pwm_set_wrap(g_buzzer_slice, static_cast<uint16_t>(period_ticks - 1));
    pwm_set_chan_level(g_buzzer_slice, g_buzzer_chan, static_cast<uint16_t>(period_ticks / 2));
}
#endif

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
spldsl::pico::PicoLineHal g_line_hal(20, 21, 26, 27);

// Control/CLI SPSC rings (Core 0 <-> Core 1).
SpscPacketRing<8, 256> g_c0_to_c1_tx;
SpscPacketRing<8, 256> g_c1_to_c0_rx;

StatsMailbox g_c1_to_c0_stats;
volatile uint8_t g_live_link_state = 0; // LinkState::Idle
volatile uint32_t g_showtime_since_ms = 0;   // Showtime entry time in ms (0 when not in Showtime)
volatile uint8_t g_failure_code = 0;         // Last link failure code for the status LED (0 = none)
volatile uint32_t g_failure_seq = 0;         // Incremented by Core 1 on every new failure
volatile uint32_t g_data_activity_ms = 0;    // Last Showtime payload TX/RX in ms (0 = never)
volatile uint32_t g_fail_stages[7] = {};
volatile uint32_t g_adc_overs = 0;
volatile uint32_t g_tx_stalls = 0;
volatile uint32_t g_tx_dur_us = 0;
volatile uint32_t g_demod_us = 0;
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

// Core 1: Dedicated real-time TDD-DMT / OFDM / CSS modem.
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
        const auto live_state = modem.stats().link_state;
        g_live_link_state = static_cast<uint8_t>(live_state);
        g_showtime_since_ms = (live_state == spldsl::LinkState::Showtime)
                                  ? static_cast<uint32_t>(modem.showtime_since_us() / 1000)
                                  : 0;
        g_failure_code = modem.last_failure_code();
        g_failure_seq = modem.last_failure_seq();
        g_data_activity_ms = static_cast<uint32_t>(modem.last_data_activity_us() / 1000);
        for (size_t i = 1; i < 7; ++i) g_fail_stages[i] = modem.fail_stage_count(i);
        g_adc_overs = g_line_hal.adc_over_count();
        g_tx_stalls = g_line_hal.tx_stall_count();
        g_tx_dur_us = modem.last_tx_dur_us();
        g_demod_us = modem.last_demod_us();
        g_active_snr_margin = modem.active_snr_margin_db();
        g_active_max_mod = modem.active_max_mod_bits();
        g_active_tone_mask = modem.active_tone_mask();
        tight_loop_contents();
    }
}

// Status LED display engine (Core 0). Core 1 keeps retrying the link independently,
// so showing the live state or a failure code never delays a sync attempt.
spldsl::StatusLed g_status_led;

void update_status_led(uint64_t now_us) {
    spldsl::StatusLed::Inputs in;
    in.state = static_cast<spldsl::LinkState>(g_live_link_state);
    in.showtime_since_us = static_cast<uint64_t>(g_showtime_since_ms) * 1000;
    in.failure_code = g_failure_code;
    in.failure_seq = g_failure_seq;
    in.data_activity_us = static_cast<uint64_t>(g_data_activity_ms) * 1000;
    gpio_put(kStatusLedGpio, g_status_led.update(in, now_us) ? 1 : 0);
}

void usb_output_cb(const uint8_t* data, size_t len, void* /*user*/) {
    if (!tud_cdc_n_connected(0) || !data || len == 0) return;
    size_t sent = 0;
    uint64_t deadline = g_clock_hal.now_us() + 25000ULL; // 25 ms per write chunk
    while (sent < len && g_clock_hal.now_us() < deadline) {
        uint32_t avail = tud_cdc_n_write_available(0);
        if (avail > 0) {
            size_t chunk = (len - sent < avail) ? (len - sent) : avail;
            sent += tud_cdc_n_write(0, data + sent, static_cast<uint32_t>(chunk));
            tud_cdc_n_write_flush(0);
            deadline = g_clock_hal.now_us() + 25000ULL;
        } else {
            tud_task();
        }
    }
    tud_cdc_n_write_flush(0);
}

bool c0_to_c1_tx_cb(const uint8_t* data, size_t len, void* /*user*/) {
    return g_c0_to_c1_tx.push(data, len);
}

void hardware_reboot_cb(void* /*user*/) {
    tud_cdc_n_write_flush(0);
    sleep_ms(50);
    tud_disconnect();
    sleep_ms(100);
    watchdog_reboot(0, 0, 10);
    while (true) {
        tight_loop_contents();
    }
}

spldsl::PhyCounters snapshot_phy_counters() {
    spldsl::PhyCounters phy;
    for (size_t i = 1; i < 7; ++i) phy.fail_stages[i] = g_fail_stages[i];
    phy.adc_overs = g_adc_overs;
    phy.tx_stalls = g_tx_stalls;
    phy.tx_dur_us = g_tx_dur_us;
    phy.demod_us = g_demod_us;
    phy.live_cfg.snr_margin_db = g_active_snr_margin;
    phy.live_cfg.max_mod_bits = g_active_max_mod;
    phy.live_cfg.tone_mask = g_active_tone_mask;
    return phy;
}

} // namespace

// Core 0: Single-threaded TinyUSB (CDC-ACM CLI) and GPIO15 LED.
int main() {
    // Run clk_sys at 128.000 MHz on both boards (12 MHz XOSC * 128 / 12, VCO 1536 MHz).
    // Gives an exact integer PIO1 divider of 4 for the 32.000 MHz Sigma-Delta DAC (zero fractional
    // cycle-to-cycle edge jitter), while pll_usb keeps USB and ADC at 48.000 MHz exact.
    set_sys_clock_khz(128000, true);

#ifdef CYW43_WL_GPIO_SMPS_PIN
    // Force onboard SMPS regulator into low-ripple PWM mode (WL_GPIO1 = 1) to lower ADC noise floor.
    // Run before tusb_init() so CYW43 firmware upload does not delay USB enumeration.
    if (cyw43_arch_init() == 0) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, 1);
    }
#endif

    tusb_init();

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

    // Launch real-time modem on Core 1 with explicit 24 KB static stack.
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
#if SPLDSL_IS_MASTER
    console.set_audio_output(buzzer_tone_cb, nullptr);
#endif
    if (has_saved_cfg) {
        console.apply_persisted_config(saved_cfg);
    }

    static uint8_t pkt_buf[256];
    static spldsl::StatsSnapshot latest_stats;
    uint32_t last_stats_seq = 0;

    while (true) {
        tud_task();
        bool did_work = false;
        uint64_t now = g_clock_hal.now_us();

        // 1. Read incoming bytes from USB CDC 0 (CLI console).
        uint8_t ch = 0;
        for (int n = 0; n < 64 && tud_cdc_n_available(0); ++n) {
            if (tud_cdc_n_read(0, &ch, 1) != 1) break;
            did_work = true;
            console.on_rx_byte(ch, now);
        }

        // 2. Forward Core 1 decoded control/text/speedtest packets -> SerialConsole.
        size_t len = 0;
        while (g_c1_to_c0_rx.pop(pkt_buf, sizeof(pkt_buf), len)) {
            did_work = true;
            console.on_rx_packet(pkt_buf, len, now);
        }

        // 3. Forward Core 1 telemetry snapshot -> SerialConsole.
        if (g_c1_to_c0_stats.consume(latest_stats, last_stats_seq)) {
            did_work = true;
            console.on_stats_update(latest_stats, snapshot_phy_counters(), now);
        }

        // 4. Update GPIO15 status LED and periodic console tick.
        now = g_clock_hal.now_us();
        update_status_led(now);
        console.tick(now, tud_cdc_n_connected(0));

        if (!did_work) {
            sleep_us(200);
        }
    }
    return 0;
}

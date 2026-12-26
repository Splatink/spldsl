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
#include "pico/stdlib.h"
#include "tusb.h"
#include "flash_config.hpp"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"
#include "usb_net.hpp"

extern "C" void spldsl_usb_init_mac(void);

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
// L2 Ethernet SPSC rings (Core 0 <-> Core 1).
SpscPacketRing<4, spldsl::kMaxEthFrameBytes> g_c0_to_c1_eth_tx;
SpscPacketRing<4, spldsl::kMaxEthFrameBytes> g_c1_to_c0_eth_rx;
// USB RX staging ring (filled inside tud_network_recv_cb, drained in main loop).
SpscPacketRing<2, spldsl::kMaxEthFrameBytes> g_usb_rx_staging;

StatsMailbox g_c1_to_c0_stats;
volatile uint8_t g_live_link_state = 0; // LinkState::Idle
volatile uint32_t g_fail_stages[7] = {};
volatile uint32_t g_adc_overs = 0;
volatile uint32_t g_tx_stalls = 0;
volatile uint32_t g_tx_dur_us = 0;
volatile uint32_t g_demod_us = 0;
volatile uint32_t g_eth_tx_frames = 0;
volatile uint32_t g_eth_rx_frames = 0;
volatile uint32_t g_eth_tx_bytes = 0;
volatile uint32_t g_eth_rx_bytes = 0;
volatile uint32_t g_eth_drops_dsl = 0;
volatile uint32_t g_eth_drops_usb = 0;
volatile uint8_t g_active_snr_margin = 2;
volatile uint8_t g_active_max_mod = 6;
volatile uint32_t g_active_tone_mask = spldsl::kDefaultToneMask;
spldsl::ModemConfig g_boot_modem_cfg = {};

// Core 0 USB Ethernet / DHCP engine and pending USB TX buffer.
spldsl::UsbNetEngine g_usb_net;
volatile bool g_usb_net_ready = false;
uint8_t g_usb_reply_buf[512];
size_t g_usb_reply_len = 0;
bool g_usb_reply_pending = false;

uint8_t g_usb_tx_buf[spldsl::kMaxEthFrameBytes];
size_t g_usb_tx_len = 0;
bool g_usb_tx_pending = false;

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

void core1_eth_rx_cb(const uint8_t* frame, size_t len, void* /*user*/) {
    if (!g_c1_to_c0_eth_rx.push(frame, len)) {
        g_eth_drops_dsl = g_eth_drops_dsl + 1u;
    }
}

// Core 1: Dedicated real-time TDD-DMT / OFDM / CSS / Digital modem.
void core1_entry() {
    multicore_lockout_victim_init();
    g_line_hal.init();

    static spldsl::Modem modem(g_line_hal, g_core1_host_proxy, g_clock_hal, g_boot_modem_cfg);
    modem.set_eth_rx_handler(core1_eth_rx_cb, nullptr);

    static uint8_t tx_buf[256];
    static uint8_t eth_tx_buf[spldsl::kMaxEthFrameBytes];
    while (true) {
        size_t len = 0;
        while (g_c0_to_c1_tx.pop(tx_buf, sizeof(tx_buf), len)) {
            modem.on_ble_tx_write(tx_buf, len);
        }

        if (!modem.eth_tx_busy() && modem.stats().link_state == spldsl::LinkState::Showtime) {
            size_t eth_len = 0;
            if (g_c0_to_c1_eth_tx.pop(eth_tx_buf, sizeof(eth_tx_buf), eth_len)) {
                modem.enqueue_eth_tx(eth_tx_buf, eth_len);
            }
        }

        modem.tick();
        g_live_link_state = static_cast<uint8_t>(modem.stats().link_state);
        for (size_t i = 1; i < 7; ++i) g_fail_stages[i] = modem.fail_stage_count(i);
        g_adc_overs = g_line_hal.adc_over_count();
        g_tx_stalls = g_line_hal.tx_stall_count();
        g_tx_dur_us = modem.last_tx_dur_us();
        g_demod_us = modem.last_demod_us();
        g_eth_tx_frames = modem.eth_tx_frames_total();
        g_eth_rx_frames = modem.eth_rx_frames_total();
        g_eth_tx_bytes = modem.eth_tx_bytes_total();
        g_eth_rx_bytes = modem.eth_rx_bytes_total();
        g_eth_drops_dsl = modem.eth_drops_total();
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
        case spldsl::LinkState::Idle:     on = false; break;
        case spldsl::LinkState::Dialing:  on = ((now_ms / 500) & 1u) != 0; break;
        case spldsl::LinkState::Training: on = ((now_ms / 100) & 1u) != 0; break;
        case spldsl::LinkState::Showtime: on = true; break;
    }
    gpio_put(kStatusLedGpio, on ? 1 : 0);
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

void net_config_cb(const spldsl::NetConfig& cfg, void* /*user*/) {
    g_usb_net.set_config(cfg);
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
    phy.eth_tx_frames = g_eth_tx_frames;
    phy.eth_rx_frames = g_eth_rx_frames;
    phy.eth_tx_bytes = g_eth_tx_bytes;
    phy.eth_rx_bytes = g_eth_rx_bytes;
    phy.eth_drops = g_eth_drops_dsl + g_eth_drops_usb;
    std::memcpy(phy.usb_mac, tud_network_mac_address, 6);
    phy.usb_net_connected = tud_ready();
    phy.dhcp_lease_active = g_usb_net.lease_active();
    std::memcpy(phy.dhcp_leased_mac, g_usb_net.leased_mac(), 6);
    phy.live_cfg.snr_margin_db = g_active_snr_margin;
    phy.live_cfg.max_mod_bits = g_active_max_mod;
    phy.live_cfg.tone_mask = g_active_tone_mask;
    return phy;
}

} // namespace

// TinyUSB CDC-NCM callbacks (single-threaded on Core 0 inside tud_task()).
extern "C" {

void tud_network_init_cb(void) {
    g_usb_net_ready = true;
}

bool tud_network_recv_cb(const uint8_t* src, uint16_t size) {
    if (src && size >= 14 && size <= spldsl::kMaxEthFrameBytes) {
        if (!g_usb_rx_staging.push(src, size)) {
            g_eth_drops_usb = g_eth_drops_usb + 1u;
        }
    }
    tud_network_recv_renew();
    return true;
}

uint16_t tud_network_xmit_cb(uint8_t* dst, void* ref, uint16_t arg) {
    if (!dst || !ref || arg == 0) return 0;
    std::memcpy(dst, ref, arg);
    return arg;
}

} // extern "C"

// Core 0: Single-threaded TinyUSB (CDC-ACM CLI + CDC-NCM Ethernet), DHCP server, and GPIO15 LED.
int main() {
    spldsl_usb_init_mac();
    g_usb_net.set_device_mac(tud_network_mac_address);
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
    g_usb_net.set_config(spldsl::NetConfig::default_for_role(g_boot_modem_cfg.role));

    spldsl::PersistedConfig saved_cfg{};
    bool has_saved_cfg = spldsl::pico::flash_config_load(saved_cfg);
    if (has_saved_cfg) {
        g_boot_modem_cfg = saved_cfg.to_modem_config();
        g_usb_net.set_config(saved_cfg.to_net_config());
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
    console.set_net_config_handler(net_config_cb, nullptr);
#if SPLDSL_IS_MASTER
    console.set_audio_output(buzzer_tone_cb, nullptr);
#endif
    if (has_saved_cfg) {
        console.apply_persisted_config(saved_cfg);
    }

    static uint8_t pkt_buf[256];
    static uint8_t usb_rx_buf[spldsl::kMaxEthFrameBytes];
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

        // 2. Drain USB Ethernet RX staging ring -> local DHCP server or DSL bridge TX.
        size_t eth_len = 0;
        if (!g_usb_reply_pending && g_usb_rx_staging.pop(usb_rx_buf, sizeof(usb_rx_buf), eth_len)) {
            did_work = true;
            size_t reply_len = 0;
            auto action = g_usb_net.handle_usb_rx(usb_rx_buf, eth_len,
                                                  g_usb_reply_buf, sizeof(g_usb_reply_buf), reply_len);
            if (action == spldsl::UsbNetEngine::RxAction::ReplyToUsb && reply_len > 0) {
                g_usb_reply_len = reply_len;
                g_usb_reply_pending = true;
            } else if (action == spldsl::UsbNetEngine::RxAction::ForwardToDsl) {
                if (g_live_link_state == static_cast<uint8_t>(spldsl::LinkState::Showtime)) {
                    if (!g_c0_to_c1_eth_tx.push(usb_rx_buf, eth_len)) {
                        g_eth_drops_usb = g_eth_drops_usb + 1u;
                    }
                } else {
                    g_eth_drops_usb = g_eth_drops_usb + 1u;
                }
            }
        }

        // 3. Transmit pending local DHCP reply to USB host.
        if (g_usb_reply_pending && tud_network_can_xmit(static_cast<uint16_t>(g_usb_reply_len))) {
            did_work = true;
            tud_network_xmit(g_usb_reply_buf, static_cast<uint16_t>(g_usb_reply_len));
            g_usb_reply_pending = false;
        }

        // 4. Forward decoded Ethernet frames from DSL -> USB host (filtering remote DHCP replies).
        if (!g_usb_tx_pending) {
            size_t rx_eth_len = 0;
            if (g_c1_to_c0_eth_rx.pop(g_usb_tx_buf, sizeof(g_usb_tx_buf), rx_eth_len)) {
                did_work = true;
                if (g_usb_net.should_forward_dsl_rx(g_usb_tx_buf, rx_eth_len)) {
                    g_usb_tx_len = rx_eth_len;
                    g_usb_tx_pending = true;
                }
            }
        }
        if (g_usb_tx_pending && !g_usb_reply_pending &&
            tud_network_can_xmit(static_cast<uint16_t>(g_usb_tx_len))) {
            did_work = true;
            tud_network_xmit(g_usb_tx_buf, static_cast<uint16_t>(g_usb_tx_len));
            g_usb_tx_pending = false;
        }

        // 5. Forward Core 1 decoded control/text/speedtest packets -> SerialConsole.
        size_t len = 0;
        while (g_c1_to_c0_rx.pop(pkt_buf, sizeof(pkt_buf), len)) {
            did_work = true;
            console.on_rx_packet(pkt_buf, len, now);
        }

        // 6. Forward Core 1 telemetry snapshot -> SerialConsole.
        if (g_c1_to_c0_stats.consume(latest_stats, last_stats_seq)) {
            did_work = true;
            console.on_stats_update(latest_stats, snapshot_phy_counters(), now);
        }

        // 7. Update GPIO15 status LED and periodic console tick.
        now = g_clock_hal.now_us();
        update_status_led(static_cast<spldsl::LinkState>(g_live_link_state), now);
        console.tick(now, tud_cdc_n_connected(0));

        if (!did_work) {
            sleep_us(200);
        }
    }
    return 0;
}

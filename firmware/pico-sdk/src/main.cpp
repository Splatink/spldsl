#include <cstdio>
#include <cstring>
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/multicore.h"
#include "pico/stdio.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"

namespace {

constexpr uint kStatusLedGpio = 15;

// SLIP framing, ANSI TUI, and Cisco-like CLI are handled on Core 0 by SerialConsole.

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
    void publish(const uint8_t* data, size_t len, const spldsl::StatsSnapshot& snap) {
        if (!data || len == 0 || len > 256) return;
        uint32_t next_idx = active_idx_ ^ 1u;
        std::memcpy(buf_[next_idx], data, len);
        len_[next_idx] = static_cast<uint16_t>(len);
        snap_[next_idx] = snap;
        __dmb();
        active_idx_ = next_idx;
        ++seq_;
    }

    bool consume(uint8_t* out_data, size_t max_len, size_t& out_len,
                 spldsl::StatsSnapshot& out_snap, uint32_t& last_seq) const {
        uint32_t s = seq_;
        if (s == last_seq) return false;
        __dmb();
        uint32_t idx = active_idx_;
        uint16_t n = len_[idx];
        if (n > max_len) n = static_cast<uint16_t>(max_len);
        std::memcpy(out_data, buf_[idx], n);
        out_len = n;
        out_snap = snap_[idx];
        __dmb();
        last_seq = s;
        return true;
    }

private:
    uint8_t buf_[2][256] = {};
    uint16_t len_[2] = {};
    spldsl::StatsSnapshot snap_[2] = {};
    volatile uint32_t active_idx_ = 0;
    volatile uint32_t seq_ = 0;
};

// Explicit 24 KB static stack for Core 1.
static uint32_t g_core1_stack[6144]; // 24,576 bytes

spldsl::pico::PicoClockHal g_clock_hal;
spldsl::pico::PicoLineHal g_line_hal(27, 26); // TX=GPIO27 (PIO1 SD DAC), RX=GPIO26 (ADC0)

SpscPacketRing<16, 256> g_c0_to_c1_tx;
SpscPacketRing<16, 256> g_c1_to_c0_rx;
StatsMailbox g_c1_to_c0_stats;
volatile uint8_t g_live_link_state = 0; // LinkState::Idle
volatile uint8_t g_live_role =
#if SPLDSL_IS_MASTER
    static_cast<uint8_t>(spldsl::NodeRole::Master);
#else
    static_cast<uint8_t>(spldsl::NodeRole::Slave);
#endif
volatile uint32_t g_fail_stages[7] = {};
volatile uint32_t g_tx_stalls = 0;
volatile uint32_t g_tx_dur_us = 0;
volatile uint32_t g_demod_us = 0;

class Core1HostProxy : public spldsl::IBleHal {
public:
    bool send_rx_notification(const uint8_t* data, size_t len) override {
        return g_c1_to_c0_rx.push(data, len);
    }

    bool send_stats_notification(const uint8_t* data, size_t len) override {
        spldsl::StatsSnapshot snap;
        spldsl::deserialize_stats(data, len, snap);
        g_c1_to_c0_stats.publish(data, len, snap);
        return true;
    }
};

Core1HostProxy g_core1_host_proxy;

// Core 1: Dedicated real-time TDD-DMT / OFDM modem (PIO1 Sigma-Delta TX, ADC DMA RX, Q15 FFT, Equalizer, FEC).
void core1_entry() {
    g_line_hal.init();

    spldsl::ModemConfig cfg;
#if SPLDSL_IS_MASTER
    cfg.role = spldsl::NodeRole::Master;
#else
    cfg.role = spldsl::NodeRole::Slave;
#endif
    cfg.stats_interval_us = 250000;

    static spldsl::Modem modem(g_line_hal, g_core1_host_proxy, g_clock_hal, cfg);

    static uint8_t tx_buf[256];
    while (true) {
        size_t len = 0;
        while (g_c0_to_c1_tx.pop(tx_buf, sizeof(tx_buf), len)) {
            modem.on_ble_tx_write(tx_buf, len);
        }

        modem.tick();
        g_live_link_state = static_cast<uint8_t>(modem.stats().link_state);
        g_live_role = static_cast<uint8_t>(modem.config().role);
        for (size_t i = 1; i < 7; ++i) g_fail_stages[i] = modem.fail_stage_count(i);
        g_tx_stalls = g_line_hal.tx_stall_count();
        g_tx_dur_us = modem.last_tx_dur_us();
        g_demod_us = modem.last_demod_us();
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

spldsl::PhyCounters snapshot_phy_counters() {
    spldsl::PhyCounters phy;
    for (size_t i = 1; i < 7; ++i) phy.fail_stages[i] = g_fail_stages[i];
    phy.tx_stalls = g_tx_stalls;
    phy.tx_dur_us = g_tx_dur_us;
    phy.demod_us = g_demod_us;
    phy.live_role = static_cast<spldsl::NodeRole>(g_live_role);
    return phy;
}

} // namespace

// Core 0: USB CDC host bridge (SLIP Web Serial + ANSI TUI + Cisco-like CLI) and GPIO15 status LED.
int main() {
    stdio_init_all();
    stdio_set_translate_crlf(&stdio_usb, false);

    gpio_init(kStatusLedGpio);
    gpio_set_dir(kStatusLedGpio, GPIO_OUT);
    gpio_put(kStatusLedGpio, 0);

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

    static uint8_t pkt_buf[256];
    static uint8_t stats_raw[256];
    static spldsl::StatsSnapshot latest_stats;
    uint32_t last_stats_seq = 0;

    while (true) {
        bool did_work = false;
        uint64_t now = g_clock_hal.now_us();

        // 1. Read incoming bytes from USB CDC (SLIP frames, TUI keys, or CLI input).
        for (int n = 0; n < 64; ++n) {
            int ch = getchar_timeout_us(0);
            if (ch == PICO_ERROR_TIMEOUT) break;
            did_work = true;
            console.on_rx_byte(static_cast<uint8_t>(ch), now);
        }

        // 2. Forward Core 1 decoded RX packets -> SerialConsole (SLIP / TUI / CLI).
        size_t len = 0;
        while (g_c1_to_c0_rx.pop(pkt_buf, sizeof(pkt_buf), len)) {
            did_work = true;
            console.on_rx_packet(pkt_buf, len, now);
        }

        // 3. Forward Core 1 telemetry snapshot -> SerialConsole.
        size_t stats_len = 0;
        if (g_c1_to_c0_stats.consume(stats_raw, sizeof(stats_raw), stats_len, latest_stats, last_stats_seq)) {
            did_work = true;
            console.on_stats_update(latest_stats, stats_raw, stats_len, snapshot_phy_counters(), now);
        }

        // 4. Update GPIO15 status LED and periodic console tick (1 Hz SLIP log or TUI refresh).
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

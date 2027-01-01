#include <algorithm>
#include <cstdio>
#include <cstring>
#include <new>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pll.h"
#include "hardware/pwm.h"
#include "hardware/structs/timer.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#ifdef CYW43_WL_GPIO_SMPS_PIN
#include "pico/cyw43_arch.h"
#endif
#include "tusb.h"
#include "flash_config.hpp"
#include "pico_fdd_hal.hpp"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/cpe_net.hpp"
#include "spldsl/dslam_net.hpp"
#include "spldsl/g992_2_modem.hpp"
#include "spldsl/modem.hpp"
#include "spldsl/status_led.hpp"
#if SPLDSL_IS_MASTER
#include "wifi_uplink.hpp"
#else
#include "usb_net.hpp"
#include "wifi_ap.hpp"
#endif

namespace {

constexpr uint kStatusLedGpio = 15;
constexpr uint kBuzzerGpio = 14;
constexpr uint32_t kTddSysClockKhz = 128000;
constexpr uint64_t kAutoProbeDwellUs = 4500000ULL; // 4.5 s per engine when Slave is in Auto mode

// Glitch-free pll_sys switcher supporting REFDIV=2 for exact 124.200 MHz (G.lite)
// and REFDIV=1 for exact 128.000 MHz (SPLDSL/CSS TDD). Safely parks clk_adc and
// clk_hstx on 48 MHz pll_usb before touching pll_sys.
void apply_sys_clock_khz(uint32_t target_khz) {
    clock_configure_int_divider(clk_adc, 0,
                                CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                USB_CLK_HZ, 1u);
    clock_configure_int_divider(clk_hstx, 0,
                                CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                USB_CLK_HZ, 1u);

    if (target_khz == spldsl::pico::kG992SysClockKhz) {
        // 12 MHz / 2 = 6 MHz ref, FBDIV = 207 -> 1242 MHz VCO, POSTDIV = 5 * 2 -> 124.200 MHz exact (0 ppm).
        clock_configure_undivided(clk_sys,
                                  CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                                  CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                  USB_CLK_HZ);
        pll_init(pll_sys, 2u, 1242u * MHZ, 5u, 2u);
        clock_configure_undivided(clk_ref,
                                  CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC,
                                  0, XOSC_HZ);
        clock_configure_undivided(clk_sys,
                                  CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                                  CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                                  124200000u);
        clock_configure_undivided(clk_peri, 0,
                                  CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                  USB_CLK_HZ);
    } else {
        set_sys_clock_khz(target_khz, true);
    }
}

#if SPLDSL_IS_MASTER
// 1 MHz PWM tick gives exact 50% square waves from ~16 Hz to 20 kHz with a 16-bit wrap.
uint g_buzzer_slice = 0;
uint g_buzzer_chan = 0;

void update_buzzer_clkdiv() {
    float clkdiv = static_cast<float>(clock_get_hz(clk_sys)) / 1000000.0f;
    pwm_set_clkdiv(g_buzzer_slice, clkdiv);
}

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

struct TelemetryBundle {
    spldsl::StatsSnapshot snap = {};
    spldsl::PhyCounters phy = {};
};

// Lock-free double-buffered latest-telemetry mailbox (producer = Core 1, consumer = Core 0).
class TelemetryMailbox {
public:
    void publish(const TelemetryBundle& bundle) {
        uint32_t next_idx = active_idx_ ^ 1u;
        buf_[next_idx] = bundle;
        __dmb();
        active_idx_ = next_idx;
        ++seq_;
    }

    bool consume(TelemetryBundle& out, uint32_t& last_seq) const {
        uint32_t s = seq_;
        if (s == last_seq) return false;
        __dmb();
        uint32_t idx = active_idx_;
        out = buf_[idx];
        __dmb();
        last_seq = s;
        return true;
    }

private:
    TelemetryBundle buf_[2] = {};
    volatile uint32_t active_idx_ = 0;
    volatile uint32_t seq_ = 0;
};

// Explicit 24 KB static stack for Core 1.
static uint32_t g_core1_stack[6144]; // 24,576 bytes

#if SPLDSL_IS_MASTER
// Precomputed 511-symbol C-MEDLEY waveform cache (127.75 KB Q7 in SRAM) so full-band
// C-MEDLEY runs in ~110 us/symbol with zero TX DMA stalls or RX ring slips.
static int8_t g_ds_medley_cache[511 * spldsl::g992::kDsFftN];
#endif

spldsl::pico::PicoClockHal g_clock_hal;

// Control/CLI SPSC rings (Core 0 <-> Core 1).
SpscPacketRing<8, 256> g_c0_to_c1_tx;
SpscPacketRing<8, 256> g_c1_to_c0_rx;
TelemetryMailbox g_c1_to_c0_telemetry;

// Live StatusLed values published by Core 1 for Core 0's GPIO15 LED driver.
volatile uint8_t g_live_link_state = 0;
volatile uint32_t g_showtime_since_ms = 0;
volatile uint8_t g_failure_code = 0;
volatile uint32_t g_failure_seq = 0;
volatile uint32_t g_data_activity_ms = 0;

// Lock-free clk_sys switch handshake (Core 1 requests new kHz -> Core 0 applies and clears to 0).
volatile uint32_t g_clk_req_khz = 0;
volatile uint32_t g_current_clk_khz = spldsl::pico::kG992SysClockKhz;

spldsl::ModemConfig g_boot_modem_cfg = {};

// Lock-free SPSC 53-byte ATM cell rings between Core 1 (G.992.2 / TDD / CSS PHY) and Core 0 (DSLAM / CPE stack).
template <size_t Depth>
class SpscAtmCellRing {
public:
    bool SPLDSL_RAM_FUNC(push)(const uint8_t cell[spldsl::g992::kAtmCellBytes]) {
        const size_t head = head_;
        const size_t next = (head + 1u) & (Depth - 1u);
        if (next == tail_) return false;
        std::memcpy(cells_[head], cell, spldsl::g992::kAtmCellBytes);
        __dmb();
        head_ = next;
        return true;
    }

    bool SPLDSL_RAM_FUNC(pop)(uint8_t out[spldsl::g992::kAtmCellBytes]) {
        const size_t tail = tail_;
        if (tail == head_) return false;
        __dmb();
        std::memcpy(out, cells_[tail], spldsl::g992::kAtmCellBytes);
        __dmb();
        tail_ = (tail + 1u) & (Depth - 1u);
        return true;
    }

    size_t free_slots() const {
        const size_t used = (head_ - tail_) & (Depth - 1u);
        return (Depth - 1u) - used;
    }

private:
    static_assert((Depth & (Depth - 1u)) == 0, "Depth must be power of 2");
    uint8_t cells_[Depth][spldsl::g992::kAtmCellBytes] = {};
    volatile size_t head_ = 0;
    volatile size_t tail_ = 0;
};

// RX ring: 32 cells (~210 ms of 64 kbps upstream; Core 0 drains at ~20 kHz).
// TX ring: 256 cells (~8 full 1480B TCP packets) with atomic all-or-nothing AAL5 enqueue
// and control-frame headroom reservation.
SpscAtmCellRing<32> g_c1_to_c0_atm_rx;
SpscAtmCellRing<256> g_c0_to_c1_atm_tx;
volatile uint32_t g_atm_rx_fwd = 0;
volatile uint32_t g_atm_rx_ring_drops = 0;
volatile uint32_t g_atm_tx_sent = 0;
volatile uint32_t g_atm_tx_ring_drops = 0;

void SPLDSL_RAM_FUNC(core1_atm_rx_cb)(const uint8_t cell[spldsl::g992::kAtmCellBytes], void* /*user*/) {
    if (g_c1_to_c0_atm_rx.push(cell)) {
        g_atm_rx_fwd = g_atm_rx_fwd + 1u;
    } else {
        g_atm_rx_ring_drops = g_atm_rx_ring_drops + 1u;
    }
}

bool SPLDSL_RAM_FUNC(core1_atm_tx_cb)(uint8_t out_cell[spldsl::g992::kAtmCellBytes], void* /*user*/) {
    if (g_c0_to_c1_atm_tx.pop(out_cell)) {
        g_atm_tx_sent = g_atm_tx_sent + 1u;
        return true;
    }
    return false;
}

spldsl::SerialConsole* g_console_ptr = nullptr;
uint32_t g_base_rx_fwd = 0;
uint32_t g_base_rx_drops = 0;
uint32_t g_base_tx_sent = 0;
uint32_t g_base_tx_drops = 0;

bool c0_atm_tx_cb(const uint8_t cell[spldsl::g992::kAtmCellBytes], void* /*user*/) {
    if (g_c0_to_c1_atm_tx.push(cell)) return true;
    g_atm_tx_ring_drops = g_atm_tx_ring_drops + 1u;
    return false;
}

size_t c0_atm_tx_space_cb(void* /*user*/) {
    return g_c0_to_c1_atm_tx.free_slots();
}

void c0_net_log_cb(const char* msg, void* /*user*/) {
    if (g_console_ptr) {
        g_console_ptr->on_net_log(msg, g_clock_hal.now_us());
    }
}

void c0_icmp_reply_cb(uint32_t src_ip, uint16_t id, uint16_t seq, uint8_t ttl, uint64_t now_us, void* /*user*/) {
    if (g_console_ptr) {
        g_console_ptr->on_icmp_reply(src_ip, id, seq, ttl, now_us);
    }
}

void c0_icmp6_reply_cb(const spldsl::ipv6::Ipv6Addr& src_ip, uint16_t id, uint16_t seq,
                       uint8_t hop_limit, uint64_t now_us, void* /*user*/) {
    if (g_console_ptr) {
        g_console_ptr->on_icmp6_reply(src_ip, id, seq, hop_limit, now_us);
    }
}

#if SPLDSL_IS_MASTER
// Keep DslamNet in zero-initialized .bss instead of .data so it neither
// bloats flash LMA nor pushes .data across the 16 KiB alignment boundary of .bss.
alignas(spldsl::dslam::DslamNet) static uint8_t g_dslam_net_storage[sizeof(spldsl::dslam::DslamNet)];
spldsl::dslam::DslamNet* g_dslam_net_ptr = nullptr;
#define g_dslam_net (*g_dslam_net_ptr)
spldsl::pico::WifiUplink g_wifi_uplink;

bool c0_dslam_wan_tx_cb(const uint8_t* pkt, size_t len, uint32_t next_hop_ip, void* /*user*/) {
    return g_wifi_uplink.tx_ipv4(pkt, len, next_hop_ip);
}

bool c0_dslam_wan_tx_ipv6_cb(const uint8_t* pkt, size_t len, const spldsl::ipv6::Ipv6Addr& next_hop, void* /*user*/) {
    return g_wifi_uplink.tx_ipv6(pkt, len, next_hop);
}

bool c0_dslam_wan_mcast_cb(const uint8_t mac[6], bool add, void* /*user*/) {
    return g_wifi_uplink.update_mcast_filter(mac, add);
}

spldsl::NetOps make_master_net_ops() {
    spldsl::NetOps ops{};
    ops.apply_wifi_config = [](const spldsl::WifiConfig& cfg, void*) -> bool {
        g_wifi_uplink.apply_config(cfg, g_clock_hal.now_us());
        return true;
    };
    ops.apply_dslam_config = [](const spldsl::dslam::DslamConfig& cfg, void*) -> bool {
        spldsl::dslam::DslamConfig merged = cfg;
        // Preserve unique hardware-derived AC MAC and hostname.
        const auto cur = g_dslam_net.config();
        std::memcpy(merged.ac_mac, cur.ac_mac, 6);
        std::memcpy(merged.ac_name, cur.ac_name, sizeof(merged.ac_name));
        g_dslam_net.set_config(merged);
        return true;
    };
    ops.get_wifi_status = [](spldsl::WifiStatus& out, void*) -> bool {
        out = g_wifi_uplink.status();
        return true;
    };
    ops.get_dslam_stats = [](spldsl::dslam::DslamStats& out, spldsl::CoreAtmBridgeCounters& br,
                             uint64_t now_us, void*) -> bool {
        out = g_dslam_net.stats(now_us);
        br.rx_fwd = g_atm_rx_fwd - g_base_rx_fwd;
        br.rx_ring_drops = g_atm_rx_ring_drops - g_base_rx_drops;
        br.tx_sent = g_atm_tx_sent - g_base_tx_sent;
        br.tx_ring_drops = g_atm_tx_ring_drops - g_base_tx_drops;
        return true;
    };
    ops.get_napt_entries = [](spldsl::dslam::NaptEntry* out, size_t max_entries,
                              uint64_t now_us, void*) -> size_t {
        (void)now_us;
        const auto* tbl = g_dslam_net.napt_table();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::dslam::DslamNet::napt_capacity() && n < max_entries; ++i) {
            if (tbl[i].used) out[n++] = tbl[i];
        }
        return n;
    };
    ops.get_ndp_proxy_entries = [](spldsl::dslam::NdpProxyEntry* out, size_t max_entries,
                                   uint64_t now_us, void*) -> size_t {
        (void)now_us;
        const auto* tbl = g_dslam_net.ndp_proxy_table();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::dslam::DslamNet::ndp_proxy_capacity() && n < max_entries; ++i) {
            if (tbl[i].used) out[n++] = tbl[i];
        }
        return n;
    };
    ops.get_nat66_entries = [](spldsl::dslam::Nat66Entry* out, size_t max_entries,
                               uint64_t now_us, void*) -> size_t {
        (void)now_us;
        const auto* tbl = g_dslam_net.nat66_table();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::dslam::DslamNet::nat66_capacity() && n < max_entries; ++i) {
            if (tbl[i].used) out[n++] = tbl[i];
        }
        return n;
    };
    ops.clear_pppoe_session = [](uint64_t now_us, void*) {
        g_dslam_net.clear_pppoe_session(now_us);
    };
    ops.clear_net_counters = [](void*) {
        g_dslam_net.clear_counters();
        g_wifi_uplink.clear_counters();
        g_base_rx_fwd = g_atm_rx_fwd;
        g_base_rx_drops = g_atm_rx_ring_drops;
        g_base_tx_sent = g_atm_tx_sent;
        g_base_tx_drops = g_atm_tx_ring_drops;
    };
    ops.send_icmp_echo = [](uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void*) -> bool {
        return g_wifi_uplink.send_icmp_echo(dst_ip, id, seq, now_us);
    };
    ops.send_icmp6_echo = [](const spldsl::ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq,
                             uint64_t now_us, void*) -> bool {
        return g_wifi_uplink.send_icmp6_echo(dst_ip, id, seq, now_us);
    };
    return ops;
}
#else
// Keep CpeNet in zero-initialized .bss (same reason as Master's DslamNet).
alignas(spldsl::cpe::CpeNet) static uint8_t g_cpe_net_storage[sizeof(spldsl::cpe::CpeNet)];
spldsl::cpe::CpeNet* g_cpe_net_ptr = nullptr;
#define g_cpe_net (*g_cpe_net_ptr)
spldsl::pico::WifiAp g_wifi_ap;
spldsl::pico::UsbNet g_usb_net;

bool c0_cpe_lan_tx_cb(spldsl::cpe::LanPort port, const uint8_t* eth_frame, size_t len, void* /*user*/) {
    if (port == spldsl::cpe::LanPort::Wifi) {
        return g_wifi_ap.tx_eth(eth_frame, len);
    }
    return g_usb_net.tx_eth(eth_frame, len);
}

spldsl::NetOps make_slave_net_ops() {
    spldsl::NetOps ops{};
    ops.apply_wifi_config = [](const spldsl::WifiConfig& cfg, void*) -> bool {
        g_wifi_ap.apply_config(cfg, g_clock_hal.now_us());
        return true;
    };
    ops.apply_cpe_config = [](const spldsl::cpe::CpeConfig& cfg, void*) -> bool {
        spldsl::cpe::CpeConfig merged = cfg;
        // Preserve hardware-derived LAN/AP MAC.
        std::memcpy(merged.lan_mac, g_cpe_net.config().lan_mac, 6);
        g_cpe_net.set_config(merged);
        g_wifi_ap.set_lan_ip(merged.lan_ip);
        return true;
    };
    ops.get_wifi_status = [](spldsl::WifiStatus& out, void*) -> bool {
        out = g_wifi_ap.status();
        return true;
    };
    ops.get_usb_net_status = [](spldsl::UsbNetStatus& out, void*) -> bool {
        out = g_usb_net.status();
        return true;
    };
    ops.get_cpe_stats = [](spldsl::cpe::CpeStats& out, spldsl::CoreAtmBridgeCounters& br,
                           uint64_t now_us, void*) -> bool {
        out = g_cpe_net.stats(now_us);
        br.rx_fwd = g_atm_rx_fwd - g_base_rx_fwd;
        br.rx_ring_drops = g_atm_rx_ring_drops - g_base_rx_drops;
        br.tx_sent = g_atm_tx_sent - g_base_tx_sent;
        br.tx_ring_drops = g_atm_tx_ring_drops - g_base_tx_drops;
        return true;
    };
    ops.get_cpe_napt_entries = [](spldsl::cpe::CpeNaptEntry* out, size_t max_entries,
                                  uint64_t now_us, void*) -> size_t {
        (void)now_us;
        const auto* tbl = g_cpe_net.napt_table();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::cpe::CpeNet::napt_capacity() && n < max_entries; ++i) {
            if (tbl[i].used) out[n++] = tbl[i];
        }
        return n;
    };
    ops.get_cpe_ndp_entries = [](spldsl::cpe::NdpEntry* out, size_t max_entries,
                                 uint64_t now_us, void*) -> size_t {
        (void)now_us;
        const auto* tbl = g_cpe_net.ndp_table();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::cpe::CpeNet::ndp_capacity() && n < max_entries; ++i) {
            if (tbl[i].used) out[n++] = tbl[i];
        }
        return n;
    };
    ops.get_dhcp_leases = [](spldsl::cpe::DhcpLease* out, size_t max_entries,
                             uint64_t now_us, void*) -> size_t {
        const auto* tbl = g_cpe_net.dhcp_leases();
        size_t n = 0;
        for (size_t i = 0; i < spldsl::cpe::CpeNet::dhcp_capacity() && n < max_entries; ++i) {
            if (tbl[i].used && tbl[i].expires_us > now_us) out[n++] = tbl[i];
        }
        return n;
    };
    ops.clear_pppoe_session = [](uint64_t now_us, void*) {
        g_cpe_net.clear_pppoe_session(now_us);
    };
    ops.clear_net_counters = [](void*) {
        g_cpe_net.clear_counters();
        g_wifi_ap.clear_counters();
        g_usb_net.clear_counters();
        g_base_rx_fwd = g_atm_rx_fwd;
        g_base_rx_drops = g_atm_rx_ring_drops;
        g_base_tx_sent = g_atm_tx_sent;
        g_base_tx_drops = g_atm_tx_ring_drops;
    };
    ops.send_icmp_echo = [](uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void*) -> bool {
        return g_cpe_net.send_local_icmp_echo(dst_ip, id, seq, now_us);
    };
    ops.send_icmp6_echo = [](const spldsl::ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq,
                             uint64_t now_us, void*) -> bool {
        return g_cpe_net.send_local_icmp6_echo(dst_ip, id, seq, now_us);
    };
    return ops;
}
#endif

void core1_host_rx_cb(const uint8_t* data, size_t len, void* /*user*/) {
    g_c1_to_c0_rx.push(data, len);
}

// Host proxy for SPLDSL TDD/CSS Modem -> Core 0 SPSC rings and TelemetryMailbox.
class Core1HostProxy : public spldsl::IBleHal {
public:
    bool send_rx_notification(const uint8_t* data, size_t len) override {
        return g_c1_to_c0_rx.push(data, len);
    }
    bool send_stats_notification(const uint8_t* /*data*/, size_t /*len*/) override {
        has_new_snap = true;
        return true;
    }
    bool has_new_snap = false;
};

// Mutually-exclusive Core 1 runtime containers (G.lite FDD vs SPLDSL/CSS TDD).
// Sharing one 16 KB-aligned buffer keeps RP2350 SRAM usage bounded to max(Glite, Tdd).
struct GliteRuntime {
    spldsl::pico::PicoFddHal hal;
    spldsl::g992::G992Modem modem;
    int16_t tx_q15[spldsl::g992::kDsSymLen + 8] = {};
    int16_t rx_q15[spldsl::g992::kDsSymLen + 8] = {};
    size_t next_tx_len = 0;
    bool hal_active = false;
    bool hal_in_g994 = true;
    uint32_t tx_dur_us = 0;
    uint32_t demod_us = 0;
    uint32_t demod_max_us = 0;
    uint64_t last_stats_us = 0;

    explicit GliteRuntime(const spldsl::ModemConfig& cfg)
        : hal(SPLDSL_IS_MASTER != 0, 12, 13, 26, 27) {
        hal.init();
        spldsl::g992::G992Config gcfg{};
        gcfg.is_atu_c = (SPLDSL_IS_MASTER != 0);
#if SPLDSL_IS_MASTER
        gcfg.medley_cache = nullptr;
        gcfg.medley_cache_i8 = g_ds_medley_cache;
        gcfg.medley_capacity = sizeof(g_ds_medley_cache);
#else
        gcfg.medley_cache = nullptr;
        gcfg.medley_capacity = 0;
#endif
        gcfg.rx_414k = true;
        gcfg.tx_552k = (SPLDSL_IS_MASTER == 0);
        gcfg.admin_up = cfg.admin_up;
        gcfg.target_snr_margin_db = std::min<uint8_t>(cfg.snr_margin_db, 12);
        gcfg.max_bits_per_tone = (cfg.max_mod_bits >= spldsl::g992::kMinToneBits &&
                                  cfg.max_mod_bits <= spldsl::g992::kMaxToneBits)
                                     ? cfg.max_mod_bits : 6;
        gcfg.rs_parity_bytes = 4;
        gcfg.echo_cancel_enabled = true;
        modem.init(gcfg, core1_host_rx_cb, nullptr);
        modem.set_raw_atm_callbacks(core1_atm_rx_cb, core1_atm_tx_cb, nullptr);
        next_tx_len = gcfg.is_atu_c ? spldsl::g994::kDsBlock : spldsl::g994::kUsBlock;
    }

    ~GliteRuntime() {
        hal.deinit();
    }
};

struct TddRuntime {
    spldsl::pico::PicoLineHal hal;
    Core1HostProxy host;
    spldsl::Modem modem;
    uint64_t last_stats_us = 0;

    explicit TddRuntime(const spldsl::ModemConfig& cfg)
        : hal(12, 13, 26, 27),
          modem(hal, host, g_clock_hal, cfg) {
        hal.init();
        modem.set_raw_atm_callbacks(core1_atm_rx_cb, core1_atm_tx_cb, nullptr);
    }

    ~TddRuntime() {
        hal.deinit();
    }
};

constexpr size_t kEngineBytes = (sizeof(GliteRuntime) > sizeof(TddRuntime))
                                    ? sizeof(GliteRuntime)
                                    : sizeof(TddRuntime);
alignas(16384) static uint8_t g_engine_storage[kEngineBytes];

enum class EngineKind : uint8_t {
    None = 0,
    Glite = 1,
    Tdd = 2,
};

void request_clk_sys_khz(uint32_t target_khz) {
    if (g_current_clk_khz == target_khz) return;
    __dmb();
    g_clk_req_khz = target_khz;
    __dmb();
    while (g_clk_req_khz != 0) {
        tight_loop_contents();
    }
    __dmb();
}

void decode_extended_config(spldsl::ModemConfig& cfg, const uint8_t* pkt, size_t len) {
    if (len < spldsl::cfgpkt::kVoicePolicy + 1) return;
    cfg.admin_up = (pkt[spldsl::cfgpkt::kAdminUp] != 0);
    cfg.snr_margin_db = std::min<uint8_t>(pkt[spldsl::cfgpkt::kSnrMarginDb], 12);
    const uint8_t mb = pkt[spldsl::cfgpkt::kMaxModBits];
    if (mb >= 1 && mb <= 8) cfg.max_mod_bits = mb;
    cfg.sra_enabled = (pkt[spldsl::cfgpkt::kSraEnabled] != 0);
    uint32_t mask = static_cast<uint32_t>(pkt[spldsl::cfgpkt::kToneMask]) |
                    (static_cast<uint32_t>(pkt[spldsl::cfgpkt::kToneMask + 1]) << 8) |
                    (static_cast<uint32_t>(pkt[spldsl::cfgpkt::kToneMask + 2]) << 16) |
                    (static_cast<uint32_t>(pkt[spldsl::cfgpkt::kToneMask + 3]) << 24);
    cfg.tone_mask = mask & spldsl::kDefaultToneMask;
    uint16_t tdd_ms = static_cast<uint16_t>(pkt[spldsl::cfgpkt::kTddSlotMs]) |
                      (static_cast<uint16_t>(pkt[spldsl::cfgpkt::kTddSlotMs + 1]) << 8);
    uint16_t st_ms = static_cast<uint16_t>(pkt[spldsl::cfgpkt::kStatsIntervalMs]) |
                     (static_cast<uint16_t>(pkt[spldsl::cfgpkt::kStatsIntervalMs + 1]) << 8);
    cfg.tdd_slot_us = static_cast<uint32_t>(std::clamp<uint16_t>(tdd_ms, 50, 500)) * 1000u;
    cfg.stats_interval_us = static_cast<uint32_t>(std::clamp<uint16_t>(st_ms, 100, 2000)) * 1000u;
    if (len >= spldsl::cfgpkt::kPhyMode + 1 &&
        pkt[spldsl::cfgpkt::kPhyMode] <= static_cast<uint8_t>(spldsl::PhyMode::Css)) {
        cfg.phy_mode = static_cast<spldsl::PhyMode>(pkt[spldsl::cfgpkt::kPhyMode]);
    }
    if (len >= spldsl::cfgpkt::kVoicePolicy + 1 &&
        pkt[spldsl::cfgpkt::kVoicePolicy] <= static_cast<uint8_t>(spldsl::VoiceCodecPolicy::Codec2_450)) {
        cfg.voice_codec_policy = static_cast<spldsl::VoiceCodecPolicy>(pkt[spldsl::cfgpkt::kVoicePolicy]);
    }
    if (len >= spldsl::cfgpkt::kOperatingMode + 1 &&
        pkt[spldsl::cfgpkt::kOperatingMode] <= static_cast<uint8_t>(spldsl::OperatingMode::Auto)) {
        cfg.operating_mode = static_cast<spldsl::OperatingMode>(pkt[spldsl::cfgpkt::kOperatingMode]);
#if SPLDSL_IS_MASTER
        if (cfg.operating_mode == spldsl::OperatingMode::Auto) {
            cfg.operating_mode = spldsl::OperatingMode::Glite;
        }
#endif
        if (cfg.operating_mode == spldsl::OperatingMode::Css) {
            cfg.phy_mode = spldsl::PhyMode::Css;
        } else if (cfg.operating_mode == spldsl::OperatingMode::Spldsl) {
            cfg.phy_mode = spldsl::PhyMode::Dmt;
        }
    }
}

void apply_glite_config(spldsl::g992::G992Modem& modem, const spldsl::ModemConfig& cfg) {
    auto c = modem.config();
    c.admin_up = cfg.admin_up;
    c.target_snr_margin_db = std::min<uint8_t>(cfg.snr_margin_db, 12);
    if (cfg.max_mod_bits >= spldsl::g992::kMinToneBits &&
        cfg.max_mod_bits <= spldsl::g992::kMaxToneBits) {
        c.max_bits_per_tone = cfg.max_mod_bits;
    }
    modem.set_config(c);
}

spldsl::ModemConfig make_tdd_config(const spldsl::ModemConfig& cfg) {
    spldsl::ModemConfig tc = cfg;
    tc.role = SPLDSL_IS_MASTER ? spldsl::NodeRole::Master : spldsl::NodeRole::Slave;
    if (tc.max_mod_bits > 6) tc.max_mod_bits = 6;
    if (tc.max_mod_bits == 3) tc.max_mod_bits = 2;
    if (tc.max_mod_bits == 5) tc.max_mod_bits = 4;
    if (tc.operating_mode == spldsl::OperatingMode::Css) {
        tc.phy_mode = spldsl::PhyMode::Css;
    } else if (tc.operating_mode == spldsl::OperatingMode::Spldsl) {
        tc.phy_mode = spldsl::PhyMode::Dmt;
    }
    return tc;
}

void SPLDSL_RAM_FUNC(publish_glite_telemetry)(GliteRuntime& rt, const spldsl::ModemConfig& live_cfg) {
    TelemetryBundle b{};
    const auto tel = rt.modem.telemetry();
    const auto band = rt.modem.rx_band();
    b.snap = rt.modem.to_stats_snapshot(tel);

    b.phy.active_mode = spldsl::OperatingMode::Glite;
    b.phy.live_cfg = live_cfg;
    b.phy.live_cfg.snr_margin_db = rt.modem.config().target_snr_margin_db;
    b.phy.live_cfg.max_mod_bits = rt.modem.config().max_bits_per_tone;
    b.phy.adc_overs = rt.hal.adc_over_count();
    b.phy.tx_stalls = rt.hal.tx_stall_count();
    b.phy.rx_slips = rt.hal.rx_slip_count();
    b.phy.tx_dur_us = rt.tx_dur_us;
    b.phy.demod_us = rt.demod_us;
    b.phy.demod_max_us = rt.demod_max_us;
    b.phy.rx_sample_rate_hz = band.sample_rate_hz;
    b.phy.rx_fft_n = band.fft_n;
    b.phy.rx_first_tone = band.first_tone;
    b.phy.rx_num_tones = band.num_tones;
    b.phy.rx_pilot_tone = band.pilot_tone;

    b.phy.g992_init_state = tel.init_state;
    b.phy.g994_state = tel.g994_state;
    b.phy.g992_narrow = tel.narrow_profile;
    b.phy.g992_atm_sync = tel.atm_sync;
    b.phy.g992_tx_active_tones = tel.tx_active_tones;
    b.phy.g992_rx_active_tones = tel.rx_active_tones;
    b.phy.g992_k_tx = tel.k_tx;
    b.phy.g992_r_tx = tel.r_tx;
    b.phy.g992_k_rx = tel.k_rx;
    b.phy.g992_r_rx = tel.r_rx;
    b.phy.g992_bits_tx = tel.bits_per_sym_tx;
    b.phy.g992_bits_rx = tel.bits_per_sym_rx;
    b.phy.g992_peer_att_db = tel.peer_att_db;
    b.phy.g992_peer_margin_db = tel.peer_margin_db;
    b.phy.g992_crc8_errors = tel.crc8_errors;
    b.phy.g992_rs_corrected = tel.rs_corrected_bytes;
    b.phy.g992_rs_uncorrectable = tel.rs_uncorrectable;
    b.phy.g992_atm_rx_cells = tel.atm_rx_cells;
    b.phy.g992_atm_idle_cells = tel.atm_idle_cells;
    b.phy.g992_atm_hec_errors = tel.atm_hec_errors;
    b.phy.g992_rx_sync_fails = tel.rx_sync_fails;
    b.phy.g992_echo_rms_pre = rt.modem.diag_rms_pre();
    b.phy.g992_echo_rms_post = rt.modem.diag_rms_post();
    b.phy.g992_echo_drift_words = rt.hal.echo_drift_words();
    b.phy.g992_drop_reason = tel.last_drop_reason;

    b.phy.fail_stages[1] = static_cast<uint32_t>(tel.init_state);
    b.phy.fail_stages[2] = static_cast<uint32_t>(tel.g994_state);
    if (rt.modem.in_g994_phase()) {
        b.phy.fail_stages[3] = rt.modem.g994_session().rx_flag_count();
        b.phy.fail_stages[4] = rt.modem.g994_session().rx_galf_count();
        b.phy.fail_stages[5] = rt.modem.g994_session().rx_valid_frames();
        b.phy.fail_stages[6] = rt.modem.g994_session().rx_crc_errors();
        b.phy.g994_pwr[0] = rt.modem.g994_demod().last_power();
        b.phy.g994_pwr[1] = rt.modem.g994_demod().last_carrier_power(0);
        b.phy.g994_pwr[2] = rt.modem.g994_demod().last_carrier_power(1);
        b.phy.g994_pwr[3] = rt.modem.g994_demod().last_carrier_power(2);
    } else {
        b.phy.fail_stages[3] = tel.atm_rx_cells;
        b.phy.fail_stages[4] = tel.atm_hec_errors;
        b.phy.fail_stages[5] = tel.rs_corrected_bytes;
        b.phy.fail_stages[6] = tel.rs_uncorrectable;
    }

    g_c1_to_c0_telemetry.publish(b);
    g_live_link_state = static_cast<uint8_t>(b.snap.link_state);
    g_showtime_since_ms = (b.snap.link_state == spldsl::LinkState::Showtime)
                              ? static_cast<uint32_t>(rt.modem.showtime_since_us() / 1000ULL)
                              : 0;
    g_failure_code = rt.modem.last_failure_code();
    g_failure_seq = rt.modem.last_failure_seq();
    g_data_activity_ms = static_cast<uint32_t>(rt.modem.last_data_activity_us() / 1000ULL);
}

void publish_tdd_telemetry(TddRuntime& rt, const spldsl::ModemConfig& live_cfg) {
    TelemetryBundle b{};
    b.snap = rt.modem.stats();
    b.phy.active_mode = (b.snap.phy_mode == spldsl::PhyMode::Css)
                            ? spldsl::OperatingMode::Css
                            : spldsl::OperatingMode::Spldsl;
    b.phy.live_cfg = live_cfg;
    b.phy.live_cfg.snr_margin_db = rt.modem.active_snr_margin_db();
    b.phy.live_cfg.max_mod_bits = rt.modem.active_max_mod_bits();
    b.phy.live_cfg.tone_mask = rt.modem.active_tone_mask();
    for (size_t i = 1; i < 7; ++i) b.phy.fail_stages[i] = rt.modem.fail_stage_count(i);
    b.phy.adc_overs = rt.hal.adc_over_count();
    b.phy.tx_stalls = rt.hal.tx_stall_count();
    b.phy.tx_dur_us = rt.modem.last_tx_dur_us();
    b.phy.demod_us = rt.modem.last_demod_us();

    g_c1_to_c0_telemetry.publish(b);
    g_live_link_state = static_cast<uint8_t>(b.snap.link_state);
    g_showtime_since_ms = (b.snap.link_state == spldsl::LinkState::Showtime)
                              ? static_cast<uint32_t>(rt.modem.showtime_since_us() / 1000ULL)
                              : 0;
    g_failure_code = rt.modem.last_failure_code();
    g_failure_seq = rt.modem.last_failure_seq();
    g_data_activity_ms = static_cast<uint32_t>(rt.modem.last_data_activity_us() / 1000ULL);
}

// Core 1: Dedicated real-time multi-mode modem engine (G.lite FDD + SPLDSL/CSS TDD).
void SPLDSL_RAM_FUNC(core1_entry)() {
    multicore_lockout_victim_init();

    spldsl::ModemConfig live_cfg = g_boot_modem_cfg;
    EngineKind active_engine = EngineKind::None;
    GliteRuntime* glite = nullptr;
    TddRuntime* tdd = nullptr;
    uint64_t auto_idle_since_us = time_us_64();

    auto teardown_engine = [&]() {
        if (active_engine == EngineKind::Glite && glite) {
            glite->~GliteRuntime();
            glite = nullptr;
        } else if (active_engine == EngineKind::Tdd && tdd) {
            tdd->~TddRuntime();
            tdd = nullptr;
        }
        active_engine = EngineKind::None;
    };

    auto start_engine = [&](EngineKind want) {
        if (active_engine == want) return;
        teardown_engine();
        const uint32_t want_khz = (want == EngineKind::Glite)
                                      ? spldsl::pico::kG992SysClockKhz
                                      : kTddSysClockKhz;
        request_clk_sys_khz(want_khz);
        if (want == EngineKind::Glite) {
            glite = new (g_engine_storage) GliteRuntime(live_cfg);
        } else if (want == EngineKind::Tdd) {
            tdd = new (g_engine_storage) TddRuntime(make_tdd_config(live_cfg));
        }
        active_engine = want;
        auto_idle_since_us = time_us_64();
        g_live_link_state = 0;
        g_showtime_since_ms = 0;
        if (active_engine == EngineKind::Glite && glite) {
            publish_glite_telemetry(*glite, live_cfg);
        } else if (active_engine == EngineKind::Tdd && tdd) {
            publish_tdd_telemetry(*tdd, live_cfg);
        }
    };

    auto desired_engine_for_mode = [](spldsl::OperatingMode mode) -> EngineKind {
        switch (mode) {
            case spldsl::OperatingMode::Spldsl:
            case spldsl::OperatingMode::Css:
                return EngineKind::Tdd;
            case spldsl::OperatingMode::Glite:
            case spldsl::OperatingMode::Auto:
            default:
                return EngineKind::Glite;
        }
    };

    start_engine(desired_engine_for_mode(live_cfg.operating_mode));

    static uint8_t host_tx_buf[256];

    auto ram_time_us_64 = []() -> uint64_t {
        uint32_t lo = timer_hw->timelr;
        uint32_t hi = timer_hw->timehr;
        return (static_cast<uint64_t>(hi) << 32) | lo;
    };

    while (true) {
        uint64_t now_us = ram_time_us_64();

        // Drain Core 0 -> Core 1 CLI/host commands.
        size_t len = 0;
        while (g_c0_to_c1_tx.pop(host_tx_buf, sizeof(host_tx_buf), len)) {
            if (len >= 2 && host_tx_buf[0] == static_cast<uint8_t>(spldsl::BleMsgType::Config) &&
                host_tx_buf[1] == 2) {
                const auto prev_mode = live_cfg.operating_mode;
                decode_extended_config(live_cfg, host_tx_buf, len);
                const EngineKind want = (live_cfg.operating_mode == spldsl::OperatingMode::Auto)
                                            ? ((prev_mode == spldsl::OperatingMode::Auto && active_engine != EngineKind::None)
                                                   ? active_engine
                                                   : EngineKind::Glite)
                                            : desired_engine_for_mode(live_cfg.operating_mode);
                if (want != active_engine) {
                    start_engine(want);
                } else if (active_engine == EngineKind::Glite && glite) {
                    apply_glite_config(glite->modem, live_cfg);
                } else if (active_engine == EngineKind::Tdd && tdd) {
                    tdd->modem.set_config(make_tdd_config(live_cfg));
                }
            } else if (active_engine == EngineKind::Glite && glite) {
                glite->modem.on_host_tx_write(host_tx_buf, len, now_us);
            } else if (active_engine == EngineKind::Tdd && tdd) {
                tdd->modem.on_ble_tx_write(host_tx_buf, len);
            }
        }

        if (active_engine == EngineKind::Glite && glite) {
            if (glite->modem.state() == spldsl::g992::InitState::Offline) {
                if (glite->hal_active) {
                    glite->hal.set_offline();
                    glite->hal_active = false;
                }
                sleep_us(500);
            } else {
                bool want_g994 = glite->modem.in_g994_phase();
                if (!glite->hal_active || glite->hal_in_g994 != want_g994) {
                    glite->hal.configure_phase(want_g994);
                    glite->hal_active = true;
                    glite->hal_in_g994 = want_g994;
                    if (!want_g994) {
                        glite->hal.set_block_sizes(glite->modem.tx_symbol_samples(),
                                                   glite->modem.rx_symbol_samples());
                    }
                    glite->next_tx_len = glite->hal.tx_block_samples();
                    std::memset(glite->tx_q15, 0, glite->next_tx_len * sizeof(int16_t));
                }

                int16_t echo_ref_q15[128];
                const bool need_echo = !want_g994 && glite->modem.uses_echo_canceller();
                uint32_t t0 = timer_hw->timerawl;
                size_t n_rx = glite->hal.exchange_block(
                    glite->tx_q15, glite->next_tx_len,
                    glite->rx_q15, sizeof(glite->rx_q15) / sizeof(glite->rx_q15[0]),
                    need_echo ? echo_ref_q15 : nullptr);
                uint32_t t1 = timer_hw->timerawl;
                if (want_g994) {
                    glite->next_tx_len = glite->modem.step_g994_block(
                        glite->rx_q15, n_rx, glite->tx_q15,
                        sizeof(glite->tx_q15) / sizeof(glite->tx_q15[0]));
                } else {
                    if (need_echo) glite->modem.set_echo_reference(echo_ref_q15, n_rx);
                    else glite->modem.set_echo_reference(nullptr, 0);
                    glite->next_tx_len = glite->modem.step_dmt_symbol(
                        glite->rx_q15, n_rx, glite->tx_q15,
                        sizeof(glite->tx_q15) / sizeof(glite->tx_q15[0]));
                    glite->hal.set_block_sizes(glite->modem.tx_symbol_samples(),
                                               glite->modem.rx_symbol_samples());
                }
                uint32_t t2 = timer_hw->timerawl;
                glite->tx_dur_us = want_g994 ? (t1 - t0) : glite->hal.hal_work_us();
                glite->demod_us = t2 - t1;
                if (!want_g994 && !glite->modem.in_g994_phase() && (t2 - t1) > glite->demod_max_us) {
                    glite->demod_max_us = t2 - t1;
                }
            }

            glite->modem.tick(now_us);

            const uint32_t sym_total_us = glite->demod_us + glite->tx_dur_us;
            if (now_us - glite->last_stats_us >= live_cfg.stats_interval_us &&
                (sym_total_us < 185u || now_us - glite->last_stats_us >= 1000000ULL)) {
                glite->last_stats_us = now_us;
                publish_glite_telemetry(*glite, live_cfg);
            }

#if !SPLDSL_IS_MASTER
            if (live_cfg.operating_mode == spldsl::OperatingMode::Auto && live_cfg.admin_up) {
                if (glite->modem.has_peer_activity()) {
                    auto_idle_since_us = now_us;
                } else if (now_us - auto_idle_since_us >= kAutoProbeDwellUs) {
                    start_engine(EngineKind::Tdd);
                }
            }
#endif
        } else if (active_engine == EngineKind::Tdd && tdd) {
            tdd->modem.tick();
            const auto live_state = tdd->modem.stats().link_state;
            g_live_link_state = static_cast<uint8_t>(live_state);
            g_showtime_since_ms = (live_state == spldsl::LinkState::Showtime)
                                      ? static_cast<uint32_t>(tdd->modem.showtime_since_us() / 1000ULL)
                                      : 0;
            g_failure_code = tdd->modem.last_failure_code();
            g_failure_seq = tdd->modem.last_failure_seq();
            g_data_activity_ms = static_cast<uint32_t>(tdd->modem.last_data_activity_us() / 1000ULL);

            if (tdd->host.has_new_snap || (now_us - tdd->last_stats_us >= live_cfg.stats_interval_us)) {
                tdd->host.has_new_snap = false;
                tdd->last_stats_us = now_us;
                publish_tdd_telemetry(*tdd, live_cfg);
            }

#if !SPLDSL_IS_MASTER
            if (live_cfg.operating_mode == spldsl::OperatingMode::Auto && live_cfg.admin_up) {
                if (live_state != spldsl::LinkState::Idle) {
                    auto_idle_since_us = now_us;
                } else if (now_us - auto_idle_since_us >= kAutoProbeDwellUs) {
                    start_engine(EngineKind::Glite);
                }
            }
#endif
            tight_loop_contents();
        }
    }
}

// Status LED display engine (Core 0).
spldsl::StatusLed g_status_led;

void update_status_led(uint64_t now_us) {
    spldsl::StatusLed::Inputs in;
    in.state = static_cast<spldsl::LinkState>(g_live_link_state);
    in.showtime_since_us = static_cast<uint64_t>(g_showtime_since_ms) * 1000ULL;
    in.failure_code = g_failure_code;
    in.failure_seq = g_failure_seq;
    in.data_activity_us = static_cast<uint64_t>(g_data_activity_ms) * 1000ULL;
    gpio_put(kStatusLedGpio, g_status_led.update(in, now_us) ? 1 : 0);
}

void usb_output_cb(const uint8_t* data, size_t len, void* /*user*/) {
    if (!tud_cdc_n_connected(0) || !data || len == 0) return;
    size_t sent = 0;
    uint64_t deadline = g_clock_hal.now_us() + 25000ULL;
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

} // namespace

volatile bool g_want_bootsel = false;

// Standard 1200-baud CDC touch enters USB BOOTSEL for iterative firmware flashing.
extern "C" void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const* p_line_coding) {
    if (itf == 0 && p_line_coding && p_line_coding->bit_rate == 1200) {
        g_want_bootsel = true;
    }
}

// Core 0: Single-threaded TinyUSB (CDC-ACM CLI), GPIO15 LED, buzzer PWM, and clk_sys switches.
int main() {
    // Load startup-config from flash before selecting initial clk_sys and launching Core 1.
#if SPLDSL_IS_MASTER
    g_boot_modem_cfg.role = spldsl::NodeRole::Master;
    g_boot_modem_cfg.operating_mode = spldsl::OperatingMode::Glite;
#else
    g_boot_modem_cfg.role = spldsl::NodeRole::Slave;
    g_boot_modem_cfg.operating_mode = spldsl::OperatingMode::Auto;
#endif
    g_boot_modem_cfg.stats_interval_us = 250000;

    spldsl::PersistedConfig saved_cfg{};
    bool has_saved_cfg = spldsl::pico::flash_config_load(saved_cfg);
    if (has_saved_cfg) {
        g_boot_modem_cfg = saved_cfg.to_modem_config();
#if SPLDSL_IS_MASTER
        g_boot_modem_cfg.role = spldsl::NodeRole::Master;
        if (g_boot_modem_cfg.operating_mode == spldsl::OperatingMode::Auto) {
            g_boot_modem_cfg.operating_mode = spldsl::OperatingMode::Glite;
        }
#else
        g_boot_modem_cfg.role = spldsl::NodeRole::Slave;
#endif
    }

    const uint32_t init_khz = (g_boot_modem_cfg.operating_mode == spldsl::OperatingMode::Spldsl ||
                               g_boot_modem_cfg.operating_mode == spldsl::OperatingMode::Css)
                                  ? kTddSysClockKhz
                                  : spldsl::pico::kG992SysClockKhz;
    apply_sys_clock_khz(init_khz);
    g_current_clk_khz = init_khz;

#if SPLDSL_IS_MASTER
    g_dslam_net_ptr = new (g_dslam_net_storage) spldsl::dslam::DslamNet();
    // Initialize CYW43 + lwIP STA uplink BEFORE launching Core 1 so PIO0/DMA are claimed
    // before Core 1 claims HSTX/DMA for the DSL front end.
    const char* boot_host = (has_saved_cfg && saved_cfg.hostname[0]) ? saved_cfg.hostname : SPLDSL_NODE_NAME;
    g_wifi_uplink.init(g_dslam_net_ptr, boot_host, c0_icmp_reply_cb, c0_icmp6_reply_cb, c0_net_log_cb, nullptr);
#else
    g_cpe_net_ptr = new (g_cpe_net_storage) spldsl::cpe::CpeNet();
    // Initialize CYW43 SoftAP BEFORE launching Core 1 so PIO0/DMA are claimed cleanly
    // and the hardware AP MAC is available before TinyUSB NCM enumerates.
    g_wifi_ap.init(g_cpe_net_ptr, c0_net_log_cb, nullptr);
    uint8_t slave_mac[6];
    std::memcpy(slave_mac, g_wifi_ap.mac(), 6);
    if (slave_mac[0] == 0 && slave_mac[1] == 0 && slave_mac[2] == 0) {
        pico_unique_board_id_t uid{};
        pico_get_unique_board_id(&uid);
        slave_mac[0] = 0x02; slave_mac[1] = 0x53; slave_mac[2] = 0x50;
        slave_mac[3] = uid.id[5]; slave_mac[4] = uid.id[6]; slave_mac[5] = uid.id[7];
    }
    g_usb_net.init(g_cpe_net_ptr, slave_mac);
#endif

    tusb_init();

    gpio_init(kStatusLedGpio);
    gpio_set_dir(kStatusLedGpio, GPIO_OUT);
    gpio_put(kStatusLedGpio, 0);
#if SPLDSL_IS_MASTER
    init_buzzer_pwm();
#endif

    // Pre-initialize all G.992.2 SRAM DSP tables before launching Core 1 so the first
    // DMT symbol never stalls Core 1 with lazy trig initialization.
    spldsl::g992::init_phy_tables();

    // Launch real-time multi-mode modem engine on Core 1 with explicit 24 KB static stack.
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
    g_console_ptr = &console;
#if SPLDSL_IS_MASTER
    console.set_audio_output(buzzer_tone_cb, nullptr);
    console.set_net_ops(make_master_net_ops());
#else
    console.set_net_ops(make_slave_net_ops());
#endif
    if (has_saved_cfg) {
        console.apply_persisted_config(saved_cfg);
    }

#if SPLDSL_IS_MASTER
    {
        spldsl::dslam::DslamConfig dcfg = console.dslam_config();
        pico_unique_board_id_t uid{};
        pico_get_unique_board_id(&uid);
        dcfg.ac_mac[0] = 0x02;
        dcfg.ac_mac[1] = 0x53;
        dcfg.ac_mac[2] = 0x50;
        dcfg.ac_mac[3] = uid.id[5];
        dcfg.ac_mac[4] = uid.id[6];
        dcfg.ac_mac[5] = uid.id[7];
        std::snprintf(dcfg.ac_name, sizeof(dcfg.ac_name), "%s", console.hostname());
        g_dslam_net.init(dcfg, c0_atm_tx_cb, c0_dslam_wan_tx_cb, c0_net_log_cb, nullptr);
        g_dslam_net.set_atm_tx_space_cb(c0_atm_tx_space_cb, nullptr);
        g_dslam_net.set_local_icmp_reply_cb(c0_icmp_reply_cb, nullptr);
        g_dslam_net.set_wan_ipv6_cbs(c0_dslam_wan_tx_ipv6_cb, c0_dslam_wan_mcast_cb, c0_icmp6_reply_cb, nullptr);
        g_wifi_uplink.apply_config(console.wifi_config(), g_clock_hal.now_us());
    }
#else
    {
        spldsl::cpe::CpeConfig ccfg = console.cpe_config();
        std::memcpy(ccfg.lan_mac, slave_mac, 6);
        g_cpe_net.init(ccfg, c0_atm_tx_cb, c0_cpe_lan_tx_cb, c0_net_log_cb, nullptr);
        g_cpe_net.set_atm_tx_space_cb(c0_atm_tx_space_cb, nullptr);
        g_cpe_net.set_local_icmp_reply_cb(c0_icmp_reply_cb, nullptr);
        g_cpe_net.set_local_icmp6_reply_cb(c0_icmp6_reply_cb, nullptr);
        g_wifi_ap.set_lan_ip(ccfg.lan_ip);
        g_wifi_ap.apply_config(console.wifi_config(), g_clock_hal.now_us());
    }
#endif
    uint64_t last_net_tick_us = 0;
    uint8_t atm_cell_buf[spldsl::g992::kAtmCellBytes];

    static uint8_t pkt_buf[256];
    static TelemetryBundle latest_telemetry;
    uint32_t last_stats_seq = 0;

    while (true) {
        tud_task();
        if (g_want_bootsel) {
            tud_disconnect();
            sleep_ms(50);
            multicore_reset_core1();
            reset_usb_boot(0, 0);
        }

        // Handle Core 1 live clk_sys change requests (124.2 MHz G.lite <-> 128 MHz SPLDSL/CSS).
        uint32_t req_khz = g_clk_req_khz;
        if (req_khz != 0) {
            apply_sys_clock_khz(req_khz);
            g_current_clk_khz = req_khz;
#if SPLDSL_IS_MASTER
            update_buzzer_clkdiv();
#endif
            __dmb();
            g_clk_req_khz = 0;
            __dmb();
        }

        bool did_work = false;
        uint64_t now = g_clock_hal.now_us();

        const bool dsl_showtime = (static_cast<spldsl::LinkState>(g_live_link_state) == spldsl::LinkState::Showtime);
#if SPLDSL_IS_MASTER
        // 0. Poll Wi-Fi STA uplink + lwIP and drain Core 1 -> Core 0 ATM RX cells into DSLAM stack.
        g_wifi_uplink.poll(now);
        g_dslam_net.on_dsl_link_state(dsl_showtime, now);
        for (int c = 0; c < 32 && g_c1_to_c0_atm_rx.pop(atm_cell_buf); ++c) {
            did_work = true;
            g_dslam_net.on_rx_atm_cell(atm_cell_buf, now);
        }
        if (now >= last_net_tick_us + 100000ULL) {
            last_net_tick_us = now;
            g_dslam_net.tick(now);
        }
#else
        // 0. Poll USB CDC-NCM Ethernet + CYW43 SoftAP and drain Core 1 -> Core 0 ATM RX cells into CPE stack.
        g_usb_net.poll();
        g_wifi_ap.poll(now);
        g_cpe_net.on_dsl_link_state(dsl_showtime, now);
        for (int c = 0; c < 32 && g_c1_to_c0_atm_rx.pop(atm_cell_buf); ++c) {
            did_work = true;
            g_cpe_net.on_rx_atm_cell(atm_cell_buf, now);
        }
        if (now >= last_net_tick_us + 100000ULL) {
            last_net_tick_us = now;
            g_cpe_net.tick(now);
        }
        g_usb_net.poll();
#endif

        // 1. Read incoming bytes from USB CDC 0 (CLI console).
        uint8_t ch = 0;
        for (int n = 0; n < 64 && tud_cdc_n_available(0); ++n) {
            if (tud_cdc_n_read(0, &ch, 1) != 1) break;
            did_work = true;
            console.on_rx_byte(ch, now);
        }

        // 2. Forward Core 1 decoded control/text/ping/speedtest packets -> SerialConsole.
        size_t len = 0;
        while (g_c1_to_c0_rx.pop(pkt_buf, sizeof(pkt_buf), len)) {
            did_work = true;
            console.on_rx_packet(pkt_buf, len, now);
        }

        // 3. Forward Core 1 atomic telemetry bundle -> SerialConsole.
        if (g_c1_to_c0_telemetry.consume(latest_telemetry, last_stats_seq)) {
            did_work = true;
            console.on_stats_update(latest_telemetry.snap, latest_telemetry.phy, now);
        }

        // 4. Update GPIO15 status LED and periodic console tick.
        now = g_clock_hal.now_us();
        update_status_led(now);
        console.tick(now, tud_cdc_n_connected(0));

        if (!did_work) {
            sleep_us(50);
        }
    }
    return 0;
}

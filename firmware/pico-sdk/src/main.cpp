#include <algorithm>
#include <cstdio>
#include <cstring>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#ifdef CYW43_WL_GPIO_SMPS_PIN
#include "pico/cyw43_arch.h"
#endif
#include "tusb.h"
#include "flash_config.hpp"
#include "pico_fdd_hal.hpp"
#include "pico_line_hal.hpp"
#include "serial_console.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/g992_2_modem.hpp"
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
spldsl::pico::PicoFddHal g_fdd_hal(SPLDSL_IS_MASTER != 0, 20, 21, 26);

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
volatile uint32_t g_g994_pwr[4] = {};
volatile uint32_t g_adc_overs = 0;
volatile uint32_t g_tx_stalls = 0;
volatile uint32_t g_tx_dur_us = 0;
volatile uint32_t g_demod_us = 0;
volatile uint32_t g_demod_max_us = 0;
volatile uint32_t g_rx_slips = 0;
volatile uint8_t g_active_snr_margin = 2;
volatile uint8_t g_active_max_mod = 6;
volatile uint32_t g_active_tone_mask = spldsl::kDefaultToneMask;
// Active RX band behind the packed per-tone telemetry, published by Core 1 so that Core 0
// never reads modem state directly. Slot i of the snapshot is tone (rx_first_tone + i).
volatile uint32_t g_rx_sample_rate_hz = 0;
volatile uint32_t g_rx_fft_n = 0;
volatile uint16_t g_rx_first_tone = 0;
volatile uint16_t g_rx_num_tones = 0;
volatile uint16_t g_rx_pilot_tone = 0;
spldsl::ModemConfig g_boot_modem_cfg = {};
// Telemetry publish interval, updated from the CLI while running.
volatile uint32_t g_stats_interval_us = 250000;

void core1_host_rx_cb(const uint8_t* data, size_t len, void* /*user*/) {
    g_c1_to_c0_rx.push(data, len);
}

// Apply one extended line-config packet built by SerialConsole::action_apply_config().
// Field offsets come from spldsl::cfgpkt so both sides of the wire format stay aligned.
// Only fields the ITU-T G.992.2 transceiver actually models are applied here. That build is
// full-duplex with a profile-negotiated band and a build-time role, so the legacy
// sra_enabled, tone_mask, tdd_slot_ms, phy_mode and voice_codec_policy fields are
// deliberately ignored; the CLI grammar does not offer those commands.
void apply_extended_config(spldsl::g992::G992Modem& modem, const uint8_t* pkt, size_t len) {
    if (len < spldsl::cfgpkt::kVoicePolicy + 1) return;

    auto c = modem.config();

    const bool admin_up = (pkt[spldsl::cfgpkt::kAdminUp] != 0);
    if (admin_up != c.admin_up) c.admin_up = admin_up;

    c.target_snr_margin_db = std::min<uint8_t>(pkt[spldsl::cfgpkt::kSnrMarginDb], 12);

    // G.992.2 loads 2..8 bits/tone. The CLI only offers values inside that range on this
    // build, so anything else is refused instead of being substituted.
    const uint8_t mb = pkt[spldsl::cfgpkt::kMaxModBits];
    if (mb >= spldsl::g992::kMinToneBits && mb <= spldsl::g992::kMaxToneBits) {
        c.max_bits_per_tone = mb;
    }
    modem.set_config(c);

    // stats_interval_ms drives the Core 0 -> CLI telemetry publish rate.
    const uint16_t st_ms = static_cast<uint16_t>(pkt[spldsl::cfgpkt::kStatsIntervalMs]) |
                           (static_cast<uint16_t>(pkt[spldsl::cfgpkt::kStatsIntervalMs + 1]) << 8);
    g_stats_interval_us = std::clamp<uint32_t>(st_ms, 100u, 2000u) * 1000u;
}

// Core 1: Dedicated real-time ITU-T G.994.1 + G.992.2 (G.lite Annex A) full-duplex modem.
void SPLDSL_RAM_FUNC(core1_entry)() {
    multicore_lockout_victim_init();
    g_fdd_hal.init();

    spldsl::g992::G992Config gcfg{};
    gcfg.is_atu_c = (SPLDSL_IS_MASTER != 0);
    static int16_t training[SPLDSL_IS_MASTER ? (511 * spldsl::g992::kDsFftN) : (63 * spldsl::g992::kUsFftN)];
    gcfg.medley_cache = training;
    gcfg.medley_capacity = sizeof(training) / sizeof(training[0]);
    gcfg.rx_414k = true;
    gcfg.admin_up = g_boot_modem_cfg.admin_up;
    gcfg.target_snr_margin_db = std::min<uint8_t>(g_boot_modem_cfg.snr_margin_db, 12);
    gcfg.max_bits_per_tone = (g_boot_modem_cfg.max_mod_bits >= 2 && g_boot_modem_cfg.max_mod_bits <= 8)
                                 ? g_boot_modem_cfg.max_mod_bits : 6;
    gcfg.rs_parity_bytes = 4;
    gcfg.echo_cancel_enabled = true;

    static spldsl::g992::G992Modem modem;
    modem.init(gcfg, core1_host_rx_cb, nullptr);
    modem.set_profile_clock(time_us_64);

    bool hal_active = false;
    bool hal_in_g994 = true;
    uint64_t last_stats_us = 0;

    static uint8_t host_tx_buf[256];
    static int16_t tx_q15[spldsl::g992::kDsSymLen + 8] = {};
    static int16_t rx_q15[spldsl::g992::kDsSymLen + 8] = {};
    size_t next_tx_len = gcfg.is_atu_c ? spldsl::g994::kDsBlock : spldsl::g994::kUsBlock;

    while (true) {
        uint64_t now_us = time_us_64();

        // Drain Core 0 -> Core 1 CLI/host commands.
        size_t len = 0;
        while (g_c0_to_c1_tx.pop(host_tx_buf, sizeof(host_tx_buf), len)) {
            if (len >= 2 && host_tx_buf[0] == static_cast<uint8_t>(spldsl::BleMsgType::Config) &&
                host_tx_buf[1] == 2) {
                apply_extended_config(modem, host_tx_buf, len);
            } else {
                modem.on_host_tx_write(host_tx_buf, len, now_us);
            }
        }

        if (modem.state() == spldsl::g992::InitState::Offline) {
            if (hal_active) {
                g_fdd_hal.set_offline();
                hal_active = false;
            }
            sleep_us(500);
        } else {
            bool want_g994 = modem.in_g994_phase();
            if (!hal_active || hal_in_g994 != want_g994) {
                g_fdd_hal.configure_phase(want_g994);
                hal_active = true;
                hal_in_g994 = want_g994;
                if (!want_g994)
                    g_fdd_hal.set_block_sizes(modem.tx_symbol_samples(), modem.rx_symbol_samples());
                next_tx_len = g_fdd_hal.tx_block_samples();
                std::memset(tx_q15, 0, next_tx_len * sizeof(int16_t));
            }

            int16_t echo_ref_q15[128];
            uint32_t t0 = time_us_32();
            size_t n_rx = g_fdd_hal.exchange_block(tx_q15, next_tx_len, rx_q15, sizeof(rx_q15) / sizeof(rx_q15[0]),
                                                   want_g994 ? nullptr : echo_ref_q15);
            uint32_t t1 = time_us_32();
            if (want_g994) {
                next_tx_len = modem.step_g994_block(rx_q15, n_rx, tx_q15, sizeof(tx_q15) / sizeof(tx_q15[0]));
            } else {
                modem.set_echo_reference(echo_ref_q15, n_rx);
                next_tx_len = modem.step_dmt_symbol(rx_q15, n_rx, tx_q15, sizeof(tx_q15) / sizeof(tx_q15[0]));
                g_fdd_hal.set_block_sizes(modem.tx_symbol_samples(), modem.rx_symbol_samples());
            }
            uint32_t t2 = time_us_32();
            g_tx_dur_us = want_g994 ? (t1 - t0) : g_fdd_hal.hal_work_us();
            g_demod_us = t2 - t1;
            // Worst-case per-symbol DMT processing against the 246.377 us DMT symbol budget.
            if (!want_g994 && !modem.in_g994_phase() && (t2 - t1) > g_demod_max_us) g_demod_max_us = t2 - t1;
        }

        // Host-facing services (ARQ text retransmissions, bandwidth-test duration & reports).
        modem.tick(now_us);

        // Publish telemetry snapshot to Core 0 at 4 Hz.
        if (now_us - last_stats_us >= g_stats_interval_us) {
            last_stats_us = now_us;
            auto snap = modem.to_stats_snapshot();
            g_c1_to_c0_stats.publish(snap);
            g_live_link_state = static_cast<uint8_t>(snap.link_state);
            g_fail_stages[1] = static_cast<uint32_t>(modem.state());
            g_fail_stages[2] = static_cast<uint32_t>(modem.g994_session().state());
            if (modem.in_g994_phase()) {
                g_fail_stages[3] = modem.g994_session().rx_flag_count();
                g_fail_stages[4] = modem.g994_session().rx_galf_count();
                g_fail_stages[5] = modem.g994_session().rx_valid_frames();
                g_fail_stages[6] = modem.g994_session().rx_crc_errors();
                g_g994_pwr[0] = modem.g994_demod().last_power();
                g_g994_pwr[1] = modem.g994_demod().last_carrier_power(0);
                g_g994_pwr[2] = modem.g994_demod().last_carrier_power(1);
                g_g994_pwr[3] = modem.g994_demod().last_carrier_power(2);
            } else if (modem.is_showtime()) {
                auto tel = modem.telemetry();
                g_fail_stages[3] = tel.atm_rx_cells;
                g_fail_stages[4] = tel.atm_hec_errors;
                g_fail_stages[5] = tel.rs_corrected_bytes;
                g_fail_stages[6] = tel.rs_uncorrectable;
                g_g994_pwr[0] = (modem.diag_rms_pre() << 16) | (modem.diag_rms_post() & 0xFFFFu);
                g_g994_pwr[1] = (static_cast<uint32_t>(static_cast<uint16_t>(g_fdd_hal.echo_drift_words())) << 16) |
                                (modem.diag_cp_offset & 0xFFFFu);
                float qc = modem.diag_corr(); if (qc < 0.0f) qc = -qc;
                uint32_t qcorr = static_cast<uint32_t>(qc * 1000.0f);
                g_g994_pwr[2] = ((qcorr & 0xFFFFu) << 16) | (modem.diag_preamble_ok() & 0xFFFFu);
                g_g994_pwr[3] = (static_cast<uint32_t>(modem.init_crc_pass()) << 8) | modem.init_crc_fail();
            } else {
                auto packw = [](int32_t a, int32_t b) -> uint32_t {
                    return (static_cast<uint32_t>(static_cast<uint16_t>(a)) << 16) |
                           static_cast<uint32_t>(static_cast<uint16_t>(b));
                };
                g_fail_stages[3] = packw(modem.tdec().weight_q15(0), modem.tdec().weight_q15(1));
                g_fail_stages[4] = packw(modem.tdec().weight_q15(2), modem.tdec().weight_q15(3));
                g_fail_stages[5] = packw(modem.prof_us(0), modem.prof_us(2));
                g_fail_stages[6] = packw(modem.prof_us(3), g_fdd_hal.hal_work_us());
                g_g994_pwr[0] = (modem.diag_rms_pre() << 16) | (modem.diag_rms_post() & 0xFFFFu);
                g_g994_pwr[1] = (static_cast<uint32_t>(static_cast<uint16_t>(g_fdd_hal.echo_drift_words())) << 16) |
                                (modem.diag_cp_offset & 0xFFFFu);
                float qc = modem.diag_corr(); if (qc < 0.0f) qc = -qc;
                uint32_t qcorr = static_cast<uint32_t>(qc * 1000.0f);
                g_g994_pwr[2] = ((qcorr & 0xFFFFu) << 16) | (modem.diag_preamble_ok() & 0xFFFFu);
                g_g994_pwr[3] = (static_cast<uint32_t>(modem.init_crc_pass()) << 8) | modem.init_crc_fail();
            }
            g_adc_overs = g_fdd_hal.adc_over_count();
            g_tx_stalls = g_fdd_hal.tx_stall_count();
            g_rx_slips = g_fdd_hal.rx_slip_count();
            g_active_snr_margin = modem.config().target_snr_margin_db;
            g_active_max_mod = modem.config().max_bits_per_tone;
            const auto band = modem.rx_band();
            g_rx_sample_rate_hz = band.sample_rate_hz;
            g_rx_fft_n = band.fft_n;
            g_rx_first_tone = band.first_tone;
            g_rx_num_tones = band.num_tones;
            g_rx_pilot_tone = band.pilot_tone;
        }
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
    for (size_t i = 0; i < 4; ++i) phy.g994_pwr[i] = g_g994_pwr[i];
    phy.adc_overs = g_adc_overs;
    phy.tx_stalls = g_tx_stalls;
    phy.tx_dur_us = g_tx_dur_us;
    phy.demod_us = g_demod_us;
    phy.demod_max_us = g_demod_max_us;
    phy.rx_slips = g_rx_slips;
    phy.live_cfg.snr_margin_db = g_active_snr_margin;
    phy.live_cfg.max_mod_bits = g_active_max_mod;
    phy.live_cfg.tone_mask = g_active_tone_mask;
    // Describe the RX band behind the packed per-tone telemetry so the CLI can label tones.
    phy.rx_sample_rate_hz = g_rx_sample_rate_hz;
    phy.rx_fft_n = g_rx_fft_n;
    phy.rx_first_tone = g_rx_first_tone;
    phy.rx_num_tones = g_rx_num_tones;
    phy.rx_pilot_tone = g_rx_pilot_tone;
    return phy;
}

} // namespace

volatile bool g_want_bootsel = false;

// Standard 1200-baud CDC touch enters USB BOOTSEL for iterative firmware flashing.
// Defer the actual reboot until after tud_task() completes the SET_LINE_CODING ACK.
extern "C" void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const* p_line_coding) {
    if (itf == 0 && p_line_coding && p_line_coding->bit_rate == 1200) {
        g_want_bootsel = true;
    }
}

// Core 0: Single-threaded TinyUSB (CDC-ACM CLI) and GPIO15 LED.
int main() {
    // PIO1 uses clk_sys divided by 3.90625/1.953125 in G.992.2 (138 MHz).
    // ADC0 and USB remain on the 48 MHz USB PLL.
    set_sys_clock_khz(spldsl::pico::kG992SysClockKhz, true);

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
    // Seed the live telemetry interval from the resolved boot configuration.
    g_stats_interval_us = g_boot_modem_cfg.stats_interval_us;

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
        if (g_want_bootsel) {
            tud_disconnect();
            sleep_ms(50);
            multicore_reset_core1();
            reset_usb_boot(0, 0);
        }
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

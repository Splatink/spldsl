#include "wifi_ap.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "hardware/timer.h"
#include "pico/cyw43_arch.h"

namespace spldsl::pico {

namespace {
WifiAp* g_active_ap = nullptr;
constexpr uint64_t kStaPollIntervalUs = 1000000ULL; // 1 s
} // namespace

bool WifiAp::init(cpe::CpeNet* cpe_net, WifiApLogCallback log_cb, void* user) {
    cpe_net_ = cpe_net;
    log_cb_ = log_cb;
    user_ = user;
    g_active_ap = this;

    st_ = WifiStatus{};
    st_.is_ap = true;
    st_.netmask = cpe::kDefaultLanMask;

    if (cyw43_arch_init() != 0) {
        hw_ready_ = false;
        return false;
    }
    // Keep SMPS in forced-PWM mode for lower ADC0 noise floor on GPIO26.
#ifdef CYW43_WL_GPIO_SMPS_PIN
    cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, 1);
#endif
    cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_AP, st_.mac);
    hw_ready_ = true;
    st_.state = WifiLinkState::Disabled;
    return true;
}

void WifiAp::log_event(const char* fmt, ...) {
    if (!log_cb_) return;
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_cb_(buf, user_);
}

void WifiAp::enable_ap() {
    if (!hw_ready_ || cfg_.ssid[0] == '\0') return;
    const bool open = (cfg_.psk[0] == '\0');
    const uint32_t auth = open ? CYW43_AUTH_OPEN : CYW43_AUTH_WPA2_AES_PSK;
    cyw43_arch_enable_ap_mode(cfg_.ssid, open ? nullptr : cfg_.psk, auth);
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    // MUST re-assert SMPS forced-PWM AFTER cyw43_arch_enable_ap_mode() because cyw43_wifi_on() resets WL_GPIOs!
#ifdef CYW43_WL_GPIO_SMPS_PIN
    cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, 1);
#endif
    cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_AP, st_.mac);
    ap_enabled_ = true;
    st_.state = WifiLinkState::Up;
    st_.ap_clients = 0;
    log_event("%%WLAN-5-AP_UP: Wlan0 SoftAP '%s' (%s)", cfg_.ssid, open ? "Open" : "WPA2-PSK");
}

void WifiAp::disable_ap() {
    if (!hw_ready_ || !ap_enabled_) return;
    cyw43_arch_disable_ap_mode();
#ifdef CYW43_WL_GPIO_SMPS_PIN
    cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, 1);
#endif
    ap_enabled_ = false;
    st_.ap_clients = 0;
    log_event("%%WLAN-5-AP_DOWN: Wlan0 SoftAP disabled");
}

void WifiAp::apply_config(const WifiConfig& cfg, uint64_t /*now_us*/) {
    const bool cred_changed = (std::strcmp(cfg.ssid, cfg_.ssid) != 0) ||
                              (std::strcmp(cfg.psk, cfg_.psk) != 0);
    const bool state_changed = (cfg.admin_up != cfg_.admin_up);
    cfg_ = cfg;
    st_.admin_up = cfg_.admin_up;

    if (!hw_ready_) return;

    if (!cfg_.admin_up) {
        disable_ap();
        st_.state = WifiLinkState::Disabled;
        return;
    }
    if (cfg_.ssid[0] == '\0') {
        disable_ap();
        st_.state = WifiLinkState::Idle;
        return;
    }
    if (!ap_enabled_ || cred_changed || state_changed) {
        if (ap_enabled_) disable_ap();
        enable_ap();
    }
}

void WifiAp::poll(uint64_t now_us) {
    if (!hw_ready_) return;
    cyw43_arch_poll();

    if (ap_enabled_ && now_us >= last_sta_poll_us_ + kStaPollIntervalUs) {
        last_sta_poll_us_ = now_us;
        uint8_t macs[16 * 6];
        int num_stas = 16;
        cyw43_wifi_ap_get_stas(&cyw43_state, &num_stas, macs);
        st_.ap_clients = (num_stas > 0) ? static_cast<uint8_t>(num_stas) : 0;
    }
}

bool WifiAp::tx_eth(const uint8_t* frame, size_t len) {
    if (!hw_ready_ || !ap_enabled_ || !frame || len < 14 || len > 1536) {
        return false;
    }
    const int rc = cyw43_send_ethernet(&cyw43_state, CYW43_ITF_AP, len, frame, false);
    if (rc != 0) {
        ++st_.tx_drops;
        return false;
    }
    ++st_.tx_ip_pkts;
    return true;
}

void WifiAp::on_cyw43_rx(int itf, const uint8_t* buf, size_t len) {
    if (itf != CYW43_ITF_AP || !buf || len < 14) return;
    ++st_.rx_ip_pkts;
    if (cpe_net_) {
        cpe_net_->on_lan_rx_eth(cpe::LanPort::Wifi, buf, len, time_us_64());
    }
}

} // namespace spldsl::pico

// Override weak CYW43 raw-Ethernet callbacks (CYW43_LWIP == 0 on Slave).
extern "C" void cyw43_cb_tcpip_init(cyw43_t* /*self*/, int /*itf*/) {}
extern "C" void cyw43_cb_tcpip_deinit(cyw43_t* /*self*/, int /*itf*/) {}
extern "C" void cyw43_cb_tcpip_set_link_up(cyw43_t* /*self*/, int /*itf*/) {}
extern "C" void cyw43_cb_tcpip_set_link_down(cyw43_t* /*self*/, int /*itf*/) {}
extern "C" int cyw43_tcpip_link_status(cyw43_t* /*self*/, int /*itf*/) { return 0; }
extern "C" void cyw43_cb_process_ethernet(void* /*cb_data*/, int itf, size_t len, const uint8_t* buf) {
    if (spldsl::pico::g_active_ap) {
        spldsl::pico::g_active_ap->on_cyw43_rx(itf, buf, len);
    }
}
// cyw43_ll_send_ethernet() references pbuf_copy_partial() in its is_pbuf==true branch;
// we always pass is_pbuf==false (raw Ethernet frame) so lwIP is not linked on Slave.
extern "C" uint16_t pbuf_copy_partial(const void* /*p*/, void* /*dataptr*/, uint16_t /*len*/, uint16_t /*offset*/) {
    return 0;
}

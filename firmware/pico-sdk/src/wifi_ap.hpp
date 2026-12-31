#pragma once

#include <cstddef>
#include <cstdint>
#include "net_types.hpp"
#include "spldsl/cpe_net.hpp"

namespace spldsl::pico {

using WifiApLogCallback = void (*)(const char* msg, void* user);

// Core 0 CYW43439 Wi-Fi SoftAP LAN port for Slave CPE (raw Ethernet, CYW43_LWIP=0).
class WifiAp {
public:
    bool init(cpe::CpeNet* cpe_net, WifiApLogCallback log_cb = nullptr, void* user = nullptr);

    void apply_config(const WifiConfig& cfg, uint64_t now_us);
    void poll(uint64_t now_us);
    bool tx_eth(const uint8_t* frame, size_t len);

    const WifiStatus& status() const { return st_; }
    const uint8_t* mac() const { return st_.mac; }
    void set_lan_ip(uint32_t lan_ip) {
        st_.ip = lan_ip;
        st_.netmask = cpe::kDefaultLanMask;
    }
    void clear_counters() {
        st_.rx_ip_pkts = 0;
        st_.tx_ip_pkts = 0;
        st_.tx_drops = 0;
    }

    // Internal callback from CYW43 raw Ethernet RX hook.
    void on_cyw43_rx(int itf, const uint8_t* buf, size_t len);

private:
    void log_event(const char* fmt, ...);
    void enable_ap();
    void disable_ap();

    cpe::CpeNet* cpe_net_ = nullptr;
    WifiApLogCallback log_cb_ = nullptr;
    void* user_ = nullptr;
    WifiConfig cfg_{};
    WifiStatus st_{};
    bool hw_ready_ = false;
    bool ap_enabled_ = false;
    uint64_t last_sta_poll_us_ = 0;
};

} // namespace spldsl::pico

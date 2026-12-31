#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/cpe_net.hpp"
#include "spldsl/dslam_net.hpp"

namespace spldsl {

static constexpr size_t kMaxWifiSsidLen = 32;
static constexpr size_t kMaxWifiPskLen = 64;

struct WifiConfig {
    bool admin_up = false;
    char ssid[kMaxWifiSsidLen + 1] = {};
    char psk[kMaxWifiPskLen + 1] = {};
};

enum class WifiLinkState : uint8_t {
    Disabled = 0,
    Idle = 1,
    Connecting = 2,
    Associated = 3,
    Up = 4,
    AuthFail = 5,
    NoAp = 6,
    ConnectFail = 7,
};

inline const char* wifi_link_state_name(WifiLinkState st) {
    switch (st) {
        case WifiLinkState::Disabled:    return "administratively down";
        case WifiLinkState::Idle:        return "down (not configured)";
        case WifiLinkState::Connecting:  return "connecting";
        case WifiLinkState::Associated:  return "associated (DHCP)";
        case WifiLinkState::Up:          return "up";
        case WifiLinkState::AuthFail:    return "down (auth failed)";
        case WifiLinkState::NoAp:        return "down (SSID not found)";
        case WifiLinkState::ConnectFail: return "down (connect failed)";
    }
    return "unknown";
}

struct WifiStatus {
    WifiLinkState state = WifiLinkState::Disabled;
    bool admin_up = false;
    bool is_ap = false;
    uint8_t ap_clients = 0;
    int32_t rssi_dbm = 0;
    uint8_t mac[6] = {};
    uint32_t ip = 0;      // host byte order
    uint32_t netmask = 0; // host byte order
    uint32_t gateway = 0; // host byte order
    uint32_t dns1 = 0;    // host byte order
    uint32_t dns2 = 0;    // host byte order
    bool ipv6_up = false;
    ipv6::Ipv6Addr ipv6_addr{};
    ipv6::Ipv6Addr ipv6_ll{};
    ipv6::Ipv6Addr ipv6_prefix{};
    ipv6::Ipv6Addr ipv6_gateway{};
    ipv6::Ipv6Addr ipv6_dns1{};
    ipv6::Ipv6Addr ipv6_dns2{};
    uint32_t connect_attempts = 0;
    uint32_t rx_ip_pkts = 0;
    uint32_t tx_ip_pkts = 0;
    uint32_t rx_ipv6_pkts = 0;
    uint32_t tx_ipv6_pkts = 0;
    uint32_t tx_drops = 0;
};

struct UsbNetStatus {
    bool mounted = false;
    bool link_up = false;
    uint8_t host_mac[6] = {};
    uint8_t dev_mac[6] = {};
    uint32_t rx_frames = 0;
    uint32_t tx_frames = 0;
    uint32_t tx_drops = 0;
};

struct CoreAtmBridgeCounters {
    uint32_t rx_fwd = 0;
    uint32_t rx_ring_drops = 0;
    uint32_t tx_sent = 0;
    uint32_t tx_ring_drops = 0;
};

// Callback interface exposed to SerialConsole for Master DSLAM and Slave CPE networking.
// Implemented by WifiUplink + DslamNet on Master, WifiAp + UsbNet + CpeNet on Slave,
// and mockable in native tests.
struct NetOps {
    bool (*apply_wifi_config)(const WifiConfig& cfg, void* user) = nullptr;
    bool (*apply_dslam_config)(const dslam::DslamConfig& cfg, void* user) = nullptr;
    bool (*apply_cpe_config)(const cpe::CpeConfig& cfg, void* user) = nullptr;
    bool (*get_wifi_status)(WifiStatus& out, void* user) = nullptr;
    bool (*get_usb_net_status)(UsbNetStatus& out, void* user) = nullptr;
    bool (*get_dslam_stats)(dslam::DslamStats& out, CoreAtmBridgeCounters& bridge, uint64_t now_us, void* user) = nullptr;
    bool (*get_cpe_stats)(cpe::CpeStats& out, CoreAtmBridgeCounters& bridge, uint64_t now_us, void* user) = nullptr;
    size_t (*get_napt_entries)(dslam::NaptEntry* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    size_t (*get_ndp_proxy_entries)(dslam::NdpProxyEntry* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    size_t (*get_nat66_entries)(dslam::Nat66Entry* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    size_t (*get_cpe_napt_entries)(cpe::CpeNaptEntry* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    size_t (*get_cpe_ndp_entries)(cpe::NdpEntry* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    size_t (*get_dhcp_leases)(cpe::DhcpLease* out, size_t max_entries, uint64_t now_us, void* user) = nullptr;
    void (*clear_pppoe_session)(uint64_t now_us, void* user) = nullptr;
    void (*clear_net_counters)(void* user) = nullptr;
    bool (*send_icmp_echo)(uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void* user) = nullptr;
    bool (*send_icmp6_echo)(const ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq, uint64_t now_us, void* user) = nullptr;
    void* user = nullptr;
};

} // namespace spldsl

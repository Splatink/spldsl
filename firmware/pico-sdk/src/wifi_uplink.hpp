#pragma once

#include <cstddef>
#include <cstdint>
#include "net_types.hpp"
#include "spldsl/dslam_net.hpp"

namespace spldsl::pico {

using IcmpReplyCallback = void (*)(uint32_t src_ip, uint16_t id, uint16_t seq, uint8_t ttl, uint64_t now_us, void* user);
using Icmp6ReplyCallback = void (*)(const ipv6::Ipv6Addr& src_ip, uint16_t id, uint16_t seq, uint8_t hop_limit, uint64_t now_us, void* user);
using WifiLogCallback = void (*)(const char* msg, void* user);

// Core 0 Wi-Fi STA uplink + lwIP NAPT/NDP-Proxy/NAT66/ICMP glue for Master DSLAM.
// Runs purely cooperatively in Core 0's poll loop (pico_cyw43_arch_lwip_poll).
class WifiUplink {
public:
    bool init(dslam::DslamNet* dslam_net,
              const char* hostname,
              IcmpReplyCallback icmp_cb,
              Icmp6ReplyCallback icmp6_cb,
              WifiLogCallback log_cb,
              void* user);

    void apply_config(const WifiConfig& cfg, uint64_t now_us);
    const WifiConfig& config() const { return cfg_; }

    // Cooperative poll called from Core 0 main loop.
    void poll(uint64_t now_us);

    // Send a translated IPv4 packet out the Wi-Fi STA netif (called by DslamNet::wan_tx_fn_).
    bool tx_ipv4(const uint8_t* ip_pkt, size_t len, uint32_t next_hop_ip);

    // Send an IPv6 packet out the Wi-Fi STA netif (called by DslamNet::wan_tx_ipv6_fn_).
    bool tx_ipv6(const uint8_t* ipv6_pkt, size_t len, const ipv6::Ipv6Addr& next_hop);

    // Add or remove a multicast Ethernet MAC on the CYW43 STA hardware filter (for NDP Proxy).
    bool update_mcast_filter(const uint8_t mac[6], bool add);

    // Send an ICMP Echo Request from Master CLI (either over Wi-Fi WAN or to PPPoE peer).
    bool send_icmp_echo(uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us);

    // Send an ICMPv6 Echo Request from Master CLI (either over Wi-Fi WAN or to PPPoE peer).
    bool send_icmp6_echo(const ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq, uint64_t now_us);

    WifiStatus status() const;
    void clear_counters();

    // Called from lwIP's LWIP_HOOK_IP4_INPUT / LWIP_HOOK_IP6_INPUT on Core 0.
    int handle_lwip_ip4_input(void* pbuf_ptr, void* netif_ptr);
    int handle_lwip_ip6_input(void* pbuf_ptr, void* netif_ptr);

private:
    void start_connect(uint64_t now_us);
    void disconnect(uint64_t now_us);
    void log_event(const char* fmt, ...);
    bool check_local_icmp_reply(const uint8_t* ip_pkt, size_t len, uint64_t now_us);
    bool check_local_icmp6_reply(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us);
    void snoop_wan_ra(const uint8_t* ipv6_pkt, size_t len);
    void push_wan_state();

    dslam::DslamNet* dslam_net_ = nullptr;
    IcmpReplyCallback icmp_cb_ = nullptr;
    Icmp6ReplyCallback icmp6_cb_ = nullptr;
    WifiLogCallback log_cb_ = nullptr;
    void* user_ = nullptr;

    bool hw_ready_ = false;
    WifiConfig cfg_{};
    WifiStatus st_{};

    // Snooped from upstream Wi-Fi Router Advertisements (RA).
    ipv6::Ipv6Addr ra_prefix_{};
    ipv6::Ipv6Addr ra_gateway_{};
    ipv6::Ipv6Addr ra_dns1_{};
    ipv6::Ipv6Addr ra_dns2_{};

    bool connecting_ = false;
    uint64_t next_retry_us_ = 0;
    uint64_t last_status_poll_us_ = 0;
    uint64_t last_rssi_poll_us_ = 0;
    uint16_t local_ip_id_ = 1;

    uint8_t rx_lin_buf_[1536] = {};
};

} // namespace spldsl::pico

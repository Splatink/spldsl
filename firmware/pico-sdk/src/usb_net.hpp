#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl {

// IPv4/DHCP configuration applied to the USB CDC-NCM Ethernet interface.
// Addresses are stored in host byte order (e.g. 10.77.0.1 == 0x0A4D0001u).
struct NetConfig {
    uint32_t ip_addr = 0;
    uint32_t netmask = 0xFFFFFF00u;
    uint32_t gateway = 0; // 0 = omitted from DHCP Option 3
    bool dhcp_enabled = true;
    bool admin_up = true;

    static NetConfig default_for_role(NodeRole role) {
        NetConfig cfg;
        cfg.netmask = 0xFFFFFF00u; // /24
        cfg.gateway = 0;
        cfg.dhcp_enabled = true;
        cfg.admin_up = true;
        cfg.ip_addr = (role == NodeRole::Slave) ? 0x0A4D0002u : 0x0A4D0001u; // 10.77.0.2 / 10.77.0.1
        return cfg;
    }

    bool operator==(const NetConfig& other) const {
        return ip_addr == other.ip_addr &&
               netmask == other.netmask &&
               gateway == other.gateway &&
               dhcp_enabled == other.dhcp_enabled &&
               admin_up == other.admin_up;
    }

    bool operator!=(const NetConfig& other) const {
        return !(*this == other);
    }
};

// Parse dotted-quad IPv4 string ("10.77.0.1") into host byte order.
bool parse_ipv4(const char* str, uint32_t& out);

// Parse CIDR prefix ("24" or "/24") in range [1..30] into a contiguous netmask.
bool parse_cidr_prefix(const char* str, uint32_t& out_mask);

// Return true if mask is a valid contiguous subnet mask with at least 2 host bits (/1../30).
bool is_valid_netmask(uint32_t mask);

// Count leading 1-bits in a contiguous subnet mask (e.g. 0xFFFFFF00 -> 24).
uint8_t netmask_to_prefix_len(uint32_t mask);

// Format host-byte-order IPv4 address as dotted-quad string.
void format_ipv4(uint32_t ip, char* out, size_t out_len);

// Compute a valid DHCP server identifier IP in the same subnet that differs from client_ip.
uint32_t dhcp_server_ip(uint32_t client_ip, uint32_t netmask);

// Platform-independent USB Ethernet filter and minimal RFC 2131 DHCPv4 server.
// Runs entirely with caller-provided buffers (zero heap allocation).
class UsbNetEngine {
public:
    enum class RxAction : uint8_t {
        ForwardToDsl = 0,
        ReplyToUsb = 1,
        Drop = 2,
    };

    UsbNetEngine() = default;

    void set_config(const NetConfig& cfg);
    const NetConfig& config() const { return cfg_; }

    void set_device_mac(const uint8_t mac[6]);
    const uint8_t* device_mac() const { return device_mac_; }

    // Inspect an Ethernet II frame arriving from USB (host OS -> Pico).
    // Returns ReplyToUsb with a populated DHCP reply in reply_buf when handled locally.
    RxAction handle_usb_rx(const uint8_t* frame, size_t len,
                           uint8_t* reply_buf, size_t reply_cap, size_t& reply_len);

    // Filter an Ethernet II frame arriving from the copper DSL link (peer -> host OS).
    // Drops remote DHCP server responses (UDP 67 -> 68) while local DHCP server is active.
    bool should_forward_dsl_rx(const uint8_t* frame, size_t len) const;

    bool lease_active() const { return lease_active_; }
    uint32_t leased_ip() const { return leased_ip_; }
    const uint8_t* leased_mac() const { return leased_mac_; }

    uint32_t dhcp_offers() const { return dhcp_offers_; }
    uint32_t dhcp_acks() const { return dhcp_acks_; }
    uint32_t dhcp_naks() const { return dhcp_naks_; }

private:
    static constexpr uint8_t kDhcpDiscover = 1;
    static constexpr uint8_t kDhcpOffer    = 2;
    static constexpr uint8_t kDhcpRequest  = 3;
    static constexpr uint8_t kDhcpAck      = 5;
    static constexpr uint8_t kDhcpNak      = 6;
    static constexpr uint8_t kDhcpRelease  = 7;
    static constexpr uint8_t kDhcpInform   = 8;

    NetConfig cfg_ = {};
    uint8_t device_mac_[6] = {0x02, 0x53, 0x50, 0x00, 0x00, 0x01};
    bool lease_active_ = false;
    uint32_t leased_ip_ = 0;
    uint8_t leased_mac_[6] = {};
    uint32_t dhcp_offers_ = 0;
    uint32_t dhcp_acks_ = 0;
    uint32_t dhcp_naks_ = 0;
};

} // namespace spldsl

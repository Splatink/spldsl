#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace spldsl::ipv6 {

struct Ipv6Addr {
    uint8_t b[16] = {};

    bool operator==(const Ipv6Addr& o) const {
        return std::memcmp(b, o.b, 16) == 0;
    }
    bool operator!=(const Ipv6Addr& o) const {
        return !(*this == o);
    }
    bool is_zero() const {
        for (uint8_t v : b) {
            if (v != 0) return false;
        }
        return true;
    }
    bool is_multicast() const {
        return b[0] == 0xFFu;
    }
    bool is_link_local() const {
        return b[0] == 0xFEu && (b[1] & 0xC0u) == 0x80u;
    }
    bool is_ula() const {
        return (b[0] & 0xFEu) == 0xFCu;
    }
    bool is_global_unicast() const {
        return (b[0] & 0xE0u) == 0x20u; // 2000::/3
    }
    bool is_loopback() const {
        for (int i = 0; i < 15; ++i) {
            if (b[i] != 0) return false;
        }
        return b[15] == 1u;
    }
    bool same_prefix64(const Ipv6Addr& o) const {
        return std::memcmp(b, o.b, 8) == 0;
    }
    bool has_zero_iid() const {
        for (int i = 8; i < 16; ++i) {
            if (b[i] != 0) return false;
        }
        return true;
    }
    Ipv6Addr prefix64() const {
        Ipv6Addr p{};
        std::memcpy(p.b, b, 8);
        return p;
    }
};

enum class Ipv6Mode : uint8_t {
    Disabled = 0,
    NdpProxy = 1,
    Nat66    = 2,
    UlaOnly  = 3,
};

inline const char* ipv6_mode_name(Ipv6Mode mode) {
    switch (mode) {
        case Ipv6Mode::Disabled: return "disabled";
        case Ipv6Mode::NdpProxy: return "ndp-proxy";
        case Ipv6Mode::Nat66:    return "nat66";
        case Ipv6Mode::UlaOnly:  return "ula-only";
    }
    return "unknown";
}

// Well-known IPv6 constants.
inline constexpr Ipv6Addr kDefaultUlaPrefix = {{
    0xFD, 0x53, 0x50, 0x4C, 0x44, 0x53, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
}};

inline constexpr Ipv6Addr kAllNodesLinkLocal = {{
    0xFF, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01
}};

inline constexpr Ipv6Addr kAllRoutersLinkLocal = {{
    0xFF, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02
}};

inline constexpr Ipv6Addr kAllDhcpRelayServers = {{
    0xFF, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02
}};

inline constexpr Ipv6Addr kFallbackDns6Primary = {{
    0x26, 0x06, 0x47, 0x00, 0x47, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x11
}};

inline constexpr Ipv6Addr kFallbackDns6Secondary = {{
    0x20, 0x01, 0x48, 0x60, 0x48, 0x60, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x88, 0x88
}};

// IPv6 Next-Header / ICMPv6 / DHCPv6 protocol constants.
static constexpr uint8_t kNextHdrTcp    = 6;
static constexpr uint8_t kNextHdrUdp    = 17;
static constexpr uint8_t kNextHdrIcmp6  = 58;

static constexpr uint8_t kIcmp6DestUnreach   = 1;
static constexpr uint8_t kIcmp6PacketTooBig  = 2;
static constexpr uint8_t kIcmp6TimeExceeded  = 3;
static constexpr uint8_t kIcmp6EchoRequest   = 128;
static constexpr uint8_t kIcmp6EchoReply     = 129;
static constexpr uint8_t kIcmp6RouterSolicit = 133;
static constexpr uint8_t kIcmp6RouterAdvert  = 134;
static constexpr uint8_t kIcmp6NeighborSolicit = 135;
static constexpr uint8_t kIcmp6NeighborAdvert  = 136;

static constexpr uint16_t kDhcp6ClientPort = 546;
static constexpr uint16_t kDhcp6ServerPort = 547;
static constexpr uint8_t  kDhcp6Solicit    = 1;
static constexpr uint8_t  kDhcp6Advertise  = 2;
static constexpr uint8_t  kDhcp6Request    = 3;
static constexpr uint8_t  kDhcp6Renew      = 5;
static constexpr uint8_t  kDhcp6Rebind     = 6;
static constexpr uint8_t  kDhcp6Reply      = 7;
static constexpr uint8_t  kDhcp6Release    = 8;
static constexpr uint8_t  kDhcp6InfoReq    = 11;

static constexpr uint16_t kDhcp6OptClientId    = 1;
static constexpr uint16_t kDhcp6OptServerId    = 2;
static constexpr uint16_t kDhcp6OptOro         = 6;
static constexpr uint16_t kDhcp6OptElapsed     = 8;
static constexpr uint16_t kDhcp6OptStatusCode  = 13;
static constexpr uint16_t kDhcp6OptRapidCommit = 14;
static constexpr uint16_t kDhcp6OptDnsServers  = 23;
static constexpr uint16_t kDhcp6OptIaPd        = 25;
static constexpr uint16_t kDhcp6OptIaPrefix    = 26;

static constexpr uint16_t kEthTypeIpv6 = 0x86DDu;
static constexpr size_t   kIpv6HdrLen  = 40;
static constexpr uint16_t kIpv6MinMtu  = 1280;

// RFC 5952 canonical IPv6 formatting (e.g. "2001:db8::1").
void format_ipv6(const Ipv6Addr& addr, char* out, size_t out_len);

// Parse IPv6 literal (compressed or expanded). Returns false on malformed input.
bool parse_ipv6(const char* str, Ipv6Addr& out);

// Parse IPv6 /64 prefix literal (e.g. "fd53:504c:4453:1::/64").
// Requires explicit "/64", zero host bits, and unicast (non-multicast, non-link-local, non-zero).
bool parse_ipv6_prefix64(const char* str, Ipv6Addr& out_prefix);

// Derive modified EUI-64 Interface Identifier from a 48-bit MAC address.
void make_eui64_iid(const uint8_t mac[6], uint8_t out_iid[8]);

// Construct fe80::<iid>.
Ipv6Addr make_link_local(const uint8_t iid[8]);

// Construct <prefix64>:<iid>.
Ipv6Addr make_prefix64_addr(const Ipv6Addr& prefix, const uint8_t iid[8]);

// Construct <prefix64>::1.
Ipv6Addr make_prefix64_host1(const Ipv6Addr& prefix);

// Construct solicited-node multicast ff02::1:ffXX:XXXX for target address.
Ipv6Addr make_solicited_node_mcast(const Ipv6Addr& target);

// Construct Ethernet multicast MAC 33:33:xx:xx:xx:xx from an IPv6 multicast address.
void make_mcast_mac(const Ipv6Addr& mcast, uint8_t out_mac[6]);

// Compute RFC 8200 upper-layer checksum (TCP, UDP, ICMPv6) with IPv6 pseudo-header.
uint16_t ipv6_upper_checksum(const uint8_t src[16], const uint8_t dst[16],
                             uint8_t next_hdr, const uint8_t* payload, size_t payload_len);

// Incremental RFC 1624 checksum updates for NAT66 / MSS clamping.
uint16_t ipv6_csum_update_u16(uint16_t old_csum, uint16_t old_val, uint16_t new_val);
uint16_t ipv6_csum_update_addr(uint16_t old_csum, const uint8_t old_addr[16], const uint8_t new_addr[16]);

// Clamp TCP SYN MSS option in an IPv6 packet (no extension headers) and incrementally update TCP checksum.
// Returns true if MSS was clamped.
bool ipv6_clamp_tcp_mss(uint8_t* ipv6_pkt, size_t len, uint16_t max_mss);

} // namespace spldsl::ipv6

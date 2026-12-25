#include "usb_net.hpp"

#include <cstdio>
#include <cstring>

namespace spldsl {

namespace {

constexpr uint16_t kEtherTypeIpv4 = 0x0800u;
constexpr uint8_t kIpProtoUdp = 17u;
constexpr uint16_t kDhcpServerPort = 67u;
constexpr uint16_t kDhcpClientPort = 68u;
constexpr uint32_t kDhcpMagicCookie = 0x63825363u;
constexpr uint32_t kDhcpLeaseSeconds = 120u;

constexpr size_t kEthHdrLen = 14;
constexpr size_t kIpv4HdrLen = 20;
constexpr size_t kUdpHdrLen = 8;
constexpr size_t kBootpFixedLen = 236;
constexpr size_t kMinDhcpLen = kEthHdrLen + kIpv4HdrLen + kUdpHdrLen + kBootpFixedLen + 4;

uint16_t read_u16_be(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

uint32_t read_u32_be(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

void write_u16_be(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

void write_u32_be(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

uint32_t checksum_add(uint32_t sum, const uint8_t* data, size_t len) {
    size_t i = 0;
    while (i + 1 < len) {
        sum += static_cast<uint32_t>((static_cast<uint16_t>(data[i]) << 8) | data[i + 1]);
        i += 2;
    }
    if (i < len) {
        sum += static_cast<uint32_t>(data[i]) << 8;
    }
    return sum;
}

uint16_t checksum_finish(uint32_t sum) {
    while (sum >> 16) {
        sum = (sum & 0xFFFFu) + (sum >> 16);
    }
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t ipv4_header_checksum(const uint8_t* ip_hdr, size_t ihl) {
    return checksum_finish(checksum_add(0, ip_hdr, ihl));
}

uint16_t udp_checksum(uint32_t src_ip, uint32_t dst_ip, const uint8_t* udp, size_t udp_len) {
    uint8_t pseudo[12];
    write_u32_be(pseudo + 0, src_ip);
    write_u32_be(pseudo + 4, dst_ip);
    pseudo[8] = 0;
    pseudo[9] = kIpProtoUdp;
    write_u16_be(pseudo + 10, static_cast<uint16_t>(udp_len));
    uint32_t sum = checksum_add(0, pseudo, sizeof(pseudo));
    sum = checksum_add(sum, udp, udp_len);
    uint16_t csum = checksum_finish(sum);
    return (csum == 0) ? 0xFFFFu : csum;
}

bool parse_ipv4_udp(const uint8_t* frame, size_t len,
                    size_t& out_ip_off, size_t& out_ihl,
                    size_t& out_udp_off, uint16_t& out_src_port, uint16_t& out_dst_port,
                    size_t& out_payload_off, size_t& out_payload_len) {
    if (!frame || len < kEthHdrLen + kIpv4HdrLen + kUdpHdrLen) return false;
    if (read_u16_be(frame + 12) != kEtherTypeIpv4) return false;

    const size_t ip_off = kEthHdrLen;
    const uint8_t ver_ihl = frame[ip_off];
    if ((ver_ihl >> 4) != 4u) return false;
    const size_t ihl = static_cast<size_t>(ver_ihl & 0x0Fu) * 4u;
    if (ihl < kIpv4HdrLen || ip_off + ihl + kUdpHdrLen > len) return false;
    if (frame[ip_off + 9] != kIpProtoUdp) return false;

    const uint16_t total_len = read_u16_be(frame + ip_off + 2);
    if (total_len < ihl + kUdpHdrLen || ip_off + total_len > len) return false;

    const size_t udp_off = ip_off + ihl;
    const uint16_t src_port = read_u16_be(frame + udp_off);
    const uint16_t dst_port = read_u16_be(frame + udp_off + 2);
    const uint16_t udp_len = read_u16_be(frame + udp_off + 4);
    if (udp_len < kUdpHdrLen || ihl + udp_len > total_len) return false;

    out_ip_off = ip_off;
    out_ihl = ihl;
    out_udp_off = udp_off;
    out_src_port = src_port;
    out_dst_port = dst_port;
    out_payload_off = udp_off + kUdpHdrLen;
    out_payload_len = udp_len - kUdpHdrLen;
    return true;
}

} // namespace

bool parse_ipv4(const char* str, uint32_t& out) {
    if (!str || !str[0]) return false;
    uint32_t parts[4] = {};
    const char* p = str;
    for (int i = 0; i < 4; ++i) {
        if (*p < '0' || *p > '9') return false;
        uint32_t val = 0;
        int digits = 0;
        while (*p >= '0' && *p <= '9') {
            val = val * 10u + static_cast<uint32_t>(*p - '0');
            if (val > 255u) return false;
            ++digits;
            ++p;
        }
        if (digits == 0) return false;
        parts[i] = val;
        if (i < 3) {
            if (*p != '.') return false;
            ++p;
        }
    }
    if (*p != '\0') return false;
    out = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3];
    return true;
}

bool parse_cidr_prefix(const char* str, uint32_t& out_mask) {
    if (!str || !str[0]) return false;
    if (*str == '/') ++str;
    if (*str < '0' || *str > '9') return false;
    uint32_t prefix = 0;
    while (*str >= '0' && *str <= '9') {
        prefix = prefix * 10u + static_cast<uint32_t>(*str - '0');
        if (prefix > 32u) return false;
        ++str;
    }
    if (*str != '\0' || prefix < 1u || prefix > 30u) return false;
    out_mask = 0xFFFFFFFFu << (32u - prefix);
    return true;
}

bool is_valid_netmask(uint32_t mask) {
    if (mask == 0 || mask == 0xFFFFFFFFu || mask == 0xFFFFFFFEu) return false;
    uint32_t inv = ~mask;
    return (inv & (inv + 1u)) == 0u;
}

uint8_t netmask_to_prefix_len(uint32_t mask) {
    uint8_t bits = 0;
    while (mask & 0x80000000u) {
        ++bits;
        mask <<= 1;
    }
    return bits;
}

void format_ipv4(uint32_t ip, char* out, size_t out_len) {
    if (!out || out_len == 0) return;
    std::snprintf(out, out_len, "%u.%u.%u.%u",
                  static_cast<unsigned>((ip >> 24) & 0xFFu),
                  static_cast<unsigned>((ip >> 16) & 0xFFu),
                  static_cast<unsigned>((ip >> 8) & 0xFFu),
                  static_cast<unsigned>(ip & 0xFFu));
}

uint32_t dhcp_server_ip(uint32_t client_ip, uint32_t netmask) {
    uint32_t net = client_ip & netmask;
    uint32_t bcast = net | ~netmask;
    uint32_t cand = bcast - 1u; // e.g. 10.77.0.254 for /24
    if (cand == client_ip || cand == net || cand == bcast) {
        cand = net + 1u;
    }
    if (cand == client_ip || cand == net || cand == bcast) {
        cand = net + 2u;
    }
    return cand;
}

void UsbNetEngine::set_config(const NetConfig& cfg) {
    if (cfg.ip_addr != cfg_.ip_addr || cfg.netmask != cfg_.netmask ||
        !cfg.dhcp_enabled || !cfg.admin_up) {
        lease_active_ = false;
        leased_ip_ = 0;
        std::memset(leased_mac_, 0, sizeof(leased_mac_));
    }
    cfg_ = cfg;
}

void UsbNetEngine::set_device_mac(const uint8_t mac[6]) {
    if (!mac) return;
    std::memcpy(device_mac_, mac, 6);
}

UsbNetEngine::RxAction UsbNetEngine::handle_usb_rx(const uint8_t* frame, size_t len,
                                                   uint8_t* reply_buf, size_t reply_cap,
                                                   size_t& reply_len) {
    reply_len = 0;
    if (!frame || len < kEthHdrLen || !cfg_.admin_up) return RxAction::Drop;

    if (!cfg_.dhcp_enabled || cfg_.ip_addr == 0 || !is_valid_netmask(cfg_.netmask)) {
        return RxAction::ForwardToDsl;
    }

    size_t ip_off = 0, ihl = 0, udp_off = 0, bootp_off = 0, bootp_len = 0;
    uint16_t src_port = 0, dst_port = 0;
    if (!parse_ipv4_udp(frame, len, ip_off, ihl, udp_off, src_port, dst_port, bootp_off, bootp_len)) {
        return RxAction::ForwardToDsl;
    }
    if (dst_port != kDhcpServerPort || src_port != kDhcpClientPort) {
        return RxAction::ForwardToDsl;
    }
    if (bootp_len < kBootpFixedLen + 4) {
        return RxAction::Drop;
    }

    const uint8_t* bootp = frame + bootp_off;
    if (bootp[0] != 1u) { // BOOTREQUEST
        return RxAction::Drop;
    }
    if (read_u32_be(bootp + kBootpFixedLen) != kDhcpMagicCookie) {
        return RxAction::Drop;
    }

    // Parse relevant DHCP options from request.
    uint8_t msg_type = 0;
    uint32_t requested_ip = 0;
    bool has_requested_ip = false;
    size_t opt_off = kBootpFixedLen + 4;
    while (opt_off < bootp_len) {
        uint8_t code = bootp[opt_off++];
        if (code == 0u) continue;     // Pad
        if (code == 255u) break;      // End
        if (opt_off >= bootp_len) break;
        uint8_t opt_len = bootp[opt_off++];
        if (opt_off + opt_len > bootp_len) break;
        if (code == 53u && opt_len == 1u) {
            msg_type = bootp[opt_off];
        } else if (code == 50u && opt_len == 4u) {
            requested_ip = read_u32_be(bootp + opt_off);
            has_requested_ip = true;
        }
        opt_off += opt_len;
    }

    const uint32_t ciaddr = read_u32_be(bootp + 12);
    const uint16_t flags = read_u16_be(bootp + 10);
    const bool broadcast_flag = (flags & 0x8000u) != 0;
    uint8_t chaddr[16] = {};
    std::memcpy(chaddr, bootp + 28, 16);

    uint8_t reply_type = 0;
    uint32_t yiaddr = 0;
    const uint32_t server_ip = dhcp_server_ip(cfg_.ip_addr, cfg_.netmask);

    if (msg_type == kDhcpDiscover) {
        reply_type = kDhcpOffer;
        yiaddr = cfg_.ip_addr;
        ++dhcp_offers_;
    } else if (msg_type == kDhcpRequest) {
        uint32_t req = has_requested_ip ? requested_ip : ciaddr;
        if (req == 0 || req == cfg_.ip_addr) {
            reply_type = kDhcpAck;
            yiaddr = cfg_.ip_addr;
            lease_active_ = true;
            leased_ip_ = cfg_.ip_addr;
            std::memcpy(leased_mac_, chaddr, 6);
            ++dhcp_acks_;
        } else {
            reply_type = kDhcpNak;
            yiaddr = 0;
            ++dhcp_naks_;
        }
    } else if (msg_type == kDhcpInform) {
        reply_type = kDhcpAck;
        yiaddr = 0;
        ++dhcp_acks_;
    } else if (msg_type == kDhcpRelease) {
        if (lease_active_ && std::memcmp(leased_mac_, chaddr, 6) == 0) {
            lease_active_ = false;
            leased_ip_ = 0;
            std::memset(leased_mac_, 0, sizeof(leased_mac_));
        }
        return RxAction::Drop;
    } else {
        return RxAction::Drop;
    }

    if (!reply_buf || reply_cap < kMinDhcpLen + 64) {
        return RxAction::Drop;
    }

    std::memset(reply_buf, 0, kMinDhcpLen + 64);

    // Ethernet II header
    if (broadcast_flag || reply_type == kDhcpNak) {
        std::memset(reply_buf + 0, 0xFF, 6);
    } else {
        std::memcpy(reply_buf + 0, frame + 6, 6);
    }
    std::memcpy(reply_buf + 6, device_mac_, 6);
    write_u16_be(reply_buf + 12, kEtherTypeIpv4);

    // BOOTP payload
    uint8_t* rbootp = reply_buf + kEthHdrLen + kIpv4HdrLen + kUdpHdrLen;
    rbootp[0] = 2u; // BOOTREPLY
    rbootp[1] = 1u; // Ethernet
    rbootp[2] = 6u; // MAC length
    rbootp[3] = 0u; // hops
    std::memcpy(rbootp + 4, bootp + 4, 4);   // xid
    write_u16_be(rbootp + 8, 0);             // secs
    write_u16_be(rbootp + 10, flags);        // flags
    if (msg_type == kDhcpInform) {
        write_u32_be(rbootp + 12, ciaddr);
    }
    write_u32_be(rbootp + 16, yiaddr);       // yiaddr
    write_u32_be(rbootp + 20, (reply_type == kDhcpNak) ? 0u : server_ip); // siaddr
    std::memcpy(rbootp + 28, chaddr, 16);    // chaddr
    write_u32_be(rbootp + kBootpFixedLen, kDhcpMagicCookie);

    size_t roff = kBootpFixedLen + 4;
    // Option 53: DHCP Message Type
    rbootp[roff++] = 53u;
    rbootp[roff++] = 1u;
    rbootp[roff++] = reply_type;
    // Option 54: Server Identifier
    rbootp[roff++] = 54u;
    rbootp[roff++] = 4u;
    write_u32_be(rbootp + roff, server_ip);
    roff += 4;

    if (reply_type != kDhcpNak) {
        // Option 1: Subnet Mask
        rbootp[roff++] = 1u;
        rbootp[roff++] = 4u;
        write_u32_be(rbootp + roff, cfg_.netmask);
        roff += 4;

        // Option 3: Router (only when explicitly configured)
        if (cfg_.gateway != 0) {
            rbootp[roff++] = 3u;
            rbootp[roff++] = 4u;
            write_u32_be(rbootp + roff, cfg_.gateway);
            roff += 4;
        }

        if (msg_type != kDhcpInform) {
            // Option 51: IP Address Lease Time
            rbootp[roff++] = 51u;
            rbootp[roff++] = 4u;
            write_u32_be(rbootp + roff, kDhcpLeaseSeconds);
            roff += 4;
            // Option 58: Renewal Time (T1 = 60s)
            rbootp[roff++] = 58u;
            rbootp[roff++] = 4u;
            write_u32_be(rbootp + roff, kDhcpLeaseSeconds / 2u);
            roff += 4;
            // Option 59: Rebinding Time (T2 = 105s)
            rbootp[roff++] = 59u;
            rbootp[roff++] = 4u;
            write_u32_be(rbootp + roff, (kDhcpLeaseSeconds * 7u) / 8u);
            roff += 4;
        }
    }
    // Option 255: End
    rbootp[roff++] = 255u;

    // Pad BOOTP payload to 300 bytes minimum if needed for strict clients.
    if (roff < 300u) roff = 300u;

    const uint16_t udp_len = static_cast<uint16_t>(kUdpHdrLen + roff);
    const uint16_t ip_total_len = static_cast<uint16_t>(kIpv4HdrLen + udp_len);
    const uint32_t dst_ip = (broadcast_flag || reply_type == kDhcpNak || ciaddr == 0)
                                ? 0xFFFFFFFFu
                                : ciaddr;

    // IPv4 header
    uint8_t* rip = reply_buf + kEthHdrLen;
    rip[0] = 0x45u;
    rip[1] = 0x00u;
    write_u16_be(rip + 2, ip_total_len);
    write_u16_be(rip + 4, 0u);
    write_u16_be(rip + 6, 0x4000u); // DF
    rip[8] = 64u;                   // TTL
    rip[9] = kIpProtoUdp;
    write_u16_be(rip + 10, 0u);
    write_u32_be(rip + 12, server_ip);
    write_u32_be(rip + 16, dst_ip);
    write_u16_be(rip + 10, ipv4_header_checksum(rip, kIpv4HdrLen));

    // UDP header
    uint8_t* rudp = reply_buf + kEthHdrLen + kIpv4HdrLen;
    write_u16_be(rudp + 0, kDhcpServerPort);
    write_u16_be(rudp + 2, kDhcpClientPort);
    write_u16_be(rudp + 4, udp_len);
    write_u16_be(rudp + 6, 0u);
    write_u16_be(rudp + 6, udp_checksum(server_ip, dst_ip, rudp, udp_len));

    reply_len = kEthHdrLen + ip_total_len;
    return RxAction::ReplyToUsb;
}

bool UsbNetEngine::should_forward_dsl_rx(const uint8_t* frame, size_t len) const {
    if (!cfg_.admin_up) return false;
    if (!cfg_.dhcp_enabled) return true;
    size_t ip_off = 0, ihl = 0, udp_off = 0, payload_off = 0, payload_len = 0;
    uint16_t src_port = 0, dst_port = 0;
    if (!parse_ipv4_udp(frame, len, ip_off, ihl, udp_off, src_port, dst_port, payload_off, payload_len)) {
        return true;
    }
    // Block peer DHCP server replies from leaking across the copper bridge.
    if (src_port == kDhcpServerPort && dst_port == kDhcpClientPort) {
        return false;
    }
    return true;
}

} // namespace spldsl

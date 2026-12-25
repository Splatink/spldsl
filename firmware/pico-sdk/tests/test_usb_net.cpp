#include "usb_net.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace spldsl;

namespace {

void put_u16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

uint32_t get_u32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

std::vector<uint8_t> build_dhcp_client_pkt(const uint8_t mac[6], uint8_t msg_type,
                                           uint32_t req_ip = 0, uint32_t xid = 0x12345678u) {
    std::vector<uint8_t> pkt(14 + 20 + 8 + 300, 0);
    // Ethernet broadcast
    std::memset(pkt.data() + 0, 0xFF, 6);
    std::memcpy(pkt.data() + 6, mac, 6);
    put_u16(pkt.data() + 12, 0x0800u);

    // IPv4 header
    uint8_t* ip = pkt.data() + 14;
    ip[0] = 0x45;
    put_u16(ip + 2, static_cast<uint16_t>(20 + 8 + 300));
    ip[9] = 17; // UDP
    put_u32(ip + 16, 0xFFFFFFFFu);

    // UDP header
    uint8_t* udp = ip + 20;
    put_u16(udp + 0, 68);
    put_u16(udp + 2, 67);
    put_u16(udp + 4, static_cast<uint16_t>(8 + 300));

    // BOOTP request
    uint8_t* bootp = udp + 8;
    bootp[0] = 1; // BOOTREQUEST
    bootp[1] = 1;
    bootp[2] = 6;
    put_u32(bootp + 4, xid);
    put_u16(bootp + 10, 0x8000u); // Broadcast flag
    std::memcpy(bootp + 28, mac, 6);
    put_u32(bootp + 236, 0x63825363u);

    size_t off = 240;
    bootp[off++] = 53;
    bootp[off++] = 1;
    bootp[off++] = msg_type;
    if (req_ip != 0) {
        bootp[off++] = 50;
        bootp[off++] = 4;
        put_u32(bootp + off, req_ip);
        off += 4;
    }
    bootp[off++] = 255;
    return pkt;
}

uint8_t find_dhcp_option_u8(const uint8_t* reply, size_t len, uint8_t code) {
    size_t off = 14 + 20 + 8 + 240;
    while (off < len) {
        uint8_t c = reply[off++];
        if (c == 0) continue;
        if (c == 255) break;
        uint8_t l = reply[off++];
        if (c == code && l == 1) return reply[off];
        off += l;
    }
    return 0;
}

bool has_dhcp_option(const uint8_t* reply, size_t len, uint8_t code) {
    size_t off = 14 + 20 + 8 + 240;
    while (off < len) {
        uint8_t c = reply[off++];
        if (c == 0) continue;
        if (c == 255) break;
        uint8_t l = reply[off++];
        if (c == code) return true;
        off += l;
    }
    return false;
}

void test_ipv4_helpers() {
    uint32_t ip = 0, mask = 0;
    assert(parse_ipv4("10.77.0.1", ip) && ip == 0x0A4D0001u);
    assert(!parse_ipv4("256.0.0.1", ip));
    assert(!parse_ipv4("10.0.0", ip));
    assert(parse_cidr_prefix("24", mask) && mask == 0xFFFFFF00u);
    assert(parse_cidr_prefix("/30", mask) && mask == 0xFFFFFFFCu);
    assert(!parse_cidr_prefix("31", mask));
    assert(!parse_cidr_prefix("0", mask));
    assert(is_valid_netmask(0xFFFFFF00u));
    assert(!is_valid_netmask(0xFF00FF00u));
    char buf[16];
    format_ipv4(0x0A4D0002u, buf, sizeof(buf));
    assert(std::strcmp(buf, "10.77.0.2") == 0);
    assert(dhcp_server_ip(0x0A4D0001u, 0xFFFFFF00u) != 0x0A4D0001u);
    std::printf("  [PASS] IPv4/CIDR/netmask helpers\n");
}

void test_dhcp_handshake_and_filtering() {
    UsbNetEngine eng;
    uint8_t dev_mac[6] = {0x02, 0x53, 0x50, 0x11, 0x22, 0x33};
    uint8_t host_mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    eng.set_device_mac(dev_mac);
    NetConfig cfg = NetConfig::default_for_role(NodeRole::Master);
    eng.set_config(cfg);

    uint8_t reply[512];
    size_t rlen = 0;

    // DISCOVER -> OFFER
    auto disc = build_dhcp_client_pkt(host_mac, 1);
    assert(eng.handle_usb_rx(disc.data(), disc.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ReplyToUsb);
    assert(rlen >= 14 + 20 + 8 + 300);
    assert(find_dhcp_option_u8(reply, rlen, 53) == 2); // DHCPOFFER
    assert(get_u32(reply + 14 + 20 + 8 + 16) == cfg.ip_addr);
    assert(!has_dhcp_option(reply, rlen, 3)); // No gateway configured
    assert(eng.dhcp_offers() == 1);

    // REQUEST wrong IP -> NAK
    auto req_bad = build_dhcp_client_pkt(host_mac, 3, 0x0A000099u);
    assert(eng.handle_usb_rx(req_bad.data(), req_bad.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ReplyToUsb);
    assert(find_dhcp_option_u8(reply, rlen, 53) == 6); // DHCPNAK
    assert(!eng.lease_active());

    // REQUEST matching IP -> ACK
    auto req_ok = build_dhcp_client_pkt(host_mac, 3, cfg.ip_addr);
    assert(eng.handle_usb_rx(req_ok.data(), req_ok.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ReplyToUsb);
    assert(find_dhcp_option_u8(reply, rlen, 53) == 5); // DHCPACK
    assert(eng.lease_active() && eng.leased_ip() == cfg.ip_addr);
    assert(std::memcmp(eng.leased_mac(), host_mac, 6) == 0);

    // Remote DHCP server reply (67 -> 68) is dropped from DSL RX while local DHCP is enabled.
    assert(!eng.should_forward_dsl_rx(reply, rlen));

    // Gateway option appears when configured.
    cfg.gateway = 0x0A4D00FEu;
    eng.set_config(cfg);
    assert(eng.handle_usb_rx(req_ok.data(), req_ok.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ReplyToUsb);
    assert(has_dhcp_option(reply, rlen, 3));

    // RELEASE clears lease.
    auto rel = build_dhcp_client_pkt(host_mac, 7);
    assert(eng.handle_usb_rx(rel.data(), rel.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::Drop);
    assert(!eng.lease_active());

    // Non-DHCP Ethernet frame (e.g. ARP) forwards straight to DSL.
    uint8_t arp[60] = {};
    std::memset(arp, 0xFF, 6);
    std::memcpy(arp + 6, host_mac, 6);
    put_u16(arp + 12, 0x0806u);
    assert(eng.handle_usb_rx(arp, sizeof(arp), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ForwardToDsl);
    assert(eng.should_forward_dsl_rx(arp, sizeof(arp)));

    // When DHCP is disabled, DISCOVER forwards through the bridge.
    cfg.dhcp_enabled = false;
    eng.set_config(cfg);
    assert(eng.handle_usb_rx(disc.data(), disc.size(), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::ForwardToDsl);
    assert(eng.should_forward_dsl_rx(reply, rlen));

    // When Ethernet0 is administratively shut down, drop both directions and clear lease.
    cfg.dhcp_enabled = true;
    cfg.admin_up = false;
    eng.set_config(cfg);
    assert(!eng.lease_active());
    assert(eng.handle_usb_rx(arp, sizeof(arp), reply, sizeof(reply), rlen) ==
           UsbNetEngine::RxAction::Drop);
    assert(!eng.should_forward_dsl_rx(arp, sizeof(arp)));
    assert(netmask_to_prefix_len(0xFFFFFF00u) == 24);
    assert(netmask_to_prefix_len(0xFFFFFFFCu) == 30);

    std::printf("  [PASS] DHCPv4 server handshake, NAK, gateway, RELEASE & bridge filter\n");
}

} // namespace

int main() {
    std::printf("Running test_usb_net...\n");
    test_ipv4_helpers();
    test_dhcp_handshake_and_filtering();
    std::printf("ALL test_usb_net PASSED!\n");
    return 0;
}

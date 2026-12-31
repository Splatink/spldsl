#include "spldsl/cpe_net.hpp"
#include "spldsl/dslam_net.hpp"
#include "spldsl/mac_tdd.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

using namespace spldsl;
using namespace spldsl::dslam;
using namespace spldsl::cpe;
using namespace spldsl::g992;

namespace {

uint16_t rd16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
uint32_t rd32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
void wr16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}
void wr32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

uint16_t full_csum(const uint8_t* data, size_t len, uint32_t init = 0) {
    uint32_t sum = init;
    size_t i = 0;
    while (i + 1 < len) {
        sum += rd16(data + i);
        i += 2;
    }
    if (i < len) sum += static_cast<uint32_t>(data[i]) << 8;
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t l4_csum(const uint8_t* ip_pkt, size_t total_len) {
    const uint8_t ihl = static_cast<uint8_t>((ip_pkt[0] & 0x0Fu) * 4);
    const uint8_t proto = ip_pkt[9];
    const uint16_t l4_len = static_cast<uint16_t>(total_len - ihl);
    uint32_t pseudo = 0;
    pseudo += rd16(ip_pkt + 12) + rd16(ip_pkt + 14);
    pseudo += rd16(ip_pkt + 16) + rd16(ip_pkt + 18);
    pseudo += proto;
    pseudo += l4_len;
    return full_csum(ip_pkt + ihl, l4_len, pseudo);
}

std::vector<uint8_t> make_eth(const uint8_t dst[6], const uint8_t src[6], uint16_t etype,
                              const std::vector<uint8_t>& pay) {
    std::vector<uint8_t> f(14 + pay.size());
    std::memcpy(f.data(), dst, 6);
    std::memcpy(f.data() + 6, src, 6);
    wr16(f.data() + 12, etype);
    if (!pay.empty()) std::memcpy(f.data() + 14, pay.data(), pay.size());
    return f;
}

std::vector<uint8_t> make_ipv4(uint8_t proto, uint32_t src, uint32_t dst,
                               const std::vector<uint8_t>& l4, uint8_t ttl = 64) {
    std::vector<uint8_t> p(20 + l4.size(), 0);
    p[0] = 0x45;
    wr16(&p[2], static_cast<uint16_t>(p.size()));
    p[8] = ttl;
    p[9] = proto;
    wr32(&p[12], src);
    wr32(&p[16], dst);
    wr16(&p[10], full_csum(p.data(), 20));
    if (!l4.empty()) std::memcpy(&p[20], l4.data(), l4.size());
    return p;
}

std::vector<uint8_t> make_icmp_echo(uint32_t src, uint32_t dst, uint16_t id, uint16_t seq,
                                    uint8_t type = 8, uint8_t ttl = 64) {
    std::vector<uint8_t> icmp(12, 0);
    icmp[0] = type;
    wr16(&icmp[4], id);
    wr16(&icmp[6], seq);
    icmp[8] = 0xDE; icmp[9] = 0xAD; icmp[10] = 0xBE; icmp[11] = 0xEF;
    wr16(&icmp[2], full_csum(icmp.data(), icmp.size()));
    return make_ipv4(1, src, dst, icmp, ttl);
}

std::vector<uint8_t> make_udp(uint32_t src, uint32_t dst, uint16_t sp, uint16_t dp,
                              const std::vector<uint8_t>& body) {
    std::vector<uint8_t> udp(8 + body.size(), 0);
    wr16(&udp[0], sp);
    wr16(&udp[2], dp);
    wr16(&udp[4], static_cast<uint16_t>(udp.size()));
    if (!body.empty()) std::memcpy(&udp[8], body.data(), body.size());
    auto ip = make_ipv4(17, src, dst, udp);
    uint16_t cs = l4_csum(ip.data(), ip.size());
    if (cs == 0) cs = 0xFFFF;
    wr16(&ip[26], cs);
    return ip;
}

std::vector<uint8_t> make_tcp_syn_odd_mss(uint32_t src, uint32_t dst, uint16_t sp, uint16_t dp,
                                          uint16_t mss) {
    // TCP header with NOP + MSS (so MSS value starts at odd offset 23!)
    std::vector<uint8_t> tcp(28, 0);
    wr16(&tcp[0], sp);
    wr16(&tcp[2], dp);
    wr32(&tcp[4], 0x11223344u);
    tcp[12] = 0x70; // 28 bytes
    tcp[13] = 0x02; // SYN
    wr16(&tcp[14], 65535);
    tcp[20] = 1;    // NOP -> shifts MSS option to odd offset!
    tcp[21] = 2;    // MSS kind
    tcp[22] = 4;    // MSS len
    wr16(&tcp[23], mss);
    tcp[25] = 1;    // NOP
    tcp[26] = 1;    // NOP
    tcp[27] = 0;    // EOL
    auto ip = make_ipv4(6, src, dst, tcp);
    wr16(&ip[20 + 16], l4_csum(ip.data(), ip.size()));
    return ip;
}

struct BenchPair {
    DslamNet master;
    CpeNet slave;

    std::deque<std::array<uint8_t, kAtmCellBytes>> m_to_s;
    std::deque<std::array<uint8_t, kAtmCellBytes>> s_to_m;

    struct LanFrame {
        LanPort port;
        std::vector<uint8_t> data;
    };
    std::vector<LanFrame> lan_tx;
    std::vector<std::vector<uint8_t>> wan_tx;
    std::vector<std::string> logs;

    struct IcmpReply {
        uint32_t src_ip;
        uint16_t id;
        uint16_t seq;
    };
    std::vector<IcmpReply> master_icmp;
    std::vector<IcmpReply> slave_icmp;

    static bool on_m_atm(const uint8_t cell[kAtmCellBytes], void* u) {
        auto* b = static_cast<BenchPair*>(u);
        std::array<uint8_t, kAtmCellBytes> a{};
        std::memcpy(a.data(), cell, kAtmCellBytes);
        b->m_to_s.push_back(a);
        return true;
    }
    static bool on_s_atm(const uint8_t cell[kAtmCellBytes], void* u) {
        auto* b = static_cast<BenchPair*>(u);
        std::array<uint8_t, kAtmCellBytes> a{};
        std::memcpy(a.data(), cell, kAtmCellBytes);
        b->s_to_m.push_back(a);
        return true;
    }
    static bool on_wan_tx(const uint8_t* pkt, size_t len, uint32_t /*nh*/, void* u) {
        auto* b = static_cast<BenchPair*>(u);
        b->wan_tx.emplace_back(pkt, pkt + len);
        return true;
    }
    static bool on_lan_tx(LanPort port, const uint8_t* eth, size_t len, void* u) {
        auto* b = static_cast<BenchPair*>(u);
        b->lan_tx.push_back({port, std::vector<uint8_t>(eth, eth + len)});
        return true;
    }
    static void on_log(const char* msg, void* u) {
        static_cast<BenchPair*>(u)->logs.emplace_back(msg);
    }
    static void on_m_icmp(uint32_t src, uint16_t id, uint16_t seq, uint8_t, uint64_t, void* u) {
        static_cast<BenchPair*>(u)->master_icmp.push_back({src, id, seq});
    }
    static void on_s_icmp(uint32_t src, uint16_t id, uint16_t seq, uint8_t, uint64_t, void* u) {
        static_cast<BenchPair*>(u)->slave_icmp.push_back({src, id, seq});
    }

    void setup(const DslamConfig& mcfg = DslamConfig{}, const CpeConfig& scfg = CpeConfig{}) {
        m_to_s.clear(); s_to_m.clear();
        lan_tx.clear(); wan_tx.clear(); logs.clear();
        master_icmp.clear(); slave_icmp.clear();

        master.init(mcfg, on_m_atm, on_wan_tx, on_log, this);
        master.set_local_icmp_reply_cb(on_m_icmp, this);
        WanState ws{};
        ws.up = true;
        ws.ip = 0xC0A80164u;      // 192.168.1.100 (Wi-Fi STA)
        ws.netmask = 0xFFFFFF00u;
        ws.gateway = 0xC0A80101u;
        ws.dns1 = 0x08080808u;    // 8.8.8.8
        ws.dns2 = 0x01010101u;    // 1.1.1.1
        master.set_wan_state(ws);

        slave.init(scfg, on_s_atm, on_lan_tx, on_log, this);
        slave.set_local_icmp_reply_cb(on_s_icmp, this);
    }

    void pump(uint64_t& now_us, int max_rounds = 64) {
        for (int r = 0; r < max_rounds; ++r) {
            bool moved = false;
            while (!s_to_m.empty()) {
                auto c = s_to_m.front();
                s_to_m.pop_front();
                master.on_rx_atm_cell(c.data(), now_us);
                moved = true;
            }
            while (!m_to_s.empty()) {
                auto c = m_to_s.front();
                m_to_s.pop_front();
                slave.on_rx_atm_cell(c.data(), now_us);
                moved = true;
            }
            if (!moved) break;
            now_us += 10000ULL;
        }
    }
};

void test_pppoe_dhcp_dns_napt_e2e() {
    BenchPair b;
    b.setup();
    uint64_t now = 1000000ULL;

    // Bring DSL to Showtime on both sides -> automatic PPPoE dial & negotiation!
    b.master.on_dsl_link_state(true, now);
    b.slave.on_dsl_link_state(true, now);
    b.pump(now);

    auto ms = b.master.stats(now);
    auto ss = b.slave.stats(now);
    assert(ms.ppp_state == PppState::Up);
    assert(ss.ppp_state == PppState::Up);
    assert(ss.wan_ip == kDefaultPeerIp);       // 100.64.0.2
    assert(ss.wan_peer_ip == kDefaultLocalIp); // 100.64.0.1
    assert(ss.wan_dns1 == 0x08080808u);        // 8.8.8.8
    assert(ss.wan_dns2 == 0x01010101u);        // 1.1.1.1
    assert(std::strcmp(ss.ac_name, "SPLDSL-DSLAM") == 0);
    assert(ss.auth_ok == 1);

    // 1. Slave CLI ping -> Master BRAS (100.64.0.1)
    assert(b.slave.send_local_icmp_echo(kDefaultLocalIp, 0x1234, 1, now));
    b.pump(now);
    assert(b.slave_icmp.size() == 1);
    assert(b.slave_icmp[0].src_ip == kDefaultLocalIp && b.slave_icmp[0].id == 0x1234 && b.slave_icmp[0].seq == 1);

    // 2. Master CLI ping -> Slave PPPoE IP (100.64.0.2)
    auto mping = make_icmp_echo(kDefaultLocalIp, kDefaultPeerIp, 0x5678, 2);
    assert(b.master.send_local_ipv4_to_peer(mping.data(), mping.size(), now));
    b.pump(now);
    assert(b.master_icmp.size() == 1);
    assert(b.master_icmp[0].src_ip == kDefaultPeerIp && b.master_icmp[0].id == 0x5678 && b.master_icmp[0].seq == 2);

    // 3. USB client DHCP Discover -> Offer -> Request -> Ack
    const uint8_t usb_mac[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
    const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    auto send_dhcp = [&](LanPort port, const uint8_t mac[6], uint8_t mtype, uint32_t req_ip, const char* host) {
        std::vector<uint8_t> bootp(260, 0);
        bootp[0] = 1; bootp[1] = 1; bootp[2] = 6;
        wr32(&bootp[4], 0xCAFE0001u);
        std::memcpy(&bootp[28], mac, 6);
        bootp[236] = 0x63; bootp[237] = 0x82; bootp[238] = 0x53; bootp[239] = 0x63;
        size_t o = 240;
        bootp[o++] = 53; bootp[o++] = 1; bootp[o++] = mtype;
        if (req_ip) { bootp[o++] = 50; bootp[o++] = 4; wr32(&bootp[o], req_ip); o += 4; }
        if (host) {
            size_t hl = std::strlen(host);
            bootp[o++] = 12; bootp[o++] = static_cast<uint8_t>(hl);
            std::memcpy(&bootp[o], host, hl); o += hl;
        }
        bootp[o++] = 255;
        bootp.resize(o);
        auto ip = make_udp(0, 0xFFFFFFFFu, 68, 67, bootp);
        auto eth = make_eth(bcast, mac, 0x0800, ip);
        b.lan_tx.clear();
        b.slave.on_lan_rx_eth(port, eth.data(), eth.size(), now);
    };

    send_dhcp(LanPort::Usb, usb_mac, 1, 0, "linux-pc");
    assert(b.lan_tx.size() == 1 && b.lan_tx[0].port == LanPort::Usb);
    uint32_t usb_ip = rd32(&b.lan_tx[0].data[14 + 20 + 8 + 16]);
    assert(usb_ip == (kDefaultLanIp & 0xFFFFFF00u) + kDhcpPoolStart); // 192.168.42.100
    send_dhcp(LanPort::Usb, usb_mac, 3, usb_ip, "linux-pc");
    assert(b.lan_tx.size() == 1);
    assert(b.slave.stats(now).dhcp_offers == 1 && b.slave.stats(now).dhcp_acks == 1);

    // 4. Wi-Fi client gets .101 on LanPort::Wifi and ARP responds
    const uint8_t wifi_mac[6] = {0xDE, 0xAD, 0x00, 0x00, 0x00, 0x02};
    send_dhcp(LanPort::Wifi, wifi_mac, 1, 0, "pixel-phone");
    assert(b.lan_tx.size() == 1 && b.lan_tx[0].port == LanPort::Wifi);
    uint32_t wifi_ip = rd32(&b.lan_tx[0].data[14 + 20 + 8 + 16]);
    assert(wifi_ip == usb_ip + 1); // 192.168.42.101
    send_dhcp(LanPort::Wifi, wifi_mac, 3, wifi_ip, "pixel-phone");
    assert(b.lan_tx.size() == 1);

    // ARP request from Wi-Fi client for 192.168.42.1
    std::vector<uint8_t> arp_req(28, 0);
    wr16(&arp_req[0], 1); wr16(&arp_req[2], 0x0800); arp_req[4] = 6; arp_req[5] = 4; wr16(&arp_req[6], 1);
    std::memcpy(&arp_req[8], wifi_mac, 6);
    wr32(&arp_req[14], wifi_ip);
    wr32(&arp_req[24], kDefaultLanIp);
    b.lan_tx.clear();
    auto arp_eth = make_eth(bcast, wifi_mac, 0x0806, arp_req);
    b.slave.on_lan_rx_eth(LanPort::Wifi, arp_eth.data(), arp_eth.size(), now);
    assert(b.lan_tx.size() == 1 && b.lan_tx[0].port == LanPort::Wifi);
    assert(rd16(&b.lan_tx[0].data[12]) == 0x0806 && rd16(&b.lan_tx[0].data[14 + 6]) == 2);

    // 5. Intra-LAN forwarding: USB PC -> Wi-Fi phone
    b.lan_tx.clear();
    auto lan_ping = make_icmp_echo(usb_ip, wifi_ip, 0x3333, 1);
    auto lan_eth = make_eth(b.slave.config().lan_mac, usb_mac, 0x0800, lan_ping);
    b.slave.on_lan_rx_eth(LanPort::Usb, lan_eth.data(), lan_eth.size(), now);
    assert(b.lan_tx.size() == 1 && b.lan_tx[0].port == LanPort::Wifi);
    assert(std::memcmp(b.lan_tx[0].data.data(), wifi_mac, 6) == 0);

    // 6. Transparent DNS proxy: USB PC sends UDP/53 to 192.168.42.1 -> reaches WAN as 8.8.8.8:53 and replies!
    b.wan_tx.clear();
    b.lan_tx.clear();
    auto dns_q = make_udp(usb_ip, kDefaultLanIp, 53001, 53, {0x12, 0x34, 0x01, 0x00, 0x00, 0x01});
    auto dns_eth = make_eth(b.slave.config().lan_mac, usb_mac, 0x0800, dns_q);
    b.slave.on_lan_rx_eth(LanPort::Usb, dns_eth.data(), dns_eth.size(), now);
    b.pump(now);
    assert(b.wan_tx.size() == 1);
    const auto& wan_dns = b.wan_tx[0];
    assert(rd32(&wan_dns[12]) == 0xC0A80164u); // Master WAN IP
    assert(rd32(&wan_dns[16]) == 0x08080808u); // Rewritten to PPPoE DNS1!
    assert(rd16(&wan_dns[22]) == 53);
    assert(l4_csum(wan_dns.data(), wan_dns.size()) == 0); // Valid UDP checksum!
    uint16_t wan_sport = rd16(&wan_dns[20]);

    // Simulate DNS reply from 8.8.8.8:53 -> Master WAN -> Slave PPPoE -> USB PC (with src rewritten to 192.168.42.1!)
    auto dns_rep = make_udp(0x08080808u, 0xC0A80164u, 53, wan_sport, {0x12, 0x34, 0x81, 0x80, 0x00, 0x01});
    assert(b.master.on_wan_rx_ipv4(dns_rep.data(), dns_rep.size(), now));
    b.pump(now);
    assert(b.lan_tx.size() == 1 && b.lan_tx[0].port == LanPort::Usb);
    const uint8_t* rep_ip = b.lan_tx[0].data.data() + 14;
    assert(rd32(rep_ip + 12) == kDefaultLanIp); // Restored to 192.168.42.1!
    assert(rd32(rep_ip + 16) == usb_ip);
    assert(rd16(rep_ip + 22) == 53001);
    assert(full_csum(rep_ip, 20) == 0);
    assert(l4_csum(rep_ip, rd16(rep_ip + 2)) == 0);

    // 7. End-to-end TCP SYN with odd-offset MSS 1460 -> clamped to 1024 B with valid checksum!
    b.wan_tx.clear();
    auto syn = make_tcp_syn_odd_mss(wifi_ip, 0x5DB8D822u, 44444, 443, 1460);
    auto syn_eth = make_eth(b.slave.config().lan_mac, wifi_mac, 0x0800, syn);
    b.slave.on_lan_rx_eth(LanPort::Wifi, syn_eth.data(), syn_eth.size(), now);
    b.pump(now);
    assert(b.wan_tx.size() == 1);
    const auto& wan_syn = b.wan_tx[0];
    assert(rd16(&wan_syn[20 + 23]) == 1024); // MSS clamped to 1024 B at odd offset!
    assert(full_csum(wan_syn.data(), 20) == 0);
    assert(l4_csum(wan_syn.data(), wan_syn.size()) == 0);
    assert(b.slave.stats(now).mss_clamped == 1);

    // 8. Clear PPPoE session on Slave -> sends PADT and automatically redials to Up!
    const uint16_t old_sid = b.slave.stats(now).session_id;
    b.slave.clear_pppoe_session(now);
    b.pump(now);
    assert(b.slave.stats(now).ppp_state == PppState::Up);
    assert(b.slave.stats(now).session_id != old_sid);
    assert(b.master.stats(now).padt_rx >= 1);

    std::printf("  [PASS] Full Master DslamNet <-> Slave CpeNet (PPPoE, DHCP, ARP, DNS proxy, double NAPT, MSS clamp)\n");
}

void test_tdd_and_css_pppoe_transport() {
    auto run_mode = [](PhyMode mode, const char* label) {
        BenchPair b;
        b.setup();

        ModemConfig mc{NodeRole::Master}, sc{NodeRole::Slave};
        mc.phy_mode = mode;
        sc.phy_mode = mode;
        MacTdd m_mac(mc), s_mac(sc);
        if (mode == PhyMode::Css) s_mac.set_phy_mode(PhyMode::Css);

        struct Bridge {
            BenchPair* bp;
            uint64_t* now;
            bool is_master;
        };
        uint64_t now = 1000000ULL;
        Bridge bm{&b, &now, true}, bs{&b, &now, false};

        auto pop_tx = [](uint8_t out[53], void* u) -> bool {
            auto* br = static_cast<Bridge*>(u);
            auto& q = br->is_master ? br->bp->m_to_s : br->bp->s_to_m;
            if (q.empty()) return false;
            std::memcpy(out, q.front().data(), 53);
            q.pop_front();
            return true;
        };
        auto push_rx = [](const uint8_t cell[53], void* u) {
            auto* br = static_cast<Bridge*>(u);
            if (br->is_master) br->bp->master.on_rx_atm_cell(cell, *br->now);
            else br->bp->slave.on_rx_atm_cell(cell, *br->now);
        };
        m_mac.set_raw_atm_callbacks(push_rx, pop_tx, &bm);
        s_mac.set_raw_atm_callbacks(push_rx, pop_tx, &bs);

        float snr[kDmtNumTones] = {};
        for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) snr[k] = 28.0f;
        const float* snr_ptr = (mode == PhyMode::Dmt) ? snr : nullptr;

        const int train_steps = (mode == PhyMode::Dmt) ? (1 + MacTdd::kTrainingSteps + 1) : (1 + MacTdd::kCssTrainingSteps + 1);
        for (int i = 0; i < train_steps; ++i) {
            now += 40000;
            bool bl_m = false, bl_s = false;
            auto mf = m_mac.build_tx_frame(now, bl_m);
            assert(s_mac.on_rx_frame(mf.data(), mf.size(), snr_ptr, now, {}, {}, {}));
            auto sf = s_mac.build_tx_frame(now, bl_s);
            assert(m_mac.on_rx_frame(sf.data(), sf.size(), snr_ptr, now, {}, {}, {}));
        }
        assert(m_mac.link_state() == LinkState::Showtime && s_mac.link_state() == LinkState::Showtime);

        b.master.on_dsl_link_state(true, now);
        b.slave.on_dsl_link_state(true, now);

        // Exchange TDD/CSS bursts until dual-stack PPPoE (IPCP + IPv6CP) reaches Up!
        for (int step = 0; step < 600 && (!b.slave.stats(now).ipcp_up || !b.slave.stats(now).ipv6cp_up); ++step) {
            now += 30000;
            bool bl_m = false, bl_s = false;
            auto mf = m_mac.build_tx_frame(now, bl_m);
            assert(s_mac.on_rx_frame(mf.data(), mf.size(), snr_ptr, now, {}, {}, {}));
            auto sf = s_mac.build_tx_frame(now, bl_s);
            assert(m_mac.on_rx_frame(sf.data(), sf.size(), snr_ptr, now, {}, {}, {}));
            b.master.tick(now);
            b.slave.tick(now);
        }
        assert(b.master.stats(now).ppp_state == PppState::Up);
        assert(b.slave.stats(now).ppp_state == PppState::Up);
        assert(b.slave.stats(now).ipcp_up && b.slave.stats(now).ipv6cp_up);

        // Send ICMP ping from Slave -> Master BRAS over TDD/CSS!
        assert(b.slave.send_local_icmp_echo(kDefaultLocalIp, 0x7777, 1, now));
        for (int step = 0; step < 100 && b.slave_icmp.empty(); ++step) {
            now += 30000;
            bool bl_m = false, bl_s = false;
            auto mf = m_mac.build_tx_frame(now, bl_m);
            assert(s_mac.on_rx_frame(mf.data(), mf.size(), snr_ptr, now, {}, {}, {}));
            auto sf = s_mac.build_tx_frame(now, bl_s);
            assert(m_mac.on_rx_frame(sf.data(), sf.size(), snr_ptr, now, {}, {}, {}));
        }
        assert(b.slave_icmp.size() == 1 && b.slave_icmp[0].src_ip == kDefaultLocalIp);
        std::printf("  [PASS] Full PPPoE + ICMP ping over %s MAC\n", label);
    };

    run_mode(PhyMode::Dmt, "SPLDSL TDD-DMT");
    run_mode(PhyMode::Css, "SPLDSL CSS-SF4");
}

void test_ipv6_e2e_ndp_proxy_and_renumbering() {
    using namespace spldsl::ipv6;
    BenchPair b;
    b.setup();

    struct V6Env {
        std::vector<std::vector<uint8_t>> wan_tx;
        std::vector<std::array<uint8_t, 6>> mcast_added;
        std::vector<Ipv6Addr> slave_icmp6_src;
    } env;

    b.master.set_wan_ipv6_cbs(
        [](const uint8_t* pkt, size_t len, const Ipv6Addr&, void* u) -> bool {
            static_cast<V6Env*>(u)->wan_tx.emplace_back(pkt, pkt + len);
            return true;
        },
        [](const uint8_t mac[6], bool add, void* u) -> bool {
            if (add) {
                std::array<uint8_t, 6> m{};
                std::memcpy(m.data(), mac, 6);
                static_cast<V6Env*>(u)->mcast_added.push_back(m);
            }
            return true;
        },
        nullptr, &env);
    b.slave.set_local_icmp6_reply_cb(
        [](const Ipv6Addr& src, uint16_t, uint16_t, uint8_t, uint64_t, void* u) {
            static_cast<V6Env*>(u)->slave_icmp6_src.push_back(src);
        }, &env);

    uint64_t now = 1000000ULL;
    b.master.on_dsl_link_state(true, now);
    b.slave.on_dsl_link_state(true, now);

    // 1. Bring up dual-stack PPPoE while Master Wlan0 has NO IPv6 yet -> Slave gets ULA fallback /64!
    for (int i = 0; i < 40 && b.slave.stats(now).lan_ipv6_prefix.is_zero(); ++i) {
        b.pump(now);
        now += 500000ULL;
        b.master.tick(now);
        b.slave.tick(now);
    }
    b.pump(now);
    assert(b.master.stats(now).ipv6cp_up);
    assert(b.slave.stats(now).ipv6cp_up);
    assert(b.slave.stats(now).lan_ipv6_prefix == kDefaultUlaPrefix);

    // 2. Now Master Wlan0 acquires a real global IPv6 /64 -> Master sends RA -> Slave renews immediately!
    WanState wan = b.master.wan_state();
    wan.ipv6_up = true;
    assert(parse_ipv6("2001:db8:55aa:1::10", wan.ipv6_addr));
    assert(parse_ipv6("fe80::10", wan.ipv6_ll));
    assert(parse_ipv6("2001:db8:55aa:1::", wan.ipv6_prefix));
    assert(parse_ipv6("fe80::1", wan.ipv6_gateway));
    assert(parse_ipv6("2606:4700:4700::1111", wan.ipv6_dns1));
    uint8_t wmac[6] = {0x28, 0xCD, 0xC1, 0xAA, 0xBB, 0xCC};
    std::memcpy(wan.wan_mac, wmac, 6);
    b.master.set_wan_state(wan);

    b.lan_tx.clear();
    for (int i = 0; i < 10 && b.slave.stats(now).lan_ipv6_prefix != wan.ipv6_prefix; ++i) {
        b.master.tick(now);
        b.slave.tick(now);
        b.pump(now);
        now += 200000ULL;
    }
    assert(b.slave.stats(now).lan_ipv6_prefix == wan.ipv6_prefix);
    assert(b.slave.stats(now).wan_ipv6_dns1 == wan.ipv6_dns1);
    // Verify Slave emitted a LAN Router Advertisement on Usb0 containing the global /64 PIO + deprecation PIO!
    bool saw_ra = false;
    for (const auto& f : b.lan_tx) {
        if (f.port == LanPort::Usb && f.data.size() >= 14 + 40 + 16 &&
            rd16(&f.data[12]) == kEthTypeIpv6 && f.data[14 + 6] == kNextHdrIcmp6 &&
            f.data[14 + 40] == kIcmp6RouterAdvert) {
            saw_ra = true;
        }
    }
    assert(saw_ra);

    // 3. Simulated USB host sends ICMPv6 Echo Request to 2606:4700:4700::1111 using its SLAAC address!
    const uint8_t usb_mac[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x01};
    Ipv6Addr usb_v6{}, remote_v6{};
    assert(parse_ipv6("2001:db8:55aa:1::cafe", usb_v6));
    assert(parse_ipv6("2606:4700:4700::1111", remote_v6));

    std::vector<uint8_t> eth(14 + kIpv6HdrLen + 16, 0);
    std::memcpy(&eth[0], b.slave.config().lan_mac, 6);
    std::memcpy(&eth[6], usb_mac, 6);
    wr16(&eth[12], kEthTypeIpv6);
    eth[14] = 0x60;
    wr16(&eth[14 + 4], 16);
    eth[14 + 6] = kNextHdrIcmp6;
    eth[14 + 7] = 64;
    std::memcpy(&eth[14 + 8], usb_v6.b, 16);
    std::memcpy(&eth[14 + 24], remote_v6.b, 16);
    eth[14 + 40] = kIcmp6EchoRequest;
    wr16(&eth[14 + 44], 0x3333);
    wr16(&eth[14 + 46], 1);
    wr16(&eth[14 + 42], ipv6_upper_checksum(usb_v6.b, remote_v6.b, kNextHdrIcmp6, &eth[14 + 40], 16));

    env.wan_tx.clear();
    env.mcast_added.clear();
    b.slave.on_lan_rx_eth(LanPort::Usb, eth.data(), eth.size(), now);
    b.pump(now);
    assert(env.wan_tx.size() == 1);
    // Native routing end-to-end: source IPv6 is STILL usb_v6 (2001:db8:55aa:1::cafe), Hop Limit = 62 (2 router hops)!
    assert(std::memcmp(&env.wan_tx[0][8], usb_v6.b, 16) == 0);
    assert(env.wan_tx[0][7] == 62);
    assert(!env.mcast_added.empty());

    // 4. Remote replies -> Master NDP Proxy forwards down PPPoE -> Slave routes natively to Usb0!
    std::vector<uint8_t> rep(kIpv6HdrLen + 16, 0);
    rep[0] = 0x60; wr16(&rep[4], 16); rep[6] = kNextHdrIcmp6; rep[7] = 64;
    std::memcpy(&rep[8], remote_v6.b, 16);
    std::memcpy(&rep[24], usb_v6.b, 16);
    rep[40] = kIcmp6EchoReply;
    wr16(&rep[44], 0x3333); wr16(&rep[46], 1);
    wr16(&rep[42], ipv6_upper_checksum(remote_v6.b, usb_v6.b, kNextHdrIcmp6, &rep[40], 16));

    b.lan_tx.clear();
    assert(b.master.on_wan_rx_ipv6(rep.data(), rep.size(), now) == true);
    b.pump(now);
    bool usb_got_reply = false;
    for (const auto& f : b.lan_tx) {
        if (f.port == LanPort::Usb && f.data.size() == 14 + rep.size() &&
            rd16(&f.data[12]) == kEthTypeIpv6 &&
            std::memcmp(&f.data[0], usb_mac, 6) == 0 &&
            f.data[14 + 40] == kIcmp6EchoReply &&
            rd16(&f.data[14 + 44]) == 0x3333) {
            usb_got_reply = true;
        }
    }
    assert(usb_got_reply);

    // 5. Slave CLI `ping <master_ppp_ll>` works end-to-end!
    const Ipv6Addr master_ll = make_link_local(b.master.stats(now).our_iid);
    env.slave_icmp6_src.clear();
    assert(b.slave.send_local_icmp6_echo(master_ll, 0x4444, 1, now));
    b.pump(now);
    assert(env.slave_icmp6_src.size() == 1 && env.slave_icmp6_src[0] == master_ll);
    std::printf("  [PASS] Dual-stack IPv6CP + DHCPv6-PD + global renumbering + NDP Proxy + native LAN routing\n");
}

} // namespace

int main() {
    std::printf("Running CpeNet + TDD/CSS PPPoE tests...\n");
    test_pppoe_dhcp_dns_napt_e2e();
    test_tdd_and_css_pppoe_transport();
    test_ipv6_e2e_ndp_proxy_and_renumbering();
    std::printf("All CpeNet tests passed!\n");
    return 0;
}

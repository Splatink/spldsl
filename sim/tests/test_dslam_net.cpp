#include "spldsl/dslam_net.hpp"
#include "spldsl/g992_2_modem.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace spldsl;
using namespace spldsl::dslam;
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

struct TestHarness {
    DslamNet net;
    std::vector<std::vector<uint8_t>> atm_tx_cells;
    std::vector<std::vector<uint8_t>> wan_tx_pkts;
    std::vector<uint32_t> wan_tx_nexthops;
    std::vector<std::string> logs;

    // AAL5 reassembler for verifying DSLAM's TX ATM cells back into SDUs.
    std::vector<uint8_t> rx_reasm;
    std::vector<std::vector<uint8_t>> dslam_sdus;

    static bool on_atm_tx(const uint8_t cell[kAtmCellBytes], void* user) {
        auto* self = static_cast<TestHarness*>(user);
        self->atm_tx_cells.emplace_back(cell, cell + kAtmCellBytes);
        uint8_t vpi = 0, pti = 0;
        uint16_t vci = 0;
        atm_parse_header(cell, vpi, vci, pti);
        self->rx_reasm.insert(self->rx_reasm.end(), cell + kAtmHeaderBytes, cell + kAtmCellBytes);
        if (pti & 1u) {
            assert(self->rx_reasm.size() >= 48);
            const size_t n = self->rx_reasm.size();
            const uint16_t sdu_len = rd16(&self->rx_reasm[n - 6]);
            const uint32_t rx_crc = rd32(&self->rx_reasm[n - 4]);
            const uint32_t calc = aal5_crc32(self->rx_reasm.data(), n - 4);
            assert(rx_crc == calc);
            assert(sdu_len + 8 <= n);
            self->dslam_sdus.emplace_back(self->rx_reasm.begin(), self->rx_reasm.begin() + sdu_len);
            self->rx_reasm.clear();
        }
        return true;
    }

    static bool on_wan_tx(const uint8_t* pkt, size_t len, uint32_t nh, void* user) {
        auto* self = static_cast<TestHarness*>(user);
        self->wan_tx_pkts.emplace_back(pkt, pkt + len);
        self->wan_tx_nexthops.push_back(nh);
        return true;
    }

    static void on_log(const char* msg, void* user) {
        auto* self = static_cast<TestHarness*>(user);
        self->logs.emplace_back(msg);
    }

    void setup(const DslamConfig& cfg = DslamConfig{}) {
        atm_tx_cells.clear();
        wan_tx_pkts.clear();
        wan_tx_nexthops.clear();
        logs.clear();
        rx_reasm.clear();
        dslam_sdus.clear();
        net.init(cfg, on_atm_tx, on_wan_tx, on_log, this);
        net.on_dsl_link_state(true, 1000000ULL);
    }

    // Segment a client AAL5 SDU into ATM cells and feed to DslamNet.
    void send_client_sdu(const std::vector<uint8_t>& sdu, uint8_t vpi, uint16_t vci, uint64_t now_us) {
        const size_t cells = (sdu.size() + 8 + 47) / 48;
        std::vector<uint8_t> buf(cells * 48, 0);
        std::memcpy(buf.data(), sdu.data(), sdu.size());
        wr16(&buf[buf.size() - 6], static_cast<uint16_t>(sdu.size()));
        const uint32_t crc = aal5_crc32(buf.data(), buf.size() - 4);
        wr32(&buf[buf.size() - 4], crc);
        for (size_t c = 0; c < cells; ++c) {
            uint8_t cell[kAtmCellBytes];
            atm_make_cell(vpi, vci, (c + 1 == cells) ? 1 : 0, false, buf.data() + c * 48, cell);
            net.on_rx_atm_cell(cell, now_us);
        }
    }

    void send_client_eth(const uint8_t dst[6], const uint8_t src[6], uint16_t et,
                         const std::vector<uint8_t>& pay, bool vcmux,
                         uint8_t vpi, uint16_t vci, uint64_t now_us) {
        std::vector<uint8_t> sdu;
        if (vcmux) {
            sdu = {0x00, 0x00};
        } else {
            sdu = {0xAA, 0xAA, 0x03, 0x00, 0x80, 0xC2, 0x00, 0x07, 0x00, 0x00};
        }
        sdu.insert(sdu.end(), dst, dst + 6);
        sdu.insert(sdu.end(), src, src + 6);
        sdu.push_back(static_cast<uint8_t>(et >> 8));
        sdu.push_back(static_cast<uint8_t>(et & 0xFFu));
        sdu.insert(sdu.end(), pay.begin(), pay.end());
        send_client_sdu(sdu, vpi, vci, now_us);
    }

    void send_client_ppp(const uint8_t ac_mac[6], const uint8_t cli_mac[6],
                         uint16_t sid, uint16_t proto, const std::vector<uint8_t>& body,
                         bool vcmux, uint8_t vpi, uint16_t vci, uint64_t now_us) {
        std::vector<uint8_t> pppoe(6 + 2 + body.size());
        pppoe[0] = 0x11;
        pppoe[1] = 0x00;
        wr16(&pppoe[2], sid);
        wr16(&pppoe[4], static_cast<uint16_t>(2 + body.size()));
        wr16(&pppoe[6], proto);
        std::memcpy(&pppoe[8], body.data(), body.size());
        send_client_eth(ac_mac, cli_mac, 0x8864, pppoe, vcmux, vpi, vci, now_us);
    }
};

void test_crc32_and_md5() {
    // CRC-32/BZIP2 (ITU-T I.363.5 AAL5): check value for "123456789" is 0xFC891918.
    const char* s = "123456789";
    assert(aal5_crc32(reinterpret_cast<const uint8_t*>(s), 9) == 0xFC891918u);

    // RFC 1321 MD5 test vectors
    uint8_t digest[16];
    auto hex_eq = [&](const uint8_t d[16], const char* expected) {
        char buf[33];
        for (int i = 0; i < 16; ++i) std::snprintf(buf + i * 2, 3, "%02x", d[i]);
        return std::strcmp(buf, expected) == 0;
    };
    md5_digest(reinterpret_cast<const uint8_t*>(""), 0, digest);
    assert(hex_eq(digest, "d41d8cd98f00b204e9800998ecf8427e"));
    md5_digest(reinterpret_cast<const uint8_t*>("abc"), 3, digest);
    assert(hex_eq(digest, "900150983cd24fb0d6963f7d28e17f72"));
    md5_digest(reinterpret_cast<const uint8_t*>("message digest"), 14, digest);
    assert(hex_eq(digest, "f96b697d7cb7938d525a2f31aaf161d0"));

    // IPv4 parse/format
    uint32_t ip = 0;
    assert(parse_ipv4("100.64.0.1", ip) && ip == 0x64400001u);
    char ipbuf[16];
    format_ipv4(ip, ipbuf, sizeof(ipbuf));
    assert(std::strcmp(ipbuf, "100.64.0.1") == 0);
    assert(!parse_ipv4("100.64.0.256", ip));
    assert(!parse_ipv4("100.064.0.1", ip));
    assert(!parse_ipv4("100.64.0", ip));
    assert(!parse_ipv4("100.64.0.1.2", ip));
}

// Helper: bring up a full PPPoE + PAP + IPCP session and return session_id.
uint16_t bring_up_pppoe_pap(TestHarness& h, const uint8_t cli_mac[6],
                            const char* user, const char* pass,
                            bool vcmux, bool expect_ok) {
    const uint32_t prev_fail = h.net.stats(2000000ULL).auth_fail;
    const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    const uint8_t* ac_mac = h.net.config().ac_mac;
    const size_t enc_off = vcmux ? 2 : 10;

    // 1. PADI with Service-Name="" and Host-Uniq=0x12345678
    std::vector<uint8_t> padi = {
        0x11, 0x09, 0x00, 0x00, 0x00, 0x0C,
        0x01, 0x01, 0x00, 0x00,
        0x01, 0x03, 0x00, 0x04, 0x12, 0x34, 0x56, 0x78
    };
    h.dslam_sdus.clear();
    h.send_client_eth(bcast, cli_mac, 0x8863, padi, vcmux, 8, 35, 2000000ULL);
    assert(h.dslam_sdus.size() == 1);
    const auto& pado = h.dslam_sdus[0];
    assert(pado[enc_off + 12] == 0x88 && pado[enc_off + 13] == 0x63);
    assert(pado[enc_off + 14 + 1] == 0x07); // PADO

    // 2. PADR
    std::vector<uint8_t> padr = {
        0x11, 0x19, 0x00, 0x00, 0x00, 0x0C,
        0x01, 0x01, 0x00, 0x00,
        0x01, 0x03, 0x00, 0x04, 0x12, 0x34, 0x56, 0x78
    };
    h.dslam_sdus.clear();
    h.send_client_eth(ac_mac, cli_mac, 0x8863, padr, vcmux, 8, 35, 2100000ULL);
    // Expect PADS + server's LCP Configure-Request
    assert(h.dslam_sdus.size() == 2);
    const auto& pads = h.dslam_sdus[0];
    assert(pads[enc_off + 14 + 1] == 0x65); // PADS
    const uint16_t sid = rd16(&pads[enc_off + 14 + 2]);
    assert(sid != 0);

    const auto& srv_lcp = h.dslam_sdus[1];
    assert(rd16(&srv_lcp[enc_off + 14 + 6]) == 0xC021);
    const uint8_t srv_lcp_id = srv_lcp[enc_off + 14 + 8 + 1];
    const uint16_t srv_lcp_len = rd16(&srv_lcp[enc_off + 14 + 8 + 2]);

    // 3. Client ACKs server's LCP Configure-Request and sends its own LCP Configure-Request
    std::vector<uint8_t> lcp_ack(srv_lcp.begin() + static_cast<ptrdiff_t>(enc_off + 14 + 8),
                                 srv_lcp.begin() + static_cast<ptrdiff_t>(enc_off + 14 + 8 + srv_lcp_len));
    lcp_ack[0] = 2; // Configure-Ack
    assert(lcp_ack[1] == srv_lcp_id);
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, lcp_ack, vcmux, 8, 35, 2200000ULL);

    // Client LCP Conf-Req: MRU=1492, Magic=0x11223344
    std::vector<uint8_t> cli_lcp = {
        1, 1, 0, 14,
        1, 4, 0x05, 0xD4,
        5, 6, 0x11, 0x22, 0x33, 0x44
    };
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, cli_lcp, vcmux, 8, 35, 2210000ULL);
    assert(h.dslam_sdus.size() == 1);
    assert(h.dslam_sdus[0][enc_off + 14 + 8] == 2); // LCP Configure-Ack
    assert(h.net.stats(2220000ULL).ppp_state == PppState::Authenticating);

    // 4. Client sends PAP Authenticate-Request
    const size_t ulen = std::strlen(user);
    const size_t plen = std::strlen(pass);
    std::vector<uint8_t> pap(6 + ulen + plen);
    pap[0] = 1; // Auth-Req
    pap[1] = 7;
    wr16(&pap[2], static_cast<uint16_t>(pap.size()));
    pap[4] = static_cast<uint8_t>(ulen);
    std::memcpy(&pap[5], user, ulen);
    pap[5 + ulen] = static_cast<uint8_t>(plen);
    std::memcpy(&pap[6 + ulen], pass, plen);
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC023, pap, vcmux, 8, 35, 2300000ULL);

    if (!expect_ok) {
        // Expect PAP Auth-Nak + LCP Term-Req + PADT and session torn down.
        assert(h.dslam_sdus.size() == 3);
        assert(h.dslam_sdus[0][enc_off + 14 + 8] == 3); // PAP Auth-Nak
        assert(h.net.stats(2310000ULL).ppp_state == PppState::Idle);
        assert(h.net.stats(2310000ULL).auth_fail == prev_fail + 1);
        return 0;
    }

    // Expect PAP Auth-Ack + server IPCP Conf-Req (+ IPv6CP Conf-Req when IPv6 is enabled)
    const size_t expected_sdus = (h.net.config().ipv6_mode != ipv6::Ipv6Mode::Disabled) ? 3u : 2u;
    assert(h.dslam_sdus.size() == expected_sdus);
    assert(h.dslam_sdus[0][enc_off + 14 + 8] == 2); // PAP Auth-Ack
    const auto& srv_ipcp = h.dslam_sdus[1];
    assert(rd16(&srv_ipcp[enc_off + 14 + 6]) == 0x8021);
    const uint16_t srv_ipcp_len = rd16(&srv_ipcp[enc_off + 14 + 8 + 2]);

    // 5. Client ACKs server IPCP Conf-Req
    std::vector<uint8_t> ipcp_ack(srv_ipcp.begin() + static_cast<ptrdiff_t>(enc_off + 14 + 8),
                                  srv_ipcp.begin() + static_cast<ptrdiff_t>(enc_off + 14 + 8 + srv_ipcp_len));
    ipcp_ack[0] = 2; // Ack
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x8021, ipcp_ack, vcmux, 8, 35, 2400000ULL);

    // Client requests IP=0.0.0.0, DNS1=0.0.0.0, DNS2=0.0.0.0 -> expect Configure-Nak with assigned values!
    std::vector<uint8_t> cli_ipcp0 = {
        1, 10, 0, 22,
        3, 6, 0, 0, 0, 0,
        129, 6, 0, 0, 0, 0,
        131, 6, 0, 0, 0, 0
    };
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x8021, cli_ipcp0, vcmux, 8, 35, 2410000ULL);
    assert(h.dslam_sdus.size() == 1);
    const auto& nak = h.dslam_sdus[0];
    assert(nak[enc_off + 14 + 8] == 3); // Configure-Nak
    assert(rd32(&nak[enc_off + 14 + 8 + 6]) == kDefaultPeerIp);
    assert(rd32(&nak[enc_off + 14 + 8 + 12]) == 0x01010101u); // DNS1 from WAN
    assert(rd32(&nak[enc_off + 14 + 8 + 18]) == 0x08080808u); // DNS2 from WAN

    // Client re-requests with the NAKed IP and DNS values -> expect Configure-Ack & Up!
    std::vector<uint8_t> cli_ipcp1 = {
        1, 11, 0, 22,
        3, 6, 100, 64, 0, 2,
        129, 6, 1, 1, 1, 1,
        131, 6, 8, 8, 8, 8
    };
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x8021, cli_ipcp1, vcmux, 8, 35, 2420000ULL);
    assert(h.dslam_sdus.size() == 1);
    assert(h.dslam_sdus[0][enc_off + 14 + 8] == 2); // IPCP Configure-Ack
    assert(h.net.stats(2430000ULL).ppp_state == PppState::Up);
    assert(std::strcmp(h.net.stats(2430000ULL).peer_user, user) == 0);

    // Client sends unsupported CCP (0x80FD) -> verify clean LCP Protocol-Reject!
    h.dslam_sdus.clear();
    std::vector<uint8_t> ccp = {1, 1, 0, 4};
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x80FD, ccp, vcmux, 8, 35, 2440000ULL);
    assert(h.dslam_sdus.size() == 1);
    assert(rd16(&h.dslam_sdus[0][enc_off + 14 + 6]) == 0xC021);
    assert(h.dslam_sdus[0][enc_off + 14 + 8] == 8); // Protocol-Reject
    assert(rd16(&h.dslam_sdus[0][enc_off + 14 + 8 + 4]) == 0x80FD);

    return sid;
}

void test_pppoe_pap_auth_and_vcmux() {
    TestHarness h;
    h.setup();
    WanState wan{};
    wan.up = true;
    wan.ip = 0xC0A80164u;      // 192.168.1.100
    wan.netmask = 0xFFFFFF00u; // 255.255.255.0
    wan.gateway = 0xC0A80101u; // 192.168.1.1
    wan.dns1 = 0x01010101u;    // 1.1.1.1
    wan.dns2 = 0x08080808u;    // 8.8.8.8
    h.net.set_wan_state(wan);

    const uint8_t cli_mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};

    // Wrong password MUST be rejected (mandatory auth).
    assert(bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "wrongpass", false, false) == 0);

    // Wrong username MUST be rejected.
    assert(bring_up_pppoe_pap(h, cli_mac, "nobody", "otenet", false, false) == 0);

    // Default OTE credentials MUST succeed over LLC/SNAP!
    const uint16_t sid = bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "otenet", false, true);
    assert(sid != 0);
    assert(h.net.stats(2500000ULL).active_encap == AtmEncap::LlcSnap);

    // Also verify VC-MUX auto-detection!
    h.setup();
    h.net.set_wan_state(wan);
    const uint16_t sid2 = bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "otenet", true, true);
    assert(sid2 != 0);
    assert(h.net.stats(2500000ULL).active_encap == AtmEncap::VcMux);

    // Verify retransmitted PAP Auth-Req while already in IpcpNegotiating re-sends PAP Auth-Ack
    // (real-world recovery when PAP Auth-Ack is lost on a noisy DSL cell).
    h.setup();
    h.net.set_wan_state(wan);
    const uint8_t* ac_mac = h.net.config().ac_mac;
    std::vector<uint8_t> padr = {0x11, 0x19, 0x00, 0x00, 0x00, 0x04, 0x01, 0x01, 0x00, 0x00};
    h.send_client_eth(ac_mac, cli_mac, 0x8863, padr, false, 8, 35, 6000000ULL);
    assert(h.dslam_sdus.size() == 2);
    const uint16_t sid3 = rd16(&h.dslam_sdus[0][26]);
    const auto& srv_lcp = h.dslam_sdus[1];
    // Client NAKs MRU=1492 down to 1480 (like TP-Link TD-W8961N).
    std::vector<uint8_t> mru_nak = {3, srv_lcp[33], 0, 8, 1, 4, 0x05, 0xC8};
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid3, 0xC021, mru_nak, false, 8, 35, 6010000ULL);
    assert(h.dslam_sdus.size() == 1);
    const auto& srv_lcp2 = h.dslam_sdus[0];
    assert(rd16(&srv_lcp2[38]) == 1480); // Server lowered its MRU to 1480!
    // Complete LCP + send PAP twice -> second PAP while in IPCP must still get PAP Auth-Ack!
    const uint16_t l2len = rd16(&srv_lcp2[34]);
    std::vector<uint8_t> ack2(srv_lcp2.begin() + 32, srv_lcp2.begin() + 32 + l2len);
    ack2[0] = 2;
    h.send_client_ppp(ac_mac, cli_mac, sid3, 0xC021, ack2, false, 8, 35, 6020000ULL);
    std::vector<uint8_t> cli_lcp = {1, 1, 0, 8, 1, 4, 0x05, 0xC8};
    h.send_client_ppp(ac_mac, cli_mac, sid3, 0xC021, cli_lcp, false, 8, 35, 6030000ULL);
    const char* u = "otenet@otenet.gr";
    const char* pw = "otenet";
    std::vector<uint8_t> pap(6 + std::strlen(u) + std::strlen(pw));
    pap[0] = 1; pap[1] = 1; wr16(&pap[2], static_cast<uint16_t>(pap.size()));
    pap[4] = static_cast<uint8_t>(std::strlen(u));
    std::memcpy(&pap[5], u, std::strlen(u));
    pap[5 + std::strlen(u)] = static_cast<uint8_t>(std::strlen(pw));
    std::memcpy(&pap[6 + std::strlen(u)], pw, std::strlen(pw));
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid3, 0xC023, pap, false, 8, 35, 6040000ULL);
    assert(h.net.stats(6040000ULL).ppp_state == PppState::IpcpNegotiating);
    // Retransmit PAP with id=2 while server is already in IpcpNegotiating!
    pap[1] = 2;
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid3, 0xC023, pap, false, 8, 35, 6050000ULL);
    assert(h.dslam_sdus.size() >= 1);
    assert(rd16(&h.dslam_sdus[0][30]) == 0xC023 && h.dslam_sdus[0][32] == 2 && h.dslam_sdus[0][33] == 2);
}

void test_chap_md5_auth() {
    TestHarness h;
    h.setup();
    const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    const uint8_t cli_mac[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    const uint8_t* ac_mac = h.net.config().ac_mac;

    std::vector<uint8_t> padr = {0x11, 0x19, 0x00, 0x00, 0x00, 0x04, 0x01, 0x01, 0x00, 0x00};
    h.dslam_sdus.clear();
    h.send_client_eth(bcast, cli_mac, 0x8863, padr, false, 8, 35, 3000000ULL);
    assert(h.dslam_sdus.size() == 2);
    const uint16_t sid = rd16(&h.dslam_sdus[0][10 + 14 + 2]);
    const uint8_t lcp_id1 = h.dslam_sdus[1][10 + 14 + 8 + 1];

    // Client NAKs PAP and proposes CHAP-MD5 (0xC223 0x05).
    std::vector<uint8_t> lcp_nak = {3, lcp_id1, 0, 9, 3, 5, 0xC2, 0x23, 0x05};
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, lcp_nak, false, 8, 35, 3010000ULL);
    assert(h.dslam_sdus.size() == 1);
    const auto& srv_lcp2 = h.dslam_sdus[0];
    const uint16_t srv_lcp2_len = rd16(&srv_lcp2[10 + 14 + 8 + 2]);

    // Client ACKs server's CHAP-MD5 LCP Conf-Req and sends its own LCP Conf-Req.
    std::vector<uint8_t> ack2(srv_lcp2.begin() + 32, srv_lcp2.begin() + 32 + srv_lcp2_len);
    ack2[0] = 2;
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, ack2, false, 8, 35, 3020000ULL);
    std::vector<uint8_t> cli_lcp = {1, 2, 0, 8, 1, 4, 0x05, 0xD4};
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, cli_lcp, false, 8, 35, 3030000ULL);

    // Expect LCP Ack + CHAP Challenge!
    assert(h.dslam_sdus.size() == 2);
    const auto& chal = h.dslam_sdus[1];
    assert(rd16(&chal[10 + 14 + 6]) == 0xC223);
    assert(chal[32] == 1); // Challenge
    const uint8_t chap_id = chal[33];
    assert(chal[36] == 16); // 16-byte challenge
    const uint8_t* cval = &chal[37];

    // Compute MD5(chap_id || "otenet" || challenge)
    const char* pass = "otenet";
    const char* user = "otenet@otenet.gr";
    uint8_t md_in[1 + 6 + 16];
    md_in[0] = chap_id;
    std::memcpy(md_in + 1, pass, 6);
    std::memcpy(md_in + 7, cval, 16);
    uint8_t md_out[16];
    md5_digest(md_in, sizeof(md_in), md_out);

    std::vector<uint8_t> resp(5 + 16 + std::strlen(user));
    resp[0] = 2; // Response
    resp[1] = chap_id;
    wr16(&resp[2], static_cast<uint16_t>(resp.size()));
    resp[4] = 16;
    std::memcpy(&resp[5], md_out, 16);
    std::memcpy(&resp[21], user, std::strlen(user));

    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC223, resp, false, 8, 35, 3040000ULL);
    assert(h.dslam_sdus.size() >= 2);
    assert(h.dslam_sdus[0][32] == 3); // CHAP Success
    assert(h.net.stats(3050000ULL).ppp_state == PppState::IpcpNegotiating);
}

void test_napt_tcp_udp_icmp_and_mss() {
    TestHarness h;
    h.setup();
    WanState wan{};
    wan.up = true;
    wan.ip = 0xC0A80164u;      // 192.168.1.100
    wan.netmask = 0xFFFFFF00u; // 255.255.255.0
    wan.gateway = 0xC0A80101u; // 192.168.1.1
    wan.dns1 = 0x01010101u;
    wan.dns2 = 0x08080808u;
    h.net.set_wan_state(wan);

    const uint8_t cli_mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02};
    const uint8_t* ac_mac = h.net.config().ac_mac;
    const uint16_t sid = bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "otenet", false, true);

    // 1. Local ICMP Echo to BRAS 100.64.0.1
    std::vector<uint8_t> ping_bras(28, 0);
    ping_bras[0] = 0x45;
    wr16(&ping_bras[2], 28);
    ping_bras[8] = 64;
    ping_bras[9] = 1; // ICMP
    wr32(&ping_bras[12], kDefaultPeerIp);
    wr32(&ping_bras[16], kDefaultLocalIp);
    wr16(&ping_bras[10], full_csum(ping_bras.data(), 20));
    ping_bras[20] = 8; // Echo Request
    wr16(&ping_bras[24], 0x1234);
    wr16(&ping_bras[26], 1);
    wr16(&ping_bras[22], full_csum(&ping_bras[20], 8));

    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, ping_bras, false, 8, 35, 4000000ULL);
    assert(h.dslam_sdus.size() == 1);
    const uint8_t* rep = &h.dslam_sdus[0][32];
    assert(rd32(rep + 12) == kDefaultLocalIp);
    assert(rd32(rep + 16) == kDefaultPeerIp);
    assert(rep[20] == 0); // Echo Reply
    assert(full_csum(rep, 20) == 0);
    assert(full_csum(rep + 20, 8) == 0);

    // 2. TCP SYN outbound to 1.1.1.1:443 with MSS=1460 -> must NAPT + clamp MSS to 1452!
    std::vector<uint8_t> syn(44, 0);
    syn[0] = 0x45;
    wr16(&syn[2], 44);
    syn[8] = 64;
    syn[9] = 6; // TCP
    wr32(&syn[12], kDefaultPeerIp);
    wr32(&syn[16], 0x01010101u);
    wr16(&syn[10], full_csum(syn.data(), 20));
    wr16(&syn[20], 50000); // sport
    wr16(&syn[22], 443);   // dport
    syn[32] = 0x60; // data offset = 24 bytes (6 words)
    syn[33] = 0x02; // SYN
    wr16(&syn[34], 65535);
    syn[40] = 2; syn[41] = 4; wr16(&syn[42], 1460); // MSS=1460
    wr16(&syn[36], l4_csum(syn.data(), syn.size()));

    h.wan_tx_pkts.clear();
    h.wan_tx_nexthops.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, syn, false, 8, 35, 4100000ULL);
    assert(h.wan_tx_pkts.size() == 1);
    assert(h.wan_tx_nexthops[0] == wan.gateway); // off-subnet -> default gw
    const auto& nat_syn = h.wan_tx_pkts[0];
    assert(rd32(&nat_syn[12]) == wan.ip);
    assert(rd32(&nat_syn[16]) == 0x01010101u);
    assert(nat_syn[8] == 63); // TTL decremented
    const uint16_t mapped_port = rd16(&nat_syn[20]);
    assert(mapped_port >= 49152);
    assert(rd16(&nat_syn[42]) == 1024); // MSS clamped to <= 1024 B!
    assert(full_csum(nat_syn.data(), 20) == 0);
    assert(l4_csum(nat_syn.data(), nat_syn.size()) == 0);

    // 3. TCP SYN-ACK inbound from 1.1.1.1:443 with odd-offset MSS (preceded by NOP!) -> clamped to 1412 with exact checksum!
    std::vector<uint8_t> synack(48, 0);
    synack[0] = 0x45;
    wr16(&synack[2], 48);
    synack[8] = 56;
    synack[9] = 6;
    wr32(&synack[12], 0x01010101u);
    wr32(&synack[16], wan.ip);
    wr16(&synack[10], full_csum(synack.data(), 20));
    wr16(&synack[20], 443);
    wr16(&synack[22], mapped_port);
    synack[32] = 0x70; // 28-byte TCP header
    synack[33] = 0x12; // SYN-ACK
    wr16(&synack[34], 65535);
    synack[40] = 1; // NOP -> shifts MSS to odd offset 21!
    synack[41] = 2; synack[42] = 4; wr16(&synack[43], 1460);
    synack[45] = 0; // EOL
    wr16(&synack[36], l4_csum(synack.data(), synack.size()));

    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv4(synack.data(), synack.size(), 4110000ULL) == true);
    assert(h.dslam_sdus.size() == 1);
    const uint8_t* in_sa = &h.dslam_sdus[0][32];
    assert(rd32(in_sa + 12) == 0x01010101u);
    assert(rd32(in_sa + 16) == kDefaultPeerIp);
    assert(rd16(in_sa + 22) == 50000);
    assert(rd16(in_sa + 43) == 1024);
    assert(full_csum(in_sa, 20) == 0);
    assert(l4_csum(in_sa, 48) == 0);

    // 3b. Oversize inbound DF=0 packet (1500 B > MRU 1492) -> fragmented cleanly into 2 valid IPv4 fragments!
    std::vector<uint8_t> big_df0(1500, 0x5A);
    big_df0[0] = 0x45; big_df0[1] = 0;
    wr16(&big_df0[2], 1500);
    wr16(&big_df0[4], 0x2222);
    wr16(&big_df0[6], 0x0000); // DF=0
    big_df0[8] = 56; big_df0[9] = 6;
    wr16(&big_df0[10], 0);
    wr32(&big_df0[12], 0x01010101u);
    wr32(&big_df0[16], wan.ip);
    wr16(&big_df0[10], full_csum(big_df0.data(), 20));
    wr16(&big_df0[20], 443);
    wr16(&big_df0[22], mapped_port);
    big_df0[32] = 0x50; big_df0[33] = 0x10;
    wr16(&big_df0[36], 0);
    wr16(&big_df0[36], l4_csum(big_df0.data(), big_df0.size()));
    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv4(big_df0.data(), big_df0.size(), 4115000ULL) == true);
    assert(h.dslam_sdus.size() == 2);
    const uint8_t* f0 = &h.dslam_sdus[0][32];
    const uint8_t* f1 = &h.dslam_sdus[1][32];
    assert(full_csum(f0, 20) == 0 && full_csum(f1, 20) == 0);
    assert((rd16(f0 + 6) & 0x2000u) != 0); // MF=1 on frag 0
    assert((rd16(f1 + 6) & 0x2000u) == 0 && (rd16(f1 + 6) & 0x1FFFu) > 0); // MF=0, offset>0 on frag 1
    assert((rd16(f0 + 2) - 20) + (rd16(f1 + 2) - 20) == 1480);

    // 3c. Oversize inbound DF=1 packet -> sends ICMP Frag-Needed and increments napt_drop_mtu!
    wr16(&big_df0[6], 0x4000); // DF=1
    wr16(&big_df0[10], 0);
    wr16(&big_df0[10], full_csum(big_df0.data(), 20));
    h.wan_tx_pkts.clear();
    const uint32_t prev_mtu_drops = h.net.stats(4116000ULL).napt_drop_mtu;
    assert(h.net.on_wan_rx_ipv4(big_df0.data(), big_df0.size(), 4116000ULL) == true);
    assert(h.net.stats(4116000ULL).napt_drop_mtu == prev_mtu_drops + 1);
    assert(h.wan_tx_pkts.size() == 1 && h.wan_tx_pkts[0][20] == 3 && h.wan_tx_pkts[0][21] == 4);

    // 4. Unmatched WAN packet (e.g. DHCP reply UDP port 68) MUST return false so lwIP handles it!
    std::vector<uint8_t> dhcp(32, 0);
    dhcp[0] = 0x45;
    wr16(&dhcp[2], 32);
    dhcp[8] = 64;
    dhcp[9] = 17; // UDP
    wr32(&dhcp[12], wan.gateway);
    wr32(&dhcp[16], wan.ip);
    wr16(&dhcp[10], full_csum(dhcp.data(), 20));
    wr16(&dhcp[20], 67);
    wr16(&dhcp[22], 68);
    wr16(&dhcp[24], 12);
    assert(h.net.on_wan_rx_ipv4(dhcp.data(), dhcp.size(), 4120000ULL) == false);

    // 5. UDP outbound -> inbound NAPT + checksum verification!
    std::vector<uint8_t> dnsq(32, 0);
    dnsq[0] = 0x45;
    wr16(&dnsq[2], 32);
    dnsq[8] = 64;
    dnsq[9] = 17;
    wr32(&dnsq[12], kDefaultPeerIp);
    wr32(&dnsq[16], 0x01010101u);
    wr16(&dnsq[10], full_csum(dnsq.data(), 20));
    wr16(&dnsq[20], 55555);
    wr16(&dnsq[22], 53);
    wr16(&dnsq[24], 12);
    dnsq[28] = 0xDE; dnsq[29] = 0xAD; dnsq[30] = 0xBE; dnsq[31] = 0xEF;
    wr16(&dnsq[26], l4_csum(dnsq.data(), dnsq.size()));

    h.wan_tx_pkts.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, dnsq, false, 8, 35, 4200000ULL);
    assert(h.wan_tx_pkts.size() == 1);
    const uint16_t udp_mapped = rd16(&h.wan_tx_pkts[0][20]);
    assert(full_csum(h.wan_tx_pkts[0].data(), 20) == 0);
    assert(l4_csum(h.wan_tx_pkts[0].data(), h.wan_tx_pkts[0].size()) == 0);

    // UDP reply back from 1.1.1.1:53 -> wan.ip:udp_mapped
    std::vector<uint8_t> dnsr = h.wan_tx_pkts[0];
    wr32(&dnsr[12], 0x01010101u);
    wr32(&dnsr[16], wan.ip);
    wr16(&dnsr[10], 0);
    wr16(&dnsr[10], full_csum(dnsr.data(), 20));
    wr16(&dnsr[20], 53);
    wr16(&dnsr[22], udp_mapped);
    wr16(&dnsr[26], 0);
    wr16(&dnsr[26], l4_csum(dnsr.data(), dnsr.size()));

    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv4(dnsr.data(), dnsr.size(), 4210000ULL) == true);
    assert(h.dslam_sdus.size() == 1);
    const uint8_t* in_udp = &h.dslam_sdus[0][32];
    assert(rd32(in_udp + 16) == kDefaultPeerIp);
    assert(rd16(in_udp + 22) == 55555);
    assert(full_csum(in_udp, 20) == 0);
    assert(l4_csum(in_udp, 32) == 0);

    // 6. ICMP Echo outbound -> inbound + TTL=1 Time Exceeded
    std::vector<uint8_t> ping_wan = ping_bras;
    wr32(&ping_wan[16], 0x01010101u);
    wr16(&ping_wan[10], 0);
    wr16(&ping_wan[10], full_csum(ping_wan.data(), 20));
    h.wan_tx_pkts.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, ping_wan, false, 8, 35, 4300000ULL);
    assert(h.wan_tx_pkts.size() == 1);
    const uint16_t icmp_mapped = rd16(&h.wan_tx_pkts[0][24]);
    assert(full_csum(h.wan_tx_pkts[0].data(), 20) == 0);
    assert(full_csum(&h.wan_tx_pkts[0][20], 8) == 0);

    // Inbound ICMP Echo Reply
    std::vector<uint8_t> ping_rep = h.wan_tx_pkts[0];
    wr32(&ping_rep[12], 0x01010101u);
    wr32(&ping_rep[16], wan.ip);
    wr16(&ping_rep[10], 0);
    wr16(&ping_rep[10], full_csum(ping_rep.data(), 20));
    ping_rep[20] = 0; // Echo Reply
    wr16(&ping_rep[22], 0);
    wr16(&ping_rep[22], full_csum(&ping_rep[20], 8));
    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv4(ping_rep.data(), ping_rep.size(), 4310000ULL) == true);
    assert(h.dslam_sdus.size() == 1);
    const uint8_t* in_icmp = &h.dslam_sdus[0][32];
    assert(rd16(in_icmp + 24) == 0x1234);
    assert(full_csum(in_icmp, 20) == 0);
    assert(full_csum(in_icmp + 20, 8) == 0);

    // TTL=1 outbound -> ICMP Time Exceeded from BRAS
    ping_wan[8] = 1;
    wr16(&ping_wan[10], 0);
    wr16(&ping_wan[10], full_csum(ping_wan.data(), 20));
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, ping_wan, false, 8, 35, 4400000ULL);
    assert(h.dslam_sdus.size() == 1);
    const uint8_t* te = &h.dslam_sdus[0][32];
    assert(rd32(te + 12) == kDefaultLocalIp);
    assert(te[20] == 11 && te[21] == 0); // Time Exceeded
    assert(full_csum(te, 20) == 0);
}

void test_pvc_mismatch_and_g992_raw_hooks() {
    TestHarness h;
    h.setup();

    // Send a cell on wrong PVC (0/38) -> should record in seen_pvcs and increment mismatch.
    uint8_t pay[kAtmPayloadBytes] = {};
    uint8_t cell[kAtmCellBytes] = {};
    atm_make_cell(0, 38, 1, false, pay, cell);
    h.net.on_rx_atm_cell(cell, 5000000ULL);
    const auto st = h.net.stats(5000000ULL);
    assert(st.atm_pvc_mismatch == 1);
    assert(st.seen_pvcs[0].vpi == 0 && st.seen_pvcs[0].vci == 38 && st.seen_pvcs[0].cells == 1);

    // Verify G992Modem raw ATM RX hook forwards 8/35 cells cleanly.
    G992Modem modem;
    G992Config gcfg{};
    gcfg.is_atu_c = true;
    modem.init(gcfg);
    int rx_count = 0;
    auto rx_cb = [](const uint8_t c[kAtmCellBytes], void* u) {
        uint8_t vpi = 0, pti = 0;
        uint16_t vci = 0;
        atm_parse_header(c, vpi, vci, pti);
        assert(vpi == 8 && vci == 35);
        ++(*static_cast<int*>(u));
    };
    modem.set_raw_atm_callbacks(rx_cb, nullptr, &rx_count);
    atm_make_cell(8, 35, 1, false, pay, cell);
    modem.handle_rx_atm_cell(cell);
    assert(rx_count == 1);
}

void test_atomic_aal5_tx_and_adaptive_lcp_keepalive() {
    TestHarness h;
    h.setup();
    WanState wan{};
    wan.up = true;
    wan.ip = 0xC0A80164u;
    wan.netmask = 0xFFFFFF00u;
    wan.gateway = 0xC0A80101u;
    wan.dns1 = 0x01010101u;
    wan.dns2 = 0x08080808u;
    h.net.set_wan_state(wan);

    size_t mock_free_cells = 255;
    h.net.set_atm_tx_space_cb([](void* u) -> size_t { return *static_cast<size_t*>(u); }, &mock_free_cells);

    const uint8_t cli_mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x09};
    const uint8_t* ac_mac = h.net.config().ac_mac;
    const uint16_t sid = bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "otenet", false, true);

    // Build a 1000-byte TCP packet (needs 22 ATM cells + 28 bulk reserve = 50 slots).
    // With only 40 free slots, bulk packet MUST be dropped atomically (0 cells pushed!),
    // while a small LCP Echo-Request (2 cells, reserve=0) MUST succeed!
    std::vector<uint8_t> big_ip(1000, 0);
    big_ip[0] = 0x45; wr16(&big_ip[2], 1000); big_ip[8] = 64; big_ip[9] = 6;
    wr32(&big_ip[12], kDefaultLocalIp); wr32(&big_ip[16], kDefaultPeerIp);
    wr16(&big_ip[10], full_csum(big_ip.data(), 20));

    mock_free_cells = 40;
    h.atm_tx_cells.clear();
    h.dslam_sdus.clear();
    assert(!h.net.send_local_ipv4_to_peer(big_ip.data(), big_ip.size(), 5000000ULL));
    assert(h.atm_tx_cells.empty()); // Zero orphan PTI=0 cells pushed!
    assert(h.rx_reasm.empty());

    // Meanwhile, peer LCP Echo-Request -> Echo-Reply (control frame, reserve=0) succeeds even with only 6 free slots!
    mock_free_cells = 6;
    std::vector<uint8_t> echo_req = {9, 42, 0, 8, 0x11, 0x22, 0x33, 0x44};
    h.send_client_ppp(ac_mac, cli_mac, sid, 0xC021, echo_req, false, 8, 35, 5100000ULL);
    assert(h.dslam_sdus.size() == 1);
    assert(h.dslam_sdus[0][32] == 10 && h.dslam_sdus[0][33] == 42); // LCP Echo-Reply!

    // Adaptive LCP keepalive: periodic peer activity every 10 s keeps session Up indefinitely
    // without ever sending unsolicited Echo-Requests or timing out!
    mock_free_cells = 255;
    uint64_t now = 6000000ULL;
    for (int i = 0; i < 20; ++i) {
        now += 10000000ULL; // +10 s (< 15 s idle echo threshold)
        h.net.tick(now);
        // Peer sends a ping to BRAS
        std::vector<uint8_t> p(28, 0);
        p[0] = 0x45; wr16(&p[2], 28); p[8] = 64; p[9] = 1;
        wr32(&p[12], kDefaultPeerIp); wr32(&p[16], kDefaultLocalIp);
        wr16(&p[10], full_csum(p.data(), 20));
        p[20] = 8; wr16(&p[24], 1); wr16(&p[26], static_cast<uint16_t>(i));
        wr16(&p[22], full_csum(&p[20], 8));
        h.send_client_ppp(ac_mac, cli_mac, sid, 0x0021, p, false, 8, 35, now);
    }
    assert(h.net.stats(now).ppp_state == PppState::Up);
}

void test_ipv6_util_and_parsing() {
    using namespace spldsl::ipv6;
    Ipv6Addr a{};
    assert(parse_ipv6("2001:db8::1", a));
    char buf[48];
    format_ipv6(a, buf, sizeof(buf));
    assert(std::strcmp(buf, "2001:db8::1") == 0);

    assert(parse_ipv6("::", a) && a.is_zero());
    format_ipv6(a, buf, sizeof(buf));
    assert(std::strcmp(buf, "::") == 0);

    assert(parse_ipv6("fe80::1:2:3:4", a) && a.is_link_local());
    assert(!parse_ipv6("2001:db8:::1", a));
    assert(!parse_ipv6("2001:db8::1::2", a));
    assert(!parse_ipv6("1.2.3.4", a));
    assert(!parse_ipv6("2001:db8:12345::1", a));

    Ipv6Addr pfx{};
    assert(parse_ipv6_prefix64("fd53:504c:4453:1::/64", pfx) && pfx.is_ula() && pfx.has_zero_iid());
    assert(!parse_ipv6_prefix64("fd53:504c:4453:1::1/64", pfx)); // host bits set
    assert(!parse_ipv6_prefix64("fd53:504c:4453:1::/48", pfx));  // not /64
    assert(!parse_ipv6_prefix64("fe80::/64", pfx));              // link-local
    assert(!parse_ipv6_prefix64("ff02::/64", pfx));              // multicast
}

void test_ipv6cp_dhcp6_ndp_proxy_and_nat66() {
    using namespace spldsl::ipv6;
    TestHarness h;
    h.setup();

    struct V6Hooks {
        std::vector<std::vector<uint8_t>> wan_tx;
        std::vector<Ipv6Addr> wan_nh;
        std::vector<std::pair<std::array<uint8_t, 6>, bool>> mcast_ops;
    } v6;

    h.net.set_wan_ipv6_cbs(
        [](const uint8_t* pkt, size_t len, const Ipv6Addr& nh, void* u) -> bool {
            auto* s = static_cast<V6Hooks*>(u);
            s->wan_tx.emplace_back(pkt, pkt + len);
            s->wan_nh.push_back(nh);
            return true;
        },
        [](const uint8_t mac[6], bool add, void* u) -> bool {
            auto* s = static_cast<V6Hooks*>(u);
            std::array<uint8_t, 6> a{};
            std::memcpy(a.data(), mac, 6);
            s->mcast_ops.emplace_back(a, add);
            return true;
        },
        nullptr, &v6);

    WanState wan{};
    wan.up = true;
    wan.ip = 0xC0A80164u;
    wan.netmask = 0xFFFFFF00u;
    wan.gateway = 0xC0A80101u;
    wan.dns1 = 0x01010101u;
    wan.dns2 = 0x08080808u;
    wan.ipv6_up = true;
    assert(parse_ipv6("2001:db8:abcd:1::10", wan.ipv6_addr));
    assert(parse_ipv6("fe80::10", wan.ipv6_ll));
    assert(parse_ipv6("2001:db8:abcd:1::", wan.ipv6_prefix));
    assert(parse_ipv6("fe80::1", wan.ipv6_gateway));
    assert(parse_ipv6("2606:4700:4700::1111", wan.ipv6_dns1));
    uint8_t wmac[6] = {0x28, 0xCD, 0xC1, 0x11, 0x22, 0x33};
    std::memcpy(wan.wan_mac, wmac, 6);
    h.net.set_wan_state(wan);

    const uint8_t cli_mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x42};
    const uint8_t* ac_mac = h.net.config().ac_mac;
    const uint16_t sid = bring_up_pppoe_pap(h, cli_mac, "otenet@otenet.gr", "otenet", false, true);

    // Master sent IPv6CP Conf-Req during enter_ipcp_phase; find its ID or send our IPv6CP Conf-Req + Ack!
    uint8_t peer_iid[8] = {0x00, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55};
    std::vector<uint8_t> v6req = {1, 77, 0, 14, 1, 10};
    v6req.insert(v6req.end(), peer_iid, peer_iid + 8);
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x8057, v6req, false, 8, 35, 5000000ULL);
    // Master acks our IPv6CP Conf-Req.
    assert(!h.dslam_sdus.empty());
    assert(rd16(&h.dslam_sdus.back()[30]) == 0x8057 && h.dslam_sdus.back()[32] == 2);

    // Trigger Master to retransmit its IPv6CP Conf-Req so we know its req id, then ACK it!
    h.dslam_sdus.clear();
    h.net.tick(11000000ULL);
    uint8_t m_v6_id = 0;
    std::vector<uint8_t> m_v6_req;
    for (const auto& sdu : h.dslam_sdus) {
        if (sdu.size() >= 46 && rd16(&sdu[30]) == 0x8057 && sdu[32] == 1) {
            m_v6_id = sdu[33];
            m_v6_req.assign(sdu.begin() + 32, sdu.begin() + 46);
        }
    }
    assert(!m_v6_req.empty());
    m_v6_req[0] = 2; // Conf-Ack
    h.dslam_sdus.clear();
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x8057, m_v6_req, false, 8, 35, 11100000ULL);
    assert(h.net.stats(11100000ULL).ipv6cp_up);
    assert(h.net.stats(11100000ULL).ra_tx >= 1);

    // Outbound ICMPv6 Echo from downstream global host 2001:db8:abcd:1::42 -> 2606:4700:4700::1111
    Ipv6Addr host_v6{}, remote_v6{};
    assert(parse_ipv6("2001:db8:abcd:1::42", host_v6));
    assert(parse_ipv6("2606:4700:4700::1111", remote_v6));

    auto make_icmp6_echo = [](const Ipv6Addr& src, const Ipv6Addr& dst, uint8_t type, uint16_t id, uint16_t seq) {
        std::vector<uint8_t> pkt(kIpv6HdrLen + 16, 0);
        pkt[0] = 0x60;
        wr16(&pkt[4], 16);
        pkt[6] = kNextHdrIcmp6;
        pkt[7] = 64;
        std::memcpy(&pkt[8], src.b, 16);
        std::memcpy(&pkt[24], dst.b, 16);
        pkt[40] = type;
        wr16(&pkt[44], id);
        wr16(&pkt[46], seq);
        wr16(&pkt[42], ipv6_upper_checksum(src.b, dst.b, kNextHdrIcmp6, &pkt[40], 16));
        return pkt;
    };

    v6.wan_tx.clear();
    v6.mcast_ops.clear();
    auto out_echo = make_icmp6_echo(host_v6, remote_v6, kIcmp6EchoRequest, 0x1234, 1);
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0057, out_echo, false, 8, 35, 11200000ULL);
    assert(v6.wan_tx.size() == 1);
    assert(v6.wan_nh[0] == wan.ipv6_gateway);
    assert(v6.wan_tx[0][7] == 63); // Hop Limit decremented
    // Solicited-node multicast MAC 33:33:ff:00:00:42 added to CYW43 filter!
    assert(v6.mcast_ops.size() == 1 && v6.mcast_ops[0].second == true);
    assert(v6.mcast_ops[0].first[0] == 0x33 && v6.mcast_ops[0].first[1] == 0x33 &&
           v6.mcast_ops[0].first[2] == 0xFF && v6.mcast_ops[0].first[5] == 0x42);

    // Upstream router sends Neighbor Solicitation for 2001:db8:abcd:1::42 -> Master replies with Proxy NA!
    std::vector<uint8_t> ns(kIpv6HdrLen + 24, 0);
    ns[0] = 0x60; wr16(&ns[4], 24); ns[6] = kNextHdrIcmp6; ns[7] = 255;
    std::memcpy(&ns[8], wan.ipv6_gateway.b, 16);
    const Ipv6Addr sn = make_solicited_node_mcast(host_v6);
    std::memcpy(&ns[24], sn.b, 16);
    ns[40] = kIcmp6NeighborSolicit;
    std::memcpy(&ns[48], host_v6.b, 16);
    wr16(&ns[42], ipv6_upper_checksum(&ns[8], &ns[24], kNextHdrIcmp6, &ns[40], 24));
    v6.wan_tx.clear();
    assert(h.net.on_wan_rx_ipv6(ns.data(), ns.size(), 11300000ULL) == true);
    assert(v6.wan_tx.size() == 1);
    assert(v6.wan_tx[0][40] == kIcmp6NeighborAdvert);
    assert(std::memcmp(&v6.wan_tx[0][48], host_v6.b, 16) == 0);
    assert(std::memcmp(&v6.wan_tx[0][66], wmac, 6) == 0); // Master Wlan0 MAC in TLLA

    // NS for an UNKNOWN host in the same /64 MUST NOT be hijacked!
    Ipv6Addr other_host{};
    assert(parse_ipv6("2001:db8:abcd:1::99", other_host));
    std::memcpy(&ns[48], other_host.b, 16);
    assert(h.net.on_wan_rx_ipv6(ns.data(), ns.size(), 11310000ULL) == false);

    // Inbound ICMPv6 Echo Reply -> forwarded down PPPoE (0x0057)
    auto in_reply = make_icmp6_echo(remote_v6, host_v6, kIcmp6EchoReply, 0x1234, 1);
    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv6(in_reply.data(), in_reply.size(), 11400000ULL) == true);
    assert(h.dslam_sdus.size() == 1);
    assert(rd16(&h.dslam_sdus[0][30]) == 0x0057);
    assert(h.dslam_sdus[0][32 + 7] == 63); // Hop Limit decremented

    // Switch Master to NAT66 mode: outbound ULA packet translates to wan.ipv6_addr!
    DslamConfig nat_cfg = h.net.config();
    nat_cfg.ipv6_mode = Ipv6Mode::Nat66;
    h.net.set_config(nat_cfg);
    Ipv6Addr ula_host{};
    assert(parse_ipv6("fd53:504c:4453:1::77", ula_host));
    v6.wan_tx.clear();
    auto ula_echo = make_icmp6_echo(ula_host, remote_v6, kIcmp6EchoRequest, 0x2222, 3);
    h.send_client_ppp(ac_mac, cli_mac, sid, 0x0057, ula_echo, false, 8, 35, 11500000ULL);
    assert(v6.wan_tx.size() == 1);
    assert(std::memcmp(&v6.wan_tx[0][8], wan.ipv6_addr.b, 16) == 0);
    assert(ipv6_upper_checksum(&v6.wan_tx[0][8], &v6.wan_tx[0][24], kNextHdrIcmp6,
                               &v6.wan_tx[0][40], 16) == 0);
    const uint16_t mapped_id = rd16(&v6.wan_tx[0][44]);

    // Inbound NAT66 reply -> translated back to ULA host & original Echo ID!
    auto nat_rep = make_icmp6_echo(remote_v6, wan.ipv6_addr, kIcmp6EchoReply, mapped_id, 3);
    h.dslam_sdus.clear();
    assert(h.net.on_wan_rx_ipv6(nat_rep.data(), nat_rep.size(), 11600000ULL) == true);
    assert(h.dslam_sdus.size() == 1);
    assert(std::memcmp(&h.dslam_sdus[0][32 + 24], ula_host.b, 16) == 0);
    assert(rd16(&h.dslam_sdus[0][32 + 44]) == 0x2222);
    assert(ipv6_upper_checksum(&h.dslam_sdus[0][32 + 8], &h.dslam_sdus[0][32 + 24], kNextHdrIcmp6,
                               &h.dslam_sdus[0][32 + 40], 16) == 0);

    // Link-local upstream RDNSS (unroutable behind Master) MUST fall back to routable DNSv6!
    WanState ll_dns_wan = wan;
    assert(parse_ipv6("fe80::1", ll_dns_wan.ipv6_dns1));
    ll_dns_wan.ipv6_dns2 = {};
    h.net.set_wan_state(ll_dns_wan);
    const auto st_dns = h.net.stats(11700000ULL);
    assert(st_dns.ipv6_dns1 == kFallbackDns6Primary);
    assert(st_dns.ipv6_dns2 == kFallbackDns6Secondary);
}

} // namespace

int main() {
    test_crc32_and_md5();
    test_pppoe_pap_auth_and_vcmux();
    test_chap_md5_auth();
    test_napt_tcp_udp_icmp_and_mss();
    test_pvc_mismatch_and_g992_raw_hooks();
    test_atomic_aal5_tx_and_adaptive_lcp_keepalive();
    test_ipv6_util_and_parsing();
    test_ipv6cp_dhcp6_ndp_proxy_and_nat66();
    std::printf("test_dslam_net: ALL PASS\n");
    return 0;
}

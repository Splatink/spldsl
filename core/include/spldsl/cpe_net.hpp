#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/dslam_net.hpp"

namespace spldsl::cpe {

static constexpr uint32_t kDefaultLanIp    = 0xC0A82A01u; // 192.168.42.1
static constexpr uint32_t kDefaultLanMask  = 0xFFFFFF00u; // 255.255.255.0
static constexpr uint8_t  kDhcpPoolStart   = 100;         // .100 .. .115
static constexpr size_t   kMaxDhcpLeases   = 16;
static constexpr size_t   kMaxArpEntries   = 16;
static constexpr size_t   kMaxNdpEntries   = 16;
static constexpr size_t   kMaxCpeNaptEntries = 64;

enum class LanPort : uint8_t {
    Usb  = 0,
    Wifi = 1,
};

inline const char* lan_port_name(LanPort p) {
    return (p == LanPort::Wifi) ? "Wlan0" : "Usb0";
}

struct CpeConfig {
    bool enabled = true;
    uint8_t vpi = 8;
    uint16_t vci = 35;
    dslam::AtmEncap encap = dslam::AtmEncap::Auto;
    uint32_t lan_ip = kDefaultLanIp; // host byte order (/24 LAN gateway)
    bool ipv6_enabled = true;
    uint8_t lan_mac[6] = {0x02, 0x53, 0x50, 0x43, 0x50, 0x01};
    char username[dslam::kMaxPppUserLen + 1] = "otenet@otenet.gr";
    char password[dslam::kMaxPppPassLen + 1] = "otenet";
};

struct DhcpLease {
    bool used = false;
    uint8_t mac[6] = {};
    uint32_t ip = 0; // host byte order
    LanPort port = LanPort::Usb;
    uint64_t expires_us = 0;
    char hostname[24] = {};
};

struct ArpEntry {
    bool used = false;
    uint32_t ip = 0; // host byte order
    uint8_t mac[6] = {};
    LanPort port = LanPort::Usb;
    uint64_t last_seen_us = 0;
};

struct NdpEntry {
    bool used = false;
    ipv6::Ipv6Addr ip{};
    uint8_t mac[6] = {};
    LanPort port = LanPort::Usb;
    uint64_t last_seen_us = 0;
};

struct CpeNaptEntry {
    bool used = false;
    bool dns_proxy = false; // true when LAN client queried cfg_.lan_ip:53
    uint8_t proto = 0;      // 6=TCP, 17=UDP, 1=ICMP
    uint8_t tcp_state = 0;  // 0=init, 1=est, 2=closing
    uint32_t inner_ip = 0;
    uint16_t inner_port = 0;
    uint32_t remote_ip = 0;
    uint16_t remote_port = 0;
    uint16_t mapped_port = 0;
    uint64_t last_used_us = 0;
    uint32_t pkts_out = 0;
    uint32_t pkts_in = 0;
};

struct CpeStats {
    // ATM / AAL5
    uint32_t atm_rx_cells = 0;
    uint32_t atm_tx_cells = 0;
    uint32_t atm_pvc_mismatch = 0;
    uint32_t atm_tx_drops = 0;
    uint32_t aal5_rx_frames = 0;
    uint32_t aal5_tx_frames = 0;
    uint32_t aal5_crc_errors = 0;
    uint32_t aal5_len_errors = 0;
    uint32_t aal5_oversize_drops = 0;

    // PPPoE Client / PPP
    uint32_t padi_tx = 0;
    uint32_t pado_rx = 0;
    uint32_t padr_tx = 0;
    uint32_t pads_rx = 0;
    uint32_t padt_rx = 0;
    uint32_t padt_tx = 0;
    uint32_t lcp_rx = 0;
    uint32_t auth_ok = 0;
    uint32_t auth_fail = 0;
    uint32_t ipcp_rx = 0;
    uint32_t ppp_ip_rx = 0;
    uint32_t ppp_ip_tx = 0;
    uint16_t max_ip_rx_len = 0;
    uint16_t max_ip_tx_len = 0;

    // LAN / ARP / DHCP / NAPT
    uint32_t lan_rx_frames = 0;
    uint32_t lan_tx_frames = 0;
    uint32_t lan_tx_drops = 0;
    uint32_t arp_rx = 0;
    uint32_t arp_tx = 0;
    uint32_t dhcp_offers = 0;
    uint32_t dhcp_acks = 0;
    uint32_t dns_proxied = 0;
    uint32_t ip_local_icmp = 0;
    uint32_t napt_out_pkts = 0;
    uint32_t napt_in_pkts = 0;
    uint32_t napt_drops = 0;
    uint32_t napt_drop_mtu = 0;
    uint32_t napt_drop_frag = 0;
    uint32_t napt_drop_tx_full = 0;
    uint32_t napt_drop_other = 0;
    uint32_t napt_active = 0;
    uint32_t mss_clamped = 0;

    // IPv6 / IPv6CP / DHCPv6-PD / LAN SLAAC / NDP / Native Routing
    uint32_t ipv6cp_rx = 0;
    uint32_t ppp_ipv6_rx = 0;
    uint32_t ppp_ipv6_tx = 0;
    uint32_t dhcp6_tx = 0;
    uint32_t dhcp6_rx = 0;
    uint32_t lan_ra_tx = 0;
    uint32_t lan_rs_rx = 0;
    uint32_t lan_ns_rx = 0;
    uint32_t lan_na_tx = 0;
    uint32_t ipv6_local_icmp = 0;
    uint32_t ipv6_fwd_out = 0;
    uint32_t ipv6_fwd_in = 0;
    uint32_t ipv6_drops = 0;
    uint32_t ndp_active = 0;

    // Live session snapshot
    dslam::PppState ppp_state = dslam::PppState::Idle;
    bool ipcp_up = false;
    bool ipv6cp_up = false;
    bool ipv6_enabled = true;
    uint8_t our_iid[8] = {};
    uint8_t peer_iid[8] = {};
    ipv6::Ipv6Addr lan_ipv6_prefix{};
    ipv6::Ipv6Addr lan_ipv6_addr{};
    ipv6::Ipv6Addr lan_ipv6_ll{};
    ipv6::Ipv6Addr wan_ipv6_dns1{};
    ipv6::Ipv6Addr wan_ipv6_dns2{};
    dslam::AtmEncap active_encap = dslam::AtmEncap::LlcSnap;
    dslam::AuthProto auth_proto = dslam::AuthProto::Pap;
    uint16_t session_id = 0;
    uint16_t peer_mru = dslam::kDefaultPppMru;
    uint8_t ac_mac[6] = {};
    char ac_name[dslam::kMaxAcNameLen + 1] = {};
    uint32_t wan_ip = 0;
    uint32_t wan_peer_ip = 0;
    uint32_t wan_dns1 = 0;
    uint32_t wan_dns2 = 0;
    uint32_t session_uptime_sec = 0;
    dslam::SeenPvc seen_pvcs[dslam::kMaxSeenPvcs] = {};
};

using LanTxEthFn = bool (*)(LanPort port, const uint8_t* eth_frame, size_t len, void* user);

// Core 0 Slave CPE networking engine:
//   DSL side: ATM PVC demux -> AAL5 SAR -> RFC 2684 (LLC/SNAP or VC-MUX)
//             -> PPPoE Client (RFC 2516) -> PPP LCP / PAP / CHAP-MD5 / IPCP
//   LAN side: Unified L2/L3 router for USB Ethernet (CDC-NCM) + Wi-Fi SoftAP
//             -> ARP responder + RFC 2131 DHCPv4 server + transparent UDP/53 DNS proxy
//             -> IPv4 NAPT (masquerade, 1024 B TCP MSS clamp, DF=0 fragmentation, traceroute)
class CpeNet {
public:
    void init(const CpeConfig& cfg,
              dslam::AtmTxCellFn atm_tx_fn,
              LanTxEthFn lan_tx_fn,
              dslam::EventLogFn log_fn = nullptr,
              void* user = nullptr);

    void set_local_icmp_reply_cb(dslam::LocalIcmpReplyFn fn, void* user = nullptr) {
        icmp_reply_fn_ = fn;
        icmp_reply_user_ = user;
    }

    void set_local_icmp6_reply_cb(dslam::LocalIcmp6ReplyFn fn, void* user = nullptr) {
        icmp6_reply_fn_ = fn;
        icmp6_reply_user_ = user;
    }

    void set_atm_tx_space_cb(dslam::AtmTxSpaceFn fn, void* user = nullptr) {
        atm_tx_space_fn_ = fn;
        atm_tx_space_user_ = user;
    }

    void set_config(const CpeConfig& cfg);
    const CpeConfig& config() const { return cfg_; }

    // Notify DSL Showtime state changes (dials PPPoE on Showtime, tears down on link loss).
    void on_dsl_link_state(bool showtime, uint64_t now_us);

    // Feed a raw 53-byte ATM cell received from Core 1 (G.992.2 or TDD/CSS).
    void on_rx_atm_cell(const uint8_t cell[g992::kAtmCellBytes], uint64_t now_us);

    // Feed a raw Ethernet frame received from a LAN port (USB CDC-NCM or Wi-Fi SoftAP).
    void on_lan_rx_eth(LanPort port, const uint8_t* eth_frame, size_t len, uint64_t now_us);

    // Send a locally originated ICMP Echo Request (from Slave CLI `ping <A.B.C.D>`).
    // Routes to LAN if dst_ip is in LAN /24, otherwise over PPPoE WAN.
    bool send_local_icmp_echo(uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us);

    // Send a locally originated ICMPv6 Echo Request (from Slave CLI `ping <ipv6>`).
    bool send_local_icmp6_echo(const ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq, uint64_t now_us);

    // Periodic timer tick (PADI/PADR/LCP/PAP/IPCP retries, LCP echo keepalives, DHCP/ARP/NAPT aging).
    void tick(uint64_t now_us);

    // Terminate active PPPoE session gracefully (sends PADT) and redial if DSL is in Showtime.
    void clear_pppoe_session(uint64_t now_us);

    // Reset relative statistics counters (preserves live session/leases).
    void clear_counters();

    CpeStats stats(uint64_t now_us) const;
    const CpeNaptEntry* napt_table() const { return napt_; }
    static constexpr size_t napt_capacity() { return kMaxCpeNaptEntries; }
    const DhcpLease* dhcp_leases() const { return leases_; }
    static constexpr size_t dhcp_capacity() { return kMaxDhcpLeases; }
    const NdpEntry* ndp_table() const { return ndp_; }
    static constexpr size_t ndp_capacity() { return kMaxNdpEntries; }

private:
    static constexpr uint16_t kEthTypeIpv4      = 0x0800;
    static constexpr uint16_t kEthTypeArp       = 0x0806;
    static constexpr uint16_t kEthTypePppoeDisc = 0x8863;
    static constexpr uint16_t kEthTypePppoeSess = 0x8864;

    static constexpr uint16_t kPppProtoIp     = 0x0021;
    static constexpr uint16_t kPppProtoIpv6   = 0x0057;
    static constexpr uint16_t kPppProtoLcp    = 0xC021;
    static constexpr uint16_t kPppProtoPap    = 0xC023;
    static constexpr uint16_t kPppProtoChap   = 0xC223;
    static constexpr uint16_t kPppProtoIpcp   = 0x8021;
    static constexpr uint16_t kPppProtoIpv6cp = 0x8057;

    static constexpr uint64_t kDiscRetryUs       = 5000000ULL;    // 5 s (accommodates 7.8 kbps CSS-SF4)
    static constexpr uint64_t kPppRetryUs        = 5000000ULL;    // 5 s
    static constexpr uint8_t  kPppMaxRetries     = 10;
    static constexpr uint64_t kLcpEchoIntervalUs = 15000000ULL;   // 15 s idle before probing
    static constexpr uint8_t  kLcpEchoMaxMissed  = 5;             // 75 s silence -> down
    static constexpr uint64_t kAuthFailBackoffUs = 5000000ULL;    // 5 s after auth failure
    static constexpr size_t   kCtrlReserveCells  = 12;
    static constexpr size_t   kBulkReserveCells  = 28;
    static constexpr uint64_t kDhcpLeaseUs       = 3600000000ULL; // 1 hour
    static constexpr uint64_t kArpTimeoutUs      = 300000000ULL;  // 5 min
    static constexpr uint64_t kNdpTimeoutUs      = 300000000ULL;  // 5 min
    static constexpr uint64_t kLanRaIntervalUs   = 30000000ULL;   // 30 s periodic LAN RA
    static constexpr uint64_t kWanRsRetryUs      = 4000000ULL;    // 4 s WAN RS retry
    static constexpr uint64_t kDhcp6RetryUs      = 4000000ULL;    // 4 s DHCPv6-PD retry
    static constexpr uint64_t kNaptTcpEstTimeoutUs  = 1800000000ULL; // 30 min
    static constexpr uint64_t kNaptTcpInitTimeoutUs = 30000000ULL;   // 30 s
    static constexpr uint64_t kNaptUdpTimeoutUs     = 60000000ULL;   // 60 s
    static constexpr uint64_t kNaptIcmpTimeoutUs    = 30000000ULL;   // 30 s

    static constexpr size_t kAal5BufCap = ((dslam::kMaxAal5SduBytes + 8 + 47) / 48) * 48; // 1632 B

    void log_event(const char* fmt, ...);
    void record_seen_pvc(uint8_t vpi, uint16_t vci);

    // DSL AAL5 & RFC 2684
    void handle_aal5_frame(const uint8_t* sdu, size_t len, uint64_t now_us);
    bool send_dsl_eth_frame(const uint8_t dst_mac[6], uint16_t ethertype,
                            const uint8_t* payload, size_t payload_len,
                            size_t reserve_cells = 0);
    bool send_aal5_sdu(const uint8_t* sdu, size_t len, size_t reserve_cells = 0);

    // PPPoE Client & PPP
    void reset_ppp_session();
    void start_discovery(uint64_t now_us);
    void send_padi(uint64_t now_us);
    void send_padr(uint64_t now_us);
    void send_padt();
    void handle_pppoe_discovery(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    void handle_pppoe_session(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_pppoe_frame(const uint8_t dst_mac[6], uint16_t ethertype, uint8_t code,
                          uint16_t session_id, const uint8_t* payload, size_t len,
                          size_t reserve_cells = 0);
    bool send_ppp_packet(uint16_t proto, const uint8_t* data, size_t len, size_t reserve_cells = 0);

    void handle_lcp(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_pap(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_chap(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_ipcp(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_ipv6cp(const uint8_t* data, size_t len, uint64_t now_us);
    void send_lcp_conf_req(uint64_t now_us, bool retransmit = false);
    void send_lcp_proto_reject(uint16_t rejected_proto, const uint8_t* info, size_t info_len);
    void send_lcp_echo_req(uint64_t now_us);
    void send_pap_auth_req(uint64_t now_us, bool retransmit = false);
    void send_ipcp_conf_req(uint64_t now_us, bool retransmit = false);
    void send_ipv6cp_conf_req(uint64_t now_us, bool retransmit = false);
    void check_lcp_open(uint64_t now_us);
    void enter_ipcp_phase(uint64_t now_us);
    void check_ipcp_open(uint64_t now_us);
    void check_ipv6cp_open(uint64_t now_us);

    // LAN L2/L3 (ARP, DHCPv4, local ICMP, LAN forwarding, NAPT)
    bool is_lan_ip(uint32_t ip) const {
        return (ip & kDefaultLanMask) == (cfg_.lan_ip & kDefaultLanMask);
    }
    void arp_learn(uint32_t ip, const uint8_t mac[6], LanPort port, uint64_t now_us);
    const ArpEntry* arp_lookup(uint32_t ip, uint64_t now_us) const;
    void send_arp_request(uint32_t target_ip);
    void handle_lan_arp(LanPort port, const uint8_t* payload, size_t len, uint64_t now_us);
    void handle_lan_ipv4(LanPort port, const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    void handle_dhcp_packet(LanPort port, const uint8_t src_mac[6],
                            const uint8_t* bootp, size_t len, uint64_t now_us);
    uint32_t alloc_dhcp_ip(const uint8_t mac[6], LanPort port, const char* host,
                           uint32_t requested_ip, uint64_t now_us);
    bool send_lan_eth(LanPort port, const uint8_t dst_mac[6], uint16_t ethertype,
                      const uint8_t* payload, size_t payload_len);
    bool send_lan_ipv4(uint32_t dst_ip, const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_lan_ipv4_direct(LanPort port, const uint8_t dst_mac[6], const uint8_t* pkt, size_t len);
    void send_lan_icmp_time_exceeded(LanPort port, const uint8_t dst_mac[6],
                                     const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl);

    // WAN IPv4 & NAPT
    void handle_ppp_ipv4(const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_ipv4_to_pppoe(const uint8_t* pkt, size_t len);
    bool send_ipv4_fragmented_to_pppoe(const uint8_t* pkt, size_t len, uint8_t ihl);
    CpeNaptEntry* find_or_alloc_napt_out(uint8_t proto, uint32_t inner_ip, uint16_t inner_port,
                                         uint32_t remote_ip, uint16_t remote_port,
                                         bool dns_proxy, uint64_t now_us);
    CpeNaptEntry* find_napt_in(uint8_t proto, uint16_t mapped_port, uint32_t remote_ip,
                               uint16_t remote_port, uint64_t now_us);
    bool is_napt_expired(const CpeNaptEntry& e, uint64_t now_us) const;
    uint16_t alloc_mapped_port(uint8_t proto);
    bool clamp_tcp_mss(uint8_t* ip_pkt, size_t len, uint8_t ihl, uint16_t max_mss);

    // IPv6 WAN (RS/RA, DHCPv6-PD) & LAN (NDP, RA/SLAAC, Stateless DHCPv6, Native Forwarding)
    enum class Dhcp6State : uint8_t {
        Idle = 0,
        Soliciting = 1,
        Requesting = 2,
        Bound = 3,
        Renewing = 4,
    };
    ipv6::Ipv6Addr lan_ipv6_ll() const;
    ipv6::Ipv6Addr lan_ipv6_global() const;
    bool is_lan_ipv6(const ipv6::Ipv6Addr& addr) const;
    void ndp_learn(const ipv6::Ipv6Addr& ip, const uint8_t mac[6], LanPort port, uint64_t now_us);
    const NdpEntry* ndp_lookup(const ipv6::Ipv6Addr& ip, uint64_t now_us) const;
    void send_lan_ns(const ipv6::Ipv6Addr& target);
    void send_lan_na(LanPort port, const uint8_t dst_mac[6], const ipv6::Ipv6Addr& dst_ip,
                     const ipv6::Ipv6Addr& target, bool solicited);
    void send_lan_ra_port(LanPort port, const uint8_t dst_mac[6], const ipv6::Ipv6Addr& dst_ip, uint64_t now_us);
    void send_lan_ra_all(uint64_t now_us);
    void handle_lan_ipv6(LanPort port, const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    void handle_lan_dhcp6_info(LanPort port, const uint8_t src_mac[6], const uint8_t* ipv6_pkt, size_t len);
    bool send_lan_ipv6(const ipv6::Ipv6Addr& dst_ip, const uint8_t* pkt, size_t len, uint64_t now_us);
    void flush_pending_ipv6(const ipv6::Ipv6Addr& ip, const uint8_t mac[6], LanPort port);
    void send_lan_icmp6_error(LanPort port, const uint8_t dst_mac[6], uint8_t type, uint8_t code,
                              uint32_t param, const uint8_t* orig_pkt, size_t orig_len);
    void send_wan_icmp6_error(uint8_t type, uint8_t code, uint32_t param,
                              const uint8_t* orig_pkt, size_t orig_len);

    bool send_ipv6_to_pppoe(const uint8_t* pkt, size_t len);
    void handle_ppp_ipv6(const uint8_t* pkt, size_t len, uint64_t now_us);
    void send_wan_rs(uint64_t now_us);
    void send_wan_dhcp6(uint8_t msg_type, uint64_t now_us);
    void handle_wan_dhcp6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us);

    CpeConfig cfg_{};
    dslam::AtmTxCellFn atm_tx_fn_ = nullptr;
    LanTxEthFn lan_tx_fn_ = nullptr;
    dslam::EventLogFn log_fn_ = nullptr;
    void* user_ = nullptr;
    dslam::LocalIcmpReplyFn icmp_reply_fn_ = nullptr;
    void* icmp_reply_user_ = nullptr;
    dslam::LocalIcmp6ReplyFn icmp6_reply_fn_ = nullptr;
    void* icmp6_reply_user_ = nullptr;
    dslam::AtmTxSpaceFn atm_tx_space_fn_ = nullptr;
    void* atm_tx_space_user_ = nullptr;

    bool dsl_showtime_ = false;

    // AAL5 RX reassembly buffer
    uint8_t aal5_rx_buf_[kAal5BufCap] = {};
    size_t aal5_rx_len_ = 0;
    bool aal5_rx_overflow_ = false;

    // Shared Core 0 scratch TX buffers (never placed on stack)
    uint8_t tx_sdu_buf_[kAal5BufCap] = {};
    uint8_t tx_ip_buf_[1520] = {};
    uint8_t tx_frag_buf_[1520] = {};
    uint8_t tx_eth_buf_[1536] = {};

    // PPPoE / PPP client state
    dslam::PppState ppp_state_ = dslam::PppState::Idle;
    dslam::AtmEncap active_encap_ = dslam::AtmEncap::LlcSnap;
    dslam::AuthProto auth_proto_ = dslam::AuthProto::Pap;
    bool peer_auth_required_ = true;
    bool have_pado_ = false;
    uint16_t session_id_ = 0;
    uint32_t host_uniq_ = 0x53504C01u;
    uint8_t ac_mac_[6] = {};
    char ac_name_[dslam::kMaxAcNameLen + 1] = {};
    uint8_t ac_cookie_[64] = {};
    size_t ac_cookie_len_ = 0;

    uint16_t our_mru_ = dslam::kDefaultPppMru;
    uint16_t peer_mru_ = dslam::kDefaultPppMru;
    uint32_t our_magic_ = 0x43504501u;
    uint32_t peer_magic_ = 0;
    uint8_t ppp_next_id_ = 1;
    bool lcp_send_mru_ = true;
    bool lcp_send_magic_ = true;

    uint64_t disc_timer_us_ = 0;
    uint64_t retry_after_us_ = 0;

    uint8_t lcp_req_id_ = 0;
    bool lcp_our_acked_ = false;
    bool lcp_peer_acked_ = false;
    uint8_t lcp_retries_ = 0;
    uint64_t lcp_timer_us_ = 0;

    uint64_t echo_timer_us_ = 0;
    uint8_t echo_missed_ = 0;
    uint8_t echo_req_id_ = 0;

    uint8_t pap_req_id_ = 0;
    uint8_t auth_retries_ = 0;
    uint64_t auth_timer_us_ = 0;

    uint8_t ipcp_req_id_ = 0;
    bool ipcp_our_acked_ = false;
    bool ipcp_peer_acked_ = false;
    bool ipcp_logged_up_ = false;
    bool ipcp_want_dns1_ = true;
    bool ipcp_want_dns2_ = true;
    uint8_t ipcp_retries_ = 0;
    uint64_t ipcp_timer_us_ = 0;

    uint32_t wan_ip_ = 0;
    uint32_t wan_peer_ip_ = 0;
    uint32_t wan_dns1_ = 0;
    uint32_t wan_dns2_ = 0;
    uint64_t session_up_us_ = 0;

    // IPv6CP / WAN RS-RA / DHCPv6-PD / LAN SLAAC state
    uint8_t our_iid_[8] = {};
    uint8_t peer_iid_[8] = {};
    uint8_t ipv6cp_req_id_ = 0;
    bool ipv6cp_our_acked_ = false;
    bool ipv6cp_peer_acked_ = false;
    bool ipv6cp_rejected_ = false;
    uint8_t ipv6cp_retries_ = 0;
    uint64_t ipv6cp_timer_us_ = 0;

    bool wan_ra_received_ = false;
    uint64_t wan_rs_timer_us_ = 0;
    uint16_t wan_ipv6_mtu_ = dslam::kDefaultPppMru;

    Dhcp6State dhcp6_state_ = Dhcp6State::Idle;
    uint32_t dhcp6_txid_ = 1;
    uint32_t dhcp6_iaid_ = 0x53504C01u;
    uint8_t dhcp6_server_duid_[32] = {};
    uint16_t dhcp6_server_duid_len_ = 0;
    uint64_t dhcp6_timer_us_ = 0;
    uint64_t dhcp6_renew_us_ = 0;
    uint64_t dhcp6_last_reply_us_ = 0;

    ipv6::Ipv6Addr lan_ipv6_prefix_{};
    ipv6::Ipv6Addr prev_lan_ipv6_prefix_{};
    uint8_t prev_prefix_deprecate_count_ = 0;
    uint8_t lan_ra_burst_ = 0;
    uint64_t lan_ra_timer_us_ = 0;
    ipv6::Ipv6Addr wan_ipv6_dns1_{};
    ipv6::Ipv6Addr wan_ipv6_dns2_{};

    // Pending IPv6 packet queue while waiting for LAN NDP resolution (2 slots)
    struct PendingIpv6 {
        bool used = false;
        ipv6::Ipv6Addr dst{};
        uint16_t len = 0;
        uint64_t queued_us = 0;
        uint8_t pkt[1500] = {};
    };
    PendingIpv6 pending_v6_[2] = {};

    // LAN ARP, NDP, DHCP leases, and NAPT table
    ArpEntry arp_[kMaxArpEntries] = {};
    NdpEntry ndp_[kMaxNdpEntries] = {};
    DhcpLease leases_[kMaxDhcpLeases] = {};
    CpeNaptEntry napt_[kMaxCpeNaptEntries] = {};
    uint16_t next_napt_port_ = 49152;
    uint16_t ip_id_counter_ = 1;

    CpeStats stats_{};
};

} // namespace spldsl::cpe

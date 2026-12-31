#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/g992_2_phy.hpp"
#include "spldsl/ipv6_util.hpp"

namespace spldsl::dslam {

static constexpr size_t kMaxPppAccounts = 4;
static constexpr size_t kMaxPppUserLen = 32;
static constexpr size_t kMaxPppPassLen = 32;
static constexpr size_t kMaxAcNameLen = 32;
static constexpr size_t kMaxNaptEntries = 128;
static constexpr size_t kMaxNdpProxyEntries = 8;
static constexpr size_t kMaxNat66Entries = 64;
static constexpr size_t kMaxSeenPvcs = 4;
static constexpr size_t kMaxAal5SduBytes = 1600;
static constexpr uint16_t kDefaultPppMru = 1492;
static constexpr uint32_t kDefaultLocalIp = 0x64400001u; // 100.64.0.1 (RFC 6598 CG-NAT)
static constexpr uint32_t kDefaultPeerIp  = 0x64400002u; // 100.64.0.2
static constexpr const char* kDefaultPppUser = "otenet@otenet.gr";
static constexpr const char* kDefaultPppPass = "otenet";

enum class AtmEncap : uint8_t {
    Auto = 0,
    LlcSnap = 1,
    VcMux = 2,
};

enum class PppState : uint8_t {
    Idle = 0,
    Discovery = 1,
    LcpNegotiating = 2,
    Authenticating = 3,
    IpcpNegotiating = 4,
    Up = 5,
};

enum class AuthProto : uint8_t {
    Pap = 0,
    ChapMd5 = 1,
};

struct PppAccount {
    char username[kMaxPppUserLen + 1] = {};
    char password[kMaxPppPassLen + 1] = {};
    bool active() const { return username[0] != '\0'; }
};

struct DslamConfig {
    bool enabled = true;
    uint8_t vpi = 8;
    uint16_t vci = 35;
    AtmEncap encap = AtmEncap::Auto;
    uint32_t local_ip = kDefaultLocalIp; // host byte order
    uint32_t peer_ip = kDefaultPeerIp;   // host byte order
    ipv6::Ipv6Mode ipv6_mode = ipv6::Ipv6Mode::NdpProxy;
    ipv6::Ipv6Addr ipv6_ula_prefix = ipv6::kDefaultUlaPrefix;
    uint8_t ac_mac[6] = {0x02, 0x53, 0x50, 0x44, 0x53, 0x01};
    char ac_name[kMaxAcNameLen + 1] = "SPLDSL-DSLAM";
    PppAccount accounts[kMaxPppAccounts] = {
        {"otenet@otenet.gr", "otenet"},
        {},
        {},
        {},
    };
};

struct WanState {
    bool up = false;
    uint32_t ip = 0;      // host byte order
    uint32_t netmask = 0; // host byte order
    uint32_t gateway = 0; // host byte order
    uint32_t dns1 = 0;    // host byte order
    uint32_t dns2 = 0;    // host byte order

    // IPv6 WAN state (from Wlan0 SLAAC / RA)
    bool ipv6_up = false;
    ipv6::Ipv6Addr ipv6_addr{};    // Master's own Wlan0 global unicast IPv6
    ipv6::Ipv6Addr ipv6_ll{};      // Master's own Wlan0 link-local IPv6
    ipv6::Ipv6Addr ipv6_prefix{};  // Learned upstream /64 prefix (low 64 bits zero)
    ipv6::Ipv6Addr ipv6_gateway{}; // Upstream default router link-local
    ipv6::Ipv6Addr ipv6_dns1{};
    ipv6::Ipv6Addr ipv6_dns2{};
    uint8_t wan_mac[6] = {};       // Master's Wlan0 MAC (used for Proxy NA TLLA)
};

struct NdpProxyEntry {
    bool used = false;
    ipv6::Ipv6Addr addr{};
    uint64_t last_seen_us = 0;
    uint32_t ns_proxied = 0;
    uint32_t pkts_out = 0;
    uint32_t pkts_in = 0;
};

struct Nat66Entry {
    bool used = false;
    uint8_t next_hdr = 0;  // 6=TCP, 17=UDP, 58=ICMPv6
    uint8_t tcp_state = 0; // 0=init, 1=est, 2=closing
    ipv6::Ipv6Addr inner_ip{};
    uint16_t inner_port = 0;
    ipv6::Ipv6Addr remote_ip{};
    uint16_t remote_port = 0;
    uint16_t mapped_port = 0;
    uint64_t last_used_us = 0;
    uint32_t pkts_out = 0;
    uint32_t pkts_in = 0;
};

struct SeenPvc {
    uint8_t vpi = 0;
    uint16_t vci = 0;
    uint32_t cells = 0;
};

struct NaptEntry {
    bool used = false;
    uint8_t proto = 0;     // 6=TCP, 17=UDP, 1=ICMP
    uint8_t tcp_state = 0; // 0=init, 1=est, 2=closing
    uint32_t inner_ip = 0;
    uint16_t inner_port = 0;
    uint32_t remote_ip = 0;
    uint16_t remote_port = 0;
    uint16_t mapped_port = 0;
    uint64_t last_used_us = 0;
    uint32_t pkts_out = 0;
    uint32_t pkts_in = 0;
};

struct DslamStats {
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

    // PPPoE / PPP
    uint32_t padi_rx = 0;
    uint32_t pado_tx = 0;
    uint32_t padr_rx = 0;
    uint32_t pads_tx = 0;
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

    // IPv4 / NAPT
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

    // IPv6 / IPv6CP / DHCPv6-PD / NDP Proxy / NAT66
    uint32_t ipv6cp_rx = 0;
    uint32_t ppp_ipv6_rx = 0;
    uint32_t ppp_ipv6_tx = 0;
    uint32_t rs_rx = 0;
    uint32_t ra_tx = 0;
    uint32_t dhcp6_rx = 0;
    uint32_t dhcp6_tx = 0;
    uint32_t ndp_ns_proxied = 0;
    uint32_t ndp_na_tx = 0;
    uint32_t ipv6_local_icmp = 0;
    uint32_t ipv6_fwd_out = 0;
    uint32_t ipv6_fwd_in = 0;
    uint32_t ipv6_drops = 0;
    uint32_t ndp_proxy_active = 0;
    uint32_t nat66_active = 0;

    // Live session snapshot
    PppState ppp_state = PppState::Idle;
    bool ipcp_up = false;
    bool ipv6cp_up = false;
    ipv6::Ipv6Mode ipv6_mode = ipv6::Ipv6Mode::NdpProxy;
    uint8_t our_iid[8] = {};
    uint8_t peer_iid[8] = {};
    ipv6::Ipv6Addr delegated_prefix{};
    bool delegated_is_global = false;
    ipv6::Ipv6Addr ipv6_dns1{};
    ipv6::Ipv6Addr ipv6_dns2{};
    AtmEncap active_encap = AtmEncap::LlcSnap;
    AuthProto auth_proto = AuthProto::Pap;
    uint16_t session_id = 0;
    uint16_t peer_mru = kDefaultPppMru;
    uint8_t peer_mac[6] = {};
    char peer_user[kMaxPppUserLen + 1] = {};
    uint32_t session_uptime_sec = 0;
    SeenPvc seen_pvcs[kMaxSeenPvcs] = {};
};

using AtmTxCellFn = bool (*)(const uint8_t cell[g992::kAtmCellBytes], void* user);
using AtmTxSpaceFn = size_t (*)(void* user);
using WanTxIpv4Fn = bool (*)(const uint8_t* ip_pkt, size_t len, uint32_t next_hop_ip, void* user);
using WanTxIpv6Fn = bool (*)(const uint8_t* ipv6_pkt, size_t len, const ipv6::Ipv6Addr& next_hop, void* user);
using WanMcastFilterFn = bool (*)(const uint8_t mac[6], bool add, void* user);
using EventLogFn = void (*)(const char* msg, void* user);
using LocalIcmpReplyFn = void (*)(uint32_t src_ip, uint16_t id, uint16_t seq, uint8_t ttl, uint64_t now_us, void* user);
using LocalIcmp6ReplyFn = void (*)(const ipv6::Ipv6Addr& src_ip, uint16_t id, uint16_t seq, uint8_t hop_limit, uint64_t now_us, void* user);

// Portable IEEE 802.3 / ITU-T I.363.5 AAL5 CRC-32 (big-endian bit order, poly 0x04C11DB7).
uint32_t aal5_crc32(const uint8_t* data, size_t len);

// Portable RFC 1321 MD5 (used for CHAP-MD5 verification).
void md5_digest(const uint8_t* data, size_t len, uint8_t out[16]);

// IPv4 address formatting helper (host byte order -> "a.b.c.d").
void format_ipv4(uint32_t ip, char* out, size_t out_len);
bool parse_ipv4(const char* str, uint32_t& out_ip);

const char* ppp_state_name(PppState st);
const char* atm_encap_name(AtmEncap enc);

// Core 0 DSLAM networking engine:
//   ATM PVC demux -> AAL5 SAR -> RFC 2684 (LLC/SNAP or VC-MUX)
//   -> PPPoE Access Concentrator (RFC 2516)
//   -> PPP LCP / PAP / CHAP-MD5 / IPCP + DNS
//   -> IPv4 NAPT (masquerade) <-> Wi-Fi WAN uplink
class DslamNet {
public:
    void init(const DslamConfig& cfg,
              AtmTxCellFn atm_tx_fn,
              WanTxIpv4Fn wan_tx_fn,
              EventLogFn log_fn = nullptr,
              void* user = nullptr);

    void set_local_icmp_reply_cb(LocalIcmpReplyFn fn, void* user = nullptr) {
        icmp_reply_fn_ = fn;
        icmp_reply_user_ = user;
    }

    void set_wan_ipv6_cbs(WanTxIpv6Fn tx_fn,
                          WanMcastFilterFn mcast_fn = nullptr,
                          LocalIcmp6ReplyFn icmp6_cb = nullptr,
                          void* user = nullptr) {
        wan_tx_ipv6_fn_ = tx_fn;
        wan_mcast_fn_ = mcast_fn;
        icmp6_reply_fn_ = icmp6_cb;
        wan_ipv6_user_ = user;
    }

    // Optional callback returning available free cell slots in the ATM TX ring.
    // When set, send_aal5_sdu() enforces atomic all-or-nothing frame enqueue (never
    // pushing partial AAL5 frames) and reserves headroom for PPP/LCP control traffic.
    void set_atm_tx_space_cb(AtmTxSpaceFn fn, void* user = nullptr) {
        atm_tx_space_fn_ = fn;
        atm_tx_space_user_ = user;
    }

    void set_config(const DslamConfig& cfg);
    const DslamConfig& config() const { return cfg_; }

    void set_wan_state(const WanState& wan);
    const WanState& wan_state() const { return wan_; }

    // Notify DSL Showtime state changes (tears down session cleanly on link loss).
    void on_dsl_link_state(bool showtime, uint64_t now_us);

    // Feed a raw 53-byte ATM cell received from Core 1.
    void on_rx_atm_cell(const uint8_t cell[g992::kAtmCellBytes], uint64_t now_us);

    // Inspect an IPv4 packet received from the Wi-Fi WAN interface.
    // Returns true if consumed and forwarded via NAPT to the PPPoE client;
    // returns false if lwIP should handle it locally (DHCP, local ping, etc.).
    bool on_wan_rx_ipv4(const uint8_t* ip_pkt, size_t len, uint64_t now_us);

    // Inspect an IPv6 packet received from the Wi-Fi WAN interface.
    // Handles NDP Proxy Neighbor Solicitations, NDP Proxy downstream forwarding,
    // and NAT66 return translations. Returns true if consumed.
    bool on_wan_rx_ipv6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us);

    // Inject an IPv4 packet originated locally on Master destined to the PPPoE peer (e.g. CLI ping).
    bool send_local_ipv4_to_peer(const uint8_t* ip_pkt, size_t len, uint64_t now_us);

    // Inject an IPv6 packet originated locally on Master destined to the PPPoE peer or delegated LAN.
    bool send_local_ipv6_to_peer(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us);

    // Returns true if dst should be routed down the active PPPoE IPv6 session rather than Wlan0.
    bool is_peer_ipv6_dest(const ipv6::Ipv6Addr& dst) const;

    // Effective IPv6 /64 prefix currently delegated (or ready to delegate) to the PPPoE peer.
    ipv6::Ipv6Addr active_delegated_prefix(bool* out_is_global = nullptr) const;

    // Periodic timer tick (LCP/CHAP/IPCP retransmits, LCP echo keepalives, NAPT aging).
    void tick(uint64_t now_us);

    // Terminate any active PPPoE session gracefully (sends PADT).
    void clear_pppoe_session(uint64_t now_us);

    // Reset relative statistics counters (preserves live session state).
    void clear_counters();

    DslamStats stats(uint64_t now_us) const;
    const NaptEntry* napt_table() const { return napt_; }
    static constexpr size_t napt_capacity() { return kMaxNaptEntries; }
    const NdpProxyEntry* ndp_proxy_table() const { return ndp_proxy_; }
    static constexpr size_t ndp_proxy_capacity() { return kMaxNdpProxyEntries; }
    const Nat66Entry* nat66_table() const { return nat66_; }
    static constexpr size_t nat66_capacity() { return kMaxNat66Entries; }

private:
    static constexpr uint16_t kEthTypePppoeDisc = 0x8863;
    static constexpr uint16_t kEthTypePppoeSess = 0x8864;

    static constexpr uint16_t kPppProtoIp    = 0x0021;
    static constexpr uint16_t kPppProtoIpv6  = 0x0057;
    static constexpr uint16_t kPppProtoLcp   = 0xC021;
    static constexpr uint16_t kPppProtoPap   = 0xC023;
    static constexpr uint16_t kPppProtoChap  = 0xC223;
    static constexpr uint16_t kPppProtoIpcp  = 0x8021;
    static constexpr uint16_t kPppProtoIpv6cp = 0x8057;

    static constexpr uint64_t kPppRetryUs = 5000000ULL;       // 5 s (accommodates 7.8 kbps CSS-SF4)
    static constexpr uint8_t  kPppMaxRetries = 10;
    static constexpr uint64_t kLcpEchoIntervalUs = 15000000ULL; // 15 s idle before probing
    static constexpr uint8_t  kLcpEchoMaxMissed = 5;            // 75 s silence -> down
    static constexpr uint64_t kAuthTimeoutUs = 10000000ULL;     // 10 s
    static constexpr size_t   kCtrlReserveCells = 12;           // reserved for LCP/PPP/Discovery
    static constexpr size_t   kBulkReserveCells = 28;           // extra reserve for small/interactive IPv4
    static constexpr uint64_t kNaptTcpEstTimeoutUs = 1800000000ULL; // 30 min (keeps idle SSH alive)
    static constexpr uint64_t kNaptTcpInitTimeoutUs = 30000000ULL;  // 30 s
    static constexpr uint64_t kNaptUdpTimeoutUs = 60000000ULL;      // 60 s
    static constexpr uint64_t kNaptIcmpTimeoutUs = 30000000ULL;     // 30 s
    static constexpr uint64_t kNdpProxyTimeoutUs = 300000000ULL;    // 5 min
    static constexpr uint64_t kRaIntervalUs = 60000000ULL;          // 60 s periodic RA on PPP

    void log_event(const char* fmt, ...);
    void record_seen_pvc(uint8_t vpi, uint16_t vci);

    // AAL5 & RFC 2684
    void handle_aal5_frame(const uint8_t* sdu, size_t len, uint64_t now_us);
    bool send_eth_frame(const uint8_t dst_mac[6], uint16_t ethertype,
                        const uint8_t* payload, size_t payload_len,
                        size_t reserve_cells = 0);
    bool send_aal5_sdu(const uint8_t* sdu, size_t len, size_t reserve_cells = 0);

    // PPPoE & PPP
    void handle_pppoe_discovery(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    void handle_pppoe_session(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_pppoe_frame(uint16_t ethertype, uint8_t code, uint16_t session_id,
                          const uint8_t* payload, size_t len, size_t reserve_cells = 0);
    bool send_ppp_packet(uint16_t proto, const uint8_t* data, size_t len, size_t reserve_cells = 0);

    void reset_ppp_session(bool keep_discovery);
    void send_padt();

    void handle_lcp(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_pap(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_chap(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_ipcp(const uint8_t* data, size_t len, uint64_t now_us);
    void handle_ipv6cp(const uint8_t* data, size_t len, uint64_t now_us);
    void send_lcp_conf_req(uint64_t now_us, bool retransmit = false);
    void send_lcp_proto_reject(uint16_t rejected_proto, const uint8_t* info, size_t info_len);
    void send_lcp_echo_req(uint64_t now_us);
    void send_lcp_term_req();
    void send_chap_challenge(uint64_t now_us);
    void send_ipcp_conf_req(uint64_t now_us, bool retransmit = false);
    void send_ipv6cp_conf_req(uint64_t now_us, bool retransmit = false);
    void enter_auth_phase(uint64_t now_us);
    void enter_ipcp_phase(uint64_t now_us);
    void check_ipcp_open(uint64_t now_us);
    void check_ipv6cp_open(uint64_t now_us);
    bool verify_pap_credentials(const char* user, size_t user_len,
                                const char* pass, size_t pass_len) const;
    bool verify_chap_response(uint8_t id, const char* name, size_t name_len,
                              const uint8_t resp[16]) const;
    bool has_any_account() const;

    // IPv4 & NAPT
    void handle_ppp_ipv4(const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_ipv4_to_pppoe(const uint8_t* pkt, size_t len);
    bool send_ipv4_fragmented_to_pppoe(const uint8_t* pkt, size_t len, uint8_t ihl);
    void handle_local_ipv4(const uint8_t* pkt, size_t len, uint8_t ihl, uint64_t now_us);
    void send_icmp_time_exceeded(const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl);
    void send_icmp_frag_needed(const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl,
                               uint16_t mtu, uint32_t next_hop_ip);
    NaptEntry* find_or_alloc_napt_out(uint8_t proto, uint32_t inner_ip, uint16_t inner_port,
                                      uint32_t remote_ip, uint16_t remote_port, uint64_t now_us);
    NaptEntry* find_napt_in(uint8_t proto, uint16_t mapped_port, uint32_t remote_ip,
                            uint16_t remote_port, uint64_t now_us);
    bool is_napt_expired(const NaptEntry& e, uint64_t now_us) const;
    uint16_t alloc_mapped_port(uint8_t proto);
    bool clamp_tcp_mss(uint8_t* ip_pkt, size_t len, uint8_t ihl, uint16_t max_mss);

    // IPv6, RA, DHCPv6-PD, NDP Proxy & NAT66
    void handle_ppp_ipv6(const uint8_t* pkt, size_t len, uint64_t now_us);
    bool send_ipv6_to_pppoe(const uint8_t* pkt, size_t len);
    void send_ppp_ra(const ipv6::Ipv6Addr& dst, uint64_t now_us);
    void handle_ppp_dhcp6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us);
    void handle_local_ipv6_icmp(const uint8_t* pkt, size_t len, uint64_t now_us);
    void send_icmp6_time_exceeded_ppp(const uint8_t* orig_pkt, size_t orig_len);
    void send_icmp6_pkt_too_big_wan(const uint8_t* orig_pkt, size_t orig_len, uint32_t mtu);
    void send_icmp6_pkt_too_big_ppp(const uint8_t* orig_pkt, size_t orig_len, uint32_t mtu);
    void effective_ipv6_dns(ipv6::Ipv6Addr& dns1, ipv6::Ipv6Addr& dns2) const;

    NdpProxyEntry* register_ndp_proxy(const ipv6::Ipv6Addr& addr, uint64_t now_us);
    NdpProxyEntry* find_ndp_proxy(const ipv6::Ipv6Addr& addr, uint64_t now_us);
    const NdpProxyEntry* find_ndp_proxy_const(const ipv6::Ipv6Addr& addr) const;
    void flush_ndp_proxy();
    void update_ndp_mcast_filter(const ipv6::Ipv6Addr& addr, bool add);
    void send_proxy_na_wan(const ipv6::Ipv6Addr& target, const ipv6::Ipv6Addr& dst);

    Nat66Entry* find_or_alloc_nat66_out(uint8_t next_hdr, const ipv6::Ipv6Addr& inner_ip, uint16_t inner_port,
                                        const ipv6::Ipv6Addr& remote_ip, uint16_t remote_port, uint64_t now_us);
    Nat66Entry* find_nat66_in(uint8_t next_hdr, uint16_t mapped_port,
                              const ipv6::Ipv6Addr& remote_ip, uint16_t remote_port, uint64_t now_us);
    bool is_nat66_expired(const Nat66Entry& e, uint64_t now_us) const;
    uint16_t alloc_nat66_port(uint8_t next_hdr);

    DslamConfig cfg_{};
    WanState wan_{};
    AtmTxCellFn atm_tx_fn_ = nullptr;
    WanTxIpv4Fn wan_tx_fn_ = nullptr;
    WanTxIpv6Fn wan_tx_ipv6_fn_ = nullptr;
    WanMcastFilterFn wan_mcast_fn_ = nullptr;
    EventLogFn log_fn_ = nullptr;
    void* user_ = nullptr;
    LocalIcmpReplyFn icmp_reply_fn_ = nullptr;
    void* icmp_reply_user_ = nullptr;
    LocalIcmp6ReplyFn icmp6_reply_fn_ = nullptr;
    void* wan_ipv6_user_ = nullptr;
    AtmTxSpaceFn atm_tx_space_fn_ = nullptr;
    void* atm_tx_space_user_ = nullptr;

    bool dsl_showtime_ = false;

    // AAL5 RX reassembly buffer (padded to 48-byte cell boundary)
    static constexpr size_t kAal5BufCap = ((kMaxAal5SduBytes + 8 + 47) / 48) * 48; // 1632 B
    uint8_t aal5_rx_buf_[kAal5BufCap] = {};
    size_t aal5_rx_len_ = 0;
    bool aal5_rx_overflow_ = false;

    // Shared scratch TX frame buffers (single-threaded Core 0)
    uint8_t tx_sdu_buf_[kAal5BufCap] = {};
    uint8_t tx_ip_buf_[1520] = {};

    // PPPoE / PPP session state
    PppState ppp_state_ = PppState::Idle;
    AtmEncap active_encap_ = AtmEncap::LlcSnap;
    AuthProto auth_proto_ = AuthProto::Pap;
    uint16_t session_id_ = 0;
    uint16_t next_session_id_ = 1;
    uint8_t peer_mac_[6] = {};
    uint16_t our_mru_ = kDefaultPppMru;
    uint16_t peer_mru_ = kDefaultPppMru;
    char peer_user_[kMaxPppUserLen + 1] = {};
    uint32_t our_magic_ = 0x53504C01u;
    uint32_t peer_magic_ = 0;
    uint8_t ppp_next_id_ = 1;

    uint8_t lcp_req_id_ = 0;
    bool lcp_our_acked_ = false;
    bool lcp_peer_acked_ = false;
    uint8_t lcp_retries_ = 0;
    uint64_t lcp_timer_us_ = 0;

    uint64_t echo_timer_us_ = 0;
    uint8_t echo_missed_ = 0;
    uint8_t echo_req_id_ = 0;

    uint8_t chap_id_ = 0;
    uint8_t chap_challenge_[16] = {};
    uint8_t auth_retries_ = 0;
    uint64_t auth_timer_us_ = 0;

    uint8_t ipcp_req_id_ = 0;
    bool ipcp_our_acked_ = false;
    bool ipcp_peer_acked_ = false;
    bool ipcp_logged_up_ = false;
    uint8_t ipcp_retries_ = 0;
    uint64_t ipcp_timer_us_ = 0;

    // IPv6CP / RA / DHCPv6-PD state
    uint8_t our_iid_[8] = {};
    uint8_t peer_iid_[8] = {};
    uint8_t ipv6cp_req_id_ = 0;
    bool ipv6cp_our_acked_ = false;
    bool ipv6cp_peer_acked_ = false;
    bool ipv6cp_rejected_ = false;
    uint8_t ipv6cp_retries_ = 0;
    uint64_t ipv6cp_timer_us_ = 0;
    uint64_t ra_timer_us_ = 0;
    ipv6::Ipv6Addr last_delegated_prefix_{};

    uint64_t session_up_us_ = 0;

    // NAPT, NDP Proxy, and NAT66 tables
    NaptEntry napt_[kMaxNaptEntries] = {};
    NdpProxyEntry ndp_proxy_[kMaxNdpProxyEntries] = {};
    Nat66Entry nat66_[kMaxNat66Entries] = {};
    uint16_t next_napt_port_ = 49152;
    uint16_t next_nat66_port_ = 49152;
    uint16_t ip_id_counter_ = 1;

    // Stats & PVC discovery
    DslamStats stats_{};
};

} // namespace spldsl::dslam

#include "spldsl/cpe_net.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace spldsl::cpe {

using namespace spldsl::dslam;

namespace {

inline uint16_t read_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline uint32_t read_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

inline void write_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void write_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

uint16_t inet_checksum(const uint8_t* data, size_t len, uint32_t initial_sum = 0) {
    uint32_t sum = initial_sum;
    size_t i = 0;
    while (i + 1 < len) {
        sum += read_be16(data + i);
        i += 2;
    }
    if (i < len) {
        sum += static_cast<uint32_t>(data[i]) << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFFu) + (sum >> 16);
    }
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t csum_update_u16(uint16_t old_csum, uint16_t old_val, uint16_t new_val) {
    uint32_t sum = static_cast<uint32_t>(~old_csum & 0xFFFFu) +
                   static_cast<uint32_t>(~old_val & 0xFFFFu) +
                   static_cast<uint32_t>(new_val);
    sum = (sum & 0xFFFFu) + (sum >> 16);
    sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t csum_update_u32(uint16_t old_csum, uint32_t old_val, uint32_t new_val) {
    uint16_t c = csum_update_u16(old_csum,
                                 static_cast<uint16_t>(old_val >> 16),
                                 static_cast<uint16_t>(new_val >> 16));
    return csum_update_u16(c,
                           static_cast<uint16_t>(old_val & 0xFFFFu),
                           static_cast<uint16_t>(new_val & 0xFFFFu));
}

constexpr uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

constexpr uint8_t kRfc2684LlcNoFcs[10] = {
    0xAA, 0xAA, 0x03, 0x00, 0x80, 0xC2, 0x00, 0x07, 0x00, 0x00
};
constexpr uint8_t kRfc2684LlcWithFcs[8] = {
    0xAA, 0xAA, 0x03, 0x00, 0x80, 0xC2, 0x00, 0x01
};

// PPPoE tag types (RFC 2516)
constexpr uint16_t kTagEndOfList   = 0x0000;
constexpr uint16_t kTagServiceName = 0x0101;
constexpr uint16_t kTagAcName      = 0x0102;
constexpr uint16_t kTagHostUniq    = 0x0103;
constexpr uint16_t kTagAcCookie    = 0x0104;

// PPPoE codes
constexpr uint8_t kPppoeCodeSession = 0x00;
constexpr uint8_t kPppoeCodePado    = 0x07;
constexpr uint8_t kPppoeCodePadi    = 0x09;
constexpr uint8_t kPppoeCodePadr    = 0x19;
constexpr uint8_t kPppoeCodePads    = 0x65;
constexpr uint8_t kPppoeCodePadt    = 0xA7;

// PPP LCP/IPCP codes
constexpr uint8_t kPppConfReq   = 1;
constexpr uint8_t kPppConfAck   = 2;
constexpr uint8_t kPppConfNak   = 3;
constexpr uint8_t kPppConfRej   = 4;
constexpr uint8_t kPppTermReq   = 5;
constexpr uint8_t kPppTermAck   = 6;
constexpr uint8_t kPppCodeRej   = 7;
constexpr uint8_t kPppProtoRej  = 8;
constexpr uint8_t kPppEchoReq   = 9;
constexpr uint8_t kPppEchoReply = 10;

// PAP codes
constexpr uint8_t kPapAuthReq = 1;
constexpr uint8_t kPapAuthAck = 2;
constexpr uint8_t kPapAuthNak = 3;

// CHAP codes
constexpr uint8_t kChapChallenge = 1;
constexpr uint8_t kChapResponse  = 2;
constexpr uint8_t kChapSuccess   = 3;
constexpr uint8_t kChapFailure   = 4;

// IP protocols & ICMP types
constexpr uint8_t kIpProtoIcmp      = 1;
constexpr uint8_t kIpProtoTcp       = 6;
constexpr uint8_t kIpProtoUdp       = 17;
constexpr uint8_t kIcmpEchoReply    = 0;
constexpr uint8_t kIcmpDestUnreach  = 3;
constexpr uint8_t kIcmpEchoRequest  = 8;
constexpr uint8_t kIcmpTimeExceeded = 11;

constexpr uint16_t kNaptPortMin = 49152;
constexpr uint16_t kNaptPortMax = 61439;
constexpr uint16_t kTcpMssCap   = 1024;
constexpr uint32_t kFallbackDns = 0x01010101u; // 1.1.1.1

constexpr uint8_t kDhcpMagic[4] = {0x63, 0x82, 0x53, 0x63};

bool mac_equal(const uint8_t a[6], const uint8_t b[6]) {
    return std::memcmp(a, b, 6) == 0;
}

bool is_broadcast_mac(const uint8_t mac[6]) {
    return std::memcmp(mac, kBroadcastMac, 6) == 0;
}

} // namespace

void CpeNet::init(const CpeConfig& cfg,
                  AtmTxCellFn atm_tx_fn,
                  LanTxEthFn lan_tx_fn,
                  EventLogFn log_fn,
                  void* user) {
    cfg_ = cfg;
    atm_tx_fn_ = atm_tx_fn;
    lan_tx_fn_ = lan_tx_fn;
    log_fn_ = log_fn;
    user_ = user;

    dsl_showtime_ = false;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;
    stats_ = CpeStats{};
    for (auto& e : arp_) e = ArpEntry{};
    for (auto& e : ndp_) e = NdpEntry{};
    for (auto& p : pending_v6_) p = PendingIpv6{};
    for (auto& l : leases_) l = DhcpLease{};
    for (auto& n : napt_) n = CpeNaptEntry{};
    ipv6::make_eui64_iid(cfg_.lan_mac, our_iid_);
    active_encap_ = (cfg_.encap == AtmEncap::VcMux) ? AtmEncap::VcMux : AtmEncap::LlcSnap;
    reset_ppp_session();
}

void CpeNet::set_config(const CpeConfig& cfg) {
    const bool pvc_changed = (cfg.vpi != cfg_.vpi) || (cfg.vci != cfg_.vci) ||
                             (cfg.encap != cfg_.encap) || (cfg.enabled != cfg_.enabled);
    const bool cred_changed = (std::strcmp(cfg.username, cfg_.username) != 0) ||
                              (std::strcmp(cfg.password, cfg_.password) != 0);
    const bool lan_changed = (cfg.lan_ip != cfg_.lan_ip);
    const bool ipv6_changed = (cfg.ipv6_enabled != cfg_.ipv6_enabled);
    cfg_ = cfg;
    ipv6::make_eui64_iid(cfg_.lan_mac, our_iid_);
    if (cfg_.encap == AtmEncap::VcMux) active_encap_ = AtmEncap::VcMux;
    else if (cfg_.encap == AtmEncap::LlcSnap) active_encap_ = AtmEncap::LlcSnap;

    if (lan_changed) {
        for (auto& e : arp_) e = ArpEntry{};
        for (auto& l : leases_) l = DhcpLease{};
        for (auto& n : napt_) n = CpeNaptEntry{};
    }
    if (pvc_changed || cred_changed) {
        aal5_rx_len_ = 0;
        aal5_rx_overflow_ = false;
        if (ppp_state_ != PppState::Idle) {
            if (session_id_ != 0) send_padt();
            reset_ppp_session();
        }
        retry_after_us_ = 0;
    } else if (ipv6_changed) {
        if (!cfg_.ipv6_enabled) {
            if (session_id_ != 0 && (ipv6cp_our_acked_ || ipv6cp_peer_acked_)) {
                uint8_t term[4] = {kPppTermReq, ppp_next_id_++, 0, 4};
                send_ppp_packet(kPppProtoIpv6cp, term, sizeof(term));
            }
            if (!lan_ipv6_prefix_.is_zero()) {
                prev_lan_ipv6_prefix_ = lan_ipv6_prefix_;
                prev_prefix_deprecate_count_ = 1;
                lan_ipv6_prefix_ = {};
                send_lan_ra_all(0);
            }
            ipv6cp_our_acked_ = false;
            ipv6cp_peer_acked_ = false;
            ipv6cp_rejected_ = false;
            wan_ra_received_ = false;
            dhcp6_state_ = Dhcp6State::Idle;
            lan_ipv6_prefix_ = {};
            prev_lan_ipv6_prefix_ = {};
            prev_prefix_deprecate_count_ = 0;
            lan_ra_timer_us_ = 0;
            for (auto& e : ndp_) e = NdpEntry{};
            for (auto& p : pending_v6_) p = PendingIpv6{};
        } else if (session_id_ != 0 && ppp_state_ >= PppState::IpcpNegotiating) {
            ipv6cp_our_acked_ = false;
            ipv6cp_peer_acked_ = false;
            ipv6cp_rejected_ = false;
            ipv6cp_retries_ = 0;
            ipv6cp_timer_us_ = 1;
        }
    }
}

void CpeNet::log_event(const char* fmt, ...) {
    if (!log_fn_) return;
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_fn_(buf, user_);
}

void CpeNet::record_seen_pvc(uint8_t vpi, uint16_t vci) {
    for (size_t i = 0; i < kMaxSeenPvcs; ++i) {
        if (stats_.seen_pvcs[i].cells > 0 &&
            stats_.seen_pvcs[i].vpi == vpi && stats_.seen_pvcs[i].vci == vci) {
            ++stats_.seen_pvcs[i].cells;
            return;
        }
    }
    for (size_t i = 0; i < kMaxSeenPvcs; ++i) {
        if (stats_.seen_pvcs[i].cells == 0) {
            stats_.seen_pvcs[i].vpi = vpi;
            stats_.seen_pvcs[i].vci = vci;
            stats_.seen_pvcs[i].cells = 1;
            return;
        }
    }
}

void CpeNet::reset_ppp_session() {
    ppp_state_ = PppState::Idle;
    have_pado_ = false;
    session_id_ = 0;
    std::memset(ac_mac_, 0, sizeof(ac_mac_));
    ac_name_[0] = '\0';
    ac_cookie_len_ = 0;
    our_mru_ = kDefaultPppMru;
    peer_mru_ = kDefaultPppMru;
    peer_magic_ = 0;
    peer_auth_required_ = true;
    auth_proto_ = AuthProto::Pap;
    lcp_send_mru_ = true;
    lcp_send_magic_ = true;
    lcp_our_acked_ = false;
    lcp_peer_acked_ = false;
    lcp_retries_ = 0;
    lcp_timer_us_ = 0;
    echo_timer_us_ = 0;
    echo_missed_ = 0;
    auth_retries_ = 0;
    auth_timer_us_ = 0;
    ipcp_our_acked_ = false;
    ipcp_peer_acked_ = false;
    ipcp_logged_up_ = false;
    ipcp_want_dns1_ = true;
    ipcp_want_dns2_ = true;
    ipcp_retries_ = 0;
    ipcp_timer_us_ = 0;
    wan_ip_ = 0;
    wan_peer_ip_ = 0;
    wan_dns1_ = 0;
    wan_dns2_ = 0;
    session_up_us_ = 0;
    std::memset(peer_iid_, 0, sizeof(peer_iid_));
    ipv6cp_our_acked_ = false;
    ipv6cp_peer_acked_ = false;
    ipv6cp_rejected_ = false;
    ipv6cp_retries_ = 0;
    ipv6cp_timer_us_ = 0;
    wan_ra_received_ = false;
    wan_rs_timer_us_ = 0;
    wan_ipv6_mtu_ = kDefaultPppMru;
    dhcp6_state_ = Dhcp6State::Idle;
    dhcp6_server_duid_len_ = 0;
    dhcp6_timer_us_ = 0;
    dhcp6_renew_us_ = 0;
    dhcp6_last_reply_us_ = 0;
    if (!lan_ipv6_prefix_.is_zero()) {
        prev_lan_ipv6_prefix_ = lan_ipv6_prefix_;
        prev_prefix_deprecate_count_ = 1;
        lan_ipv6_prefix_ = {};
    }
    lan_ra_burst_ = 0;
    lan_ra_timer_us_ = 0;
    wan_ipv6_dns1_ = {};
    wan_ipv6_dns2_ = {};
    for (auto& p : pending_v6_) p = PendingIpv6{};
    for (auto& n : napt_) n = CpeNaptEntry{};
}

void CpeNet::on_dsl_link_state(bool showtime, uint64_t now_us) {
    if (showtime == dsl_showtime_) return;
    dsl_showtime_ = showtime;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;
    if (!showtime) {
        if (ppp_state_ == PppState::Up) {
            log_event("%%PPPOE-5-SESSION_DOWN: DSL link lost (sid %u)", session_id_);
        }
        reset_ppp_session();
        retry_after_us_ = 0;
    } else if (cfg_.enabled) {
        start_discovery(now_us);
    }
}

void CpeNet::clear_pppoe_session(uint64_t now_us) {
    if (ppp_state_ != PppState::Idle) {
        if (session_id_ != 0) send_padt();
        log_event("%%PPPOE-5-SESSION_DOWN: Cleared by operator (sid %u)", session_id_);
        reset_ppp_session();
    }
    retry_after_us_ = 0;
    if (dsl_showtime_ && cfg_.enabled) {
        start_discovery(now_us);
    }
}

void CpeNet::clear_counters() {
    SeenPvc saved[kMaxSeenPvcs];
    std::memcpy(saved, stats_.seen_pvcs, sizeof(saved));
    stats_ = CpeStats{};
    std::memcpy(stats_.seen_pvcs, saved, sizeof(saved));
}

CpeStats CpeNet::stats(uint64_t now_us) const {
    CpeStats s = stats_;
    s.ppp_state = ppp_state_;
    s.ipcp_up = (ipcp_our_acked_ && ipcp_peer_acked_ && wan_ip_ != 0);
    s.ipv6cp_up = (ipv6cp_our_acked_ && ipv6cp_peer_acked_);
    s.ipv6_enabled = cfg_.ipv6_enabled;
    std::memcpy(s.our_iid, our_iid_, 8);
    std::memcpy(s.peer_iid, peer_iid_, 8);
    s.lan_ipv6_prefix = lan_ipv6_prefix_;
    s.lan_ipv6_addr = lan_ipv6_global();
    s.lan_ipv6_ll = lan_ipv6_ll();
    s.wan_ipv6_dns1 = wan_ipv6_dns1_;
    s.wan_ipv6_dns2 = wan_ipv6_dns2_;
    s.active_encap = active_encap_;
    s.auth_proto = auth_proto_;
    s.session_id = session_id_;
    s.peer_mru = peer_mru_;
    std::memcpy(s.ac_mac, ac_mac_, 6);
    std::memcpy(s.ac_name, ac_name_, sizeof(s.ac_name));
    s.wan_ip = wan_ip_;
    s.wan_peer_ip = wan_peer_ip_;
    s.wan_dns1 = wan_dns1_;
    s.wan_dns2 = wan_dns2_;
    s.session_uptime_sec = (ppp_state_ == PppState::Up && now_us >= session_up_us_)
                               ? static_cast<uint32_t>((now_us - session_up_us_) / 1000000ULL)
                               : 0;
    uint32_t active = 0;
    for (size_t i = 0; i < kMaxCpeNaptEntries; ++i) {
        if (napt_[i].used && !is_napt_expired(napt_[i], now_us)) ++active;
    }
    s.napt_active = active;
    uint32_t ndp_act = 0;
    for (size_t i = 0; i < kMaxNdpEntries; ++i) {
        if (ndp_[i].used && (now_us < ndp_[i].last_seen_us || (now_us - ndp_[i].last_seen_us) <= kNdpTimeoutUs)) {
            ++ndp_act;
        }
    }
    s.ndp_active = ndp_act;
    return s;
}

// -----------------------------------------------------------------------------
// DSL ATM / AAL5 SAR & RFC 2684
// -----------------------------------------------------------------------------

void CpeNet::on_rx_atm_cell(const uint8_t cell[g992::kAtmCellBytes], uint64_t now_us) {
    if (!cell || !cfg_.enabled) return;
    if (g992::atm_is_idle_cell(cell)) return;

    uint8_t vpi = 0, pti = 0;
    uint16_t vci = 0;
    g992::atm_parse_header(cell, vpi, vci, pti);
    record_seen_pvc(vpi, vci);

    if (vpi != cfg_.vpi || vci != cfg_.vci) {
        ++stats_.atm_pvc_mismatch;
        return;
    }
    ++stats_.atm_rx_cells;

    const bool aal5_eop = (pti & 0x01u) != 0;
    if (!aal5_rx_overflow_) {
        if (aal5_rx_len_ + g992::kAtmPayloadBytes <= kAal5BufCap) {
            std::memcpy(aal5_rx_buf_ + aal5_rx_len_, cell + g992::kAtmHeaderBytes, g992::kAtmPayloadBytes);
            aal5_rx_len_ += g992::kAtmPayloadBytes;
        } else {
            aal5_rx_overflow_ = true;
        }
    }

    if (!aal5_eop) return;

    const size_t total = aal5_rx_len_;
    const bool overflow = aal5_rx_overflow_;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;

    if (overflow) {
        ++stats_.aal5_oversize_drops;
        return;
    }
    if (total < 48 || (total % 48) != 0) {
        ++stats_.aal5_len_errors;
        return;
    }

    const uint16_t sdu_len = read_be16(aal5_rx_buf_ + total - 6);
    const uint32_t rx_crc = read_be32(aal5_rx_buf_ + total - 4);
    const uint32_t calc_crc = aal5_crc32(aal5_rx_buf_, total - 4);
    if (rx_crc != calc_crc) {
        ++stats_.aal5_crc_errors;
        return;
    }
    if (sdu_len == 0 || static_cast<size_t>(sdu_len) + 8 > total ||
        total - (static_cast<size_t>(sdu_len) + 8) >= 48) {
        ++stats_.aal5_len_errors;
        return;
    }

    ++stats_.aal5_rx_frames;
    handle_aal5_frame(aal5_rx_buf_, sdu_len, now_us);
}

void CpeNet::handle_aal5_frame(const uint8_t* sdu, size_t len, uint64_t now_us) {
    const uint8_t* eth = nullptr;
    size_t eth_len = 0;
    AtmEncap detected = active_encap_;

    if (len >= sizeof(kRfc2684LlcNoFcs) + 14 &&
        std::memcmp(sdu, kRfc2684LlcNoFcs, sizeof(kRfc2684LlcNoFcs)) == 0) {
        if (cfg_.encap == AtmEncap::VcMux) return;
        eth = sdu + sizeof(kRfc2684LlcNoFcs);
        eth_len = len - sizeof(kRfc2684LlcNoFcs);
        detected = AtmEncap::LlcSnap;
    } else if (len >= sizeof(kRfc2684LlcWithFcs) + 2 + 14 + 4 &&
               std::memcmp(sdu, kRfc2684LlcWithFcs, sizeof(kRfc2684LlcWithFcs)) == 0 &&
               sdu[8] == 0x00 && sdu[9] == 0x00) {
        if (cfg_.encap == AtmEncap::VcMux) return;
        eth = sdu + 10;
        eth_len = len - 10 - 4;
        detected = AtmEncap::LlcSnap;
    } else if (len >= 2 + 14 && sdu[0] == 0x00 && sdu[1] == 0x00) {
        if (cfg_.encap == AtmEncap::LlcSnap) return;
        eth = sdu + 2;
        eth_len = len - 2;
        detected = AtmEncap::VcMux;
    } else {
        return;
    }

    if (cfg_.encap == AtmEncap::Auto) {
        active_encap_ = detected;
    }

    if (eth_len < 14) return;
    const uint8_t* dst_mac = eth;
    const uint8_t* src_mac = eth + 6;
    const uint16_t ethertype = read_be16(eth + 12);

    if (!is_broadcast_mac(dst_mac) && !mac_equal(dst_mac, cfg_.lan_mac)) {
        return;
    }

    if (ethertype == kEthTypePppoeDisc) {
        handle_pppoe_discovery(src_mac, eth + 14, eth_len - 14, now_us);
    } else if (ethertype == kEthTypePppoeSess) {
        handle_pppoe_session(src_mac, eth + 14, eth_len - 14, now_us);
    }
}

bool CpeNet::send_aal5_sdu(const uint8_t* sdu, size_t len, size_t reserve_cells) {
    if (!atm_tx_fn_ || !sdu || len == 0 || len > kMaxAal5SduBytes) {
        ++stats_.atm_tx_drops;
        return false;
    }
    const size_t total = ((len + 8 + 47) / 48) * 48;
    if (total > kAal5BufCap) {
        ++stats_.atm_tx_drops;
        return false;
    }
    const size_t ncells = total / 48;
    if (atm_tx_space_fn_) {
        const size_t avail = atm_tx_space_fn_(atm_tx_space_user_);
        if (avail < ncells + reserve_cells) {
            ++stats_.atm_tx_drops;
            return false;
        }
    }

    if (sdu != tx_sdu_buf_) {
        std::memcpy(tx_sdu_buf_, sdu, len);
    }
    std::memset(tx_sdu_buf_ + len, 0, total - len);
    write_be16(tx_sdu_buf_ + total - 6, static_cast<uint16_t>(len));
    const uint32_t crc = aal5_crc32(tx_sdu_buf_, total - 4);
    write_be32(tx_sdu_buf_ + total - 4, crc);

    uint8_t cell[g992::kAtmCellBytes];
    for (size_t c = 0; c < ncells; ++c) {
        const bool eop = (c + 1 == ncells);
        g992::atm_make_cell(cfg_.vpi, cfg_.vci, eop ? 1 : 0, false, tx_sdu_buf_ + c * 48, cell);
        if (!atm_tx_fn_(cell, user_)) {
            ++stats_.atm_tx_drops;
            return false;
        }
        ++stats_.atm_tx_cells;
    }
    ++stats_.aal5_tx_frames;
    return true;
}

bool CpeNet::send_dsl_eth_frame(const uint8_t dst_mac[6], uint16_t ethertype,
                                const uint8_t* payload, size_t payload_len,
                                size_t reserve_cells) {
    const size_t hdr_len = (active_encap_ == AtmEncap::VcMux) ? 2 : sizeof(kRfc2684LlcNoFcs);
    const size_t sdu_len = hdr_len + 14 + payload_len;
    if (sdu_len > kMaxAal5SduBytes) {
        ++stats_.atm_tx_drops;
        return false;
    }

    if (active_encap_ == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, sizeof(kRfc2684LlcNoFcs));
    }
    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, dst_mac, 6);
    std::memcpy(eth + 6, cfg_.lan_mac, 6);
    write_be16(eth + 12, ethertype);
    if (payload_len > 0 && payload) {
        std::memcpy(eth + 14, payload, payload_len);
    }
    return send_aal5_sdu(tx_sdu_buf_, sdu_len, reserve_cells);
}

bool CpeNet::send_pppoe_frame(const uint8_t dst_mac[6], uint16_t ethertype, uint8_t code,
                              uint16_t session_id, const uint8_t* payload, size_t len,
                              size_t reserve_cells) {
    const size_t hdr_len = (active_encap_ == AtmEncap::VcMux) ? 2 : sizeof(kRfc2684LlcNoFcs);
    const size_t sdu_len = hdr_len + 14 + 6 + len;
    if (sdu_len > kMaxAal5SduBytes) {
        ++stats_.atm_tx_drops;
        return false;
    }

    if (active_encap_ == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, sizeof(kRfc2684LlcNoFcs));
    }
    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, dst_mac, 6);
    std::memcpy(eth + 6, cfg_.lan_mac, 6);
    write_be16(eth + 12, ethertype);

    uint8_t* pppoe = eth + 14;
    pppoe[0] = 0x11;
    pppoe[1] = code;
    write_be16(pppoe + 2, session_id);
    write_be16(pppoe + 4, static_cast<uint16_t>(len));
    if (len > 0 && payload) {
        std::memcpy(pppoe + 6, payload, len);
    }
    return send_aal5_sdu(tx_sdu_buf_, sdu_len, reserve_cells);
}

bool CpeNet::send_ppp_packet(uint16_t proto, const uint8_t* data, size_t len, size_t reserve_cells) {
    if (session_id_ == 0 || len > 1500) return false;
    const size_t hdr_len = (active_encap_ == AtmEncap::VcMux) ? 2 : sizeof(kRfc2684LlcNoFcs);
    const size_t sdu_len = hdr_len + 14 + 6 + 2 + len;
    if (sdu_len > kMaxAal5SduBytes) {
        ++stats_.atm_tx_drops;
        return false;
    }

    if (active_encap_ == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, sizeof(kRfc2684LlcNoFcs));
    }
    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, ac_mac_, 6);
    std::memcpy(eth + 6, cfg_.lan_mac, 6);
    write_be16(eth + 12, kEthTypePppoeSess);

    uint8_t* pppoe = eth + 14;
    pppoe[0] = 0x11;
    pppoe[1] = kPppoeCodeSession;
    write_be16(pppoe + 2, session_id_);
    write_be16(pppoe + 4, static_cast<uint16_t>(2 + len));
    write_be16(pppoe + 6, proto);
    if (len > 0 && data) {
        std::memcpy(pppoe + 8, data, len);
    }
    return send_aal5_sdu(tx_sdu_buf_, sdu_len, reserve_cells);
}

// -----------------------------------------------------------------------------
// PPPoE Client Discovery (PADI -> PADO -> PADR -> PADS / PADT)
// -----------------------------------------------------------------------------

void CpeNet::start_discovery(uint64_t now_us) {
    reset_ppp_session();
    ppp_state_ = PppState::Discovery;
    ++host_uniq_;
    if (host_uniq_ == 0) host_uniq_ = 1;
    our_magic_ = (our_magic_ * 1664525u) + 1013904223u;
    if (our_magic_ == 0) our_magic_ = 0x43504501u;
    send_padi(now_us);
}

void CpeNet::send_padi(uint64_t now_us) {
    uint8_t tags[16];
    size_t pos = 0;
    // Service-Name (empty = any)
    write_be16(tags + pos, kTagServiceName);
    write_be16(tags + pos + 2, 0);
    pos += 4;
    // Host-Uniq (4 bytes)
    write_be16(tags + pos, kTagHostUniq);
    write_be16(tags + pos + 2, 4);
    write_be32(tags + pos + 4, host_uniq_);
    pos += 8;

    send_pppoe_frame(kBroadcastMac, kEthTypePppoeDisc, kPppoeCodePadi, 0, tags, pos);
    ++stats_.padi_tx;
    disc_timer_us_ = now_us + kDiscRetryUs;
}

void CpeNet::send_padr(uint64_t now_us) {
    uint8_t tags[96];
    size_t pos = 0;
    write_be16(tags + pos, kTagServiceName);
    write_be16(tags + pos + 2, 0);
    pos += 4;
    write_be16(tags + pos, kTagHostUniq);
    write_be16(tags + pos + 2, 4);
    write_be32(tags + pos + 4, host_uniq_);
    pos += 8;
    if (ac_cookie_len_ > 0 && pos + 4 + ac_cookie_len_ <= sizeof(tags)) {
        write_be16(tags + pos, kTagAcCookie);
        write_be16(tags + pos + 2, static_cast<uint16_t>(ac_cookie_len_));
        std::memcpy(tags + pos + 4, ac_cookie_, ac_cookie_len_);
        pos += 4 + ac_cookie_len_;
    }

    send_pppoe_frame(ac_mac_, kEthTypePppoeDisc, kPppoeCodePadr, 0, tags, pos);
    ++stats_.padr_tx;
    disc_timer_us_ = now_us + kDiscRetryUs;
}

void CpeNet::send_padt() {
    if (session_id_ == 0) return;
    send_pppoe_frame(ac_mac_, kEthTypePppoeDisc, kPppoeCodePadt, session_id_, nullptr, 0);
    ++stats_.padt_tx;
}

void CpeNet::handle_pppoe_discovery(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 6 || pkt[0] != 0x11) return;
    const uint8_t code = pkt[1];
    const uint16_t sid = read_be16(pkt + 2);
    const uint16_t plen = read_be16(pkt + 4);
    if (6u + plen > len) return;

    const uint8_t* tags = pkt + 6;
    const uint8_t* rx_ac_name = nullptr;
    size_t rx_ac_name_len = 0;
    const uint8_t* rx_cookie = nullptr;
    size_t rx_cookie_len = 0;
    bool has_host_uniq = false;
    uint32_t rx_host_uniq = 0;

    size_t pos = 0;
    while (pos + 4 <= plen) {
        const uint16_t ttype = read_be16(tags + pos);
        const uint16_t tlen = read_be16(tags + pos + 2);
        pos += 4;
        if (ttype == kTagEndOfList) break;
        if (pos + tlen > plen) break;
        if (ttype == kTagAcName) {
            rx_ac_name = tags + pos;
            rx_ac_name_len = tlen;
        } else if (ttype == kTagAcCookie) {
            rx_cookie = tags + pos;
            rx_cookie_len = tlen;
        } else if (ttype == kTagHostUniq && tlen == 4) {
            has_host_uniq = true;
            rx_host_uniq = read_be32(tags + pos);
        }
        pos += tlen;
    }

    if (code == kPppoeCodePado && ppp_state_ == PppState::Discovery && !have_pado_) {
        if (has_host_uniq && rx_host_uniq != host_uniq_) return;
        ++stats_.pado_rx;
        have_pado_ = true;
        std::memcpy(ac_mac_, src_mac, 6);
        ac_name_[0] = '\0';
        if (rx_ac_name && rx_ac_name_len > 0) {
            const size_t n = std::min(rx_ac_name_len, kMaxAcNameLen);
            std::memcpy(ac_name_, rx_ac_name, n);
            ac_name_[n] = '\0';
        }
        ac_cookie_len_ = 0;
        if (rx_cookie && rx_cookie_len > 0) {
            ac_cookie_len_ = std::min(rx_cookie_len, sizeof(ac_cookie_));
            std::memcpy(ac_cookie_, rx_cookie, ac_cookie_len_);
        }
        send_padr(now_us);
    } else if (code == kPppoeCodePads && ppp_state_ == PppState::Discovery && have_pado_) {
        if (!mac_equal(src_mac, ac_mac_)) return;
        if (has_host_uniq && rx_host_uniq != host_uniq_) return;
        if (sid == 0) {
            // AC rejected PADR; restart discovery.
            start_discovery(now_us);
            return;
        }
        ++stats_.pads_rx;
        session_id_ = sid;
        ppp_state_ = PppState::LcpNegotiating;
        lcp_our_acked_ = false;
        lcp_peer_acked_ = false;
        lcp_retries_ = 0;
        echo_timer_us_ = now_us + kLcpEchoIntervalUs;
        echo_missed_ = 0;
        send_lcp_conf_req(now_us);
    } else if (code == kPppoeCodePadt) {
        if (session_id_ != 0 && sid == session_id_ && mac_equal(src_mac, ac_mac_)) {
            ++stats_.padt_rx;
            if (ppp_state_ == PppState::Up) {
                log_event("%%PPPOE-5-SESSION_DOWN: Peer sent PADT (sid %u)", session_id_);
            }
            reset_ppp_session();
            if (dsl_showtime_ && cfg_.enabled) {
                start_discovery(now_us);
            }
        }
    }
}

void CpeNet::handle_pppoe_session(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 8 || pkt[0] != 0x11 || pkt[1] != kPppoeCodeSession) return;
    const uint16_t sid = read_be16(pkt + 2);
    const uint16_t plen = read_be16(pkt + 4);
    if (session_id_ == 0 || sid != session_id_ || !mac_equal(src_mac, ac_mac_)) return;
    if (plen < 2 || 6u + plen > len) return;

    const uint16_t proto = read_be16(pkt + 6);
    const uint8_t* data = pkt + 8;
    const size_t data_len = plen - 2;

    // Any valid session frame proves peer liveness.
    echo_missed_ = 0;
    echo_timer_us_ = now_us + kLcpEchoIntervalUs;

    if (proto == kPppProtoLcp) {
        handle_lcp(data, data_len, now_us);
    } else if (proto == kPppProtoPap) {
        handle_pap(data, data_len, now_us);
    } else if (proto == kPppProtoChap) {
        handle_chap(data, data_len, now_us);
    } else if (proto == kPppProtoIpcp) {
        handle_ipcp(data, data_len, now_us);
    } else if (proto == kPppProtoIpv6cp) {
        if (!cfg_.ipv6_enabled) {
            if (ppp_state_ >= PppState::Authenticating) {
                send_lcp_proto_reject(proto, data, data_len);
            }
        } else {
            handle_ipv6cp(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIp) {
        if (ipcp_our_acked_ && ipcp_peer_acked_) {
            handle_ppp_ipv4(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIpv6) {
        if (!cfg_.ipv6_enabled) {
            if (ppp_state_ >= PppState::Authenticating) {
                send_lcp_proto_reject(proto, data, data_len);
            }
        } else if (ipv6cp_our_acked_ && ipv6cp_peer_acked_) {
            handle_ppp_ipv6(data, data_len, now_us);
        }
    } else if (ppp_state_ >= PppState::Authenticating) {
        send_lcp_proto_reject(proto, data, data_len);
    }
}

// -----------------------------------------------------------------------------
// PPP LCP / PAP / CHAP-MD5 / IPCP (Client)
// -----------------------------------------------------------------------------

void CpeNet::send_lcp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t buf[20];
    size_t pos = 4;
    if (lcp_send_mru_) {
        buf[pos++] = 1; // MRU
        buf[pos++] = 4;
        write_be16(buf + pos, our_mru_);
        pos += 2;
    }
    if (lcp_send_magic_) {
        buf[pos++] = 5; // Magic-Number
        buf[pos++] = 6;
        write_be32(buf + pos, our_magic_);
        pos += 4;
    }
    if (!retransmit) lcp_req_id_ = ppp_next_id_++;
    buf[0] = kPppConfReq;
    buf[1] = lcp_req_id_;
    write_be16(buf + 2, static_cast<uint16_t>(pos));
    send_ppp_packet(kPppProtoLcp, buf, pos);
    lcp_timer_us_ = now_us + kPppRetryUs;
}

void CpeNet::send_lcp_proto_reject(uint16_t rejected_proto, const uint8_t* info, size_t info_len) {
    uint8_t buf[64];
    const size_t copy = std::min<size_t>(info_len, sizeof(buf) - 6);
    buf[0] = kPppProtoRej;
    buf[1] = ppp_next_id_++;
    write_be16(buf + 2, static_cast<uint16_t>(6 + copy));
    write_be16(buf + 4, rejected_proto);
    if (copy > 0 && info) std::memcpy(buf + 6, info, copy);
    send_ppp_packet(kPppProtoLcp, buf, 6 + copy);
}

void CpeNet::send_lcp_echo_req(uint64_t now_us) {
    uint8_t buf[8];
    echo_req_id_ = ppp_next_id_++;
    buf[0] = kPppEchoReq;
    buf[1] = echo_req_id_;
    write_be16(buf + 2, 8);
    write_be32(buf + 4, our_magic_);
    send_ppp_packet(kPppProtoLcp, buf, 8);
    echo_timer_us_ = now_us + kLcpEchoIntervalUs;
}

void CpeNet::check_lcp_open(uint64_t now_us) {
    if (ppp_state_ != PppState::LcpNegotiating) return;
    if (!lcp_our_acked_ || !lcp_peer_acked_) return;

    if (!peer_auth_required_) {
        enter_ipcp_phase(now_us);
        return;
    }

    ppp_state_ = PppState::Authenticating;
    auth_retries_ = 0;
    if (auth_proto_ == AuthProto::Pap) {
        send_pap_auth_req(now_us);
    } else {
        // CHAP-MD5: wait for peer's Challenge.
        auth_timer_us_ = now_us + kPppRetryUs * 3;
    }
}

void CpeNet::handle_lcp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.lcp_rx;

    if (code == kPppConfReq) {
        uint8_t rej[128];
        size_t rej_len = 4;
        uint8_t nak[64];
        size_t nak_len = 4;

        bool saw_auth = false;
        AuthProto offered_auth = AuthProto::Pap;
        uint16_t offered_mru = kDefaultPppMru;
        uint32_t offered_magic = peer_magic_;

        size_t pos = 4;
        while (pos + 2 <= plen) {
            const uint8_t opt = data[pos];
            const uint8_t olen = data[pos + 1];
            if (olen < 2 || pos + olen > plen) break;

            if (opt == 1 && olen == 4) {
                // MRU
                uint16_t m = read_be16(data + pos + 2);
                if (m < 576) {
                    if (nak_len + 4 <= sizeof(nak)) {
                        nak[nak_len++] = 1;
                        nak[nak_len++] = 4;
                        write_be16(nak + nak_len, 576);
                        nak_len += 2;
                    }
                } else {
                    offered_mru = std::min<uint16_t>(m, kDefaultPppMru);
                }
            } else if (opt == 3 && olen >= 4) {
                // Authentication-Protocol
                saw_auth = true;
                const uint16_t aproto = read_be16(data + pos + 2);
                if (aproto == kPppProtoPap && olen == 4) {
                    offered_auth = AuthProto::Pap;
                } else if (aproto == kPppProtoChap && olen == 5 && data[pos + 4] == 0x05) {
                    offered_auth = AuthProto::ChapMd5;
                } else {
                    // Request PAP in Configure-Nak
                    if (nak_len + 4 <= sizeof(nak)) {
                        nak[nak_len++] = 3;
                        nak[nak_len++] = 4;
                        write_be16(nak + nak_len, kPppProtoPap);
                        nak_len += 2;
                    }
                }
            } else if (opt == 5 && olen == 6) {
                offered_magic = read_be32(data + pos + 2);
            } else {
                // Reject unknown option
                if (rej_len + olen <= sizeof(rej)) {
                    std::memcpy(rej + rej_len, data + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }

        if (rej_len > 4) {
            rej[0] = kPppConfRej;
            rej[1] = id;
            write_be16(rej + 2, static_cast<uint16_t>(rej_len));
            send_ppp_packet(kPppProtoLcp, rej, rej_len);
        } else if (nak_len > 4) {
            nak[0] = kPppConfNak;
            nak[1] = id;
            write_be16(nak + 2, static_cast<uint16_t>(nak_len));
            send_ppp_packet(kPppProtoLcp, nak, nak_len);
        } else {
            peer_mru_ = offered_mru;
            peer_magic_ = offered_magic;
            peer_auth_required_ = saw_auth;
            if (saw_auth) auth_proto_ = offered_auth;

            uint8_t ack[128];
            const size_t copy = std::min<size_t>(plen, sizeof(ack));
            std::memcpy(ack, data, copy);
            ack[0] = kPppConfAck;
            send_ppp_packet(kPppProtoLcp, ack, copy);

            if (ppp_state_ > PppState::LcpNegotiating) {
                // Peer renegotiated LCP; reset upper phases and re-send our Conf-Req.
                ppp_state_ = PppState::LcpNegotiating;
                lcp_our_acked_ = false;
                lcp_peer_acked_ = true;
                send_lcp_conf_req(now_us);
            } else {
                lcp_peer_acked_ = true;
                check_lcp_open(now_us);
            }
        }
    } else if (code == kPppConfAck) {
        if (id == lcp_req_id_) {
            lcp_our_acked_ = true;
            check_lcp_open(now_us);
        }
    } else if (code == kPppConfNak) {
        if (id == lcp_req_id_) {
            size_t pos = 4;
            while (pos + 2 <= plen) {
                const uint8_t opt = data[pos];
                const uint8_t olen = data[pos + 1];
                if (olen < 2 || pos + olen > plen) break;
                if (opt == 1 && olen == 4) {
                    uint16_t m = read_be16(data + pos + 2);
                    our_mru_ = std::clamp<uint16_t>(m, 576, kDefaultPppMru);
                } else if (opt == 5 && olen == 6) {
                    our_magic_ ^= 0x5A5A5A5Au;
                }
                pos += olen;
            }
            send_lcp_conf_req(now_us);
        }
    } else if (code == kPppConfRej) {
        if (id == lcp_req_id_) {
            size_t pos = 4;
            while (pos + 2 <= plen) {
                const uint8_t opt = data[pos];
                const uint8_t olen = data[pos + 1];
                if (olen < 2 || pos + olen > plen) break;
                if (opt == 1) lcp_send_mru_ = false;
                else if (opt == 5) lcp_send_magic_ = false;
                pos += olen;
            }
            send_lcp_conf_req(now_us);
        }
    } else if (code == kPppProtoRej) {
        if (plen >= 6) {
            const uint16_t rej_proto = read_be16(data + 4);
            if (rej_proto == kPppProtoIpv6cp || rej_proto == kPppProtoIpv6) {
                ipv6cp_rejected_ = true;
                ipv6cp_our_acked_ = false;
                ipv6cp_peer_acked_ = false;
            }
        }
    } else if (code == kPppTermReq) {
        uint8_t tack[4] = {kPppTermAck, id, 0, 4};
        send_ppp_packet(kPppProtoLcp, tack, 4);
        if (ppp_state_ == PppState::Up) {
            log_event("%%PPPOE-5-SESSION_DOWN: Peer sent LCP Terminate-Request");
        }
        reset_ppp_session();
        if (dsl_showtime_ && cfg_.enabled) {
            start_discovery(now_us);
        }
    } else if (code == kPppEchoReq && plen >= 8) {
        uint8_t rep[64];
        const size_t copy = std::min<size_t>(plen, sizeof(rep));
        std::memcpy(rep, data, copy);
        rep[0] = kPppEchoReply;
        write_be32(rep + 4, our_magic_);
        send_ppp_packet(kPppProtoLcp, rep, copy);
    } else if (code == kPppEchoReply) {
        echo_missed_ = 0;
    }
}

void CpeNet::send_pap_auth_req(uint64_t now_us, bool retransmit) {
    const size_t ulen = std::min<size_t>(std::strlen(cfg_.username), kMaxPppUserLen);
    const size_t plen = std::min<size_t>(std::strlen(cfg_.password), kMaxPppPassLen);
    uint8_t buf[4 + 1 + kMaxPppUserLen + 1 + kMaxPppPassLen];
    if (!retransmit) pap_req_id_ = ppp_next_id_++;
    const size_t total = 4 + 1 + ulen + 1 + plen;
    buf[0] = kPapAuthReq;
    buf[1] = pap_req_id_;
    write_be16(buf + 2, static_cast<uint16_t>(total));
    buf[4] = static_cast<uint8_t>(ulen);
    std::memcpy(buf + 5, cfg_.username, ulen);
    buf[5 + ulen] = static_cast<uint8_t>(plen);
    std::memcpy(buf + 6 + ulen, cfg_.password, plen);
    send_ppp_packet(kPppProtoPap, buf, total);
    auth_timer_us_ = now_us + kPppRetryUs;
}

void CpeNet::handle_pap(const uint8_t* data, size_t len, uint64_t now_us) {
    if (ppp_state_ != PppState::Authenticating || len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    if (id != pap_req_id_) return;

    if (code == kPapAuthAck) {
        ++stats_.auth_ok;
        enter_ipcp_phase(now_us);
    } else if (code == kPapAuthNak) {
        ++stats_.auth_fail;
        log_event("%%PPPOE-4-AUTHFAIL: PAP rejected for user '%s'", cfg_.username);
        send_padt();
        reset_ppp_session();
        retry_after_us_ = now_us + kAuthFailBackoffUs;
    }
}

void CpeNet::handle_chap(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;

    if (code == kChapChallenge && plen >= 5) {
        const uint8_t val_size = data[4];
        if (5u + val_size > plen) return;
        const size_t pass_len = std::min<size_t>(std::strlen(cfg_.password), kMaxPppPassLen);
        const size_t user_len = std::min<size_t>(std::strlen(cfg_.username), kMaxPppUserLen);

        uint8_t md_in[1 + kMaxPppPassLen + 64];
        const size_t chal_len = std::min<size_t>(val_size, 64);
        md_in[0] = id;
        std::memcpy(md_in + 1, cfg_.password, pass_len);
        std::memcpy(md_in + 1 + pass_len, data + 5, chal_len);

        uint8_t digest[16];
        md5_digest(md_in, 1 + pass_len + chal_len, digest);

        uint8_t resp[4 + 1 + 16 + kMaxPppUserLen];
        const size_t total = 4 + 1 + 16 + user_len;
        resp[0] = kChapResponse;
        resp[1] = id;
        write_be16(resp + 2, static_cast<uint16_t>(total));
        resp[4] = 16;
        std::memcpy(resp + 5, digest, 16);
        std::memcpy(resp + 21, cfg_.username, user_len);
        send_ppp_packet(kPppProtoChap, resp, total);
        auth_timer_us_ = now_us + kPppRetryUs * 2;
    } else if (code == kChapSuccess && ppp_state_ == PppState::Authenticating) {
        ++stats_.auth_ok;
        enter_ipcp_phase(now_us);
    } else if (code == kChapFailure && ppp_state_ == PppState::Authenticating) {
        ++stats_.auth_fail;
        log_event("%%PPPOE-4-AUTHFAIL: CHAP rejected for user '%s'", cfg_.username);
        send_padt();
        reset_ppp_session();
        retry_after_us_ = now_us + kAuthFailBackoffUs;
    }
}

void CpeNet::enter_ipcp_phase(uint64_t now_us) {
    ppp_state_ = PppState::IpcpNegotiating;
    ipcp_our_acked_ = false;
    ipcp_peer_acked_ = false;
    ipcp_logged_up_ = false;
    ipcp_want_dns1_ = true;
    ipcp_want_dns2_ = true;
    ipcp_retries_ = 0;
    wan_ip_ = 0;
    wan_dns1_ = 0;
    wan_dns2_ = 0;
    send_ipcp_conf_req(now_us);

    ipv6cp_our_acked_ = false;
    ipv6cp_peer_acked_ = false;
    ipv6cp_rejected_ = false;
    ipv6cp_retries_ = 0;
    if (cfg_.ipv6_enabled) {
        ipv6::make_eui64_iid(cfg_.lan_mac, our_iid_);
        send_ipv6cp_conf_req(now_us);
    }
}

void CpeNet::send_ipv6cp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t buf[16];
    if (!retransmit) ipv6cp_req_id_ = ppp_next_id_++;
    buf[0] = kPppConfReq;
    buf[1] = ipv6cp_req_id_;
    write_be16(buf + 2, 14);
    buf[4] = 1;  // Interface-Identifier
    buf[5] = 10; // length
    std::memcpy(buf + 6, our_iid_, 8);
    send_ppp_packet(kPppProtoIpv6cp, buf, 14);
    ipv6cp_timer_us_ = now_us + kPppRetryUs;
}

void CpeNet::check_ipv6cp_open(uint64_t now_us) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) return;
    if (ppp_state_ != PppState::Up) {
        ppp_state_ = PppState::Up;
        session_up_us_ = now_us;
        echo_timer_us_ = now_us + kLcpEchoIntervalUs;
        echo_missed_ = 0;
    }
    if (dhcp6_state_ == Dhcp6State::Idle) {
        log_event("%%PPPOE-5-IPV6CP_UP: sid %u IPv6CP open", session_id_);
        send_wan_rs(now_us);
        dhcp6_state_ = Dhcp6State::Soliciting;
        send_wan_dhcp6(ipv6::kDhcp6Solicit, now_us);
    }
}

void CpeNet::handle_ipv6cp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (ppp_state_ != PppState::IpcpNegotiating && ppp_state_ != PppState::Up) return;
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.ipv6cp_rx;

    if (code == kPppConfReq) {
        uint8_t rej[64];
        size_t rej_len = 4;
        uint8_t peer_iid[8] = {};
        bool saw_iid = false;
        size_t pos = 4;
        while (pos + 2 <= plen) {
            const uint8_t opt = data[pos];
            const uint8_t olen = data[pos + 1];
            if (olen < 2 || pos + olen > plen) break;
            if (opt == 1 && olen == 10) {
                saw_iid = true;
                std::memcpy(peer_iid, data + pos + 2, 8);
            } else {
                if (rej_len + olen <= sizeof(rej)) {
                    std::memcpy(rej + rej_len, data + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }
        if (rej_len > 4) {
            rej[0] = kPppConfRej;
            rej[1] = id;
            write_be16(rej + 2, static_cast<uint16_t>(rej_len));
            send_ppp_packet(kPppProtoIpv6cp, rej, rej_len);
        } else {
            if (saw_iid) std::memcpy(peer_iid_, peer_iid, 8);
            uint8_t ack[64];
            const size_t copy = std::min<size_t>(plen, sizeof(ack));
            std::memcpy(ack, data, copy);
            ack[0] = kPppConfAck;
            send_ppp_packet(kPppProtoIpv6cp, ack, copy);
            ipv6cp_peer_acked_ = true;
            ipv6cp_rejected_ = false;
            check_ipv6cp_open(now_us);
        }
    } else if (code == kPppConfAck) {
        if (id == ipv6cp_req_id_) {
            ipv6cp_our_acked_ = true;
            check_ipv6cp_open(now_us);
        }
    } else if (code == kPppConfNak) {
        if (id == ipv6cp_req_id_) {
            size_t pos = 4;
            while (pos + 2 <= plen) {
                const uint8_t opt = data[pos];
                const uint8_t olen = data[pos + 1];
                if (olen < 2 || pos + olen > plen) break;
                if (opt == 1 && olen == 10) {
                    std::memcpy(our_iid_, data + pos + 2, 8);
                }
                pos += olen;
            }
            send_ipv6cp_conf_req(now_us);
        }
    } else if (code == kPppConfRej) {
        if (id == ipv6cp_req_id_) {
            ipv6cp_rejected_ = true;
        }
    } else if (code == kPppTermReq) {
        uint8_t tack[4] = {kPppTermAck, id, 0, 4};
        send_ppp_packet(kPppProtoIpv6cp, tack, 4);
        ipv6cp_our_acked_ = false;
        ipv6cp_peer_acked_ = false;
        dhcp6_state_ = Dhcp6State::Idle;
        lan_ipv6_prefix_ = {};
    }
}

void CpeNet::send_ipcp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t buf[28];
    size_t pos = 4;
    buf[pos++] = 3; // IP-Address
    buf[pos++] = 6;
    write_be32(buf + pos, wan_ip_);
    pos += 4;
    if (ipcp_want_dns1_) {
        buf[pos++] = 129; // Primary DNS
        buf[pos++] = 6;
        write_be32(buf + pos, wan_dns1_);
        pos += 4;
    }
    if (ipcp_want_dns2_) {
        buf[pos++] = 131; // Secondary DNS
        buf[pos++] = 6;
        write_be32(buf + pos, wan_dns2_);
        pos += 4;
    }
    if (!retransmit) ipcp_req_id_ = ppp_next_id_++;
    buf[0] = kPppConfReq;
    buf[1] = ipcp_req_id_;
    write_be16(buf + 2, static_cast<uint16_t>(pos));
    send_ppp_packet(kPppProtoIpcp, buf, pos);
    ipcp_timer_us_ = now_us + kPppRetryUs;
}

void CpeNet::check_ipcp_open(uint64_t now_us) {
    if (!ipcp_our_acked_ || !ipcp_peer_acked_ || wan_ip_ == 0) return;
    if (ppp_state_ != PppState::Up) {
        ppp_state_ = PppState::Up;
        session_up_us_ = now_us;
        echo_timer_us_ = now_us + kLcpEchoIntervalUs;
        echo_missed_ = 0;
    }
    if (!ipcp_logged_up_) {
        ipcp_logged_up_ = true;
        char ip_s[16], peer_s[16], dns_s[16];
        format_ipv4(wan_ip_, ip_s, sizeof(ip_s));
        format_ipv4(wan_peer_ip_, peer_s, sizeof(peer_s));
        format_ipv4(wan_dns1_ ? wan_dns1_ : kFallbackDns, dns_s, sizeof(dns_s));
        log_event("%%PPPOE-5-SESSION_UP: sid %u IP %s peer %s DNS %s", session_id_, ip_s, peer_s, dns_s);
    }
}

void CpeNet::handle_ipcp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (ppp_state_ != PppState::IpcpNegotiating && ppp_state_ != PppState::Up) return;
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.ipcp_rx;

    if (code == kPppConfReq) {
        uint8_t rej[64];
        size_t rej_len = 4;
        uint32_t peer_ip = wan_peer_ip_;
        size_t pos = 4;
        while (pos + 2 <= plen) {
            const uint8_t opt = data[pos];
            const uint8_t olen = data[pos + 1];
            if (olen < 2 || pos + olen > plen) break;
            if (opt == 3 && olen == 6) {
                peer_ip = read_be32(data + pos + 2);
            } else {
                if (rej_len + olen <= sizeof(rej)) {
                    std::memcpy(rej + rej_len, data + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }
        if (rej_len > 4) {
            rej[0] = kPppConfRej;
            rej[1] = id;
            write_be16(rej + 2, static_cast<uint16_t>(rej_len));
            send_ppp_packet(kPppProtoIpcp, rej, rej_len);
        } else {
            wan_peer_ip_ = peer_ip;
            uint8_t ack[64];
            const size_t copy = std::min<size_t>(plen, sizeof(ack));
            std::memcpy(ack, data, copy);
            ack[0] = kPppConfAck;
            send_ppp_packet(kPppProtoIpcp, ack, copy);
            ipcp_peer_acked_ = true;
            check_ipcp_open(now_us);
        }
    } else if (code == kPppConfAck) {
        if (id == ipcp_req_id_) {
            ipcp_our_acked_ = true;
            check_ipcp_open(now_us);
        }
    } else if (code == kPppConfNak) {
        if (id == ipcp_req_id_) {
            size_t pos = 4;
            while (pos + 2 <= plen) {
                const uint8_t opt = data[pos];
                const uint8_t olen = data[pos + 1];
                if (olen < 2 || pos + olen > plen) break;
                if (opt == 3 && olen == 6) wan_ip_ = read_be32(data + pos + 2);
                else if (opt == 129 && olen == 6) wan_dns1_ = read_be32(data + pos + 2);
                else if (opt == 131 && olen == 6) wan_dns2_ = read_be32(data + pos + 2);
                pos += olen;
            }
            send_ipcp_conf_req(now_us);
        }
    } else if (code == kPppConfRej) {
        if (id == ipcp_req_id_) {
            size_t pos = 4;
            while (pos + 2 <= plen) {
                const uint8_t opt = data[pos];
                const uint8_t olen = data[pos + 1];
                if (olen < 2 || pos + olen > plen) break;
                if (opt == 129) ipcp_want_dns1_ = false;
                else if (opt == 131) ipcp_want_dns2_ = false;
                pos += olen;
            }
            send_ipcp_conf_req(now_us);
        }
    }
}

// -----------------------------------------------------------------------------
// LAN Ethernet, ARP, DHCPv4 Server, DNS Proxy & Forwarding
// -----------------------------------------------------------------------------

void CpeNet::arp_learn(uint32_t ip, const uint8_t mac[6], LanPort port, uint64_t now_us) {
    if (ip == 0 || ip == cfg_.lan_ip || !is_lan_ip(ip) || is_broadcast_mac(mac)) return;
    ArpEntry* free_slot = nullptr;
    ArpEntry* oldest = &arp_[0];
    for (size_t i = 0; i < kMaxArpEntries; ++i) {
        if (arp_[i].used && arp_[i].ip == ip) {
            std::memcpy(arp_[i].mac, mac, 6);
            arp_[i].port = port;
            arp_[i].last_seen_us = now_us;
            return;
        }
        if (!arp_[i].used && !free_slot) free_slot = &arp_[i];
        if (arp_[i].last_seen_us < oldest->last_seen_us) oldest = &arp_[i];
    }
    ArpEntry* slot = free_slot ? free_slot : oldest;
    slot->used = true;
    slot->ip = ip;
    std::memcpy(slot->mac, mac, 6);
    slot->port = port;
    slot->last_seen_us = now_us;
}

const ArpEntry* CpeNet::arp_lookup(uint32_t ip, uint64_t now_us) const {
    for (size_t i = 0; i < kMaxArpEntries; ++i) {
        if (arp_[i].used && arp_[i].ip == ip &&
            now_us - arp_[i].last_seen_us <= kArpTimeoutUs) {
            return &arp_[i];
        }
    }
    return nullptr;
}

bool CpeNet::send_lan_eth(LanPort port, const uint8_t dst_mac[6], uint16_t ethertype,
                          const uint8_t* payload, size_t payload_len) {
    if (!lan_tx_fn_ || 14 + payload_len > sizeof(tx_eth_buf_)) {
        ++stats_.lan_tx_drops;
        return false;
    }
    std::memcpy(tx_eth_buf_, dst_mac, 6);
    std::memcpy(tx_eth_buf_ + 6, cfg_.lan_mac, 6);
    write_be16(tx_eth_buf_ + 12, ethertype);
    if (payload_len > 0 && payload && payload != tx_eth_buf_ + 14) {
        std::memcpy(tx_eth_buf_ + 14, payload, payload_len);
    }
    size_t frame_len = 14 + payload_len;
    if (frame_len < 60) {
        std::memset(tx_eth_buf_ + frame_len, 0, 60 - frame_len);
        frame_len = 60;
    }
    if (lan_tx_fn_(port, tx_eth_buf_, frame_len, user_)) {
        ++stats_.lan_tx_frames;
        return true;
    }
    ++stats_.lan_tx_drops;
    return false;
}

void CpeNet::send_arp_request(uint32_t target_ip) {
    uint8_t arp[28] = {};
    write_be16(arp + 0, 1);          // Ethernet
    write_be16(arp + 2, 0x0800);     // IPv4
    arp[4] = 6;                      // HLEN
    arp[5] = 4;                      // PLEN
    write_be16(arp + 6, 1);          // Request
    std::memcpy(arp + 8, cfg_.lan_mac, 6);
    write_be32(arp + 14, cfg_.lan_ip);
    write_be32(arp + 24, target_ip);
    send_lan_eth(LanPort::Usb, kBroadcastMac, kEthTypeArp, arp, 28);
    send_lan_eth(LanPort::Wifi, kBroadcastMac, kEthTypeArp, arp, 28);
    stats_.arp_tx += 2;
}

void CpeNet::handle_lan_arp(LanPort port, const uint8_t* payload, size_t len, uint64_t now_us) {
    if (len < 28) return;
    const uint16_t htype = read_be16(payload + 0);
    const uint16_t ptype = read_be16(payload + 2);
    if (htype != 1 || ptype != 0x0800 || payload[4] != 6 || payload[5] != 4) return;
    ++stats_.arp_rx;

    const uint16_t oper = read_be16(payload + 6);
    const uint8_t* sha = payload + 8;
    const uint32_t spa = read_be32(payload + 14);
    const uint32_t tpa = read_be32(payload + 24);
    arp_learn(spa, sha, port, now_us);

    if (oper == 1 && tpa == cfg_.lan_ip) {
        uint8_t rep[28];
        write_be16(rep + 0, 1);
        write_be16(rep + 2, 0x0800);
        rep[4] = 6;
        rep[5] = 4;
        write_be16(rep + 6, 2); // Reply
        std::memcpy(rep + 8, cfg_.lan_mac, 6);
        write_be32(rep + 14, cfg_.lan_ip);
        std::memcpy(rep + 18, sha, 6);
        write_be32(rep + 24, spa);
        if (send_lan_eth(port, sha, kEthTypeArp, rep, 28)) {
            ++stats_.arp_tx;
        }
    }
}

uint32_t CpeNet::alloc_dhcp_ip(const uint8_t mac[6], LanPort port, const char* host,
                               uint32_t requested_ip, uint64_t now_us) {
    const uint32_t net = cfg_.lan_ip & kDefaultLanMask;
    // 1. Existing lease for this MAC?
    for (size_t i = 0; i < kMaxDhcpLeases; ++i) {
        if (leases_[i].used && mac_equal(leases_[i].mac, mac)) {
            leases_[i].port = port;
            leases_[i].expires_us = now_us + kDhcpLeaseUs;
            if (host && host[0]) {
                std::strncpy(leases_[i].hostname, host, sizeof(leases_[i].hostname) - 1);
                leases_[i].hostname[sizeof(leases_[i].hostname) - 1] = '\0';
            }
            return leases_[i].ip;
        }
    }

    auto ip_in_use = [&](uint32_t ip) {
        if (ip == cfg_.lan_ip) return true;
        for (size_t i = 0; i < kMaxDhcpLeases; ++i) {
            if (leases_[i].used && leases_[i].expires_us > now_us && leases_[i].ip == ip) {
                return true;
            }
        }
        return false;
    };

    // 2. Find free or expired lease slot.
    DhcpLease* slot = nullptr;
    for (size_t i = 0; i < kMaxDhcpLeases; ++i) {
        if (!leases_[i].used || leases_[i].expires_us <= now_us) {
            slot = &leases_[i];
            break;
        }
    }
    if (!slot) {
        slot = &leases_[0];
        for (size_t i = 1; i < kMaxDhcpLeases; ++i) {
            if (leases_[i].expires_us < slot->expires_us) slot = &leases_[i];
        }
    }

    uint32_t chosen = 0;
    const uint8_t req_last = static_cast<uint8_t>(requested_ip & 0xFFu);
    if ((requested_ip & kDefaultLanMask) == net &&
        req_last >= kDhcpPoolStart && req_last < kDhcpPoolStart + kMaxDhcpLeases &&
        !ip_in_use(requested_ip)) {
        chosen = requested_ip;
    } else {
        for (uint8_t off = 0; off < kMaxDhcpLeases; ++off) {
            const uint32_t cand = net | static_cast<uint32_t>(kDhcpPoolStart + off);
            if (!ip_in_use(cand)) {
                chosen = cand;
                break;
            }
        }
    }
    if (chosen == 0) return 0;

    slot->used = true;
    std::memcpy(slot->mac, mac, 6);
    slot->ip = chosen;
    slot->port = port;
    slot->expires_us = now_us + kDhcpLeaseUs;
    slot->hostname[0] = '\0';
    if (host && host[0]) {
        std::strncpy(slot->hostname, host, sizeof(slot->hostname) - 1);
        slot->hostname[sizeof(slot->hostname) - 1] = '\0';
    }
    return chosen;
}

void CpeNet::handle_dhcp_packet(LanPort port, const uint8_t src_mac[6],
                                const uint8_t* bootp, size_t len, uint64_t now_us) {
    if (len < 240 || bootp[0] != 1 || bootp[1] != 1 || bootp[2] != 6) return;
    if (std::memcmp(bootp + 236, kDhcpMagic, 4) != 0) return;

    uint8_t msg_type = 0;
    uint32_t req_ip = 0;
    char host[24] = {};

    size_t pos = 240;
    while (pos < len) {
        const uint8_t opt = bootp[pos++];
        if (opt == 0) continue;
        if (opt == 255) break;
        if (pos >= len) break;
        const uint8_t olen = bootp[pos++];
        if (pos + olen > len) break;
        if (opt == 53 && olen == 1) {
            msg_type = bootp[pos];
        } else if (opt == 50 && olen == 4) {
            req_ip = read_be32(bootp + pos);
        } else if (opt == 12 && olen > 0) {
            const size_t n = std::min<size_t>(olen, sizeof(host) - 1);
            std::memcpy(host, bootp + pos, n);
            host[n] = '\0';
        }
        pos += olen;
    }

    const uint8_t* chaddr = bootp + 28;
    if (msg_type == 7) { // DHCPRELEASE
        for (size_t i = 0; i < kMaxDhcpLeases; ++i) {
            if (leases_[i].used && mac_equal(leases_[i].mac, chaddr)) {
                leases_[i].used = false;
            }
        }
        return;
    }
    if (msg_type != 1 && msg_type != 3) return; // Only DISCOVER (1) and REQUEST (3)

    const uint32_t ciaddr = read_be32(bootp + 12);
    if (req_ip == 0) req_ip = ciaddr;
    const uint32_t yiaddr = alloc_dhcp_ip(chaddr, port, host, req_ip, now_us);
    if (yiaddr == 0) return;
    arp_learn(yiaddr, chaddr, port, now_us);

    const uint8_t reply_type = (msg_type == 1) ? 2 : 5; // OFFER (2) or ACK (5)

    // Assemble IPv4 + UDP + BOOTP directly into tx_eth_buf_ + 14.
    uint8_t* ip = tx_eth_buf_ + 14;
    uint8_t* udp = ip + 20;
    uint8_t* rep = udp + 8;
    std::memset(rep, 0, 320);

    rep[0] = 2; // BOOTREPLY
    rep[1] = 1; // Ethernet
    rep[2] = 6; // HLEN
    std::memcpy(rep + 4, bootp + 4, 4);    // XID
    std::memcpy(rep + 10, bootp + 10, 2);  // FLAGS
    write_be32(rep + 16, yiaddr);          // YIADDR
    write_be32(rep + 20, cfg_.lan_ip);     // SIADDR
    std::memcpy(rep + 28, chaddr, 16);     // CHADDR
    std::memcpy(rep + 236, kDhcpMagic, 4);

    size_t o = 240;
    // Option 53: DHCP Message Type
    rep[o++] = 53; rep[o++] = 1; rep[o++] = reply_type;
    // Option 54: Server Identifier
    rep[o++] = 54; rep[o++] = 4; write_be32(rep + o, cfg_.lan_ip); o += 4;
    // Option 51: Lease Time (3600 s)
    rep[o++] = 51; rep[o++] = 4; write_be32(rep + o, 3600u); o += 4;
    // Option 1: Subnet Mask
    rep[o++] = 1; rep[o++] = 4; write_be32(rep + o, kDefaultLanMask); o += 4;
    // Option 3: Router
    rep[o++] = 3; rep[o++] = 4; write_be32(rep + o, cfg_.lan_ip); o += 4;
    // Option 6: DNS Server (CPE LAN IP -> transparent proxy to live PPPoE DNS)
    rep[o++] = 6; rep[o++] = 4; write_be32(rep + o, cfg_.lan_ip); o += 4;
    // End
    rep[o++] = 255;

    const size_t udp_len = 8 + o;
    const size_t ip_len = 20 + udp_len;
    const uint16_t bflags = read_be16(bootp + 10);
    const bool use_bcast = (bflags & 0x8000u) != 0;
    const uint32_t dst_ip = use_bcast ? 0xFFFFFFFFu : yiaddr;
    const uint8_t* dst_mac = use_bcast ? kBroadcastMac : src_mac;

    std::memset(ip, 0, 20);
    ip[0] = 0x45;
    write_be16(ip + 2, static_cast<uint16_t>(ip_len));
    write_be16(ip + 4, ip_id_counter_++);
    ip[8] = 64;
    ip[9] = kIpProtoUdp;
    write_be32(ip + 12, cfg_.lan_ip);
    write_be32(ip + 16, dst_ip);
    write_be16(ip + 10, inet_checksum(ip, 20));

    write_be16(udp + 0, 67);
    write_be16(udp + 2, 68);
    write_be16(udp + 4, static_cast<uint16_t>(udp_len));
    write_be16(udp + 6, 0);
    uint32_t pseudo = (cfg_.lan_ip >> 16) + (cfg_.lan_ip & 0xFFFFu) +
                      (dst_ip >> 16) + (dst_ip & 0xFFFFu) + kIpProtoUdp + udp_len;
    uint16_t ucs = inet_checksum(udp, udp_len, pseudo);
    if (ucs == 0) ucs = 0xFFFFu;
    write_be16(udp + 6, ucs);

    if (send_lan_eth(port, dst_mac, kEthTypeIpv4, ip, ip_len)) {
        if (reply_type == 2) ++stats_.dhcp_offers;
        else ++stats_.dhcp_acks;
    }
}

bool CpeNet::send_lan_ipv4_direct(LanPort port, const uint8_t dst_mac[6], const uint8_t* pkt, size_t len) {
    return send_lan_eth(port, dst_mac, kEthTypeIpv4, pkt, len);
}

bool CpeNet::send_lan_ipv4(uint32_t dst_ip, const uint8_t* pkt, size_t len, uint64_t now_us) {
    const ArpEntry* ae = arp_lookup(dst_ip, now_us);
    if (!ae) {
        send_arp_request(dst_ip);
        return false;
    }
    return send_lan_eth(ae->port, ae->mac, kEthTypeIpv4, pkt, len);
}

void CpeNet::send_lan_icmp_time_exceeded(LanPort port, const uint8_t dst_mac[6],
                                         const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl) {
    const size_t copy_len = std::min<size_t>(orig_len, static_cast<size_t>(orig_ihl) + 8);
    const size_t icmp_len = 8 + copy_len;
    const size_t ip_len = 20 + icmp_len;
    if (14 + ip_len > sizeof(tx_eth_buf_)) return;

    const uint32_t dst_ip = read_be32(orig_pkt + 12);
    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, 20 + 8);
    ip[0] = 0x45;
    write_be16(ip + 2, static_cast<uint16_t>(ip_len));
    write_be16(ip + 4, ip_id_counter_++);
    ip[8] = 64;
    ip[9] = kIpProtoIcmp;
    write_be32(ip + 12, cfg_.lan_ip);
    write_be32(ip + 16, dst_ip);
    write_be16(ip + 10, inet_checksum(ip, 20));

    uint8_t* icmp = ip + 20;
    icmp[0] = kIcmpTimeExceeded;
    icmp[1] = 0;
    std::memcpy(icmp + 8, orig_pkt, copy_len);
    write_be16(icmp + 2, inet_checksum(icmp, icmp_len));

    send_lan_eth(port, dst_mac, kEthTypeIpv4, ip, ip_len);
}

void CpeNet::on_lan_rx_eth(LanPort port, const uint8_t* eth_frame, size_t len, uint64_t now_us) {
    if (!eth_frame || len < 14) return;
    const uint8_t* dst_mac = eth_frame;
    const uint8_t* src_mac = eth_frame + 6;
    if (mac_equal(src_mac, cfg_.lan_mac)) return; // ignore our own echo
    ++stats_.lan_rx_frames;

    const uint16_t ethertype = read_be16(eth_frame + 12);
    if (ethertype == kEthTypeArp) {
        handle_lan_arp(port, eth_frame + 14, len - 14, now_us);
    } else if (ethertype == kEthTypeIpv4) {
        if (is_broadcast_mac(dst_mac) || mac_equal(dst_mac, cfg_.lan_mac)) {
            handle_lan_ipv4(port, src_mac, eth_frame + 14, len - 14, now_us);
        }
    } else if (ethertype == ipv6::kEthTypeIpv6 && cfg_.ipv6_enabled) {
        const bool is_v6_mcast = (dst_mac[0] == 0x33u && dst_mac[1] == 0x33u);
        if (is_v6_mcast || mac_equal(dst_mac, cfg_.lan_mac)) {
            handle_lan_ipv6(port, src_mac, eth_frame + 14, len - 14, now_us);
        }
    }
}

void CpeNet::handle_lan_ipv4(LanPort port, const uint8_t src_mac[6],
                             const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 20 || (pkt[0] >> 4) != 4) return;
    const uint8_t ihl = static_cast<uint8_t>((pkt[0] & 0x0Fu) * 4);
    if (ihl < 20 || ihl > len) return;
    const uint16_t tot_len = read_be16(pkt + 2);
    if (tot_len < ihl || tot_len > len || tot_len > sizeof(tx_ip_buf_)) return;

    const uint8_t proto = pkt[9];
    const uint32_t src_ip = read_be32(pkt + 12);
    const uint32_t dst_ip = read_be32(pkt + 16);

    if (src_ip != 0 && is_lan_ip(src_ip)) {
        arp_learn(src_ip, src_mac, port, now_us);
    }

    // 1. DHCPv4 client requests (UDP dst port 67)
    if (proto == kIpProtoUdp && tot_len >= ihl + 8) {
        const uint16_t dport = read_be16(pkt + ihl + 2);
        if (dport == 67 && (dst_ip == 0xFFFFFFFFu || dst_ip == cfg_.lan_ip)) {
            handle_dhcp_packet(port, src_mac, pkt + ihl + 8, tot_len - ihl - 8, now_us);
            return;
        }
    }

    // Ignore multicast / broadcast non-DHCP packets
    if (dst_ip == 0xFFFFFFFFu || (dst_ip & 0xF0000000u) == 0xE0000000u ||
        (dst_ip & 0xFFu) == 0xFFu) {
        return;
    }

    // 2. Packets addressed to CPE LAN IP (192.168.42.1)
    bool dns_proxy = false;
    uint32_t effective_dst = dst_ip;

    if (dst_ip == cfg_.lan_ip) {
        if (proto == kIpProtoIcmp && tot_len >= ihl + 8) {
            const uint8_t itype = pkt[ihl];
            if (itype == kIcmpEchoRequest) {
                ++stats_.ip_local_icmp;
                std::memcpy(tx_ip_buf_, pkt, tot_len);
                write_be32(tx_ip_buf_ + 12, cfg_.lan_ip);
                write_be32(tx_ip_buf_ + 16, src_ip);
                tx_ip_buf_[8] = 64;
                write_be16(tx_ip_buf_ + 10, 0);
                write_be16(tx_ip_buf_ + 10, inet_checksum(tx_ip_buf_, ihl));
                tx_ip_buf_[ihl] = kIcmpEchoReply;
                write_be16(tx_ip_buf_ + ihl + 2, 0);
                write_be16(tx_ip_buf_ + ihl + 2, inet_checksum(tx_ip_buf_ + ihl, tot_len - ihl));
                send_lan_ipv4_direct(port, src_mac, tx_ip_buf_, tot_len);
                return;
            }
            if (itype == kIcmpEchoReply && icmp_reply_fn_) {
                const uint16_t id = read_be16(pkt + ihl + 4);
                const uint16_t seq = read_be16(pkt + ihl + 6);
                icmp_reply_fn_(src_ip, id, seq, pkt[8], now_us, icmp_reply_user_);
                return;
            }
        }
        if (proto == kIpProtoUdp && tot_len >= ihl + 8 && read_be16(pkt + ihl + 2) == 53) {
            // Transparent UDP/53 DNS proxy -> live PPPoE DNS (or 1.1.1.1 fallback)
            dns_proxy = true;
            effective_dst = wan_dns1_ ? wan_dns1_ : kFallbackDns;
            ++stats_.dns_proxied;
        } else {
            return;
        }
    } else if (is_lan_ip(dst_ip)) {
        // 3. Intra-LAN forwarding (e.g. USB host <-> Wi-Fi client on same /24)
        const ArpEntry* ae = arp_lookup(dst_ip, now_us);
        if (ae) {
            send_lan_ipv4_direct(ae->port, ae->mac, pkt, tot_len);
        } else {
            send_arp_request(dst_ip);
        }
        return;
    }

    // 4. External WAN forwarding via PPPoE NAPT
    if (ppp_state_ != PppState::Up || wan_ip_ == 0) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return;
    }

    // Reject IP fragments on outbound NAPT
    const uint16_t frag = read_be16(pkt + 6);
    if ((frag & 0x3FFFu) != 0) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_frag;
        return;
    }

    // TTL check
    const uint8_t ttl = pkt[8];
    if (!dns_proxy && ttl <= 1) {
        send_lan_icmp_time_exceeded(port, src_mac, pkt, tot_len, ihl);
        return;
    }

    std::memcpy(tx_ip_buf_, pkt, tot_len);
    uint8_t* p = tx_ip_buf_;
    if (!dns_proxy) {
        p[8] = static_cast<uint8_t>(ttl - 1);
    }

    const size_t l4_len = tot_len - ihl;
    uint8_t* l4 = p + ihl;

    if (proto == kIpProtoTcp && l4_len >= 20) {
        const uint16_t sport = read_be16(l4 + 0);
        const uint16_t dport = read_be16(l4 + 2);
        const uint8_t tcp_flags = l4[13];
        CpeNaptEntry* e = find_or_alloc_napt_out(proto, src_ip, sport, effective_dst, dport, false, now_us);
        if (!e) {
            ++stats_.napt_drops;
            ++stats_.napt_drop_other;
            return;
        }
        if ((tcp_flags & 0x05u) != 0) e->tcp_state = 2; // FIN/RST
        else if ((tcp_flags & 0x10u) != 0 && e->tcp_state == 0) e->tcp_state = 1;
        ++e->pkts_out;

        if ((tcp_flags & 0x02u) != 0) {
            const uint16_t mru_mss = (peer_mru_ > 40) ? static_cast<uint16_t>(peer_mru_ - 40) : 1452;
            const uint16_t max_mss = std::min<uint16_t>(mru_mss, kTcpMssCap);
            if (clamp_tcp_mss(p, tot_len, ihl, max_mss)) {
                ++stats_.mss_clamped;
            }
        }

        write_be32(p + 12, wan_ip_);
        write_be16(l4 + 0, e->mapped_port);
        uint16_t tcs = read_be16(l4 + 16);
        tcs = csum_update_u32(tcs, src_ip, wan_ip_);
        tcs = csum_update_u16(tcs, sport, e->mapped_port);
        write_be16(l4 + 16, tcs);
    } else if (proto == kIpProtoUdp && l4_len >= 8) {
        const uint16_t sport = read_be16(l4 + 0);
        const uint16_t dport = read_be16(l4 + 2);
        CpeNaptEntry* e = find_or_alloc_napt_out(proto, src_ip, sport, effective_dst, dport, dns_proxy, now_us);
        if (!e) {
            ++stats_.napt_drops;
            ++stats_.napt_drop_other;
            return;
        }
        ++e->pkts_out;

        write_be32(p + 12, wan_ip_);
        if (dns_proxy) write_be32(p + 16, effective_dst);
        write_be16(l4 + 0, e->mapped_port);
        uint16_t ucs = read_be16(l4 + 6);
        if (ucs != 0) {
            ucs = csum_update_u32(ucs, src_ip, wan_ip_);
            if (dns_proxy) ucs = csum_update_u32(ucs, dst_ip, effective_dst);
            ucs = csum_update_u16(ucs, sport, e->mapped_port);
            if (ucs == 0) ucs = 0xFFFFu;
            write_be16(l4 + 6, ucs);
        }
    } else if (proto == kIpProtoIcmp && l4_len >= 8 && l4[0] == kIcmpEchoRequest) {
        const uint16_t id = read_be16(l4 + 4);
        CpeNaptEntry* e = find_or_alloc_napt_out(proto, src_ip, id, effective_dst, 0, false, now_us);
        if (!e) {
            ++stats_.napt_drops;
            ++stats_.napt_drop_other;
            return;
        }
        ++e->pkts_out;

        write_be32(p + 12, wan_ip_);
        write_be16(l4 + 4, e->mapped_port);
        uint16_t ics = read_be16(l4 + 2);
        ics = csum_update_u16(ics, id, e->mapped_port);
        write_be16(l4 + 2, ics);
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return;
    }

    // Recompute IPv4 header checksum
    write_be16(p + 10, 0);
    write_be16(p + 10, inet_checksum(p, ihl));

    const uint16_t eff_mtu = std::min<uint16_t>(peer_mru_, kDefaultPppMru);
    bool sent = false;
    if (tot_len <= eff_mtu) {
        sent = send_ipv4_to_pppoe(p, tot_len);
    } else if ((frag & 0x4000u) == 0) {
        sent = send_ipv4_fragmented_to_pppoe(p, tot_len, ihl);
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_mtu;
        return;
    }

    if (sent) {
        ++stats_.napt_out_pkts;
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_tx_full;
    }
}

// -----------------------------------------------------------------------------
// WAN PPPoE IPv4 RX -> Local or Reverse NAPT -> LAN
// -----------------------------------------------------------------------------

bool CpeNet::send_ipv4_to_pppoe(const uint8_t* pkt, size_t len) {
    if (ppp_state_ != PppState::Up || len < 20 || len > kDefaultPppMru) return false;
    const size_t reserve = (len <= 256) ? kCtrlReserveCells : (kCtrlReserveCells + kBulkReserveCells);
    if (send_ppp_packet(kPppProtoIp, pkt, len, reserve)) {
        ++stats_.ppp_ip_tx;
        if (len > stats_.max_ip_tx_len) stats_.max_ip_tx_len = static_cast<uint16_t>(len);
        return true;
    }
    return false;
}

bool CpeNet::send_ipv4_fragmented_to_pppoe(const uint8_t* pkt, size_t len, uint8_t ihl) {
    const uint16_t eff_mtu = std::min<uint16_t>(peer_mru_, kDefaultPppMru);
    if (eff_mtu <= ihl + 8 || len <= ihl) return false;
    const size_t max_chunk = ((eff_mtu - ihl) / 8u) * 8u;
    if (max_chunk == 0) return false;

    const size_t payload_total = len - ihl;
    size_t offset = 0;
    while (offset < payload_total) {
        const size_t rem = payload_total - offset;
        const size_t chunk = (rem > max_chunk) ? max_chunk : rem;
        const bool more = (offset + chunk < payload_total);
        const size_t frag_len = ihl + chunk;

        std::memcpy(tx_frag_buf_, pkt, ihl);
        std::memcpy(tx_frag_buf_ + ihl, pkt + ihl + offset, chunk);
        write_be16(tx_frag_buf_ + 2, static_cast<uint16_t>(frag_len));
        const uint16_t frag_field = static_cast<uint16_t>((offset / 8u) | (more ? 0x2000u : 0x0000u));
        write_be16(tx_frag_buf_ + 6, frag_field);
        write_be16(tx_frag_buf_ + 10, 0);
        write_be16(tx_frag_buf_ + 10, inet_checksum(tx_frag_buf_, ihl));
        if (!send_ipv4_to_pppoe(tx_frag_buf_, frag_len)) return false;
        offset += chunk;
    }
    return true;
}

bool CpeNet::send_local_icmp_echo(uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us) {
    if (dst_ip == 0) return false;

    // Local LAN target?
    if (is_lan_ip(dst_ip) && dst_ip != cfg_.lan_ip) {
        uint8_t pkt[28] = {};
        pkt[0] = 0x45;
        write_be16(pkt + 2, 28);
        write_be16(pkt + 4, ip_id_counter_++);
        pkt[8] = 64;
        pkt[9] = kIpProtoIcmp;
        write_be32(pkt + 12, cfg_.lan_ip);
        write_be32(pkt + 16, dst_ip);
        write_be16(pkt + 10, inet_checksum(pkt, 20));
        pkt[20] = kIcmpEchoRequest;
        write_be16(pkt + 24, id);
        write_be16(pkt + 26, seq);
        write_be16(pkt + 22, inet_checksum(pkt + 20, 8));
        return send_lan_ipv4(dst_ip, pkt, 28, now_us);
    }

    if (ppp_state_ != PppState::Up || wan_ip_ == 0) return false;
    uint8_t pkt[28] = {};
    pkt[0] = 0x45;
    write_be16(pkt + 2, 28);
    write_be16(pkt + 4, ip_id_counter_++);
    pkt[8] = 64;
    pkt[9] = kIpProtoIcmp;
    write_be32(pkt + 12, wan_ip_);
    write_be32(pkt + 16, dst_ip);
    write_be16(pkt + 10, inet_checksum(pkt, 20));
    pkt[20] = kIcmpEchoRequest;
    write_be16(pkt + 24, id);
    write_be16(pkt + 26, seq);
    write_be16(pkt + 22, inet_checksum(pkt + 20, 8));
    return send_ipv4_to_pppoe(pkt, 28);
}

void CpeNet::handle_ppp_ipv4(const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 20 || (pkt[0] >> 4) != 4) return;
    const uint8_t ihl = static_cast<uint8_t>((pkt[0] & 0x0Fu) * 4);
    if (ihl < 20 || ihl > len) return;
    const uint16_t tot_len = read_be16(pkt + 2);
    if (tot_len < ihl || tot_len > len || tot_len > sizeof(tx_ip_buf_)) return;

    ++stats_.ppp_ip_rx;
    if (tot_len > stats_.max_ip_rx_len) stats_.max_ip_rx_len = tot_len;

    const uint32_t src_ip = read_be32(pkt + 12);
    const uint32_t dst_ip = read_be32(pkt + 16);
    if (dst_ip != wan_ip_) return;

    const uint8_t proto = pkt[9];
    const size_t l4_len = tot_len - ihl;

    // 1. Inbound ICMP Echo Request addressed to our PPPoE WAN IP (e.g. Master CLI `ping 100.64.0.2`)
    if (proto == kIpProtoIcmp && l4_len >= 8 && pkt[ihl] == kIcmpEchoRequest) {
        ++stats_.ip_local_icmp;
        std::memcpy(tx_ip_buf_, pkt, tot_len);
        write_be32(tx_ip_buf_ + 12, wan_ip_);
        write_be32(tx_ip_buf_ + 16, src_ip);
        tx_ip_buf_[8] = 64;
        write_be16(tx_ip_buf_ + 10, 0);
        write_be16(tx_ip_buf_ + 10, inet_checksum(tx_ip_buf_, ihl));
        tx_ip_buf_[ihl] = kIcmpEchoReply;
        write_be16(tx_ip_buf_ + ihl + 2, 0);
        write_be16(tx_ip_buf_ + ihl + 2, inet_checksum(tx_ip_buf_ + ihl, l4_len));
        send_ipv4_to_pppoe(tx_ip_buf_, tot_len);
        return;
    }

    // Ignore fragmented inbound packets for NAPT
    if ((read_be16(pkt + 6) & 0x3FFFu) != 0) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_frag;
        return;
    }

    std::memcpy(tx_ip_buf_, pkt, tot_len);
    uint8_t* p = tx_ip_buf_;
    uint8_t* l4 = p + ihl;
    uint32_t inner_dst = 0;

    if (proto == kIpProtoTcp && l4_len >= 20) {
        const uint16_t sport = read_be16(l4 + 0);
        const uint16_t dport = read_be16(l4 + 2);
        CpeNaptEntry* e = find_napt_in(proto, dport, src_ip, sport, now_us);
        if (!e) return;
        const uint8_t tcp_flags = l4[13];
        if ((tcp_flags & 0x05u) != 0) e->tcp_state = 2;
        else if ((tcp_flags & 0x10u) != 0 && e->tcp_state == 0) e->tcp_state = 1;
        ++e->pkts_in;
        inner_dst = e->inner_ip;

        if ((tcp_flags & 0x02u) != 0) {
            const uint16_t mru_mss = (peer_mru_ > 40) ? static_cast<uint16_t>(peer_mru_ - 40) : 1452;
            const uint16_t max_mss = std::min<uint16_t>(mru_mss, kTcpMssCap);
            if (clamp_tcp_mss(p, tot_len, ihl, max_mss)) {
                ++stats_.mss_clamped;
            }
        }

        write_be32(p + 16, e->inner_ip);
        write_be16(l4 + 2, e->inner_port);
        uint16_t tcs = read_be16(l4 + 16);
        tcs = csum_update_u32(tcs, wan_ip_, e->inner_ip);
        tcs = csum_update_u16(tcs, dport, e->inner_port);
        write_be16(l4 + 16, tcs);
    } else if (proto == kIpProtoUdp && l4_len >= 8) {
        const uint16_t sport = read_be16(l4 + 0);
        const uint16_t dport = read_be16(l4 + 2);
        CpeNaptEntry* e = find_napt_in(proto, dport, src_ip, sport, now_us);
        if (!e) return;
        ++e->pkts_in;
        inner_dst = e->inner_ip;

        write_be32(p + 16, e->inner_ip);
        if (e->dns_proxy) write_be32(p + 12, cfg_.lan_ip);
        write_be16(l4 + 2, e->inner_port);
        uint16_t ucs = read_be16(l4 + 6);
        if (ucs != 0) {
            ucs = csum_update_u32(ucs, wan_ip_, e->inner_ip);
            if (e->dns_proxy) ucs = csum_update_u32(ucs, src_ip, cfg_.lan_ip);
            ucs = csum_update_u16(ucs, dport, e->inner_port);
            if (ucs == 0) ucs = 0xFFFFu;
            write_be16(l4 + 6, ucs);
        }
    } else if (proto == kIpProtoIcmp && l4_len >= 8) {
        const uint8_t itype = l4[0];
        if (itype == kIcmpEchoReply) {
            const uint16_t id = read_be16(l4 + 4);
            const uint16_t seq = read_be16(l4 + 6);
            CpeNaptEntry* e = find_napt_in(proto, id, src_ip, 0, now_us);
            if (!e) {
                // Locally originated Slave CLI `ping <A.B.C.D>` reply
                if (icmp_reply_fn_) {
                    icmp_reply_fn_(src_ip, id, seq, p[8], now_us, icmp_reply_user_);
                }
                return;
            }
            ++e->pkts_in;
            inner_dst = e->inner_ip;
            write_be32(p + 16, e->inner_ip);
            write_be16(l4 + 4, e->inner_port);
            uint16_t ics = read_be16(l4 + 2);
            ics = csum_update_u16(ics, id, e->inner_port);
            write_be16(l4 + 2, ics);
        } else if ((itype == kIcmpTimeExceeded || itype == kIcmpDestUnreach) && l4_len >= 8 + 20 + 8) {
            // Embedded ICMP error translation (traceroute / PMTUD)
            uint8_t* emb = l4 + 8;
            if ((emb[0] >> 4) != 4) return;
            const uint8_t emb_ihl = static_cast<uint8_t>((emb[0] & 0x0Fu) * 4);
            if (emb_ihl < 20 || 8u + emb_ihl + 8u > l4_len) return;
            const uint8_t emb_proto = emb[9];
            const uint32_t emb_dst = read_be32(emb + 16);
            uint8_t* emb_l4 = emb + emb_ihl;
            uint16_t mapped = 0, rport = 0;
            if (emb_proto == kIpProtoTcp || emb_proto == kIpProtoUdp) {
                mapped = read_be16(emb_l4 + 0);
                rport = read_be16(emb_l4 + 2);
            } else if (emb_proto == kIpProtoIcmp) {
                mapped = read_be16(emb_l4 + 4);
            } else {
                return;
            }
            CpeNaptEntry* e = find_napt_in(emb_proto, mapped, emb_dst, rport, now_us);
            if (!e) return;
            ++e->pkts_in;
            inner_dst = e->inner_ip;

            write_be32(p + 16, e->inner_ip);
            write_be32(emb + 12, e->inner_ip);
            write_be16(emb + 10, 0);
            write_be16(emb + 10, inet_checksum(emb, emb_ihl));
            if (emb_proto == kIpProtoTcp || emb_proto == kIpProtoUdp) {
                write_be16(emb_l4 + 0, e->inner_port);
            } else if (emb_proto == kIpProtoIcmp) {
                write_be16(emb_l4 + 4, e->inner_port);
            }
            write_be16(l4 + 2, 0);
            write_be16(l4 + 2, inet_checksum(l4, l4_len));
        } else {
            return;
        }
    } else {
        return;
    }

    if (p[8] > 1) p[8] = static_cast<uint8_t>(p[8] - 1);
    write_be16(p + 10, 0);
    write_be16(p + 10, inet_checksum(p, ihl));

    if (send_lan_ipv4(inner_dst, p, tot_len, now_us)) {
        ++stats_.napt_in_pkts;
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
    }
}

// -----------------------------------------------------------------------------
// NAPT Table & Odd-Offset-Safe TCP MSS Clamping
// -----------------------------------------------------------------------------

bool CpeNet::is_napt_expired(const CpeNaptEntry& e, uint64_t now_us) const {
    if (!e.used) return true;
    uint64_t limit = kNaptUdpTimeoutUs;
    if (e.proto == kIpProtoTcp) {
        limit = (e.tcp_state == 1) ? kNaptTcpEstTimeoutUs : kNaptTcpInitTimeoutUs;
    } else if (e.proto == kIpProtoIcmp) {
        limit = kNaptIcmpTimeoutUs;
    }
    return now_us > e.last_used_us && (now_us - e.last_used_us) > limit;
}

uint16_t CpeNet::alloc_mapped_port(uint8_t proto) {
    for (uint32_t tries = 0; tries < (kNaptPortMax - kNaptPortMin + 1u); ++tries) {
        const uint16_t cand = next_napt_port_;
        next_napt_port_ = (next_napt_port_ >= kNaptPortMax) ? kNaptPortMin : static_cast<uint16_t>(next_napt_port_ + 1);
        bool clash = false;
        for (size_t i = 0; i < kMaxCpeNaptEntries; ++i) {
            if (napt_[i].used && napt_[i].proto == proto && napt_[i].mapped_port == cand) {
                clash = true;
                break;
            }
        }
        if (!clash) return cand;
    }
    return next_napt_port_;
}

CpeNaptEntry* CpeNet::find_or_alloc_napt_out(uint8_t proto, uint32_t inner_ip, uint16_t inner_port,
                                             uint32_t remote_ip, uint16_t remote_port,
                                             bool dns_proxy, uint64_t now_us) {
    CpeNaptEntry* free_slot = nullptr;
    CpeNaptEntry* oldest = &napt_[0];
    for (size_t i = 0; i < kMaxCpeNaptEntries; ++i) {
        auto& e = napt_[i];
        if (e.used && !is_napt_expired(e, now_us) &&
            e.proto == proto && e.inner_ip == inner_ip && e.inner_port == inner_port &&
            e.remote_ip == remote_ip && e.remote_port == remote_port &&
            e.dns_proxy == dns_proxy) {
            e.last_used_us = now_us;
            return &e;
        }
        if ((!e.used || is_napt_expired(e, now_us)) && !free_slot) {
            free_slot = &e;
        }
        if (e.last_used_us < oldest->last_used_us) {
            oldest = &e;
        }
    }
    CpeNaptEntry* slot = free_slot ? free_slot : oldest;
    slot->used = true;
    slot->dns_proxy = dns_proxy;
    slot->proto = proto;
    slot->tcp_state = 0;
    slot->inner_ip = inner_ip;
    slot->inner_port = inner_port;
    slot->remote_ip = remote_ip;
    slot->remote_port = remote_port;
    slot->mapped_port = alloc_mapped_port(proto);
    slot->last_used_us = now_us;
    slot->pkts_out = 0;
    slot->pkts_in = 0;
    return slot;
}

CpeNaptEntry* CpeNet::find_napt_in(uint8_t proto, uint16_t mapped_port, uint32_t remote_ip,
                                   uint16_t remote_port, uint64_t now_us) {
    for (size_t i = 0; i < kMaxCpeNaptEntries; ++i) {
        auto& e = napt_[i];
        if (!e.used || is_napt_expired(e, now_us)) continue;
        if (e.proto == proto && e.mapped_port == mapped_port &&
            e.remote_ip == remote_ip && (proto == kIpProtoIcmp || e.remote_port == remote_port)) {
            e.last_used_us = now_us;
            return &e;
        }
    }
    return nullptr;
}

bool CpeNet::clamp_tcp_mss(uint8_t* ip_pkt, size_t len, uint8_t ihl, uint16_t max_mss) {
    if (len < static_cast<size_t>(ihl) + 20) return false;
    uint8_t* tcp = ip_pkt + ihl;
    const size_t data_off = static_cast<size_t>((tcp[12] >> 4) * 4);
    if (data_off < 20 || static_cast<size_t>(ihl) + data_off > len) return false;

    size_t pos = 20;
    while (pos < data_off) {
        const uint8_t kind = tcp[pos];
        if (kind == 0) break;
        if (kind == 1) {
            ++pos;
            continue;
        }
        if (pos + 1 >= data_off) break;
        const uint8_t olen = tcp[pos + 1];
        if (olen < 2 || pos + olen > data_off) break;
        if (kind == 2 && olen == 4) {
            const uint16_t old_mss = read_be16(tcp + pos + 2);
            if (old_mss > max_mss) {
                const size_t val_off = pos + 2;
                uint16_t csum = read_be16(tcp + 16);
                if ((val_off & 1u) == 0u) {
                    write_be16(tcp + val_off, max_mss);
                    csum = csum_update_u16(csum, old_mss, max_mss);
                } else {
                    const uint16_t w0_old = read_be16(tcp + val_off - 1);
                    const uint16_t w1_old = read_be16(tcp + val_off + 1);
                    write_be16(tcp + val_off, max_mss);
                    const uint16_t w0_new = read_be16(tcp + val_off - 1);
                    const uint16_t w1_new = read_be16(tcp + val_off + 1);
                    csum = csum_update_u16(csum, w0_old, w0_new);
                    csum = csum_update_u16(csum, w1_old, w1_new);
                }
                write_be16(tcp + 16, csum);
                return true;
            }
            return false;
        }
        pos += olen;
    }
    return false;
}

// -----------------------------------------------------------------------------
// IPv6 WAN (RS/RA, DHCPv6-PD) & LAN (NDP, RA/SLAAC, Stateless DHCPv6, Routing)
// -----------------------------------------------------------------------------

ipv6::Ipv6Addr CpeNet::lan_ipv6_ll() const {
    uint8_t iid[8];
    ipv6::make_eui64_iid(cfg_.lan_mac, iid);
    return ipv6::make_link_local(iid);
}

ipv6::Ipv6Addr CpeNet::lan_ipv6_global() const {
    if (lan_ipv6_prefix_.is_zero()) return ipv6::Ipv6Addr{};
    uint8_t iid[8];
    ipv6::make_eui64_iid(cfg_.lan_mac, iid);
    return ipv6::make_prefix64_addr(lan_ipv6_prefix_, iid);
}

bool CpeNet::is_lan_ipv6(const ipv6::Ipv6Addr& addr) const {
    return !lan_ipv6_prefix_.is_zero() && addr.same_prefix64(lan_ipv6_prefix_);
}

void CpeNet::ndp_learn(const ipv6::Ipv6Addr& ip, const uint8_t mac[6], LanPort port, uint64_t now_us) {
    if (ip.is_zero() || ip.is_multicast() || is_broadcast_mac(mac) || mac_equal(mac, cfg_.lan_mac)) {
        return;
    }
    NdpEntry* free_slot = nullptr;
    NdpEntry* oldest = &ndp_[0];
    for (size_t i = 0; i < kMaxNdpEntries; ++i) {
        if (ndp_[i].used && ndp_[i].ip == ip) {
            std::memcpy(ndp_[i].mac, mac, 6);
            ndp_[i].port = port;
            ndp_[i].last_seen_us = now_us;
            flush_pending_ipv6(ip, mac, port);
            return;
        }
        if (!ndp_[i].used && !free_slot) free_slot = &ndp_[i];
        if (ndp_[i].last_seen_us < oldest->last_seen_us) oldest = &ndp_[i];
    }
    NdpEntry* slot = free_slot ? free_slot : oldest;
    slot->used = true;
    slot->ip = ip;
    std::memcpy(slot->mac, mac, 6);
    slot->port = port;
    slot->last_seen_us = now_us;
    flush_pending_ipv6(ip, mac, port);
}

const NdpEntry* CpeNet::ndp_lookup(const ipv6::Ipv6Addr& ip, uint64_t now_us) const {
    for (size_t i = 0; i < kMaxNdpEntries; ++i) {
        if (ndp_[i].used && ndp_[i].ip == ip &&
            (now_us < ndp_[i].last_seen_us || (now_us - ndp_[i].last_seen_us) <= kNdpTimeoutUs)) {
            return &ndp_[i];
        }
    }
    return nullptr;
}

void CpeNet::flush_pending_ipv6(const ipv6::Ipv6Addr& ip, const uint8_t mac[6], LanPort port) {
    for (auto& slot : pending_v6_) {
        if (slot.used && slot.dst == ip) {
            slot.used = false;
            send_lan_eth(port, mac, ipv6::kEthTypeIpv6, slot.pkt, slot.len);
        }
    }
}

void CpeNet::send_lan_ns(const ipv6::Ipv6Addr& target) {
    const ipv6::Ipv6Addr src = lan_ipv6_ll();
    const ipv6::Ipv6Addr dst = ipv6::make_solicited_node_mcast(target);
    uint8_t dst_mac[6];
    ipv6::make_mcast_mac(dst, dst_mac);

    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 32);
    ip[0] = 0x60;
    write_be16(ip + 4, 32);
    ip[6] = ipv6::kNextHdrIcmp6;
    ip[7] = 255;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, dst.b, 16);

    uint8_t* icmp = ip + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6NeighborSolicit;
    icmp[1] = 0;
    std::memcpy(icmp + 8, target.b, 16);
    // Option 1: Source Link-Layer Address
    icmp[24] = 1;
    icmp[25] = 1;
    std::memcpy(icmp + 26, cfg_.lan_mac, 6);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, dst.b, ipv6::kNextHdrIcmp6, icmp, 32));

    send_lan_eth(LanPort::Usb, dst_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + 32);
    send_lan_eth(LanPort::Wifi, dst_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + 32);
}

void CpeNet::send_lan_na(LanPort port, const uint8_t dst_mac[6], const ipv6::Ipv6Addr& dst_ip,
                         const ipv6::Ipv6Addr& target, bool solicited) {
    const ipv6::Ipv6Addr src = target.is_link_local() ? lan_ipv6_ll() : target;
    const ipv6::Ipv6Addr eff_dst = dst_ip.is_zero() ? ipv6::kAllNodesLinkLocal : dst_ip;
    uint8_t eff_mac[6];
    if (dst_ip.is_zero()) {
        ipv6::make_mcast_mac(ipv6::kAllNodesLinkLocal, eff_mac);
    } else {
        std::memcpy(eff_mac, dst_mac, 6);
    }

    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 32);
    ip[0] = 0x60;
    write_be16(ip + 4, 32);
    ip[6] = ipv6::kNextHdrIcmp6;
    ip[7] = 255;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, eff_dst.b, 16);

    uint8_t* icmp = ip + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6NeighborAdvert;
    icmp[1] = 0;
    icmp[4] = solicited ? 0xE0u : 0xA0u; // R=1, S=solicited, O=1
    std::memcpy(icmp + 8, target.b, 16);
    // Option 2: Target Link-Layer Address
    icmp[24] = 2;
    icmp[25] = 1;
    std::memcpy(icmp + 26, cfg_.lan_mac, 6);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, eff_dst.b, ipv6::kNextHdrIcmp6, icmp, 32));

    if (send_lan_eth(port, eff_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + 32)) {
        ++stats_.lan_na_tx;
    }
}

void CpeNet::send_lan_ra_port(LanPort port, const uint8_t dst_mac[6],
                              const ipv6::Ipv6Addr& dst_ip, uint64_t now_us) {
    (void)now_us;
    if (!cfg_.ipv6_enabled) return;

    const ipv6::Ipv6Addr src = lan_ipv6_ll();
    const bool have_pfx = !lan_ipv6_prefix_.is_zero();
    const bool is_ula = have_pfx && lan_ipv6_prefix_.is_ula();
    const uint16_t eff_mtu = std::min<uint16_t>(std::min<uint16_t>(peer_mru_, wan_ipv6_mtu_), kDefaultPppMru);

    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 160);
    uint8_t* ra = ip + ipv6::kIpv6HdrLen;
    size_t ra_len = 16;

    ra[0] = ipv6::kIcmp6RouterAdvert;
    ra[1] = 0;
    ra[4] = 64;   // Cur Hop Limit
    ra[5] = 0x40; // M=0 (SLAAC), O=1 (stateless DHCPv6 DNS available)
    write_be16(ra + 6, (have_pfx && ipv6cp_our_acked_ && ipv6cp_peer_acked_) ? 1800u : 0u);

    // Option 1: Source Link-Layer Address (8 bytes)
    ra[ra_len + 0] = 1;
    ra[ra_len + 1] = 1;
    std::memcpy(ra + ra_len + 2, cfg_.lan_mac, 6);
    ra_len += 8;

    // Option 5: MTU (8 bytes)
    ra[ra_len + 0] = 5;
    ra[ra_len + 1] = 1;
    write_be32(ra + ra_len + 4, eff_mtu);
    ra_len += 8;

    // Option 3: Active Prefix Information Option (32 bytes)
    if (have_pfx) {
        ra[ra_len + 0] = 3;
        ra[ra_len + 1] = 4; // 32 bytes
        ra[ra_len + 2] = 64;
        ra[ra_len + 3] = 0xC0; // L=1 (on-link), A=1 (autonomous SLAAC)
        write_be32(ra + ra_len + 4, is_ula ? 120u : 7200u);  // Valid lifetime
        write_be32(ra + ra_len + 8, is_ula ? 60u : 3600u);   // Preferred lifetime
        std::memcpy(ra + ra_len + 16, lan_ipv6_prefix_.b, 16);
        ra_len += 32;
    }

    // Optional deprecation PIO when renumbering from old prefix (e.g. ULA -> global /64)
    if (prev_prefix_deprecate_count_ > 0 && !prev_lan_ipv6_prefix_.is_zero() &&
        prev_lan_ipv6_prefix_ != lan_ipv6_prefix_) {
        ra[ra_len + 0] = 3;
        ra[ra_len + 1] = 4;
        ra[ra_len + 2] = 64;
        ra[ra_len + 3] = 0xC0;
        write_be32(ra + ra_len + 4, 60u); // short valid lifetime
        write_be32(ra + ra_len + 8, 0u);  // preferred lifetime = 0 (deprecated)
        std::memcpy(ra + ra_len + 16, prev_lan_ipv6_prefix_.b, 16);
        ra_len += 32;
    }

    // Option 25: RDNSS (RFC 8106)
    ipv6::Ipv6Addr d1 = wan_ipv6_dns1_;
    ipv6::Ipv6Addr d2 = wan_ipv6_dns2_;
    if (d1.is_zero() && have_pfx && !is_ula) {
        d1 = ipv6::kFallbackDns6Primary;
        d2 = ipv6::kFallbackDns6Secondary;
    }
    const int ndns = (!d1.is_zero() ? 1 : 0) + (!d2.is_zero() ? 1 : 0);
    if (ndns > 0) {
        ra[ra_len + 0] = 25;
        ra[ra_len + 1] = static_cast<uint8_t>(1 + 2 * ndns);
        write_be32(ra + ra_len + 4, 1800u);
        std::memcpy(ra + ra_len + 8, d1.b, 16);
        if (ndns == 2) std::memcpy(ra + ra_len + 24, d2.b, 16);
        ra_len += static_cast<size_t>(8 + 16 * ndns);
    }

    ip[0] = 0x60;
    write_be16(ip + 4, static_cast<uint16_t>(ra_len));
    ip[6] = ipv6::kNextHdrIcmp6;
    ip[7] = 255;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, dst_ip.b, 16);
    write_be16(ra + 2, ipv6::ipv6_upper_checksum(src.b, dst_ip.b, ipv6::kNextHdrIcmp6, ra, ra_len));

    if (send_lan_eth(port, dst_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + ra_len)) {
        ++stats_.lan_ra_tx;
    }
}

void CpeNet::send_lan_ra_all(uint64_t now_us) {
    uint8_t mcast_mac[6];
    ipv6::make_mcast_mac(ipv6::kAllNodesLinkLocal, mcast_mac);
    send_lan_ra_port(LanPort::Usb, mcast_mac, ipv6::kAllNodesLinkLocal, now_us);
    send_lan_ra_port(LanPort::Wifi, mcast_mac, ipv6::kAllNodesLinkLocal, now_us);
    if (prev_prefix_deprecate_count_ > 0) {
        --prev_prefix_deprecate_count_;
        if (prev_prefix_deprecate_count_ == 0) {
            prev_lan_ipv6_prefix_ = {};
        }
    }
}

bool CpeNet::send_lan_ipv6(const ipv6::Ipv6Addr& dst_ip, const uint8_t* pkt, size_t len, uint64_t now_us) {
    const NdpEntry* ne = ndp_lookup(dst_ip, now_us);
    if (ne) {
        return send_lan_eth(ne->port, ne->mac, ipv6::kEthTypeIpv6, pkt, len);
    }
    // Queue packet while resolving LAN neighbor via Neighbor Solicitation.
    if (len <= sizeof(pending_v6_[0].pkt)) {
        PendingIpv6* slot = &pending_v6_[0];
        if (pending_v6_[0].used && !pending_v6_[1].used) slot = &pending_v6_[1];
        else if (pending_v6_[0].used && pending_v6_[1].used &&
                 pending_v6_[1].queued_us < pending_v6_[0].queued_us) slot = &pending_v6_[1];
        slot->used = true;
        slot->dst = dst_ip;
        slot->len = static_cast<uint16_t>(len);
        slot->queued_us = now_us;
        std::memcpy(slot->pkt, pkt, len);
    }
    send_lan_ns(dst_ip);
    return true;
}

void CpeNet::send_lan_icmp6_error(LanPort port, const uint8_t dst_mac[6], uint8_t type, uint8_t code,
                                  uint32_t param, const uint8_t* orig_pkt, size_t orig_len) {
    const size_t max_q = std::min<size_t>(orig_len, 1280u - ipv6::kIpv6HdrLen - 8u);
    const size_t qlen = std::min<size_t>(max_q, sizeof(tx_eth_buf_) - 14u - ipv6::kIpv6HdrLen - 8u);
    const size_t icmp_len = 8 + qlen;
    const ipv6::Ipv6Addr src = lan_ipv6_global().is_zero() ? lan_ipv6_ll() : lan_ipv6_global();

    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 8);
    ip[0] = 0x60;
    write_be16(ip + 4, static_cast<uint16_t>(icmp_len));
    ip[6] = ipv6::kNextHdrIcmp6;
    ip[7] = 64;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, orig_pkt + 8, 16);

    uint8_t* icmp = ip + ipv6::kIpv6HdrLen;
    icmp[0] = type;
    icmp[1] = code;
    write_be32(icmp + 4, param);
    std::memcpy(icmp + 8, orig_pkt, qlen);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(ip + 8, ip + 24, ipv6::kNextHdrIcmp6, icmp, icmp_len));
    send_lan_eth(port, dst_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + icmp_len);
}

void CpeNet::send_wan_icmp6_error(uint8_t type, uint8_t code, uint32_t param,
                                  const uint8_t* orig_pkt, size_t orig_len) {
    const size_t max_q = std::min<size_t>(orig_len, 1280u - ipv6::kIpv6HdrLen - 8u);
    const size_t qlen = std::min<size_t>(max_q, sizeof(tx_ip_buf_) - ipv6::kIpv6HdrLen - 8u);
    const size_t icmp_len = 8 + qlen;
    const size_t total = ipv6::kIpv6HdrLen + icmp_len;
    if (total > peer_mru_) return;

    const ipv6::Ipv6Addr src = lan_ipv6_global().is_zero() ? ipv6::make_link_local(our_iid_) : lan_ipv6_global();
    uint8_t* ip = tx_ip_buf_;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 8);
    ip[0] = 0x60;
    write_be16(ip + 4, static_cast<uint16_t>(icmp_len));
    ip[6] = ipv6::kNextHdrIcmp6;
    ip[7] = 64;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, orig_pkt + 8, 16);

    uint8_t* icmp = ip + ipv6::kIpv6HdrLen;
    icmp[0] = type;
    icmp[1] = code;
    write_be32(icmp + 4, param);
    std::memcpy(icmp + 8, orig_pkt, qlen);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(ip + 8, ip + 24, ipv6::kNextHdrIcmp6, icmp, icmp_len));
    send_ipv6_to_pppoe(ip, total);
}

void CpeNet::handle_lan_dhcp6_info(LanPort port, const uint8_t src_mac[6],
                                   const uint8_t* ipv6_pkt, size_t len) {
    if (len < ipv6::kIpv6HdrLen + 8 + 4) return;
    const uint8_t* udp = ipv6_pkt + ipv6::kIpv6HdrLen;
    const uint16_t sport = read_be16(udp);
    const uint16_t udp_len = read_be16(udp + 4);
    if (udp_len < 12 || ipv6::kIpv6HdrLen + udp_len > len) return;
    const uint8_t* msg = udp + 8;
    const size_t msg_len = static_cast<size_t>(udp_len) - 8;
    if (msg[0] != ipv6::kDhcp6InfoReq) return;

    const uint8_t* client_id = nullptr;
    uint16_t client_id_len = 0;
    size_t pos = 4;
    while (pos + 4 <= msg_len) {
        const uint16_t oc = read_be16(msg + pos);
        const uint16_t ol = read_be16(msg + pos + 2);
        pos += 4;
        if (pos + ol > msg_len) break;
        if (oc == ipv6::kDhcp6OptClientId && ol <= 64) {
            client_id = msg + pos;
            client_id_len = ol;
        }
        pos += ol;
    }

    const ipv6::Ipv6Addr src = lan_ipv6_ll();
    ipv6::Ipv6Addr dst{};
    std::memcpy(dst.b, ipv6_pkt + 8, 16);

    uint8_t* ip = tx_eth_buf_ + 14;
    std::memset(ip, 0, ipv6::kIpv6HdrLen + 8);
    uint8_t* d6 = ip + ipv6::kIpv6HdrLen + 8;
    size_t off = 4;
    d6[0] = ipv6::kDhcp6Reply;
    d6[1] = msg[1];
    d6[2] = msg[2];
    d6[3] = msg[3];

    auto add_opt = [&](uint16_t code, const uint8_t* val, uint16_t vlen) {
        if (off + 4 + vlen > 256) return;
        write_be16(d6 + off, code);
        write_be16(d6 + off + 2, vlen);
        if (vlen > 0 && val) std::memcpy(d6 + off + 4, val, vlen);
        off += 4 + vlen;
    };

    if (client_id && client_id_len > 0) add_opt(ipv6::kDhcp6OptClientId, client_id, client_id_len);
    uint8_t sduid[10];
    write_be16(sduid + 0, 3);
    write_be16(sduid + 2, 1);
    std::memcpy(sduid + 4, cfg_.lan_mac, 6);
    add_opt(ipv6::kDhcp6OptServerId, sduid, sizeof(sduid));

    ipv6::Ipv6Addr d1 = wan_ipv6_dns1_;
    ipv6::Ipv6Addr d2 = wan_ipv6_dns2_;
    if (d1.is_zero() && !lan_ipv6_prefix_.is_zero() && !lan_ipv6_prefix_.is_ula()) {
        d1 = ipv6::kFallbackDns6Primary;
        d2 = ipv6::kFallbackDns6Secondary;
    }
    if (!d1.is_zero()) {
        uint8_t dbuf[32];
        std::memcpy(dbuf, d1.b, 16);
        uint16_t dlen = 16;
        if (!d2.is_zero()) { std::memcpy(dbuf + 16, d2.b, 16); dlen = 32; }
        add_opt(ipv6::kDhcp6OptDnsServers, dbuf, dlen);
    }

    const size_t out_udp_len = 8 + off;
    ip[0] = 0x60;
    write_be16(ip + 4, static_cast<uint16_t>(out_udp_len));
    ip[6] = ipv6::kNextHdrUdp;
    ip[7] = 64;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, dst.b, 16);

    uint8_t* oudp = ip + ipv6::kIpv6HdrLen;
    write_be16(oudp + 0, ipv6::kDhcp6ServerPort);
    write_be16(oudp + 2, sport ? sport : ipv6::kDhcp6ClientPort);
    write_be16(oudp + 4, static_cast<uint16_t>(out_udp_len));
    write_be16(oudp + 6, 0);
    uint16_t csum = ipv6::ipv6_upper_checksum(src.b, dst.b, ipv6::kNextHdrUdp, oudp, out_udp_len);
    if (csum == 0) csum = 0xFFFFu;
    write_be16(oudp + 6, csum);

    send_lan_eth(port, src_mac, ipv6::kEthTypeIpv6, ip, ipv6::kIpv6HdrLen + out_udp_len);
}

void CpeNet::handle_lan_ipv6(LanPort port, const uint8_t src_mac[6],
                             const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < ipv6::kIpv6HdrLen || (pkt[0] >> 4) != 6) return;
    const uint16_t plen = read_be16(pkt + 4);
    const size_t tot_len = ipv6::kIpv6HdrLen + plen;
    if (tot_len > len || tot_len > sizeof(tx_ip_buf_)) return;

    const uint8_t next_hdr = pkt[6];
    const uint8_t hop_limit = pkt[7];
    ipv6::Ipv6Addr src{}, dst{};
    std::memcpy(src.b, pkt + 8, 16);
    std::memcpy(dst.b, pkt + 24, 16);

    if (!src.is_zero() && !src.is_multicast()) {
        ndp_learn(src, src_mac, port, now_us);
    }

    const ipv6::Ipv6Addr my_ll = lan_ipv6_ll();
    const ipv6::Ipv6Addr my_glob = lan_ipv6_global();

    // 1. ICMPv6 Neighbor Discovery (RS / NS / NA)
    if (next_hdr == ipv6::kNextHdrIcmp6 && plen >= 8) {
        const uint8_t itype = pkt[ipv6::kIpv6HdrLen];
        if (itype == ipv6::kIcmp6RouterSolicit) {
            ++stats_.lan_rs_rx;
            if (!src.is_zero()) {
                send_lan_ra_port(port, src_mac, src, now_us);
            } else {
                uint8_t mcast_mac[6];
                ipv6::make_mcast_mac(ipv6::kAllNodesLinkLocal, mcast_mac);
                send_lan_ra_port(port, mcast_mac, ipv6::kAllNodesLinkLocal, now_us);
            }
            return;
        }
        if (itype == ipv6::kIcmp6NeighborSolicit && plen >= 24) {
            ++stats_.lan_ns_rx;
            ipv6::Ipv6Addr target{};
            std::memcpy(target.b, pkt + ipv6::kIpv6HdrLen + 8, 16);
            if (target == my_ll || (!my_glob.is_zero() && target == my_glob)) {
                send_lan_na(port, src_mac, src, target, !src.is_zero());
                return;
            }
            // Bridge non-local NS across Usb0 <-> Wlan0 for intra-LAN hosts.
            const LanPort other = (port == LanPort::Usb) ? LanPort::Wifi : LanPort::Usb;
            uint8_t dmac[6];
            if (dst.is_multicast()) ipv6::make_mcast_mac(dst, dmac);
            else {
                const NdpEntry* ne = ndp_lookup(dst, now_us);
                if (!ne || ne->port == port) return;
                std::memcpy(dmac, ne->mac, 6);
            }
            send_lan_eth(other, dmac, ipv6::kEthTypeIpv6, pkt, tot_len);
            return;
        }
        if (itype == ipv6::kIcmp6NeighborAdvert && plen >= 24) {
            ipv6::Ipv6Addr target{};
            std::memcpy(target.b, pkt + ipv6::kIpv6HdrLen + 8, 16);
            // Parse optional Target Link-Layer Address (Option 2)
            const uint8_t* lla = src_mac;
            if (plen >= 32 && pkt[ipv6::kIpv6HdrLen + 24] == 2 && pkt[ipv6::kIpv6HdrLen + 25] == 1) {
                lla = pkt + ipv6::kIpv6HdrLen + 26;
            }
            ndp_learn(target, lla, port, now_us);
            return;
        }
    }

    // 2. Stateless DHCPv6 Information-Request on LAN (UDP dst port 547)
    if (next_hdr == ipv6::kNextHdrUdp && plen >= 12) {
        const uint16_t dport = read_be16(pkt + ipv6::kIpv6HdrLen + 2);
        if (dport == ipv6::kDhcp6ServerPort &&
            (dst == ipv6::kAllDhcpRelayServers || dst == my_ll)) {
            handle_lan_dhcp6_info(port, src_mac, pkt, tot_len);
            return;
        }
    }

    // 3. Packets addressed to Slave's own Lan0 IPv6 (LL or Global/ULA)
    if (dst == my_ll || (!my_glob.is_zero() && dst == my_glob)) {
        if (next_hdr == ipv6::kNextHdrIcmp6 && plen >= 8) {
            const uint8_t itype = pkt[ipv6::kIpv6HdrLen];
            if (itype == ipv6::kIcmp6EchoRequest && pkt[ipv6::kIpv6HdrLen + 1] == 0) {
                ++stats_.ipv6_local_icmp;
                uint8_t* rep = tx_eth_buf_ + 14;
                std::memcpy(rep, pkt, tot_len);
                std::memcpy(rep + 8, dst.b, 16);
                std::memcpy(rep + 24, src.b, 16);
                rep[7] = 64;
                uint8_t* ricmp = rep + ipv6::kIpv6HdrLen;
                ricmp[0] = ipv6::kIcmp6EchoReply;
                write_be16(ricmp + 2, 0);
                write_be16(ricmp + 2, ipv6::ipv6_upper_checksum(rep + 8, rep + 24,
                                                               ipv6::kNextHdrIcmp6, ricmp, plen));
                send_lan_eth(port, src_mac, ipv6::kEthTypeIpv6, rep, tot_len);
                return;
            }
            if (itype == ipv6::kIcmp6EchoReply && icmp6_reply_fn_) {
                const uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
                icmp6_reply_fn_(src, read_be16(icmp + 4), read_be16(icmp + 6), hop_limit, now_us, icmp6_reply_user_);
                return;
            }
        }
        return;
    }

    // Ignore multicast / link-local / loopback / unspecified forwarding
    if (dst.is_zero() || dst.is_multicast() || dst.is_link_local() || dst.is_loopback() ||
        src.is_zero() || src.is_multicast() || src.is_link_local()) {
        return;
    }

    // 4. Intra-LAN IPv6 forwarding (within delegated /64)
    if (is_lan_ipv6(dst)) {
        const NdpEntry* ne = ndp_lookup(dst, now_us);
        if (ne) {
            if (ne->port != port || !mac_equal(ne->mac, src_mac)) {
                send_lan_eth(ne->port, ne->mac, ipv6::kEthTypeIpv6, pkt, tot_len);
            }
        } else {
            send_lan_ipv6(dst, pkt, tot_len, now_us);
        }
        return;
    }

    // 5. Native IPv6 forwarding to PPPoE WAN (no NAT66 on Slave!)
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) {
        ++stats_.ipv6_drops;
        return;
    }

    if (hop_limit <= 1) {
        send_lan_icmp6_error(port, src_mac, ipv6::kIcmp6TimeExceeded, 0, 0, pkt, tot_len);
        return;
    }

    const uint16_t eff_mtu = std::min<uint16_t>(std::min<uint16_t>(peer_mru_, wan_ipv6_mtu_), kDefaultPppMru);
    if (tot_len > eff_mtu) {
        send_lan_icmp6_error(port, src_mac, ipv6::kIcmp6PacketTooBig, 0, eff_mtu, pkt, tot_len);
        ++stats_.ipv6_drops;
        return;
    }

    std::memcpy(tx_ip_buf_, pkt, tot_len);
    tx_ip_buf_[7] = static_cast<uint8_t>(hop_limit - 1);

    if (next_hdr == ipv6::kNextHdrTcp) {
        const uint16_t mru_mss = (eff_mtu > 80) ? static_cast<uint16_t>(eff_mtu - 80) : 536;
        const uint16_t max_mss = std::min<uint16_t>(mru_mss, kTcpMssCap);
        if (ipv6::ipv6_clamp_tcp_mss(tx_ip_buf_, tot_len, max_mss)) {
            ++stats_.mss_clamped;
        }
    }

    if (send_ipv6_to_pppoe(tx_ip_buf_, tot_len)) {
        ++stats_.ipv6_fwd_out;
    } else {
        ++stats_.ipv6_drops;
    }
}

bool CpeNet::send_ipv6_to_pppoe(const uint8_t* pkt, size_t len) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_ || len < ipv6::kIpv6HdrLen || len > kDefaultPppMru) {
        return false;
    }
    const size_t reserve = (len <= 256) ? kCtrlReserveCells : (kCtrlReserveCells + kBulkReserveCells);
    if (send_ppp_packet(kPppProtoIpv6, pkt, len, reserve)) {
        ++stats_.ppp_ipv6_tx;
        return true;
    }
    return false;
}

void CpeNet::send_wan_rs(uint64_t now_us) {
    const ipv6::Ipv6Addr src = ipv6::make_link_local(our_iid_);
    uint8_t* pkt = tx_ip_buf_;
    std::memset(pkt, 0, ipv6::kIpv6HdrLen + 8);
    pkt[0] = 0x60;
    write_be16(pkt + 4, 8);
    pkt[6] = ipv6::kNextHdrIcmp6;
    pkt[7] = 255;
    std::memcpy(pkt + 8, src.b, 16);
    std::memcpy(pkt + 24, ipv6::kAllRoutersLinkLocal.b, 16);

    uint8_t* rs = pkt + ipv6::kIpv6HdrLen;
    rs[0] = ipv6::kIcmp6RouterSolicit;
    rs[1] = 0;
    write_be16(rs + 2, ipv6::ipv6_upper_checksum(src.b, ipv6::kAllRoutersLinkLocal.b,
                                                 ipv6::kNextHdrIcmp6, rs, 8));
    send_ipv6_to_pppoe(pkt, ipv6::kIpv6HdrLen + 8);
    wan_rs_timer_us_ = now_us + kWanRsRetryUs;
}

void CpeNet::send_wan_dhcp6(uint8_t msg_type, uint64_t now_us) {
    const ipv6::Ipv6Addr src = ipv6::make_link_local(our_iid_);
    const ipv6::Ipv6Addr dst = ipv6::kAllDhcpRelayServers;

    uint8_t* pkt = tx_ip_buf_;
    std::memset(pkt, 0, ipv6::kIpv6HdrLen + 8);
    uint8_t* d6 = pkt + ipv6::kIpv6HdrLen + 8;
    size_t off = 4;

    ++dhcp6_txid_;
    if ((dhcp6_txid_ & 0x00FFFFFFu) == 0) dhcp6_txid_ = 1;
    d6[0] = msg_type;
    d6[1] = static_cast<uint8_t>((dhcp6_txid_ >> 16) & 0xFFu);
    d6[2] = static_cast<uint8_t>((dhcp6_txid_ >> 8) & 0xFFu);
    d6[3] = static_cast<uint8_t>(dhcp6_txid_ & 0xFFu);

    auto add_opt = [&](uint16_t code, const uint8_t* val, uint16_t vlen) {
        if (off + 4 + vlen > 256) return;
        write_be16(d6 + off, code);
        write_be16(d6 + off + 2, vlen);
        if (vlen > 0 && val) std::memcpy(d6 + off + 4, val, vlen);
        off += 4 + vlen;
    };

    // Option 1: Client DUID-LL
    uint8_t cduid[10];
    write_be16(cduid + 0, 3);
    write_be16(cduid + 2, 1);
    std::memcpy(cduid + 4, cfg_.lan_mac, 6);
    add_opt(ipv6::kDhcp6OptClientId, cduid, sizeof(cduid));

    // Option 2: Server ID (for Request / Renew)
    if ((msg_type == ipv6::kDhcp6Request || msg_type == ipv6::kDhcp6Renew) && dhcp6_server_duid_len_ > 0) {
        add_opt(ipv6::kDhcp6OptServerId, dhcp6_server_duid_, dhcp6_server_duid_len_);
    }

    // Option 8: Elapsed Time (0)
    uint8_t elapsed[2] = {0, 0};
    add_opt(ipv6::kDhcp6OptElapsed, elapsed, 2);

    // Option 25: IA_PD (requesting /64 delegation)
    if (!lan_ipv6_prefix_.is_zero() && (msg_type == ipv6::kDhcp6Request || msg_type == ipv6::kDhcp6Renew)) {
        uint8_t iapd[12 + 4 + 25];
        write_be32(iapd + 0, dhcp6_iaid_);
        write_be32(iapd + 4, 0);
        write_be32(iapd + 8, 0);
        write_be16(iapd + 12, ipv6::kDhcp6OptIaPrefix);
        write_be16(iapd + 14, 25);
        write_be32(iapd + 16, 3600);
        write_be32(iapd + 20, 7200);
        iapd[24] = 64;
        std::memcpy(iapd + 25, lan_ipv6_prefix_.b, 16);
        add_opt(ipv6::kDhcp6OptIaPd, iapd, sizeof(iapd));
    } else {
        uint8_t iapd[12];
        write_be32(iapd + 0, dhcp6_iaid_);
        write_be32(iapd + 4, 0);
        write_be32(iapd + 8, 0);
        add_opt(ipv6::kDhcp6OptIaPd, iapd, sizeof(iapd));
    }

    // Option 6: Option Request Option (request DNS_SERVERS Opt 23)
    uint8_t oro[2];
    write_be16(oro, ipv6::kDhcp6OptDnsServers);
    add_opt(ipv6::kDhcp6OptOro, oro, sizeof(oro));

    const size_t udp_len = 8 + off;
    pkt[0] = 0x60;
    write_be16(pkt + 4, static_cast<uint16_t>(udp_len));
    pkt[6] = ipv6::kNextHdrUdp;
    pkt[7] = 64;
    std::memcpy(pkt + 8, src.b, 16);
    std::memcpy(pkt + 24, dst.b, 16);

    uint8_t* udp = pkt + ipv6::kIpv6HdrLen;
    write_be16(udp + 0, ipv6::kDhcp6ClientPort);
    write_be16(udp + 2, ipv6::kDhcp6ServerPort);
    write_be16(udp + 4, static_cast<uint16_t>(udp_len));
    write_be16(udp + 6, 0);
    uint16_t csum = ipv6::ipv6_upper_checksum(src.b, dst.b, ipv6::kNextHdrUdp, udp, udp_len);
    if (csum == 0) csum = 0xFFFFu;
    write_be16(udp + 6, csum);

    if (send_ipv6_to_pppoe(pkt, ipv6::kIpv6HdrLen + udp_len)) {
        ++stats_.dhcp6_tx;
    }
    dhcp6_timer_us_ = now_us + kDhcp6RetryUs;
}

void CpeNet::handle_wan_dhcp6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us) {
    if (len < ipv6::kIpv6HdrLen + 8 + 4) return;
    const uint8_t* udp = ipv6_pkt + ipv6::kIpv6HdrLen;
    const uint16_t udp_len = read_be16(udp + 4);
    if (udp_len < 12 || ipv6::kIpv6HdrLen + udp_len > len) return;

    const uint8_t* msg = udp + 8;
    const size_t msg_len = static_cast<size_t>(udp_len) - 8;
    const uint8_t msg_type = msg[0];
    const uint32_t rx_txid = (static_cast<uint32_t>(msg[1]) << 16) |
                             (static_cast<uint32_t>(msg[2]) << 8) | msg[3];
    if (rx_txid != (dhcp6_txid_ & 0x00FFFFFFu)) return;
    ++stats_.dhcp6_rx;

    const uint8_t* srv_duid = nullptr;
    uint16_t srv_duid_len = 0;
    bool got_pfx = false;
    ipv6::Ipv6Addr rx_pfx{};
    uint32_t rx_t1 = 1800;
    ipv6::Ipv6Addr rx_dns1{}, rx_dns2{};

    size_t pos = 4;
    while (pos + 4 <= msg_len) {
        const uint16_t oc = read_be16(msg + pos);
        const uint16_t ol = read_be16(msg + pos + 2);
        pos += 4;
        if (pos + ol > msg_len) break;
        if (oc == ipv6::kDhcp6OptServerId && ol <= sizeof(dhcp6_server_duid_)) {
            srv_duid = msg + pos;
            srv_duid_len = ol;
        } else if (oc == ipv6::kDhcp6OptDnsServers && ol >= 16) {
            std::memcpy(rx_dns1.b, msg + pos, 16);
            if (ol >= 32) std::memcpy(rx_dns2.b, msg + pos + 16, 16);
        } else if (oc == ipv6::kDhcp6OptIaPd && ol >= 12) {
            rx_t1 = read_be32(msg + pos + 4);
            size_t ipos = pos + 12;
            const size_t iend = pos + ol;
            while (ipos + 4 <= iend) {
                const uint16_t soc = read_be16(msg + ipos);
                const uint16_t sol = read_be16(msg + ipos + 2);
                ipos += 4;
                if (ipos + sol > iend) break;
                if (soc == ipv6::kDhcp6OptIaPrefix && sol >= 25) {
                    const uint32_t vlft = read_be32(msg + ipos + 4);
                    const uint8_t plen_bits = msg[ipos + 8];
                    if (vlft > 0 && plen_bits == 64) {
                        std::memcpy(rx_pfx.b, msg + ipos + 9, 16);
                        rx_pfx = rx_pfx.prefix64();
                        got_pfx = !rx_pfx.is_zero();
                    }
                }
                ipos += sol;
            }
        }
        pos += ol;
    }

    if (msg_type == ipv6::kDhcp6Advertise && dhcp6_state_ == Dhcp6State::Soliciting && got_pfx && srv_duid) {
        std::memcpy(dhcp6_server_duid_, srv_duid, srv_duid_len);
        dhcp6_server_duid_len_ = srv_duid_len;
        dhcp6_state_ = Dhcp6State::Requesting;
        send_wan_dhcp6(ipv6::kDhcp6Request, now_us);
    } else if (msg_type == ipv6::kDhcp6Reply && got_pfx) {
        if (srv_duid && srv_duid_len > 0) {
            std::memcpy(dhcp6_server_duid_, srv_duid, srv_duid_len);
            dhcp6_server_duid_len_ = srv_duid_len;
        }
        if (!rx_dns1.is_zero()) {
            wan_ipv6_dns1_ = rx_dns1;
            wan_ipv6_dns2_ = rx_dns2;
        }
        const bool pfx_changed = (rx_pfx != lan_ipv6_prefix_);
        if (pfx_changed) {
            if (!lan_ipv6_prefix_.is_zero()) {
                prev_lan_ipv6_prefix_ = lan_ipv6_prefix_;
                prev_prefix_deprecate_count_ = 3;
            }
            lan_ipv6_prefix_ = rx_pfx;
            char pfx_s[48];
            ipv6::format_ipv6(lan_ipv6_prefix_, pfx_s, sizeof(pfx_s));
            log_event("%%DHCP6-5-PD_BOUND: Lan0 prefix %s/64", pfx_s);
            lan_ra_burst_ = 3;
            send_lan_ra_all(now_us);
            lan_ra_timer_us_ = now_us + 1500000ULL;
        }
        dhcp6_state_ = Dhcp6State::Bound;
        dhcp6_timer_us_ = 0;
        dhcp6_last_reply_us_ = now_us;
        const uint32_t clamped_t1 = std::clamp<uint32_t>(rx_t1 ? rx_t1 : 1800u, 5u, 3600u);
        dhcp6_renew_us_ = now_us + static_cast<uint64_t>(clamped_t1) * 1000000ULL;
    }
}

void CpeNet::handle_ppp_ipv6(const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < ipv6::kIpv6HdrLen || (pkt[0] >> 4) != 6) return;
    const uint16_t plen = read_be16(pkt + 4);
    const size_t tot_len = ipv6::kIpv6HdrLen + plen;
    if (tot_len > len || tot_len > sizeof(tx_ip_buf_)) return;

    ++stats_.ppp_ipv6_rx;

    const uint8_t next_hdr = pkt[6];
    const uint8_t hop_limit = pkt[7];
    ipv6::Ipv6Addr src{}, dst{};
    std::memcpy(src.b, pkt + 8, 16);
    std::memcpy(dst.b, pkt + 24, 16);

    const ipv6::Ipv6Addr our_ppp_ll = ipv6::make_link_local(our_iid_);
    const ipv6::Ipv6Addr my_lan_glob = lan_ipv6_global();

    // 1. ICMPv6 Router Advertisement from Master BRAS (Type 134)
    if (next_hdr == ipv6::kNextHdrIcmp6 && plen >= 16 &&
        pkt[ipv6::kIpv6HdrLen] == ipv6::kIcmp6RouterAdvert) {
        wan_ra_received_ = true;
        wan_rs_timer_us_ = 0;
        // Parse RA options (MTU, RDNSS)
        size_t pos = ipv6::kIpv6HdrLen + 16;
        while (pos + 2 <= tot_len) {
            const uint8_t otype = pkt[pos];
            const uint8_t olen8 = pkt[pos + 1];
            if (olen8 == 0) break;
            const size_t obytes = static_cast<size_t>(olen8) * 8u;
            if (pos + obytes > tot_len) break;
            if (otype == 5 && obytes >= 8) {
                const uint32_t mtu = read_be32(pkt + pos + 4);
                if (mtu >= ipv6::kIpv6MinMtu && mtu <= kDefaultPppMru) {
                    wan_ipv6_mtu_ = static_cast<uint16_t>(mtu);
                }
            } else if (otype == 25 && obytes >= 24) {
                std::memcpy(wan_ipv6_dns1_.b, pkt + pos + 8, 16);
                if (obytes >= 40) std::memcpy(wan_ipv6_dns2_.b, pkt + pos + 24, 16);
                else wan_ipv6_dns2_ = {};
            }
            pos += obytes;
        }
        // Trigger a DHCPv6-PD Renew on unsolicited WAN RA if on temporary ULA fallback,
        // or if >= 5 s have elapsed since last Reply (handles live Master mode/prefix switches).
        if (dhcp6_state_ == Dhcp6State::Bound &&
            (lan_ipv6_prefix_.is_ula() ||
             (now_us >= dhcp6_last_reply_us_ && (now_us - dhcp6_last_reply_us_) >= 5000000ULL))) {
            dhcp6_state_ = Dhcp6State::Renewing;
            send_wan_dhcp6(ipv6::kDhcp6Renew, now_us);
        }
        return;
    }

    // 2. DHCPv6 Reply / Advertise on PPP (UDP dst port 546)
    if (next_hdr == ipv6::kNextHdrUdp && plen >= 12) {
        const uint16_t dport = read_be16(pkt + ipv6::kIpv6HdrLen + 2);
        if (dport == ipv6::kDhcp6ClientPort) {
            handle_wan_dhcp6(pkt, tot_len, now_us);
            return;
        }
    }

    // 3. Local delivery to Slave's PPP link-local or Lan0 global/ULA address
    if (dst == our_ppp_ll || (!my_lan_glob.is_zero() && dst == my_lan_glob)) {
        if (next_hdr == ipv6::kNextHdrIcmp6 && plen >= 8) {
            const uint8_t itype = pkt[ipv6::kIpv6HdrLen];
            if (itype == ipv6::kIcmp6EchoRequest && pkt[ipv6::kIpv6HdrLen + 1] == 0) {
                ++stats_.ipv6_local_icmp;
                std::memcpy(tx_ip_buf_, pkt, tot_len);
                std::memcpy(tx_ip_buf_ + 8, dst.b, 16);
                std::memcpy(tx_ip_buf_ + 24, src.b, 16);
                tx_ip_buf_[7] = 64;
                uint8_t* ricmp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
                ricmp[0] = ipv6::kIcmp6EchoReply;
                write_be16(ricmp + 2, 0);
                write_be16(ricmp + 2, ipv6::ipv6_upper_checksum(tx_ip_buf_ + 8, tx_ip_buf_ + 24,
                                                                ipv6::kNextHdrIcmp6, ricmp, plen));
                send_ipv6_to_pppoe(tx_ip_buf_, tot_len);
                return;
            }
            if (itype == ipv6::kIcmp6EchoReply && icmp6_reply_fn_) {
                const uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
                icmp6_reply_fn_(src, read_be16(icmp + 4), read_be16(icmp + 6), hop_limit, now_us, icmp6_reply_user_);
                return;
            }
        }
        return;
    }

    // 4. Native IPv6 forwarding to LAN host inside delegated /64
    if (!is_lan_ipv6(dst)) {
        ++stats_.ipv6_drops;
        return;
    }
    if (hop_limit <= 1) {
        send_wan_icmp6_error(ipv6::kIcmp6TimeExceeded, 0, 0, pkt, tot_len);
        return;
    }

    std::memcpy(tx_ip_buf_, pkt, tot_len);
    tx_ip_buf_[7] = static_cast<uint8_t>(hop_limit - 1);

    if (next_hdr == ipv6::kNextHdrTcp) {
        const uint16_t eff_mtu = std::min<uint16_t>(std::min<uint16_t>(peer_mru_, wan_ipv6_mtu_), kDefaultPppMru);
        const uint16_t mru_mss = (eff_mtu > 80) ? static_cast<uint16_t>(eff_mtu - 80) : 536;
        const uint16_t max_mss = std::min<uint16_t>(mru_mss, kTcpMssCap);
        if (ipv6::ipv6_clamp_tcp_mss(tx_ip_buf_, tot_len, max_mss)) {
            ++stats_.mss_clamped;
        }
    }

    if (send_lan_ipv6(dst, tx_ip_buf_, tot_len, now_us)) {
        ++stats_.ipv6_fwd_in;
    } else {
        ++stats_.ipv6_drops;
    }
}

bool CpeNet::send_local_icmp6_echo(const ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq, uint64_t now_us) {
    if (!cfg_.ipv6_enabled || dst_ip.is_zero()) return false;

    // 32-byte Echo Request payload
    uint8_t pkt[ipv6::kIpv6HdrLen + 8 + 32];
    std::memset(pkt, 0, sizeof(pkt));
    for (size_t i = 0; i < 32; ++i) pkt[ipv6::kIpv6HdrLen + 8 + i] = static_cast<uint8_t>('a' + (i % 26));

    const ipv6::Ipv6Addr peer_ll = ipv6::make_link_local(peer_iid_);
    const ipv6::Ipv6Addr my_lan_glob = lan_ipv6_global();
    const bool to_lan = (is_lan_ipv6(dst_ip) && dst_ip != my_lan_glob) ||
                        (dst_ip.is_link_local() && dst_ip != peer_ll && ndp_lookup(dst_ip, now_us) != nullptr);

    ipv6::Ipv6Addr src{};
    if (to_lan) {
        src = dst_ip.is_link_local() ? lan_ipv6_ll() : my_lan_glob;
    } else {
        if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) return false;
        if (dst_ip.is_link_local() || my_lan_glob.is_zero()) {
            src = ipv6::make_link_local(our_iid_);
        } else {
            src = my_lan_glob;
        }
    }

    pkt[0] = 0x60;
    write_be16(pkt + 4, 8 + 32);
    pkt[6] = ipv6::kNextHdrIcmp6;
    pkt[7] = 64;
    std::memcpy(pkt + 8, src.b, 16);
    std::memcpy(pkt + 24, dst_ip.b, 16);

    uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6EchoRequest;
    icmp[1] = 0;
    write_be16(icmp + 4, id);
    write_be16(icmp + 6, seq);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, dst_ip.b, ipv6::kNextHdrIcmp6, icmp, 8 + 32));

    if (to_lan) {
        return send_lan_ipv6(dst_ip, pkt, sizeof(pkt), now_us);
    }
    return send_ipv6_to_pppoe(pkt, sizeof(pkt));
}

// -----------------------------------------------------------------------------
// Periodic Timer Tick
// -----------------------------------------------------------------------------

void CpeNet::tick(uint64_t now_us) {
    // Expire old LAN NDP entries & pending packets regardless of DSL state.
    for (size_t i = 0; i < kMaxNdpEntries; ++i) {
        if (ndp_[i].used && now_us > ndp_[i].last_seen_us &&
            (now_us - ndp_[i].last_seen_us) > kNdpTimeoutUs) {
            ndp_[i].used = false;
        }
    }
    for (auto& slot : pending_v6_) {
        if (slot.used && now_us > slot.queued_us && (now_us - slot.queued_us) > 3000000ULL) {
            slot.used = false;
        }
    }

    if (!dsl_showtime_ || !cfg_.enabled) return;

    if (ppp_state_ == PppState::Idle) {
        if (retry_after_us_ == 0 || now_us >= retry_after_us_) {
            retry_after_us_ = 0;
            start_discovery(now_us);
        }
        return;
    }

    if (ppp_state_ == PppState::Discovery) {
        if (now_us >= disc_timer_us_) {
            if (have_pado_) {
                // Retry PADR once, then fall back to fresh PADI
                if (stats_.padr_tx % 3 == 0) {
                    start_discovery(now_us);
                } else {
                    send_padr(now_us);
                }
            } else {
                send_padi(now_us);
            }
        }
    } else if (ppp_state_ == PppState::LcpNegotiating) {
        if (!lcp_our_acked_ && now_us >= lcp_timer_us_) {
            if (++lcp_retries_ > kPppMaxRetries) {
                send_padt();
                start_discovery(now_us);
            } else {
                send_lcp_conf_req(now_us, true);
            }
        }
    } else if (ppp_state_ == PppState::Authenticating) {
        if (now_us >= auth_timer_us_) {
            if (auth_proto_ == AuthProto::Pap) {
                if (++auth_retries_ > 5) {
                    send_padt();
                    start_discovery(now_us);
                } else {
                    send_pap_auth_req(now_us, true);
                }
            } else {
                // Timed out waiting for CHAP challenge
                send_padt();
                start_discovery(now_us);
            }
        }
    } else if (ppp_state_ == PppState::IpcpNegotiating || ppp_state_ == PppState::Up) {
        if (!ipcp_our_acked_ && now_us >= ipcp_timer_us_) {
            if (++ipcp_retries_ > kPppMaxRetries) {
                if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) {
                    send_padt();
                    start_discovery(now_us);
                    return;
                }
            } else {
                send_ipcp_conf_req(now_us, true);
            }
        }
        if (cfg_.ipv6_enabled && !ipv6cp_our_acked_ && !ipv6cp_rejected_ &&
            ipv6cp_timer_us_ != 0 && now_us >= ipv6cp_timer_us_) {
            if (++ipv6cp_retries_ > kPppMaxRetries) {
                ipv6cp_rejected_ = true;
            } else {
                send_ipv6cp_conf_req(now_us, ipv6cp_retries_ > 1);
            }
        }
        if (cfg_.ipv6_enabled && ipv6cp_our_acked_ && ipv6cp_peer_acked_) {
            if (!wan_ra_received_ && wan_rs_timer_us_ != 0 && now_us >= wan_rs_timer_us_) {
                send_wan_rs(now_us);
            }
            if (dhcp6_state_ == Dhcp6State::Soliciting && now_us >= dhcp6_timer_us_) {
                send_wan_dhcp6(ipv6::kDhcp6Solicit, now_us);
            } else if (dhcp6_state_ == Dhcp6State::Requesting && now_us >= dhcp6_timer_us_) {
                send_wan_dhcp6(ipv6::kDhcp6Request, now_us);
            } else if (dhcp6_state_ == Dhcp6State::Renewing && now_us >= dhcp6_timer_us_) {
                send_wan_dhcp6(ipv6::kDhcp6Renew, now_us);
            } else if (dhcp6_state_ == Dhcp6State::Bound && dhcp6_renew_us_ != 0 && now_us >= dhcp6_renew_us_) {
                dhcp6_state_ = Dhcp6State::Renewing;
                send_wan_dhcp6(ipv6::kDhcp6Renew, now_us);
            }
            if (!lan_ipv6_prefix_.is_zero() && lan_ra_timer_us_ != 0 && now_us >= lan_ra_timer_us_) {
                send_lan_ra_all(now_us);
                if (lan_ra_burst_ > 0) {
                    --lan_ra_burst_;
                    lan_ra_timer_us_ = now_us + 1500000ULL;
                } else {
                    lan_ra_timer_us_ = now_us + kLanRaIntervalUs;
                }
            }
        }
        if (ppp_state_ == PppState::Up && now_us >= echo_timer_us_) {
            if (++echo_missed_ > kLcpEchoMaxMissed) {
                log_event("%%PPPOE-5-SESSION_DOWN: LCP keepalive timeout (sid %u)", session_id_);
                send_padt();
                start_discovery(now_us);
                return;
            }
            send_lcp_echo_req(now_us);
        }
    }

    // Age out expired NAPT entries and DHCP leases
    for (size_t i = 0; i < kMaxCpeNaptEntries; ++i) {
        if (napt_[i].used && is_napt_expired(napt_[i], now_us)) {
            napt_[i].used = false;
        }
    }
    for (size_t i = 0; i < kMaxDhcpLeases; ++i) {
        if (leases_[i].used && leases_[i].expires_us <= now_us) {
            leases_[i].used = false;
        }
    }
}

} // namespace spldsl::cpe

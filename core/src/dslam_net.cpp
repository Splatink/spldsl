#include "spldsl/dslam_net.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace spldsl::dslam {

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

inline uint32_t read_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline void write_le32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

// Constant-time byte comparison for credential / digest verification.
bool ct_equal(const uint8_t* a, const uint8_t* b, size_t len) {
    uint8_t diff = 0;
    for (size_t i = 0; i < len; ++i) {
        diff |= static_cast<uint8_t>(a[i] ^ b[i]);
    }
    return diff == 0;
}

// Standard 1's-complement Internet checksum over a buffer (network byte order).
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

// RFC 1624 incremental checksum update for a 16-bit big-endian word change.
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

// RFC 2684 Bridged Ethernet LLC/SNAP prefixes.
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

// IP protocols
constexpr uint8_t kIpProtoIcmp = 1;
constexpr uint8_t kIpProtoTcp  = 6;
constexpr uint8_t kIpProtoUdp  = 17;

// ICMP types
constexpr uint8_t kIcmpEchoReply    = 0;
constexpr uint8_t kIcmpDestUnreach  = 3;
constexpr uint8_t kIcmpEchoRequest  = 8;
constexpr uint8_t kIcmpTimeExceeded = 11;

constexpr uint16_t kNaptPortMin = 49152;
constexpr uint16_t kNaptPortMax = 61439;

bool is_broadcast_mac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0xFF) return false;
    }
    return true;
}

uint32_t md5_rotl(uint32_t x, uint32_t s) {
    return (x << s) | (x >> (32 - s));
}

} // namespace

uint32_t aal5_crc32(const uint8_t* data, size_t len) {
    // ITU-T I.363.5 / IEEE 802.3 big-endian CRC-32 (poly 0x04C11DB7, MSB-first).
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]) << 24;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80000000u) ? ((crc << 1) ^ 0x04C11DB7u) : (crc << 1);
        }
    }
    return ~crc;
}

void md5_digest(const uint8_t* data, size_t len, uint8_t out[16]) {
    static constexpr uint32_t kT[64] = {
        0xd76aa478u, 0xe8c7b756u, 0x242070dbu, 0xc1bdceeeu,
        0xf57c0fafu, 0x4787c62au, 0xa8304613u, 0xfd469501u,
        0x698098d8u, 0x8b44f7afu, 0xffff5bb1u, 0x895cd7beu,
        0x6b901122u, 0xfd987193u, 0xa679438eu, 0x49b40821u,
        0xf61e2562u, 0xc040b340u, 0x265e5a51u, 0xe9b6c7aau,
        0xd62f105du, 0x02441453u, 0xd8a1e681u, 0xe7d3fbc8u,
        0x21e1cde6u, 0xc33707d6u, 0xf4d50d87u, 0x455a14edu,
        0xa9e3e905u, 0xfcefa3f8u, 0x676f02d9u, 0x8d2a4c8au,
        0xfffa3942u, 0x8771f681u, 0x6d9d6122u, 0xfde5380cu,
        0xa4beea44u, 0x4bdecfa9u, 0xf6bb4b60u, 0xbebfbc70u,
        0x289b7ec6u, 0xeaa127fau, 0xd4ef3085u, 0x04881d05u,
        0xd9d4d039u, 0xe6db99e5u, 0x1fa27cf8u, 0xc4ac5665u,
        0xf4292244u, 0x432aff97u, 0xab9423a7u, 0xfc93a039u,
        0x655b59c3u, 0x8f0ccc92u, 0xffeff47du, 0x85845dd1u,
        0x6fa87e4fu, 0xfe2ce6e0u, 0xa3014314u, 0x4e0811a1u,
        0xf7537e82u, 0xbd3af235u, 0x2ad7d2bbu, 0xeb86d391u,
    };
    static constexpr uint8_t kS[64] = {
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
        5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20,
        4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
        6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    };

    uint32_t a0 = 0x67452301u;
    uint32_t b0 = 0xefcdab89u;
    uint32_t c0 = 0x98badcfeu;
    uint32_t d0 = 0x10325476u;

    auto process_block = [&](const uint8_t block[64]) {
        uint32_t M[16];
        for (int i = 0; i < 16; ++i) M[i] = read_le32(block + i * 4);
        uint32_t A = a0, B = b0, C = c0, D = d0;
        for (uint32_t i = 0; i < 64; ++i) {
            uint32_t F = 0, g = 0;
            if (i < 16) {
                F = (B & C) | ((~B) & D);
                g = i;
            } else if (i < 32) {
                F = (D & B) | ((~D) & C);
                g = (5 * i + 1) & 15u;
            } else if (i < 48) {
                F = B ^ C ^ D;
                g = (3 * i + 5) & 15u;
            } else {
                F = C ^ (B | (~D));
                g = (7 * i) & 15u;
            }
            F += A + kT[i] + M[g];
            A = D;
            D = C;
            C = B;
            B += md5_rotl(F, kS[i]);
        }
        a0 += A; b0 += B; c0 += C; d0 += D;
    };

    size_t offset = 0;
    while (offset + 64 <= len) {
        process_block(data + offset);
        offset += 64;
    }

    uint8_t tail[128] = {};
    const size_t rem = len - offset;
    if (rem > 0) std::memcpy(tail, data + offset, rem);
    tail[rem] = 0x80u;
    const size_t padded_len = (rem < 56) ? 64 : 128;
    const uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;
    write_le32(tail + padded_len - 8, static_cast<uint32_t>(bit_len & 0xFFFFFFFFu));
    write_le32(tail + padded_len - 4, static_cast<uint32_t>(bit_len >> 32));

    process_block(tail);
    if (padded_len == 128) process_block(tail + 64);

    write_le32(out + 0, a0);
    write_le32(out + 4, b0);
    write_le32(out + 8, c0);
    write_le32(out + 12, d0);
}

void format_ipv4(uint32_t ip, char* out, size_t out_len) {
    if (!out || out_len == 0) return;
    std::snprintf(out, out_len, "%u.%u.%u.%u",
                  static_cast<unsigned>((ip >> 24) & 0xFFu),
                  static_cast<unsigned>((ip >> 16) & 0xFFu),
                  static_cast<unsigned>((ip >> 8) & 0xFFu),
                  static_cast<unsigned>(ip & 0xFFu));
}

bool parse_ipv4(const char* str, uint32_t& out_ip) {
    if (!str || !*str) return false;
    uint32_t ip = 0;
    const char* p = str;
    for (int oct = 0; oct < 4; ++oct) {
        if (*p < '0' || *p > '9') return false;
        uint32_t val = 0;
        int digits = 0;
        while (*p >= '0' && *p <= '9') {
            if (digits > 0 && val == 0) return false; // reject leading zero like 01
            val = val * 10u + static_cast<uint32_t>(*p - '0');
            if (val > 255u) return false;
            ++p;
            ++digits;
        }
        ip = (ip << 8) | val;
        if (oct < 3) {
            if (*p != '.') return false;
            ++p;
        }
    }
    if (*p != '\0') return false;
    out_ip = ip;
    return true;
}

const char* ppp_state_name(PppState st) {
    switch (st) {
        case PppState::Idle:            return "Idle";
        case PppState::Discovery:       return "Discovery";
        case PppState::LcpNegotiating:  return "LCP";
        case PppState::Authenticating:  return "Auth";
        case PppState::IpcpNegotiating: return "IPCP";
        case PppState::Up:              return "Up";
    }
    return "Unknown";
}

const char* atm_encap_name(AtmEncap enc) {
    switch (enc) {
        case AtmEncap::Auto:    return "auto";
        case AtmEncap::LlcSnap: return "llc-snap";
        case AtmEncap::VcMux:   return "vc-mux";
    }
    return "unknown";
}

void DslamNet::init(const DslamConfig& cfg,
                    AtmTxCellFn atm_tx_fn,
                    WanTxIpv4Fn wan_tx_fn,
                    EventLogFn log_fn,
                    void* user) {
    cfg_ = cfg;
    atm_tx_fn_ = atm_tx_fn;
    wan_tx_fn_ = wan_tx_fn;
    log_fn_ = log_fn;
    user_ = user;

    wan_ = {};
    dsl_showtime_ = false;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;
    stats_ = {};
    active_encap_ = (cfg_.encap == AtmEncap::VcMux) ? AtmEncap::VcMux : AtmEncap::LlcSnap;
    ipv6::make_eui64_iid(cfg_.ac_mac, our_iid_);
    for (auto& e : napt_) e = NaptEntry{};
    for (auto& e : ndp_proxy_) e = NdpProxyEntry{};
    for (auto& e : nat66_) e = Nat66Entry{};
    reset_ppp_session(false);
}

void DslamNet::set_config(const DslamConfig& cfg) {
    const bool pvc_changed = (cfg.vpi != cfg_.vpi || cfg.vci != cfg_.vci ||
                              cfg.enabled != cfg_.enabled ||
                              cfg.local_ip != cfg_.local_ip || cfg.peer_ip != cfg_.peer_ip);
    const bool ipv6_changed = (cfg.ipv6_mode != cfg_.ipv6_mode ||
                               cfg.ipv6_ula_prefix != cfg_.ipv6_ula_prefix);
    cfg_ = cfg;
    ipv6::make_eui64_iid(cfg_.ac_mac, our_iid_);
    if (cfg_.encap != AtmEncap::Auto) {
        active_encap_ = cfg_.encap;
    }
    if (pvc_changed) {
        aal5_rx_len_ = 0;
        aal5_rx_overflow_ = false;
        if (session_id_ != 0) {
            send_padt();
        }
        reset_ppp_session(false);
        for (auto& e : napt_) e = NaptEntry{};
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
    } else if (ipv6_changed) {
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
        if (cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
            if (session_id_ != 0 && (ipv6cp_our_acked_ || ipv6cp_peer_acked_)) {
                uint8_t term[4] = {kPppTermReq, ppp_next_id_++, 0, 4};
                send_ppp_packet(kPppProtoIpv6cp, term, sizeof(term));
            }
            ipv6cp_our_acked_ = false;
            ipv6cp_peer_acked_ = false;
            ipv6cp_rejected_ = false;
            ra_timer_us_ = 0;
        } else if (session_id_ != 0 && ppp_state_ >= PppState::IpcpNegotiating) {
            if (!ipv6cp_our_acked_ && !ipv6cp_peer_acked_) {
                ipv6cp_rejected_ = false;
                ipv6cp_retries_ = 0;
                ipv6cp_timer_us_ = 1; // trigger send on next tick
            } else {
                ra_timer_us_ = 1; // trigger fresh RA on next tick
            }
        }
    }
}

void DslamNet::set_wan_state(const WanState& wan) {
    const bool ip4_changed = (wan.ip != wan_.ip || !wan.up);
    const bool ip6_changed = (wan.ipv6_up != wan_.ipv6_up ||
                              wan.ipv6_addr != wan_.ipv6_addr ||
                              wan.ipv6_prefix != wan_.ipv6_prefix ||
                              wan.ipv6_dns1 != wan_.ipv6_dns1 ||
                              wan.ipv6_dns2 != wan_.ipv6_dns2);
    wan_ = wan;
    if (ip4_changed) {
        // Flush NAPT translations bound to an old WAN IP.
        for (auto& e : napt_) e = NaptEntry{};
    }
    if (ip6_changed) {
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
        if (ipv6cp_our_acked_ && ipv6cp_peer_acked_) {
            ra_timer_us_ = 1; // re-advertise RA with updated DNS/prefix state on next tick
        }
    }
}

void DslamNet::on_dsl_link_state(bool showtime, uint64_t now_us) {
    if (showtime == dsl_showtime_) return;
    dsl_showtime_ = showtime;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;
    if (!showtime) {
        if (ppp_state_ != PppState::Idle) {
            log_event("%%PPPOE-5-SESSION_DOWN: Session %u closed (DSL link down)",
                      static_cast<unsigned>(session_id_));
        }
        reset_ppp_session(false);
        for (auto& e : napt_) e = NaptEntry{};
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
    }
    (void)now_us;
}

void DslamNet::log_event(const char* fmt, ...) {
    if (!log_fn_) return;
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_fn_(buf, user_);
}

void DslamNet::record_seen_pvc(uint8_t vpi, uint16_t vci) {
    for (size_t i = 0; i < kMaxSeenPvcs; ++i) {
        if (stats_.seen_pvcs[i].cells > 0 &&
            stats_.seen_pvcs[i].vpi == vpi &&
            stats_.seen_pvcs[i].vci == vci) {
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

void DslamNet::on_rx_atm_cell(const uint8_t cell[g992::kAtmCellBytes], uint64_t now_us) {
    if (!cfg_.enabled) return;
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
    const bool auu_end = (pti & 0x01u) != 0;

    if (!aal5_rx_overflow_) {
        if (aal5_rx_len_ + g992::kAtmPayloadBytes <= kAal5BufCap) {
            std::memcpy(aal5_rx_buf_ + aal5_rx_len_, cell + g992::kAtmHeaderBytes, g992::kAtmPayloadBytes);
            aal5_rx_len_ += g992::kAtmPayloadBytes;
        } else {
            aal5_rx_overflow_ = true;
            ++stats_.aal5_oversize_drops;
        }
    }

    if (!auu_end) return;

    // End of AAL5 CPCS-PDU (PTI bit 0 = 1).
    const size_t total_len = aal5_rx_len_;
    const bool overflow = aal5_rx_overflow_;
    aal5_rx_len_ = 0;
    aal5_rx_overflow_ = false;

    if (overflow || total_len < g992::kAtmPayloadBytes) return;

    // Trailer is the last 8 bytes: [UU][CPI][Len_hi][Len_lo][CRC32(4)]
    const uint8_t* trailer = aal5_rx_buf_ + total_len - 8;
    const uint16_t sdu_len = read_be16(trailer + 2);
    const uint32_t rx_crc = read_be32(trailer + 4);
    const uint32_t calc_crc = aal5_crc32(aal5_rx_buf_, total_len - 4);
    if (rx_crc != calc_crc) {
        ++stats_.aal5_crc_errors;
        return;
    }
    if (sdu_len == 0 || static_cast<size_t>(sdu_len) + 8 > total_len ||
        (total_len - (static_cast<size_t>(sdu_len) + 8)) >= g992::kAtmPayloadBytes) {
        ++stats_.aal5_len_errors;
        return;
    }

    ++stats_.aal5_rx_frames;
    handle_aal5_frame(aal5_rx_buf_, sdu_len, now_us);
}

bool DslamNet::send_aal5_sdu(const uint8_t* sdu, size_t len, size_t reserve_cells) {
    if (!atm_tx_fn_ || !cfg_.enabled || len == 0 || len > kMaxAal5SduBytes) return false;

    const size_t total_cells = (len + 8 + g992::kAtmPayloadBytes - 1) / g992::kAtmPayloadBytes;
    const size_t total_bytes = total_cells * g992::kAtmPayloadBytes;
    if (total_bytes > kAal5BufCap) return false;

    // Atomic all-or-nothing ring check: never enqueue a partial AAL5 frame, which
    // would leave orphan PTI=0 cells on the wire and corrupt the following frame too.
    if (atm_tx_space_fn_) {
        const size_t free_cells = atm_tx_space_fn_(atm_tx_space_user_);
        if (free_cells < total_cells + reserve_cells) {
            ++stats_.atm_tx_drops;
            return false;
        }
    }

    if (sdu != tx_sdu_buf_) {
        std::memcpy(tx_sdu_buf_, sdu, len);
    }
    const size_t pad_len = total_bytes - len - 8;
    if (pad_len > 0) {
        std::memset(tx_sdu_buf_ + len, 0, pad_len);
    }
    uint8_t* trailer = tx_sdu_buf_ + total_bytes - 8;
    trailer[0] = 0; // UU
    trailer[1] = 0; // CPI
    write_be16(trailer + 2, static_cast<uint16_t>(len));
    const uint32_t crc = aal5_crc32(tx_sdu_buf_, total_bytes - 4);
    write_be32(trailer + 4, crc);

    uint8_t cell[g992::kAtmCellBytes];
    for (size_t c = 0; c < total_cells; ++c) {
        const uint8_t pti = (c + 1 == total_cells) ? 1u : 0u;
        g992::atm_make_cell(cfg_.vpi, cfg_.vci, pti, false,
                            tx_sdu_buf_ + c * g992::kAtmPayloadBytes, cell);
        if (!atm_tx_fn_(cell, user_)) {
            ++stats_.atm_tx_drops;
            return false;
        }
        ++stats_.atm_tx_cells;
    }
    ++stats_.aal5_tx_frames;
    return true;
}

void DslamNet::handle_aal5_frame(const uint8_t* sdu, size_t len, uint64_t now_us) {
    const uint8_t* eth = nullptr;
    size_t eth_len = 0;
    AtmEncap detected = AtmEncap::LlcSnap;

    if (len >= 10 + 14 && std::memcmp(sdu, kRfc2684LlcNoFcs, 10) == 0) {
        if (cfg_.encap == AtmEncap::VcMux) return;
        eth = sdu + 10;
        eth_len = len - 10;
        detected = AtmEncap::LlcSnap;
    } else if (len >= 8 + 14 + 4 && std::memcmp(sdu, kRfc2684LlcWithFcs, 8) == 0) {
        if (cfg_.encap == AtmEncap::VcMux) return;
        eth = sdu + 8;
        eth_len = len - 8 - 4; // strip Ethernet FCS
        detected = AtmEncap::LlcSnap;
    } else if (len >= 2 + 14 && sdu[0] == 0x00 && sdu[1] == 0x00) {
        if (cfg_.encap == AtmEncap::LlcSnap) return;
        const uint16_t et = read_be16(sdu + 2 + 12);
        if (et != kEthTypePppoeDisc && et != kEthTypePppoeSess) return;
        eth = sdu + 2;
        eth_len = len - 2;
        detected = AtmEncap::VcMux;
    } else {
        return;
    }

    if (cfg_.encap == AtmEncap::Auto) {
        active_encap_ = detected;
    }

    const uint8_t* dst_mac = eth;
    const uint8_t* src_mac = eth + 6;
    const uint16_t ethertype = read_be16(eth + 12);
    const uint8_t* payload = eth + 14;
    const size_t payload_len = eth_len - 14;

    if (ethertype == kEthTypePppoeDisc) {
        if (!is_broadcast_mac(dst_mac) && std::memcmp(dst_mac, cfg_.ac_mac, 6) != 0) return;
        handle_pppoe_discovery(src_mac, payload, payload_len, now_us);
    } else if (ethertype == kEthTypePppoeSess) {
        if (std::memcmp(dst_mac, cfg_.ac_mac, 6) != 0) return;
        handle_pppoe_session(src_mac, payload, payload_len, now_us);
    }
}

bool DslamNet::send_eth_frame(const uint8_t dst_mac[6], uint16_t ethertype,
                              const uint8_t* payload, size_t payload_len,
                              size_t reserve_cells) {
    const AtmEncap enc = (cfg_.encap == AtmEncap::Auto) ? active_encap_ : cfg_.encap;
    const size_t hdr_len = (enc == AtmEncap::VcMux) ? 2 : 10;
    const size_t raw_eth_len = 14 + payload_len;
    // IEEE 802.3 / RFC 2684 minimum Ethernet frame size (without FCS) is 60 bytes.
    const size_t eth_len = (raw_eth_len < 60) ? 60 : raw_eth_len;
    const size_t total_len = hdr_len + eth_len;
    if (total_len > kMaxAal5SduBytes) return false;

    if (enc == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, 10);
    }

    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, dst_mac, 6);
    std::memcpy(eth + 6, cfg_.ac_mac, 6);
    write_be16(eth + 12, ethertype);
    if (payload_len > 0) {
        std::memcpy(eth + 14, payload, payload_len);
    }
    if (eth_len > raw_eth_len) {
        std::memset(eth + raw_eth_len, 0, eth_len - raw_eth_len);
    }

    return send_aal5_sdu(tx_sdu_buf_, total_len, reserve_cells);
}

bool DslamNet::send_pppoe_frame(uint16_t ethertype, uint8_t code, uint16_t session_id,
                                const uint8_t* payload, size_t len, size_t reserve_cells) {
    // Write directly into tx_sdu_buf_ (zero large stack buffers — Core 0's RP2350
    // stack in scratch_y is only 4 KiB and is already ~1.2 KiB deep inside CYW43/lwIP).
    const AtmEncap enc = (cfg_.encap == AtmEncap::Auto) ? active_encap_ : cfg_.encap;
    const size_t hdr_len = (enc == AtmEncap::VcMux) ? 2 : 10;
    const size_t raw_eth_len = 14 + 6 + len;
    const size_t eth_len = (raw_eth_len < 60) ? 60 : raw_eth_len;
    const size_t total_len = hdr_len + eth_len;
    if (total_len > kMaxAal5SduBytes) return false;

    if (enc == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, 10);
    }
    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, peer_mac_, 6);
    std::memcpy(eth + 6, cfg_.ac_mac, 6);
    write_be16(eth + 12, ethertype);

    uint8_t* pppoe = eth + 14;
    pppoe[0] = 0x11; // ver=1, type=1
    pppoe[1] = code;
    write_be16(pppoe + 2, session_id);
    write_be16(pppoe + 4, static_cast<uint16_t>(len));
    if (len > 0 && payload) {
        std::memcpy(pppoe + 6, payload, len);
    }
    if (eth_len > raw_eth_len) {
        std::memset(eth + raw_eth_len, 0, eth_len - raw_eth_len);
    }
    return send_aal5_sdu(tx_sdu_buf_, total_len, reserve_cells);
}

bool DslamNet::send_ppp_packet(uint16_t proto, const uint8_t* data, size_t len, size_t reserve_cells) {
    if (session_id_ == 0 || 2 + len > 1502) return false;
    // Assemble RFC 2684 + Ethernet + PPPoE + PPP directly in tx_sdu_buf_ with zero stack copies.
    const AtmEncap enc = (cfg_.encap == AtmEncap::Auto) ? active_encap_ : cfg_.encap;
    const size_t hdr_len = (enc == AtmEncap::VcMux) ? 2 : 10;
    const size_t pppoe_pay_len = 2 + len;
    const size_t raw_eth_len = 14 + 6 + pppoe_pay_len;
    const size_t eth_len = (raw_eth_len < 60) ? 60 : raw_eth_len;
    const size_t total_len = hdr_len + eth_len;
    if (total_len > kMaxAal5SduBytes) return false;

    if (enc == AtmEncap::VcMux) {
        tx_sdu_buf_[0] = 0x00;
        tx_sdu_buf_[1] = 0x00;
    } else {
        std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, 10);
    }
    uint8_t* eth = tx_sdu_buf_ + hdr_len;
    std::memcpy(eth, peer_mac_, 6);
    std::memcpy(eth + 6, cfg_.ac_mac, 6);
    write_be16(eth + 12, kEthTypePppoeSess);

    uint8_t* pppoe = eth + 14;
    pppoe[0] = 0x11;
    pppoe[1] = kPppoeCodeSession;
    write_be16(pppoe + 2, session_id_);
    write_be16(pppoe + 4, static_cast<uint16_t>(pppoe_pay_len));
    write_be16(pppoe + 6, proto);
    if (len > 0 && data) {
        std::memcpy(pppoe + 8, data, len);
    }
    if (eth_len > raw_eth_len) {
        std::memset(eth + raw_eth_len, 0, eth_len - raw_eth_len);
    }
    return send_aal5_sdu(tx_sdu_buf_, total_len, reserve_cells);
}

void DslamNet::reset_ppp_session(bool keep_discovery) {
    session_id_ = 0;
    our_mru_ = kDefaultPppMru;
    peer_mru_ = kDefaultPppMru;
    peer_user_[0] = '\0';
    auth_proto_ = AuthProto::Pap;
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
    ipcp_retries_ = 0;
    ipcp_timer_us_ = 0;
    std::memset(peer_iid_, 0, sizeof(peer_iid_));
    ipv6cp_our_acked_ = false;
    ipv6cp_peer_acked_ = false;
    ipv6cp_rejected_ = false;
    ipv6cp_retries_ = 0;
    ipv6cp_timer_us_ = 0;
    ra_timer_us_ = 0;
    last_delegated_prefix_ = {};
    session_up_us_ = 0;
    if (!keep_discovery) {
        std::memset(peer_mac_, 0, sizeof(peer_mac_));
        ppp_state_ = PppState::Idle;
    } else {
        ppp_state_ = PppState::Discovery;
    }
}

void DslamNet::send_padt() {
    if (session_id_ == 0) return;
    if (send_pppoe_frame(kEthTypePppoeDisc, kPppoeCodePadt, session_id_, nullptr, 0)) {
        ++stats_.padt_tx;
    }
}

void DslamNet::clear_pppoe_session(uint64_t now_us) {
    (void)now_us;
    if (session_id_ != 0) {
        const uint16_t sid = session_id_;
        send_lcp_term_req();
        send_padt();
        log_event("%%PPPOE-5-SESSION_DOWN: Session %u cleared by administrator",
                  static_cast<unsigned>(sid));
    }
    reset_ppp_session(false);
    for (auto& e : napt_) e = NaptEntry{};
    flush_ndp_proxy();
    for (auto& e : nat66_) e = Nat66Entry{};
}

void DslamNet::clear_counters() {
    DslamStats fresh{};
    // Preserve live session metadata and discovered PVCs.
    fresh.ppp_state = ppp_state_;
    fresh.active_encap = active_encap_;
    fresh.auth_proto = auth_proto_;
    fresh.session_id = session_id_;
    fresh.peer_mru = peer_mru_;
    std::memcpy(fresh.peer_mac, peer_mac_, 6);
    std::memcpy(fresh.peer_user, peer_user_, sizeof(fresh.peer_user));
    std::memcpy(fresh.seen_pvcs, stats_.seen_pvcs, sizeof(fresh.seen_pvcs));
    stats_ = fresh;
}

void DslamNet::handle_pppoe_discovery(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 6) return;
    if (pkt[0] != 0x11) return;
    const uint8_t code = pkt[1];
    const uint16_t sid = read_be16(pkt + 2);
    const uint16_t plen = read_be16(pkt + 4);
    if (static_cast<size_t>(plen) + 6 > len) return;

    const uint8_t* tags = pkt + 6;
    const uint8_t* svc_ptr = nullptr;
    uint16_t svc_len = 0;
    bool has_svc = false;
    const uint8_t* hu_ptr = nullptr;
    uint16_t hu_len = 0;
    bool has_hu = false;

    size_t pos = 0;
    while (pos + 4 <= plen) {
        const uint16_t ttype = read_be16(tags + pos);
        const uint16_t tlen = read_be16(tags + pos + 2);
        pos += 4;
        if (ttype == kTagEndOfList) break;
        if (pos + tlen > plen) break;
        if (ttype == kTagServiceName && !has_svc) {
            has_svc = true;
            svc_ptr = tags + pos;
            svc_len = tlen;
        } else if (ttype == kTagHostUniq && !has_hu) {
            has_hu = true;
            hu_ptr = tags + pos;
            hu_len = tlen;
        }
        pos += tlen;
    }

    auto append_tag = [](uint8_t* dst, size_t& off, size_t cap,
                         uint16_t type, const void* val, uint16_t vlen) {
        if (off + 4 + vlen > cap) return;
        write_be16(dst + off, type);
        write_be16(dst + off + 2, vlen);
        if (vlen > 0 && val) std::memcpy(dst + off + 4, val, vlen);
        off += 4 + vlen;
    };

    if (code == kPppoeCodePadi && sid == 0) {
        ++stats_.padi_rx;
        uint8_t reply_tags[256];
        size_t off = 0;
        const size_t ac_len = std::strlen(cfg_.ac_name);
        append_tag(reply_tags, off, sizeof(reply_tags), kTagAcName, cfg_.ac_name, static_cast<uint16_t>(ac_len));
        append_tag(reply_tags, off, sizeof(reply_tags), kTagServiceName, svc_ptr, has_svc ? svc_len : 0);
        if (has_hu) {
            append_tag(reply_tags, off, sizeof(reply_tags), kTagHostUniq, hu_ptr, hu_len);
        }
        uint8_t frame[262];
        frame[0] = 0x11;
        frame[1] = kPppoeCodePado;
        write_be16(frame + 2, 0);
        write_be16(frame + 4, static_cast<uint16_t>(off));
        std::memcpy(frame + 6, reply_tags, off);
        if (send_eth_frame(src_mac, kEthTypePppoeDisc, frame, 6 + off)) {
            ++stats_.pado_tx;
        }
        if (ppp_state_ == PppState::Idle) {
            ppp_state_ = PppState::Discovery;
        }
    } else if (code == kPppoeCodePadr && sid == 0) {
        ++stats_.padr_rx;
        // Tear down any previous session cleanly before allocating a new one.
        if (session_id_ != 0) {
            for (auto& e : napt_) e = NaptEntry{};
            flush_ndp_proxy();
            for (auto& e : nat66_) e = Nat66Entry{};
        }
        reset_ppp_session(true);
        std::memcpy(peer_mac_, src_mac, 6);
        session_id_ = next_session_id_++;
        if (next_session_id_ == 0) next_session_id_ = 1;
        our_magic_ = static_cast<uint32_t>((now_us ^ 0x53504C44u) | 1u);
        if (our_magic_ == 0) our_magic_ = 0x53504C01u;

        uint8_t reply_tags[256];
        size_t off = 0;
        append_tag(reply_tags, off, sizeof(reply_tags), kTagServiceName, svc_ptr, has_svc ? svc_len : 0);
        if (has_hu) {
            append_tag(reply_tags, off, sizeof(reply_tags), kTagHostUniq, hu_ptr, hu_len);
        }
        if (send_pppoe_frame(kEthTypePppoeDisc, kPppoeCodePads, session_id_, reply_tags, off)) {
            ++stats_.pads_tx;
        }
        ppp_state_ = PppState::LcpNegotiating;
        lcp_retries_ = 0;
        send_lcp_conf_req(now_us);
    } else if (code == kPppoeCodePadt) {
        if (session_id_ != 0 && sid == session_id_ && std::memcmp(src_mac, peer_mac_, 6) == 0) {
            ++stats_.padt_rx;
            log_event("%%PPPOE-5-SESSION_DOWN: Session %u terminated by peer (PADT)",
                      static_cast<unsigned>(session_id_));
            reset_ppp_session(false);
            for (auto& e : napt_) e = NaptEntry{};
            flush_ndp_proxy();
            for (auto& e : nat66_) e = Nat66Entry{};
        }
    }
}

void DslamNet::handle_pppoe_session(const uint8_t src_mac[6], const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (session_id_ == 0 || len < 8) return;
    if (std::memcmp(src_mac, peer_mac_, 6) != 0) return;
    if (pkt[0] != 0x11 || pkt[1] != kPppoeCodeSession) return;
    const uint16_t sid = read_be16(pkt + 2);
    const uint16_t plen = read_be16(pkt + 4);
    if (sid != session_id_ || plen < 2 || static_cast<size_t>(plen) + 6 > len) return;

    const uint16_t proto = read_be16(pkt + 6);
    const uint8_t* data = pkt + 8;
    const size_t data_len = static_cast<size_t>(plen) - 2;

    // Adaptive LCP keepalive: any valid PPP session frame from the peer proves the peer
    // is alive, so reset missed-echo count and defer the next idle LCP Echo-Request.
    if (ppp_state_ >= PppState::Authenticating) {
        echo_missed_ = 0;
        echo_timer_us_ = now_us + kLcpEchoIntervalUs;
    }

    if (proto == kPppProtoLcp) {
        handle_lcp(data, data_len, now_us);
    } else if (proto == kPppProtoPap) {
        if ((ppp_state_ == PppState::Authenticating || ppp_state_ == PppState::IpcpNegotiating) &&
            auth_proto_ == AuthProto::Pap) {
            handle_pap(data, data_len, now_us);
        }
    } else if (proto == kPppProtoChap) {
        if ((ppp_state_ == PppState::Authenticating || ppp_state_ == PppState::IpcpNegotiating) &&
            auth_proto_ == AuthProto::ChapMd5) {
            handle_chap(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIpcp) {
        if (ppp_state_ == PppState::IpcpNegotiating || ppp_state_ == PppState::Up) {
            handle_ipcp(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIpv6cp) {
        if (cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
            if (ppp_state_ >= PppState::IpcpNegotiating) {
                send_lcp_proto_reject(proto, data, data_len);
            }
        } else if (ppp_state_ == PppState::IpcpNegotiating || ppp_state_ == PppState::Up) {
            handle_ipv6cp(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIp) {
        if (ipcp_our_acked_ && ipcp_peer_acked_) {
            handle_ppp_ipv4(data, data_len, now_us);
        }
    } else if (proto == kPppProtoIpv6) {
        if (cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
            if (ppp_state_ >= PppState::IpcpNegotiating) {
                send_lcp_proto_reject(proto, data, data_len);
            }
        } else if (ipv6cp_our_acked_ && ipv6cp_peer_acked_) {
            handle_ppp_ipv6(data, data_len, now_us);
        }
    } else if (ppp_state_ >= PppState::IpcpNegotiating) {
        // Politely reject unsupported NCPs (CCP 0x80FD, etc.) so the router does not stall.
        send_lcp_proto_reject(proto, data, data_len);
    }
}

void DslamNet::send_lcp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t pkt[32];
    size_t off = 4;
    // Option 1: MRU (default 1492; adapts if peer NAKs lower)
    pkt[off++] = 1;
    pkt[off++] = 4;
    write_be16(pkt + off, our_mru_);
    off += 2;
    // Option 3: Authentication-Protocol (PAP default; CHAP-MD5 if negotiated)
    if (auth_proto_ == AuthProto::ChapMd5) {
        pkt[off++] = 3;
        pkt[off++] = 5;
        write_be16(pkt + off, kPppProtoChap);
        off += 2;
        pkt[off++] = 5; // MD5
    } else {
        pkt[off++] = 3;
        pkt[off++] = 4;
        write_be16(pkt + off, kPppProtoPap);
        off += 2;
    }
    // Option 5: Magic-Number
    pkt[off++] = 5;
    pkt[off++] = 6;
    write_be32(pkt + off, our_magic_);
    off += 4;

    if (!retransmit) lcp_req_id_ = ppp_next_id_++;
    pkt[0] = kPppConfReq;
    pkt[1] = lcp_req_id_;
    write_be16(pkt + 2, static_cast<uint16_t>(off));
    send_ppp_packet(kPppProtoLcp, pkt, off);
    lcp_timer_us_ = now_us + kPppRetryUs;
}

void DslamNet::send_lcp_proto_reject(uint16_t rejected_proto, const uint8_t* info, size_t info_len) {
    uint8_t pkt[128];
    const size_t copy_len = std::min<size_t>(info_len, sizeof(pkt) - 6);
    pkt[0] = kPppProtoRej;
    pkt[1] = ppp_next_id_++;
    write_be16(pkt + 2, static_cast<uint16_t>(6 + copy_len));
    write_be16(pkt + 4, rejected_proto);
    if (copy_len > 0 && info) {
        std::memcpy(pkt + 6, info, copy_len);
    }
    send_ppp_packet(kPppProtoLcp, pkt, 6 + copy_len);
}

void DslamNet::send_lcp_echo_req(uint64_t now_us) {
    uint8_t pkt[8];
    echo_req_id_ = ppp_next_id_++;
    pkt[0] = kPppEchoReq;
    pkt[1] = echo_req_id_;
    write_be16(pkt + 2, 8);
    write_be32(pkt + 4, our_magic_);
    send_ppp_packet(kPppProtoLcp, pkt, sizeof(pkt));
    echo_timer_us_ = now_us + kLcpEchoIntervalUs;
}

void DslamNet::send_lcp_term_req() {
    uint8_t pkt[4];
    pkt[0] = kPppTermReq;
    pkt[1] = ppp_next_id_++;
    write_be16(pkt + 2, 4);
    send_ppp_packet(kPppProtoLcp, pkt, sizeof(pkt));
}

void DslamNet::enter_auth_phase(uint64_t now_us) {
    ppp_state_ = PppState::Authenticating;
    auth_retries_ = 0;
    echo_timer_us_ = now_us + kLcpEchoIntervalUs;
    echo_missed_ = 0;
    if (auth_proto_ == AuthProto::ChapMd5) {
        // Generate deterministic-yet-varying 16-byte challenge from clock & session state.
        uint32_t s = static_cast<uint32_t>(now_us ^ (now_us >> 32) ^ our_magic_ ^ (session_id_ << 16));
        for (int i = 0; i < 16; ++i) {
            s = s * 1664525u + 1013904223u;
            chap_challenge_[i] = static_cast<uint8_t>((s >> 24) & 0xFFu);
        }
        send_chap_challenge(now_us);
    } else {
        auth_timer_us_ = now_us + kAuthTimeoutUs;
    }
}

void DslamNet::send_chap_challenge(uint64_t now_us) {
    uint8_t pkt[96];
    const size_t name_len = std::strlen(cfg_.ac_name);
    const size_t total = 4 + 1 + 16 + name_len;
    if (total > sizeof(pkt)) return;
    chap_id_ = ppp_next_id_++;
    pkt[0] = kChapChallenge;
    pkt[1] = chap_id_;
    write_be16(pkt + 2, static_cast<uint16_t>(total));
    pkt[4] = 16; // challenge value length
    std::memcpy(pkt + 5, chap_challenge_, 16);
    if (name_len > 0) std::memcpy(pkt + 21, cfg_.ac_name, name_len);
    send_ppp_packet(kPppProtoChap, pkt, total);
    auth_timer_us_ = now_us + kPppRetryUs;
}

void DslamNet::enter_ipcp_phase(uint64_t now_us) {
    ppp_state_ = PppState::IpcpNegotiating;
    ipcp_our_acked_ = false;
    ipcp_peer_acked_ = false;
    ipcp_logged_up_ = false;
    ipcp_retries_ = 0;
    send_ipcp_conf_req(now_us);

    ipv6cp_our_acked_ = false;
    ipv6cp_peer_acked_ = false;
    ipv6cp_rejected_ = false;
    ipv6cp_retries_ = 0;
    if (cfg_.ipv6_mode != ipv6::Ipv6Mode::Disabled) {
        send_ipv6cp_conf_req(now_us);
    }
}

void DslamNet::send_ipv6cp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t pkt[16];
    if (!retransmit) ipv6cp_req_id_ = ppp_next_id_++;
    pkt[0] = kPppConfReq;
    pkt[1] = ipv6cp_req_id_;
    write_be16(pkt + 2, 14);
    pkt[4] = 1;  // Interface-Identifier (RFC 5072)
    pkt[5] = 10; // option length
    std::memcpy(pkt + 6, our_iid_, 8);
    send_ppp_packet(kPppProtoIpv6cp, pkt, 14);
    ipv6cp_timer_us_ = now_us + kPppRetryUs;
}

void DslamNet::send_ipcp_conf_req(uint64_t now_us, bool retransmit) {
    uint8_t pkt[16];
    if (!retransmit) ipcp_req_id_ = ppp_next_id_++;
    pkt[0] = kPppConfReq;
    pkt[1] = ipcp_req_id_;
    write_be16(pkt + 2, 10);
    pkt[4] = 3; // IP-Address
    pkt[5] = 6;
    write_be32(pkt + 6, cfg_.local_ip);
    send_ppp_packet(kPppProtoIpcp, pkt, 10);
    ipcp_timer_us_ = now_us + kPppRetryUs;
}

void DslamNet::handle_lcp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.lcp_rx;

    const uint8_t* opts = data + 4;
    const size_t opts_len = static_cast<size_t>(plen) - 4;

    if (code == kPppConfReq) {
        if (ppp_state_ != PppState::LcpNegotiating) {
            // Peer restarted LCP mid-session.
            ppp_state_ = PppState::LcpNegotiating;
            lcp_our_acked_ = false;
            lcp_peer_acked_ = false;
            ipcp_our_acked_ = false;
            ipcp_peer_acked_ = false;
            ipv6cp_our_acked_ = false;
            ipv6cp_peer_acked_ = false;
            ipv6cp_rejected_ = false;
            lcp_retries_ = 0;
            send_lcp_conf_req(now_us);
        }

        uint8_t rej_buf[128];
        size_t rej_len = 0;
        uint8_t nak_buf[128];
        size_t nak_len = 0;
        uint16_t proposed_mru = kDefaultPppMru;
        uint32_t proposed_magic = peer_magic_;

        size_t pos = 0;
        while (pos + 2 <= opts_len) {
            const uint8_t otype = opts[pos];
            const uint8_t olen = opts[pos + 1];
            if (olen < 2 || pos + olen > opts_len) return;
            if (otype == 1 && olen == 4) {
                const uint16_t mru = read_be16(opts + pos + 2);
                if (mru >= 576 && mru <= kDefaultPppMru) {
                    proposed_mru = mru;
                } else {
                    if (nak_len + 4 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 1;
                        nak_buf[nak_len++] = 4;
                        write_be16(nak_buf + nak_len, kDefaultPppMru);
                        nak_len += 2;
                    }
                }
            } else if (otype == 5 && olen == 6) {
                const uint32_t m = read_be32(opts + pos + 2);
                if (m == our_magic_) {
                    if (nak_len + 6 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 5;
                        nak_buf[nak_len++] = 6;
                        write_be32(nak_buf + nak_len, m ^ 0xA55A1234u);
                        nak_len += 4;
                    }
                } else {
                    proposed_magic = m;
                }
            } else {
                if (rej_len + olen <= sizeof(rej_buf)) {
                    std::memcpy(rej_buf + rej_len, opts + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }

        uint8_t reply[136];
        if (rej_len > 0) {
            reply[0] = kPppConfRej;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + rej_len));
            std::memcpy(reply + 4, rej_buf, rej_len);
            send_ppp_packet(kPppProtoLcp, reply, 4 + rej_len);
        } else if (nak_len > 0) {
            reply[0] = kPppConfNak;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + nak_len));
            std::memcpy(reply + 4, nak_buf, nak_len);
            send_ppp_packet(kPppProtoLcp, reply, 4 + nak_len);
        } else {
            peer_mru_ = proposed_mru;
            peer_magic_ = proposed_magic;
            reply[0] = kPppConfAck;
            reply[1] = id;
            write_be16(reply + 2, plen);
            if (opts_len > 0 && 4 + opts_len <= sizeof(reply)) {
                std::memcpy(reply + 4, opts, opts_len);
                send_ppp_packet(kPppProtoLcp, reply, plen);
            } else if (opts_len == 0) {
                send_ppp_packet(kPppProtoLcp, reply, 4);
            }
            lcp_peer_acked_ = true;
            if (lcp_our_acked_ && ppp_state_ == PppState::LcpNegotiating) {
                enter_auth_phase(now_us);
            }
        }
    } else if (code == kPppConfAck) {
        if (ppp_state_ == PppState::LcpNegotiating && id == lcp_req_id_) {
            lcp_our_acked_ = true;
            if (lcp_peer_acked_) {
                enter_auth_phase(now_us);
            }
        }
    } else if (code == kPppConfNak) {
        if (ppp_state_ == PppState::LcpNegotiating && id == lcp_req_id_) {
            // Check if peer prefers CHAP-MD5 over PAP.
            size_t pos = 0;
            while (pos + 2 <= opts_len) {
                const uint8_t otype = opts[pos];
                const uint8_t olen = opts[pos + 1];
                if (olen < 2 || pos + olen > opts_len) break;
                if (otype == 1 && olen == 4) {
                    const uint16_t mru = read_be16(opts + pos + 2);
                    if (mru >= 576 && mru <= kDefaultPppMru) our_mru_ = mru;
                } else if (otype == 3 && olen >= 5 && read_be16(opts + pos + 2) == kPppProtoChap && opts[pos + 4] == 5) {
                    auth_proto_ = AuthProto::ChapMd5;
                } else if (otype == 3 && olen == 4 && read_be16(opts + pos + 2) == kPppProtoPap) {
                    auth_proto_ = AuthProto::Pap;
                } else if (otype == 5 && olen == 6) {
                    our_magic_ ^= 0x13579BDFu;
                    if (our_magic_ == 0) our_magic_ = 1;
                }
                pos += olen;
            }
            send_lcp_conf_req(now_us);
        }
    } else if (code == kPppConfRej) {
        // Mandatory auth cannot be rejected; if peer rejects Auth-Proto, terminate cleanly.
        if (ppp_state_ == PppState::LcpNegotiating && id == lcp_req_id_) {
            size_t pos = 0;
            bool rejected_auth = false;
            while (pos + 2 <= opts_len) {
                const uint8_t otype = opts[pos];
                const uint8_t olen = opts[pos + 1];
                if (olen < 2 || pos + olen > opts_len) break;
                if (otype == 3) rejected_auth = true;
                pos += olen;
            }
            if (rejected_auth) {
                ++stats_.auth_fail;
                log_event("%%PPPOE-4-AUTHFAIL: Peer rejected authentication");
                send_lcp_term_req();
                send_padt();
                reset_ppp_session(false);
            }
        }
    } else if (code == kPppProtoRej) {
        if (plen >= 6) {
            const uint16_t rej_proto = read_be16(data + 4);
            if (rej_proto == kPppProtoIpv6cp || rej_proto == kPppProtoIpv6) {
                // IPv4-only peer politely rejected IPv6CP; stop retrying without harming IPv4.
                ipv6cp_rejected_ = true;
                ipv6cp_our_acked_ = false;
                ipv6cp_peer_acked_ = false;
            }
        }
    } else if (code == kPppTermReq) {
        uint8_t ack[4] = {kPppTermAck, id, 0, 4};
        send_ppp_packet(kPppProtoLcp, ack, sizeof(ack));
        log_event("%%PPPOE-5-SESSION_DOWN: Session %u closed by peer (LCP Term-Req)",
                  static_cast<unsigned>(session_id_));
        send_padt();
        reset_ppp_session(false);
        for (auto& e : napt_) e = NaptEntry{};
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
    } else if (code == kPppEchoReq) {
        if (plen >= 8) {
            uint8_t reply[64];
            const size_t rlen = std::min<size_t>(plen, sizeof(reply));
            reply[0] = kPppEchoReply;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(rlen));
            write_be32(reply + 4, our_magic_);
            if (rlen > 8) std::memcpy(reply + 8, data + 8, rlen - 8);
            send_ppp_packet(kPppProtoLcp, reply, rlen);
        }
    } else if (code == kPppEchoReply) {
        // Any valid Echo-Reply for the active session proves liveness (even if delayed).
        echo_missed_ = 0;
        echo_timer_us_ = now_us + kLcpEchoIntervalUs;
    }
}

bool DslamNet::has_any_account() const {
    for (size_t i = 0; i < kMaxPppAccounts; ++i) {
        if (cfg_.accounts[i].active()) return true;
    }
    return false;
}

bool DslamNet::verify_pap_credentials(const char* user, size_t user_len,
                                      const char* pass, size_t pass_len) const {
    for (size_t i = 0; i < kMaxPppAccounts; ++i) {
        if (!cfg_.accounts[i].active()) continue;
        const size_t ulen = std::strlen(cfg_.accounts[i].username);
        const size_t plen = std::strlen(cfg_.accounts[i].password);
        if (ulen == user_len && plen == pass_len &&
            ct_equal(reinterpret_cast<const uint8_t*>(cfg_.accounts[i].username),
                     reinterpret_cast<const uint8_t*>(user), ulen) &&
            ct_equal(reinterpret_cast<const uint8_t*>(cfg_.accounts[i].password),
                     reinterpret_cast<const uint8_t*>(pass), plen)) {
            return true;
        }
    }
    return false;
}

bool DslamNet::verify_chap_response(uint8_t id, const char* name, size_t name_len,
                                    const uint8_t resp[16]) const {
    for (size_t i = 0; i < kMaxPppAccounts; ++i) {
        if (!cfg_.accounts[i].active()) continue;
        const size_t ulen = std::strlen(cfg_.accounts[i].username);
        if (ulen != name_len) continue;
        if (!ct_equal(reinterpret_cast<const uint8_t*>(cfg_.accounts[i].username),
                      reinterpret_cast<const uint8_t*>(name), ulen)) {
            continue;
        }
        const size_t plen = std::strlen(cfg_.accounts[i].password);
        uint8_t md_in[1 + kMaxPppPassLen + 16];
        md_in[0] = id;
        std::memcpy(md_in + 1, cfg_.accounts[i].password, plen);
        std::memcpy(md_in + 1 + plen, chap_challenge_, 16);
        uint8_t expected[16];
        md5_digest(md_in, 1 + plen + 16, expected);
        if (ct_equal(expected, resp, 16)) return true;
    }
    return false;
}

void DslamNet::handle_pap(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 6) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (code != kPapAuthReq || plen < 6 || plen > len) return;

    const uint8_t ulen = data[4];
    if (static_cast<size_t>(5) + ulen + 1 > plen) return;
    const char* user = reinterpret_cast<const char*>(data + 5);
    const uint8_t pass_len = data[5 + ulen];
    if (static_cast<size_t>(6) + ulen + pass_len > plen) return;
    const char* pass = reinterpret_cast<const char*>(data + 6 + ulen);

    char user_copy[kMaxPppUserLen + 1] = {};
    const size_t clen = std::min<size_t>(ulen, kMaxPppUserLen);
    std::memcpy(user_copy, user, clen);
    user_copy[clen] = '\0';

    if (verify_pap_credentials(user, ulen, pass, pass_len)) {
        const bool first_auth = (ppp_state_ == PppState::Authenticating);
        if (first_auth) ++stats_.auth_ok;
        std::memcpy(peer_user_, user_copy, sizeof(peer_user_));
        static constexpr char kMsg[] = "Login OK";
        const size_t mlen = sizeof(kMsg) - 1;
        uint8_t reply[32];
        reply[0] = kPapAuthAck;
        reply[1] = id;
        write_be16(reply + 2, static_cast<uint16_t>(5 + mlen));
        reply[4] = static_cast<uint8_t>(mlen);
        std::memcpy(reply + 5, kMsg, mlen);
        send_ppp_packet(kPppProtoPap, reply, 5 + mlen);
        if (first_auth) {
            enter_ipcp_phase(now_us);
        } else if (!ipcp_our_acked_) {
            send_ipcp_conf_req(now_us);
        }
    } else {
        ++stats_.auth_fail;
        static constexpr char kMsg[] = "Authentication failed";
        const size_t mlen = sizeof(kMsg) - 1;
        uint8_t reply[48];
        reply[0] = kPapAuthNak;
        reply[1] = id;
        write_be16(reply + 2, static_cast<uint16_t>(5 + mlen));
        reply[4] = static_cast<uint8_t>(mlen);
        std::memcpy(reply + 5, kMsg, mlen);
        send_ppp_packet(kPppProtoPap, reply, 5 + mlen);
        log_event("%%PPPOE-4-AUTHFAIL: PAP rejected user '%s' (%s)",
                  user_copy[0] ? user_copy : "<empty>",
                  has_any_account() ? "invalid credentials" : "no accounts configured");
        send_lcp_term_req();
        send_padt();
        reset_ppp_session(false);
    }
}

void DslamNet::handle_chap(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 6) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (code != kChapResponse || id != chap_id_ || plen < 21 || plen > len) return;

    const uint8_t val_size = data[4];
    if (val_size != 16 || static_cast<size_t>(5) + val_size > plen) return;
    const uint8_t* resp = data + 5;
    const char* name = reinterpret_cast<const char*>(data + 5 + val_size);
    const size_t name_len = static_cast<size_t>(plen) - 5 - val_size;

    char user_copy[kMaxPppUserLen + 1] = {};
    const size_t clen = std::min<size_t>(name_len, kMaxPppUserLen);
    std::memcpy(user_copy, name, clen);
    user_copy[clen] = '\0';

    if (verify_chap_response(id, name, name_len, resp)) {
        const bool first_auth = (ppp_state_ == PppState::Authenticating);
        if (first_auth) ++stats_.auth_ok;
        std::memcpy(peer_user_, user_copy, sizeof(peer_user_));
        static constexpr char kMsg[] = "CHAP OK";
        const size_t mlen = sizeof(kMsg) - 1;
        uint8_t reply[32];
        reply[0] = kChapSuccess;
        reply[1] = id;
        write_be16(reply + 2, static_cast<uint16_t>(4 + mlen));
        std::memcpy(reply + 4, kMsg, mlen);
        send_ppp_packet(kPppProtoChap, reply, 4 + mlen);
        if (first_auth) {
            enter_ipcp_phase(now_us);
        } else if (!ipcp_our_acked_) {
            send_ipcp_conf_req(now_us);
        }
    } else {
        ++stats_.auth_fail;
        static constexpr char kMsg[] = "CHAP failed";
        const size_t mlen = sizeof(kMsg) - 1;
        uint8_t reply[32];
        reply[0] = kChapFailure;
        reply[1] = id;
        write_be16(reply + 2, static_cast<uint16_t>(4 + mlen));
        std::memcpy(reply + 4, kMsg, mlen);
        send_ppp_packet(kPppProtoChap, reply, 4 + mlen);
        log_event("%%PPPOE-4-AUTHFAIL: CHAP rejected user '%s'",
                  user_copy[0] ? user_copy : "<empty>");
        send_lcp_term_req();
        send_padt();
        reset_ppp_session(false);
    }
}

void DslamNet::check_ipcp_open(uint64_t now_us) {
    if (!ipcp_our_acked_ || !ipcp_peer_acked_) return;
    if (ppp_state_ != PppState::Up) {
        ppp_state_ = PppState::Up;
        session_up_us_ = now_us;
    }
    if (!ipcp_logged_up_) {
        ipcp_logged_up_ = true;
        char peer_str[16];
        format_ipv4(cfg_.peer_ip, peer_str, sizeof(peer_str));
        log_event("%%PPPOE-5-SESSION_UP: Session %u user '%s' IP %s",
                  static_cast<unsigned>(session_id_), peer_user_, peer_str);
    }
}

void DslamNet::handle_ipcp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.ipcp_rx;

    const uint8_t* opts = data + 4;
    const size_t opts_len = static_cast<size_t>(plen) - 4;

    if (code == kPppConfReq) {
        uint8_t rej_buf[128];
        size_t rej_len = 0;
        uint8_t nak_buf[128];
        size_t nak_len = 0;

        const uint32_t eff_dns1 = wan_.dns1 ? wan_.dns1 : wan_.gateway;
        const uint32_t eff_dns2 = wan_.dns2;

        size_t pos = 0;
        while (pos + 2 <= opts_len) {
            const uint8_t otype = opts[pos];
            const uint8_t olen = opts[pos + 1];
            if (olen < 2 || pos + olen > opts_len) return;

            if (otype == 3 && olen == 6) {
                const uint32_t req_ip = read_be32(opts + pos + 2);
                if (req_ip != cfg_.peer_ip) {
                    if (nak_len + 6 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 3;
                        nak_buf[nak_len++] = 6;
                        write_be32(nak_buf + nak_len, cfg_.peer_ip);
                        nak_len += 4;
                    }
                }
            } else if (otype == 129 && olen == 6) {
                if (eff_dns1 == 0) {
                    if (rej_len + olen <= sizeof(rej_buf)) {
                        std::memcpy(rej_buf + rej_len, opts + pos, olen);
                        rej_len += olen;
                    }
                } else if (read_be32(opts + pos + 2) != eff_dns1) {
                    if (nak_len + 6 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 129;
                        nak_buf[nak_len++] = 6;
                        write_be32(nak_buf + nak_len, eff_dns1);
                        nak_len += 4;
                    }
                }
            } else if (otype == 131 && olen == 6) {
                if (eff_dns2 == 0) {
                    if (rej_len + olen <= sizeof(rej_buf)) {
                        std::memcpy(rej_buf + rej_len, opts + pos, olen);
                        rej_len += olen;
                    }
                } else if (read_be32(opts + pos + 2) != eff_dns2) {
                    if (nak_len + 6 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 131;
                        nak_buf[nak_len++] = 6;
                        write_be32(nak_buf + nak_len, eff_dns2);
                        nak_len += 4;
                    }
                }
            } else {
                if (rej_len + olen <= sizeof(rej_buf)) {
                    std::memcpy(rej_buf + rej_len, opts + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }

        uint8_t reply[136];
        if (rej_len > 0) {
            reply[0] = kPppConfRej;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + rej_len));
            std::memcpy(reply + 4, rej_buf, rej_len);
            send_ppp_packet(kPppProtoIpcp, reply, 4 + rej_len);
        } else if (nak_len > 0) {
            reply[0] = kPppConfNak;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + nak_len));
            std::memcpy(reply + 4, nak_buf, nak_len);
            send_ppp_packet(kPppProtoIpcp, reply, 4 + nak_len);
        } else {
            reply[0] = kPppConfAck;
            reply[1] = id;
            write_be16(reply + 2, plen);
            if (opts_len > 0 && 4 + opts_len <= sizeof(reply)) {
                std::memcpy(reply + 4, opts, opts_len);
                send_ppp_packet(kPppProtoIpcp, reply, plen);
            } else if (opts_len == 0) {
                send_ppp_packet(kPppProtoIpcp, reply, 4);
            }
            ipcp_peer_acked_ = true;
            check_ipcp_open(now_us);
        }
    } else if (code == kPppConfAck) {
        if (id == ipcp_req_id_) {
            ipcp_our_acked_ = true;
            check_ipcp_open(now_us);
        }
    } else if (code == kPppTermReq) {
        uint8_t ack[4] = {kPppTermAck, id, 0, 4};
        send_ppp_packet(kPppProtoIpcp, ack, sizeof(ack));
        ipcp_our_acked_ = false;
        ipcp_peer_acked_ = false;
        if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) {
            ppp_state_ = PppState::IpcpNegotiating;
        }
    }
}

void DslamNet::check_ipv6cp_open(uint64_t now_us) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) return;
    if (ppp_state_ != PppState::Up) {
        ppp_state_ = PppState::Up;
        session_up_us_ = now_us;
    }
    if (ra_timer_us_ == 0) {
        bool is_glob = false;
        const ipv6::Ipv6Addr pfx = active_delegated_prefix(&is_glob);
        char pfx_s[48];
        ipv6::format_ipv6(pfx, pfx_s, sizeof(pfx_s));
        log_event("%%PPPOE-5-IPV6CP_UP: Session %u IPv6CP up (prefix %s/64 %s)",
                  static_cast<unsigned>(session_id_), pfx_s,
                  ipv6::ipv6_mode_name(cfg_.ipv6_mode));
        send_ppp_ra(ipv6::kAllNodesLinkLocal, now_us);
    }
}

void DslamNet::handle_ipv6cp(const uint8_t* data, size_t len, uint64_t now_us) {
    if (len < 4) return;
    const uint8_t code = data[0];
    const uint8_t id = data[1];
    const uint16_t plen = read_be16(data + 2);
    if (plen < 4 || plen > len) return;
    ++stats_.ipv6cp_rx;

    const uint8_t* opts = data + 4;
    const size_t opts_len = static_cast<size_t>(plen) - 4;

    if (code == kPppConfReq) {
        uint8_t rej_buf[64];
        size_t rej_len = 0;
        uint8_t nak_buf[32];
        size_t nak_len = 0;
        uint8_t proposed_iid[8] = {};
        bool saw_iid = false;

        size_t pos = 0;
        while (pos + 2 <= opts_len) {
            const uint8_t otype = opts[pos];
            const uint8_t olen = opts[pos + 1];
            if (olen < 2 || pos + olen > opts_len) return;
            if (otype == 1 && olen == 10) {
                saw_iid = true;
                std::memcpy(proposed_iid, opts + pos + 2, 8);
                bool all_zero = true;
                for (int i = 0; i < 8; ++i) {
                    if (proposed_iid[i] != 0) all_zero = false;
                }
                if (all_zero || std::memcmp(proposed_iid, our_iid_, 8) == 0) {
                    uint8_t sug[8];
                    std::memcpy(sug, our_iid_, 8);
                    sug[7] ^= 0x01u;
                    if (sug[7] == 0 && sug[6] == 0) sug[7] = 2;
                    if (nak_len + 10 <= sizeof(nak_buf)) {
                        nak_buf[nak_len++] = 1;
                        nak_buf[nak_len++] = 10;
                        std::memcpy(nak_buf + nak_len, sug, 8);
                        nak_len += 8;
                    }
                }
            } else {
                if (rej_len + olen <= sizeof(rej_buf)) {
                    std::memcpy(rej_buf + rej_len, opts + pos, olen);
                    rej_len += olen;
                }
            }
            pos += olen;
        }

        uint8_t reply[96];
        if (rej_len > 0) {
            reply[0] = kPppConfRej;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + rej_len));
            std::memcpy(reply + 4, rej_buf, rej_len);
            send_ppp_packet(kPppProtoIpv6cp, reply, 4 + rej_len);
        } else if (nak_len > 0) {
            reply[0] = kPppConfNak;
            reply[1] = id;
            write_be16(reply + 2, static_cast<uint16_t>(4 + nak_len));
            std::memcpy(reply + 4, nak_buf, nak_len);
            send_ppp_packet(kPppProtoIpv6cp, reply, 4 + nak_len);
        } else {
            if (saw_iid) {
                std::memcpy(peer_iid_, proposed_iid, 8);
            } else {
                std::memcpy(peer_iid_, our_iid_, 8);
                peer_iid_[7] ^= 0x01u;
            }
            reply[0] = kPppConfAck;
            reply[1] = id;
            write_be16(reply + 2, plen);
            if (opts_len > 0 && 4 + opts_len <= sizeof(reply)) {
                std::memcpy(reply + 4, opts, opts_len);
                send_ppp_packet(kPppProtoIpv6cp, reply, plen);
            } else if (opts_len == 0) {
                send_ppp_packet(kPppProtoIpv6cp, reply, 4);
            }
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
            size_t pos = 0;
            while (pos + 2 <= opts_len) {
                const uint8_t otype = opts[pos];
                const uint8_t olen = opts[pos + 1];
                if (olen < 2 || pos + olen > opts_len) break;
                if (otype == 1 && olen == 10) {
                    bool all_zero = true;
                    for (int i = 0; i < 8; ++i) {
                        if (opts[pos + 2 + i] != 0) all_zero = false;
                    }
                    if (!all_zero) {
                        std::memcpy(our_iid_, opts + pos + 2, 8);
                    }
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
        uint8_t ack[4] = {kPppTermAck, id, 0, 4};
        send_ppp_packet(kPppProtoIpv6cp, ack, sizeof(ack));
        ipv6cp_our_acked_ = false;
        ipv6cp_peer_acked_ = false;
        ra_timer_us_ = 0;
        flush_ndp_proxy();
        for (auto& e : nat66_) e = Nat66Entry{};
        if (!ipcp_our_acked_ || !ipcp_peer_acked_) {
            ppp_state_ = PppState::IpcpNegotiating;
        }
    }
}

void DslamNet::tick(uint64_t now_us) {
    // Expire idle NAPT entries.
    for (size_t i = 0; i < kMaxNaptEntries; ++i) {
        if (napt_[i].used && is_napt_expired(napt_[i], now_us)) {
            napt_[i].used = false;
        }
    }
    // Expire idle NAT66 entries.
    for (size_t i = 0; i < kMaxNat66Entries; ++i) {
        if (nat66_[i].used && is_nat66_expired(nat66_[i], now_us)) {
            nat66_[i].used = false;
        }
    }
    // Expire idle NDP Proxy entries (and remove CYW43 hardware multicast filters).
    for (size_t i = 0; i < kMaxNdpProxyEntries; ++i) {
        if (ndp_proxy_[i].used && now_us >= ndp_proxy_[i].last_seen_us &&
            (now_us - ndp_proxy_[i].last_seen_us) > kNdpProxyTimeoutUs) {
            const ipv6::Ipv6Addr old_addr = ndp_proxy_[i].addr;
            ndp_proxy_[i].used = false;
            update_ndp_mcast_filter(old_addr, false);
        }
    }

    if (session_id_ == 0) return;

    if (ppp_state_ == PppState::LcpNegotiating) {
        if (!lcp_our_acked_ && now_us >= lcp_timer_us_) {
            if (++lcp_retries_ > kPppMaxRetries) {
                send_padt();
                reset_ppp_session(false);
            } else {
                send_lcp_conf_req(now_us, true);
            }
        }
    } else if (ppp_state_ == PppState::Authenticating) {
        if (now_us >= auth_timer_us_) {
            if (auth_proto_ == AuthProto::ChapMd5 && ++auth_retries_ <= kPppMaxRetries) {
                send_chap_challenge(now_us);
            } else {
                ++stats_.auth_fail;
                log_event("%%PPPOE-4-AUTHFAIL: Authentication timed out");
                send_lcp_term_req();
                send_padt();
                reset_ppp_session(false);
            }
        }
    } else if (ppp_state_ == PppState::IpcpNegotiating || ppp_state_ == PppState::Up) {
        if (!ipcp_our_acked_ && now_us >= ipcp_timer_us_) {
            if (++ipcp_retries_ > kPppMaxRetries) {
                if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_) {
                    send_lcp_term_req();
                    send_padt();
                    reset_ppp_session(false);
                    return;
                }
            } else {
                send_ipcp_conf_req(now_us, true);
            }
        }
        if (cfg_.ipv6_mode != ipv6::Ipv6Mode::Disabled &&
            !ipv6cp_our_acked_ && !ipv6cp_rejected_ &&
            ipv6cp_timer_us_ != 0 && now_us >= ipv6cp_timer_us_) {
            if (++ipv6cp_retries_ > kPppMaxRetries) {
                // Peer didn't answer IPv6CP; leave IPv4 running cleanly.
                ipv6cp_rejected_ = true;
            } else {
                send_ipv6cp_conf_req(now_us, ipv6cp_retries_ > 1);
            }
        }
        if (cfg_.ipv6_mode != ipv6::Ipv6Mode::Disabled &&
            ipv6cp_our_acked_ && ipv6cp_peer_acked_ &&
            ra_timer_us_ != 0 && now_us >= ra_timer_us_) {
            send_ppp_ra(ipv6::kAllNodesLinkLocal, now_us);
        }
    }

    // Periodic LCP Echo keepalive once LCP is open.
    if (ppp_state_ >= PppState::Authenticating && echo_timer_us_ != 0 && now_us >= echo_timer_us_) {
        if (echo_missed_ >= kLcpEchoMaxMissed) {
            log_event("%%PPPOE-5-SESSION_DOWN: Session %u closed (LCP echo timeout)",
                      static_cast<unsigned>(session_id_));
            send_padt();
            reset_ppp_session(false);
            for (auto& e : napt_) e = NaptEntry{};
            flush_ndp_proxy();
            for (auto& e : nat66_) e = Nat66Entry{};
            return;
        }
        ++echo_missed_;
        send_lcp_echo_req(now_us);
    }
}

bool DslamNet::is_napt_expired(const NaptEntry& e, uint64_t now_us) const {
    if (!e.used) return true;
    uint64_t timeout = kNaptUdpTimeoutUs;
    if (e.proto == kIpProtoTcp) {
        timeout = (e.tcp_state == 1) ? kNaptTcpEstTimeoutUs : kNaptTcpInitTimeoutUs;
    } else if (e.proto == kIpProtoIcmp) {
        timeout = kNaptIcmpTimeoutUs;
    }
    return (now_us >= e.last_used_us) && ((now_us - e.last_used_us) > timeout);
}

uint16_t DslamNet::alloc_mapped_port(uint8_t proto) {
    const uint16_t span = static_cast<uint16_t>(kNaptPortMax - kNaptPortMin + 1);
    for (uint16_t attempt = 0; attempt < span; ++attempt) {
        const uint16_t cand = next_napt_port_++;
        if (next_napt_port_ > kNaptPortMax || next_napt_port_ < kNaptPortMin) {
            next_napt_port_ = kNaptPortMin;
        }
        bool clash = false;
        for (size_t i = 0; i < kMaxNaptEntries; ++i) {
            if (napt_[i].used && napt_[i].proto == proto && napt_[i].mapped_port == cand) {
                clash = true;
                break;
            }
        }
        if (!clash) return cand;
    }
    return 0;
}

NaptEntry* DslamNet::find_or_alloc_napt_out(uint8_t proto, uint32_t inner_ip, uint16_t inner_port,
                                            uint32_t remote_ip, uint16_t remote_port, uint64_t now_us) {
    NaptEntry* free_slot = nullptr;
    NaptEntry* oldest = &napt_[0];

    for (size_t i = 0; i < kMaxNaptEntries; ++i) {
        NaptEntry& e = napt_[i];
        if (e.used && is_napt_expired(e, now_us)) {
            e.used = false;
        }
        if (e.used) {
            if (e.proto == proto && e.inner_ip == inner_ip && e.inner_port == inner_port &&
                (proto == kIpProtoUdp || (e.remote_ip == remote_ip && e.remote_port == remote_port))) {
                e.last_used_us = now_us;
                return &e;
            }
            if (e.last_used_us < oldest->last_used_us) {
                oldest = &e;
            }
        } else if (!free_slot) {
            free_slot = &e;
        }
    }

    NaptEntry* slot = free_slot ? free_slot : oldest;
    const uint16_t mport = alloc_mapped_port(proto);
    if (mport == 0) return nullptr;

    *slot = NaptEntry{};
    slot->used = true;
    slot->proto = proto;
    slot->tcp_state = 0;
    slot->inner_ip = inner_ip;
    slot->inner_port = inner_port;
    slot->remote_ip = remote_ip;
    slot->remote_port = remote_port;
    slot->mapped_port = mport;
    slot->last_used_us = now_us;
    return slot;
}

NaptEntry* DslamNet::find_napt_in(uint8_t proto, uint16_t mapped_port, uint32_t remote_ip,
                                  uint16_t remote_port, uint64_t now_us) {
    for (size_t i = 0; i < kMaxNaptEntries; ++i) {
        NaptEntry& e = napt_[i];
        if (!e.used) continue;
        if (is_napt_expired(e, now_us)) {
            e.used = false;
            continue;
        }
        if (e.proto != proto || e.mapped_port != mapped_port) continue;
        if (proto == kIpProtoTcp) {
            if (e.remote_ip != remote_ip || e.remote_port != remote_port) continue;
        } else if (proto == kIpProtoIcmp) {
            if (e.remote_ip != remote_ip) continue;
        }
        e.last_used_us = now_us;
        return &e;
    }
    return nullptr;
}

bool DslamNet::clamp_tcp_mss(uint8_t* ip_pkt, size_t len, uint8_t ihl, uint16_t max_mss) {
    if (len < static_cast<size_t>(ihl) + 20) return false;
    uint8_t* tcp = ip_pkt + ihl;
    const uint8_t flags = tcp[13];
    if ((flags & 0x02u) == 0) return false; // only SYN / SYN-ACK carry MSS
    const size_t data_off = static_cast<size_t>(tcp[12] >> 4) * 4;
    if (data_off <= 20 || static_cast<size_t>(ihl) + data_off > len) return false;

    size_t pos = 20;
    while (pos < data_off) {
        const uint8_t kind = tcp[pos];
        if (kind == 0) break; // EOL
        if (kind == 1) { ++pos; continue; } // NOP
        if (pos + 1 >= data_off) break;
        const uint8_t opt_len = tcp[pos + 1];
        if (opt_len < 2 || pos + opt_len > data_off) break;
        if (kind == 2 && opt_len == 4) {
            const size_t off = pos + 2;
            const uint16_t old_mss = read_be16(tcp + off);
            if (old_mss > max_mss) {
                uint16_t csum = read_be16(tcp + 16);
                if ((off & 1u) == 0) {
                    write_be16(tcp + off, max_mss);
                    csum = csum_update_u16(csum, old_mss, max_mss);
                } else {
                    // Option value spans two 16-bit aligned words (e.g. preceded by NOP).
                    const uint16_t old_w0 = read_be16(tcp + off - 1);
                    const uint16_t old_w1 = read_be16(tcp + off + 1);
                    write_be16(tcp + off, max_mss);
                    const uint16_t new_w0 = read_be16(tcp + off - 1);
                    const uint16_t new_w1 = read_be16(tcp + off + 1);
                    csum = csum_update_u16(csum, old_w0, new_w0);
                    csum = csum_update_u16(csum, old_w1, new_w1);
                }
                write_be16(tcp + 16, csum);
                ++stats_.mss_clamped;
                return true;
            }
            return false;
        }
        pos += opt_len;
    }
    return false;
}

bool DslamNet::send_ipv4_to_pppoe(const uint8_t* pkt, size_t len) {
    if (ppp_state_ != PppState::Up || len < 20 || len > peer_mru_) return false;
    // Keep headroom in the ATM TX ring so PPP/LCP control frames (reserve=0) and small
    // interactive packets (pings/DNS/TCP ACKs, <=160 B) are never starved by bulk downloads.
    const size_t reserve = (len <= 160) ? kCtrlReserveCells : kBulkReserveCells;
    if (send_ppp_packet(kPppProtoIp, pkt, len, reserve)) {
        ++stats_.ppp_ip_tx;
        if (len > stats_.max_ip_tx_len) stats_.max_ip_tx_len = static_cast<uint16_t>(len);
        return true;
    }
    return false;
}

bool DslamNet::send_ipv4_fragmented_to_pppoe(const uint8_t* pkt, size_t len, uint8_t ihl) {
    if (ppp_state_ != PppState::Up || peer_mru_ < static_cast<uint16_t>(ihl) + 8 || len <= peer_mru_) {
        return false;
    }
    const size_t max_payload = (static_cast<size_t>(peer_mru_ - ihl)) & ~static_cast<size_t>(7u);
    if (max_payload < 8) return false;

    const AtmEncap enc = (cfg_.encap == AtmEncap::Auto) ? active_encap_ : cfg_.encap;
    const size_t hdr_len = (enc == AtmEncap::VcMux) ? 2 : 10;
    const size_t data_len = len - ihl;
    size_t offset = 0;
    while (offset < data_len) {
        const size_t chunk = std::min<size_t>(max_payload, data_len - offset);
        const bool more = (offset + chunk < data_len);
        const size_t flen = static_cast<size_t>(ihl) + chunk;
        const size_t pppoe_pay_len = 2 + flen;
        const size_t raw_eth_len = 14 + 6 + pppoe_pay_len;
        const size_t eth_len = (raw_eth_len < 60) ? 60 : raw_eth_len;
        const size_t total_len = hdr_len + eth_len;
        if (total_len > kMaxAal5SduBytes) return false;

        if (enc == AtmEncap::VcMux) {
            tx_sdu_buf_[0] = 0x00;
            tx_sdu_buf_[1] = 0x00;
        } else {
            std::memcpy(tx_sdu_buf_, kRfc2684LlcNoFcs, 10);
        }
        uint8_t* eth = tx_sdu_buf_ + hdr_len;
        std::memcpy(eth, peer_mac_, 6);
        std::memcpy(eth + 6, cfg_.ac_mac, 6);
        write_be16(eth + 12, kEthTypePppoeSess);
        uint8_t* pppoe = eth + 14;
        pppoe[0] = 0x11;
        pppoe[1] = kPppoeCodeSession;
        write_be16(pppoe + 2, session_id_);
        write_be16(pppoe + 4, static_cast<uint16_t>(pppoe_pay_len));
        write_be16(pppoe + 6, kPppProtoIp);

        uint8_t* frag = pppoe + 8;
        std::memcpy(frag, pkt, ihl);
        std::memcpy(frag + ihl, pkt + ihl + offset, chunk);
        write_be16(frag + 2, static_cast<uint16_t>(flen));
        const uint16_t fflags = static_cast<uint16_t>((more ? 0x2000u : 0x0000u) | ((offset / 8u) & 0x1FFFu));
        write_be16(frag + 6, fflags);
        write_be16(frag + 10, 0);
        write_be16(frag + 10, inet_checksum(frag, ihl));
        if (eth_len > raw_eth_len) {
            std::memset(eth + raw_eth_len, 0, eth_len - raw_eth_len);
        }
        const size_t reserve = (flen <= 160) ? kCtrlReserveCells : kBulkReserveCells;
        if (!send_aal5_sdu(tx_sdu_buf_, total_len, reserve)) return false;
        ++stats_.ppp_ip_tx;
        if (flen > stats_.max_ip_tx_len) stats_.max_ip_tx_len = static_cast<uint16_t>(flen);
        offset += chunk;
    }
    return true;
}

bool DslamNet::send_local_ipv4_to_peer(const uint8_t* ip_pkt, size_t len, uint64_t now_us) {
    (void)now_us;
    return send_ipv4_to_pppoe(ip_pkt, len);
}

void DslamNet::handle_local_ipv4(const uint8_t* pkt, size_t len, uint8_t ihl, uint64_t now_us) {
    const uint8_t proto = pkt[9];
    if (proto != kIpProtoIcmp || len < static_cast<size_t>(ihl) + 8) return;
    const uint8_t* icmp = pkt + ihl;
    if (icmp[0] == kIcmpEchoReply && icmp[1] == 0) {
        if (icmp_reply_fn_) {
            icmp_reply_fn_(read_be32(pkt + 12), read_be16(icmp + 4), read_be16(icmp + 6), pkt[8], now_us, icmp_reply_user_);
        }
        return;
    }
    if (icmp[0] != kIcmpEchoRequest || icmp[1] != 0) return;

    const size_t reply_len = std::min<size_t>(len, sizeof(tx_ip_buf_));
    if (reply_len > peer_mru_) return;
    std::memcpy(tx_ip_buf_, pkt, reply_len);

    // Swap src/dst IP, set TTL=64, recompute IP checksum.
    write_be32(tx_ip_buf_ + 12, read_be32(pkt + 16));
    write_be32(tx_ip_buf_ + 16, read_be32(pkt + 12));
    tx_ip_buf_[8] = 64;
    write_be16(tx_ip_buf_ + 10, 0);
    write_be16(tx_ip_buf_ + 10, inet_checksum(tx_ip_buf_, ihl));

    // Change ICMP Echo Request (8) -> Echo Reply (0) and recompute ICMP checksum.
    uint8_t* ricmp = tx_ip_buf_ + ihl;
    ricmp[0] = kIcmpEchoReply;
    write_be16(ricmp + 2, 0);
    write_be16(ricmp + 2, inet_checksum(ricmp, reply_len - ihl));

    ++stats_.ip_local_icmp;
    send_ipv4_to_pppoe(tx_ip_buf_, reply_len);
}

void DslamNet::send_icmp_time_exceeded(const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl) {
    const size_t quote_len = std::min<size_t>(orig_len, static_cast<size_t>(orig_ihl) + 8);
    const size_t total_len = 20 + 8 + quote_len;
    if (total_len > sizeof(tx_ip_buf_) || total_len > peer_mru_) return;

    std::memset(tx_ip_buf_, 0, 28);
    tx_ip_buf_[0] = 0x45;
    write_be16(tx_ip_buf_ + 2, static_cast<uint16_t>(total_len));
    write_be16(tx_ip_buf_ + 4, ip_id_counter_++);
    tx_ip_buf_[8] = 64;
    tx_ip_buf_[9] = kIpProtoIcmp;
    write_be32(tx_ip_buf_ + 12, cfg_.local_ip);
    write_be32(tx_ip_buf_ + 16, read_be32(orig_pkt + 12));
    write_be16(tx_ip_buf_ + 10, inet_checksum(tx_ip_buf_, 20));

    uint8_t* icmp = tx_ip_buf_ + 20;
    icmp[0] = kIcmpTimeExceeded;
    icmp[1] = 0; // TTL exceeded in transit
    std::memcpy(icmp + 8, orig_pkt, quote_len);
    write_be16(icmp + 2, inet_checksum(icmp, 8 + quote_len));

    send_ipv4_to_pppoe(tx_ip_buf_, total_len);
}

void DslamNet::send_icmp_frag_needed(const uint8_t* orig_pkt, size_t orig_len, uint8_t orig_ihl,
                                     uint16_t mtu, uint32_t next_hop_ip) {
    if (!wan_tx_fn_ || !wan_.up || wan_.ip == 0) return;
    const size_t quote_len = std::min<size_t>(orig_len, static_cast<size_t>(orig_ihl) + 8);
    const size_t total_len = 20 + 8 + quote_len;
    if (total_len > sizeof(tx_ip_buf_)) return;

    std::memset(tx_ip_buf_, 0, 28);
    tx_ip_buf_[0] = 0x45;
    write_be16(tx_ip_buf_ + 2, static_cast<uint16_t>(total_len));
    write_be16(tx_ip_buf_ + 4, ip_id_counter_++);
    tx_ip_buf_[8] = 64;
    tx_ip_buf_[9] = kIpProtoIcmp;
    write_be32(tx_ip_buf_ + 12, wan_.ip);
    write_be32(tx_ip_buf_ + 16, read_be32(orig_pkt + 12));
    write_be16(tx_ip_buf_ + 10, inet_checksum(tx_ip_buf_, 20));

    uint8_t* icmp = tx_ip_buf_ + 20;
    icmp[0] = kIcmpDestUnreach;
    icmp[1] = 4; // Fragmentation needed and DF set
    write_be16(icmp + 6, mtu);
    std::memcpy(icmp + 8, orig_pkt, quote_len);
    write_be16(icmp + 2, inet_checksum(icmp, 8 + quote_len));

    wan_tx_fn_(tx_ip_buf_, total_len, next_hop_ip, user_);
}

void DslamNet::handle_ppp_ipv4(const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < 20) return;
    if ((pkt[0] >> 4) != 4) return;
    const uint8_t ihl = static_cast<uint8_t>((pkt[0] & 0x0Fu) * 4);
    if (ihl < 20 || ihl > len) return;
    const uint16_t total_len = read_be16(pkt + 2);
    if (total_len < ihl || total_len > len || total_len > sizeof(tx_ip_buf_)) return;
    if (inet_checksum(pkt, ihl) != 0) return;

    ++stats_.ppp_ip_rx;
    if (total_len > stats_.max_ip_rx_len) stats_.max_ip_rx_len = total_len;

    const uint32_t src_ip = read_be32(pkt + 12);
    const uint32_t dst_ip = read_be32(pkt + 16);

    // Local delivery to Master BRAS IP.
    if (dst_ip == cfg_.local_ip) {
        handle_local_ipv4(pkt, total_len, ihl, now_us);
        return;
    }

    // Drop link-local / multicast / broadcast / loopback forwarding attempts.
    if (dst_ip == 0 || dst_ip == 0xFFFFFFFFu || ((dst_ip >> 28) == 0xEu) || ((dst_ip >> 24) == 127u)) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return;
    }

    if (!wan_.up || wan_.ip == 0 || !wan_tx_fn_) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return;
    }

    // TTL check.
    const uint8_t ttl = pkt[8];
    if (ttl <= 1) {
        send_icmp_time_exceeded(pkt, total_len, ihl);
        return;
    }

    // Only forward non-fragmented TCP/UDP/ICMP packets through NAPT.
    const uint16_t frag_off = read_be16(pkt + 6) & 0x3FFFu;
    if (frag_off != 0) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_frag;
        return;
    }

    const uint8_t proto = pkt[9];
    std::memcpy(tx_ip_buf_, pkt, total_len);

    // Decrement TTL and update IP header checksum.
    const uint16_t old_ttl_proto = read_be16(tx_ip_buf_ + 8);
    tx_ip_buf_[8] = static_cast<uint8_t>(ttl - 1);
    const uint16_t new_ttl_proto = read_be16(tx_ip_buf_ + 8);
    uint16_t ip_csum = csum_update_u16(read_be16(tx_ip_buf_ + 10), old_ttl_proto, new_ttl_proto);

    NaptEntry* entry = nullptr;
    if (proto == kIpProtoTcp) {
        if (total_len < static_cast<size_t>(ihl) + 20) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }
        uint8_t* tcp = tx_ip_buf_ + ihl;
        const uint16_t sport = read_be16(tcp);
        const uint16_t dport = read_be16(tcp + 2);
        entry = find_or_alloc_napt_out(proto, src_ip, sport, dst_ip, dport, now_us);
        if (!entry) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }

        const uint8_t flags = tcp[13];
        if (flags & 0x05u) entry->tcp_state = 2; // FIN or RST
        else if ((flags & 0x10u) && !(flags & 0x02u)) entry->tcp_state = 1; // ACK (established)

        // Clamp TCP SYN MSS conservatively (peer_mru_ - 80, e.g. 1400 on MRU 1480) to leave
        // headroom for TCP Timestamp/SACK options and prevent PMTU blackholes on SSH/TLS.
        // Clamp TCP SYN/SYN-ACK MSS to <= 1024 B (segments <= 1076 B / 23 ATM cells:
        // safely below PPPoE/WireGuard/LTE/IPsec MTUs and higher survival over copper).
        const uint16_t mru_mss = (peer_mru_ > 80) ? static_cast<uint16_t>(peer_mru_ - 80) : 536;
        const uint16_t max_mss = std::min<uint16_t>(mru_mss, 1024);
        clamp_tcp_mss(tx_ip_buf_, total_len, ihl, max_mss);

        // Rewrite src IP & src port and incrementally update IP + TCP checksums.
        write_be32(tx_ip_buf_ + 12, wan_.ip);
        ip_csum = csum_update_u32(ip_csum, src_ip, wan_.ip);
        write_be16(tx_ip_buf_ + 10, ip_csum);

        write_be16(tcp, entry->mapped_port);
        uint16_t tcsum = read_be16(tcp + 16);
        tcsum = csum_update_u32(tcsum, src_ip, wan_.ip);
        tcsum = csum_update_u16(tcsum, sport, entry->mapped_port);
        write_be16(tcp + 16, tcsum);
    } else if (proto == kIpProtoUdp) {
        if (total_len < static_cast<size_t>(ihl) + 8) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }
        uint8_t* udp = tx_ip_buf_ + ihl;
        const uint16_t sport = read_be16(udp);
        const uint16_t dport = read_be16(udp + 2);
        entry = find_or_alloc_napt_out(proto, src_ip, sport, dst_ip, dport, now_us);
        if (!entry) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }

        write_be32(tx_ip_buf_ + 12, wan_.ip);
        ip_csum = csum_update_u32(ip_csum, src_ip, wan_.ip);
        write_be16(tx_ip_buf_ + 10, ip_csum);

        write_be16(udp, entry->mapped_port);
        uint16_t ucsum = read_be16(udp + 6);
        if (ucsum != 0) {
            ucsum = csum_update_u32(ucsum, src_ip, wan_.ip);
            ucsum = csum_update_u16(ucsum, sport, entry->mapped_port);
            if (ucsum == 0) ucsum = 0xFFFFu;
            write_be16(udp + 6, ucsum);
        }
    } else if (proto == kIpProtoIcmp) {
        if (total_len < static_cast<size_t>(ihl) + 8) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }
        uint8_t* icmp = tx_ip_buf_ + ihl;
        if (icmp[0] != kIcmpEchoRequest) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }
        const uint16_t icmp_id = read_be16(icmp + 4);
        entry = find_or_alloc_napt_out(proto, src_ip, icmp_id, dst_ip, 0, now_us);
        if (!entry) { ++stats_.napt_drops; ++stats_.napt_drop_other; return; }

        write_be32(tx_ip_buf_ + 12, wan_.ip);
        ip_csum = csum_update_u32(ip_csum, src_ip, wan_.ip);
        write_be16(tx_ip_buf_ + 10, ip_csum);

        write_be16(icmp + 4, entry->mapped_port);
        uint16_t ccsum = read_be16(icmp + 2);
        ccsum = csum_update_u16(ccsum, icmp_id, entry->mapped_port);
        write_be16(icmp + 2, ccsum);
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return;
    }

    const uint32_t next_hop = ((dst_ip & wan_.netmask) == (wan_.ip & wan_.netmask)) ? dst_ip : wan_.gateway;
    if (wan_tx_fn_(tx_ip_buf_, total_len, next_hop, user_)) {
        ++entry->pkts_out;
        ++stats_.napt_out_pkts;
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_tx_full;
    }
}

bool DslamNet::on_wan_rx_ipv4(const uint8_t* ip_pkt, size_t len, uint64_t now_us) {
    if (ppp_state_ != PppState::Up || !wan_.up || wan_.ip == 0) return false;
    if (!ip_pkt || len < 20) return false;
    if ((ip_pkt[0] >> 4) != 4) return false;
    const uint8_t ihl = static_cast<uint8_t>((ip_pkt[0] & 0x0Fu) * 4);
    if (ihl < 20 || ihl > len) return false;
    const uint16_t total_len = read_be16(ip_pkt + 2);
    if (total_len < ihl || total_len > len || total_len > sizeof(tx_ip_buf_)) return false;

    const uint32_t src_ip = read_be32(ip_pkt + 12);
    const uint32_t dst_ip = read_be32(ip_pkt + 16);
    if (dst_ip != wan_.ip) return false;

    const uint16_t frag_off = read_be16(ip_pkt + 6) & 0x3FFFu;
    if (frag_off != 0) return false;

    const uint8_t proto = ip_pkt[9];
    NaptEntry* entry = nullptr;
    bool is_icmp_err = false;
    uint8_t inner_ihl = 0;

    if (proto == kIpProtoTcp) {
        if (total_len < static_cast<size_t>(ihl) + 20) return false;
        const uint8_t* tcp = ip_pkt + ihl;
        const uint16_t sport = read_be16(tcp);
        const uint16_t dport = read_be16(tcp + 2);
        entry = find_napt_in(proto, dport, src_ip, sport, now_us);
    } else if (proto == kIpProtoUdp) {
        if (total_len < static_cast<size_t>(ihl) + 8) return false;
        const uint8_t* udp = ip_pkt + ihl;
        const uint16_t sport = read_be16(udp);
        const uint16_t dport = read_be16(udp + 2);
        entry = find_napt_in(proto, dport, src_ip, sport, now_us);
    } else if (proto == kIpProtoIcmp) {
        if (total_len < static_cast<size_t>(ihl) + 8) return false;
        const uint8_t* icmp = ip_pkt + ihl;
        if (icmp[0] == kIcmpEchoReply) {
            const uint16_t icmp_id = read_be16(icmp + 4);
            entry = find_napt_in(proto, icmp_id, src_ip, 0, now_us);
        } else if (icmp[0] == kIcmpDestUnreach || icmp[0] == kIcmpTimeExceeded) {
            // Translate embedded IPv4 + L4 header for traceroute / PMTU discovery.
            const size_t emb_off = static_cast<size_t>(ihl) + 8;
            if (total_len >= emb_off + 28) {
                const uint8_t* emb = ip_pkt + emb_off;
                if ((emb[0] >> 4) == 4) {
                    inner_ihl = static_cast<uint8_t>((emb[0] & 0x0Fu) * 4);
                    if (inner_ihl >= 20 && total_len >= emb_off + inner_ihl + 8) {
                        const uint8_t eproto = emb[9];
                        const uint32_t esrc = read_be32(emb + 12);
                        const uint32_t edst = read_be32(emb + 16);
                        if (esrc == wan_.ip) {
                            const uint8_t* el4 = emb + inner_ihl;
                            if (eproto == kIpProtoTcp || eproto == kIpProtoUdp) {
                                entry = find_napt_in(eproto, read_be16(el4), edst, read_be16(el4 + 2), now_us);
                            } else if (eproto == kIpProtoIcmp && el4[0] == kIcmpEchoRequest) {
                                entry = find_napt_in(kIpProtoIcmp, read_be16(el4 + 4), edst, 0, now_us);
                            }
                            if (entry) is_icmp_err = true;
                        }
                    }
                }
            }
        }
    }

    if (!entry) return false; // Let lwIP handle locally.

    const uint8_t ttl = ip_pkt[8];
    if (ttl <= 1) {
        ++stats_.napt_drops;
        ++stats_.napt_drop_other;
        return true; // Consumed (drop expired forwarded packet).
    }

    const bool oversize = (total_len > peer_mru_);
    if (oversize) {
        const bool df = (read_be16(ip_pkt + 6) & 0x4000u) != 0;
        if (df) {
            const uint32_t nh = ((src_ip & wan_.netmask) == (wan_.ip & wan_.netmask)) ? src_ip : wan_.gateway;
            send_icmp_frag_needed(ip_pkt, total_len, ihl, peer_mru_, nh);
            ++stats_.napt_drops;
            ++stats_.napt_drop_mtu;
            return true;
        }
    }

    std::memcpy(tx_ip_buf_, ip_pkt, total_len);
    const uint16_t old_ttl_proto = read_be16(tx_ip_buf_ + 8);
    tx_ip_buf_[8] = static_cast<uint8_t>(ttl - 1);
    const uint16_t new_ttl_proto = read_be16(tx_ip_buf_ + 8);
    uint16_t ip_csum = csum_update_u16(read_be16(tx_ip_buf_ + 10), old_ttl_proto, new_ttl_proto);
    write_be32(tx_ip_buf_ + 16, entry->inner_ip);
    ip_csum = csum_update_u32(ip_csum, wan_.ip, entry->inner_ip);
    write_be16(tx_ip_buf_ + 10, ip_csum);

    if (proto == kIpProtoTcp) {
        uint8_t* tcp = tx_ip_buf_ + ihl;
        const uint8_t flags = tcp[13];
        if (flags & 0x05u) entry->tcp_state = 2;
        else if ((flags & 0x12u) == 0x12u) entry->tcp_state = 1; // SYN-ACK

        // Clamp TCP SYN/SYN-ACK MSS to <= 1024 B (segments <= 1076 B / 23 ATM cells:
        // safely below PPPoE/WireGuard/LTE/IPsec MTUs and higher survival over copper).
        const uint16_t mru_mss = (peer_mru_ > 80) ? static_cast<uint16_t>(peer_mru_ - 80) : 536;
        const uint16_t max_mss = std::min<uint16_t>(mru_mss, 1024);
        clamp_tcp_mss(tx_ip_buf_, total_len, ihl, max_mss);

        write_be16(tcp + 2, entry->inner_port);
        uint16_t tcsum = read_be16(tcp + 16);
        tcsum = csum_update_u32(tcsum, wan_.ip, entry->inner_ip);
        tcsum = csum_update_u16(tcsum, entry->mapped_port, entry->inner_port);
        write_be16(tcp + 16, tcsum);
    } else if (proto == kIpProtoUdp) {
        uint8_t* udp = tx_ip_buf_ + ihl;
        write_be16(udp + 2, entry->inner_port);
        uint16_t ucsum = read_be16(udp + 6);
        if (ucsum != 0) {
            ucsum = csum_update_u32(ucsum, wan_.ip, entry->inner_ip);
            ucsum = csum_update_u16(ucsum, entry->mapped_port, entry->inner_port);
            if (ucsum == 0) ucsum = 0xFFFFu;
            write_be16(udp + 6, ucsum);
        }
    } else if (proto == kIpProtoIcmp && !is_icmp_err) {
        uint8_t* icmp = tx_ip_buf_ + ihl;
        write_be16(icmp + 4, entry->inner_port);
        uint16_t ccsum = read_be16(icmp + 2);
        ccsum = csum_update_u16(ccsum, entry->mapped_port, entry->inner_port);
        write_be16(icmp + 2, ccsum);
    } else if (is_icmp_err) {
        uint8_t* icmp = tx_ip_buf_ + ihl;
        uint8_t* emb = icmp + 8;
        uint8_t* el4 = emb + inner_ihl;
        // Rewrite embedded IP src and recompute embedded IP checksum.
        uint16_t eip_csum = read_be16(emb + 10);
        write_be32(emb + 12, entry->inner_ip);
        eip_csum = csum_update_u32(eip_csum, wan_.ip, entry->inner_ip);
        write_be16(emb + 10, eip_csum);
        if (entry->proto == kIpProtoTcp || entry->proto == kIpProtoUdp) {
            write_be16(el4, entry->inner_port);
        } else if (entry->proto == kIpProtoIcmp) {
            write_be16(el4 + 4, entry->inner_port);
        }
        // Recompute outer ICMP checksum over the entire ICMP message.
        write_be16(icmp + 2, 0);
        write_be16(icmp + 2, inet_checksum(icmp, total_len - ihl));
    }

    const bool sent = oversize
                          ? send_ipv4_fragmented_to_pppoe(tx_ip_buf_, total_len, ihl)
                          : send_ipv4_to_pppoe(tx_ip_buf_, total_len);
    if (sent) {
        ++entry->pkts_in;
        ++stats_.napt_in_pkts;
    } else {
        ++stats_.napt_drops;
        ++stats_.napt_drop_tx_full;
    }
    return true;
}

// =============================================================================
// IPv6: RA, DHCPv6-PD Server, NDP Proxy, NAT66, Forwarding
// =============================================================================

ipv6::Ipv6Addr DslamNet::active_delegated_prefix(bool* out_is_global) const {
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::NdpProxy &&
        wan_.ipv6_up && !wan_.ipv6_prefix.is_zero()) {
        if (out_is_global) *out_is_global = true;
        return wan_.ipv6_prefix;
    }
    if (out_is_global) *out_is_global = false;
    return cfg_.ipv6_ula_prefix.is_zero() ? ipv6::kDefaultUlaPrefix : cfg_.ipv6_ula_prefix;
}

void DslamNet::effective_ipv6_dns(ipv6::Ipv6Addr& dns1, ipv6::Ipv6Addr& dns2) const {
    auto is_routable = [](const ipv6::Ipv6Addr& a) {
        return !a.is_zero() && !a.is_link_local() && !a.is_multicast() && !a.is_loopback();
    };
    dns1 = {};
    dns2 = {};
    if (is_routable(wan_.ipv6_dns1)) {
        dns1 = wan_.ipv6_dns1;
        if (is_routable(wan_.ipv6_dns2)) dns2 = wan_.ipv6_dns2;
        return;
    }
    if (is_routable(wan_.ipv6_dns2)) {
        dns1 = wan_.ipv6_dns2;
        return;
    }
    // Upstream RDNSS was missing or link-local (unroutable behind Master); advertise
    // globally routable public IPv6 resolvers when WAN IPv6 forwarding is active.
    if (cfg_.ipv6_mode != ipv6::Ipv6Mode::UlaOnly && wan_.ipv6_up) {
        dns1 = ipv6::kFallbackDns6Primary;
        dns2 = ipv6::kFallbackDns6Secondary;
    }
}

bool DslamNet::is_peer_ipv6_dest(const ipv6::Ipv6Addr& dst) const {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_ || cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
        return false;
    }
    const ipv6::Ipv6Addr peer_ll = ipv6::make_link_local(peer_iid_);
    if (dst == peer_ll) return true;
    if (find_ndp_proxy_const(dst) != nullptr) return true;

    bool is_glob = false;
    const ipv6::Ipv6Addr pfx = active_delegated_prefix(&is_glob);
    if (!pfx.is_zero() && dst.same_prefix64(pfx)) {
        if (is_glob && dst == wan_.ipv6_addr) return false;
        if (!is_glob && dst == ipv6::make_prefix64_host1(pfx)) return false;
        return true;
    }
    return false;
}

bool DslamNet::send_ipv6_to_pppoe(const uint8_t* pkt, size_t len) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_ || len < ipv6::kIpv6HdrLen || len > peer_mru_) {
        return false;
    }
    const size_t reserve = (len <= 160) ? kCtrlReserveCells : kBulkReserveCells;
    if (send_ppp_packet(kPppProtoIpv6, pkt, len, reserve)) {
        ++stats_.ppp_ipv6_tx;
        return true;
    }
    return false;
}

bool DslamNet::send_local_ipv6_to_peer(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us) {
    (void)now_us;
    return send_ipv6_to_pppoe(ipv6_pkt, len);
}

void DslamNet::send_ppp_ra(const ipv6::Ipv6Addr& dst, uint64_t now_us) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_ || cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
        return;
    }

    const ipv6::Ipv6Addr our_ll = ipv6::make_link_local(our_iid_);
    ipv6::Ipv6Addr dns1{}, dns2{};
    effective_ipv6_dns(dns1, dns2);

    // ICMPv6 RA (16 B) + MTU option (8 B) + optional RDNSS option (8 + 16*n B).
    uint8_t* pkt = tx_ip_buf_;
    std::memset(pkt, 0, ipv6::kIpv6HdrLen + 64);

    uint8_t* ra = pkt + ipv6::kIpv6HdrLen;
    size_t ra_len = 16;
    ra[0] = ipv6::kIcmp6RouterAdvert;
    ra[1] = 0;
    ra[4] = 64;   // Cur Hop Limit
    ra[5] = 0x40; // Flags: M=0, O=1 (DHCPv6-PD / Other stateful config available)
    write_be16(ra + 6, 1800); // Router Lifetime (1800 s)
    // Reachable Time = 0, Retrans Timer = 0

    // Option 5: MTU (8 bytes)
    ra[ra_len + 0] = 5;
    ra[ra_len + 1] = 1;
    write_be32(ra + ra_len + 4, peer_mru_);
    ra_len += 8;

    // Option 25: RDNSS (RFC 8106)
    const int ndns = (!dns1.is_zero() ? 1 : 0) + (!dns2.is_zero() ? 1 : 0);
    if (ndns > 0) {
        ra[ra_len + 0] = 25;
        ra[ra_len + 1] = static_cast<uint8_t>(1 + 2 * ndns);
        write_be32(ra + ra_len + 4, 1800); // lifetime
        std::memcpy(ra + ra_len + 8, dns1.b, 16);
        if (ndns == 2) {
            std::memcpy(ra + ra_len + 24, dns2.b, 16);
        }
        ra_len += static_cast<size_t>(8 + 16 * ndns);
    }

    // IPv6 header
    pkt[0] = 0x60;
    write_be16(pkt + 4, static_cast<uint16_t>(ra_len));
    pkt[6] = ipv6::kNextHdrIcmp6;
    pkt[7] = 255; // Hop Limit MUST be 255 for NDP/RA
    std::memcpy(pkt + 8, our_ll.b, 16);
    std::memcpy(pkt + 24, dst.b, 16);

    const uint16_t csum = ipv6::ipv6_upper_checksum(our_ll.b, dst.b, ipv6::kNextHdrIcmp6, ra, ra_len);
    write_be16(ra + 2, csum);

    if (send_ipv6_to_pppoe(pkt, ipv6::kIpv6HdrLen + ra_len)) {
        ++stats_.ra_tx;
    }
    ra_timer_us_ = now_us + kRaIntervalUs;
}

void DslamNet::handle_ppp_dhcp6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us) {
    (void)now_us;
    if (len < ipv6::kIpv6HdrLen + 8 + 4) return;
    const uint8_t* udp = ipv6_pkt + ipv6::kIpv6HdrLen;
    const uint16_t sport = read_be16(udp);
    const uint16_t udp_len = read_be16(udp + 4);
    if (udp_len < 12 || ipv6::kIpv6HdrLen + udp_len > len) return;

    const uint8_t* msg = udp + 8;
    const size_t msg_len = static_cast<size_t>(udp_len) - 8;
    const uint8_t msg_type = msg[0];
    if (msg_type != ipv6::kDhcp6Solicit &&
        msg_type != ipv6::kDhcp6Request &&
        msg_type != ipv6::kDhcp6Renew &&
        msg_type != ipv6::kDhcp6Rebind &&
        msg_type != ipv6::kDhcp6Release &&
        msg_type != ipv6::kDhcp6InfoReq) {
        return;
    }
    ++stats_.dhcp6_rx;

    const uint8_t* client_id = nullptr;
    uint16_t client_id_len = 0;
    bool has_ia_pd = false;
    uint32_t ia_pd_id = 0;
    bool rapid_commit = false;

    size_t pos = 4;
    while (pos + 4 <= msg_len) {
        const uint16_t ocode = read_be16(msg + pos);
        const uint16_t olen = read_be16(msg + pos + 2);
        pos += 4;
        if (pos + olen > msg_len) break;
        if (ocode == ipv6::kDhcp6OptClientId && olen > 0 && olen <= 64) {
            client_id = msg + pos;
            client_id_len = olen;
        } else if (ocode == ipv6::kDhcp6OptIaPd && olen >= 12) {
            has_ia_pd = true;
            ia_pd_id = read_be32(msg + pos);
        } else if (ocode == ipv6::kDhcp6OptRapidCommit) {
            rapid_commit = true;
        }
        pos += olen;
    }

    if (!client_id && msg_type != ipv6::kDhcp6InfoReq) return;

    uint8_t reply_type = ipv6::kDhcp6Reply;
    if (msg_type == ipv6::kDhcp6Solicit && !rapid_commit) {
        reply_type = ipv6::kDhcp6Advertise;
    }

    const ipv6::Ipv6Addr our_ll = ipv6::make_link_local(our_iid_);
    ipv6::Ipv6Addr dst_ip{};
    std::memcpy(dst_ip.b, ipv6_pkt + 8, 16);

    bool is_glob = false;
    const ipv6::Ipv6Addr pfx = active_delegated_prefix(&is_glob);
    ipv6::Ipv6Addr dns1{}, dns2{};
    effective_ipv6_dns(dns1, dns2);

    uint8_t* out = tx_ip_buf_;
    std::memset(out, 0, ipv6::kIpv6HdrLen + 8);
    uint8_t* d6 = out + ipv6::kIpv6HdrLen + 8;
    const size_t d6_cap = sizeof(tx_ip_buf_) - ipv6::kIpv6HdrLen - 8;
    size_t off = 0;

    d6[0] = reply_type;
    d6[1] = msg[1];
    d6[2] = msg[2];
    d6[3] = msg[3];
    off = 4;

    auto add_opt = [&](uint16_t code, const uint8_t* val, uint16_t vlen) {
        if (off + 4 + vlen > d6_cap) return;
        write_be16(d6 + off, code);
        write_be16(d6 + off + 2, vlen);
        if (vlen > 0 && val) std::memcpy(d6 + off + 4, val, vlen);
        off += 4 + vlen;
    };

    // Option 1: Client ID
    if (client_id && client_id_len > 0) {
        add_opt(ipv6::kDhcp6OptClientId, client_id, client_id_len);
    }

    // Option 2: Server ID (DUID-LL: type=3, hwtype=1, ac_mac)
    uint8_t server_duid[10];
    write_be16(server_duid + 0, 3);
    write_be16(server_duid + 2, 1);
    std::memcpy(server_duid + 4, cfg_.ac_mac, 6);
    add_opt(ipv6::kDhcp6OptServerId, server_duid, sizeof(server_duid));

    if (msg_type == ipv6::kDhcp6Solicit && rapid_commit) {
        add_opt(ipv6::kDhcp6OptRapidCommit, nullptr, 0);
    }

    // Option 25: IA_PD + nested Option 26: IAPREFIX
    if (has_ia_pd && msg_type != ipv6::kDhcp6InfoReq) {
        // In NdpProxy mode before Wlan0 acquires a global /64, issue a short-lived ULA
        // delegation (T1=10s) so the CPE quickly upgrades to the global /64 once Wi-Fi is up.
        const bool short_fallback = (cfg_.ipv6_mode == ipv6::Ipv6Mode::NdpProxy && !is_glob);
        const uint32_t t1 = (msg_type == ipv6::kDhcp6Release) ? 0u : (short_fallback ? 10u : 1800u);
        const uint32_t t2 = (msg_type == ipv6::kDhcp6Release) ? 0u : (short_fallback ? 20u : 2880u);
        const uint32_t pref_lft = (msg_type == ipv6::kDhcp6Release) ? 0u : (short_fallback ? 30u : 3600u);
        const uint32_t valid_lft = (msg_type == ipv6::kDhcp6Release) ? 0u : (short_fallback ? 60u : 7200u);

        uint8_t iapd[12 + 4 + 25];
        write_be32(iapd + 0, ia_pd_id);
        write_be32(iapd + 4, t1);
        write_be32(iapd + 8, t2);
        // Nested Option 26: IAPREFIX (25 bytes payload)
        write_be16(iapd + 12, ipv6::kDhcp6OptIaPrefix);
        write_be16(iapd + 14, 25);
        write_be32(iapd + 16, pref_lft);
        write_be32(iapd + 20, valid_lft);
        iapd[24] = 64; // prefix-length
        std::memcpy(iapd + 25, pfx.b, 16);
        add_opt(ipv6::kDhcp6OptIaPd, iapd, sizeof(iapd));

        if (msg_type == ipv6::kDhcp6Request || msg_type == ipv6::kDhcp6Renew ||
            msg_type == ipv6::kDhcp6Rebind || (msg_type == ipv6::kDhcp6Solicit && rapid_commit)) {
            if (last_delegated_prefix_ != pfx) {
                last_delegated_prefix_ = pfx;
                char pfx_s[48];
                ipv6::format_ipv6(pfx, pfx_s, sizeof(pfx_s));
                log_event("%%DHCP6-5-PD_GRANT: Delegated %s/64 (%s) to session %u",
                          pfx_s, is_glob ? "global" : "ULA", static_cast<unsigned>(session_id_));
            }
        }
    }

    // Option 23: DNS Recursive Name Servers
    if (!dns1.is_zero()) {
        uint8_t dns_buf[32];
        std::memcpy(dns_buf, dns1.b, 16);
        uint16_t dlen = 16;
        if (!dns2.is_zero()) {
            std::memcpy(dns_buf + 16, dns2.b, 16);
            dlen = 32;
        }
        add_opt(ipv6::kDhcp6OptDnsServers, dns_buf, dlen);
    }

    const size_t out_udp_len = 8 + off;
    const size_t out_total_len = ipv6::kIpv6HdrLen + out_udp_len;

    // IPv6 header
    out[0] = 0x60;
    write_be16(out + 4, static_cast<uint16_t>(out_udp_len));
    out[6] = ipv6::kNextHdrUdp;
    out[7] = 64;
    std::memcpy(out + 8, our_ll.b, 16);
    std::memcpy(out + 24, dst_ip.b, 16);

    // UDP header
    uint8_t* oudp = out + ipv6::kIpv6HdrLen;
    write_be16(oudp + 0, ipv6::kDhcp6ServerPort);
    write_be16(oudp + 2, sport ? sport : ipv6::kDhcp6ClientPort);
    write_be16(oudp + 4, static_cast<uint16_t>(out_udp_len));
    write_be16(oudp + 6, 0);
    uint16_t ucsum = ipv6::ipv6_upper_checksum(our_ll.b, dst_ip.b, ipv6::kNextHdrUdp, oudp, out_udp_len);
    if (ucsum == 0) ucsum = 0xFFFFu;
    write_be16(oudp + 6, ucsum);

    if (send_ipv6_to_pppoe(out, out_total_len)) {
        ++stats_.dhcp6_tx;
    }
}

void DslamNet::handle_local_ipv6_icmp(const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < ipv6::kIpv6HdrLen + 8) return;
    const uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
    const size_t icmp_len = len - ipv6::kIpv6HdrLen;
    if (icmp[0] == ipv6::kIcmp6EchoReply && icmp[1] == 0) {
        if (icmp6_reply_fn_) {
            ipv6::Ipv6Addr src{};
            std::memcpy(src.b, pkt + 8, 16);
            icmp6_reply_fn_(src, read_be16(icmp + 4), read_be16(icmp + 6), pkt[7], now_us, wan_ipv6_user_);
        }
        return;
    }
    if (icmp[0] != ipv6::kIcmp6EchoRequest || icmp[1] != 0) return;

    const size_t reply_len = std::min<size_t>(len, sizeof(tx_ip_buf_));
    if (reply_len > peer_mru_) return;
    std::memcpy(tx_ip_buf_, pkt, reply_len);

    // Swap src and dst, set Hop Limit = 64.
    std::memcpy(tx_ip_buf_ + 8, pkt + 24, 16);
    std::memcpy(tx_ip_buf_ + 24, pkt + 8, 16);
    tx_ip_buf_[7] = 64;
    write_be16(tx_ip_buf_ + 4, static_cast<uint16_t>(reply_len - ipv6::kIpv6HdrLen));

    uint8_t* ricmp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
    ricmp[0] = ipv6::kIcmp6EchoReply;
    ricmp[1] = 0;
    write_be16(ricmp + 2, 0);
    const uint16_t csum = ipv6::ipv6_upper_checksum(tx_ip_buf_ + 8, tx_ip_buf_ + 24,
                                                    ipv6::kNextHdrIcmp6, ricmp, icmp_len);
    write_be16(ricmp + 2, csum);

    ++stats_.ipv6_local_icmp;
    send_ipv6_to_pppoe(tx_ip_buf_, reply_len);
}

void DslamNet::send_icmp6_time_exceeded_ppp(const uint8_t* orig_pkt, size_t orig_len) {
    const size_t max_quote = std::min<size_t>(orig_len, 1280u - ipv6::kIpv6HdrLen - 8u);
    const size_t quote_len = std::min<size_t>(max_quote, sizeof(tx_ip_buf_) - ipv6::kIpv6HdrLen - 8u);
    const size_t icmp_len = 8 + quote_len;
    const size_t total_len = ipv6::kIpv6HdrLen + icmp_len;
    if (total_len > peer_mru_) return;

    const ipv6::Ipv6Addr src = ipv6::make_link_local(our_iid_);
    uint8_t* out = tx_ip_buf_;
    std::memset(out, 0, ipv6::kIpv6HdrLen + 8);
    out[0] = 0x60;
    write_be16(out + 4, static_cast<uint16_t>(icmp_len));
    out[6] = ipv6::kNextHdrIcmp6;
    out[7] = 64;
    std::memcpy(out + 8, src.b, 16);
    std::memcpy(out + 24, orig_pkt + 8, 16);

    uint8_t* icmp = out + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6TimeExceeded;
    icmp[1] = 0; // Hop limit exceeded in transit
    std::memcpy(icmp + 8, orig_pkt, quote_len);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(out + 8, out + 24, ipv6::kNextHdrIcmp6, icmp, icmp_len));
    send_ipv6_to_pppoe(out, total_len);
}

void DslamNet::send_icmp6_pkt_too_big_ppp(const uint8_t* orig_pkt, size_t orig_len, uint32_t mtu) {
    const size_t max_quote = std::min<size_t>(orig_len, 1280u - ipv6::kIpv6HdrLen - 8u);
    const size_t quote_len = std::min<size_t>(max_quote, sizeof(tx_ip_buf_) - ipv6::kIpv6HdrLen - 8u);
    const size_t icmp_len = 8 + quote_len;
    const size_t total_len = ipv6::kIpv6HdrLen + icmp_len;
    if (total_len > peer_mru_) return;

    const ipv6::Ipv6Addr src = ipv6::make_link_local(our_iid_);
    uint8_t* out = tx_ip_buf_;
    std::memset(out, 0, ipv6::kIpv6HdrLen + 8);
    out[0] = 0x60;
    write_be16(out + 4, static_cast<uint16_t>(icmp_len));
    out[6] = ipv6::kNextHdrIcmp6;
    out[7] = 64;
    std::memcpy(out + 8, src.b, 16);
    std::memcpy(out + 24, orig_pkt + 8, 16);

    uint8_t* icmp = out + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6PacketTooBig;
    icmp[1] = 0;
    write_be32(icmp + 4, mtu);
    std::memcpy(icmp + 8, orig_pkt, quote_len);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(out + 8, out + 24, ipv6::kNextHdrIcmp6, icmp, icmp_len));
    send_ipv6_to_pppoe(out, total_len);
}

void DslamNet::send_icmp6_pkt_too_big_wan(const uint8_t* orig_pkt, size_t orig_len, uint32_t mtu) {
    if (!wan_tx_ipv6_fn_ || !wan_.ipv6_up || wan_.ipv6_addr.is_zero()) return;
    const size_t max_quote = std::min<size_t>(orig_len, 1280u - ipv6::kIpv6HdrLen - 8u);
    const size_t quote_len = std::min<size_t>(max_quote, sizeof(tx_ip_buf_) - ipv6::kIpv6HdrLen - 8u);
    const size_t icmp_len = 8 + quote_len;
    const size_t total_len = ipv6::kIpv6HdrLen + icmp_len;

    ipv6::Ipv6Addr orig_src{};
    std::memcpy(orig_src.b, orig_pkt + 8, 16);

    uint8_t* out = tx_ip_buf_;
    std::memset(out, 0, ipv6::kIpv6HdrLen + 8);
    out[0] = 0x60;
    write_be16(out + 4, static_cast<uint16_t>(icmp_len));
    out[6] = ipv6::kNextHdrIcmp6;
    out[7] = 64;
    std::memcpy(out + 8, wan_.ipv6_addr.b, 16);
    std::memcpy(out + 24, orig_src.b, 16);

    uint8_t* icmp = out + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6PacketTooBig;
    icmp[1] = 0;
    write_be32(icmp + 4, mtu);
    std::memcpy(icmp + 8, orig_pkt, quote_len);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(out + 8, out + 24, ipv6::kNextHdrIcmp6, icmp, icmp_len));

    const ipv6::Ipv6Addr next_hop =
        (!wan_.ipv6_prefix.is_zero() && orig_src.same_prefix64(wan_.ipv6_prefix)) ? orig_src : wan_.ipv6_gateway;
    wan_tx_ipv6_fn_(out, total_len, next_hop, wan_ipv6_user_);
}

void DslamNet::update_ndp_mcast_filter(const ipv6::Ipv6Addr& addr, bool add) {
    if (!wan_mcast_fn_) return;
    if (!add) {
        // Keep multicast filter active if another NDP proxy entry or Master's own Wlan0 address
        // shares the same low 24 bits.
        auto same_low24 = [&](const ipv6::Ipv6Addr& o) {
            return o.b[13] == addr.b[13] && o.b[14] == addr.b[14] && o.b[15] == addr.b[15];
        };
        if (!wan_.ipv6_addr.is_zero() && same_low24(wan_.ipv6_addr)) return;
        if (!wan_.ipv6_ll.is_zero() && same_low24(wan_.ipv6_ll)) return;
        for (const auto& e : ndp_proxy_) {
            if (e.used && same_low24(e.addr)) return;
        }
    }
    const ipv6::Ipv6Addr sn = ipv6::make_solicited_node_mcast(addr);
    uint8_t mac[6];
    ipv6::make_mcast_mac(sn, mac);
    wan_mcast_fn_(mac, add, wan_ipv6_user_);
}

void DslamNet::flush_ndp_proxy() {
    for (auto& e : ndp_proxy_) {
        if (e.used) {
            const ipv6::Ipv6Addr old = e.addr;
            e = NdpProxyEntry{};
            update_ndp_mcast_filter(old, false);
        }
    }
}

NdpProxyEntry* DslamNet::register_ndp_proxy(const ipv6::Ipv6Addr& addr, uint64_t now_us) {
    if (addr.is_zero() || addr.is_multicast() || addr.is_link_local()) return nullptr;
    if (wan_.ipv6_prefix.is_zero() || !addr.same_prefix64(wan_.ipv6_prefix)) return nullptr;
    if (addr == wan_.ipv6_addr || addr == wan_.ipv6_ll) return nullptr;

    NdpProxyEntry* free_slot = nullptr;
    NdpProxyEntry* oldest = &ndp_proxy_[0];
    for (size_t i = 0; i < kMaxNdpProxyEntries; ++i) {
        NdpProxyEntry& e = ndp_proxy_[i];
        if (e.used) {
            if (e.addr == addr) {
                e.last_seen_us = now_us;
                return &e;
            }
            if (e.last_seen_us < oldest->last_seen_us) oldest = &e;
        } else if (!free_slot) {
            free_slot = &e;
        }
    }

    NdpProxyEntry* slot = free_slot ? free_slot : oldest;
    if (slot->used) {
        const ipv6::Ipv6Addr evicted = slot->addr;
        *slot = NdpProxyEntry{};
        update_ndp_mcast_filter(evicted, false);
    }
    slot->used = true;
    slot->addr = addr;
    slot->last_seen_us = now_us;
    update_ndp_mcast_filter(addr, true);
    return slot;
}

NdpProxyEntry* DslamNet::find_ndp_proxy(const ipv6::Ipv6Addr& addr, uint64_t now_us) {
    for (size_t i = 0; i < kMaxNdpProxyEntries; ++i) {
        NdpProxyEntry& e = ndp_proxy_[i];
        if (!e.used) continue;
        if (now_us >= e.last_seen_us && (now_us - e.last_seen_us) > kNdpProxyTimeoutUs) {
            const ipv6::Ipv6Addr old = e.addr;
            e.used = false;
            update_ndp_mcast_filter(old, false);
            continue;
        }
        if (e.addr == addr) return &e;
    }
    return nullptr;
}

const NdpProxyEntry* DslamNet::find_ndp_proxy_const(const ipv6::Ipv6Addr& addr) const {
    for (size_t i = 0; i < kMaxNdpProxyEntries; ++i) {
        if (ndp_proxy_[i].used && ndp_proxy_[i].addr == addr) return &ndp_proxy_[i];
    }
    return nullptr;
}

void DslamNet::send_proxy_na_wan(const ipv6::Ipv6Addr& target, const ipv6::Ipv6Addr& ns_src) {
    if (!wan_tx_ipv6_fn_) return;
    const ipv6::Ipv6Addr src = !wan_.ipv6_ll.is_zero() ? wan_.ipv6_ll : wan_.ipv6_addr;
    if (src.is_zero()) return;
    const bool solicited = !ns_src.is_zero();
    const ipv6::Ipv6Addr dst = solicited ? ns_src : ipv6::kAllNodesLinkLocal;

    uint8_t na[ipv6::kIpv6HdrLen + 32];
    std::memset(na, 0, sizeof(na));
    na[0] = 0x60;
    write_be16(na + 4, 32);
    na[6] = ipv6::kNextHdrIcmp6;
    na[7] = 255; // Hop Limit MUST be 255
    std::memcpy(na + 8, src.b, 16);
    std::memcpy(na + 24, dst.b, 16);

    uint8_t* icmp = na + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6NeighborAdvert;
    icmp[1] = 0;
    // Flags: Router=1 (0x80), Solicited=1 if unicast NS (0x40), Override=1 (0x20)
    icmp[4] = solicited ? 0xE0u : 0xA0u;
    std::memcpy(icmp + 8, target.b, 16);
    // Option Type 2: Target Link-Layer Address (Master Wlan0 MAC)
    icmp[24] = 2;
    icmp[25] = 1;
    std::memcpy(icmp + 26, wan_.wan_mac, 6);
    write_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, dst.b, ipv6::kNextHdrIcmp6, icmp, 32));

    if (wan_tx_ipv6_fn_(na, sizeof(na), dst, wan_ipv6_user_)) {
        ++stats_.ndp_na_tx;
    }
}

bool DslamNet::is_nat66_expired(const Nat66Entry& e, uint64_t now_us) const {
    if (!e.used) return true;
    uint64_t timeout = kNaptUdpTimeoutUs;
    if (e.next_hdr == ipv6::kNextHdrTcp) {
        timeout = (e.tcp_state == 1) ? kNaptTcpEstTimeoutUs : kNaptTcpInitTimeoutUs;
    } else if (e.next_hdr == ipv6::kNextHdrIcmp6) {
        timeout = kNaptIcmpTimeoutUs;
    }
    return (now_us >= e.last_used_us) && ((now_us - e.last_used_us) > timeout);
}

uint16_t DslamNet::alloc_nat66_port(uint8_t next_hdr) {
    const uint16_t span = static_cast<uint16_t>(kNaptPortMax - kNaptPortMin + 1);
    for (uint16_t attempt = 0; attempt < span; ++attempt) {
        const uint16_t cand = next_nat66_port_++;
        if (next_nat66_port_ > kNaptPortMax || next_nat66_port_ < kNaptPortMin) {
            next_nat66_port_ = kNaptPortMin;
        }
        bool clash = false;
        for (size_t i = 0; i < kMaxNat66Entries; ++i) {
            if (nat66_[i].used && nat66_[i].next_hdr == next_hdr && nat66_[i].mapped_port == cand) {
                clash = true;
                break;
            }
        }
        if (!clash) return cand;
    }
    return 0;
}

Nat66Entry* DslamNet::find_or_alloc_nat66_out(uint8_t next_hdr, const ipv6::Ipv6Addr& inner_ip, uint16_t inner_port,
                                              const ipv6::Ipv6Addr& remote_ip, uint16_t remote_port, uint64_t now_us) {
    Nat66Entry* free_slot = nullptr;
    Nat66Entry* oldest = &nat66_[0];

    for (size_t i = 0; i < kMaxNat66Entries; ++i) {
        Nat66Entry& e = nat66_[i];
        if (e.used && is_nat66_expired(e, now_us)) e.used = false;
        if (e.used) {
            if (e.next_hdr == next_hdr && e.inner_ip == inner_ip && e.inner_port == inner_port &&
                (next_hdr == ipv6::kNextHdrUdp || (e.remote_ip == remote_ip && e.remote_port == remote_port))) {
                e.last_used_us = now_us;
                return &e;
            }
            if (e.last_used_us < oldest->last_used_us) oldest = &e;
        } else if (!free_slot) {
            free_slot = &e;
        }
    }

    Nat66Entry* slot = free_slot ? free_slot : oldest;
    const uint16_t mport = alloc_nat66_port(next_hdr);
    if (mport == 0) return nullptr;

    *slot = Nat66Entry{};
    slot->used = true;
    slot->next_hdr = next_hdr;
    slot->inner_ip = inner_ip;
    slot->inner_port = inner_port;
    slot->remote_ip = remote_ip;
    slot->remote_port = remote_port;
    slot->mapped_port = mport;
    slot->last_used_us = now_us;
    return slot;
}

Nat66Entry* DslamNet::find_nat66_in(uint8_t next_hdr, uint16_t mapped_port,
                                    const ipv6::Ipv6Addr& remote_ip, uint16_t remote_port, uint64_t now_us) {
    for (size_t i = 0; i < kMaxNat66Entries; ++i) {
        Nat66Entry& e = nat66_[i];
        if (!e.used) continue;
        if (is_nat66_expired(e, now_us)) {
            e.used = false;
            continue;
        }
        if (e.next_hdr != next_hdr || e.mapped_port != mapped_port) continue;
        if (next_hdr == ipv6::kNextHdrTcp) {
            if (e.remote_ip != remote_ip || e.remote_port != remote_port) continue;
        } else if (next_hdr == ipv6::kNextHdrIcmp6) {
            if (e.remote_ip != remote_ip) continue;
        }
        e.last_used_us = now_us;
        return &e;
    }
    return nullptr;
}

void DslamNet::handle_ppp_ipv6(const uint8_t* pkt, size_t len, uint64_t now_us) {
    if (len < ipv6::kIpv6HdrLen) return;
    if ((pkt[0] >> 4) != 6) return;
    const uint16_t plen = read_be16(pkt + 4);
    const size_t total_len = ipv6::kIpv6HdrLen + plen;
    if (total_len > len || total_len > sizeof(tx_ip_buf_)) return;

    ++stats_.ppp_ipv6_rx;

    const uint8_t next_hdr = pkt[6];
    const uint8_t hop_limit = pkt[7];
    ipv6::Ipv6Addr src{}, dst{};
    std::memcpy(src.b, pkt + 8, 16);
    std::memcpy(dst.b, pkt + 24, 16);

    const ipv6::Ipv6Addr our_ll = ipv6::make_link_local(our_iid_);
    const ipv6::Ipv6Addr ula_local = ipv6::make_prefix64_host1(
        cfg_.ipv6_ula_prefix.is_zero() ? ipv6::kDefaultUlaPrefix : cfg_.ipv6_ula_prefix);

    // 1. ICMPv6 Router Solicitation (Type 133) -> reply with RA on PPP.
    if (next_hdr == ipv6::kNextHdrIcmp6 && plen >= 8) {
        const uint8_t itype = pkt[ipv6::kIpv6HdrLen];
        if (itype == ipv6::kIcmp6RouterSolicit) {
            ++stats_.rs_rx;
            const ipv6::Ipv6Addr ra_dst = src.is_zero() ? ipv6::kAllNodesLinkLocal : src;
            send_ppp_ra(ra_dst, now_us);
            return;
        }
    }

    // 2. DHCPv6 Server on PPP (UDP dst port 547, to ff02::1:2 or our link-local).
    if (next_hdr == ipv6::kNextHdrUdp && plen >= 12) {
        const uint16_t dport = read_be16(pkt + ipv6::kIpv6HdrLen + 2);
        if (dport == ipv6::kDhcp6ServerPort &&
            (dst == ipv6::kAllDhcpRelayServers || dst == our_ll)) {
            handle_ppp_dhcp6(pkt, total_len, now_us);
            return;
        }
    }

    // 3. Local ICMPv6 delivery (to Master's PPP link-local, Master's Wlan0 IPv6, or ULA ::1).
    const bool is_local = (dst == our_ll) ||
                          (!wan_.ipv6_addr.is_zero() && dst == wan_.ipv6_addr) ||
                          (cfg_.ipv6_mode != ipv6::Ipv6Mode::NdpProxy && dst == ula_local);
    if (is_local) {
        if (next_hdr == ipv6::kNextHdrIcmp6) {
            handle_local_ipv6_icmp(pkt, total_len, now_us);
        }
        return;
    }

    // Do not forward link-local, multicast, loopback, or unspecified destinations.
    if (dst.is_zero() || dst.is_multicast() || dst.is_link_local() || dst.is_loopback() ||
        src.is_zero() || src.is_multicast() || src.is_link_local()) {
        ++stats_.ipv6_drops;
        return;
    }

    // UlaOnly mode does not forward to WAN.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::UlaOnly) {
        ++stats_.ipv6_drops;
        return;
    }

    if (!wan_.ipv6_up || wan_.ipv6_gateway.is_zero() || !wan_tx_ipv6_fn_) {
        ++stats_.ipv6_drops;
        return;
    }

    if (hop_limit <= 1) {
        send_icmp6_time_exceeded_ppp(pkt, total_len);
        return;
    }

    if (total_len > 1500) {
        send_icmp6_pkt_too_big_ppp(pkt, total_len, 1500);
        ++stats_.ipv6_drops;
        return;
    }

    std::memcpy(tx_ip_buf_, pkt, total_len);
    tx_ip_buf_[7] = static_cast<uint8_t>(hop_limit - 1);

    const uint16_t mru_mss = (peer_mru_ > 80) ? static_cast<uint16_t>(peer_mru_ - 80) : 536;
    const uint16_t max_mss = std::min<uint16_t>(mru_mss, 1024);
    if (next_hdr == ipv6::kNextHdrTcp) {
        if (ipv6::ipv6_clamp_tcp_mss(tx_ip_buf_, total_len, max_mss)) {
            ++stats_.mss_clamped;
        }
    }

    const ipv6::Ipv6Addr next_hop =
        (!wan_.ipv6_prefix.is_zero() && dst.same_prefix64(wan_.ipv6_prefix)) ? dst : wan_.ipv6_gateway;

    // 4a. NDP Proxy mode: register downstream global source IPv6 and forward natively.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::NdpProxy) {
        if (wan_.ipv6_prefix.is_zero() || !src.same_prefix64(wan_.ipv6_prefix) || src == wan_.ipv6_addr) {
            ++stats_.ipv6_drops;
            return;
        }
        NdpProxyEntry* pe = register_ndp_proxy(src, now_us);
        if (!pe) {
            ++stats_.ipv6_drops;
            return;
        }
        if (wan_tx_ipv6_fn_(tx_ip_buf_, total_len, next_hop, wan_ipv6_user_)) {
            ++pe->pkts_out;
            ++stats_.ipv6_fwd_out;
        } else {
            ++stats_.ipv6_drops;
        }
        return;
    }

    // 4b. NAT66 mode: masquerade downstream ULA packet onto Master's Wlan0 global IPv6.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::Nat66) {
        if (wan_.ipv6_addr.is_zero()) {
            ++stats_.ipv6_drops;
            return;
        }
        Nat66Entry* entry = nullptr;
        if (next_hdr == ipv6::kNextHdrTcp) {
            if (plen < 20) { ++stats_.ipv6_drops; return; }
            uint8_t* tcp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            const uint16_t sport = read_be16(tcp);
            const uint16_t dport = read_be16(tcp + 2);
            entry = find_or_alloc_nat66_out(next_hdr, src, sport, dst, dport, now_us);
            if (!entry) { ++stats_.ipv6_drops; return; }
            const uint8_t flags = tcp[13];
            if (flags & 0x05u) entry->tcp_state = 2;
            else if ((flags & 0x10u) && !(flags & 0x02u)) entry->tcp_state = 1;

            std::memcpy(tx_ip_buf_ + 8, wan_.ipv6_addr.b, 16);
            write_be16(tcp, entry->mapped_port);
            uint16_t csum = read_be16(tcp + 16);
            csum = ipv6::ipv6_csum_update_addr(csum, src.b, wan_.ipv6_addr.b);
            csum = ipv6::ipv6_csum_update_u16(csum, sport, entry->mapped_port);
            write_be16(tcp + 16, csum);
        } else if (next_hdr == ipv6::kNextHdrUdp) {
            if (plen < 8) { ++stats_.ipv6_drops; return; }
            uint8_t* udp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            const uint16_t sport = read_be16(udp);
            const uint16_t dport = read_be16(udp + 2);
            entry = find_or_alloc_nat66_out(next_hdr, src, sport, dst, dport, now_us);
            if (!entry) { ++stats_.ipv6_drops; return; }

            std::memcpy(tx_ip_buf_ + 8, wan_.ipv6_addr.b, 16);
            write_be16(udp, entry->mapped_port);
            uint16_t csum = read_be16(udp + 6);
            csum = ipv6::ipv6_csum_update_addr(csum, src.b, wan_.ipv6_addr.b);
            csum = ipv6::ipv6_csum_update_u16(csum, sport, entry->mapped_port);
            if (csum == 0) csum = 0xFFFFu;
            write_be16(udp + 6, csum);
        } else if (next_hdr == ipv6::kNextHdrIcmp6) {
            if (plen < 8) { ++stats_.ipv6_drops; return; }
            uint8_t* icmp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            if (icmp[0] != ipv6::kIcmp6EchoRequest) { ++stats_.ipv6_drops; return; }
            const uint16_t icmp_id = read_be16(icmp + 4);
            entry = find_or_alloc_nat66_out(next_hdr, src, icmp_id, dst, 0, now_us);
            if (!entry) { ++stats_.ipv6_drops; return; }

            std::memcpy(tx_ip_buf_ + 8, wan_.ipv6_addr.b, 16);
            write_be16(icmp + 4, entry->mapped_port);
            uint16_t csum = read_be16(icmp + 2);
            csum = ipv6::ipv6_csum_update_addr(csum, src.b, wan_.ipv6_addr.b);
            csum = ipv6::ipv6_csum_update_u16(csum, icmp_id, entry->mapped_port);
            write_be16(icmp + 2, csum);
        } else {
            ++stats_.ipv6_drops;
            return;
        }

        if (wan_tx_ipv6_fn_(tx_ip_buf_, total_len, next_hop, wan_ipv6_user_)) {
            ++entry->pkts_out;
            ++stats_.ipv6_fwd_out;
        } else {
            ++stats_.ipv6_drops;
        }
    }
}

bool DslamNet::on_wan_rx_ipv6(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us) {
    if (!ipv6cp_our_acked_ || !ipv6cp_peer_acked_ || cfg_.ipv6_mode == ipv6::Ipv6Mode::Disabled) {
        return false;
    }
    if (!ipv6_pkt || len < ipv6::kIpv6HdrLen) return false;
    if ((ipv6_pkt[0] >> 4) != 6) return false;
    const uint16_t plen = read_be16(ipv6_pkt + 4);
    const size_t total_len = ipv6::kIpv6HdrLen + plen;
    if (total_len > len || total_len > sizeof(tx_ip_buf_)) return false;

    const uint8_t next_hdr = ipv6_pkt[6];
    const uint8_t hop_limit = ipv6_pkt[7];
    ipv6::Ipv6Addr src{}, dst{};
    std::memcpy(src.b, ipv6_pkt + 8, 16);
    std::memcpy(dst.b, ipv6_pkt + 24, 16);

    // 1. NDP Proxy: intercept Neighbor Solicitations for learned downstream hosts on Wlan0.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::NdpProxy &&
        next_hdr == ipv6::kNextHdrIcmp6 && plen >= 24 &&
        ipv6_pkt[ipv6::kIpv6HdrLen] == ipv6::kIcmp6NeighborSolicit) {
        ipv6::Ipv6Addr target{};
        std::memcpy(target.b, ipv6_pkt + ipv6::kIpv6HdrLen + 8, 16);
        if (target != wan_.ipv6_addr && target != wan_.ipv6_ll) {
            NdpProxyEntry* pe = find_ndp_proxy(target, now_us);
            if (pe) {
                ++pe->ns_proxied;
                ++stats_.ndp_ns_proxied;
                send_proxy_na_wan(target, src);
                return true;
            }
        }
        return false;
    }

    // 2. NDP Proxy: forward unicast IPv6 packets destined to learned downstream hosts.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::NdpProxy) {
        if (dst == wan_.ipv6_addr || dst.is_multicast() || dst.is_link_local()) return false;
        NdpProxyEntry* pe = find_ndp_proxy(dst, now_us);
        if (!pe) return false;

        if (hop_limit <= 1) {
            ++stats_.ipv6_drops;
            return true;
        }
        if (total_len > peer_mru_) {
            send_icmp6_pkt_too_big_wan(ipv6_pkt, total_len, peer_mru_);
            ++stats_.ipv6_drops;
            return true;
        }

        std::memcpy(tx_ip_buf_, ipv6_pkt, total_len);
        tx_ip_buf_[7] = static_cast<uint8_t>(hop_limit - 1);
        if (next_hdr == ipv6::kNextHdrTcp) {
            const uint16_t mru_mss = (peer_mru_ > 80) ? static_cast<uint16_t>(peer_mru_ - 80) : 536;
            const uint16_t max_mss = std::min<uint16_t>(mru_mss, 1024);
            if (ipv6::ipv6_clamp_tcp_mss(tx_ip_buf_, total_len, max_mss)) {
                ++stats_.mss_clamped;
            }
        }
        if (send_ipv6_to_pppoe(tx_ip_buf_, total_len)) {
            ++pe->pkts_in;
            ++stats_.ipv6_fwd_in;
        } else {
            ++stats_.ipv6_drops;
        }
        return true;
    }

    // 3. NAT66: reverse-translate return traffic addressed to Master's Wlan0 global IPv6.
    if (cfg_.ipv6_mode == ipv6::Ipv6Mode::Nat66 && !wan_.ipv6_addr.is_zero() && dst == wan_.ipv6_addr) {
        Nat66Entry* entry = nullptr;
        bool is_icmp_err = false;
        if (next_hdr == ipv6::kNextHdrTcp) {
            if (plen < 20) return false;
            const uint8_t* tcp = ipv6_pkt + ipv6::kIpv6HdrLen;
            entry = find_nat66_in(next_hdr, read_be16(tcp + 2), src, read_be16(tcp), now_us);
        } else if (next_hdr == ipv6::kNextHdrUdp) {
            if (plen < 8) return false;
            const uint8_t* udp = ipv6_pkt + ipv6::kIpv6HdrLen;
            entry = find_nat66_in(next_hdr, read_be16(udp + 2), src, read_be16(udp), now_us);
        } else if (next_hdr == ipv6::kNextHdrIcmp6) {
            if (plen < 8) return false;
            const uint8_t* icmp = ipv6_pkt + ipv6::kIpv6HdrLen;
            if (icmp[0] == ipv6::kIcmp6EchoReply) {
                entry = find_nat66_in(next_hdr, read_be16(icmp + 4), src, 0, now_us);
            } else if (icmp[0] == ipv6::kIcmp6DestUnreach ||
                       icmp[0] == ipv6::kIcmp6PacketTooBig ||
                       icmp[0] == ipv6::kIcmp6TimeExceeded) {
                if (plen >= 8 + ipv6::kIpv6HdrLen + 8) {
                    const uint8_t* emb = icmp + 8;
                    if ((emb[0] >> 4) == 6) {
                        ipv6::Ipv6Addr esrc{}, edst{};
                        std::memcpy(esrc.b, emb + 8, 16);
                        std::memcpy(edst.b, emb + 24, 16);
                        if (esrc == wan_.ipv6_addr) {
                            const uint8_t enh = emb[6];
                            const uint8_t* el4 = emb + ipv6::kIpv6HdrLen;
                            if (enh == ipv6::kNextHdrTcp || enh == ipv6::kNextHdrUdp) {
                                entry = find_nat66_in(enh, read_be16(el4), edst, read_be16(el4 + 2), now_us);
                            } else if (enh == ipv6::kNextHdrIcmp6 && el4[0] == ipv6::kIcmp6EchoRequest) {
                                entry = find_nat66_in(enh, read_be16(el4 + 4), edst, 0, now_us);
                            }
                            if (entry) is_icmp_err = true;
                        }
                    }
                }
            }
        }
        if (!entry) return false;

        if (hop_limit <= 1) {
            ++stats_.ipv6_drops;
            return true;
        }
        if (total_len > peer_mru_) {
            send_icmp6_pkt_too_big_wan(ipv6_pkt, total_len, peer_mru_);
            ++stats_.ipv6_drops;
            return true;
        }

        std::memcpy(tx_ip_buf_, ipv6_pkt, total_len);
        tx_ip_buf_[7] = static_cast<uint8_t>(hop_limit - 1);
        std::memcpy(tx_ip_buf_ + 24, entry->inner_ip.b, 16);

        if (next_hdr == ipv6::kNextHdrTcp) {
            uint8_t* tcp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            const uint8_t flags = tcp[13];
            if (flags & 0x05u) entry->tcp_state = 2;
            else if ((flags & 0x12u) == 0x12u) entry->tcp_state = 1;

            const uint16_t mru_mss = (peer_mru_ > 80) ? static_cast<uint16_t>(peer_mru_ - 80) : 536;
            const uint16_t max_mss = std::min<uint16_t>(mru_mss, 1024);
            if (ipv6::ipv6_clamp_tcp_mss(tx_ip_buf_, total_len, max_mss)) {
                ++stats_.mss_clamped;
            }
            write_be16(tcp + 2, entry->inner_port);
            uint16_t csum = read_be16(tcp + 16);
            csum = ipv6::ipv6_csum_update_addr(csum, wan_.ipv6_addr.b, entry->inner_ip.b);
            csum = ipv6::ipv6_csum_update_u16(csum, entry->mapped_port, entry->inner_port);
            write_be16(tcp + 16, csum);
        } else if (next_hdr == ipv6::kNextHdrUdp) {
            uint8_t* udp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            write_be16(udp + 2, entry->inner_port);
            uint16_t csum = read_be16(udp + 6);
            csum = ipv6::ipv6_csum_update_addr(csum, wan_.ipv6_addr.b, entry->inner_ip.b);
            csum = ipv6::ipv6_csum_update_u16(csum, entry->mapped_port, entry->inner_port);
            if (csum == 0) csum = 0xFFFFu;
            write_be16(udp + 6, csum);
        } else if (next_hdr == ipv6::kNextHdrIcmp6 && !is_icmp_err) {
            uint8_t* icmp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            write_be16(icmp + 4, entry->inner_port);
            uint16_t csum = read_be16(icmp + 2);
            csum = ipv6::ipv6_csum_update_addr(csum, wan_.ipv6_addr.b, entry->inner_ip.b);
            csum = ipv6::ipv6_csum_update_u16(csum, entry->mapped_port, entry->inner_port);
            write_be16(icmp + 2, csum);
        } else if (is_icmp_err) {
            uint8_t* icmp = tx_ip_buf_ + ipv6::kIpv6HdrLen;
            uint8_t* emb = icmp + 8;
            uint8_t* el4 = emb + ipv6::kIpv6HdrLen;
            std::memcpy(emb + 8, entry->inner_ip.b, 16);
            if (entry->next_hdr == ipv6::kNextHdrTcp || entry->next_hdr == ipv6::kNextHdrUdp) {
                write_be16(el4, entry->inner_port);
            } else if (entry->next_hdr == ipv6::kNextHdrIcmp6) {
                write_be16(el4 + 4, entry->inner_port);
            }
            write_be16(icmp + 2, 0);
            write_be16(icmp + 2, ipv6::ipv6_upper_checksum(tx_ip_buf_ + 8, tx_ip_buf_ + 24,
                                                           ipv6::kNextHdrIcmp6, icmp, plen));
        }

        if (send_ipv6_to_pppoe(tx_ip_buf_, total_len)) {
            ++entry->pkts_in;
            ++stats_.ipv6_fwd_in;
        } else {
            ++stats_.ipv6_drops;
        }
        return true;
    }

    return false;
}

DslamStats DslamNet::stats(uint64_t now_us) const {
    DslamStats out = stats_;
    out.ppp_state = ppp_state_;
    out.ipcp_up = (ipcp_our_acked_ && ipcp_peer_acked_);
    out.ipv6cp_up = (ipv6cp_our_acked_ && ipv6cp_peer_acked_);
    out.ipv6_mode = cfg_.ipv6_mode;
    std::memcpy(out.our_iid, our_iid_, 8);
    std::memcpy(out.peer_iid, peer_iid_, 8);
    bool is_glob = false;
    out.delegated_prefix = active_delegated_prefix(&is_glob);
    out.delegated_is_global = is_glob;
    effective_ipv6_dns(out.ipv6_dns1, out.ipv6_dns2);
    out.active_encap = active_encap_;
    out.auth_proto = auth_proto_;
    out.session_id = session_id_;
    out.peer_mru = peer_mru_;
    std::memcpy(out.peer_mac, peer_mac_, 6);
    std::memcpy(out.peer_user, peer_user_, sizeof(out.peer_user));
    if (ppp_state_ == PppState::Up && now_us >= session_up_us_) {
        out.session_uptime_sec = static_cast<uint32_t>((now_us - session_up_us_) / 1000000ULL);
    } else {
        out.session_uptime_sec = 0;
    }
    uint32_t active = 0;
    for (size_t i = 0; i < kMaxNaptEntries; ++i) {
        if (napt_[i].used && !is_napt_expired(napt_[i], now_us)) ++active;
    }
    out.napt_active = active;
    uint32_t ndp_act = 0;
    for (size_t i = 0; i < kMaxNdpProxyEntries; ++i) {
        if (ndp_proxy_[i].used && (now_us < ndp_proxy_[i].last_seen_us ||
                                   (now_us - ndp_proxy_[i].last_seen_us) <= kNdpProxyTimeoutUs)) {
            ++ndp_act;
        }
    }
    out.ndp_proxy_active = ndp_act;
    uint32_t n66_act = 0;
    for (size_t i = 0; i < kMaxNat66Entries; ++i) {
        if (nat66_[i].used && !is_nat66_expired(nat66_[i], now_us)) ++n66_act;
    }
    out.nat66_active = n66_act;
    return out;
}

} // namespace spldsl::dslam

#include "spldsl/ipv6_util.hpp"

#include <cstdio>

namespace spldsl::ipv6 {

namespace {

inline uint16_t rd_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline void wr_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

} // namespace

void format_ipv6(const Ipv6Addr& addr, char* out, size_t out_len) {
    if (!out || out_len == 0) return;

    uint16_t w[8];
    for (int i = 0; i < 8; ++i) {
        w[i] = rd_be16(addr.b + i * 2);
    }

    // RFC 5952: find longest run of >= 2 consecutive zero hextets.
    int best_start = -1;
    int best_len = 0;
    int cur_start = -1;
    int cur_len = 0;
    for (int i = 0; i < 8; ++i) {
        if (w[i] == 0) {
            if (cur_start < 0) cur_start = i;
            ++cur_len;
            if (cur_len > best_len) {
                best_start = cur_start;
                best_len = cur_len;
            }
        } else {
            cur_start = -1;
            cur_len = 0;
        }
    }
    if (best_len < 2) {
        best_start = -1;
        best_len = 0;
    }

    size_t pos = 0;
    auto append = [&](const char* s) {
        while (*s && pos + 1 < out_len) {
            out[pos++] = *s++;
        }
        out[pos] = '\0';
    };

    for (int i = 0; i < 8; ++i) {
        if (i == best_start) {
            append("::");
            i += best_len - 1;
            continue;
        }
        if (i > 0 && !(best_start >= 0 && i == best_start + best_len)) {
            append(":");
        }
        char hex[8];
        std::snprintf(hex, sizeof(hex), "%x", static_cast<unsigned>(w[i]));
        append(hex);
    }
    if (pos == 0 && out_len > 0) {
        out[0] = '\0';
    }
}

bool parse_ipv6(const char* str, Ipv6Addr& out) {
    if (!str || !*str) return false;

    uint16_t head[8] = {};
    uint16_t tail[8] = {};
    int head_n = 0;
    int tail_n = 0;
    bool seen_dcolon = false;

    const char* p = str;
    if (p[0] == ':') {
        if (p[1] != ':') return false; // single leading ':' is invalid
        seen_dcolon = true;
        p += 2;
        if (*p == '\0') {
            out = Ipv6Addr{};
            return true;
        }
    }

    while (*p != '\0') {
        if (*p == ':') return false; // unexpected ':'
        uint32_t val = 0;
        int digits = 0;
        while (true) {
            int hv = hex_val(*p);
            if (hv < 0) break;
            if (++digits > 4) return false;
            val = (val << 4) | static_cast<uint32_t>(hv);
            ++p;
        }
        if (digits == 0) return false;

        if (!seen_dcolon) {
            if (head_n >= 8) return false;
            head[head_n++] = static_cast<uint16_t>(val);
        } else {
            if (tail_n >= 8) return false;
            tail[tail_n++] = static_cast<uint16_t>(val);
        }

        if (*p == '\0') break;
        if (*p != ':') return false;
        ++p;
        if (*p == ':') {
            if (seen_dcolon) return false; // multiple "::"
            seen_dcolon = true;
            ++p;
            if (*p == '\0') break;
        } else if (*p == '\0') {
            return false; // trailing single ':'
        }
    }

    if (!seen_dcolon) {
        if (head_n != 8) return false;
        for (int i = 0; i < 8; ++i) wr_be16(out.b + i * 2, head[i]);
        return true;
    }

    if (head_n + tail_n > 7) return false; // "::" must represent at least one 16-bit group
    out = Ipv6Addr{};
    for (int i = 0; i < head_n; ++i) {
        wr_be16(out.b + i * 2, head[i]);
    }
    const int tail_start = 8 - tail_n;
    for (int i = 0; i < tail_n; ++i) {
        wr_be16(out.b + (tail_start + i) * 2, tail[i]);
    }
    return true;
}

bool parse_ipv6_prefix64(const char* str, Ipv6Addr& out_prefix) {
    if (!str || !*str) return false;
    const char* slash = std::strchr(str, '/');
    if (!slash) return false;
    if (std::strcmp(slash, "/64") != 0) return false;

    const size_t addr_len = static_cast<size_t>(slash - str);
    if (addr_len == 0 || addr_len >= 48) return false;
    char addr_buf[48];
    std::memcpy(addr_buf, str, addr_len);
    addr_buf[addr_len] = '\0';

    Ipv6Addr addr{};
    if (!parse_ipv6(addr_buf, addr)) return false;
    if (!addr.has_zero_iid()) return false;
    if (addr.is_zero() || addr.is_multicast() || addr.is_link_local()) return false;
    out_prefix = addr;
    return true;
}

void make_eui64_iid(const uint8_t mac[6], uint8_t out_iid[8]) {
    out_iid[0] = static_cast<uint8_t>(mac[0] ^ 0x02u);
    out_iid[1] = mac[1];
    out_iid[2] = mac[2];
    out_iid[3] = 0xFFu;
    out_iid[4] = 0xFEu;
    out_iid[5] = mac[3];
    out_iid[6] = mac[4];
    out_iid[7] = mac[5];
}

Ipv6Addr make_link_local(const uint8_t iid[8]) {
    Ipv6Addr a{};
    a.b[0] = 0xFEu;
    a.b[1] = 0x80u;
    std::memcpy(a.b + 8, iid, 8);
    return a;
}

Ipv6Addr make_prefix64_addr(const Ipv6Addr& prefix, const uint8_t iid[8]) {
    Ipv6Addr a{};
    std::memcpy(a.b, prefix.b, 8);
    std::memcpy(a.b + 8, iid, 8);
    return a;
}

Ipv6Addr make_prefix64_host1(const Ipv6Addr& prefix) {
    Ipv6Addr a{};
    std::memcpy(a.b, prefix.b, 8);
    a.b[15] = 0x01u;
    return a;
}

Ipv6Addr make_solicited_node_mcast(const Ipv6Addr& target) {
    Ipv6Addr m{};
    m.b[0] = 0xFFu;
    m.b[1] = 0x02u;
    m.b[11] = 0x01u;
    m.b[12] = 0xFFu;
    m.b[13] = target.b[13];
    m.b[14] = target.b[14];
    m.b[15] = target.b[15];
    return m;
}

void make_mcast_mac(const Ipv6Addr& mcast, uint8_t out_mac[6]) {
    out_mac[0] = 0x33u;
    out_mac[1] = 0x33u;
    out_mac[2] = mcast.b[12];
    out_mac[3] = mcast.b[13];
    out_mac[4] = mcast.b[14];
    out_mac[5] = mcast.b[15];
}

uint16_t ipv6_upper_checksum(const uint8_t src[16], const uint8_t dst[16],
                             uint8_t next_hdr, const uint8_t* payload, size_t payload_len) {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i += 2) {
        sum += rd_be16(src + i);
        sum += rd_be16(dst + i);
    }
    const uint32_t ulen = static_cast<uint32_t>(payload_len);
    sum += (ulen >> 16) & 0xFFFFu;
    sum += ulen & 0xFFFFu;
    sum += static_cast<uint32_t>(next_hdr);

    size_t i = 0;
    while (i + 1 < payload_len) {
        sum += rd_be16(payload + i);
        i += 2;
    }
    if (i < payload_len) {
        sum += static_cast<uint32_t>(payload[i]) << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFFu) + (sum >> 16);
    }
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t ipv6_csum_update_u16(uint16_t old_csum, uint16_t old_val, uint16_t new_val) {
    uint32_t sum = static_cast<uint32_t>(~old_csum & 0xFFFFu) +
                   static_cast<uint32_t>(~old_val & 0xFFFFu) +
                   static_cast<uint32_t>(new_val);
    sum = (sum & 0xFFFFu) + (sum >> 16);
    sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

uint16_t ipv6_csum_update_addr(uint16_t old_csum, const uint8_t old_addr[16], const uint8_t new_addr[16]) {
    uint16_t c = old_csum;
    for (int i = 0; i < 16; i += 2) {
        const uint16_t ov = rd_be16(old_addr + i);
        const uint16_t nv = rd_be16(new_addr + i);
        if (ov != nv) {
            c = ipv6_csum_update_u16(c, ov, nv);
        }
    }
    return c;
}

bool ipv6_clamp_tcp_mss(uint8_t* ipv6_pkt, size_t len, uint16_t max_mss) {
    if (!ipv6_pkt || len < kIpv6HdrLen + 20) return false;
    if ((ipv6_pkt[0] >> 4) != 6) return false;
    if (ipv6_pkt[6] != kNextHdrTcp) return false;
    uint8_t* tcp = ipv6_pkt + kIpv6HdrLen;
    const size_t tcp_len = len - kIpv6HdrLen;
    const size_t doff = static_cast<size_t>((tcp[12] >> 4) & 0x0Fu) * 4u;
    if (doff < 24 || doff > tcp_len) return false;
    if ((tcp[13] & 0x02u) == 0) return false; // SYN not set

    size_t pos = 20;
    while (pos < doff) {
        const uint8_t kind = tcp[pos];
        if (kind == 0) break; // EOL
        if (kind == 1) {
            ++pos; // NOP
            continue;
        }
        if (pos + 2 > doff) break;
        const uint8_t olen = tcp[pos + 1];
        if (olen < 2 || pos + olen > doff) break;
        if (kind == 2 && olen == 4) {
            const size_t off = pos + 2;
            const uint16_t old_mss = rd_be16(tcp + off);
            if (old_mss > max_mss) {
                uint16_t csum = rd_be16(tcp + 16);
                if ((off & 1u) == 0) {
                    wr_be16(tcp + off, max_mss);
                    csum = ipv6_csum_update_u16(csum, old_mss, max_mss);
                } else {
                    const uint16_t old_w0 = rd_be16(tcp + off - 1);
                    const uint16_t old_w1 = rd_be16(tcp + off + 1);
                    wr_be16(tcp + off, max_mss);
                    const uint16_t new_w0 = rd_be16(tcp + off - 1);
                    const uint16_t new_w1 = rd_be16(tcp + off + 1);
                    csum = ipv6_csum_update_u16(csum, old_w0, new_w0);
                    csum = ipv6_csum_update_u16(csum, old_w1, new_w1);
                }
                wr_be16(tcp + 16, csum);
                return true;
            }
            return false;
        }
        pos += olen;
    }
    return false;
}

} // namespace spldsl::ipv6

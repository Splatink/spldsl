#include "wifi_uplink.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "hardware/timer.h"
#include "pico/cyw43_arch.h"
#include "lwip/dns.h"
#include "lwip/etharp.h"
#include "lwip/ethip6.h"
#include "lwip/ip4_addr.h"
#include "lwip/ip6_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"

namespace spldsl::pico {

namespace {

WifiUplink* g_active_uplink = nullptr;

constexpr uint64_t kStatusPollIntervalUs = 250000ULL; // 250 ms
constexpr uint64_t kRssiPollIntervalUs   = 2000000ULL; // 2 s
constexpr uint64_t kReconnectBackoffUs   = 8000000ULL; // 8 s

inline uint32_t lwip_ip4_to_host(const ip4_addr_t* a) {
    if (!a) return 0;
    return lwip_ntohl(ip4_addr_get_u32(a));
}

inline uint16_t rd_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline uint32_t rd_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

inline void wr_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void wr_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

uint16_t ipv4_csum(const uint8_t* data, size_t len) {
    uint32_t sum = 0;
    size_t i = 0;
    while (i + 1 < len) {
        sum += rd_be16(data + i);
        i += 2;
    }
    if (i < len) sum += static_cast<uint32_t>(data[i]) << 8;
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum & 0xFFFFu);
}

} // namespace

extern "C" int spldsl_lwip_ip4_input_hook(struct pbuf* p, struct netif* inp) {
    if (!g_active_uplink) return 0;
    return g_active_uplink->handle_lwip_ip4_input(p, inp);
}

extern "C" int spldsl_lwip_ip6_input_hook(struct pbuf* p, struct netif* inp) {
    if (!g_active_uplink) return 0;
    return g_active_uplink->handle_lwip_ip6_input(p, inp);
}

bool WifiUplink::init(dslam::DslamNet* dslam_net,
                      const char* hostname,
                      IcmpReplyCallback icmp_cb,
                      Icmp6ReplyCallback icmp6_cb,
                      WifiLogCallback log_cb,
                      void* user) {
    dslam_net_ = dslam_net;
    icmp_cb_ = icmp_cb;
    icmp6_cb_ = icmp6_cb;
    log_cb_ = log_cb;
    user_ = user;
    g_active_uplink = this;

    if (cyw43_arch_init() != 0) {
        hw_ready_ = false;
        return false;
    }
    cyw43_arch_enable_sta_mode();
    // Disable Wi-Fi power-save so DSLAM forwarding latency stays low (~2-5 ms).
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    // Keep SMPS in forced-PWM mode for lower ADC0 noise floor on GPIO26.
    // MUST be set AFTER cyw43_arch_enable_sta_mode() because cyw43_wifi_on() resets WL_GPIOs!
#ifdef CYW43_WL_GPIO_SMPS_PIN
    cyw43_arch_gpio_put(CYW43_WL_GPIO_SMPS_PIN, 1);
#endif

    cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_STA, st_.mac);
    struct netif* nif = &cyw43_state.netif[CYW43_ITF_STA];
    if (hostname && hostname[0]) {
        netif_set_hostname(nif, hostname);
    }

    hw_ready_ = true;
    st_.state = WifiLinkState::Disabled;
    return true;
}

void WifiUplink::log_event(const char* fmt, ...) {
    if (!log_cb_) return;
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_cb_(buf, user_);
}

void WifiUplink::apply_config(const WifiConfig& cfg, uint64_t now_us) {
    const bool cred_changed = (std::strcmp(cfg.ssid, cfg_.ssid) != 0) ||
                              (std::strcmp(cfg.psk, cfg_.psk) != 0);
    const bool state_changed = (cfg.admin_up != cfg_.admin_up);
    cfg_ = cfg;
    st_.admin_up = cfg_.admin_up;

    if (!hw_ready_) return;

    if (!cfg_.admin_up) {
        disconnect(now_us);
        st_.state = WifiLinkState::Disabled;
        return;
    }

    if (cfg_.ssid[0] == '\0') {
        disconnect(now_us);
        st_.state = WifiLinkState::Idle;
        return;
    }

    if (cred_changed || state_changed || st_.state != WifiLinkState::Up) {
        disconnect(now_us);
        start_connect(now_us);
    }
}

void WifiUplink::start_connect(uint64_t now_us) {
    if (!hw_ready_ || !cfg_.admin_up || cfg_.ssid[0] == '\0') return;
    const uint32_t auth = cfg_.psk[0] ? CYW43_AUTH_WPA2_MIXED_PSK : CYW43_AUTH_OPEN;
    ++st_.connect_attempts;
    const int rc = cyw43_arch_wifi_connect_async(cfg_.ssid, cfg_.psk[0] ? cfg_.psk : nullptr, auth);
    if (rc == 0) {
        connecting_ = true;
        st_.state = WifiLinkState::Connecting;
        next_retry_us_ = now_us + 20000000ULL; // 20 s connect timeout
        log_event("%%WLAN-5-CONNECTING: Joining SSID '%s'", cfg_.ssid);
    } else {
        connecting_ = false;
        st_.state = WifiLinkState::ConnectFail;
        next_retry_us_ = now_us + kReconnectBackoffUs;
        log_event("%%WLAN-4-FAIL: Wi-Fi connect start failed (%d)", rc);
    }
}

void WifiUplink::disconnect(uint64_t now_us) {
    (void)now_us;
    if (!hw_ready_) return;
    if (connecting_ || st_.state == WifiLinkState::Up || st_.state == WifiLinkState::Associated) {
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
    }
    connecting_ = false;
    st_.ip = 0;
    st_.netmask = 0;
    st_.gateway = 0;
    st_.dns1 = 0;
    st_.dns2 = 0;
    st_.ipv6_up = false;
    st_.ipv6_addr = {};
    st_.ipv6_ll = {};
    st_.ipv6_prefix = {};
    st_.ipv6_gateway = {};
    st_.ipv6_dns1 = {};
    st_.ipv6_dns2 = {};
    st_.rssi_dbm = 0;
    ra_prefix_ = {};
    ra_gateway_ = {};
    ra_dns1_ = {};
    ra_dns2_ = {};
    if (dslam_net_) {
        dslam_net_->set_wan_state(dslam::WanState{});
    }
}

void WifiUplink::push_wan_state() {
    if (!dslam_net_) return;
    dslam::WanState ws{};
    ws.up = (st_.ip != 0);
    ws.ip = st_.ip;
    ws.netmask = st_.netmask;
    ws.gateway = st_.gateway;
    ws.dns1 = st_.dns1;
    ws.dns2 = st_.dns2;
    ws.ipv6_up = st_.ipv6_up;
    ws.ipv6_addr = st_.ipv6_addr;
    ws.ipv6_ll = st_.ipv6_ll;
    ws.ipv6_prefix = st_.ipv6_prefix;
    ws.ipv6_gateway = st_.ipv6_gateway;
    ws.ipv6_dns1 = st_.ipv6_dns1;
    ws.ipv6_dns2 = st_.ipv6_dns2;
    std::memcpy(ws.wan_mac, st_.mac, 6);
    dslam_net_->set_wan_state(ws);
}

void WifiUplink::snoop_wan_ra(const uint8_t* ipv6_pkt, size_t len) {
    if (len < ipv6::kIpv6HdrLen + 16) return;
    if ((ipv6_pkt[0] >> 4) != 6 || ipv6_pkt[6] != ipv6::kNextHdrIcmp6 || ipv6_pkt[7] != 255) return;
    const uint16_t plen = rd_be16(ipv6_pkt + 4);
    const size_t tot = ipv6::kIpv6HdrLen + plen;
    if (tot > len || plen < 16) return;
    const uint8_t* ra = ipv6_pkt + ipv6::kIpv6HdrLen;
    if (ra[0] != ipv6::kIcmp6RouterAdvert || ra[1] != 0) return;

    const uint16_t router_lft = rd_be16(ra + 6);
    // Ignore RAs with Router Lifetime == 0 (e.g. non-default LAN/Matter/Thread devices
    // or withdrawal RAs) so they never hijack the upstream internet prefix or gateway.
    if (router_lft == 0) return;
    std::memcpy(ra_gateway_.b, ipv6_pkt + 8, 16);

    size_t pos = ipv6::kIpv6HdrLen + 16;
    while (pos + 2 <= tot) {
        const uint8_t otype = ipv6_pkt[pos];
        const uint8_t olen8 = ipv6_pkt[pos + 1];
        if (olen8 == 0) break;
        const size_t obytes = static_cast<size_t>(olen8) * 8u;
        if (pos + obytes > tot) break;

        if (otype == 3 && obytes >= 32) {
            // Prefix Information Option: require autonomous SLAAC + non-zero preferred lifetime
            // so deprecated prefixes (preferred_lft == 0) never overwrite the active prefix.
            const uint8_t pfx_len = ipv6_pkt[pos + 2];
            const uint8_t flags = ipv6_pkt[pos + 3];
            const uint32_t valid_lft = rd_be32(ipv6_pkt + pos + 4);
            const uint32_t pref_lft = rd_be32(ipv6_pkt + pos + 8);
            if (pfx_len == 64 && (flags & 0x40u) && valid_lft > 0 && pref_lft > 0) {
                ipv6::Ipv6Addr pfx{};
                std::memcpy(pfx.b, ipv6_pkt + pos + 16, 16);
                pfx = pfx.prefix64();
                if (pfx.is_global_unicast() || (ra_prefix_.is_zero() && pfx.is_ula())) {
                    ra_prefix_ = pfx;
                }
            }
        } else if (otype == 25 && obytes >= 24) {
            // RDNSS Option (RFC 8106)
            const uint32_t lft = rd_be32(ipv6_pkt + pos + 4);
            if (lft > 0) {
                std::memcpy(ra_dns1_.b, ipv6_pkt + pos + 8, 16);
                if (obytes >= 40) {
                    std::memcpy(ra_dns2_.b, ipv6_pkt + pos + 24, 16);
                } else {
                    ra_dns2_ = {};
                }
            }
        }
        pos += obytes;
    }
}

void WifiUplink::poll(uint64_t now_us) {
    if (!hw_ready_) return;
    cyw43_arch_poll();

    if (now_us < last_status_poll_us_ + kStatusPollIntervalUs) return;
    last_status_poll_us_ = now_us;

    if (!cfg_.admin_up || cfg_.ssid[0] == '\0') return;

    const int link = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    const WifiLinkState prev_state = st_.state;

    if (link == CYW43_LINK_UP || link == CYW43_LINK_NOIP) {
        struct netif* nif = &cyw43_state.netif[CYW43_ITF_STA];

        // Inspect IPv4 state
        const uint32_t new_ip = (link == CYW43_LINK_UP) ? lwip_ip4_to_host(netif_ip4_addr(nif)) : 0;
        const uint32_t new_mask = (link == CYW43_LINK_UP) ? lwip_ip4_to_host(netif_ip4_netmask(nif)) : 0;
        const uint32_t new_gw = (link == CYW43_LINK_UP) ? lwip_ip4_to_host(netif_ip4_gw(nif)) : 0;
        uint32_t new_dns1 = 0, new_dns2 = 0;
        ipv6::Ipv6Addr lwip_dns6_1{}, lwip_dns6_2{};
        for (u8_t i = 0; i < DNS_MAX_SERVERS; ++i) {
            const ip_addr_t* srv = dns_getserver(i);
            if (!srv) continue;
            if (IP_IS_V4(srv)) {
                const uint32_t v = lwip_ip4_to_host(ip_2_ip4(srv));
                if (v != 0) {
                    if (new_dns1 == 0) new_dns1 = v;
                    else if (new_dns2 == 0 && v != new_dns1) new_dns2 = v;
                }
            } else if (IP_IS_V6(srv)) {
                ipv6::Ipv6Addr v6{};
                std::memcpy(v6.b, ip_2_ip6(srv)->addr, 16);
                if (!v6.is_zero()) {
                    if (lwip_dns6_1.is_zero()) lwip_dns6_1 = v6;
                    else if (lwip_dns6_2.is_zero() && v6 != lwip_dns6_1) lwip_dns6_2 = v6;
                }
            }
        }

        // Inspect IPv6 state on Wlan0 netif: prefer PREFERRED addresses matching the active
        // default-router RA prefix over any deprecated or secondary prefix.
        ipv6::Ipv6Addr new_v6_ll{};
        ipv6::Ipv6Addr new_v6_addr{};
        int best_rank = 0;
        for (int i = 0; i < LWIP_IPV6_NUM_ADDRESSES; ++i) {
            const u8_t state = netif_ip6_addr_state(nif, i);
            if (!ip6_addr_isvalid(state)) continue;
            ipv6::Ipv6Addr a{};
            std::memcpy(a.b, netif_ip6_addr(nif, i)->addr, 16);
            if (a.is_link_local()) {
                new_v6_ll = a;
                continue;
            }
            const bool pref = ip6_addr_ispreferred(state);
            const bool matches_ra = !ra_prefix_.is_zero() && a.same_prefix64(ra_prefix_);
            int rank = 0;
            if (a.is_global_unicast()) {
                if (pref && matches_ra) rank = 5;
                else if (pref) rank = 4;
                else if (matches_ra) rank = 3;
                else rank = 2;
            } else if (a.is_ula()) {
                rank = pref ? 2 : 1;
            }
            if (rank > best_rank) {
                best_rank = rank;
                new_v6_addr = a;
            }
        }
        const ipv6::Ipv6Addr new_v6_pfx = !ra_prefix_.is_zero() ? ra_prefix_ : new_v6_addr.prefix64();
        const ipv6::Ipv6Addr new_v6_dns1 = !ra_dns1_.is_zero() ? ra_dns1_ : lwip_dns6_1;
        const ipv6::Ipv6Addr new_v6_dns2 = !ra_dns1_.is_zero() ? ra_dns2_ : lwip_dns6_2;
        const bool new_v6_up = !new_v6_addr.is_zero() && !ra_gateway_.is_zero();

        const bool is_up = (link == CYW43_LINK_UP) || new_v6_up;
        if (is_up) {
            connecting_ = false;
            st_.state = WifiLinkState::Up;
        } else {
            st_.state = WifiLinkState::Associated;
        }

        const bool ip4_changed = (prev_state != st_.state) ||
                                 (new_ip != st_.ip) || (new_gw != st_.gateway) ||
                                 (new_dns1 != st_.dns1) || (new_dns2 != st_.dns2);
        const bool ip6_changed = (new_v6_up != st_.ipv6_up) ||
                                 (new_v6_addr != st_.ipv6_addr) ||
                                 (new_v6_ll != st_.ipv6_ll) ||
                                 (new_v6_pfx != st_.ipv6_prefix) ||
                                 (ra_gateway_ != st_.ipv6_gateway) ||
                                 (new_v6_dns1 != st_.ipv6_dns1) ||
                                 (new_v6_dns2 != st_.ipv6_dns2);

        const bool v4_newly_up = (new_ip != 0 && new_ip != st_.ip);
        const bool v6_newly_up = (new_v6_up && (!st_.ipv6_up || new_v6_addr != st_.ipv6_addr));

        st_.ip = new_ip;
        st_.netmask = new_mask;
        st_.gateway = new_gw;
        st_.dns1 = new_dns1;
        st_.dns2 = new_dns2;
        st_.ipv6_up = new_v6_up;
        st_.ipv6_addr = new_v6_addr;
        st_.ipv6_ll = new_v6_ll;
        st_.ipv6_prefix = new_v6_pfx;
        st_.ipv6_gateway = ra_gateway_;
        st_.ipv6_dns1 = new_v6_dns1;
        st_.ipv6_dns2 = new_v6_dns2;

        if (ip4_changed || ip6_changed) {
            push_wan_state();
            if (v4_newly_up) {
                char ip_s[16], gw_s[16];
                dslam::format_ipv4(new_ip, ip_s, sizeof(ip_s));
                dslam::format_ipv4(new_gw, gw_s, sizeof(gw_s));
                log_event("%%WLAN-5-UP: Wlan0 up IP %s GW %s", ip_s, gw_s);
            }
            if (v6_newly_up) {
                char a6[48], p6[48];
                ipv6::format_ipv6(new_v6_addr, a6, sizeof(a6));
                ipv6::format_ipv6(new_v6_pfx, p6, sizeof(p6));
                log_event("%%WLAN-5-IPV6_UP: Wlan0 IPv6 %s prefix %s/64", a6, p6);
            }
        }

        if (is_up && now_us >= last_rssi_poll_us_ + kRssiPollIntervalUs) {
            last_rssi_poll_us_ = now_us;
            int32_t rssi = 0;
            if (cyw43_wifi_get_rssi(&cyw43_state, &rssi) == 0) {
                st_.rssi_dbm = rssi;
            }
        }
    } else if (link == CYW43_LINK_JOIN) {
        st_.state = WifiLinkState::Connecting;
    } else {
        // Disconnected or failed.
        if (prev_state == WifiLinkState::Up) {
            log_event("%%WLAN-5-DOWN: Wlan0 link lost");
            st_.ip = 0;
            st_.netmask = 0;
            st_.gateway = 0;
            st_.dns1 = 0;
            st_.dns2 = 0;
            st_.ipv6_up = false;
            st_.ipv6_addr = {};
            st_.ipv6_ll = {};
            st_.ipv6_prefix = {};
            st_.ipv6_gateway = {};
            st_.ipv6_dns1 = {};
            st_.ipv6_dns2 = {};
            st_.rssi_dbm = 0;
            ra_prefix_ = {};
            ra_gateway_ = {};
            ra_dns1_ = {};
            ra_dns2_ = {};
            if (dslam_net_) dslam_net_->set_wan_state(dslam::WanState{});
            next_retry_us_ = now_us + kReconnectBackoffUs;
        }
        if (link == CYW43_LINK_BADAUTH) {
            st_.state = WifiLinkState::AuthFail;
            if (connecting_) {
                connecting_ = false;
                log_event("%%WLAN-4-AUTHFAIL: Wlan0 WPA authentication failed");
                next_retry_us_ = now_us + kReconnectBackoffUs;
            }
        } else if (link == CYW43_LINK_NONET) {
            st_.state = WifiLinkState::NoAp;
            if (connecting_) {
                connecting_ = false;
                log_event("%%WLAN-4-NOAP: SSID '%s' not found", cfg_.ssid);
                next_retry_us_ = now_us + kReconnectBackoffUs;
            }
        } else if (link == CYW43_LINK_FAIL) {
            st_.state = WifiLinkState::ConnectFail;
            if (connecting_) {
                connecting_ = false;
                log_event("%%WLAN-4-FAIL: Wlan0 connection failed");
                next_retry_us_ = now_us + kReconnectBackoffUs;
            }
        } else if (connecting_ && now_us >= next_retry_us_) {
            connecting_ = false;
            st_.state = WifiLinkState::ConnectFail;
            next_retry_us_ = now_us + kReconnectBackoffUs;
        }

        if (!connecting_ && now_us >= next_retry_us_) {
            start_connect(now_us);
        }
    }
}

bool WifiUplink::tx_ipv4(const uint8_t* ip_pkt, size_t len, uint32_t next_hop_ip) {
    if (!hw_ready_ || st_.state != WifiLinkState::Up || !ip_pkt || len < 20 || len > 1500) {
        ++st_.tx_drops;
        return false;
    }
    struct netif* nif = &cyw43_state.netif[CYW43_ITF_STA];
    if (!netif_is_up(nif) || !netif_is_link_up(nif)) {
        ++st_.tx_drops;
        return false;
    }
    struct pbuf* p = pbuf_alloc(PBUF_LINK, static_cast<u16_t>(len), PBUF_RAM);
    if (!p) {
        ++st_.tx_drops;
        return false;
    }
    std::memcpy(p->payload, ip_pkt, len);
    ip4_addr_t nh;
    ip4_addr_set_u32(&nh, lwip_htonl(next_hop_ip));
    const err_t err = nif->output(nif, p, &nh);
    pbuf_free(p);
    if (err != ERR_OK) {
        ++st_.tx_drops;
        return false;
    }
    ++st_.tx_ip_pkts;
    return true;
}

bool WifiUplink::tx_ipv6(const uint8_t* ipv6_pkt, size_t len, const ipv6::Ipv6Addr& next_hop) {
    if (!hw_ready_ || !ipv6_pkt || len < ipv6::kIpv6HdrLen || len > 1500) {
        ++st_.tx_drops;
        return false;
    }
    struct netif* nif = &cyw43_state.netif[CYW43_ITF_STA];
    if (!netif_is_up(nif) || !netif_is_link_up(nif)) {
        ++st_.tx_drops;
        return false;
    }
    struct pbuf* p = pbuf_alloc(PBUF_LINK, static_cast<u16_t>(len), PBUF_RAM);
    if (!p) {
        ++st_.tx_drops;
        return false;
    }
    std::memcpy(p->payload, ipv6_pkt, len);
    ip6_addr_t nh{};
    std::memcpy(nh.addr, next_hop.b, 16);
    ip6_addr_assign_zone(&nh, ip6_addr_ismulticast(&nh) ? IP6_MULTICAST : IP6_UNICAST, nif);
    const err_t err = nif->output_ip6(nif, p, &nh);
    pbuf_free(p);
    if (err != ERR_OK) {
        ++st_.tx_drops;
        return false;
    }
    ++st_.tx_ipv6_pkts;
    return true;
}

bool WifiUplink::update_mcast_filter(const uint8_t mac[6], bool add) {
    if (!hw_ready_ || !mac) return false;
    uint8_t copy[6];
    std::memcpy(copy, mac, 6);
    return cyw43_wifi_update_multicast_filter(&cyw43_state, copy, add) == 0;
}

bool WifiUplink::send_icmp6_echo(const ipv6::Ipv6Addr& dst_ip, uint16_t id, uint16_t seq, uint64_t now_us) {
    if (dst_ip.is_zero()) return false;
    uint8_t pkt[ipv6::kIpv6HdrLen + 8 + 32];
    std::memset(pkt, 0, sizeof(pkt));
    for (size_t i = 0; i < 32; ++i) pkt[ipv6::kIpv6HdrLen + 8 + i] = static_cast<uint8_t>('a' + (i % 26));

    // Check if destination routes down PPPoE session.
    if (dslam_net_ && dslam_net_->is_peer_ipv6_dest(dst_ip)) {
        const auto dst_st = dslam_net_->stats(now_us);
        ipv6::Ipv6Addr src{};
        if (dst_ip.is_link_local()) {
            src = ipv6::make_link_local(dst_st.our_iid);
        } else if (st_.ipv6_up && !st_.ipv6_addr.is_zero() && dst_st.delegated_is_global) {
            src = st_.ipv6_addr;
        } else {
            src = ipv6::make_prefix64_host1(dst_st.delegated_prefix);
        }
        pkt[0] = 0x60;
        wr_be16(pkt + 4, 8 + 32);
        pkt[6] = ipv6::kNextHdrIcmp6;
        pkt[7] = 64;
        std::memcpy(pkt + 8, src.b, 16);
        std::memcpy(pkt + 24, dst_ip.b, 16);
        uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
        icmp[0] = ipv6::kIcmp6EchoRequest;
        wr_be16(icmp + 4, id);
        wr_be16(icmp + 6, seq);
        wr_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, dst_ip.b, ipv6::kNextHdrIcmp6, icmp, 8 + 32));
        return dslam_net_->send_local_ipv6_to_peer(pkt, sizeof(pkt), now_us);
    }

    // Otherwise send out Wlan0 uplink.
    if (!hw_ready_ || st_.state != WifiLinkState::Up) return false;
    const ipv6::Ipv6Addr src = dst_ip.is_link_local() ? st_.ipv6_ll : st_.ipv6_addr;
    if (src.is_zero()) return false;
    const ipv6::Ipv6Addr nh = (dst_ip.is_link_local() ||
                               (!st_.ipv6_prefix.is_zero() && dst_ip.same_prefix64(st_.ipv6_prefix)))
                                  ? dst_ip
                                  : st_.ipv6_gateway;
    if (nh.is_zero()) return false;

    pkt[0] = 0x60;
    wr_be16(pkt + 4, 8 + 32);
    pkt[6] = ipv6::kNextHdrIcmp6;
    pkt[7] = 64;
    std::memcpy(pkt + 8, src.b, 16);
    std::memcpy(pkt + 24, dst_ip.b, 16);
    uint8_t* icmp = pkt + ipv6::kIpv6HdrLen;
    icmp[0] = ipv6::kIcmp6EchoRequest;
    wr_be16(icmp + 4, id);
    wr_be16(icmp + 6, seq);
    wr_be16(icmp + 2, ipv6::ipv6_upper_checksum(src.b, dst_ip.b, ipv6::kNextHdrIcmp6, icmp, 8 + 32));
    return tx_ipv6(pkt, sizeof(pkt), nh);
}

bool WifiUplink::send_icmp_echo(uint32_t dst_ip, uint16_t id, uint16_t seq, uint64_t now_us) {
    uint8_t pkt[28 + 32];
    std::memset(pkt, 0, sizeof(pkt));
    // Fill payload with deterministic pattern.
    for (size_t i = 0; i < 32; ++i) pkt[28 + i] = static_cast<uint8_t>('a' + (i % 26));

    // Check if target is the active PPPoE peer IP (send directly over PPPoE!).
    if (dslam_net_) {
        const auto dcfg = dslam_net_->config();
        const auto dst = dslam_net_->stats(now_us);
        if (dst.ppp_state == dslam::PppState::Up && dst_ip == dcfg.peer_ip) {
            pkt[0] = 0x45;
            wr_be16(pkt + 2, static_cast<uint16_t>(sizeof(pkt)));
            wr_be16(pkt + 4, local_ip_id_++);
            pkt[8] = 64;
            pkt[9] = 1; // ICMP
            wr_be32(pkt + 12, dcfg.local_ip);
            wr_be32(pkt + 16, dst_ip);
            wr_be16(pkt + 10, ipv4_csum(pkt, 20));
            pkt[20] = 8; // Echo Request
            wr_be16(pkt + 24, id);
            wr_be16(pkt + 26, seq);
            wr_be16(pkt + 22, ipv4_csum(pkt + 20, sizeof(pkt) - 20));
            return dslam_net_->send_local_ipv4_to_peer(pkt, sizeof(pkt), now_us);
        }
    }

    // Otherwise send over Wi-Fi WAN uplink.
    if (!hw_ready_ || st_.state != WifiLinkState::Up || st_.ip == 0) return false;
    pkt[0] = 0x45;
    wr_be16(pkt + 2, static_cast<uint16_t>(sizeof(pkt)));
    wr_be16(pkt + 4, local_ip_id_++);
    pkt[8] = 64;
    pkt[9] = 1; // ICMP
    wr_be32(pkt + 12, st_.ip);
    wr_be32(pkt + 16, dst_ip);
    wr_be16(pkt + 10, ipv4_csum(pkt, 20));
    pkt[20] = 8; // Echo Request
    wr_be16(pkt + 24, id);
    wr_be16(pkt + 26, seq);
    wr_be16(pkt + 22, ipv4_csum(pkt + 20, sizeof(pkt) - 20));

    const uint32_t next_hop = ((dst_ip & st_.netmask) == (st_.ip & st_.netmask)) ? dst_ip : st_.gateway;
    return tx_ipv4(pkt, sizeof(pkt), next_hop);
}

bool WifiUplink::check_local_icmp_reply(const uint8_t* ip_pkt, size_t len, uint64_t now_us) {
    if (!icmp_cb_ || len < 28) return false;
    const uint8_t ihl = static_cast<uint8_t>((ip_pkt[0] & 0x0Fu) * 4);
    if (ihl < 20 || len < static_cast<size_t>(ihl) + 8) return false;
    if (ip_pkt[9] != 1) return false; // ICMP
    const uint8_t* icmp = ip_pkt + ihl;
    if (icmp[0] != 0 || icmp[1] != 0) return false; // Echo Reply
    const uint32_t src_ip = rd_be32(ip_pkt + 12);
    const uint16_t id = rd_be16(icmp + 4);
    const uint16_t seq = rd_be16(icmp + 6);
    icmp_cb_(src_ip, id, seq, ip_pkt[8], now_us, user_);
    return true;
}

int WifiUplink::handle_lwip_ip4_input(void* pbuf_ptr, void* netif_ptr) {
    (void)netif_ptr;
    auto* p = static_cast<struct pbuf*>(pbuf_ptr);
    if (!p || p->tot_len < 20 || p->tot_len > sizeof(rx_lin_buf_)) return 0;

    ++st_.rx_ip_pkts;

    const uint8_t* data = nullptr;
    const size_t len = p->tot_len;
    if (!p->next) {
        data = static_cast<const uint8_t*>(p->payload);
    } else {
        pbuf_copy_partial(p, rx_lin_buf_, static_cast<u16_t>(len), 0);
        data = rx_lin_buf_;
    }

    const uint64_t now_us = time_us_64();

    // 1. Try NAPT translation to the PPPoE client first.
    if (dslam_net_ && dslam_net_->on_wan_rx_ipv4(data, len, now_us)) {
        pbuf_free(p);
        return 1;
    }

    // 2. Check if this is an ICMP Echo Reply for Master CLI's `ping <ip>`.
    if (check_local_icmp_reply(data, len, now_us)) {
        pbuf_free(p);
        return 1;
    }

    // 3. Otherwise let lwIP handle it locally (DHCP, ARP, incoming ping to Pico's Wi-Fi IP).
    return 0;
}

bool WifiUplink::check_local_icmp6_reply(const uint8_t* ipv6_pkt, size_t len, uint64_t now_us) {
    if (!icmp6_cb_ || len < ipv6::kIpv6HdrLen + 8) return false;
    if (ipv6_pkt[6] != ipv6::kNextHdrIcmp6) return false;
    const uint8_t* icmp = ipv6_pkt + ipv6::kIpv6HdrLen;
    if (icmp[0] != ipv6::kIcmp6EchoReply || icmp[1] != 0) return false;
    ipv6::Ipv6Addr src{};
    std::memcpy(src.b, ipv6_pkt + 8, 16);
    icmp6_cb_(src, rd_be16(icmp + 4), rd_be16(icmp + 6), ipv6_pkt[7], now_us, user_);
    return true;
}

int WifiUplink::handle_lwip_ip6_input(void* pbuf_ptr, void* netif_ptr) {
    (void)netif_ptr;
    auto* p = static_cast<struct pbuf*>(pbuf_ptr);
    if (!p || p->tot_len < ipv6::kIpv6HdrLen || p->tot_len > sizeof(rx_lin_buf_)) return 0;

    ++st_.rx_ipv6_pkts;

    const uint8_t* data = nullptr;
    const size_t len = p->tot_len;
    if (!p->next) {
        data = static_cast<const uint8_t*>(p->payload);
    } else {
        pbuf_copy_partial(p, rx_lin_buf_, static_cast<u16_t>(len), 0);
        data = rx_lin_buf_;
    }

    // 0. Passively snoop upstream Router Advertisements (never consume; lwIP needs them too!).
    snoop_wan_ra(data, len);

    const uint64_t now_us = time_us_64();

    // 1. Try NDP Proxy NS / downstream forwarding / NAT66 return translation first.
    if (dslam_net_ && dslam_net_->on_wan_rx_ipv6(data, len, now_us)) {
        pbuf_free(p);
        return 1;
    }

    // 2. Check if this is an ICMPv6 Echo Reply for Master CLI's `ping <ipv6>`.
    if (check_local_icmp6_reply(data, len, now_us)) {
        pbuf_free(p);
        return 1;
    }

    // 3. Otherwise let lwIP handle it locally (SLAAC, ND6, MLD6, incoming ping to Wlan0 IPv6).
    return 0;
}

WifiStatus WifiUplink::status() const {
    return st_;
}

void WifiUplink::clear_counters() {
    st_.rx_ip_pkts = 0;
    st_.tx_ip_pkts = 0;
    st_.rx_ipv6_pkts = 0;
    st_.tx_ipv6_pkts = 0;
    st_.tx_drops = 0;
}

} // namespace spldsl::pico

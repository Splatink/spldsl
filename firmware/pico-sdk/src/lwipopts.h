#ifndef _SPLDSL_LWIPOPTS_H
#define _SPLDSL_LWIPOPTS_H

// Cooperative poll-mode lwIP on Core 0 for Master DSLAM Wi-Fi STA uplink.
// Sized tightly to coexist with Core 1's 128 KiB C-MEDLEY cache and 24 KiB stack on RP2350.
#define NO_SYS                      1
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0
#define LWIP_TCP                    0
#define LWIP_UDP                    1
#define LWIP_ICMP                   1
#define LWIP_RAW                    1
#define LWIP_DHCP                   1
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_DNS                    1
#define LWIP_AUTOIP                 0
#define LWIP_IGMP                   0
#define LWIP_IPV6                   1
#define LWIP_IPV6_AUTOCONFIG        1
#define LWIP_IPV6_SEND_ROUTER_SOLICIT 1
#define LWIP_IPV6_MLD               1
#define LWIP_ICMP6                  1
#define LWIP_IPV6_REASS             0
#define LWIP_IPV6_FRAG              0
#define LWIP_IPV6_DUP_DETECT_ATTEMPTS 1
#define LWIP_ND6_RDNSS_MAX_DNS_SERVERS 2
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define DHCP_DOES_ARP_CHECK         0
#define LWIP_DHCP_DOES_ACD_CHECK    0

// Tight, deterministic SRAM pools (~28 KiB total).
#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    8192
#define MEMP_NUM_PBUF               16
#define MEMP_NUM_UDP_PCB            4
#define MEMP_NUM_RAW_PCB            2
#define MEMP_NUM_ARP_QUEUE          8
#define MEMP_NUM_MLD6_GROUP         8
#define MEMP_NUM_ND6_QUEUE          8
#define MEMP_NUM_SYS_TIMEOUT        14
#define ARP_TABLE_SIZE              10
#define PBUF_POOL_SIZE              12
#define PBUF_POOL_BUFSIZE           1536
#define DNS_MAX_SERVERS             4

#define LWIP_STATS                  0
#define LWIP_STATS_DISPLAY          0
#define LWIP_CHKSUM_ALGORITHM       3

// NAPT + NDP Proxy / NAT66 + local ICMP/ICMPv6 hooks for packets arriving on the Wi-Fi STA netif.
#ifdef __cplusplus
extern "C" {
#endif
struct pbuf;
struct netif;
int spldsl_lwip_ip4_input_hook(struct pbuf* p, struct netif* inp);
int spldsl_lwip_ip6_input_hook(struct pbuf* p, struct netif* inp);
#ifdef __cplusplus
}
#endif
#define LWIP_HOOK_IP4_INPUT(pbuf, inp) spldsl_lwip_ip4_input_hook((pbuf), (inp))
#define LWIP_HOOK_IP6_INPUT(pbuf, inp) spldsl_lwip_ip6_input_hook((pbuf), (inp))

#endif // _SPLDSL_LWIPOPTS_H

// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/lwip/lwipopts.h
 * @brief lwIP's configuration: UDP over IPv4 and IPv6, on one thread, without an RTOS.
 *
 * lwIP runs in NO_SYS mode: it has no thread and no locks of its own, and
 * every call into it comes from the task that makes Rosette's socket calls
 * (stack.hpp). A board changes a size by defining it on the compiler command
 * line; the defaults below serve a participant with about 16 peers.
 *
 * Memory: a received frame stays in the network driver's own buffer until a
 * socket's receive ring has copied it, so no receive pool exists
 * (PBUF_POOL_SIZE 0). MEM_SIZE holds what lwIP allocates itself: outgoing
 * headers, ICMP echo replies, DHCP messages, and datagrams waiting for ARP
 * or neighbor discovery.
 *
 * References: lwIP 2.2.1 src/include/lwip/opt.h.
 */

#ifndef ROSETTE_LWIPOPTS_H
#define ROSETTE_LWIPOPTS_H

// ── Execution ────────────────────────────────────────────────────────────────
#define NO_SYS 1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_NETCONN 0
#define LWIP_SOCKET 0

// ── Protocols ────────────────────────────────────────────────────────────────
#define LWIP_IPV4 1
#define LWIP_IPV6 1
#define LWIP_UDP 1
#define LWIP_TCP 0
#define LWIP_RAW 0
#define LWIP_DNS 0
#define LWIP_IGMP 1
#define LWIP_IPV6_MLD 1
#define LWIP_IPV6_AUTOCONFIG 1
#define LWIP_IPV6_DHCP6 0
// One interface: an fe80:: address needs no zone to say which link it is on.
#define LWIP_IPV6_SCOPES 0
// RTPS fragments its own samples, so no datagram exceeds the MTU.
#define IP_FRAG 0
#define IP_REASSEMBLY 0
#define LWIP_IPV6_FRAG 0
#define LWIP_IPV6_REASS 0

// ── Addressing ───────────────────────────────────────────────────────────────
#define LWIP_DHCP 1
#define LWIP_AUTOIP 1
#define LWIP_DHCP_AUTOIP_COOP 1
#define LWIP_DHCP_GET_NTP_SRV 1
#define LWIP_DHCP_MAX_NTP_SERVERS 2
#define LWIP_NETIF_HOSTNAME 1
/// DHCPDISCOVERs sent before the link-local fallback starts; the board network
/// (board_network.cpp) sets it from the NetworkConfig's method list.
#ifdef __cplusplus
extern "C"
#else
extern
#endif
    unsigned short rosette_lwip_autoip_after_tries;
#define LWIP_DHCP_AUTOIP_COOP_TRIES rosette_lwip_autoip_after_tries

// ── Memory ───────────────────────────────────────────────────────────────────
/// lwIP's pools hold structures with pointers, which a 64-bit host aligns to 8 octets.
#define MEM_ALIGNMENT __SIZEOF_POINTER__
#ifndef MEM_SIZE
#  define MEM_SIZE 8192
#endif
#define PBUF_POOL_SIZE 0
#define LWIP_SUPPORT_CUSTOM_PBUF 1
#define MEMP_NUM_PBUF 8
#define MEMP_NUM_UDP_PCB 8
#define ARP_TABLE_SIZE 16
#define ARP_QUEUEING 1
#define ARP_QUEUE_LEN 4
#define MEMP_NUM_ARP_QUEUE 8
#define LWIP_ND6_NUM_NEIGHBORS 16
#define LWIP_ND6_NUM_DESTINATIONS 16
#define MEMP_NUM_IGMP_GROUP 4
#define MEMP_NUM_MLD6_GROUP 8

// ── Diagnostics ──────────────────────────────────────────────────────────────
#define LWIP_STATS 1
#define LWIP_STATS_LARGE 0
#define MEM_STATS 1
#define MEMP_STATS 0

#endif

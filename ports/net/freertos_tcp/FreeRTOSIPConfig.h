// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/freertos_tcp/FreeRTOSIPConfig.h
 * @brief FreeRTOS+TCP configuration for the RTPS stack.
 *
 * Tuned for a UDP-only workload (RTPS uses UDP; TCP is not required).
 * TCP support is disabled to save ~6 KB of flash and reduce stack usage.
 *
 * Network buffer sizing
 * ---------------------
 * ipconfigNETWORK_MTU = 1500 (standard Ethernet MTU), so a network buffer holds
 * ipTOTAL_ETHERNET_FRAME_SIZE = 1522 octets of frame. Buffer descriptors:
 * ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS, a board setting (port.cmake), 10 unless
 * the board names another count. A received datagram holds its buffer only from
 * the MAC to its socket: the socket backend copies it into the socket's receive
 * ring there and frees the buffer (rosette/net/datagram_ring.hpp),
 * so the pool covers frames in flight, not datagrams waiting to be read.
 * BufferAllocation_2 (the default) takes each from the FreeRTOS heap as needed;
 * a board whose MAC works in the stack's buffers
 * (ROSETTE_FREERTOS_TCP_ZERO_COPY, ports/net/freertos_tcp/port.cmake) uses
 * BufferAllocation_1 and places all of them in its own DMA-reachable RAM. The
 * count must cover what the MAC keeps posted for reception plus the deepest
 * burst the IP task falls behind on: the MIMXRT1020-EVK keeps four in its ENET
 * receive ring, and a Fast DDS session peaks at 10 to 12 in use, so that
 * board sets 14.
 *
 * DHCP vs static IP
 * -----------------
 * ipconfigUSE_DHCP = 1 is the default.  For a deterministic embedded
 * deployment you may set it to 0 and use the static IP from board_config.h.
 * The IP address is supplied to FreeRTOS_IPInit() at startup.
 */

#ifndef FREERTOS_IP_CONFIG_H
#define FREERTOS_IP_CONFIG_H

// ── Basic network configuration ───────────────────────────────────────────────
#define ipconfigUSE_IPv4                        1
#define ipconfigUSE_IPv6                        1
#define ipconfigBYTE_ORDER                      pdFREERTOS_LITTLE_ENDIAN

// ── Ethernet / MAC ────────────────────────────────────────────────────────────
#define ipconfigNETWORK_MTU 1500u
#define ipconfigETHERNET_MINIMUM_PACKET_BYTES   0u

// ── Network buffer pool ───────────────────────────────────────────────────────
// The count is the board's (see the file comment); the default covers a
// copying MAC, which posts none of the stack's buffers for reception.
#ifndef ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS
#  define ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS 10u
#endif
#define ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS
#define ipconfigNETWORK_BUFFER_SIZE             ( ipconfigNETWORK_MTU + 36u )

// ── IP task ───────────────────────────────────────────────────────────────────
#define ipconfigIP_TASK_PRIORITY                ( configMAX_PRIORITIES - 2 )
#define ipconfigIP_TASK_STACK_SIZE_WORDS        512u
// Every network buffer can be an event at once, plus timer, bind and close
// events; FreeRTOS+TCP requires at least the buffer count + 5.
#define ipconfigEVENT_QUEUE_LENGTH (ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS + 6u)

// ── UDP ───────────────────────────────────────────────────────────────────────
#define ipconfigUSE_UDP                         1
#define ipconfigUDP_MAX_SEND_BLOCK_TIME_TICKS   pdMS_TO_TICKS(100u)
// A send waits at most that long for a network buffer, then fails. The
// stack's default is portMAX_DELAY, and a task that both receives and sends
// would then wait forever for a buffer when its own socket's queue holds the
// rest of the pool, since only that task drains it.
#define ipconfigSOCK_DEFAULT_SEND_BLOCK_TIME ipconfigUDP_MAX_SEND_BLOCK_TIME_TICKS
// A socket that found every receive ring lent queues datagrams in network
// buffers, as stock FreeRTOS+TCP does; it keeps at most this many and drops
// the rest, so it cannot take the whole pool from the other sockets and from
// transmit.
#define ipconfigUDP_MAX_RX_PACKETS 4u
// The socket backend's receive handler copies each datagram into its
// socket's ring (FREERTOS_SO_UDP_RECV_HANDLER).
#define ipconfigUSE_CALLBACKS 1
// The stack calls a socket's handler only when this holds; a socket with no
// handler has a null one.
#define ipconfigIS_VALID_PROG_ADDRESS(x) ((x) != NULL)
#define ipconfigUDP_TIME_TO_LIVE                128u
#define ipconfigUDP_MULTICAST_TTL               1u   /* Local subnet only. */

// ── Multicast (required for SPDP 239.255.0.1) ────────────────────────────────
#define ipconfigUSE_IGMP 1

// ── TCP — disabled (RTPS is UDP-only) ────────────────────────────────────────
#define ipconfigUSE_TCP                         0

// ── DHCP ─────────────────────────────────────────────────────────────────────
#define ipconfigUSE_RA                          1
#define ipconfigUSE_DHCP                        1
#define ipconfigDHCP_REGISTER_HOSTNAME          1
#define ipconfigMAXIMUM_DISCOVER_TX_PERIOD      pdMS_TO_TICKS(5000u)
// RFC 3927 AutoIP fallback when DHCP finds no server. The board network
// (ports/net/freertos_tcp/board_network.cpp) reports the resulting
// 169.254/16 address with AddressSource::zeroconf.
#define ipconfigDHCP_FALL_BACK_AUTO_IP          1
// The board network decides DHCP or a fixed address per endpoint before the
// IP task starts, so the stack needs no per-phase DHCP callback.
#define ipconfigUSE_DHCP_HOOK 0

// ── DNS ───────────────────────────────────────────────────────────────────────
#define ipconfigUSE_DNS                         1
#define ipconfigDNS_REQUEST_ATTEMPTS            2u

// ── ARP ───────────────────────────────────────────────────────────────────────
#define ipconfigARP_CACHE_ENTRIES               8u
#define ipconfigARP_MAX_ARP_RETRANSMISSIONS     5u
#define ipconfigARP_STORES_REMOTE_ADDRESSES     0

// ── Checksum offload ──────────────────────────────────────────────────────────
// Neither the WIZnet chips in MACRAW mode nor the MAC devices here offload
// checksums, so FreeRTOS+TCP computes them in software.
#define ipconfigDRIVER_INCLUDED_TX_IP_CHECKSUM  0
#define ipconfigDRIVER_INCLUDED_RX_IP_CHECKSUM  0

// ── Zero-copy ─────────────────────────────────────────────────────────────────
// A copying interface (interface.hpp) copies in both directions. A zero-copy
// interface (zero_copy_interface.hpp) sends the stack's own buffers, so it needs
// pfOutput to own every buffer it is given: ipconfigZERO_COPY_TX_DRIVER = 1,
// which port.cmake defines for a board with ROSETTE_FREERTOS_TCP_ZERO_COPY.
// Receive needs no setting: a received frame arrives in a network buffer
// either way.
#define ipconfigZERO_COPY_RX_DRIVER             0
#ifndef ipconfigZERO_COPY_TX_DRIVER
#  define ipconfigZERO_COPY_TX_DRIVER 0
#endif

// ── Socket wake-up ────────────────────────────────────────────────────────────
// FreeRtosSocketProvider::wait_readable() points each socket's user semaphore
// at the caller's platform::Event, which the stack gives once it has queued a
// datagram (ports/net/freertos_tcp/socket.hpp).
#define ipconfigSOCKET_HAS_USER_SEMAPHORE 1

// ── Logging / debug ───────────────────────────────────────────────────────────
#define ipconfigHAS_PRINTF                      0
#define ipconfigHAS_DEBUG_PRINTF                0

// ── Packet logger (optional; set to 1 for Wireshark capture support) ─────────
#define ipconfigFILTER_OUT_NON_ETHERNET_II_FRAMES  1
#define ipconfigETHERNET_DRIVER_FILTERS_PACKETS     0

#endif /* FREERTOS_IP_CONFIG_H */

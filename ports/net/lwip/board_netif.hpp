// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file ports/net/lwip/board_netif.hpp
 * @brief The hooks a board implements to put its Ethernet or Wi-Fi driver under lwIP.
 *
 * lwIP's own driver interface, the `netif`, is the contract: a board either
 * writes a netif over its MAC (boards/nxp/mimxrt1020-evk/enet_netif.cpp) or
 * adapts the one its chip vendor ships. lwIP runs on the task that makes
 * Rosette's socket calls, so none of these runs in an interrupt, and the
 * driver needs no lock against lwIP. An interrupt does one thing: it signals
 * the event given to board_netif_set_receive_event().
 *
 * Exactly one board composition implements all four.
 */

#include "lwip/netif.h"
#include "rosette/platform/platform.hpp"

namespace rosette::net::lwip {

/**
 * @brief Starts the driver and fills in the netif; netif_add() calls it once.
 *
 * Sets `hwaddr`, `hwaddr_len`, `mtu`, `output` (etharp_output), `output_ip6`
 * (ethip6_output), `linkoutput`, the flags NETIF_FLAG_BROADCAST, _ETHARP,
 * _ETHERNET, _IGMP, and _MLD6, and, when the MAC filters multicast, the
 * `igmp_mac_filter` and `mld_mac_filter` callbacks. `linkoutput` is done with
 * the pbuf when it returns. The link starts down; board_netif_link_up()
 * reports it.
 *
 * @param[in,out] netif The board's one interface.
 * @return ERR_OK, or ERR_IF when the hardware did not start.
 *
 * References: lwIP 2.2.1 netif.h, netif_init_fn.
 */
err_t board_netif_init(netif* netif) noexcept;

/**
 * @brief Hands received frames to `netif->input`, up to a bounded number.
 *
 * A pbuf may wrap the driver's own buffer: Rosette's sockets copy out of it
 * before `input` returns, and lwIP copies what it keeps longer.
 *
 * @param[in,out] netif The interface board_netif_init() filled in.
 * @return True when frames may still be waiting, so the caller polls again
 *   before it sleeps; false when none is.
 */
bool board_netif_poll(netif* netif) noexcept;

/// @brief Whether the driver has a link (Ethernet carrier, Wi-Fi association); may be slow.
bool board_netif_link_up() noexcept;

/**
 * @brief Names the event to signal when a frame arrives.
 *
 * @param[in] event Outlives its registration; replaces the one before it.
 */
void board_netif_set_receive_event(rosette::platform::Event* event) noexcept;

}  // namespace rosette::net::lwip

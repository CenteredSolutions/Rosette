// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file ports/net/lwip/stack.hpp
 * @brief lwIP running on the caller's task: start it, step it, and sleep until it has work.
 *
 * lwIP has no thread here. It advances whenever the network task calls
 * service(), which the socket provider does on every receive and wait
 * (socket.cpp) and the board network on every poll (board_network.cpp):
 *
 *     MAC interrupt ── signals ──> Event ── ends ──> wait_for_frame()
 *                                                         │ service()
 *     MAC receive ring ── board_netif_poll() ──> lwIP ──> socket's receive ring
 *
 * While the application computes, received frames wait in the MAC's ring, so
 * that ring is sized for the longest gap between two socket calls.
 *
 * Concurrency: one task calls everything in this port, the rule every
 * Rosette backend has for its socket calls (docs/configuration.md).
 */

#include <cstdint>

#include "lwip/netif.h"
#include "rosette/platform/platform.hpp"

namespace rosette::net::lwip {

/**
 * @brief Initialises lwIP and adds the board's interface, up but without an address.
 *
 * @param[in] hostname The DHCP host name; outlives the program.
 * @return The interface, or null when the board's driver did not start.
 */
netif* start_stack(const char* hostname) noexcept;

/// @brief Whether start_stack() has succeeded.
bool stack_started() noexcept;

/**
 * @brief Delivers received frames and runs the lwIP timers that are due.
 *
 * @return True when the driver may still hold frames.
 */
bool service() noexcept;

/**
 * @brief Makes @p event the one a received frame signals, then services the stack.
 *
 * Frames that arrived while another event was registered are delivered here,
 * so a caller that checks its sockets after this call and then sleeps in
 * wait_for_frame() misses none.
 */
void listen_with(rosette::platform::Event& event) noexcept;

/**
 * @brief Sleeps until @p event is signaled or @p timeout_ms passes, running lwIP's timers.
 *
 * @param[in] event      The event given to listen_with().
 * @param[in] timeout_ms Longest sleep; platform::kWaitForever blocks. A due
 *   lwIP timer ends the sleep early.
 * @return True when the event was signaled or frames were already waiting.
 */
bool wait_for_frame(rosette::platform::Event& event, uint32_t timeout_ms) noexcept;

}  // namespace rosette::net::lwip

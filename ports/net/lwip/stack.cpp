// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/lwip/stack.cpp
 * @brief lwIP stepped by the network task, and the platform functions lwIP calls; see stack.hpp.
 */

#include "ports/net/lwip/stack.hpp"

#include <cstdio>

#include "lwip/init.h"
#include "lwip/sys.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"
#include "ports/net/lwip/board_netif.hpp"

namespace rosette::net::lwip {
namespace {

namespace pf = rosette::platform;

netif g_netif;
bool g_started = false;

}  // namespace

netif* start_stack(const char* hostname) noexcept {
    lwip_init();
    if (netif_add(&g_netif, nullptr, nullptr, nullptr, nullptr, &board_netif_init, &ethernet_input)
        == nullptr) {
        return nullptr;
    }

    netif_set_hostname(&g_netif, hostname);
    netif_set_default(&g_netif);
    netif_set_up(&g_netif);
    g_started = true;
    return &g_netif;
}

bool stack_started() noexcept {
    return g_started;
}

bool service() noexcept {
    if (!g_started) {
        return false;
    }

    const bool more = board_netif_poll(&g_netif);
    sys_check_timeouts();
    return more;
}

void listen_with(pf::Event& event) noexcept {
    board_netif_set_receive_event(&event);
    (void)service();
}

bool wait_for_frame(pf::Event& event, uint32_t timeout_ms) noexcept {
    if (service()) {
        return true;
    }

    const uint32_t timer_ms = g_started ? sys_timeouts_sleeptime() : pf::kWaitForever;
    const bool signaled = event.wait_for(timer_ms < timeout_ms ? timer_ms : timeout_ms);
    (void)service();
    return signaled;
}

}  // namespace rosette::net::lwip

/// @brief lwIP's clock, in milliseconds; it wraps, which lwIP's timers expect.
extern "C" u32_t sys_now(void) {
    return rosette::platform::monotonic_ms();
}

/**
 * @brief xorshift32 seeded from the boot nonce, so two boards reset together draw differently.
 *
 * Not a cryptographic generator: with TCP and DNS off, lwIP draws only
 * transaction IDs, link-local candidates, ephemeral ports, and delays.
 *
 * References: G. Marsaglia, "Xorshift RNGs", J. Stat. Software 8(14), 2003.
 */
extern "C" uint32_t rosette_lwip_random(void) {
    static uint32_t state = 0u;
    if (state == 0u) {
        const uint32_t seed = rosette::platform::boot_nonce()
                              ^ static_cast<uint32_t>(rosette::platform::monotonic_us());
        state = seed != 0u ? seed : 0x9E3779B9u;
    }

    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

extern "C" void rosette_lwip_assert_failed(const char* message, const char* file, int line) {
    std::printf("[lwip] assertion failed: %s (%s:%d)\n", message, file, line);
    for (;;) {
    }
}

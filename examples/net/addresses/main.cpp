// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/net/addresses/main.cpp
 * @brief Runs one NetworkConfig from networks.hpp and prints the board's addresses as they change.
 *
 * Addresses change while a firmware runs: a DHCP server appears, a cable
 * moves, a router advertises a prefix. So nothing here waits for "the"
 * address. The loop steps the network, looks at what the board holds now, and
 * reports a change:
 *
 *     sleep (at most 100 ms) ─> poll_board_network() ─> addresses changed? ─> print
 *            ^                                                                  │
 *            └──────────────────────────────────────────────────────────────────┘
 *
 * Try it with the DHCP server off, then turn the server on:
 *
 *     [addresses] ready: 192.168.1.50/24 static
 *     [addresses] ready: 192.168.1.117/24 dhcp
 */

#include <cstdio>
#include <cstring>

#include "board.h"
#include "networks.hpp"
#include "rosette/net/board_network.hpp"
#include "rosette/net/inet.h"
#include "rosette/platform/platform.hpp"

namespace {

namespace net = rosette::net;
namespace pf = rosette::platform;

/// Longest sleep between network steps, so a change shows within a tenth of a second.
constexpr uint32_t kStepMs = 100u;
/// Room for one IPv4 address and three IPv6 ones, each with its prefix and source.
constexpr std::size_t kTextBytes = 256u;

/// @brief The method an address came from, as the console names it.
const char* source_name(net::AddressSource source) {
    switch (source) {
        case net::AddressSource::manual:
            return "static";
        case net::AddressSource::dhcp:
            return "dhcp";
        case net::AddressSource::zeroconf:
            return "link-local";
        default:
            return "slaac";
    }
}

/// @brief Appends each address of one family to @p text as ` <address>/<prefix> <source>`.
void append_addresses(net::SocketDomain domain, const net::FamilyAddressSnapshot& family,
                      char* text) {
    for (const net::AddressEntry& entry : family.addresses) {
        net::SocketAddress address{};
        address.domain = domain;
        address.address = entry.address;
        char written[48];
        (void)net::inet::ntop(address, written, sizeof(written));
        const std::size_t used = std::strlen(text);
        std::snprintf(text + used, kTextBytes - used, " %s/%u %s", written, entry.prefix_len,
                      source_name(family.source));
    }
}

/// @brief Starts the network the build chose, then reports its addresses for ever.
void run_addresses() {
    pf::sleep_ms(1500u);  // give a USB console time to enumerate
    if (net::bring_up_board_network("rosette-addresses", networks::ADDRESSES_NETWORK)
        == net::BringUpResult::unsupported_config) {
        return;  // bring-up printed what this board cannot run
    }

    pf::Event wake;
    net::SocketProvider& sockets = net::board_socket_provider();
    sockets.set_receive_event(&wake);

    char shown[kTextBytes] = "";
    for (;;) {
        // No sockets to watch: this is the loop's sleep, and lwIP does its work in it.
        sockets.wait_readable(nullptr, 0u, wake, kStepMs);
        net::poll_board_network(pf::monotonic_ms());

        const net::AddressSnapshot& held = net::board_address_snapshot();
        char text[kTextBytes] = "";
        std::strcpy(text, net::board_network_ready() ? "ready:" : "not ready:");
        append_addresses(net::SocketDomain::ipv4, held.v4, text);
        append_addresses(net::SocketDomain::ipv6, held.v6, text);
        if (std::strcmp(text, shown) != 0) {
            std::strcpy(shown, text);
            std::printf("[addresses] %s\n", text);
        }
    }
}

}  // namespace

int main() {
    board_init();
    pf::run_main_task(&run_addresses);
    return 0;
}

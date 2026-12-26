// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file examples/net/addresses/networks.hpp
 * @brief Four ways to give a board its addresses, each a NetworkConfig to copy into a firmware.
 *
 * `v4` and `v6` list methods in preference order. The first that yields an
 * address holds it, and while a later one does, the earlier ones are still
 * tried, so a DHCP server that starts after the board takes over.
 *
 * Every config here sets `ready_timeout_ms = 0`: bring-up starts the network
 * and returns, and the main loop finishes the work in poll_board_network().
 *
 * | Config                | IPv4                             | IPv6                      |
 * | --------------------- | -------------------------------- | ------------------------- |
 * | `kDhcpThenStatic`     | DHCP, else `kFixedAddress`       | none                      |
 * | `kDhcpThenLinkLocal`  | DHCP, else 169.254.x.x           | none                      |
 * | `kStaticOnly`         | `kFixedAddress`                  | none                      |
 * | `kIpv4AndIpv6`        | DHCP, else 169.254.x.x           | link-local, then a global |
 */

#include "rosette/net/network_config.hpp"

namespace networks {

namespace net = rosette::net;

/// Change this to a free address outside the DHCP server's range on your network.
inline constexpr net::StaticIpv4 kFixedAddress{
    .address = {192, 168, 1, 50},
    .prefix_len = 24,
    .gateway = {192, 168, 1, 1},
};

/// A product that must be reachable at a known address when its network has no DHCP server.
inline constexpr net::NetworkConfig kDhcpThenStatic{
    .v4 = {net::Method::dhcp, net::Method::static_ipv4},
    .static_v4 = kFixedAddress,
    .ready_timeout_ms = 0,
};

/// A board plugged straight into a PC: both ends pick a 169.254.x.x address. This is the default.
inline constexpr net::NetworkConfig kDhcpThenLinkLocal{
    .v4 = {net::Method::dhcp, net::Method::ipv4_link_local},
    .ready_timeout_ms = 0,
};

/// A network whose addresses are planned by hand.
inline constexpr net::NetworkConfig kStaticOnly{
    .v4 = {net::Method::static_ipv4},
    .static_v4 = kFixedAddress,
    .ready_timeout_ms = 0,
};

/// @brief Ready once the board holds an address of each family.
inline bool both_families(const net::AddressSnapshot& addresses) {
    return addresses.v4.has_address() && addresses.v6.has_address();
}

/**
 * IPv4 and IPv6 side by side. Without a router the board has its link-local
 * fe80:: address; a router's advertisement adds a global one. Not for the
 * W5100S and W5500, which have no IPv6: bring-up refuses the config there.
 */
inline constexpr net::NetworkConfig kIpv4AndIpv6{
    .v4 = {net::Method::dhcp, net::Method::ipv4_link_local},
    .v6 = {net::Method::slaac},
    .ready_when = both_families,
    .ready_timeout_ms = 0,
};

}  // namespace networks

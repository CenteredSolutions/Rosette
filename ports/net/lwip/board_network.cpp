// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/lwip/board_network.cpp
 * @brief The board network on lwIP; see rosette/net/board_network.hpp.
 *
 * lwIP runs the addressing itself: DHCPv4, IPv4 link-local, a fixed address,
 * and IPv6 SLAAC. The board network starts what the NetworkConfig lists and
 * reads the netif back into the AddressSnapshot every backend reports.
 *
 * IPv4 lists it runs:
 *
 *   {dhcp}                    DHCP alone, retried for ever
 *   {dhcp, ipv4_link_local}   link-local after kDiscoversBeforeFallback
 *                             unanswered DISCOVERs (about 6 s); DHCP goes on
 *                             at most a minute apart, and a lease replaces
 *                             the link-local address (RFC 3927 §1.9)
 *   {dhcp, static_ipv4}       the fixed address, with the same timing: DHCP goes
 *                             on, and a lease replaces the fixed address
 *   {ipv4_link_local}         link-local alone
 *   {static_ipv4}             the fixed address
 *
 * Any other order is refused with ConfigError::unsupported_order. lwIP paces
 * its own DHCP retries, so NetworkConfig::upgrade_probe_ms has no effect.
 *
 * Concurrency: everything runs on the network task (stack.hpp).
 */

#include "rosette/net/board_network.hpp"

#include <array>
#include <cstdio>
#include <cstring>

#include "lwip/autoip.h"
#include "lwip/dhcp.h"
#include "ports/net/lwip/board_netif.hpp"
#include "ports/net/lwip/socket.hpp"
#include "ports/net/lwip/stack.hpp"
#include "rosette/net/inet.h"
#include "rosette/net/sntp_client.hpp"
#include "rosette/platform/platform.hpp"

/// Compared with lwIP's count of DISCOVERs sent, an octet; lwipopts.h.
unsigned short rosette_lwip_autoip_after_tries = 256u;

namespace rosette::net::lwip {
namespace {

namespace pf = rosette::platform;

/// Unanswered DISCOVERs before the method after DHCP starts: lwIP waits 2 s after the first and
/// 4 s after the next.
constexpr unsigned short kDiscoversBeforeFallback = 2u;
/// How often the driver is asked for its link; an MDIO read takes tens of microseconds.
constexpr uint32_t kLinkPollMs = 250u;
/// Interval between progress lines while bring-up waits.
constexpr uint32_t kProgressPeriodMs = 2000u;

/// NTP servers from the last DHCP reply (option 42), written by dhcp_set_ntp_servers().
std::array<std::array<uint8_t, 4>, 2> g_ntp_servers{};
uint8_t g_ntp_server_count = 0u;

std::array<uint8_t, 4> octets(const ip4_addr_t& address) noexcept {
    std::array<uint8_t, 4> out{};
    std::memcpy(out.data(), &address.addr, out.size());
    return out;
}

ip4_addr_t to_ip4(const std::array<uint8_t, 4>& bytes) noexcept {
    ip4_addr_t out{};
    std::memcpy(&out.addr, bytes.data(), bytes.size());
    return out;
}

/// @brief Refuses the method lists lwIP does not run in the order given (see the file comment).
ConfigError check_stack_order(const NetworkConfig& config) noexcept {
    const Method first = config.v4[0];
    const Method second = config.v4[1];
    const bool fallback = first == Method::dhcp
                          && (second == Method::ipv4_link_local || second == Method::static_ipv4);
    const bool v4_ok = (second == Method::none || fallback) && config.v4[2] == Method::none;
    return v4_ok ? ConfigError::none : ConfigError::unsupported_order;
}

/// @brief The one socket provider; it holds no state, so it is valid before bring-up too.
LwipSocketProvider& socket_provider() noexcept {
    static LwipSocketProvider provider;
    return provider;
}

/// @brief The board's interface with the addressing the config asked for, and its snapshot.
class BoardNetwork {
public:
    explicit BoardNetwork(const NetworkConfig& config) noexcept
        : config_(config), sntp_(socket_provider(), config.time, wall_clock_for_sntp()) {}

    void start(const char* hostname) noexcept;

    /// @brief One step: lwIP, the link, the snapshot, then the SNTP client.
    void poll(uint32_t now_ms) noexcept {
        if (netif_ == nullptr) {
            return;
        }

        (void)service();
        fall_back_to_static();
        if (now_ms - link_polled_ms_ >= kLinkPollMs) {
            link_polled_ms_ = now_ms;
            follow_link();
        }

        refresh_snapshot();
        sntp_.poll(now_ms, snapshot_);
    }

    bool ready() const noexcept { return netif_ != nullptr && config_.ready_when(snapshot_); }
    const AddressSnapshot& snapshot() const noexcept { return snapshot_; }

    /// @brief One `[net]` line naming what bring-up is waiting for.
    void print_progress() const noexcept {
        if (netif_ == nullptr) {
            std::printf("[net] the network interface did not start\n");
        } else {
            std::printf("[net] waiting for %s\n", netif_is_link_up(netif_) ? "an address" : "link");
        }
    }

private:
    void fall_back_to_static() noexcept;
    void hold_static_address() noexcept;
    void follow_link() noexcept;
    void refresh_snapshot() noexcept;
    void refresh_ipv4() noexcept;
    void refresh_ipv6() noexcept;

    NetworkConfig config_;
    SntpClient sntp_;
    netif* netif_ = nullptr;
    uint32_t link_polled_ms_ = 0u;
    AddressSnapshot snapshot_{};
};

/**
 * @brief Starts lwIP on the board's driver and the addressing the config lists.
 *
 * DHCP and link-local may start before the link: lwIP restarts them when it
 * comes up.
 */
void BoardNetwork::start(const char* hostname) noexcept {
    netif_ = start_stack(hostname);
    if (netif_ == nullptr) {
        return;
    }

    follow_link();
    if (lists_method(config_.v6, Method::slaac)) {
        netif_create_ip6_linklocal_address(netif_, 1u);
        netif_set_ip6_autoconfig_enabled(netif_, 1u);
    }

    switch (config_.v4[0]) {
        case Method::dhcp:
            if (config_.v4[1] == Method::ipv4_link_local) {
                rosette_lwip_autoip_after_tries = kDiscoversBeforeFallback;
            }

            (void)dhcp_start(netif_);
            break;
        case Method::ipv4_link_local:
            (void)autoip_start(netif_);
            break;
        default:
            hold_static_address();
            break;
    }

    const u8_t* mac = netif_->hwaddr;
    std::printf("[net] lwIP on %02x:%02x:%02x:%02x:%02x:%02x\n", mac[0], mac[1], mac[2], mac[3],
                mac[4], mac[5]);
}

/// @brief Puts the config's fixed address on the interface.
void BoardNetwork::hold_static_address() noexcept {
    const StaticIpv4& fixed = config_.static_v4;
    const ip4_addr_t address = to_ip4(fixed.address);
    const ip4_addr_t mask = to_ip4(Ipv4PrefixToMask(fixed.prefix_len));
    const ip4_addr_t gateway = to_ip4(fixed.gateway);
    netif_set_addr(netif_, &address, &mask, &gateway);
}

/**
 * @brief For `{dhcp, static_ipv4}`: holds the fixed address while no DHCP server answers.
 *
 * lwIP counts its unanswered DISCOVERs and starts over when the link returns
 * or a lease ends. It sends them from 0.0.0.0 whatever address the interface
 * holds, so DHCP goes on beside the fixed address, and a lease overwrites it.
 *
 * Verification:
 * - Correct means: the fixed address is held about 6 s after the link comes
 *   up with no DHCP server, and a server that appears later replaces it with
 *   its lease (RFC 2131 §4.4.1).
 * - Covered by: tests/lwip_tap/run_net_examples_tap.py.
 */
void BoardNetwork::fall_back_to_static() noexcept {
    if (config_.v4[0] != Method::dhcp || config_.v4[1] != Method::static_ipv4) {
        return;
    }

    const dhcp* const client = netif_dhcp_data(netif_);
    if (client != nullptr && client->tries > kDiscoversBeforeFallback
        && dhcp_supplied_address(netif_) == 0u) {
        hold_static_address();
    }
}

/// @brief Tells lwIP when the driver's link changed; it renews DHCP and repeats DAD on link-up.
void BoardNetwork::follow_link() noexcept {
    const bool up = board_netif_link_up();
    if (up && !netif_is_link_up(netif_)) {
        netif_set_link_up(netif_);
    } else if (!up && netif_is_link_up(netif_)) {
        netif_set_link_down(netif_);
    }
}

/**
 * @brief Rebuilds the snapshot from the netif; it lists no address while the link is down.
 *
 * Verification:
 * - Correct means: an IPv6 address is listed only after duplicate address
 *   detection (RFC 4862 §5.4), and a DHCP lease is listed with source `dhcp`
 *   and the servers of its option 42 (RFC 2132 §8.3).
 * - Covered by: tests/lwip_tap/run_lwip_tap.py.
 */
void BoardNetwork::refresh_snapshot() noexcept {
    snapshot_.active = true;
    snapshot_.v4.addresses.clear();
    snapshot_.v6.addresses.clear();
    if (netif_is_link_up(netif_)) {
        refresh_ipv4();
        refresh_ipv6();
    }

    snapshot_.v4.state = snapshot_.v4.has_address() ? AddressPhase::bound : AddressPhase::acquiring;
    snapshot_.v6.state = snapshot_.v6.has_address() ? AddressPhase::bound : AddressPhase::idle;
    snapshot_.assigned = snapshot_.v4.has_address() || snapshot_.v6.has_address();
    snapshot_.ntp_servers_v4 = g_ntp_servers;
    snapshot_.ntp_server_count = g_ntp_server_count;
}

void BoardNetwork::refresh_ipv4() noexcept {
    const ip4_addr_t& held = *netif_ip4_addr(netif_);
    if (ip4_addr_isany_val(held)) {
        return;
    }

    std::array<uint8_t, 16> address{};
    std::memcpy(address.data(), &held.addr, 4u);
    (void)snapshot_.v4.addresses.add(AddressFamily::ipv4, address,
                                     Ipv4MaskToPrefix(octets(*netif_ip4_netmask(netif_))));
    // A lease still being confirmed after a link loss is DHCP's, though
    // dhcp_supplied_address() does not yet say so.
    const bool fixed = lists_method(config_.v4, Method::static_ipv4)
                       && octets(held) == config_.static_v4.address
                       && dhcp_supplied_address(netif_) == 0u;
    snapshot_.v4.source = fixed                                   ? AddressSource::manual
                          : autoip_supplied_address(netif_) != 0u ? AddressSource::zeroconf
                                                                  : AddressSource::dhcp;
}

void BoardNetwork::refresh_ipv6() noexcept {
    snapshot_.v6.source = AddressSource::slaac;
    for (int i = 0; i < LWIP_IPV6_NUM_ADDRESSES; ++i) {
        const u8_t state = netif_ip6_addr_state(netif_, i);
        if (!ip6_addr_isvalid(state)) {
            continue;
        }

        std::array<uint8_t, 16> address{};
        std::memcpy(address.data(), netif_ip6_addr(netif_, i)->addr, address.size());
        (void)snapshot_.v6.addresses.add(AddressFamily::ipv6, address, 64u, kInfiniteLifetime,
                                         kInfiniteLifetime, !ip6_addr_ispreferred(state));
    }
}

/// @brief Prints every address the board holds, one `[net]` line each.
void print_addresses(const AddressSnapshot& snapshot) noexcept {
    for (const AddressEntry& entry : snapshot.v4.addresses) {
        const auto& a = entry.address;
        std::printf("[net] address %u.%u.%u.%u/%u\n", a[0], a[1], a[2], a[3], entry.prefix_len);
    }

    for (const AddressEntry& entry : snapshot.v6.addresses) {
        char text[48];
        if (inet::ntop6(entry.address.data(), text, sizeof(text)) != nullptr) {
            std::printf("[net] IPv6 address %s/%u\n", text, entry.prefix_len);
        }
    }
}

/// @brief Steps the network until its ready predicate holds or @p timeout_ms passes.
BringUpResult wait_until_ready(BoardNetwork& network, uint32_t timeout_ms) noexcept {
    static pf::Event frame_arrived;
    const uint32_t start = pf::monotonic_ms();
    uint32_t next_note = start + kProgressPeriodMs;
    listen_with(frame_arrived);
    for (;;) {
        const uint32_t now = pf::monotonic_ms();
        network.poll(now);
        if (network.ready()) {
            print_addresses(network.snapshot());
            return BringUpResult::ready;
        }

        if (timeout_ms != pf::kWaitForever && now - start >= timeout_ms) {
            std::printf("[net] not ready after %lu ms; still trying\n",
                        static_cast<unsigned long>(timeout_ms));
            return BringUpResult::timed_out;
        }

        if (static_cast<int32_t>(now - next_note) >= 0) {
            next_note += kProgressPeriodMs;
            network.print_progress();
        }

        (void)wait_for_frame(frame_arrived, 50u);
    }
}

BoardNetwork* g_network = nullptr;

}  // namespace
}  // namespace rosette::net::lwip

/// @brief lwIP's DHCP client reports the servers of option 42 here (LWIP_DHCP_GET_NTP_SRV).
extern "C" void dhcp_set_ntp_servers(u8_t count, const ip4_addr_t* servers) {
    using namespace rosette::net::lwip;
    g_ntp_server_count = count < g_ntp_servers.size() ? count : uint8_t{g_ntp_servers.size()};
    for (uint8_t i = 0u; i < g_ntp_server_count; ++i) {
        g_ntp_servers[i] = octets(servers[i]);
    }
}

namespace rosette::net {

using lwip::BoardNetwork;
using lwip::g_network;

NetworkCapabilities board_network_capabilities() noexcept {
    NetworkCapabilities capabilities{};
    capabilities.v4 = {Method::dhcp, Method::ipv4_link_local, Method::static_ipv4};
    capabilities.v6 = {Method::slaac};
    return capabilities;
}

NetworkConfig board_default_network() noexcept {
    NetworkConfig config{};
    config.v6 = {Method::slaac};
    return config;
}

BringUpResult bring_up_board_network(const char* hostname, const NetworkConfig& config) noexcept {
    if (g_network != nullptr) {
        return g_network->ready() ? BringUpResult::ready : BringUpResult::timed_out;
    }

    ConfigError error = check_config(config, board_network_capabilities());
    if (error == ConfigError::none) {
        error = lwip::check_stack_order(config);
    }

    if (error != ConfigError::none) {
        std::printf("[net] network config refused: %s\n", describe(error));
        return BringUpResult::unsupported_config;
    }

    static BoardNetwork network(config);
    g_network = &network;
    network.start(hostname != nullptr ? hostname : "rosette");
    return lwip::wait_until_ready(network, config.ready_timeout_ms);
}

void poll_board_network(uint32_t now_ms) noexcept {
    if (g_network != nullptr) {
        g_network->poll(now_ms);
    }
}

bool board_network_ready() noexcept {
    return g_network != nullptr && g_network->ready();
}

NetworkWatch board_network_watch() noexcept {
    return {poll_board_network, board_network_ready, board_address_snapshot};
}

SocketProvider& board_socket_provider() noexcept {
    return lwip::socket_provider();
}

const AddressSnapshot& board_address_snapshot() noexcept {
    static const AddressSnapshot kNone{};
    return g_network != nullptr ? g_network->snapshot() : kNone;
}

uint32_t board_ipv4_address() noexcept {
    const FamilyAddressSnapshot& v4 = board_address_snapshot().v4;
    if (!v4.has_address()) {
        return 0u;
    }

    const auto& a = v4.address();
    return (uint32_t{a[0]} << 24) | (uint32_t{a[1]} << 16) | (uint32_t{a[2]} << 8) | uint32_t{a[3]};
}

uint32_t board_send_timeouts() noexcept {
    return 0u;
}

NetworkBufferUse board_network_buffer_use() noexcept {
    // Frames stay in the driver's own ring, so there is no shared pool to report.
    return {0u, 0u, lwip::receive_ring_drops()};
}

}  // namespace rosette::net

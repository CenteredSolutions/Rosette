// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/net/udp_poll_many/main.cpp
 * @brief Two UDP services over IPv4 and IPv6, served by one loop from one list of sockets.
 *
 * | Port | Service | Answer                             |
 * | ---- | ------- | ---------------------------------- |
 * | 7002 | echo    | the datagram itself                |
 * | 7003 | counter | how many datagrams it has answered |
 *
 * One wait covers the whole list, and each pass then takes at most one
 * datagram from every socket:
 *
 *     ┌─> wait_readable(all)     sleep until any socket has a datagram
 *     │   poll_board_network()
 *     └── for each listener: poll()     open it, or answer one datagram
 *
 * One datagram per socket per pass is what makes the loop fair: a port under
 * a flood is served once a pass, and so is the quiet one beside it.
 *
 * A listener is one socket, and opening it is a step of its state machine
 * like any other: it is `closed` until the network is ready, and returns to
 * `closed` if its socket fails. The list holds one listener per service, or
 * one per service and family where the board's sockets carry a single family
 * (SocketProvider::dual_stack_sockets()): four sockets on a W6100.
 */

#include <array>
#include <cstdio>
#include <memory>

#include "board.h"
#include "rosette/net/board_network.hpp"
#include "rosette/platform/platform.hpp"

namespace {

namespace net = rosette::net;
namespace pf = rosette::platform;

/// Longest sleep, so DHCP and the link are looked after on a quiet network.
constexpr uint32_t kIdleMs = 100u;
constexpr std::size_t kReceiveBytes = 2048u;

std::array<uint8_t, 1472> g_datagram;

/// @brief Port 7002: returns the datagram to its sender.
void answer_echo(net::Socket& socket, const net::SocketAddress& from, std::size_t length) {
    (void)socket.send_to(g_datagram.data(), length, from);
}

/// @brief Port 7003: tells the sender how many datagrams this service has answered.
void answer_counter(net::Socket& socket, const net::SocketAddress& from, std::size_t) {
    static unsigned long answered = 0u;
    char reply[24];
    const int length = std::snprintf(reply, sizeof(reply), "%lu\n", ++answered);
    (void)socket.send_to(reply, static_cast<std::size_t>(length), from);
}

/// One socket of one service. A null socket is the `closed` state.
struct Listener {
    uint16_t port;
    net::SocketDomain domain;
    void (*answer)(net::Socket& socket, const net::SocketAddress& from, std::size_t length);
    std::unique_ptr<net::Socket> socket{};

    void poll();
    void open();
};

/// @brief One step: opens the socket, or answers one datagram.
void Listener::poll() {
    if (!socket) {
        if (net::board_network_ready()) {
            open();
        }

        return;
    }

    net::SocketAddress from{};
    const std::ptrdiff_t length = socket->recv_from(g_datagram.data(), g_datagram.size(), &from);
    if (length >= 0) {
        answer(*socket, from, static_cast<std::size_t>(length));
    } else if (socket->last_error() != net::SocketError::would_block) {
        socket.reset();
    }
}

/// @brief Opens a socket that never blocks; it stays null when the board has none to give.
void Listener::open() {
    socket = net::board_socket_provider().open(domain);
    if (!socket) {
        return;
    }

    (void)socket->set_receive_buffer_size(kReceiveBytes);
    (void)socket->set_receive_timeout(0u);
    net::SocketAddress local{};
    local.domain = domain;
    local.port = port;
    if (socket->bind(local) != 0) {
        socket.reset();
    }
}

Listener g_listeners[] = {
    {7002u, net::SocketDomain::ipv4, answer_echo},
    {7003u, net::SocketDomain::ipv4, answer_counter},
    {7002u, net::SocketDomain::ipv6, answer_echo},
    {7003u, net::SocketDomain::ipv6, answer_counter},
};

/// @brief The listeners this board needs: the IPv6 half only where IPv6 has sockets of its own.
std::size_t listener_count() {
    const bool runs_ipv6 = net::board_default_network().v6[0] != net::Method::none;
    return runs_ipv6 && !net::board_socket_provider().dual_stack_sockets() ? 4u : 2u;
}

/// @brief Starts the network without waiting for it, then serves the list for ever.
void run_udp_poll_many() {
    net::NetworkConfig network = net::board_default_network();
    network.ready_timeout_ms = 0u;
    network.time.enabled = false;  // an SNTP exchange holds the loop for up to 200 ms
    (void)net::bring_up_board_network("rosette-udp-many", network);

    pf::Event wake;
    net::SocketProvider& sockets = net::board_socket_provider();
    sockets.set_receive_event(&wake);

    const std::size_t count = listener_count();
    for (;;) {
        net::Socket* watch[4] = {};  // a closed listener's entry is null, which the wait skips
        for (std::size_t i = 0u; i < count; ++i) {
            watch[i] = g_listeners[i].socket.get();
        }

        sockets.wait_readable(watch, count, wake, kIdleMs);
        net::poll_board_network(pf::monotonic_ms());
        for (std::size_t i = 0u; i < count; ++i) {
            g_listeners[i].poll();
        }
    }
}

}  // namespace

int main() {
    board_init();
    pf::run_main_task(&run_udp_poll_many);
    return 0;
}

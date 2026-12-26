// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/net/udp_poll/main.cpp
 * @brief One UDP socket, polled from a loop that also has work due every 10 ms.
 *
 * The socket is never waited for. Each pass of the loop does at most one
 * piece of each job and goes on, so traffic cannot hold up the 10 ms work and
 * the 10 ms work cannot lose the network:
 *
 *     ┌─> wait_readable()       sleep until a datagram, or until the work is due
 *     │   poll_board_network()  DHCP renewal, link changes
 *     │   poll_socket()         open it, or answer one datagram
 *     └── do_periodic_work()    when it is due
 *
 * poll_socket() is a state machine of two states:
 *
 *                   network ready, socket opened
 *         ┌────────┐ ─────────────────────────> ┌──────┐
 *         │ closed │                            │ open │ ──┐ one datagram answered,
 *         └────────┘ <───────────────────────── └──────┘ <─┘ or none waiting
 *                         the socket failed
 *
 * Any datagram to UDP port 7001 is answered with how the 10 ms work is
 * keeping up:
 *
 *     $ echo hi | nc -u -w1 192.168.1.57 7001
 *     runs=5210 latest_ms=1
 *
 * `latest_ms` is the longest the work has started after it was due.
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

constexpr uint16_t kPort = 7001u;
constexpr uint32_t kWorkPeriodMs = 10u;
/// Receive memory to ask for: one full Ethernet datagram and its header.
constexpr std::size_t kReceiveBytes = 2048u;

/// The socket; null is the state machine's `closed` state.
std::unique_ptr<net::Socket> g_socket;

uint32_t g_work_runs = 0u;
uint32_t g_work_latest_ms = 0u;

/**
 * @brief Asks the board for a UDP socket on @p port that never blocks.
 *
 * @return The socket, or null when the board has none free or the port is taken.
 */
std::unique_ptr<net::Socket> open_socket(uint16_t port) {
    std::unique_ptr<net::Socket> socket = net::board_socket_provider().open();
    if (!socket) {
        return nullptr;
    }

    // Before bind(): that is when a WIZnet chip assigns its receive memory.
    (void)socket->set_receive_buffer_size(kReceiveBytes);
    net::SocketAddress local{};
    local.port = port;
    if (socket->bind(local) != 0) {
        return nullptr;
    }

    (void)socket->set_receive_timeout(0u);  // recv_from() returns at once, data or not
    return socket;
}

/// @brief One step of the socket's state machine: opens it, or answers one datagram.
void poll_socket() {
    if (!g_socket) {
        if (net::board_network_ready()) {
            g_socket = open_socket(kPort);
        }

        return;
    }

    std::array<uint8_t, 64> request;
    net::SocketAddress from{};
    if (g_socket->recv_from(request.data(), request.size(), &from) >= 0) {
        char reply[48];
        const int length = std::snprintf(reply, sizeof(reply), "runs=%lu latest_ms=%lu\n",
                                         static_cast<unsigned long>(g_work_runs),
                                         static_cast<unsigned long>(g_work_latest_ms));
        (void)g_socket->send_to(reply, static_cast<std::size_t>(length), from);
    } else if (g_socket->last_error() != net::SocketError::would_block) {
        g_socket.reset();  // the chip was reset, say; the next pass opens a new one
    }
}

/// @brief Stands for the application's own work, such as reading a sensor.
void do_periodic_work(uint32_t late_ms) {
    ++g_work_runs;
    if (late_ms > g_work_latest_ms) {
        g_work_latest_ms = late_ms;
    }
}

/// @brief Starts the network without waiting for it, then runs the loop for ever.
void run_udp_poll() {
    net::NetworkConfig network = net::board_default_network();
    network.ready_timeout_ms = 0u;
    network.time.enabled = false;  // an SNTP exchange holds the loop for up to 200 ms
    (void)net::bring_up_board_network("rosette-udp-poll", network);

    pf::Event wake;
    net::SocketProvider& sockets = net::board_socket_provider();
    sockets.set_receive_event(&wake);

    uint32_t work_due = pf::monotonic_ms();
    for (;;) {
        // Returns at once while a datagram is waiting, so none is left behind.
        const uint32_t before = pf::monotonic_ms();
        const int32_t until_work = static_cast<int32_t>(work_due - before);
        net::Socket* const watch[] = {g_socket.get()};
        sockets.wait_readable(watch, 1u, wake,
                              until_work > 0 ? static_cast<uint32_t>(until_work) : 0u);

        const uint32_t now = pf::monotonic_ms();
        net::poll_board_network(now);
        poll_socket();

        const int32_t late = static_cast<int32_t>(pf::monotonic_ms() - work_due);
        if (late >= 0) {
            do_periodic_work(static_cast<uint32_t>(late));
            work_due += kWorkPeriodMs;
        }
    }
}

}  // namespace

int main() {
    board_init();
    pf::run_main_task(&run_udp_poll);
    return 0;
}

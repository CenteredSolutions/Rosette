// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/net/udp_service/main.cpp
 * @brief A UDP service of your own: MeasureService on port 7004, polled by the main loop.
 *
 *     $ echo measure | nc -u -w1 192.168.1.57 7004
 *     mean=1000
 *
 * Everything the service does over time is in its states
 * (measure_service.hpp), so the loop is the same for any service: sleep until
 * a datagram or the next step is due, then poll the network and the service.
 */

#include "board.h"
#include "measure_service.hpp"
#include "rosette/net/board_network.hpp"
#include "rosette/platform/platform.hpp"

namespace {

namespace net = rosette::net;
namespace pf = rosette::platform;

constexpr uint16_t kPort = 7004u;

/// @brief Starts the network without waiting for it, then runs the loop for ever.
void run_udp_service() {
    net::NetworkConfig network = net::board_default_network();
    network.ready_timeout_ms = 0u;
    network.time.enabled = false;  // an SNTP exchange holds the loop for up to 200 ms
    (void)net::bring_up_board_network("rosette-measure", network);

    pf::Event wake;
    net::SocketProvider& sockets = net::board_socket_provider();
    sockets.set_receive_event(&wake);

    MeasureService service(kPort);
    for (;;) {
        net::Socket* const watch[] = {service.socket()};
        sockets.wait_readable(watch, 1u, wake, service.idle_ms(pf::monotonic_ms()));

        const uint32_t now = pf::monotonic_ms();
        net::poll_board_network(now);
        service.poll(now);
    }
}

}  // namespace

int main() {
    board_init();
    pf::run_main_task(&run_udp_service);
    return 0;
}

// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/ros/rclc_udp_service/main.cpp
 * @brief A UDP service of your own beside a stock rclc node, on one loop.
 *
 * The service is MeasureService from examples/net/udp_service, unchanged: a
 * client asks for a measurement on UDP port 7004, and the node publishes the
 * latest one on /rosette/measurement every second.
 *
 *     ┌─> session.step()            network, and the rclc session's life
 *     │   rclc_executor_spin_some() ROS work; sleeps up to 5 ms for some
 *     └── service.poll()            one step of the UDP service
 *
 * Every line returns quickly, which is the whole contract. A service that
 * blocked would stop the executor, and the node with it: peers would stop
 * hearing from the board and drop it. The other way round, a datagram waits
 * at most one spin, kSpinTimeoutNs, because the executor sleeps for ROS work
 * and does not watch this socket.
 *
 * Sockets: the RTPS participant holds three, and DHCP opens another for each
 * renewal. On a chip with four (W5100S) this service would take that one, and
 * the lease would run out. So this example builds for chips with more: W5500,
 * W6100, W6300. On lwIP the count is the build's (ROSETTE_NET_RX_RINGS_KIB),
 * and must be five or more.
 *
 *     $ echo measure | nc -u -w1 192.168.1.57 7004
 *     mean=1000
 *     $ ros2 topic echo /rosette/measurement
 */

#include <cstdio>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/int32.h>

#include "board.h"
#include "examples/net/udp_service/measure_service.hpp"
#include "rosette/net/board_network.hpp"
#include "rosette/platform/platform.hpp"
#include "rosette/ros/session_supervisor.hpp"

namespace {

namespace net = rosette::net;
namespace pf = rosette::platform;
namespace ros = rosette::ros;

constexpr uint16_t kPort = 7004u;
constexpr uint64_t kPublishPeriodNs = RCL_MS_TO_NS(1000);
/// The longest a UDP datagram, or a sample that is due, waits for its turn.
constexpr int64_t kSpinTimeoutNs = RCL_MS_TO_NS(5);

rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rcl_publisher_t g_publisher;
rcl_timer_t g_timer;
rclc_executor_t g_executor;

MeasureService g_service(kPort);

/// @brief Reports a failed rcl call; returns whether it succeeded.
bool ok(rcl_ret_t ret, const char* what) {
    if (ret == RCL_RET_OK) {
        return true;
    }

    std::printf("[rclc] %s failed: %s\n", what, rcl_get_error_string().str);
    rcl_reset_error();
    return false;
}

/// @brief Publishes the UDP service's latest measurement.
void on_publish_timer(rcl_timer_t* timer, int64_t /*last_call_time*/) {
    if (timer == nullptr) {
        return;
    }

    std_msgs__msg__Int32 message{};
    message.data = g_service.last_mean();
    (void)ok(rcl_publish(&g_publisher, &message, nullptr), "rcl_publish");
}

/// @brief Builds the node, its publisher, and its timer; the supervisor calls it.
bool create_session() {
    g_support = rclc_support_t{};
    g_node = rcl_get_zero_initialized_node();
    g_publisher = rcl_get_zero_initialized_publisher();
    g_timer = rcl_get_zero_initialized_timer();
    g_executor = rclc_executor_get_zero_initialized_executor();
    g_allocator = rcl_get_default_allocator();
    return ok(rclc_support_init(&g_support, 0, nullptr, &g_allocator), "rclc_support_init")
           && ok(rclc_node_init_default(&g_node, "rclc_udp_service", "rosette", &g_support),
                 "rclc_node_init_default")
           && ok(rclc_publisher_init_default(&g_publisher, &g_node,
                                             ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
                                             "measurement"),
                 "rclc_publisher_init_default")
           && ok(rclc_timer_init_default(&g_timer, &g_support, kPublishPeriodNs, on_publish_timer),
                 "rclc_timer_init_default")
           && ok(rclc_executor_init(&g_executor, &g_support.context, 1, &g_allocator),
                 "rclc_executor_init")
           && ok(rclc_executor_add_timer(&g_executor, &g_timer), "rclc_executor_add_timer");
}

/// @brief Finalizes whatever create_session() built, in reverse order.
void destroy_session() {
    // rcl marks these warn_unused_result, which a (void) cast does not satisfy in GCC.
    rcl_ret_t discarded = rclc_executor_fini(&g_executor);
    discarded = rcl_timer_fini(&g_timer);
    discarded = rcl_publisher_fini(&g_publisher, &g_node);
    discarded = rcl_node_fini(&g_node);
    discarded = rclc_support_fini(&g_support);
    (void)discarded;
    rcl_reset_error();
}

/// @brief Runs the network, the rclc session, and the UDP service in turn for ever.
void run_rclc_udp_service() {
    net::NetworkConfig network = net::board_default_network();
    network.ready_timeout_ms = 0u;
    network.time.enabled = false;  // an SNTP exchange holds the loop for up to 200 ms
    (void)net::bring_up_board_network("rosette-rclc-udp", network);
    ros::SessionSupervisor session(net::board_network_watch(), {create_session, destroy_session});

    for (;;) {
        if (session.step(pf::monotonic_ms()) == ros::SessionState::running) {
            (void)rclc_executor_spin_some(&g_executor, kSpinTimeoutNs);
        } else {
            pf::sleep_ms(5u);
        }

        g_service.poll(pf::monotonic_ms());
    }
}

}  // namespace

int main() {
    board_init();
    pf::run_main_task(&run_rclc_udp_service);
    return 0;
}

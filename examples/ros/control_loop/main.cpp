// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/ros/control_loop/main.cpp
 * @brief rclc on one core and a 5 ms control loop on the other, with no RTOS.
 *
 * rclc runs each callback to completion, and a protocol pass on a busy
 * network can take longer than a control period. A loop that must keep its
 * period therefore cannot share a core with the executor. Here each core runs
 * one plain loop:
 *
 *     core 0  main()               network, session, executor, flash
 *     core 1  axis_loop.cpp        every 5 ms: read the request, move the axis, publish its state
 *
 * They meet only in AxisLink (axis_link.hpp), which holds the latest request
 * and the latest state. Everything else has one owner: rcl, the network, and
 * the file store belong to core 0, the axis to core 1.
 *
 * The node is /rosette/control_loop:
 *
 *   - subscribes to axis/target (std_msgs/Int32), the position to move to, in steps;
 *   - publishes axis/position (std_msgs/Int32) ten times a second;
 *   - axis/enable (std_srvs/SetBool) starts and stops motion;
 *   - axis/save (std_srvs/Trigger) writes the target to flash, and the next boot starts with it;
 *   - axis/timing (std_srvs/Trigger) reports how well the loop kept its period since the last call.
 *
 * Writing flash stops both cores, since both execute from it. axis/save
 * therefore holds the control loop up for as long as the erase and the
 * programming take, and axis/timing shows it. A machine that cannot stand
 * still for that long saves only while the axis is disabled.
 *
 *   ros2 service call /rosette/axis/enable std_srvs/srv/SetBool "{data: true}"
 *   ros2 topic pub --once /rosette/axis/target std_msgs/msg/Int32 "{data: 5000}"
 *   ros2 topic echo /rosette/axis/position
 *   ros2 service call /rosette/axis/timing std_srvs/srv/Trigger
 */

#include <cstdio>
#include <cstring>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/int32.h>
#include <std_srvs/srv/set_bool.h>
#include <std_srvs/srv/trigger.h>

#include "axis_link.hpp"
#include "axis_loop.hpp"
#include "board.h"
#include "rosette/net/board_network.hpp"
#include "rosette/platform/platform.hpp"
#include "rosette/ros/session_supervisor.hpp"
#include "rosette/storage/file_store.hpp"
#include "rosette/storage/volume.hpp"

#include "pico/stdlib.h"

namespace {

namespace pf = rosette::platform;
namespace net = rosette::net;
namespace ros = rosette::ros;
namespace storage = rosette::storage;

constexpr uint64_t kPublishPeriodNs = RCL_MS_TO_NS(100);
constexpr int64_t kSpinTimeoutNs = RCL_MS_TO_NS(100);
/// One timer, one subscription, three services.
constexpr size_t kExecutorHandles = 5u;
constexpr char kTargetKey[] = "target";

control_loop::AxisLink g_link;
/// Core 0's copy of what it last asked for; each callback changes one field and sends the whole.
control_loop::AxisRequest g_request;
storage::FileStore* g_store = nullptr;

rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rcl_publisher_t g_position_publisher;
rcl_subscription_t g_target_subscription;
rcl_timer_t g_publish_timer;
rcl_service_t g_enable_service;
rcl_service_t g_save_service;
rcl_service_t g_timing_service;
rclc_executor_t g_executor;

std_msgs__msg__Int32 g_position;
std_msgs__msg__Int32 g_target;
std_srvs__srv__SetBool_Request g_enable_request;
std_srvs__srv__SetBool_Response g_enable_response;
std_srvs__srv__Trigger_Request g_save_request;
std_srvs__srv__Trigger_Response g_save_response;
std_srvs__srv__Trigger_Request g_timing_request;
std_srvs__srv__Trigger_Response g_timing_response;
char g_timing_text[128];

/// @brief Points a response string at `text`, which must outlive the reply.
void set_text(rosidl_runtime_c__String& s, const char* text) noexcept {
    s.data = const_cast<char*>(text);  // serialization only reads it
    s.size = std::strlen(text);
    s.capacity = s.size + 1u;
}

/// @brief Timer: publishes where the axis was at its last cycle.
void on_publish(rcl_timer_t* /*timer*/, int64_t /*last_call_time*/) {
    g_position.data = g_link.state().position;
    if (rcl_publish(&g_position_publisher, &g_position, nullptr) != RCL_RET_OK) {
        rcl_reset_error();  // the next one is 100 ms away
    }
}

/// @brief axis/target: moves the axis there once enabled.
void on_target(const void* message) {
    g_request.target = static_cast<const std_msgs__msg__Int32*>(message)->data;
    g_link.set_request(g_request);
}

/// @brief axis/enable: starts or stops motion at the control core's next cycle.
void on_enable(const void* request, void* response) {
    g_request.enabled = static_cast<const std_srvs__srv__SetBool_Request*>(request)->data;
    g_link.set_request(g_request);

    auto* rs = static_cast<std_srvs__srv__SetBool_Response*>(response);
    rs->success = true;
    set_text(rs->message, g_request.enabled ? "enabled" : "disabled");
}

/// @brief axis/save: writes the target to flash; the control loop stands still meanwhile.
void on_save(const void* /*request*/, void* response) {
    const storage::FileStoreStatus status =
        g_store->put(kTargetKey, &g_request.target, sizeof(g_request.target));

    auto* rs = static_cast<std_srvs__srv__Trigger_Response*>(response);
    rs->success = status == storage::FileStoreStatus::ok;
    set_text(rs->message, storage::file_store_status_string(status));
}

/// @brief axis/timing: reports the loop's timing since the last call; succeeds if it kept up.
void on_timing(const void* /*request*/, void* response) {
    const control_loop::LoopTiming t = g_link.take_timing();
    std::snprintf(g_timing_text, sizeof(g_timing_text),
                  "cycles=%lu skipped=%lu late_max_us=%lu late_over_1ms=%lu work_max_us=%lu",
                  static_cast<unsigned long>(t.cycles), static_cast<unsigned long>(t.skipped),
                  static_cast<unsigned long>(t.late_max_us),
                  static_cast<unsigned long>(t.late_over_1ms),
                  static_cast<unsigned long>(t.work_max_us));

    auto* rs = static_cast<std_srvs__srv__Trigger_Response*>(response);
    rs->success = t.cycles > 0u && t.skipped == 0u;  // no cycles: the control core has stopped
    set_text(rs->message, g_timing_text);
}

/// @brief Whether an rcl call succeeded; prints the error when it did not.
bool ok(rcl_ret_t ret, const char* what) noexcept {
    if (ret == RCL_RET_OK) {
        return true;
    }

    std::printf("[control] %s failed: %d (%s)\n", what, static_cast<int>(ret),
                rcl_get_error_string().str);
    rcl_reset_error();
    return false;
}

/**
 * @brief Builds the rclc session; the supervisor calls it whenever the network comes up.
 *
 * Every object is zero-initialized first, so a failure part way leaves
 * destroy_session() finalizing only what was built.
 *
 * @return True when every object was created; false at the first failure (printed).
 */
bool create_session() {
    g_support = rclc_support_t{};
    g_node = rcl_get_zero_initialized_node();
    g_position_publisher = rcl_get_zero_initialized_publisher();
    g_target_subscription = rcl_get_zero_initialized_subscription();
    g_publish_timer = rcl_get_zero_initialized_timer();
    g_enable_service = rcl_get_zero_initialized_service();
    g_save_service = rcl_get_zero_initialized_service();
    g_timing_service = rcl_get_zero_initialized_service();
    g_executor = rclc_executor_get_zero_initialized_executor();
    g_allocator = rcl_get_default_allocator();

    const rosidl_message_type_support_t* int32 = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32);
    const rosidl_service_type_support_t* set_bool =
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool);
    const rosidl_service_type_support_t* trigger =
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger);

    return ok(rclc_support_init(&g_support, 0, nullptr, &g_allocator), "rclc_support_init")
           && ok(rclc_node_init_default(&g_node, "control_loop", "rosette", &g_support), "node")
           && ok(
               rclc_publisher_init_default(&g_position_publisher, &g_node, int32, "axis/position"),
               "publisher axis/position")
           && ok(rclc_subscription_init_default(&g_target_subscription, &g_node, int32,
                                                "axis/target"),
                 "subscription axis/target")
           && ok(rclc_service_init_default(&g_enable_service, &g_node, set_bool, "axis/enable"),
                 "service axis/enable")
           && ok(rclc_service_init_default(&g_save_service, &g_node, trigger, "axis/save"),
                 "service axis/save")
           && ok(rclc_service_init_default(&g_timing_service, &g_node, trigger, "axis/timing"),
                 "service axis/timing")
           && ok(
               rclc_timer_init_default(&g_publish_timer, &g_support, kPublishPeriodNs, on_publish),
               "timer")
           && ok(
               rclc_executor_init(&g_executor, &g_support.context, kExecutorHandles, &g_allocator),
               "rclc_executor_init")
           && ok(rclc_executor_add_timer(&g_executor, &g_publish_timer), "add timer")
           && ok(rclc_executor_add_subscription(&g_executor, &g_target_subscription, &g_target,
                                                on_target, ON_NEW_DATA),
                 "add axis/target")
           && ok(rclc_executor_add_service(&g_executor, &g_enable_service, &g_enable_request,
                                           &g_enable_response, on_enable),
                 "add axis/enable")
           && ok(rclc_executor_add_service(&g_executor, &g_save_service, &g_save_request,
                                           &g_save_response, on_save),
                 "add axis/save")
           && ok(rclc_executor_add_service(&g_executor, &g_timing_service, &g_timing_request,
                                           &g_timing_response, on_timing),
                 "add axis/timing");
}

/**
 * @brief Finalizes whatever create_session() built, in reverse order.
 *
 * rcl's fini calls return an error and change nothing for an object that
 * was never initialized, so this is safe after a partial create. The axis
 * is not touched: it goes on following the last request.
 */
void destroy_session() {
    // rcl marks these warn_unused_result, which a (void) cast does not satisfy in GCC.
    rcl_ret_t discarded = rclc_executor_fini(&g_executor);
    discarded = rcl_timer_fini(&g_publish_timer);
    discarded = rcl_service_fini(&g_timing_service, &g_node);
    discarded = rcl_service_fini(&g_save_service, &g_node);
    discarded = rcl_service_fini(&g_enable_service, &g_node);
    discarded = rcl_subscription_fini(&g_target_subscription, &g_node);
    discarded = rcl_publisher_fini(&g_position_publisher, &g_node);
    discarded = rcl_node_fini(&g_node);
    discarded = rclc_support_fini(&g_support);
    (void)discarded;
    rcl_reset_error();
}

}  // namespace

int main() {
    board_init();

    // Mounting may format the volume, so it comes before the control core starts.
    static storage::Volume volume;
    static storage::FileStore store(volume, "/control_loop", "", sizeof(g_request.target));
    g_store = &store;
    size_t length = 0u;
    int32_t saved = 0;
    if (store.get(kTargetKey, &saved, sizeof(saved), length) == storage::FileStoreStatus::ok
        && length == sizeof(saved)) {
        g_request.target = saved;
    }

    g_link.set_request(g_request);

    // Before the network: the loop keeps its period whether or not there is one.
    control_loop::start_axis_loop(g_link);

    // The supervisor does the waiting, so bring-up returns at once.
    net::NetworkConfig network = net::board_default_network();
    network.ready_timeout_ms = 0u;
    (void)net::bring_up_board_network("rosette-control", network);
    ros::SessionSupervisor session(net::board_network_watch(), {create_session, destroy_session});

    for (;;) {
        if (session.step(pf::monotonic_ms()) == ros::SessionState::running) {
            (void)rclc_executor_spin_some(&g_executor, kSpinTimeoutNs);
        } else {
            pf::sleep_ms(10u);
        }
    }
}

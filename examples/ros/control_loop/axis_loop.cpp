// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/ros/control_loop/axis_loop.cpp
 * @brief The control core: a fixed-period loop that owns the axis.
 *
 * The axis is simulated: each cycle it moves toward its target by at most
 * kStepsPerCycle. A real one reads its sensors and writes its driver in
 * Axis::step(), over a bus that only this core uses.
 */

#include "axis_loop.hpp"

#include <algorithm>

#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/time.h"

namespace control_loop {
namespace {

/// 2000 steps per second at the 5 ms period.
constexpr int32_t kStepsPerCycle = 10;

AxisLink* g_link = nullptr;

/// The simulated axis.
class Axis {
public:
    /// @brief One control cycle: moves toward the target while enabled, holds otherwise.
    void step(const AxisRequest& request) noexcept {
        state_.enabled = request.enabled;
        if (!request.enabled) {
            return;
        }

        // 64 bits: a target and position of opposite sign can differ by more than INT32_MAX.
        const int64_t distance = static_cast<int64_t>(request.target) - state_.position;
        state_.position +=
            static_cast<int32_t>(std::clamp<int64_t>(distance, -kStepsPerCycle, kStepsPerCycle));
    }

    /// @brief Where the axis is.
    const AxisState& state() const noexcept { return state_; }

private:
    AxisState state_;
};

/**
 * @brief Core 1's program: one cycle every kPeriodUs, for ever.
 *
 * Due times come from the previous due time and not from the end of the
 * work, so a late cycle does not shift the ones after it. A cycle later
 * than a whole period drops the ones it overran instead of running them back
 * to back, which would command the axis several steps at once.
 */
void axis_core() {
    // Lets core 0 pause this core while it writes flash, which this core executes from.
    // Without it the write goes ahead anyway, and this core crashes at its next instruction
    // fetch while ROS on core 0 carries on as if nothing had happened.
    (void)flash_safe_execute_core_init();

    Axis axis;
    uint64_t due_us = time_us_64() + kPeriodUs;
    for (;;) {
        sleep_until(from_us_since_boot(due_us));
        const uint64_t start_us = time_us_64();
        const auto late_us = static_cast<uint32_t>(start_us - due_us);

        axis.step(g_link->request());

        const auto work_us = static_cast<uint32_t>(time_us_64() - start_us);
        const uint32_t skipped = late_us / kPeriodUs;
        g_link->publish(axis.state(), late_us, work_us, skipped);
        due_us += static_cast<uint64_t>(skipped + 1u) * kPeriodUs;
    }
}

}  // namespace

void start_axis_loop(AxisLink& link) noexcept {
    g_link = &link;
    multicore_launch_core1(axis_core);
    while (!multicore_lockout_victim_is_initialized(1u)) {
        tight_loop_contents();
    }
}

}  // namespace control_loop

// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/ros/control_loop/axis_link.hpp
 * @brief What the ROS core and the control core tell each other, behind one mutex.
 *
 *     core 0 (rclc)                 AxisLink                 core 1 (every 5 ms)
 *     service, subscription --> set_request() [request] --> request()
 *     timer publishes      <-- state()       [state]   <-- publish()
 *     service axis/timing  <-- take_timing() [timing]  <-- publish()
 *
 * Each direction holds the latest value, not a queue: a newer target replaces
 * an older one the control core has not read, so a burst of ROS messages
 * can neither fill the link nor make the axis chase stale targets.
 *
 * Neither core waits long for the other. The mutex is held only while a few
 * words are copied, never across ROS, network, flash, or axis work.
 */

#pragma once

#include <algorithm>
#include <cstdint>

#include "rosette/platform/platform.hpp"

namespace control_loop {

/// What ROS asks of the axis.
struct AxisRequest {
    bool enabled = false;
    int32_t target = 0;  ///< Steps.
};

/// Where the axis is.
struct AxisState {
    bool enabled = false;
    int32_t position = 0;  ///< Steps.
};

/// How well the control loop kept its period since the last AxisLink::take_timing().
struct LoopTiming {
    uint32_t cycles = 0u;         ///< Cycles run.
    uint32_t skipped = 0u;        ///< Cycles that never ran, because an earlier one was that late.
    uint32_t late_max_us = 0u;    ///< Longest a cycle started after its due time.
    uint32_t late_over_1ms = 0u;  ///< Cycles that started more than 1 ms late.
    uint32_t work_max_us = 0u;    ///< Longest a cycle's work took.
};

/// The state both cores share; every function may be called from either core.
class AxisLink {
public:
    /// @brief Replaces the request the control core reads at its next cycle.
    void set_request(const AxisRequest& request) noexcept {
        rosette::platform::LockGuard guard(mutex_);
        request_ = request;
    }

    /// @brief The latest request.
    AxisRequest request() noexcept {
        rosette::platform::LockGuard guard(mutex_);
        return request_;
    }

    /// @brief Records one finished cycle: the axis's state, and the cycle's own timing.
    void publish(const AxisState& state, uint32_t late_us, uint32_t work_us,
                 uint32_t skipped) noexcept {
        rosette::platform::LockGuard guard(mutex_);
        state_ = state;
        ++timing_.cycles;
        timing_.skipped += skipped;
        timing_.late_max_us = std::max(timing_.late_max_us, late_us);
        timing_.late_over_1ms += late_us > 1000u ? 1u : 0u;
        timing_.work_max_us = std::max(timing_.work_max_us, work_us);
    }

    /// @brief The axis as of the last cycle.
    AxisState state() noexcept {
        rosette::platform::LockGuard guard(mutex_);
        return state_;
    }

    /// @brief The timing since the last call; starts a new window.
    LoopTiming take_timing() noexcept {
        rosette::platform::LockGuard guard(mutex_);
        const LoopTiming window = timing_;
        timing_ = LoopTiming{};
        return window;
    }

private:
    rosette::platform::Mutex mutex_;
    AxisRequest request_;
    AxisState state_;
    LoopTiming timing_;
};

}  // namespace control_loop

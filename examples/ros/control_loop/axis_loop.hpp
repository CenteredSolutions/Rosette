// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/ros/control_loop/axis_loop.hpp
 * @brief The control core: a fixed-period loop that owns the axis.
 */

#pragma once

#include <cstdint>

#include "axis_link.hpp"

namespace control_loop {

/// The control period.
inline constexpr uint32_t kPeriodUs = 5000u;

/**
 * @brief Starts the control loop on core 1; returns once flash may be written again.
 *
 * Call once, from core 0. The loop runs until reset, and nothing on core 0
 * may touch the axis from then on except through `link`.
 *
 * @param[in] link The request and state both cores share; must live as long as the program.
 */
void start_axis_loop(AxisLink& link) noexcept;

}  // namespace control_loop

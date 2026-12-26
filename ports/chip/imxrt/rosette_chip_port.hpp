// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/chip/imxrt/rosette_chip_port.hpp
 * @brief i.MX RT code placement: functions stay where the image puts them.
 *
 * The Cortex-M7's 32 KiB instruction cache (16 KiB on the RT1021) holds the
 * interrupt path, and ITCM is optional: a board may give all of FlexRAM to
 * data (flexram_layout.cmake), so no function may depend on it.
 */

#pragma once

#define ROSETTE_RAM_FUNCTION(name) name

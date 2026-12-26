// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/host/linux-tap/board_config.h
 * @brief Settings of the Linux TAP board.
 */

#pragma once

/// Frames the simulated MAC holds before it drops, as the MIMXRT1020-EVK's ENET does.
#define ROSETTE_TAP_RX_BUFFERS 8u

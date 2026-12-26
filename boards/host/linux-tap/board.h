// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/host/linux-tap/board.h
 * @brief Board interface of the Linux TAP board.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/// Makes the console line-buffered, so a log follows the program when it is redirected.
void board_init(void);

#ifdef __cplusplus
}  // extern "C"
#endif

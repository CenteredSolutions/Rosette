// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/wiznet/board.h
 * @brief Board bring-up entry points of every board with a WIZnet chip; each board_init.c
 * implements them.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the chip's bus, the GPIO pin functions, and the chip's hardware reset.
 *
 * Call once at the top of `main()`, before constructing a `WiznetLink`. The
 * register-level driver (`rosette::net::wiznet`) owns everything past the bus
 * pins and the reset pin.
 */
void board_init(void);

/**
 * @brief Fills @p mac with this board's 6-byte hardware address.
 *
 * @param[out] mac Six-byte buffer.
 */
void board_get_mac_address(uint8_t mac[6]);

/**
 * @brief Drives the on-board user LED, where the board has one free of the chip's SPI pins.
 *
 * @param[in] on `true` to light the LED.
 */
void board_set_led(bool on);

#ifdef __cplusplus
}  // extern "C"
#endif

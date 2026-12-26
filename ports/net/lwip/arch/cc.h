// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/lwip/arch/cc.h
 * @brief What lwIP asks of the compiler and platform; lwip/arch.h includes it by this name.
 *
 * References: lwIP 2.2.1 src/include/lwip/arch.h.
 */

#ifndef ROSETTE_LWIP_ARCH_CC_H
#define ROSETTE_LWIP_ARCH_CC_H

#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/// The next 32 random bits, for DHCP transaction IDs, link-local candidates, and delays.
uint32_t rosette_lwip_random(void);

/// Prints the failed assertion and halts; an lwIP assertion marks a corrupted stack.
void rosette_lwip_assert_failed(const char* message, const char* file, int line);

#ifdef __cplusplus
}
#endif

#define LWIP_RAND() rosette_lwip_random()
#define LWIP_PLATFORM_DIAG(x) \
    do {                      \
        printf x;             \
    } while (0)
#define LWIP_PLATFORM_ASSERT(message) rosette_lwip_assert_failed(message, __FILE__, __LINE__)

#endif

// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/os/freertos/freertos_halt_hooks.c
 * @brief Default FreeRTOS failure hooks, which halt as configASSERT does.
 *
 * A kernel configuration that turns on the stack-overflow or malloc-failed
 * hook (ports/chip/rp2/freertos/FreeRTOSConfig.h does both) makes the kernel
 * call these functions. An application replaces either one by defining it:
 * this file is compiled into the kernel library (port.cmake), so the linker
 * takes it only for a hook nothing else defines, and both are weak, so an
 * application that defines one still links with this file's other.
 *
 * Each hook halts with interrupts off, which keeps the failing task's state
 * intact for a debugger; a board with a watchdog running resets instead.
 */

#include "FreeRTOS.h"
#include "task.h"

#if configCHECK_FOR_STACK_OVERFLOW > 0
/** @brief Halts on a task stack overflow the kernel detected. */
__attribute__((weak)) void vApplicationStackOverflowHook(TaskHandle_t task, char* name) {
    (void)task;
    (void)name;
    portDISABLE_INTERRUPTS();
    for (;;) {
    }
}
#endif

#if configUSE_MALLOC_FAILED_HOOK
/** @brief Halts when the kernel heap cannot satisfy an allocation. */
__attribute__((weak)) void vApplicationMallocFailedHook(void) {
    portDISABLE_INTERRUPTS();
    for (;;) {
    }
}
#endif

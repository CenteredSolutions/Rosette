// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/common/freertos/FreeRTOSConfig.h
 * @brief FreeRTOS kernel configuration for the RTPS stack on RP2040/RP2350.
 *
 * This file is included by FreeRTOS-Kernel headers.  The values below are
 * tuned for the RTPS workload, on one core or on both (SMP), as the
 * ROSETTE_FREERTOS_CORES setting picks (docs/configuration.md#freertos).
 *
 * Key choices and rationale:
 *   - configTICK_RATE_HZ = 1000: 1 ms tick granularity matches RTPS timing
 *     constants (nackResponseDelay, heartbeatPeriod) which are expressed in ms.
 *   - configTOTAL_HEAP_SIZE: FreeRTOS+TCP allocates its own buffer pool from
 *     the heap.  Allow enough for ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS
 *     buffers (typically 1536 bytes each) plus task stacks.
 *   - configUSE_MUTEXES = 1: required for StatefulWriter / StatefulReader locks.
 *   - configUSE_TASK_NOTIFICATIONS = 1: required for write_reliable() blocking.
 *   - configSUPPORT_PICO_SYNC_INTEROP / _TIME_INTEROP = 1: an SDK mutex or
 *     sleep_ms() taken in a task blocks that task (ports/os/freertos/port.cmake).
 *
 * The stack-overflow and malloc-failed hooks are on; the OS port's defaults
 * halt (ports/os/freertos/freertos_halt_hooks.c), and an application that
 * defines either hook replaces that default. The application creates its tasks
 * and starts the scheduler (examples/wiznet_udp_echo/main.cpp).
 */

#pragma once

/* FreeRTOS+TCP's FreeRTOSIPConfigDefaults.h checks this name to confirm the
 * kernel configuration was included first. */
#define FREERTOS_CONFIG_H

#include "board_config.h"   /* BOARD_IS_RP2350 for port selection */

// ── Processor / port ──────────────────────────────────────────────────────────
// One core, or SMP across both: the ROSETTE_FREERTOS_CORES setting.
#define configNUMBER_OF_CORES                   ROSETTE_FREERTOS_CORES
#if configNUMBER_OF_CORES > 1
#  define configTICK_CORE                       0
#  define configRUN_MULTIPLE_PRIORITIES         1
// pico_flash pins its flash lockout task to the other core.
#  define configUSE_CORE_AFFINITY               1
#  define configUSE_PASSIVE_IDLE_HOOK           0
#endif
#if BOARD_IS_RP2350
#  define configMINIMAL_STACK_SIZE   ((uint16_t)256)
// The RP2350_ARM_NTZ port, as Raspberry Pi configures it: the kernel runs in
// the secure state the boot ROM enters, with no TrustZone split and no MPU,
// and saves the FPU context of tasks that use it.
#  define configENABLE_MPU                      0
#  define configENABLE_TRUSTZONE                0
#  define configRUN_FREERTOS_SECURE_ONLY        1
#  define configENABLE_FPU                      1
#else
#  define configMINIMAL_STACK_SIZE   ((uint16_t)128)
#endif

// ── Pico SDK interop ──────────────────────────────────────────────────────────
#define configSUPPORT_PICO_SYNC_INTEROP         1
#define configSUPPORT_PICO_TIME_INTEROP         1

// ── Tick and scheduling ───────────────────────────────────────────────────────
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      ((TickType_t)1000)
#define configMAX_PRIORITIES                    8
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TIME_SLICING                  1

// ── Heap ──────────────────────────────────────────────────────────────────────
// heap_4 provides first-fit with block merging — best for FreeRTOS+TCP.
#define configHEAP_IMPLEMENTATION               4
// 64 KB: enough for FreeRTOS+TCP buffers + task stacks.
// Increase if ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS > 8.
#define configTOTAL_HEAP_SIZE                   ((size_t)(64 * 1024))

// ── Mutexes and synchronisation ───────────────────────────────────────────────
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1   /* Required by write_reliable() */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   1

// ── Queues ────────────────────────────────────────────────────────────────────
#define configUSE_QUEUE_SETS                    0
#define configQUEUE_REGISTRY_SIZE               8

// ── Timers ────────────────────────────────────────────────────────────────────
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                8
#define configTIMER_TASK_STACK_DEPTH            256
/* The port sets an event group from its FIFO interrupt (SDK interop), which
 * the kernel defers through the timer task. */
#define INCLUDE_xTimerPendFunctionCall          1

// ── Debug / trace ─────────────────────────────────────────────────────────────
#define configUSE_TRACE_FACILITY                0
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#define configGENERATE_RUN_TIME_STATS           0
#define configCHECK_FOR_STACK_OVERFLOW         2    /* Method 2: pattern check */
#define configUSE_MALLOC_FAILED_HOOK            1

// ── Assert ────────────────────────────────────────────────────────────────────
// Halt on assertion failure — safer than silently continuing on embedded.
#define configASSERT(x)  do { if (!(x)) { portDISABLE_INTERRUPTS(); for(;;); } } while(0)

// ── Cortex-M interrupt priority ───────────────────────────────────────────────
// FreeRTOS requires NVIC priorities >= configMAX_SYSCALL_INTERRUPT_PRIORITY
// for any ISR that calls a FreeRTOS API.
#define configPRIO_BITS                         4    /* RP2350/RP2040 NVIC */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY  \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY  \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

// ── Required by FreeRTOS+TCP ──────────────────────────────────────────────────
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configSUPPORT_STATIC_ALLOCATION         0
#define configUSE_16_BIT_TICKS                  0

// ── Hook functions ────────────────────────────────────────────────────────────
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

// ── API inclusion ────────────────────────────────────────────────────────────
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelete                     1

// ── Map FreeRTOS port interrupt vectors ───────────────────────────────────────
#define vPortSVCHandler     isr_svcall
#define xPortPendSVHandler  isr_pendsv
#define xPortSysTickHandler isr_systick
// The names above put the handlers in the SDK's vector table at link time,
// so the port installs none at run time.
#define configUSE_DYNAMIC_EXCEPTION_HANDLERS    0

// The kernel port's defaults for what is not set above: with two cores, the
// SMP spin locks (the SDK's PICO_SPINLOCK_ID_OS1 / OS2). Last, so every
// setting here takes precedence over the port's #ifndef defaults.
#include "rp2040_config.h"

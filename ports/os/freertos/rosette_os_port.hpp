// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/os/freertos/rosette_os_port.hpp
 * @brief FreeRTOS OS layer of the platform contract.
 *
 * platform.hpp includes this header by its fixed name when the build selects
 * ROSETTE_OS=freertos (port.cmake beside it); see platform.hpp for the
 * contract each type satisfies. Both types create their kernel
 * object once, at construction: statically when the board's FreeRTOSConfig.h
 * sets configSUPPORT_STATIC_ALLOCATION, otherwise from the kernel heap.
 * Nothing allocates afterwards. With two cores (ROSETTE_FREERTOS_CORES 2) the
 * kernel's semaphores already serialize across cores.
 *
 * Construct these objects, and everything that holds one (a socket provider,
 * a participant), in a task. Creating a kernel object before the scheduler
 * starts leaves interrupts masked until vTaskStartScheduler() on the RP2350
 * port, whose critical-section count starts nonzero, and on either chip with
 * two cores, where the kernel re-enables interrupts on leaving a critical
 * section only once the scheduler runs; USB stdio and sleep_ms() then stall.
 *
 * Event::signal_from_isr() runs from RAM (ROSETTE_RAM_FUNCTION). On the
 * RP2040 and RP2350 kernel ports, the kernel functions it reaches run from RAM too
 * (ROSETTE_OS_RAM_FUNCTIONS in port.cmake beside this file), so an interrupt
 * wakes a task with no flash fetch on the way.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "FreeRTOS.h"
#include "rosette_chip_port.hpp"
#include "semphr.h"
#include "task.h"

#if defined(ROSETTE_FREERTOS_CORES) && configNUMBER_OF_CORES != ROSETTE_FREERTOS_CORES
#  error "configNUMBER_OF_CORES differs from ROSETTE_FREERTOS_CORES (docs/configuration.md)"
#endif

namespace rosette::platform {

/**
 * @brief Mutex over a statically allocated FreeRTOS mutex (priority inheritance).
 *
 * Must not be used from interrupt handlers.
 */
class Mutex {
public:
#if configSUPPORT_STATIC_ALLOCATION
    Mutex() noexcept : handle_(xSemaphoreCreateMutexStatic(&storage_)) {}
#else
    Mutex() noexcept : handle_(xSemaphoreCreateMutex()) { configASSERT(handle_); }
#endif
    ~Mutex() { vSemaphoreDelete(handle_); }
    Mutex(const Mutex&) = delete;
    Mutex& operator=(const Mutex&) = delete;

    /// @brief Blocks until the mutex is held by the calling task.
    void lock() noexcept { xSemaphoreTake(handle_, portMAX_DELAY); }
    /// @brief Releases a mutex the calling task holds.
    void unlock() noexcept { xSemaphoreGive(handle_); }
    /// @brief Takes the mutex if free; returns whether it was taken.
    bool try_lock() noexcept { return xSemaphoreTake(handle_, 0) == pdTRUE; }

private:
#if configSUPPORT_STATIC_ALLOCATION
    StaticSemaphore_t storage_{};
#endif
    SemaphoreHandle_t handle_;
};

/**
 * @brief Auto-reset event over a statically allocated binary semaphore.
 */
class Event {
public:
#if configSUPPORT_STATIC_ALLOCATION
    Event() noexcept : handle_(xSemaphoreCreateBinaryStatic(&storage_)) {}
#else
    Event() noexcept : handle_(xSemaphoreCreateBinary()) { configASSERT(handle_); }
#endif
    ~Event() { vSemaphoreDelete(handle_); }
    Event(const Event&) = delete;
    Event& operator=(const Event&) = delete;

    /// @brief Wakes one current or future wait; task context only.
    void signal() noexcept { xSemaphoreGive(handle_); }

    /// @brief Wakes one current or future wait from an interrupt handler,
    /// yielding to the woken task on return when it has higher priority.
    void ROSETTE_RAM_FUNCTION(signal_from_isr)() noexcept {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(handle_, &woken);
        portYIELD_FROM_ISR(woken);
    }

    /**
     * @brief Waits for a signal, consuming it.
     *
     * @param[in] timeout_ms Longest wait; 0 polls, kWaitForever blocks.
     * @return `true` when signaled, `false` on timeout.
     */
    bool wait_for(uint32_t timeout_ms) noexcept {
        const TickType_t ticks =
            (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
        return xSemaphoreTake(handle_, ticks) == pdTRUE;
    }

    /// @brief Clears a pending signal without waiting; returns whether one was pending.
    bool consume() noexcept { return xSemaphoreTake(handle_, 0) == pdTRUE; }

    /// @brief The binary semaphore underneath, for FreeRTOS code that gives it directly;
    /// giving it is signal().
    SemaphoreHandle_t native_handle() const noexcept { return handle_; }

private:
#if configSUPPORT_STATIC_ALLOCATION
    StaticSemaphore_t storage_{};
#endif
    SemaphoreHandle_t handle_;
};

/**
 * @brief Blocks the calling task for at least `ms` milliseconds.
 */
inline void sleep_ms(uint32_t ms) noexcept {
    const TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay((ticks == 0 && ms > 0) ? 1 : ticks);  // never round a real delay to a no-op
}

/// Stack of the task run_main_task() creates, in words; a board may set it in FreeRTOSConfig.h.
#ifndef ROSETTE_FREERTOS_MAIN_STACK_WORDS
#  define ROSETTE_FREERTOS_MAIN_STACK_WORDS 2048u
#endif

/**
 * @brief Runs @p entry, the application's main loop, as a FreeRTOS task, and starts the scheduler.
 *
 * The task has ROSETTE_FREERTOS_MAIN_STACK_WORDS of stack from the kernel's
 * heap and the priority just above idle, so an application's own tasks preempt it. With two cores
 * it runs on core 0, or on either where configUSE_CORE_AFFINITY is 0. If @p entry returns, its task
 * is deleted. Never returns: the scheduler runs from here on. If the kernel's heap has no room for
 * this task or the idle task, the malloc-failed hook halts, or without that hook this function
 * prints the cause and halts.
 *
 * @param[in] entry The application's main loop.
 *
 * Verification:
 * - Correct means: @p entry runs with the scheduler started, so its
 *   sleep_ms() and Event waits block in the kernel.
 * - Covered by: tests/platform/platform_contract_test.cpp (EventCrossTask)
 *   on the MIMXRT1020-EVK.
 *
 * References: FreeRTOS xTaskCreate(), vTaskStartScheduler().
 */
inline void run_main_task(void (*entry)()) noexcept {
    static void (*main_entry)() = nullptr;
    main_entry = entry;
    TaskHandle_t main_task = nullptr;
    const BaseType_t created = xTaskCreate(
        [](void*) {
            main_entry();
            vTaskDelete(nullptr);
        },
        "main", ROSETTE_FREERTOS_MAIN_STACK_WORDS, nullptr, tskIDLE_PRIORITY + 1, &main_task);

    // Without the main task the scheduler would idle for ever, with nothing to say why.
    if (created == pdPASS) {
#if configNUMBER_OF_CORES > 1 && configUSE_CORE_AFFINITY
        // The task that enables a network chip's interrupt is the one that makes
        // its socket calls; pinning keeps both on core 0, leaving core 1 to the
        // application's own tasks.
        vTaskCoreAffinitySet(main_task, 1u << 0);
#endif
        vTaskStartScheduler();
    }

    std::printf("[freertos] no heap for the main or idle task; see configTOTAL_HEAP_SIZE\n");
    for (;;) {
    }
}

/**
 * @brief The kernel heap (heap_4, configTOTAL_HEAP_SIZE) and the most of it ever allocated.
 *
 * Task stacks, queues, and semaphores come from this heap.
 *
 * @return configTOTAL_HEAP_SIZE and that size less heap_4's minimum ever free;
 *   the peak counts heap_4's block headers and its alignment of the heap start.
 *
 * Verification:
 * - Correct means: peak equals configTOTAL_HEAP_SIZE minus
 *   xPortGetMinimumEverFreeHeapSize(), so it never decreases and grows by at
 *   least N after an allocation of N octets that sets a new minimum.
 * - Covered by: tests/platform/platform_contract_test.cpp (MemoryReports) on
 *   the MIMXRT1020-EVK.
 *
 * References: FreeRTOS heap_4.c, xPortGetMinimumEverFreeHeapSize().
 */
inline RegionUse rtos_heap_use() noexcept {
    return {configTOTAL_HEAP_SIZE, configTOTAL_HEAP_SIZE - xPortGetMinimumEverFreeHeapSize()};
}

/// Most tasks visit_task_stacks() reports; their status records sit on the caller's stack.
inline constexpr std::size_t kMaxReportedTasks = 16u;

/**
 * @brief Calls @p visitor with each task's stack size and the most of it the task has used.
 *
 * Reads every task's status in one kernel call (uxTaskGetSystemState()), so
 * the set is consistent, then calls the visitor for each with the scheduler
 * running. The kernel's records point at the names inside the tasks, and a
 * task may be deleted by then, so the names are copied with the scheduler
 * suspended.
 * A task's peak is its stack size less the kernel's high-water mark, the
 * least free stack the task has had. Needs configUSE_TRACE_FACILITY and
 * configRECORD_STACK_HIGH_ADDRESS (the stack's top) in FreeRTOSConfig.h;
 * without them it reports nothing.
 *
 * The status records and names, kMaxReportedTasks of each (about 70 octets a task), sit
 * on the caller's stack: call it from a task with room for them.
 *
 * @param[in] visitor Called once per task, in the kernel's order; the name is
 *   valid only during the call.
 * @param[in] context Passed through to @p visitor.
 * @return The number of tasks reported; 0 when the kernel is built without
 *   the two settings, or when more than kMaxReportedTasks tasks exist.
 *
 * Verification:
 * - Correct means: one call per task, each with 0 < peak <= reserved and
 *   reserved equal to the depth the task was created with, within one word of
 *   the kernel's stack alignment.
 * - Covered by: tests/platform/platform_contract_test.cpp (MemoryReports) on
 *   the MIMXRT1020-EVK.
 *
 * References: FreeRTOS uxTaskGetSystemState(), TaskStatus_t.
 */
inline std::size_t visit_task_stacks(TaskStackVisitor visitor, void* context) noexcept {
#if (configUSE_TRACE_FACILITY == 1) && (configRECORD_STACK_HIGH_ADDRESS == 1)
    TaskStatus_t tasks[kMaxReportedTasks];
    char names[kMaxReportedTasks][configMAX_TASK_NAME_LEN];
    vTaskSuspendAll();
    const UBaseType_t count = uxTaskGetSystemState(tasks, kMaxReportedTasks, nullptr);
    for (UBaseType_t i = 0u; i < count; ++i) {
        std::memcpy(names[i], tasks[i].pcTaskName, sizeof(names[i]));
    }

    (void)xTaskResumeAll();
    for (UBaseType_t i = 0u; i < count; ++i) {
        const TaskStatus_t& task = tasks[i];
        const std::size_t words =
            static_cast<std::size_t>(task.pxEndOfStack - task.pxStackBase) + 1u;
        const std::size_t free_words = task.usStackHighWaterMark;
        visitor(context, names[i],
                RegionUse{words * sizeof(StackType_t), (words - free_words) * sizeof(StackType_t)});
    }

    return count;
#else
    (void)visitor;
    (void)context;
    return 0u;
#endif
}

}  // namespace rosette::platform

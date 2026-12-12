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
 * RP2040 and RP2350 kernel ports, the kernel functions it reaches run from RAM
 * too when the build selects the `os` RAM code group (port.cmake beside this
 * file, and cmake/rosette_ram_code.cmake), so an interrupt wakes a task with no
 * flash fetch on the way.
 */

#pragma once

#include <cstdint>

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

}  // namespace rosette::platform

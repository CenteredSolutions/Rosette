# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ports/os/freertos — the FreeRTOS OS layer: kernel mutex and binary semaphore,
# and default failure hooks.
#
# Included by cmake/rosette_platform.cmake with ROSETTE_PORT_DIR set to this
# directory, after the chip port. Every target that links `rosette_platform`
# finds this directory's rosette_os_port.hpp through platform.hpp, and links
# the kernel, `freertos_kernel`. On the RP2040 and RP2350 kernel ports it
# registers the kernel's interrupt path as the `os` RAM code group
# (cmake/rosette_ram_code.cmake), which the chip port links into RAM when
# ROSETTE_RAM_CODE selects it.
#
# The kernel comes from FREERTOS_KERNEL_PATH (environment or -D) when set, or
# is fetched. Its configuration is the board's: FreeRTOSConfig.h is found in
# ROSETTE_FREERTOS_CONFIG_DIR (default boards/common/freertos/) and the
# board's directory, and may include the chip SDK's headers that the chip port
# names in ROSETTE_CHIP_BASE_HEADERS.
#
# The kernel's own port (FREERTOS_PORT) follows ROSETTE_PROCESSOR unless the
# board sets it:
#
# | Processor | FREERTOS_PORT      | Kernel                                      |
# |-----------|--------------------|---------------------------------------------|
# | RP2040    | GCC_RP2040         | FreeRTOS-Kernel V11.1.0                     |
# | RP2350    | GCC_RP2350_ARM_NTZ | Raspberry Pi's FreeRTOS-Kernel fork, 4f7299d |
#
# Upstream FreeRTOS carries no RP2350 port. Raspberry Pi's fork is upstream
# main of 2024-06-19 (31419bf) with its RP2350_ARM_NTZ port, a copy of
# ARM_CM33_NTZ adapted to the Pico SDK, so an RP2350 build takes the whole
# fork rather than that port over another kernel. The fork's generic CMake does
# not know the port; Rosette builds it as the kernel's custom port
# (A_CUSTOM_PORT), so both processors link the same `freertos_kernel` target.
# A FREERTOS_KERNEL_PATH for an RP2350 build must be a checkout of the fork.

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

# FreeRTOS-Kernel V11 needs FREERTOS_PORT and a `freertos_config` INTERFACE
# target before the kernel is added.
if(NOT DEFINED FREERTOS_PORT)
  if(ROSETTE_PROCESSOR STREQUAL "RP2350")
    set(FREERTOS_PORT GCC_RP2350_ARM_NTZ CACHE STRING "FreeRTOS kernel port")
  else()
    set(FREERTOS_PORT GCC_RP2040 CACHE STRING "FreeRTOS kernel port")
  endif()
endif()
set(FREERTOS_HEAP 4 CACHE STRING "" FORCE)

if(NOT DEFINED ROSETTE_FREERTOS_CONFIG_DIR)
  set(ROSETTE_FREERTOS_CONFIG_DIR "${ROSETTE_ROOT}/boards/common/freertos")
endif()

if(NOT DEFINED ROSETTE_FREERTOS_CORES)
  set(ROSETTE_FREERTOS_CORES 1)
endif()

if(NOT ROSETTE_FREERTOS_CORES MATCHES "^[12]$")
  message(FATAL_ERROR "ROSETTE_FREERTOS_CORES is '${ROSETTE_FREERTOS_CORES}': use 1 or 2")
endif()

if(NOT TARGET freertos_config)
  add_library(freertos_config INTERFACE)
  target_include_directories(freertos_config SYSTEM INTERFACE
    "${ROSETTE_FREERTOS_CONFIG_DIR}"
    "${ROSETTE_BOARD_DIR}")
  target_link_libraries(freertos_config INTERFACE ${ROSETTE_CHIP_BASE_HEADERS})
endif()

# Every source that includes FreeRTOS.h links freertos_config: the kernel, its
# port, the SDK sources the interop compiles into each image, and Rosette's OS
# port, which fails the build if FreeRTOSConfig.h disagrees with this count.
target_compile_definitions(freertos_config INTERFACE
  ROSETTE_FREERTOS_CORES=${ROSETTE_FREERTOS_CORES})

if(DEFINED ENV{FREERTOS_KERNEL_PATH})
  set(FREERTOS_KERNEL_PATH "$ENV{FREERTOS_KERNEL_PATH}")
endif()

if(NOT TARGET freertos_kernel)
  if(DEFINED FREERTOS_KERNEL_PATH AND EXISTS "${FREERTOS_KERNEL_PATH}")
    message(STATUS "Using local FreeRTOS-Kernel: ${FREERTOS_KERNEL_PATH}")
    set(_rf_kernel_dir "${FREERTOS_KERNEL_PATH}")
  elseif(FREERTOS_PORT STREQUAL "GCC_RP2350_ARM_NTZ")
    message(STATUS "Fetching Raspberry Pi FreeRTOS-Kernel 4f7299d — first run only")
    FetchContent_Declare(freertos_kernel_rp2350
      URL      https://github.com/raspberrypi/FreeRTOS-Kernel/archive/4f7299d6ea746b27a9dd19e87af568e34bd65b15.tar.gz
      URL_HASH SHA256=f0201a1786d3fd5cd2d4c52f954d8ab766ccb3606369909ec3ded021709211e6
      SOURCE_SUBDIR _rosette_not_a_cmake_dir)
    FetchContent_MakeAvailable(freertos_kernel_rp2350)
    set(_rf_kernel_dir "${freertos_kernel_rp2350_SOURCE_DIR}")
  else()
    message(STATUS "Fetching FreeRTOS-Kernel V11.1.0 — first run only")
    FetchContent_Declare(freertos_kernel
      GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
      GIT_TAG        V11.1.0
      GIT_SHALLOW    TRUE
      GIT_PROGRESS   TRUE
      GIT_SUBMODULES ""
      SOURCE_SUBDIR  _rosette_not_a_cmake_dir)
    FetchContent_MakeAvailable(freertos_kernel)
    set(_rf_kernel_dir "${freertos_kernel_SOURCE_DIR}")
  endif()

  # The kernel adds a custom port's sources from `freertos_kernel_port`, which
  # must exist before the kernel does; FREERTOS_PORT reads A_CUSTOM_PORT only
  # while the kernel's directory is added.
  set(_rf_port "${FREERTOS_PORT}")
  if(FREERTOS_PORT STREQUAL "GCC_RP2350_ARM_NTZ")
    set(_rf_rp2350_dir "${_rf_kernel_dir}/portable/ThirdParty/GCC/RP2350_ARM_NTZ/non_secure")
    if(NOT EXISTS "${_rf_rp2350_dir}/port.c")
      message(FATAL_ERROR "FreeRTOS kernel ${_rf_kernel_dir} has no RP2350_ARM_NTZ port: "
                          "an RP2350 build needs Raspberry Pi's FreeRTOS-Kernel fork")
    endif()

    add_library(freertos_kernel_port OBJECT
      ${_rf_rp2350_dir}/port.c
      ${_rf_rp2350_dir}/portasm.c)
    add_library(freertos_kernel_port_headers INTERFACE)
    target_include_directories(freertos_kernel_port_headers INTERFACE ${_rf_rp2350_dir})
    # As the kernel links its own GCC_RP2040 port: the port installs its
    # exception handlers and reads clk_sys through these SDK libraries.
    target_link_libraries(freertos_kernel_port PRIVATE
      freertos_kernel_port_headers freertos_kernel_include
      pico_base_headers hardware_clocks hardware_exception)
    set(FREERTOS_PORT A_CUSTOM_PORT)
  endif()

  add_subdirectory(${_rf_kernel_dir} freertos_kernel EXCLUDE_FROM_ALL)
  set(FREERTOS_PORT "${_rf_port}")
endif()

target_include_directories(rosette_platform PUBLIC ${ROSETTE_PORT_DIR})
target_link_libraries(rosette_platform PUBLIC freertos_kernel)

# Default stack-overflow and malloc-failed hooks, in the kernel library so a
# hook the application does not define resolves from the same archive as the
# kernel code that calls it (freertos_halt_hooks.c).
target_sources(freertos_kernel PRIVATE ${ROSETTE_PORT_DIR}/freertos_halt_hooks.c)

# The kernel's Pico SDK ports (GCC_RP2040, GCC_RP2350_ARM_NTZ). Their
# headers and port.c include SDK headers the kernel's generic CMake does not
# provide (the port's own library.cmake would), and the SDK sources compiled
# into each image take the port's adapter header, so an SDK mutex (stdio,
# malloc) or sleep_ms() taken in a task blocks that task in the kernel
# instead of spinning. The board's FreeRTOSConfig.h must then set
# configSUPPORT_PICO_SYNC_INTEROP and configSUPPORT_PICO_TIME_INTEROP to 1:
# the kernel library is not compiled with LIB_PICO_SYNC / LIB_PICO_TIME,
# from which rp2040_config.h would otherwise infer them.
#
# FREE_RTOS_KERNEL_SMP declares the kernel SMP-capable, as the port's own
# library.cmake does; it does not select SMP. The V11 kernel is one source for
# one or two cores, and the board's FreeRTOSConfig.h still picks the count.
# The Pico SDK's pico_flash is the only reader: it lets flash.c consult
# configNUMBER_OF_CORES. With 2, flash_safe_execute() parks the other core in
# a RAM-resident task with interrupts off while flash is erased or programmed,
# and pico_flash fails the build unless configUSE_CORE_AFFINITY is 1, since
# the handshake pins that task to the other core. With 1, flash.c compiles no
# FreeRTOS handshake and flash_safe_execute() is unaffected by this define.
if(FREERTOS_PORT STREQUAL "GCC_RP2040" OR FREERTOS_PORT STREQUAL "GCC_RP2350_ARM_NTZ")
  get_target_property(_rf_kernel_dir freertos_kernel SOURCE_DIR)
  if(FREERTOS_PORT STREQUAL "GCC_RP2040")
    set(_rf_adapter ${_rf_kernel_dir}/portable/ThirdParty/GCC/RP2040/include/freertos_sdk_config.h)
  else()
    set(_rf_adapter ${_rf_kernel_dir}/portable/ThirdParty/GCC/RP2350_ARM_NTZ/non_secure/freertos_sdk_config.h)
  endif()

  target_link_libraries(freertos_kernel_port_headers INTERFACE
    hardware_sync_headers hardware_irq_headers hardware_clocks_headers
    hardware_exception_headers pico_sync_headers pico_time_headers)
  # As the port's library.cmake does: port.c's SDK interop (the cross-core
  # FIFO, sio_hw) is compiled only with LIB_PICO_MULTICORE.
  target_link_libraries(freertos_kernel_port PRIVATE pico_multicore)
  target_compile_definitions(rosette_platform PUBLIC
    LIB_FREERTOS_KERNEL=1
    FREE_RTOS_KERNEL_SMP=1
    PICO_CONFIG_RTOS_ADAPTER_HEADER=${_rf_adapter})
endif()

if(FREERTOS_PORT STREQUAL "GCC_RP2040" OR FREERTOS_PORT STREQUAL "GCC_RP2350_ARM_NTZ")

  # The kernel's interrupt path is the `os` RAM code group. The chip port's
  # rosette_chip_add_image_outputs() places these functions
  # (ports/chip/rp2/linker_ram_placement.cmake); naming them is the kernel's
  # side. Each port's list is every kernel function an interrupt reaches on
  # that port, read from the call graph of single- and dual-core images, so a
  # list is read again whenever the kernel it was read from changes. A name
  # the image lacks costs nothing, so one list serves one core and two. A
  # handler is listed under both of its names: with
  # configUSE_DYNAMIC_EXCEPTION_HANDLERS 0 (as boards/common/freertos/ sets)
  # portmacro.h or FreeRTOSConfig.h compiles it under its isr_* name. At -Os
  # the compiler keeps a `static inline` helper with several callers out of
  # line (each translation unit its own copy, all matched by name), so the
  # port's lock helper is listed; a function it does inline has no section and
  # needs no entry.
  #
  # GCC_RP2040, from MinSizeRel images of FreeRTOS-Kernel V11.1.0:
  #
  # | Source         | Functions                                     | Reached from               |
  # |----------------|-----------------------------------------------|----------------------------|
  # | port.c         | xPortPendSVHandler (isr_pendsv),              | the exceptions             |
  # |                | xPortSysTickHandler (isr_systick)             |                            |
  # | port.c         | prvFIFOInterruptHandler, vYieldCore,          | the cross-core FIFO        |
  # |                | ulSetInterruptMaskFromISR,                    |                            |
  # |                | vClearInterruptMaskFromISR                    |                            |
  # | portmacro.h    | vPortRecursiveLock                            | every ISR critical section |
  # | tasks.c        | vTaskSwitchContext, xTaskGetCurrentTaskHandle | PendSV                     |
  # | tasks.c        | xTaskIncrementTick,                           | SysTick                    |
  # |                | prvAddCurrentTaskToDelayedList,               |                            |
  # |                | prvResetNextTaskUnblockTime                   |                            |
  # | tasks.c        | vTaskEnterCriticalFromISR,                    | SysTick, xQueueGiveFromISR |
  # |                | vTaskExitCriticalFromISR                      |                            |
  # | tasks.c        | xTaskRemoveFromEventList, prvYieldForTask,    | xQueueGiveFromISR          |
  # |                | uxTaskGetNumberOfTasks                        |                            |
  # | queue.c        | xQueueGiveFromISR                             | Event::signal_from_isr()   |
  # | event_groups.c | xEventGroupSetBitsFromISR                     | FIFO interrupt, one core   |
  # | timers.c       | xTimerPendFunctionCallFromISR                 | xEventGroupSetBitsFromISR  |
  # | queue.c        | xQueueGenericSendFromISR,                     | xTimerPendFunctionCall-    |
  # |                | prvCopyDataToQueue                            | FromISR                    |
  # | list.c         | vListInsertEnd, vListInsert, uxListRemove     | all of the above           |
  #
  # GCC_RP2350_ARM_NTZ, from MinSizeRel and Release images of the Raspberry Pi
  # fork at 4f7299d. SVC starts the scheduler and nothing else, as no MPU or
  # TrustZone is configured, so it stays in flash; cross-core wakes and the SDK
  # interop arrive on a SIO doorbell, not the FIFO:
  #
  # | Source         | Functions                                     | Reached from               |
  # |----------------|-----------------------------------------------|----------------------------|
  # | portasm.c      | PendSV_Handler (isr_pendsv)                   | PendSV                     |
  # | port.c         | SysTick_Handler (isr_systick)                 | SysTick                    |
  # | port.c         | prvDoorbellInterruptHandler                   | the cross-core doorbell    |
  # | port.c         | vYieldCore                                    | a wake for the other core  |
  # | port.c         | vPortValidateInterruptPriority                | every FromISR call         |
  # | portasm.c      | ulSetInterruptMask, vClearInterruptMask       | ISR critical sections      |
  # | portmacro.h    | vPortRecursiveLock                            | ISR critical sections, SMP |
  # | tasks.c        | vTaskSwitchContext, xTaskGetCurrentTaskHandle | PendSV                     |
  # | tasks.c        | xTaskIncrementTick,                           | SysTick                    |
  # |                | prvResetNextTaskUnblockTime                   |                            |
  # | tasks.c        | vTaskEnterCriticalFromISR,                    | SysTick, xQueueGiveFromISR |
  # |                | vTaskExitCriticalFromISR                      | (SMP)                      |
  # | tasks.c        | xTaskRemoveFromEventList, prvYieldForTask,    | xQueueGiveFromISR          |
  # |                | uxTaskGetNumberOfTasks                        |                            |
  # | queue.c        | xQueueGiveFromISR                             | Event::signal_from_isr()   |
  # | timers.c       | xTimerPendFunctionCallFromISR                 | the doorbell, one core     |
  # | queue.c        | xQueueGenericSendFromISR,                     | xTimerPendFunctionCall-    |
  # |                | prvCopyDataToQueue                            | FromISR                    |
  # | list.c         | vListInsertEnd, uxListRemove                  | all of the above           |
  #
  # Some calls on these paths stay in flash: vApplicationStackOverflowHook,
  # which runs only on a detected overflow; prvCopyDataToQueue's mutex branch
  # (xTaskPriorityDisinherit), which the timer queue never takes; and the
  # C library's memcpy (the SDK's __wrap_memcpy on RP2040, forwarding to the
  # boot ROM), which is outside the kernel library.
  #
  # Cost, in .data: about 1.6 KB of RAM on a single-core image and 2.7 KB on
  # a dual-core one, on either chip (RP2350 wiznet_udp_echo: +1.5 KB and
  # +2.7 KB); flash shrinks, by 5.3 KB on that image, since per-function
  # sections let --gc-sections drop the kernel functions an image never calls.
  target_compile_options(freertos_kernel PRIVATE -ffunction-sections)
  target_compile_options(freertos_kernel_port PRIVATE -ffunction-sections)
  if(FREERTOS_PORT STREQUAL "GCC_RP2040")
    rosette_ram_code_group(os LIBRARY freertos_kernel FUNCTIONS
      xPortPendSVHandler isr_pendsv xPortSysTickHandler isr_systick
      prvFIFOInterruptHandler vYieldCore
      ulSetInterruptMaskFromISR vClearInterruptMaskFromISR vPortRecursiveLock
      vTaskSwitchContext xTaskGetCurrentTaskHandle
      xTaskIncrementTick prvAddCurrentTaskToDelayedList prvResetNextTaskUnblockTime
      vTaskEnterCriticalFromISR vTaskExitCriticalFromISR
      xTaskRemoveFromEventList prvYieldForTask uxTaskGetNumberOfTasks
      xQueueGiveFromISR
      xEventGroupSetBitsFromISR xTimerPendFunctionCallFromISR
      xQueueGenericSendFromISR prvCopyDataToQueue
      vListInsertEnd vListInsert uxListRemove)
  else()
    rosette_ram_code_group(os LIBRARY freertos_kernel FUNCTIONS
      PendSV_Handler isr_pendsv SysTick_Handler isr_systick
      prvDoorbellInterruptHandler vYieldCore vPortValidateInterruptPriority
      ulSetInterruptMask vClearInterruptMask vPortRecursiveLock
      vTaskSwitchContext xTaskGetCurrentTaskHandle
      xTaskIncrementTick prvResetNextTaskUnblockTime
      vTaskEnterCriticalFromISR vTaskExitCriticalFromISR
      xTaskRemoveFromEventList prvYieldForTask uxTaskGetNumberOfTasks
      xQueueGiveFromISR xTimerPendFunctionCallFromISR
      xQueueGenericSendFromISR prvCopyDataToQueue
      vListInsertEnd uxListRemove)
  endif()
endif()

# Examples that use FreeRTOS directly check this.
set(ROSETTE_BOARD_ENABLE_FREERTOS ON)

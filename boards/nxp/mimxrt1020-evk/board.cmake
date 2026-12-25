# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# NXP MIMXRT1020-EVK: an i.MX RT1021 with its own 10/100 ENET MAC, a
# Microchip KSZ8081RNB PHY over RMII, 8 MiB of ISSI IS25LP064A QSPI NOR, and
# 32 MiB of SDRAM (unused). The IP stack runs on the RT1021 over
# the ENET: lwIP, or FreeRTOS+TCP with ROSETTE_NET_STACK=freertos_tcp.
set(ROSETTE_CHIP      "imxrt"        PARENT_SCOPE)

# lwIP runs on the task that makes the socket calls, so the board needs no
# RTOS; ROSETTE_OS=freertos runs the same stack in a FreeRTOS task.
# FreeRTOS+TCP is tasks of its own and needs the kernel.
if(ROSETTE_NET_STACK STREQUAL "freertos_tcp")
  set(ROSETTE_OS "freertos" PARENT_SCOPE)

  # The ENET moves frames in the stack's own buffers. Four always sit in its
  # receive ring, and a Fast DDS session peaks at 10 to 12 in use (14 in one
  # session of eight, with no frame lost). 1,536 octets each, in the DTCM.
  set(ROSETTE_FREERTOS_TCP_ZERO_COPY       ON PARENT_SCOPE)
  set(ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS 14 PARENT_SCOPE)
else()
  set(ROSETTE_NET_STACK "lwip" PARENT_SCOPE)
  if(NOT ROSETTE_OS)
    set(ROSETTE_OS "baremetal" PARENT_SCOPE)
  endif()
endif()

# The sockets' receive rings (16 to 20 KiB at the ports' defaults) go in the
# OCRAM: only the CPU touches them, so the cache is no obstacle, and the DTCM
# stays for the ENET's buffers (ports/chip/imxrt/imxrt_ocram.ld).
set(ROSETTE_NET_RX_RINGS_SECTION ".ocram.bss.rx_rings" PARENT_SCOPE)

# The chip port's inputs (ports/chip/imxrt/prelude.cmake, port.cmake). The
# clock tree is the SDK's evkmimxrt1020 one: 500 MHz core from the 24 MHz
# crystal.
set(ROSETTE_PROCESSOR              "IMXRT1021"       PARENT_SCOPE)
set(ROSETTE_IMXRT_DEVICE           "MIMXRT1021"      PARENT_SCOPE)
set(ROSETTE_IMXRT_CPU              "MIMXRT1021DAG5A" PARENT_SCOPE)
set(ROSETTE_IMXRT_SDK_BOARD        "evkmimxrt1020"   PARENT_SCOPE)
set(ROSETTE_IMXRT_FLASH_SIZE_BYTES "0x800000"        PARENT_SCOPE)

# FlexRAM: the RT1021's 256 KiB as DTCM 128 KiB and OCRAM 128 KiB, with no
# ITCM (the fuses give ITCM 64, DTCM 64, OCRAM 128). Everything the linker
# places by default lands in the DTCM: fast, not cached, and reachable by the
# ENET's DMA. The OCRAM holds the sockets' receive rings and the FreeRTOS
# heap. Code executes in place from
# flash through the I-cache (docs/design/imxrt_memory_budget.md).
set(ROSETTE_IMXRT_FLEXRAM_ITCM_KIB  0   PARENT_SCOPE)
set(ROSETTE_IMXRT_FLEXRAM_DTCM_KIB  128 PARENT_SCOPE)
set(ROSETTE_IMXRT_FLEXRAM_OCRAM_KIB 128 PARENT_SCOPE)

# The DTCM's newlib heap and main stack (docs/design/imxrt_memory_budget.md).
# On bare metal the main stack carries the application and lwIP as well as the
# interrupts; under FreeRTOS, main() until the scheduler starts and the
# interrupts after.
set(ROSETTE_IMXRT_HEAP_BYTES       "0x2000"          PARENT_SCOPE)
set(ROSETTE_IMXRT_STACK_BYTES      "0x1800"          PARENT_SCOPE)

# The kernel's Cortex-M4F port: the RT1021's Cortex-M7 is r1p1, past the
# r0p1 erratum the ARM_CM7/r0p1 port works around. The kernel configuration
# is this board's (FreeRTOSConfig.h beside this file).
set(FREERTOS_PORT               "GCC_ARM_CM4F"           PARENT_SCOPE)
set(ROSETTE_FREERTOS_CONFIG_DIR "${CMAKE_CURRENT_LIST_DIR}" PARENT_SCOPE)

# Console: LPUART1, which the on-board DAPLink probe bridges to its USB
# virtual serial port. The RT1021's own USB port is not used.
set(ROSETTE_IMXRT_USB_CONSOLE OFF PARENT_SCOPE)

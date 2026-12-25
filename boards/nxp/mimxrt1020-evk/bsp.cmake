# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# boards/nxp/mimxrt1020-evk/bsp.cmake — this board's own composition, added to rosette_bsp.
#
#   enet_netif.cpp    ports/net/lwip/board_netif.hpp over the RT1021's ENET
#   ksz8081_phy.cpp   the PHY's RMII clock mode
target_sources(rosette_bsp PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/enet_netif.cpp
  ${CMAKE_CURRENT_LIST_DIR}/ksz8081_phy.cpp)

if(NOT ROSETTE_OS STREQUAL "freertos")
  return()
endif()

# The kernel's failure hooks, printed on the console. They compile into the
# kernel library, where the kernel's calls to them resolve.
target_sources(freertos_kernel PRIVATE ${CMAKE_CURRENT_LIST_DIR}/freertos_fault_report.c)

# The FreeRTOS heap (FreeRTOSConfig.h; board_init.c's ucHeap in the OCRAM), at
# nearly three times its measured peak of 11.3 KB: task stacks and kernel
# objects. The kernel and board_init.c both take it from freertos_config.
target_compile_definitions(freertos_config INTERFACE ROSETTE_EVK_FREERTOS_HEAP_KIB=32)

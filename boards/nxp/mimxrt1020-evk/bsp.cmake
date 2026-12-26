# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# boards/nxp/mimxrt1020-evk/bsp.cmake — this board's own composition, added to rosette_bsp.
#
#   enet_netif.cpp    ports/net/lwip/board_netif.hpp over the RT1021's ENET
#                     (ROSETTE_NET_STACK=lwip, the default)
#   enet_freertos_tcp_interface.cpp
#                     ports/net/freertos_tcp/board_interface.hpp over the same
#                     ENET device (ROSETTE_NET_STACK=freertos_tcp)
#   ksz8081_phy.cpp   the PHY's RMII clock mode, for either
if(ROSETTE_NET_STACK STREQUAL "freertos_tcp")
  target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/enet_freertos_tcp_interface.cpp)
else()
  target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/enet_netif.cpp)
endif()
target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/ksz8081_phy.cpp)

if(NOT ROSETTE_OS STREQUAL "freertos")
  return()
endif()

# The kernel's failure hooks, printed on the console. They compile into the
# kernel library, where the kernel's calls to them resolve.
target_sources(freertos_kernel PRIVATE ${CMAKE_CURRENT_LIST_DIR}/freertos_fault_report.c)

# The FreeRTOS heap (FreeRTOSConfig.h; board_init.c's ucHeap in the OCRAM), at
# twice its largest measured peak (11.3 KB with lwIP, 16 KB with FreeRTOS+TCP): task stacks and kernel
# objects. The kernel and board_init.c both take it from freertos_config.
target_compile_definitions(freertos_config INTERFACE ROSETTE_EVK_FREERTOS_HEAP_KIB=32)

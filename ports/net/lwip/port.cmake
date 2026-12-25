# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ports/net/lwip — lwIP, adapted to rosette::net::SocketProvider.
#
# Included by cmake/rosette_net.cmake with ROSETTE_PORT_DIR set to this
# directory, after the `rosette_net` target exists. Runs under any ROSETTE_OS,
# bare metal included: lwIP is stepped by the network task (stack.hpp).
# Outputs, in rosette_net (headers are named from the repository root):
#   board_network.cpp  rosette/net/board_network.hpp: the NetworkConfig as lwIP
#                      DHCP, link-local, static, and SLAAC addressing
#   socket.cpp         the socket provider, over lwIP's raw UDP API
#   stack.cpp          lwIP start-up, stepping, and the functions it asks for
#   board_netif.hpp    the hooks a board implements over its network driver
#   lwipopts.h, arch/  lwIP's configuration
#
# Board input (board.cmake):
#   ROSETTE_NET_RX_RINGS_KIB      receive memory of each socket, in KiB;
#                                  unset, 8;4;4;4
#   ROSETTE_NET_RX_RINGS_SECTION  the input section it goes in; unset, .bss
#
# lwIP comes from LWIP_PATH (environment or -D) when set, or is fetched.

if(DEFINED ENV{LWIP_PATH} AND NOT LWIP_PATH)
  set(LWIP_PATH "$ENV{LWIP_PATH}")
endif()

if(NOT LWIP_PATH)
  include(FetchContent)
  # The commit STABLE-2_2_1_RELEASE names. SOURCE_SUBDIR has no CMake project:
  # the files are compiled below, with this port's lwipopts.h.
  FetchContent_Declare(rosette_lwip
    GIT_REPOSITORY https://github.com/lwip-tcpip/lwip.git
    GIT_TAG        77dcd25a72509eb83f72b033d219b1d40cd8eb95
    SOURCE_SUBDIR  rosette-no-cmake)
  FetchContent_MakeAvailable(rosette_lwip)
  set(LWIP_PATH "${rosette_lwip_SOURCE_DIR}")
endif()

file(GLOB _lwip_sources
  ${LWIP_PATH}/src/core/*.c
  ${LWIP_PATH}/src/core/ipv4/*.c
  ${LWIP_PATH}/src/core/ipv6/*.c)
target_sources(rosette_net PRIVATE
  ${_lwip_sources}
  ${LWIP_PATH}/src/netif/ethernet.c
  ${ROSETTE_PORT_DIR}/board_network.cpp
  ${ROSETTE_PORT_DIR}/socket.cpp
  ${ROSETTE_PORT_DIR}/stack.cpp)
set_source_files_properties(${_lwip_sources} ${LWIP_PATH}/src/netif/ethernet.c
  PROPERTIES COMPILE_OPTIONS "-w")
target_include_directories(rosette_net SYSTEM PUBLIC ${LWIP_PATH}/src/include)
target_include_directories(rosette_net PUBLIC ${ROSETTE_PORT_DIR} ${ROSETTE_ROOT})

if(ROSETTE_NET_RX_RINGS_KIB)
  string(REPLACE ";" "," _lwip_rx_rings "${ROSETTE_NET_RX_RINGS_KIB}")
  set_property(SOURCE ${ROSETTE_PORT_DIR}/socket.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "ROSETTE_NET_RX_RINGS_KIB=${_lwip_rx_rings}")
endif()

if(ROSETTE_NET_RX_RINGS_SECTION)
  set_property(SOURCE ${ROSETTE_PORT_DIR}/socket.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "ROSETTE_NET_RX_RINGS_SECTION=\"${ROSETTE_NET_RX_RINGS_SECTION}\"")
endif()

# The port calls the board's board_netif hooks, which are in rosette_bsp.
target_link_libraries(rosette_net PUBLIC $<TARGET_NAME_IF_EXISTS:rosette_bsp>)

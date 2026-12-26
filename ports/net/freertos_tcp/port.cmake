# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ports/net/freertos_tcp — FreeRTOS+TCP, adapted to rosette::net::SocketProvider.
#
# Included by cmake/rosette_net.cmake with ROSETTE_PORT_DIR set to this
# directory, after the `rosette_net` target exists. Needs ROSETTE_OS=freertos.
# Outputs, in rosette_net (headers are named from the repository root):
#   board_network.cpp    rosette/net/board_network.hpp: the NetworkConfig as
#                        FreeRTOS+TCP endpoints, and their addresses read back
#                        as the AddressSnapshot
#   socket.cpp, igmp.cpp the socket provider, and IGMP / MLD membership
#                        (FreeRTOS+TCP has neither); each socket receives into
#                        a ring (rosette/net/receive_ring_table.hpp)
#   random.cpp           the random numbers the stack asks the application for
#   interface.hpp        NetworkInterface<Device>: a FreeRTOS+TCP interface over
#                        any copying rosette::net::MacDevice (rosette/net/mac.hpp)
#   zero_copy_interface.hpp, zero_copy_buffer_pool.hpp
#                        ZeroCopyNetworkInterface<Device>: one over a
#                        rosette::net::ZeroCopyMacDevice, which moves frames in
#                        the stack's own buffers (rosette/net/zero_copy_mac.hpp)
#   interface_binding.hpp  what the two interfaces share
#   board_interface.hpp  the hook a board implements to register its interface
#                        (boards/wiznet/ does, over the WIZnet chip in
#                        MACRAW mode)
#   FreeRTOSIPConfig.h   the stack's configuration; a board may supply its own
#                        by putting its directory first
#
# Board input (board.cmake):
#   ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS  the stack's network buffers
#                        (ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS); unset, 10.
#                        A board whose MAC keeps buffers posted for reception
#                        adds those (the MIMXRT1020-EVK sets 14).
#   ROSETTE_NET_RX_RINGS_SECTION  the input section the sockets'
#                        receive rings go in (for example ".ocram.bss.rx_rings"
#                        on the MIMXRT1020-EVK); unset, they are in .bss.
#   ROSETTE_FREERTOS_TCP_ZERO_COPY  ON when the board's interface is a
#                        ZeroCopyNetworkInterface: BufferAllocation_1, whose
#                        buffers the board places (ZeroCopyBufferPool), and
#                        ipconfigZERO_COPY_TX_DRIVER. OFF (the default):
#                        BufferAllocation_2 from the FreeRTOS heap.
#
# FreeRTOS+TCP comes from FREERTOS_TCP_PATH (environment or -D) when set, or is
# fetched.

if(NOT TARGET freertos_kernel)
  message(FATAL_ERROR "ROSETTE_NET_STACK=freertos_tcp needs ROSETTE_OS=freertos")
endif()

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

# The board supplies the network interface. Left unset, FreeRTOS+TCP picks a
# port from the host system (libpcap on Linux/macOS), which is wrong for a
# firmware build.
set(FREERTOS_PLUS_TCP_NETWORK_IF "A_CUSTOM_NETWORK_IF" CACHE STRING "" FORCE)

# A custom interface is a target named freertos_plus_tcp_network_if, which
# FreeRTOS+TCP links. Rosette's interface is the board composition's
# NetworkInterface<Device>, compiled into rosette_bsp, so this target only
# satisfies the name.
if(NOT TARGET freertos_plus_tcp_network_if)
  add_library(freertos_plus_tcp_network_if INTERFACE)
endif()

if(ROSETTE_FREERTOS_TCP_ZERO_COPY)
  set(FREERTOS_PLUS_TCP_BUFFER_ALLOCATION "1" CACHE STRING "" FORCE)
else()
  set(FREERTOS_PLUS_TCP_BUFFER_ALLOCATION "2" CACHE STRING "" FORCE)
endif()

if(DEFINED ENV{FREERTOS_TCP_PATH})
  set(FREERTOS_TCP_PATH "$ENV{FREERTOS_TCP_PATH}")
endif()

# FreeRTOS+TCP's CMakeLists fetches a kernel of its own. The first declaration
# of a name wins, so this one hands it the kernel the OS port already added;
# the subdirectory does not exist, which keeps it from being added twice.
get_target_property(_ft_kernel_dir freertos_kernel SOURCE_DIR)
FetchContent_Declare(freertos_kernel
  SOURCE_DIR    "${_ft_kernel_dir}"
  SOURCE_SUBDIR rosette-already-added)

if(NOT TARGET freertos_plus_tcp)
  if(DEFINED FREERTOS_TCP_PATH AND EXISTS "${FREERTOS_TCP_PATH}")
    message(STATUS "Using local FreeRTOS+TCP: ${FREERTOS_TCP_PATH}")
    add_subdirectory(${FREERTOS_TCP_PATH} freertos_tcp EXCLUDE_FROM_ALL)
  else()
    message(STATUS "Fetching FreeRTOS-Plus-TCP V4.2.2 — first run only")
    FetchContent_Declare(freertos_tcp
      GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Plus-TCP.git
      GIT_TAG        V4.2.2
      GIT_SHALLOW    TRUE
      GIT_PROGRESS   TRUE
      GIT_SUBMODULES "")
    FetchContent_MakeAvailable(freertos_tcp)
  endif()
  target_include_directories(freertos_plus_tcp PUBLIC "${ROSETTE_PORT_DIR}")
  if(ROSETTE_FREERTOS_TCP_ZERO_COPY)
    target_compile_definitions(freertos_plus_tcp PUBLIC ipconfigZERO_COPY_TX_DRIVER=1)
  endif()
endif()

# The network buffer count is the board's; every translation unit that sizes
# a pool by ipconfigNUM_NETWORK_BUFFER_DESCRIPTORS (the stack, the board's
# ZeroCopyBufferPool) sees it through freertos_plus_tcp's interface.
if(DEFINED ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS)
  if(NOT ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR
      "ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS must be a positive count, not "
      "'${ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS}'")
  endif()

  target_compile_definitions(freertos_plus_tcp PUBLIC
    "ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS=${ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS}u")
endif()

# Receive-ring KiB per socket (receive_ring_table.hpp): a socket takes the
# smallest free ring, or the best fit for its set_receive_buffer_size(). The
# default 8;4;4 serves the RTPS user, metatraffic and SPDP sockets.
if(ROSETTE_NET_RX_RINGS_KIB)
  string(REPLACE ";" "," _freertos_rx_rings "${ROSETTE_NET_RX_RINGS_KIB}")
  set_property(SOURCE ${ROSETTE_PORT_DIR}/socket.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "ROSETTE_NET_RX_RINGS_KIB=${_freertos_rx_rings}")
endif()

# The rings are in .bss unless the board names an output section for them
# (ROSETTE_NET_RX_RINGS_SECTION); only the CPU touches them, so
# cached RAM away from the MAC's DMA memory suits them.
if(ROSETTE_NET_RX_RINGS_SECTION)
  set_property(SOURCE ${ROSETTE_PORT_DIR}/socket.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "ROSETTE_NET_RX_RINGS_SECTION=\"${ROSETTE_NET_RX_RINGS_SECTION}\"")
endif()

target_sources(rosette_net PRIVATE
  ${ROSETTE_PORT_DIR}/board_network.cpp
  ${ROSETTE_PORT_DIR}/socket.cpp
  ${ROSETTE_PORT_DIR}/igmp.cpp
  ${ROSETTE_PORT_DIR}/random.cpp)
# Headers are named from the repository root ("ports/net/freertos_tcp/socket.hpp"):
# several share a name with a portable header in include/rosette/net.
target_include_directories(rosette_net PUBLIC ${ROSETTE_ROOT})
target_link_libraries(rosette_net PUBLIC freertos_plus_tcp)

# Two pairs of static libraries call each other: FreeRTOS+TCP calls this
# port's application hooks (random.cpp, the host-name hook), and the board
# network calls the board's add_board_network_interface() in rosette_bsp.
# Each library of a pair lists the other, so the linker sees both orders.
target_link_libraries(freertos_plus_tcp PUBLIC rosette_net)
target_link_libraries(rosette_net PUBLIC $<TARGET_NAME_IF_EXISTS:rosette_bsp>)

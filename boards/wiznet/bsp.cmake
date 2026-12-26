# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# boards/wiznet — the composition every WIZnet board shares.
#
# A board selects it with ROSETTE_BOARD_COMMON=wiznet in its board.cmake;
# the root CMakeLists includes this file after creating `rosette_bsp` from the
# board's board_init.c. It combines the portable WIZnet driver with the bus
# the selected chip port supplies (its wiznet_board_bus.hpp, found on the
# chip port's include directory through rosette_platform):
#   wiznet_board_types.hpp        BoardChip / BoardBus / BoardDevice from board_config.h
#   wiznet_board_network.cpp      rosette/net/board_network.hpp over the chip's hardware
#                                 sockets (ROSETTE_NET_STACK=wiznet)
#   wiznet_macraw_interface.cpp   ports/net/freertos_tcp/freertos_tcp_board_interface.hpp:
#                                 the chip in MACRAW mode (ports/net/wiznet/macraw_device.hpp)
#                                 as FreeRTOS+TCP's network interface
#                                 (ROSETTE_NET_STACK=freertos_tcp)
#
# The composition names the WIZnet driver from the repository root
# ("ports/net/wiznet/device.hpp").
target_include_directories(rosette_bsp PUBLIC ${CMAKE_CURRENT_LIST_DIR} ${ROSETTE_ROOT})

if(ROSETTE_NET_STACK STREQUAL "wiznet")
  target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/wiznet_board_network.cpp)

  # The driver's receive path, the `wiznet_rx` RAM code group
  # (cmake/rosette_ram_code.cmake): from the socket's recv_from() through the
  # chip's register and RX-ring reads, the interrupt re-arm, and the ARP cache
  # refresh a received datagram makes; about 3 KB on the RP2040. The driver
  # is templates over the chip and bus, compiled here, so each name is its
  # mangled input section with the template arguments left as `*`; the ARP
  # cache is plain code in rosette_net and moves whole. The SPI transfers are
  # the SDK's, already in RAM.
  set(_wiznet "_ZN7rosette3net6wiznet")
  set(_device "${_wiznet}12WiznetDeviceI*EE")
  rosette_ram_code_group(wiznet_rx LIBRARY rosette_bsp FUNCTIONS
    "${_wiznet}15WiznetUdpSocketI*EE9recv_from*"
    "${_wiznet}20WiznetSocketProviderI*EE13wait_readable*"
    "${_wiznet}20WiznetSocketProviderI*EE19rearm_rx_interrupts*"
    "${_device}4read*" "${_device}5write*"
    "${_device}7read_u8*" "${_device}8read_u16*" "${_device}15read_u16_stable*"
    "${_device}8write_u8*" "${_device}9write_u16*"
    "${_device}9ring_read*" "${_device}23socket_rx_received_size*"
    "${_device}26set_socket_rx_read_pointer*" "${_device}20issue_socket_command*"
    "${_device}22clear_socket_interrupt*"
    "${_wiznet}17WiznetArpResolverI*EE10heard_from*"
    "${_wiznet}17WiznetArpResolverI*EE18sync_config_locked*"
    "_ZNK7rosette3net6wiznet17WiznetArpResolverI*EE8next_hop*"
    SOURCES ${ROSETTE_ROOT}/ports/net/wiznet/arp_cache.cpp)
elseif(ROSETTE_NET_STACK STREQUAL "freertos_tcp")
  target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/wiznet_macraw_interface.cpp)
else()
  message(FATAL_ERROR "boards/wiznet: no composition for ROSETTE_NET_STACK=${ROSETTE_NET_STACK}")
endif()

# Next hops the ARP cache holds (ports/net/wiznet/arp_cache.hpp): IPv4 sends
# then carry their MAC and the chip never ARPs inline. 0 leaves ARP to the
# chip, as does a part without socket-less ARP (the W5500) whatever the value.
#
# Empty (the default) sizes the table from the build's RTPS peer limit: one
# host per active peer, plus four for the NTP, DHCP and TFTP servers and the
# gateway, at 28 bytes of .bss an entry. The peer limit is a cache variable
# that the RTPS consumer declares after this file runs
# (RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS for rmw_rosette firmware,
# ROSETTE_RTPS_MAX_PEERS for bare RTPS), so the size is settled at the end of
# the configure step. A build without RTPS (the micro-ROS agent backend) talks
# to one agent host and the servers, and gets 4 + 4.
set(ROSETTE_WIZNET_ARP_CACHE_ENTRIES "" CACHE STRING
  "WIZnet ARP cache entries (empty: RTPS peer limit + 4; 0: the chip ARPs on each change of destination)")

function(_rosette_wiznet_size_arp_cache)
  set(entries "${ROSETTE_WIZNET_ARP_CACHE_ENTRIES}")
  if(entries STREQUAL "")
    if(DEFINED RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS)
      set(peers "${RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS}")
    elseif(DEFINED ROSETTE_RTPS_MAX_PEERS)
      set(peers "${ROSETTE_RTPS_MAX_PEERS}")
    else()
      set(peers 4)
    endif()

    math(EXPR entries "${peers} + 4")
  endif()

  target_compile_definitions(rosette_bsp PUBLIC "ROSETTE_WIZNET_ARP_CACHE_ENTRIES=${entries}")
  message(STATUS "wiznet: ARP cache holds ${entries} next hops")
endfunction()

cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL _rosette_wiznet_size_arp_cache)

# Receive-buffer KiB per hardware socket, one entry per socket; empty keeps the
# chip's default (see kBoardRxLayoutKib in wiznet_board_types.hpp, which checks
# it at compile time).
set(ROSETTE_WIZNET_RX_LAYOUT_KIB "" CACHE STRING
  "WIZnet receive-buffer KiB per socket, e.g. 8;2;1;1;1;1;1;1 (empty: chip default)")
if(ROSETTE_WIZNET_RX_LAYOUT_KIB)
  string(REPLACE ";" "," _wiznet_rx_layout "${ROSETTE_WIZNET_RX_LAYOUT_KIB}")
  target_compile_definitions(rosette_bsp PUBLIC
    "ROSETTE_WIZNET_RX_LAYOUT_KIB=${_wiznet_rx_layout}")
endif()

# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# The RTPS core's source files, listed once for every build that compiles it.
#
# The core is compiled by each consumer rather than linked as one library,
# because each consumer sizes the participant's tables and buffer pool with
# its own compile definitions (cmake/rosette_rtps.cmake for firmware that runs
# RTPS directly, rmw_rosette/cmake/rmw_rosette_capacity.cmake for rmw_rosette,
# the tests' own limits) and the one-definition rule needs every translation
# unit of an image to agree on them.
#
# Input:  ROSETTE_ROOT, the repository root.
# Output:
#   ROSETTE_RTPS_PROTOCOL_SOURCES  the protocol: message parsing, discovery,
#                                  writers and readers, participant (no I/O)
#   ROSETTE_RTPS_IO_SOURCES        the UDP transport over rosette::net sockets
#                                  and the participant driver that runs it
# A consumer also compiles one log backend (src/rtps/rtps_stdio_log.cpp or
# src/rtps/rtps_stderr_log.cpp) unless its log level is 0.
#
# The files a received datagram runs through, from the driver's receive loop to
# the reader that keeps the sample and the writer state an ACKNACK updates, are
# the `rtps_rx` RAM code group (cmake/rosette_ram_code.cmake): about 14 KB of
# code on the RP2040. Discovery (SPDP, SEDP, matching), fragment reassembly, and
# the writer's send path are not in it; neither is the socket driver, whose
# templates compile into the board's network source.

if(NOT DEFINED ROSETTE_ROOT)
  get_filename_component(ROSETTE_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." REALPATH)
endif()

set(ROSETTE_RTPS_PROTOCOL_SOURCES
  ${ROSETTE_ROOT}/src/rtps/buf_pool.cpp
  ${ROSETTE_ROOT}/src/rtps/buf_pool_stats_log.cpp
  ${ROSETTE_ROOT}/src/rtps/message_parser.cpp
  ${ROSETTE_ROOT}/src/rtps/participant.cpp
  ${ROSETTE_ROOT}/src/rtps/participant_peer_tiers.cpp
  ${ROSETTE_ROOT}/src/rtps/reader_proxy.cpp
  ${ROSETTE_ROOT}/src/rtps/sedp.cpp
  ${ROSETTE_ROOT}/src/rtps/endpoint_match_table.cpp
  ${ROSETTE_ROOT}/src/rtps/locator_ranking.cpp
  ${ROSETTE_ROOT}/src/rtps/history_cache.cpp
  ${ROSETTE_ROOT}/src/rtps/spdp.cpp
  ${ROSETTE_ROOT}/src/rtps/spdp_peer_records.cpp
  ${ROSETTE_ROOT}/src/rtps/stateful_writer.cpp
  ${ROSETTE_ROOT}/src/rtps/stateful_writer_replay.cpp
  ${ROSETTE_ROOT}/src/rtps/fragment_assembler.cpp
  ${ROSETTE_ROOT}/src/rtps/proxy_pool.cpp
  ${ROSETTE_ROOT}/src/rtps/stateful_reader.cpp
  ${ROSETTE_ROOT}/src/rtps/sn_window.cpp
  ${ROSETTE_ROOT}/src/rtps/held_changes.cpp
  ${ROSETTE_ROOT}/src/rtps/writer_proxy.cpp
)

set(ROSETTE_RTPS_IO_SOURCES
  ${ROSETTE_ROOT}/src/rtps/participant_driver.cpp
  ${ROSETTE_ROOT}/src/rtps/transport.cpp
)

include(${CMAKE_CURRENT_LIST_DIR}/rosette_ram_code.cmake)
rosette_ram_code_group(rtps_rx SOURCES
  ${ROSETTE_ROOT}/src/rtps/participant_driver.cpp
  ${ROSETTE_ROOT}/src/rtps/transport.cpp
  ${ROSETTE_ROOT}/src/rtps/message_parser.cpp
  ${ROSETTE_ROOT}/src/rtps/stateful_reader.cpp
  ${ROSETTE_ROOT}/src/rtps/writer_proxy.cpp
  ${ROSETTE_ROOT}/src/rtps/held_changes.cpp
  ${ROSETTE_ROOT}/src/rtps/sn_window.cpp
  ${ROSETTE_ROOT}/src/rtps/reader_proxy.cpp
  ${ROSETTE_ROOT}/src/rtps/buf_pool.cpp)

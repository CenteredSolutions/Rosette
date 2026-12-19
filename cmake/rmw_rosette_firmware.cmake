# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# rmw_rosette_firmware — stock ROS 2 C client libraries over rmw_rosette,
# linked into a firmware image.
#
# A firmware ROS stack has two halves that change at very different rates:
#
#   ros2_c_client_stack  rcl, rcl_action, rclc, rcutils, rosidl and the message
#                        packages, cross-compiled once as static libraries by
#                        micro_ros_setup's generate_lib flow. Rosette uses its
#                        per-package libraries from mcu_ws/install/lib and never
#                        its merged libmicroros.a, so the micro-ROS middleware
#                        (rmw_microxrcedds, microxrcedds_client) is not linked.
#   rmw_rosette_firmware rmw_rosette and the RTPS core, compiled here with the
#                        board's toolchain, platform port, and capacity, so a
#                        change to either rebuilds only these sources.
#
# rcl calls the rmw_* entry points directly (a static image has no
# rmw_implementation loader), so rmw_rosette_firmware is the image's only rmw.
# The network port (rmw_rosette/include/rmw_rosette/network_port.hpp)
# forwards to the board network (rosette/net/board_network.hpp), which the
# board's BSP defines; the firmware calls bring_up_board_network() before
# rcl_init().
#
# Inputs:
#   ROSETTE_ROS2_C_STACK_DIR   the cross-built colcon install prefix, e.g.
#                              <micro-ROS workspace>/firmware/mcu_ws/install
#   RMW_ROSETTE_*              capacity limits (rmw_rosette/cmake/
#                              rmw_rosette_capacity.cmake); the defaults below
#                              suit one rclc node on a WIZnet board.
#
# Output: INTERFACE target `rmw_rosette_firmware`, the one target a firmware
# links. It carries the stack's headers, the STATIC library
# `rmw_rosette_static`, and one linker group holding that library together
# with every stack archive: rcl calls rmw_rosette, which calls rcutils and the
# type supports, so the archives reference each other in both directions and
# a group resolves them regardless of order.

if(TARGET rmw_rosette_firmware)
  return()
endif()

# A firmware may include this file from its own directory, where a value from
# its rosette_config.cmake is a normal variable that declaring the cache entry
# below must not remove (CMP0126 NEW). include() scopes this to the file.
if(POLICY CMP0126)
  cmake_policy(SET CMP0126 NEW)
endif()

set(ROSETTE_ROS2_C_STACK_DIR "" CACHE PATH
    "Cross-built ROS 2 C client stack install prefix (micro-ROS workspace firmware/mcu_ws/install)")
if(NOT ROSETTE_ROS2_C_STACK_DIR)
  message(STATUS "rmw_rosette_firmware: ROSETTE_ROS2_C_STACK_DIR not set; rclc firmware targets skipped")
  return()
endif()
if(NOT EXISTS "${ROSETTE_ROS2_C_STACK_DIR}/lib/librcl.a")
  message(FATAL_ERROR "ROSETTE_ROS2_C_STACK_DIR='${ROSETTE_ROS2_C_STACK_DIR}' has no lib/librcl.a")
endif()

# ------------------------------------------------------------
# ros2_c_client_stack
# ------------------------------------------------------------
# Humble installs most headers under include/<package>/<package>/..., so every
# package directory is an include root; a few packages (rclc) install
# directly under include/.
file(GLOB _r2_include_roots LIST_DIRECTORIES true "${ROSETTE_ROS2_C_STACK_DIR}/include/*")
list(PREPEND _r2_include_roots "${ROSETTE_ROS2_C_STACK_DIR}/include")

# Every static library except the micro-ROS middleware. Message packages are
# included whole; the linker keeps only the type supports the firmware names.
file(GLOB _r2_libs "${ROSETTE_ROS2_C_STACK_DIR}/lib/lib*.a")
list(FILTER _r2_libs EXCLUDE REGEX "/lib(rmw_microxrcedds|microxrcedds_client)\\.a$")

add_library(ros2_c_client_stack_headers INTERFACE)
target_include_directories(ros2_c_client_stack_headers SYSTEM INTERFACE ${_r2_include_roots})

# ------------------------------------------------------------
# Capacity: one rclc node, no parameter server, no rosout (rcl is built with
# RCL_LOGGING_ENABLED=OFF), over a 1472-octet link. Cache defaults, so a board
# or the command line can override any of them. RMW_ROSETTE_GROW_TABLES is off for
# a firmware OS, so every discovery table is static storage of these sizes.
# ------------------------------------------------------------
set(RMW_ROSETTE_MAX_NODES 1 CACHE STRING "Nodes per process")
set(RMW_ROSETTE_MAX_PUBLISHERS 4 CACHE STRING "Application publishers")
set(RMW_ROSETTE_MAX_SUBSCRIPTIONS 4 CACHE STRING "Application subscriptions")
set(RMW_ROSETTE_MAX_SERVICES 4 CACHE STRING "Application services")
set(RMW_ROSETTE_MAX_CLIENTS 2 CACHE STRING "Application service clients")
set(RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE 0 CACHE STRING "Parameter services per node")
set(RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE 0 CACHE STRING "Publishers each node creates itself")
set(RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS 8 CACHE STRING "Remote DDS participants exchanging endpoint discovery")
set(RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS 96 CACHE STRING "Remote DDS participants known, active or parked")
set(RMW_ROSETTE_MAX_MATCHED_ENDPOINTS 8 CACHE STRING "Remote matches per local endpoint")
set(RMW_ROSETTE_MATCH_WAITERS ${RMW_ROSETTE_MAX_MATCHED_ENDPOINTS} CACHE STRING "Matches waiting at once for a proxy")
set(RMW_ROSETTE_MAX_REMOTE_ENDPOINTS 64 CACHE STRING "Remote writers (and readers) known from SEDP; when full, only those matching a local endpoint are admitted")
# The link's datagram limit is the board's (cmake/rosette_rtps.cmake declares
# the same cache entry); declaring it here too keeps this file independent of
# which firmware target the tree configures first.
set(ROSETTE_RTPS_MAX_DATAGRAM_SIZE 1472 CACHE STRING "Largest UDP payload the link carries")
set(RMW_ROSETTE_MAX_DATAGRAM_SIZE ${ROSETTE_RTPS_MAX_DATAGRAM_SIZE} CACHE STRING "Largest UDP datagram")
set(RMW_ROSETTE_MAX_SAMPLE_SIZE 4096 CACHE STRING "Largest serialized message")
set(RMW_ROSETTE_LARGE_BUFFERS 2 CACHE STRING "Blocks of RMW_ROSETTE_MAX_SAMPLE_SIZE")
# A board holds few changes behind a loss: each pins a block, and an rclc
# node's writers are shallow. A board that reads a writer deeper than 4 at
# more than one change per round trip raises the per-reader window to that
# depth (rmw_rosette_capacity.cmake explains why).
set(RMW_ROSETTE_HELD_CHANGES 8 CACHE STRING "Changes all reliable readers hold behind a lost one")
set(RMW_ROSETTE_READER_HELD_CHANGES 4 CACHE STRING "Changes one reader holds behind a lost one; its hold window")
set(RMW_ROSETTE_POOL_PROFILE firmware CACHE STRING "Buffer-pool layout")
include(${ROSETTE_ROOT}/rmw_rosette/cmake/rmw_rosette_capacity.cmake)

# ------------------------------------------------------------
# rmw_rosette_static
# ------------------------------------------------------------
set(_rr_dir ${ROSETTE_ROOT}/rmw_rosette)
include(${ROSETTE_ROOT}/cmake/rosette_rtps_sources.cmake)
add_library(rmw_rosette_static STATIC
  ${_rr_dir}/src/introspection_c_codec.cpp
  ${_rr_dir}/src/message_codec.cpp
  ${_rr_dir}/src/serialize_for_write.cpp
  ${_rr_dir}/src/rmw_init.cpp
  ${_rr_dir}/src/argument_checks.cpp
  ${_rr_dir}/src/rmw_node.cpp
  ${_rr_dir}/src/rmw_publisher.cpp
  ${_rr_dir}/src/rmw_subscription.cpp
  ${_rr_dir}/src/rmw_service.cpp
  ${_rr_dir}/src/rmw_client.cpp
  ${_rr_dir}/src/rmw_guard_condition.cpp
  ${_rr_dir}/src/rmw_wait_set.cpp
  ${_rr_dir}/src/rmw_graph.cpp
  ${_rr_dir}/src/local_node_entities.cpp
  ${_rr_dir}/src/ros_discovery_info_writer.cpp
  ${_rr_dir}/src/rmw_implementation_info.cpp
  ${_rr_dir}/src/rmw_loaned_message.cpp
  ${_rr_dir}/src/rmw_qos.cpp
  ${_rr_dir}/src/rmw_qos_event.cpp
  ${_rr_dir}/src/rmw_serialize.cpp
  ${_rr_dir}/src/service_endpoints.cpp
  ${_rr_dir}/src/compat/cyclone_request_header.cpp
  ${_rr_dir}/src/compat/cyclone_service_user_data.cpp
  ${_rr_dir}/src/compat/service_dialect.cpp
  ${ROSETTE_RTPS_PROTOCOL_SOURCES}
  ${ROSETTE_RTPS_IO_SOURCES}
  ${ROSETTE_ROOT}/src/rtps/rtps_stdio_log.cpp
)
target_include_directories(rmw_rosette_static
  PUBLIC  ${_rr_dir}/include
  PRIVATE ${ROSETTE_ROOT}/include ${ROSETTE_ROOT}/include/rosette/rtps
)
set(ROSETTE_RMW_LOG_LEVEL 2 CACHE STRING "rosette::rtps log level inside rmw_rosette_static (0-5)")
# micro-ROS generates CDR callbacks for every message; rmw_rosette prefers
# them (rmw_rosette/include/rmw_rosette/message_codec.hpp), and rcl built with
# ROSIDL_TYPESUPPORT_SINGLE_TYPESUPPORT hands out only those handles.
# micro-ROS also builds rcl with RCL_COMMAND_LINE_ENABLED off, so rcl_init()
# passes rmw_init() a null enclave, which rmw_rosette then accepts.
target_compile_definitions(rmw_rosette_static PRIVATE
  RTPS_LOG_LEVEL=${ROSETTE_RMW_LOG_LEVEL}
  RMW_ROSETTE_HAVE_MICROXRCEDDS_TYPESUPPORT
  RMW_ROSETTE_RCL_WITHOUT_COMMAND_LINE=1
)
# Network port (rmw_rosette/network_port.hpp): forwards to the board network
# (rosette/net/board_network.hpp), which the board's BSP defines.
target_sources(rmw_rosette_static PRIVATE ${_rr_dir}/src/network_port.cpp)
if(TARGET rosette_bsp)
  target_link_libraries(rmw_rosette_static PUBLIC rosette_bsp)
endif()
rmw_rosette_apply_capacity(rmw_rosette_static)
target_link_libraries(rmw_rosette_static PUBLIC ros2_c_client_stack_headers rosette_platform rosette_net)

# Features of the micro-ROS distribution the stack was built from
# (rmw_rosette/ros_features.h); probed against the same headers the library compiles with.
include(${_rr_dir}/cmake/rmw_rosette_ros_features.cmake)
rmw_rosette_probe_ros_features(rmw_rosette_static INCLUDE_DIRS ${_r2_include_roots})

# ------------------------------------------------------------
# rmw_rosette_firmware
# ------------------------------------------------------------
add_library(rmw_rosette_firmware INTERFACE)
target_link_libraries(rmw_rosette_firmware INTERFACE
  rmw_rosette_static
  "-Wl,--start-group" $<TARGET_FILE:rmw_rosette_static> ${_r2_libs} "-Wl,--end-group")

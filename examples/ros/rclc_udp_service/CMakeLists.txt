# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ros/rclc_udp_service — examples/net/udp_service beside a stock rclc node.
if(NOT TARGET rosette_bsp)
    return()
endif()

# The participant holds three sockets, and DHCP and SNTP open a fourth now and
# then (main.cpp), so the service needs a fifth. The W5100S has four; so has
# lwIP unless the build gives it more receive rings.
if(ROSETTE_BOARD MATCHES "^w5100s")
    return()
endif()

list(LENGTH ROSETTE_NET_RX_RINGS_KIB _rings)
if(ROSETTE_NET_STACK STREQUAL "lwip" AND _rings LESS 5)
    return()
endif()

include(${ROSETTE_ROOT}/cmake/rmw_rosette_firmware.cmake)
if(NOT TARGET rmw_rosette_firmware)
    return()
endif()

add_executable(rclc_udp_service main.cpp
    ${ROSETTE_ROOT}/examples/net/udp_service/measure_service.cpp)
target_include_directories(rclc_udp_service PRIVATE ${ROSETTE_ROOT})
target_link_libraries(rclc_udp_service PRIVATE rmw_rosette_firmware rosette_session rosette_bsp)
rosette_add_image_outputs(rclc_udp_service)

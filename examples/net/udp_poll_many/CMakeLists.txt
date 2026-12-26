# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# net/udp_poll_many — two UDP services (ports 7002 and 7003) over IPv4 and IPv6,
# from one loop and one list of sockets.
if(NOT TARGET rosette_bsp)
    return()
endif()

add_executable(net_udp_poll_many main.cpp)
target_link_libraries(net_udp_poll_many PRIVATE rosette_bsp)
rosette_add_image_outputs(net_udp_poll_many)

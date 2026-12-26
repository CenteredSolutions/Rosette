# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# net/udp_poll — one UDP socket (port 7001) polled from a loop with periodic work.
if(NOT TARGET rosette_bsp)
    return()
endif()

add_executable(net_udp_poll main.cpp)
target_link_libraries(net_udp_poll PRIVATE rosette_bsp)
rosette_add_image_outputs(net_udp_poll)

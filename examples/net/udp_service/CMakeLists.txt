# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# net/udp_service — a UDP service (port 7004) written as a state machine.
if(NOT TARGET rosette_bsp)
    return()
endif()

add_executable(net_udp_service main.cpp measure_service.cpp)
target_link_libraries(net_udp_service PRIVATE rosette_bsp)
rosette_add_image_outputs(net_udp_service)

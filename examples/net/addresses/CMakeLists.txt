# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# net/addresses — how a firmware asks for its addresses: DHCP with a static or
# link-local fallback, a static address, or IPv4 and IPv6 together.
#
#   cmake -S . -B build/pico2 -DROSETTE_BOARD=w5100s-evb-pico2 \
#         -DROSETTE_ENABLE_MICRO_ROS=OFF -DADDRESSES_NETWORK=kDhcpThenStatic
#   cmake --build build/pico2 --target net_addresses
#   tools/pico_uf2_flash.py build/pico2/examples/net/addresses/net_addresses.uf2 --monitor 60
if(NOT TARGET rosette_bsp)
    return()
endif()

set(ADDRESSES_NETWORK "kDhcpThenStatic" CACHE STRING
    "The NetworkConfig in examples/net/addresses/networks.hpp that net_addresses runs")

add_executable(net_addresses main.cpp)
target_compile_definitions(net_addresses PRIVATE ADDRESSES_NETWORK=${ADDRESSES_NETWORK})
target_link_libraries(net_addresses PRIVATE rosette_bsp)
rosette_add_image_outputs(net_addresses)

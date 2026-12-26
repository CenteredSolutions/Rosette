# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# rclc_chatter — a stock rclc application with rmw_rosette as its middleware
# (no agent). It builds for any board with a network (a rosette_bsp), linked
# against the ROS 2 C client stack cross-built for the board's CPU.
#
# W5100S-EVB-Pico2:
#
#   cmake -S . -B build-hw/pico2 -DROSETTE_BOARD=w5100s-evb-pico2 \
#         -DROSETTE_MICRO_ROS_BOOTSTRAP_ON_BUILD=OFF \
#         -DROSETTE_ROS2_C_STACK_DIR=$PWD/build-micro-ros-pico2/firmware/mcu_ws/install
#   cmake --build build-hw/pico2 --target rclc_chatter
#   tools/pico_uf2_flash.py build-hw/pico2/examples/rclc_chatter/rclc_chatter.uf2 --monitor 60
#
# MIMXRT1020-EVK (Cortex-M7, its own C client stack), flashed through its
# on-board DAPLink:
#
#   cmake -S . -B build-hw/rt1020-evk -DROSETTE_BOARD=mimxrt1020-evk \
#         -DROSETTE_ROS2_C_STACK_DIR=$PWD/build-micro-ros-imxrt/firmware/mcu_ws/install
#   cmake --build build-hw/rt1020-evk --target rclc_chatter
#   pyocd flash -t mimxrt1020 build-hw/rt1020-evk/examples/rclc_chatter/rclc_chatter.hex
if(NOT TARGET rosette_bsp)
    return()
endif()

# What main.cpp creates: one publisher (chatter) and one subscription
# (command), with no services or clients. These are facts of the code, so
# they are set here rather than cached; the network-sized inputs (peers,
# remote endpoints, matches) keep their board or command-line values. A build
# tree has one rmw_rosette_static, sized by the first example that includes
# rmw_rosette_firmware.cmake: on a WIZnet board led_files does, with its five
# services, so these apply where rclc_chatter is the only rclc example
# (the MIMXRT1020-EVK).
set(RMW_ROSETTE_MAX_PUBLISHERS 1)
set(RMW_ROSETTE_MAX_SUBSCRIPTIONS 1)
set(RMW_ROSETTE_MAX_SERVICES 0)
set(RMW_ROSETTE_MAX_CLIENTS 0)
include(${ROSETTE_ROOT}/cmake/rmw_rosette_firmware.cmake)
if(NOT TARGET rmw_rosette_firmware)
    return()
endif()

add_executable(rclc_chatter main.cpp)
target_include_directories(rclc_chatter PRIVATE ${ROSETTE_ROOT}/include)
target_link_libraries(rclc_chatter PRIVATE rmw_rosette_firmware rosette_session rosette_bsp)
rosette_add_image_outputs(rclc_chatter)

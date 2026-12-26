# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# control_loop — rclc on core 0 and a 5 ms control loop on core 1, with no
# RTOS. Built from the repo root with the cross-built ROS 2 C client stack:
#
#   cmake -S . -B build-hw/pico2 -DROSETTE_BOARD=w5100s-evb-pico2 \
#         -DROSETTE_MICRO_ROS_BOOTSTRAP_ON_BUILD=OFF \
#         -DROSETTE_ROS2_C_STACK_DIR=$PWD/build-micro-ros-pico2/firmware/mcu_ws/install
#   cmake --build build-hw/pico2 --target control_loop
#   tools/pico_uf2_flash.py build-hw/pico2/examples/ros/control_loop/control_loop.uf2 --monitor 60

# Bare metal only: under FreeRTOS the kernel decides what runs on core 1.
if(NOT ROSETTE_BOARD_ENABLE_WIZNET OR NOT ROSETTE_BOARD_ENABLE_PICO_SDK OR ROSETTE_BOARD_ENABLE_FREERTOS)
    return()
endif()

include(${ROSETTE_ROOT}/cmake/rmw_rosette_firmware.cmake)
if(NOT TARGET rmw_rosette_firmware)
    return()
endif()

if(RMW_ROSETTE_MAX_SERVICES LESS 3)
    message(WARNING "control_loop skipped: its three services need -DRMW_ROSETTE_MAX_SERVICES=3 or more")
    return()
endif()

add_executable(control_loop main.cpp axis_loop.cpp)
target_include_directories(control_loop PRIVATE ${ROSETTE_ROOT}/include)
# pico_multicore also gives the SDK's flash_safe_execute() its core lockout,
# which axis_loop.cpp opts in to.
target_link_libraries(control_loop PRIVATE
    rmw_rosette_firmware rosette_session rosette_storage rosette_bsp pico_multicore)
rosette_add_image_outputs(control_loop)

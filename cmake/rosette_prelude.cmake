# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# cmake/rosette_prelude.cmake
#
# Board selection and toolchain setup that MUST run before the first project()
# call (so the Pico SDK can install its cross toolchain). Included by the repo
# root CMakeLists and by any standalone example that wants to build for a real
# board.
#
# Usage in a standalone top-level CMakeLists:
#
#   cmake_minimum_required(VERSION 3.21)
#   include(${ROSETTE_DIR}/cmake/rosette_prelude.cmake)
#   project(my_firmware C CXX ASM)
#   add_subdirectory(${ROSETTE_DIR} rosette)
#   include(${ROSETTE_ROOT}/cmake/rmw_rosette_firmware.cmake)
#   add_executable(my_firmware main.cpp)
#   target_link_libraries(my_firmware PRIVATE rmw_rosette_firmware rosette_session rosette_bsp)
#
# The prelude reads the project's rosette_config.cmake (cmake/rosette_config.cmake)
# and sets ROSETTE_ROOT in the including scope, for the modules a firmware
# includes from its own directory.

include_guard(GLOBAL)

# A setting in rosette_config.cmake is a normal variable; declaring its cache
# entry later must not remove it (CMP0126 NEW). include() scopes this to the
# prelude and the files it reads.
if(POLICY CMP0126)
    cmake_policy(SET CMP0126 NEW)
endif()

# ------------------------------------------------------------
# Build type: Release unless the caller names one. CMake's own default is
# no build type at all, which passes no -O flag, so GCC compiles at -O0. On a
# board running from QSPI flash that is ruinous: at -O0 an IP stack on a
# 500 MHz Cortex-M7 spent 266 us per received frame and dropped frames in a
# discovery burst. The Pico SDK applies the same default on its
# boards; setting it here gives every board the same optimisation.
# Pass -DCMAKE_BUILD_TYPE=Debug (or RelWithDebInfo) to step through code.
# ------------------------------------------------------------
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Rosette: CMAKE_BUILD_TYPE not set, using Release")
    set(CMAKE_BUILD_TYPE Release CACHE STRING
        "Debug | Release | MinSizeRel | RelWithDebInfo" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        Debug Release MinSizeRel RelWithDebInfo)
endif()

set(ROSETTE_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/.." CACHE INTERNAL
    "Rosette repository root")
set(ROSETTE_ROOT "${ROSETTE_SOURCE_DIR}")

# ------------------------------------------------------------
# Board selection — pass -DROSETTE_BOARD=<name>:
#   posix              Host / POSIX (default on macOS)
#   w5100s-evb-pico   WIZnet W5100S-EVB-Pico   (RP2040)
#   w5100s-evb-pico2  WIZnet W5100S-EVB-Pico2  (RP2350, default elsewhere)
#   w6100-evb-pico    WIZnet W6100-EVB-Pico    (RP2040)
#   w6100-evb-pico2   WIZnet W6100-EVB-Pico2   (RP2350)
#   w6300-evb-pico2   WIZnet W6300-EVB-Pico2   (RP2350, QSPI single-lane — provisional)
#   micromod-teensy-w5500
#                     SparkFun MicroMod Teensy + Ethernet Function Board (i.MX RT1062, W5500)
#   mimxrt1020-evk    NXP MIMXRT1020-EVK      (i.MX RT1021, ENET + lwIP)
# ------------------------------------------------------------
set(_rosette_default_board "w5100s-evb-pico2")
if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Darwin")
    set(_rosette_default_board "posix")
endif()

set(ROSETTE_BOARD "${_rosette_default_board}" CACHE STRING
    "Target board: posix | w5100s-evb-pico | w5100s-evb-pico2 | w6100-evb-pico | w6100-evb-pico2 | w6300-evb-pico2 | micromod-teensy-w5500 | mimxrt1020-evk | linux-tap")
set_property(CACHE ROSETTE_BOARD PROPERTY STRINGS
    posix w5100s-evb-pico w5100s-evb-pico2 w6100-evb-pico w6100-evb-pico2 w6300-evb-pico2
    micromod-teensy-w5500 mimxrt1020-evk linux-tap)

# The firmware project's rosette_config.cmake (cmake/rosette_config.cmake) may
# pick the board, so it is read first, and its values are set again after the
# board's so they win.
include("${CMAKE_CURRENT_LIST_DIR}/rosette_config.cmake")
rosette_config_load()

include("${CMAKE_CURRENT_LIST_DIR}/boards.cmake")
rosette_select_board(${ROSETTE_BOARD})
rosette_config_apply()

# The board's chip port may set up a cross toolchain, which must happen before
# project(): ports/chip/<chip>/prelude.cmake, when it exists.
include("${CMAKE_CURRENT_LIST_DIR}/rosette_ports.cmake")
rosette_require_port(_rosette_prelude_chip chip "${ROSETTE_CHIP}" ROSETTE_CHIP)
if(EXISTS "${_rosette_prelude_chip}/prelude.cmake")
    include("${_rosette_prelude_chip}/prelude.cmake")
endif()

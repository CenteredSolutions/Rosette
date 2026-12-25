# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# cmake/boards.cmake
#
# Defines rosette_select_board(BOARD_NAME), which loads
# boards/<vendor>/<name>/board.cmake before project(). A board chooses one port on each axis and supplies its
# wiring; board.cmake sets, in the caller's scope:
#
#   ROSETTE_CHIP, ROSETTE_OS, ROSETTE_NET_STACK
#                         the ports (ports/chip/, ports/os/, ports/net/)
#   ROSETTE_BOARD_COMMON  optional: a vendor folder under boards/ whose
#                         bsp.cmake adds to the rosette_bsp target: wiznet, for
#                         a board of any vendor with a WIZnet chip
#   ROSETTE_PROCESSOR, pins, and whatever its chip port's prelude reads
#                         (PICO_BOARD for rp2)
#
# A board with a board_init.c gets a rosette_bsp library (the root
# CMakeLists). ROSETTE_BOARD_DIR names the board's directory.
#
# A name is a board when <dir>/<vendor>/<name>/board.cmake exists, for <dir>
# this repository's boards/ and then each entry of ROSETTE_BOARD_DIRS (a
# firmware project's own boards), the same way ROSETTE_PORT_DIRS extends
# ports/. The vendor folder is for people browsing: builds name the board
# alone, or <vendor>/<name> when two vendors use one name. A project with few
# boards may leave the vendor out: <dir>/<name>/board.cmake works too.
#
# The folder above a board is on its include path after the board's own, so a
# header its vendor's boards share goes there once (boards/wiznet/board.h).
#
# ROSETTE_BOARD_ENABLE_PICO_SDK / _FREERTOS / _WIZNET are not board settings:
# the rp2 chip port, the freertos OS port, and the wiznet network port set them
# ON, for examples that use one of those directly.

function(rosette_select_board BOARD_NAME)
    get_filename_component(_root_boards "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../boards" REALPATH)
    set(board_dir "")
    foreach(_dir IN LISTS _root_boards ROSETTE_BOARD_DIRS)
        file(GLOB _found "${_dir}/${BOARD_NAME}/board.cmake" "${_dir}/*/${BOARD_NAME}/board.cmake")
        list(LENGTH _found _count)
        if(_count GREATER 1)
            message(FATAL_ERROR
                "Rosette board '${BOARD_NAME}' is ambiguous; name it <vendor>/${BOARD_NAME}: ${_found}")
        elseif(_count EQUAL 1)
            get_filename_component(board_dir "${_found}" DIRECTORY)
            break()
        endif()
    endforeach()

    if(NOT board_dir)
        message(FATAL_ERROR
            "Unknown Rosette board '${BOARD_NAME}': no <vendor>/${BOARD_NAME}/board.cmake "
            "under ${_root_boards} or ROSETTE_BOARD_DIRS")
    endif()

    set(board_cmake "${board_dir}/board.cmake")

    set(ROSETTE_BOARD_DIR "${board_dir}" PARENT_SCOPE)
    include("${board_cmake}")
endfunction()

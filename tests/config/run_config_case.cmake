# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# One rosette_config.cmake test case: cmake -DCASE=<name> -DROSETTE_DIR=<repo>
# -DWORK=<dir> -P run_config_case.cmake. The case writes a firmware project,
# configures it, and fails with FATAL_ERROR when a value differs from the one
# docs/configuration.md promises.
#
# The firmware project includes rosette_rtps.cmake from its own directory, as
# a firmware that uses the RTPS core does, so the value checked is the
# RTPS_MAX_PEERS compile definition on the rosette_rtps target, which is what
# the code is built with.

set(project_dir "${WORK}/${CASE}")
set(build_dir "${WORK}/${CASE}-build")
file(REMOVE_RECURSE "${project_dir}" "${build_dir}")
file(MAKE_DIRECTORY "${project_dir}")

# VERSION 3.20 leaves CMP0126 OLD in the project's directory, the case the
# settings modules must handle themselves.
file(WRITE "${project_dir}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.20)
include(${ROSETTE_DIR}/cmake/rosette_prelude.cmake)
project(config_fixture C CXX ASM)
add_subdirectory(${ROSETTE_DIR} rosette)
include(\${ROSETTE_ROOT}/cmake/rosette_rtps.cmake)
get_target_property(defs rosette_rtps INTERFACE_COMPILE_DEFINITIONS)
list(FILTER defs INCLUDE REGEX \"^RTPS_MAX_(KNOWN_)?PEERS=\")
get_directory_property(os DIRECTORY ${ROSETTE_DIR} DEFINITION ROSETTE_OS)
message(STATUS \"probe defs=\${defs}\")
message(STATUS \"probe os=\${os}\")
")

function(write_settings path)
    list(JOIN ARGN "\n" text)
    file(WRITE "${path}" "${text}\n")
endfunction()

# Configures the project and sets `out` to its output; `expect` is OK or FAIL.
function(configure expect)
    execute_process(
        COMMAND ${CMAKE_COMMAND} -S "${project_dir}" -B "${build_dir}"
                -DFETCHCONTENT_BASE_DIR=${WORK}/_deps ${ARGN}
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE output)
    if(expect STREQUAL "OK" AND NOT result EQUAL 0)
        message(FATAL_ERROR "configure failed:\n${output}")
    elseif(expect STREQUAL "FAIL" AND result EQUAL 0)
        message(FATAL_ERROR "configure succeeded, expected an error:\n${output}")
    endif()

    set(out "${output}" PARENT_SCOPE)
endfunction()

function(expect_in text)
    if(NOT out MATCHES "${text}")
        message(FATAL_ERROR "expected '${text}' in the configure output:\n${out}")
    endif()
endfunction()

function(expect_cache name value)
    file(STRINGS "${build_dir}/CMakeCache.txt" line REGEX "^${name}:")
    if(NOT line MATCHES ":[A-Z]+=${value}$")
        message(FATAL_ERROR "expected ${name}=${value} in CMakeCache.txt, found '${line}'")
    endif()
endfunction()

set(settings "${project_dir}/rosette_config.cmake")

if(CASE STREQUAL "limit_on_first_configure")
    # The cache entry is declared after the file is read, on the very first
    # configure: the file's value must still be the one built.
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_PEERS 5)")
    configure(OK)
    expect_in("probe defs=RTPS_MAX_PEERS=5;")
    expect_cache(ROSETTE_RTPS_MAX_PEERS 5)

elseif(CASE STREQUAL "board_choice_overridden")
    # posix's board.cmake picks ROSETTE_OS=posix; the file's value wins.
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_OS stub)")
    configure(OK)
    expect_in("Ports       : chip host, os stub")
    expect_in("probe os=stub")

elseif(CASE STREQUAL "unknown_name_fails")
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_PERES 5)")
    configure(FAIL)
    expect_in("sets ROSETTE_RTPS_MAX_PERES, which is not a Rosette setting")

elseif(CASE STREQUAL "matched_endpoints_above_a_byte_fails")
    # An endpoint counts its matches in an octet.
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_MATCHED_ENDPOINTS 256)")
    configure(FAIL)
    expect_in("ROSETTE_RTPS_MAX_MATCHED_ENDPOINTS .256. must be 1 to 255")

elseif(CASE STREQUAL "removed_line_reverts")
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_PEERS 5)")
    configure(OK)
    expect_in("probe defs=RTPS_MAX_PEERS=5;")
    write_settings("${settings}" "set(ROSETTE_BOARD posix)")
    configure(OK)
    expect_in("probe defs=RTPS_MAX_PEERS=8;")
    expect_cache(ROSETTE_RTPS_MAX_PEERS 8)

elseif(CASE STREQUAL "command_line_sets_other_settings")
    # -D sets a setting the file leaves alone, and not one the file sets.
    write_settings("${settings}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_PEERS 5)")
    configure(OK -DROSETTE_RTPS_MAX_KNOWN_PEERS=12 -DROSETTE_RTPS_MAX_PEERS=6)
    expect_in("probe defs=RTPS_MAX_PEERS=5;RTPS_MAX_KNOWN_PEERS=12")

elseif(CASE STREQUAL "no_settings_file")
    configure(OK -DROSETTE_BOARD=posix)
    expect_in("probe defs=RTPS_MAX_PEERS=8;RTPS_MAX_KNOWN_PEERS=8")
    if(out MATCHES "Rosette settings:")
        message(FATAL_ERROR "a project without rosette_config.cmake reported one:\n${out}")
    endif()

elseif(CASE STREQUAL "settings_file_from_another_path")
    set(variant "${project_dir}/variants/small.cmake")
    write_settings("${variant}" "set(ROSETTE_BOARD posix)" "set(ROSETTE_RTPS_MAX_PEERS 3)")
    configure(OK -DROSETTE_CONFIG=${variant})
    expect_in("Rosette settings: ${variant}")
    expect_in("probe defs=RTPS_MAX_PEERS=3;")

elseif(CASE STREQUAL "ram_code_set_by_the_project")
    # A project that includes the module itself, with CMP0126 OLD: its own
    # list wins over the board's default, and so does an empty one.
    foreach(groups "wiznet_rx" "")
        file(REMOVE_RECURSE "${build_dir}")
        file(WRITE "${project_dir}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.20)
project(ram_code_fixture NONE)
set(ROSETTE_RAM_CODE \"${groups}\")
set(ROSETTE_RAM_CODE_DEFAULT os rtps_rx)
include(${ROSETTE_DIR}/cmake/rosette_ram_code.cmake)
message(STATUS \"probe ram_code=[\${ROSETTE_RAM_CODE}]\")
")
        configure(OK)
        expect_in("probe ram_code=.${groups}.\n")
    endforeach()

elseif(CASE STREQUAL "board_found_in_project_folders")
    # The project's own boards, with and without a vendor folder; a name two
    # vendors use needs the vendor.
    set(boards "${project_dir}/boards")
    foreach(board plain acme/twin zenith/twin acme/single)
        configure_file(${ROSETTE_DIR}/boards/host/posix/board.cmake ${boards}/${board}/board.cmake COPYONLY)
        configure_file(${ROSETTE_DIR}/boards/host/posix/board_config.h ${boards}/${board}/board_config.h COPYONLY)
    endforeach()

    foreach(board plain single zenith/twin)
        configure(OK -DROSETTE_BOARD_DIRS=${boards} -DROSETTE_BOARD=${board})
        expect_in("Board dir   : ${boards}/[a-z/]*${board}\n")
    endforeach()

    configure(FAIL -DROSETTE_BOARD_DIRS=${boards} -DROSETTE_BOARD=twin)
    expect_in("'twin' is ambiguous")
    configure(FAIL -DROSETTE_BOARD_DIRS=${boards} -DROSETTE_BOARD=absent)
    expect_in("Unknown Rosette board 'absent'")

else()
    message(FATAL_ERROR "unknown case ${CASE}")
endif()

# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# tests/config: a firmware project's rosette_config.cmake (cmake/rosette_config.cmake,
# docs/configuration.md). Each test configures a small firmware project on the
# posix board (or a copy of it), the way a real one is laid out, and checks the values Rosette
# builds with. The tests share one download directory, so they run serially.

cmake_minimum_required(VERSION 3.21)
project(rosette_config_tests NONE)
enable_testing()

get_filename_component(ROSETTE_DIR "${CMAKE_CURRENT_LIST_DIR}/../.." REALPATH)

foreach(test_case
        limit_on_first_configure
        board_choice_overridden
        unknown_name_fails
        matched_endpoints_above_a_byte_fails
        removed_line_reverts
        command_line_sets_other_settings
        no_settings_file
        settings_file_from_another_path
        ram_code_set_by_the_project
        board_found_in_project_folders)
    add_test(NAME config.${test_case}
             COMMAND ${CMAKE_COMMAND}
                     -DCASE=${test_case}
                     -DROSETTE_DIR=${ROSETTE_DIR}
                     -DWORK=${CMAKE_CURRENT_BINARY_DIR}/work
                     -P ${CMAKE_CURRENT_LIST_DIR}/run_config_case.cmake)
    set_tests_properties(config.${test_case} PROPERTIES RUN_SERIAL TRUE)
endforeach()

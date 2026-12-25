# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# cmake/rosette_config.cmake
#
# A firmware project's settings file: rosette_config.cmake beside the
# project's top-level CMakeLists.txt, or the file ROSETTE_CONFIG names. It is a
# list of plain set() calls, each naming a setting in docs/configuration.md:
#
#   set(ROSETTE_BOARD w6100-evb-pico)      # the board to start from
#   set(ROSETTE_OS freertos)               # override one of the board's choices
#   set(RMW_ROSETTE_MAX_SERVICES 5)        # any limit
#
# A value comes from the first of these that sets it:
#
#   rosette_config.cmake  >  boards/<vendor>/<name>/board.cmake  >  Rosette's default
#
# The file's values are normal variables, so they shadow cache entries: a
# -D on the command line changes a setting the file does not set, and has no
# effect on one it does. Removing a line from the file returns the setting to
# its board or default value on the next configure, with no stale cache entry.
#
# The prelude calls rosette_config_load() before the board is selected (the
# file may pick the board and the board directories) and rosette_config_apply()
# after it, so the file's values win over board.cmake's. The root
# CMakeLists.txt defers rosette_config_check() to the end of the top-level
# directory, when every setting has been declared.

include_guard(GLOBAL)

set(ROSETTE_CONFIG "${CMAKE_SOURCE_DIR}/rosette_config.cmake" CACHE FILEPATH
    "The firmware project's settings file (docs/configuration.md)")

# Reads the settings file, if there is one, into the caller's scope and records
# the names it sets in ROSETTE_CONFIG_SETTINGS. A cache entry the last configure
# set from the file, for a name the file no longer sets, is removed, so its
# declaration restores the default.
macro(rosette_config_load)
    set(ROSETTE_CONFIG_SETTINGS "")
    if(EXISTS "${ROSETTE_CONFIG}")
        if(NOT POLICY CMP0126)
            message(FATAL_ERROR "rosette_config.cmake needs CMake 3.21 or newer (policy CMP0126)")
        endif()

        file(READ "${ROSETTE_CONFIG}" _rc_text)
        string(REGEX REPLACE "#[^\n]*" "" _rc_text "${_rc_text}")
        string(REGEX MATCHALL "set[ \t]*\\([ \t\n]*[A-Za-z_][A-Za-z0-9_]*" _rc_sets "${_rc_text}")
        foreach(_rc_set IN LISTS _rc_sets)
            string(REGEX REPLACE "^set[ \t]*\\([ \t\n]*" "" _rc_name "${_rc_set}")
            list(APPEND ROSETTE_CONFIG_SETTINGS "${_rc_name}")
        endforeach()

        list(REMOVE_DUPLICATES ROSETTE_CONFIG_SETTINGS)
        message(STATUS "Rosette settings: ${ROSETTE_CONFIG}")
        include("${ROSETTE_CONFIG}")
        foreach(_rc_name IN LISTS ROSETTE_CONFIG_SETTINGS)
            if(DEFINED ${_rc_name})
                set(_rosette_config_value_${_rc_name} "${${_rc_name}}")
            endif()
        endforeach()
    endif()

    foreach(_rc_name IN LISTS ROSETTE_CONFIG_CACHED)
        if(NOT _rc_name IN_LIST ROSETTE_CONFIG_SETTINGS)
            unset(${_rc_name} CACHE)
        endif()
    endforeach()

    set(ROSETTE_CONFIG_CACHED "" CACHE INTERNAL "Cache entries set from the settings file")
endmacro()

# Sets the settings file's values again in the caller's scope, over whatever
# board.cmake set.
macro(rosette_config_apply)
    foreach(_rc_name IN LISTS ROSETTE_CONFIG_SETTINGS)
        if(DEFINED _rosette_config_value_${_rc_name})
            set(${_rc_name} "${_rosette_config_value_${_rc_name}}")
        endif()
    endforeach()
endmacro()

# Fails configuration when the settings file sets a name docs/configuration.md
# does not list, and makes each cache entry the file shadows show its value, so
# `cmake -L` and CMakeCache.txt report what the build uses. The entries it sets
# are recorded in ROSETTE_CONFIG_CACHED for the next rosette_config_load().
function(rosette_config_check)
    if(NOT ROSETTE_CONFIG_SETTINGS)
        return()
    endif()

    file(STRINGS "${ROSETTE_SOURCE_DIR}/docs/configuration.md" _rc_rows REGEX "^\\| `[A-Z]")
    set(_rc_known "")
    foreach(_rc_row IN LISTS _rc_rows)
        string(REGEX REPLACE "^\\| `([A-Za-z0-9_]+)`.*" "\\1" _rc_name "${_rc_row}")
        list(APPEND _rc_known "${_rc_name}")
    endforeach()

    set(_rc_unknown "")
    set(_rc_cached "")
    foreach(_rc_name IN LISTS ROSETTE_CONFIG_SETTINGS)
        if(NOT _rc_name IN_LIST _rc_known)
            list(APPEND _rc_unknown "${_rc_name}")
        elseif(DEFINED CACHE{${_rc_name}} AND DEFINED _rosette_config_value_${_rc_name})
            set_property(CACHE ${_rc_name} PROPERTY VALUE "${_rosette_config_value_${_rc_name}}")
            list(APPEND _rc_cached "${_rc_name}")
        endif()
    endforeach()

    set(ROSETTE_CONFIG_CACHED "${_rc_cached}" CACHE INTERNAL "Cache entries set from the settings file")

    if(_rc_unknown)
        list(JOIN _rc_unknown ", " _rc_unknown)
        message(FATAL_ERROR
            "${ROSETTE_CONFIG} sets ${_rc_unknown}, which is not a Rosette setting. "
            "docs/configuration.md lists every setting and its values.")
    endif()
endfunction()

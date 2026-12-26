# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ports/chip/rp2/linker_ram_placement.cmake — links the RAM code groups that
# ROSETTE_RAM_CODE selects (cmake/rosette_ram_code.cmake) into RAM on an image
# that executes in place from flash.
#
# The RP2040 and RP2350 execute in place from QSPI flash through a 16 KB XIP
# cache. Code that misses the cache stalls for the QSPI fetch, and on a
# dual-core image the two cores miss on each other's behalf. Rosette's own
# interrupt handlers are ROSETTE_RAM_FUNCTION (rosette_chip_port.hpp) and are
# always in RAM. A group names more code: functions within a static library
# (an OS kernel, which is third-party source Rosette does not edit), or whole
# source files, in whichever target compiles them.
#
# GNU ld assigns an input section to the first rule that matches it in script
# order and has no exclusion by section name, so a `.data` rule naming those
# sections never sees them while the SDK's `.text` rule `*(.text*)` comes
# first. ld's --section-ordering-file does not help either: it orders input
# sections within the output section they already land in, and never moves
# one from .text to .data. The target's linker script (the SDK default, or the
# script the application already set with pico_set_linker_script()) is
# therefore rewritten, shown here for the `os` group (FreeRTOS kernel
# functions) and the `rtps_rx` group (whole object files):
#
# @verbatim
#   FLASH                                RAM
#   +---------------------------+        +-----------------------------+
#   | .text  (excludes          |        | .data                       |
#   |   libfreertos_kernel.a,   |        |   .time_critical*           |
#   |   *message_parser.cpp.o*  |  copy  |   named kernel functions    |
#   |   ...)                    | -----> |   message_parser.cpp.o, ... |
#   +---------------------------+  crt0  |   other .text (excludes     |
#   | .data load image          |        |     libfreertos_kernel.a):  |
#   +---------------------------+        |     libgcc, ...             |
#   | .freertos_kernel_text     |        |   .data                     |
#   |   rest of the library     |        +-----------------------------+
#   +---------------------------+
# @endverbatim
#
# What the .text rule excludes lands in .data through the SDK's own
# `*(.text*)` rule there, the one that already holds libgcc. A library with
# named functions is excluded from both rules: its named sections are listed
# in .data, ahead of that rule, and so is every whole object file, which may be
# one of that library's. The rest of it goes to .<library>_text, which follows the
# .data and .tdata load images, so the one contiguous copy crt0 makes
# (__etext to __data_start__.. __data_end__) is unchanged. Objects from other
# libraries that the library compiles in keep their .time_critical sections in
# .data, through .data's own rule, and their other code follows the library
# into .<library>_text. Read-only data stays in flash.
#
# Object files match by name in any archive or directory, so a same-named
# source file elsewhere in the image moves too; that costs RAM, never
# correctness.
#
# Only the default (execute-in-place) binary type is rewritten; copy_to_ram
# and no_flash images already run everything from RAM.

# Replaces `anchor` in the variable named `script_var`, or stops the configure:
# a script that no longer has the anchor would otherwise link the named
# functions from flash without a word.
function(_rosette_rp2_ram_replace script_var anchor replacement source)
  string(FIND "${${script_var}}" "${anchor}" _at)
  if(_at EQUAL -1)
    message(FATAL_ERROR "linker_ram_placement: ${source} has no line\n  ${anchor}\n"
      "so ROSETTE_RAM_CODE cannot be placed in RAM.")
  endif()

  string(REPLACE "${anchor}" "${replacement}" _out "${${script_var}}")
  set(${script_var} "${_out}" PARENT_SCOPE)
endfunction()

# Links <target> with its linker script rewritten as drawn above, when
# ROSETTE_RAM_CODE selects a group the build registered. Called by
# rosette_chip_add_image_outputs(), after the application has chosen its script.
function(_rosette_rp2_place_ram_code target)
  get_property(_registered GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUPS)
  set(_placed "")
  set(_libraries "")
  set(_objects "")
  foreach(_group IN LISTS ROSETTE_RAM_CODE)
    if(NOT _group IN_LIST _registered)
      continue()
    endif()

    list(APPEND _placed ${_group})
    get_property(_library GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${_group}_LIBRARY)
    get_property(_functions GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${_group}_FUNCTIONS)
    get_property(_sources GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${_group}_SOURCES)
    if(_library AND _functions)
      list(APPEND _libraries ${_library})
      list(APPEND _functions_${_library} ${_functions})
    endif()

    # CMake names an object <source>.o or <source>.obj, by generator.
    foreach(_source IN LISTS _sources)
      get_filename_component(_name "${_source}" NAME)
      list(APPEND _objects "*${_name}.o*")
    endforeach()
  endforeach()

  list(REMOVE_DUPLICATES _libraries)
  if(NOT _libraries AND NOT _objects)
    return()
  endif()

  # The binary type the SDK links the target as: its own, else the default
  # pico_standard_link derives from PICO_NO_FLASH, PICO_COPY_TO_RAM and the
  # like in its own directory scope, which it does not promote to callers.
  get_target_property(_type ${target} PICO_TARGET_BINARY_TYPE)
  if(NOT _type)
    get_target_property(_link_dir pico_standard_link SOURCE_DIR)
    get_directory_property(_type DIRECTORY "${_link_dir}" DEFINITION PICO_DEFAULT_BINARY_TYPE)
  endif()

  if(NOT _type STREQUAL "default")
    return()
  endif()

  # The script the SDK would link with: the target's own, else memmap_default.ld
  # from PICO_LINKER_SCRIPT_PATH, as the SDK's pico_standard_link selects it.
  get_target_property(_source ${target} PICO_TARGET_LINKER_SCRIPT)
  if(NOT _source)
    get_property(_dir GLOBAL PROPERTY ROSETTE_RP2_LINKER_SCRIPT_PATH)
    if(NOT _dir)
      set(_dir "${PICO_SDK_PATH}/src/rp2_common/pico_crt0/${PICO_CHIP}")
    endif()

    set(_source "${_dir}/memmap_default.ld")
  endif()

  # Editing the source script regenerates the rewritten copy.
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_source}")
  file(READ "${_source}" _script)

  set(_archives "")
  set(_named "")
  set(_rest "")
  foreach(_library IN LISTS _libraries)
    set(_archive "*lib${_library}.a:")
    list(APPEND _archives "${_archive}")
    list(REMOVE_DUPLICATES _functions_${_library})
    list(TRANSFORM _functions_${_library} PREPEND ".text." OUTPUT_VARIABLE _sections)
    list(JOIN _sections " " _sections)
    string(APPEND _named "        ${_archive}(${_sections})\n")
    string(APPEND _rest "    .${_library}_text : {\n        ${_archive}(.text*)\n    } > FLASH\n")
  endforeach()

  foreach(_object IN LISTS _objects)
    string(APPEND _named "        ${_object}(.text*)\n")
  endforeach()

  set(_excluded ${_archives} ${_objects})
  list(JOIN _excluded " " _excluded)
  list(JOIN _archives " " _archives)
  _rosette_rp2_ram_replace(_script
    "*(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a:) .text*)"
    "*(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a: ${_excluded}) .text*)"
    "${_source}")
  if(_libraries)
    _rosette_rp2_ram_replace(_script
      "        *(.time_critical*)\n"
      "        *(.time_critical*)\n${_named}"
      "${_source}")
    _rosette_rp2_ram_replace(_script
      "        *(.text*)\n"
      "        *(EXCLUDE_FILE(${_archives}) .text*)\n"
      "${_source}")
    _rosette_rp2_ram_replace(_script
      "    __etext = LOADADDR(.data);\n"
      "    __etext = LOADADDR(.data);\n\n${_rest}"
      "${_source}")
  endif()

  list(JOIN _placed ", " _placed)
  set(_out "${CMAKE_CURRENT_BINARY_DIR}/${target}_ram_placement.ld")
  file(WRITE "${_out}"
    "/* Generated by ports/chip/rp2/linker_ram_placement.cmake from ${_source}\n"
    " * for RAM code groups: ${_placed}. */\n"
    "${_script}")
  pico_set_linker_script(${target} "${_out}")
endfunction()

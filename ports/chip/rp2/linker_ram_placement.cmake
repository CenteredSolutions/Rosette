# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ports/chip/rp2/linker_ram_placement.cmake — links functions the OS port
# names into RAM on an image that executes in place from flash.
#
# The RP2040 and RP2350 execute in place from QSPI flash through a 16 KB XIP
# cache. An interrupt that misses the cache stalls for the QSPI fetch, and on a
# dual-core image the two cores miss on each other's behalf. Rosette's own
# interrupt handlers are ROSETTE_RAM_FUNCTION (rosette_chip_port.hpp), but an
# OS kernel is third-party source Rosette does not edit. The OS port names
# the kernel functions an interrupt reaches in two global properties, and
# rosette_chip_add_image_outputs() places them from the linker script:
#
#   ROSETTE_OS_RAM_LIBRARY    the static library target that holds them,
#                             compiled with -ffunction-sections
#   ROSETTE_OS_RAM_FUNCTIONS  their names; each is the input section .text.<name>
#
# GNU ld assigns an input section to the first rule that matches it in script
# order and has no exclusion by section name, so a `.data` rule naming those
# sections never sees them while the SDK's `.text` rule `*(.text*)` comes
# first. ld's --section-ordering-file does not help either: it orders input
# sections within the output section they already land in, and never moves
# one from .text to .data. The target's linker script (the SDK default, or the
# script the application already set with pico_set_linker_script()) is
# therefore rewritten, shown here for the FreeRTOS kernel:
#
# @verbatim
#   FLASH                                RAM
#   +---------------------------+        +----------------------------+
#   | .text  (excludes          |        | .data                      |
#   |   libfreertos_kernel.a)   |        |   .time_critical*          |
#   +---------------------------+  copy  |   named functions        <-+-- ROSETTE_OS_RAM_FUNCTIONS
#   | .data load image          | -----> |   other .text (excludes    |
#   +---------------------------+  crt0  |     libfreertos_kernel.a)  |
#   | .freertos_kernel_text     |        |   .data                    |
#   |   rest of the library <---+-- every other library .text*        |
#   +---------------------------+        +----------------------------+
# @endverbatim
#
# .<library>_text follows the .data and .tdata load images, so the one
# contiguous copy crt0 makes (__etext to __data_start__.. __data_end__) is
# unchanged. Objects from other libraries that the library compiles in keep
# their .time_critical sections in .data, through .data's own rule, and their
# other code follows the library into .<library>_text.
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
      "so ROSETTE_OS_RAM_FUNCTIONS cannot be placed in RAM.")
  endif()

  string(REPLACE "${anchor}" "${replacement}" _out "${${script_var}}")
  set(${script_var} "${_out}" PARENT_SCOPE)
endfunction()

# Links <target> with its linker script rewritten as drawn above, when the OS
# port named functions. Called by rosette_chip_add_image_outputs(), after the
# application has chosen its script.
function(_rosette_rp2_place_os_functions_in_ram target)
  get_property(_library GLOBAL PROPERTY ROSETTE_OS_RAM_LIBRARY)
  get_property(_functions GLOBAL PROPERTY ROSETTE_OS_RAM_FUNCTIONS)
  if(NOT _library OR NOT _functions)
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

  list(TRANSFORM _functions PREPEND ".text." OUTPUT_VARIABLE _sections)
  list(JOIN _sections " " _sections)
  set(_archive "*lib${_library}.a:")

  _rosette_rp2_ram_replace(_script
    "*(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a:) .text*)"
    "*(EXCLUDE_FILE(*libgcc.a: *libc.a:*lib_a-mem*.o *libm.a: ${_archive}) .text*)"
    "${_source}")
  _rosette_rp2_ram_replace(_script
    "        *(.time_critical*)\n"
    "        *(.time_critical*)\n        ${_archive}(${_sections})\n"
    "${_source}")
  _rosette_rp2_ram_replace(_script
    "        *(.text*)\n"
    "        *(EXCLUDE_FILE(${_archive}) .text*)\n"
    "${_source}")
  set(_rest "    .${_library}_text : {\n        ${_archive}(.text*)\n    } > FLASH\n")
  _rosette_rp2_ram_replace(_script
    "    __etext = LOADADDR(.data);\n"
    "    __etext = LOADADDR(.data);\n\n${_rest}"
    "${_source}")

  set(_out "${CMAKE_CURRENT_BINARY_DIR}/${target}_ram_placement.ld")
  file(WRITE "${_out}"
    "/* Generated by ports/chip/rp2/linker_ram_placement.cmake from ${_source}. */\n"
    "${_script}")
  pico_set_linker_script(${target} "${_out}")
endfunction()

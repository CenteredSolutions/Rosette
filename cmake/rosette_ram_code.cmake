# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# Named groups of code that a chip executing in place from flash may run from
# RAM instead, and the build option that selects them.
#
# A part of the build that knows its hot code registers it as a group; the
# chip port decides how to place the groups ROSETTE_RAM_CODE selects
# (ports/chip/rp2/linker_ram_placement.cmake rewrites the linker script) and
# ignores them on a chip that already runs from RAM. Code that must run from
# RAM for correctness, such as an interrupt handler that runs while flash is
# being programmed, is not a group: it is ROSETTE_RAM_FUNCTION in its source
# (rosette_chip_port.hpp) and is always placed.
#
# | Group     | Registered by                      | Code                                |
# |-----------|------------------------------------|-------------------------------------|
# | os        | ports/os/freertos/port.cmake       | the kernel's interrupt path         |
# | rtps_rx   | cmake/rosette_rtps_sources.cmake   | a received datagram's path through  |
# |           |                                    | the parser, readers and buffer pool |
# | wiznet_rx | boards/wiznet/bsp.cmake            | the WIZnet driver's receive path    |
#
# A group costs RAM for the code it moves, which the participant's tables and
# buffer pools no longer have (docs/mcu_memory_model.md); select it per board
# where measured latency shows the gain.
#
# Contract between a group and the chip port, in global properties:
#   ROSETTE_RAM_CODE_GROUPS               every registered group name
#   ROSETTE_RAM_CODE_GROUP_<g>_LIBRARY    a static library target compiled with
#                                         -ffunction-sections, and
#   ROSETTE_RAM_CODE_GROUP_<g>_FUNCTIONS  the functions in it to move; each is
#                                         the input section .text.<name>, and
#                                         may hold ld wildcards
#   ROSETTE_RAM_CODE_GROUP_<g>_SOURCES    source files whose whole object file
#                                         moves, in whichever target compiles it
# Global properties, not variables, so an application that adds Rosette with
# add_subdirectory() still sees them where it links its image.

include_guard(GLOBAL)

# A project may set ROSETTE_RAM_CODE, to no groups too, as a normal variable
# that declaring the cache entry below must not remove (CMP0126 NEW).
# include() scopes this to the file.
if(POLICY CMP0126)
  cmake_policy(SET CMP0126 NEW)
endif()

# A board's board.cmake may set ROSETTE_RAM_CODE_DEFAULT to the groups its
# chip has RAM for; -DROSETTE_RAM_CODE overrides it.
if(NOT DEFINED ROSETTE_RAM_CODE_DEFAULT)
  set(ROSETTE_RAM_CODE_DEFAULT "os")
endif()

set(ROSETTE_RAM_CODE "${ROSETTE_RAM_CODE_DEFAULT}" CACHE STRING
  "Code groups to run from RAM on a chip that executes from flash: os, rtps_rx, wiznet_rx (semicolon list)")

# Registers group <name>: FUNCTIONS named within static library LIBRARY,
# SOURCES whose whole object file moves, or both. Registering a name again
# replaces it.
function(rosette_ram_code_group name)
  cmake_parse_arguments(PARSE_ARGV 1 _group "" "LIBRARY" "FUNCTIONS;SOURCES")
  if(_group_FUNCTIONS AND NOT _group_LIBRARY)
    message(FATAL_ERROR "rosette_ram_code_group(${name}): FUNCTIONS needs LIBRARY")
  endif()

  get_property(_groups GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUPS)
  if(NOT name IN_LIST _groups)
    set_property(GLOBAL APPEND PROPERTY ROSETTE_RAM_CODE_GROUPS ${name})
  endif()

  set_property(GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${name}_LIBRARY "${_group_LIBRARY}")
  set_property(GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${name}_FUNCTIONS "${_group_FUNCTIONS}")
  set_property(GLOBAL PROPERTY ROSETTE_RAM_CODE_GROUP_${name}_SOURCES "${_group_SOURCES}")
endfunction()

# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# Host-side unit tests that need only a C and C++17 toolchain, the Rosette headers, and
# LittleFS (a checkout named by LITTLEFS_PATH, or fetched).
#
#   cmake -S tests/host -B build/tests-host
#   cmake --build build/tests-host -j
#   ctest --test-dir build/tests-host --output-on-failure

cmake_minimum_required(VERSION 3.16)
project(rosette_host_tests C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/rosette_sanitizers.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/rosette_warnings.cmake)

# LittleFS, for the storage tests. Defined before the warnings apply: it is third-party code.
include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/littlefs.cmake)
add_library(rosette_fs STATIC
    ${ROSETTE_LITTLEFS_DIR}/lfs.c
    ${ROSETTE_LITTLEFS_DIR}/lfs_util.c)
target_include_directories(rosette_fs SYSTEM PUBLIC ${ROSETTE_LITTLEFS_DIR})

rosette_warnings_for_directory()

# Host tests run on the POSIX platform port (include/rosette/platform/platform.hpp):
# its OS layer is ports/os/posix/rosette_os_port.hpp and its chip layer
# ports/chip/host/rosette_chip_port.hpp.
add_compile_definitions(ROSETTE_OS_POSIX ROSETTE_CHIP_HOST)
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/os/posix
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/chip/host)

# The out-of-line pieces of the address layer (candidates, lists, manager, config, WIZnet DHCP).
add_library(rosette_host_address STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/address_candidate.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/address_list.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/address_manager.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/network_config.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/wiznet/arp_cache.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/wiznet/dhcp_client.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/wiznet/dhcp_provider.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/wiznet/dhcp_wire.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/support/fnv1a.cpp)
# The repository root makes port headers reachable as "ports/net/wiznet/...".
target_include_directories(rosette_host_address PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../..)

# add_host_test(<name>) — one .cpp against include/ and the port headers, linking only rosette_host_address.
function(add_host_test name)
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name} PRIVATE rosette_host_address)
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../../include
        ${CMAKE_CURRENT_SOURCE_DIR}/../../include/rosette/net)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_executable(mdns_wire_test mdns_wire_test.cpp)
target_include_directories(mdns_wire_test
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../include)
add_test(NAME mdns_wire_test COMMAND mdns_wire_test)

# WIZnet chip-trait SPI frame encoding + the conflict / socket-less ARP traits.
add_host_test(wiznet_header_test)

# The ARP cache state machine, and the resolver that sends each datagram to its cached MAC.
add_host_test(wiznet_arp_cache_test)
add_host_test(wiznet_arp_resolver_test)

# WIZnet UDP receive/send, IPv4 and IPv6, against a register-file chip model.
add_host_test(wiznet_udp_socket_test)

# Receive-buffer layout and the size-aware socket claim (Socket::set_receive_buffer_size()).
add_host_test(wiznet_socket_layout_test)
add_host_test(wiznet_slaac_provider_test)

# WIZnet MACRAW mode behind the rosette::net::MacDevice contract.
add_host_test(wiznet_macraw_device_test)

# RFC 4861 Router Advertisement decoding, chip-neutral.
add_host_test(ipv6_router_advert_test)

# Address bring-up layer.
add_host_test(address_snapshot_test)
add_host_test(address_candidate_test)
add_host_test(ipv4ll_provider_test)
add_host_test(address_manager_test)
add_host_test(network_address_test)
add_host_test(wiznet_address_provider_test)
add_host_test(dhcp_client_test)
add_host_test(address_upgrade_test)
add_host_test(network_config_test)

# The host board network over BSD sockets and the operating system's address.
add_host_test(posix_board_network_test)
target_sources(posix_board_network_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_board_network.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_host_interface.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_socket.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/chip/host/chip_host.cpp)

# The host board network's prefix length, in its own process: the host address
# is computed once per process.
add_host_test(posix_board_network_prefix_test)
target_sources(posix_board_network_prefix_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_board_network.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_host_interface.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_socket.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/chip/host/chip_host.cpp)

# The board network when ROSETTE_INTERFACE names no usable interface, in its
# own process: the interface is resolved once per process.
add_host_test(posix_board_network_unresolved_test)
target_sources(posix_board_network_unresolved_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_board_network.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_host_interface.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_socket.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/chip/host/chip_host.cpp)

# ROSETTE_INTERFACE resolution, and multicast joined and sent on the chosen interface.
add_host_test(posix_host_interface_test)
target_sources(posix_host_interface_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_host_interface.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/posix/posix_socket.cpp)

# The ROS session supervisor, against a fake network, application, and agent gate.
add_host_test(session_supervisor_test)
target_sources(session_supervisor_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/ros/session_supervisor.cpp)

# The micro-ROS agent's session gate, against a fake agent link, locator, and transport.
add_host_test(agent_session_gate_test)
target_sources(agent_session_gate_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/ros/agent_session_gate.cpp)

# ros::time_stamp() and the epoch readers over WallClock, on a fake tick the test sets.
add_host_test(ros_time_stamp_test)
target_sources(ros_time_stamp_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/ros/time_sync.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/platform/wall_clock.cpp)

# rtps::Timestamp::now() and its exact microsecond-to-fraction conversion, on a fake tick.
add_host_test(rtps_timestamp_test)
target_sources(rtps_timestamp_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/platform/wall_clock.cpp)

# WallClock's tick and offset read together, with a time source setting the offset mid-read.
add_host_test(wall_clock_tick_test)
target_sources(wall_clock_tick_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/platform/wall_clock.cpp)

# WallClock's lock-free reads under concurrent writers: no torn offset.
find_package(Threads REQUIRED)
add_host_test(wall_clock_concurrency_test)
target_sources(wall_clock_concurrency_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/platform/wall_clock.cpp)
target_link_libraries(wall_clock_concurrency_test PRIVATE Threads::Threads)

# RTPS buffer pool size-class selection, on a pool of two blocks per class.
add_executable(buf_pool_class_test
    buf_pool_class_test.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/rtps/buf_pool.cpp)
target_include_directories(buf_pool_class_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include/rosette/rtps)
target_compile_definitions(buf_pool_class_test PRIVATE
    RTPS_LOG_LEVEL=0
    RTPS_POOL_CLASS0_COUNT=2u RTPS_POOL_CLASS1_COUNT=2u RTPS_POOL_CLASS2_COUNT=2u
    RTPS_POOL_CLASS3_COUNT=2u RTPS_POOL_CLASS4_COUNT=2u)
add_test(NAME buf_pool_class_test COMMAND buf_pool_class_test)

add_executable(buf_pool_heap_block_test
    buf_pool_heap_block_test.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/rtps/buf_pool.cpp)
target_include_directories(buf_pool_heap_block_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include/rosette/rtps)
target_compile_definitions(buf_pool_heap_block_test PRIVATE
    RTPS_LOG_LEVEL=0
    RTPS_POOL_CLASS0_COUNT=2u RTPS_POOL_CLASS1_COUNT=2u RTPS_POOL_CLASS2_COUNT=2u
    RTPS_POOL_CLASS3_COUNT=2u RTPS_POOL_CLASS4_COUNT=2u
    RTPS_HEAP_BLOCKS=1 RTPS_MAX_HEAP_BLOCK_SIZE=1048576u RTPS_HEAP_BLOCK_BUDGET=4194304u
    RTPS_FRAGMENT_REPAIR_WORDS=8)
add_test(NAME buf_pool_heap_block_test COMMAND buf_pool_heap_block_test)

# DeviceConfig records on a LittleFS volume held in a file in the build tree.
add_executable(device_config_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../storage/device_config_test.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/storage/device_config.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/storage/volume.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/chip/host/host_flash_file.cpp)
target_include_directories(device_config_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../include)
target_link_libraries(device_config_test PRIVATE rosette_fs)
add_test(NAME device_config_test COMMAND device_config_test)

# SNTP: the NTPv4 wire format, and the client against a simulated server, path, and tick.
add_host_test(sntp_wire_test)
target_sources(sntp_wire_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/sntp_wire.cpp)
add_host_test(sntp_client_test)
target_sources(sntp_client_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/sntp_wire.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/sntp_client.cpp)

# SntpConfig defaults on each ROS backend (the agent backend's build defines ROSETTE_ROS_BACKEND_AGENT).
add_host_test(sntp_config_default_test)
add_executable(sntp_config_default_agent_test sntp_config_default_test.cpp)
target_include_directories(sntp_config_default_agent_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../../include)
target_compile_definitions(sntp_config_default_agent_test PRIVATE ROSETTE_ROS_BACKEND_AGENT)
add_test(NAME sntp_config_default_agent_test COMMAND sntp_config_default_agent_test)

# Fuzz targets for the parsers that read datagrams from the LAN. <name>_fuzz_replay feeds
# fuzz/corpus/<name> to the harness under any compiler and the ROSETTE_SANITIZE sanitizers;
# <name>_fuzz is the libFuzzer build, available with Clang. The harnesses share the replay driver
# of the RTPS fuzz targets (tests/spec/fuzz).
option(ROSETTE_HOST_ENABLE_FUZZ "Build fuzz targets for the DHCP, DNS, SNTP, and Router Advertisement parsers" OFF)

if (ROSETTE_HOST_ENABLE_FUZZ)
    function(rosette_host_add_fuzz name)
        set(_harness ${CMAKE_CURRENT_SOURCE_DIR}/fuzz/fuzz_${name}.cpp)
        set(_replay ${CMAKE_CURRENT_SOURCE_DIR}/../spec/fuzz/replay_driver.cpp)
        set(_includes ${CMAKE_CURRENT_SOURCE_DIR}/../../include ${CMAKE_CURRENT_SOURCE_DIR}/../..)

        add_executable(${name}_fuzz_replay ${_harness} ${_replay} ${ARGN})
        target_include_directories(${name}_fuzz_replay PRIVATE ${_includes})

        if (CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            add_executable(${name}_fuzz ${_harness} ${ARGN})
            target_include_directories(${name}_fuzz PRIVATE ${_includes})
            target_compile_options(${name}_fuzz PRIVATE
                -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer -g)
            target_link_options(${name}_fuzz PRIVATE -fsanitize=fuzzer,address,undefined)
        endif()

        find_package(Python3 QUIET COMPONENTS Interpreter)
        if (Python3_Interpreter_FOUND)
            set(_vectors ${CMAKE_CURRENT_SOURCE_DIR}/fuzz/${name}_corpus_vectors.json)
            set(_corpus ${CMAKE_CURRENT_BINARY_DIR}/fuzz/corpus/${name})
            set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_vectors})
            execute_process(
                COMMAND ${Python3_EXECUTABLE}
                        ${CMAKE_CURRENT_SOURCE_DIR}/../spec/tools/gen_fuzz_corpus.py
                        --vectors ${_vectors} --out ${_corpus}
                RESULT_VARIABLE _gen_result OUTPUT_QUIET)
            if (NOT _gen_result EQUAL 0)
                message(FATAL_ERROR "Generating the ${name} fuzz corpus failed")
            endif()
            add_test(NAME ${name}_fuzz_replay COMMAND ${name}_fuzz_replay ${_corpus})
        endif()
    endfunction()

    rosette_host_add_fuzz(dhcp_wire ${CMAKE_CURRENT_SOURCE_DIR}/../../ports/net/wiznet/dhcp_wire.cpp)
    rosette_host_add_fuzz(dns_wire)
    rosette_host_add_fuzz(sntp_wire ${CMAKE_CURRENT_SOURCE_DIR}/../../src/net/sntp_wire.cpp)
    rosette_host_add_fuzz(router_advert)
endif()

# Configuring a Firmware

A firmware project configures Rosette in one file, `rosette_config.cmake`,
beside its top-level `CMakeLists.txt`. The file names a board to start from
and overrides any of the board's choices and any of Rosette's limits:

```cmake
# my_firmware/rosette_config.cmake
set(ROSETTE_BOARD             w6100-evb-pico)   # the board to start from
set(ROSETTE_WIZNET_INT        15)               # the board's INT pin, rewired
set(RMW_ROSETTE_MAX_SERVICES  5)                # five application services
set(RMW_ROSETTE_MAX_SAMPLE_SIZE 2048)           # no message above 2 KiB
```

```cmake
# my_firmware/CMakeLists.txt
cmake_minimum_required(VERSION 3.21)
include(${ROSETTE_DIR}/cmake/rosette_prelude.cmake)   # reads rosette_config.cmake
project(my_firmware C CXX ASM)
add_subdirectory(${ROSETTE_DIR} rosette)
include(${ROSETTE_ROOT}/cmake/rmw_rosette_firmware.cmake)   # or rosette_rtps.cmake
add_executable(my_firmware main.cpp)
target_link_libraries(my_firmware PRIVATE rmw_rosette_firmware rosette_session rosette_bsp)
```

## How a value is chosen

Each setting takes its value from the first of these that sets it:

| Source | Sets |
| --- | --- |
| `rosette_config.cmake` | anything listed below |
| `boards/<vendor>/<name>/board.cmake` | the ports, processor, and pins of that board |
| Rosette's default | everything else, as the tables below give it |

- The file is a list of `set()` calls. Every name it sets must be a setting
  listed on this page; any other name stops the configure with an error that
  names it, so a misspelled setting never goes unnoticed.
- A `-D` on the command line sets a setting the file does not set. For a
  setting the file sets, edit the file.
- Removing a line from the file returns that setting to its board or default
  value on the next configure.
- `cmake -L <build dir>` lists the values a build uses, the file's included.
- `-DROSETTE_CONFIG=<path>` reads a settings file from another path, such as
  one file per product variant.
- The file applies to firmware and examples built through
  `cmake/rosette_prelude.cmake`. A host `colcon` build of `rmw_rosette` takes
  its limits from `-D` (see [rmw_rosette/README.md](../rmw_rosette/README.md)).

Defaults below are the firmware defaults. A blank default means the value is
derived from other settings, as the description says.
[mcu_memory_model.md](mcu_memory_model.md#knobs) gives the RAM each limit
costs.

## Board and ports

A board fixes these in its `board.cmake`; set any of them to build the same
board differently, such as with another OS port or rewired pins.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_CONFIG` | path | `rosette_config.cmake` in the top-level source directory | The settings file; set it on the command line |
| `ROSETTE_BOARD` | `posix`, `w5100s-evb-pico`, `w5100s-evb-pico2`, `w6100-evb-pico`, `w6100-evb-pico2`, `w6300-evb-pico2`, `micromod-teensy-w5500`, `mimxrt1020-evk`, `linux-tap`, or a board in `ROSETTE_BOARD_DIRS`; `<vendor>/<name>` picks between two of one name | `w5100s-evb-pico2` (`posix` on macOS) | The board to start from |
| `ROSETTE_BOARD_DIRS` | list of directories | empty | Directories searched after `boards/` for a project's own boards, as `<vendor>/<name>/` or `<name>/` |
| `ROSETTE_PORT_DIRS` | list of directories | empty | Directories laid out like `ports/`, searched after it, for a project's own ports |
| `ROSETTE_CHIP` | `host`, `imxrt`, `rp2`, `stub`, or a port in `ROSETTE_PORT_DIRS` | the board's | Chip port (`ports/chip/`) |
| `ROSETTE_OS` | `baremetal`, `freertos`, `posix`, `stub`, or a port in `ROSETTE_PORT_DIRS` | the board's | OS port (`ports/os/`) |
| `ROSETTE_NET_STACK` | `wiznet`, `posix`, `lwip`, `freertos_tcp`, or a port in `ROSETTE_PORT_DIRS` | the board's | Network port (`ports/net/`) |
| `ROSETTE_BOARD_COMMON` | `wiznet`, or empty | the board's | Vendor folder under `boards/` whose composition the board uses: `wiznet` on any board with a WIZnet chip |
| `ROSETTE_PROCESSOR` | `HOST`, `IMXRT1021`, `IMXRT1062`, `RP2040`, `RP2350` | the board's | Processor, which picks the FreeRTOS kernel port and the micro-ROS toolchain |
| `PICO_BOARD` | a Pico SDK board name | the board's | Pico SDK board header |
| `PICO_BOARD_HEADER_DIRS` | list of directories | the board's | Directories holding `<PICO_BOARD>.h` |
| `ROSETTE_SPI_SCK` | GPIO number | the board's | WIZnet SPI clock pin |
| `ROSETTE_SPI_TX` | GPIO number | the board's | WIZnet SPI MOSI pin |
| `ROSETTE_SPI_RX` | GPIO number | the board's | WIZnet SPI MISO pin |
| `ROSETTE_SPI_CS` | GPIO number | the board's | WIZnet SPI chip-select pin |
| `ROSETTE_WIZNET_RST` | GPIO number | the board's | WIZnet reset pin |
| `ROSETTE_WIZNET_INT` | GPIO number | the board's | WIZnet interrupt pin, which wakes the firmware when a datagram arrives |
| `ROSETTE_LED_PIN` | GPIO number | the board's | Status LED pin |
| `ROSETTE_MCU_OPT_LEVEL` | `s`, `2`, `3` | `s` | Compiler `-O` level for Release and RelWithDebInfo builds on `rp2` |

## FreeRTOS

Read when `ROSETTE_OS` is `freertos`.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_FREERTOS_CONFIG_DIR` | directory | the chip port's or the board's: `ports/chip/rp2/freertos` on RP2040 and RP2350 | Directory holding the firmware's `FreeRTOSConfig.h` |
| `ROSETTE_FREERTOS_CORES` | `1`, `2` | `1` | Cores the scheduler runs on; `2` is SMP ([one core or two](#one-core-or-two)) |
| `FREERTOS_PORT` | `GCC_RP2040`, `GCC_RP2350_ARM_NTZ`, or another FreeRTOS-Kernel port name | `GCC_RP2040` on RP2040, `GCC_RP2350_ARM_NTZ` on RP2350 | Kernel port; the two defaults also build the Pico SDK interop, so SDK mutexes and sleeps yield to the scheduler |
| `FREERTOS_KERNEL_PATH` | directory | empty: FreeRTOS-Kernel V11.1.0 is fetched for `GCC_RP2040`, and the Raspberry Pi fork at `4f7299d` for `GCC_RP2350_ARM_NTZ` | A FreeRTOS-Kernel source tree to build instead; for `GCC_RP2350_ARM_NTZ` it must hold `portable/ThirdParty/GCC/RP2350_ARM_NTZ`, which upstream FreeRTOS-Kernel does not |

The application creates its tasks and calls `vTaskStartScheduler()`. With the
stack-overflow or malloc-failed hook on, an application may define
`vApplicationStackOverflowHook()` or `vApplicationMallocFailedHook()`; one it
leaves out halts with interrupts off. `examples/udp_echo` builds both
ways, and its `rosette_config.freertos.cmake` is a complete settings file for a
FreeRTOS build on any RP2040 or RP2350 board.

Create Rosette's objects in a task, not in `main()` or a static initializer:
a `Mutex` or `Event`, and anything that holds one, such as a socket provider or
a participant. A kernel object created before the scheduler starts leaves
interrupts masked until `vTaskStartScheduler()` on the RP2350 port, and on
either chip with two cores, so USB stdio and `sleep_ms()` stall in between.

### One core or two

The shared `FreeRTOSConfig.h` reads `ROSETTE_FREERTOS_CORES`; with `2` it also
pins the tick to core 0, runs tasks of different priorities at once, and turns
on core affinity, which `flash_safe_execute()` needs to park the other core
while flash is written. A firmware with its own `FreeRTOSConfig.h` makes the
same choices there, and sets `ROSETTE_FREERTOS_CORES` to match its
`configNUMBER_OF_CORES`: Rosette's OS port fails the build when the two differ.

```cmake
# rosette_config.cmake
set(ROSETTE_OS freertos)
set(ROSETTE_FREERTOS_CORES 2)
```

Two cores do not make Rosette faster. Its network runs on one task, since every
socket call and the chip's interrupt belong to one task, and that task is best
pinned to one core with `vTaskCoreAffinitySet()`; `platform::run_main_task()`,
which the examples start with, pins it to core 0. The second core serves application work that would
otherwise delay it, such as motion control. Both cores fetch code through the
one flash cache, so code that runs from flash on both slows each other down;
critical sections also take a hardware spin lock across cores. The kernel's
interrupt path runs from RAM on either chip, one core or two, so the kernel's
part of an interrupt does not wait on the shared flash. SMP also costs the
second idle task's stack and the flash lockout task's, from the kernel heap.
Start with `1`, and move to `2` when one core is measured busy, comparing
end-to-end latency, not CPU load alone.

## WIZnet network

Read on boards whose `ROSETTE_BOARD_COMMON` is `wiznet`.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_WIZNET_ARP_CACHE_ENTRIES` | integer ≥ 0, or empty | empty: the RTPS peer limit + 4 | Next hops whose MAC addresses the driver keeps; 0 makes the chip ARP on each change of destination |
| `ROSETTE_WIZNET_RX_LAYOUT_KIB` | list of KiB per socket, such as `8;2;1;1;1;1;1;1` | empty: the chip's default layout | Receive memory of each chip socket ([mcu_memory_model.md](mcu_memory_model.md)) |

## lwIP network

Read when `ROSETTE_NET_STACK` is `lwip`.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_NET_RX_RINGS_KIB` | list of KiB per socket, such as `8;4;4;4` | empty: `8;4;4;4` | Receive memory of each socket ([mcu_memory_model.md](mcu_memory_model.md)) |
| `ROSETTE_NET_RX_RINGS_SECTION` | linker input section, or empty | the board's, or empty: `.bss` | Where the receive memory goes |
| `LWIP_PATH` | directory | empty: a pinned release is fetched | A local lwIP |

## FreeRTOS+TCP network

Read when `ROSETTE_NET_STACK` is `freertos_tcp`, which needs `ROSETTE_OS` to be `freertos`. The
`ROSETTE_NET_RX_RINGS_KIB` (empty: `8;4;4`) and `ROSETTE_NET_RX_RINGS_SECTION` settings above
apply here too.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_FREERTOS_TCP_NETWORK_BUFFERS` | integer ≥ 1 | the board's, or 10 | The stack's network buffers, 1,536 octets each, including those a zero-copy MAC keeps posted |
| `ROSETTE_FREERTOS_TCP_ZERO_COPY` | `ON`, `OFF` | the board's, or `OFF` | The MAC moves frames in the stack's own buffers, which the board places |
| `FREERTOS_TCP_PATH` | directory | empty: a pinned release is fetched | A local FreeRTOS+TCP |

## i.MX RT

Read when `ROSETTE_CHIP` is `imxrt`.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_IMXRT_DEVICE` | an MCUXpresso SDK device, such as `MIMXRT1062` | the board's | SDK device directory |
| `ROSETTE_IMXRT_CPU` | an NXP part number, such as `MIMXRT1062DVL6A` | the board's | Part the SDK headers are compiled for |
| `ROSETTE_IMXRT_SDK_BOARD` | an MCUXpresso SDK board, such as `evkmimxrt1060` | the board's | SDK board whose clock tree the firmware runs |
| `ROSETTE_IMXRT_FLASH_SIZE_BYTES` | octets | the board's | Size of the boot flash |
| `ROSETTE_IMXRT_FLEXRAM_ITCM_KIB` | KiB, a multiple of 32 | the board's, or the fused layout | FlexRAM given to ITCM; set all three together |
| `ROSETTE_IMXRT_FLEXRAM_DTCM_KIB` | KiB, a multiple of 32 | the board's, or the fused layout | FlexRAM given to DTCM |
| `ROSETTE_IMXRT_FLEXRAM_OCRAM_KIB` | KiB, a multiple of 32 | the board's, or the fused layout | FlexRAM given to OCRAM |
| `ROSETTE_IMXRT_HEAP_BYTES` | octets | the board's, or `0x4000` | newlib heap |
| `ROSETTE_IMXRT_STACK_BYTES` | octets | the board's, or `0x4000` | Main stack, which interrupts also use |
| `ROSETTE_IMXRT_USB_CONSOLE` | `ON`, `OFF` | the board's | `printf()` over USB CDC |
| `ROSETTE_IMXRT_USB_PRODUCT` | text | the board's | USB product name of that console |
| `MCUX_SDK_PATH` | directory | empty: a pinned release is fetched | A local MCUXpresso SDK |
| `CMSIS_PATH` | directory | empty: a pinned release is fetched | A local CMSIS 5 |
| `TINYUSB_PATH` | directory | empty: a pinned release is fetched | A local TinyUSB, for the USB console |

## ROS 2 backend

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_ROS2_C_STACK_DIR` | directory | empty: `rclc` targets are skipped | Install prefix of the cross-built ROS 2 C client stack, for `rmw_rosette` firmware |
| `ROSETTE_ENABLE_MICRO_ROS` | `ON`, `OFF` | `OFF` | Build the micro-ROS agent backend (`libmicroros`) |
| `ROSETTE_ROS_BACKEND_AGENT` | `ON`, `OFF` | `OFF` | The firmware uses the agent backend: the agent is its time source, and SNTP is off by default |

## rmw_rosette limits

Every table and pool `rmw_rosette` uses is sized from these.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `RMW_ROSETTE_MAX_CONTEXTS` | integer ≥ 1 | 1 | rmw contexts (RTPS participants) per process |
| `RMW_ROSETTE_MAX_NODES` | integer ≥ 1 | 1 | Nodes per process |
| `RMW_ROSETTE_MAX_PUBLISHERS` | integer ≥ 0 | 4 | Application publishers |
| `RMW_ROSETTE_MAX_SUBSCRIPTIONS` | integer ≥ 0 | 4 | Application subscriptions |
| `RMW_ROSETTE_MAX_SERVICES` | integer ≥ 0 | 4 | Application services |
| `RMW_ROSETTE_MAX_CLIENTS` | integer ≥ 0 | 2 | Application service clients |
| `RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE` | 0 or 6 | 0 | Parameter services each node creates: 6 with `rclc_parameter_server` |
| `RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE` | 0 to 2 | 0 | Publishers each node creates itself (`/rosout`, `/parameter_events`) |
| `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS` | integer ≥ 1 | 8 | Remote participants exchanging endpoint discovery at once |
| `RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS` | integer ≥ `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS` | 96 | Remote participants known at once, active or parked; size it for the whole network |
| `RMW_ROSETTE_MAX_MATCHED_ENDPOINTS` | integer ≥ 1 | 8 | Remote readers per local writer and remote writers per local reader |
| `RMW_ROSETTE_MIN_MATCHED_ENDPOINTS` | integer ≥ 1 | 1 | Remote matches every local endpoint is always granted |
| `RMW_ROSETTE_MATCHED_READERS` | integer ≥ 1, or empty | | Remote readers matched across all local writers (the ReaderProxy pool); empty: every writer at its cap |
| `RMW_ROSETTE_MATCHED_WRITERS` | integer ≥ 1, or empty | | Remote writers matched across all local readers (the WriterProxy pool); empty: every reader at its cap |
| `RMW_ROSETTE_MATCH_WAITERS` | integer ≥ 0 | `RMW_ROSETTE_MAX_MATCHED_ENDPOINTS` | Matches waiting at once for a proxy their pool or cap refused |
| `RMW_ROSETTE_MAX_REMOTE_ENDPOINTS` | integer ≥ 1 | 64 | Remote writers, and separately remote readers, known from SEDP; when full, one that matches a local endpoint displaces one that does not |
| `RMW_ROSETTE_REMOTE_LOCATOR_LISTS` | integer ≥ 0, or empty | | Remote participants whose endpoints announce a unicast locator of their own; empty: one per remote participant |
| `RMW_ROSETTE_MAX_DATAGRAM_SIZE` | octets | `ROSETTE_RTPS_MAX_DATAGRAM_SIZE` | Largest UDP datagram sent or received; larger samples go as DATA_FRAG |
| `RMW_ROSETTE_MAX_SAMPLE_SIZE` | octets, at most 65532 | 4096 | Largest serialized message, request, or reply; larger ones are refused on publish and dropped on receipt |
| `RMW_ROSETTE_MAX_PENDING_CHANGES` | integer ≥ 1 | 10 | Deepest KEEP_LAST history a subscription, service, or client keeps between takes |
| `RMW_ROSETTE_MAX_WRITER_DEPTH` | 1 to 255 | 8 | Deepest KEEP_LAST history a publisher keeps |
| `RMW_ROSETTE_REPLY_DEPTH` | 1 to `RMW_ROSETTE_MAX_WRITER_DEPTH` | 4 | Replies each service holds until their clients acknowledge them |
| `RMW_ROSETTE_READER_HELD_CHANGES` | 1 to 63 | 4 | Changes one reader holds behind a lost one: its hold window |
| `RMW_ROSETTE_HELD_CHANGES` | 1 to 255 | 8 | Changes all reliable readers together hold behind a lost one |
| `RMW_ROSETTE_LARGE_BUFFERS` | integer ≥ 1 | 2 | Blocks of `RMW_ROSETTE_MAX_SAMPLE_SIZE`: samples in writer histories, reassembly, and take rings |
| `RMW_ROSETTE_ASSEMBLY_SLOTS` | integer ≥ 1, or empty | | Fragmented samples in reassembly at once; empty: one per block of the two largest pool classes |
| `RMW_ROSETTE_LOCAL_NAME_BYTES` | octets, or empty | | Octets for the topic and type names of every local endpoint; empty: sized from the endpoint limits |
| `RMW_ROSETTE_POOL_PROFILE` | `firmware`, `host` | `firmware` | Buffer-pool layout: sized by role for a microcontroller, or large for a host |
| `RMW_ROSETTE_HEAP_SAMPLES` | `ON`, `OFF` | `OFF` | Store samples above the largest pool block on the heap |
| `RMW_ROSETTE_HEAP_BUDGET` | octets | 67108864 | Most octets heap-stored samples may hold at once, with `RMW_ROSETTE_HEAP_SAMPLES` |

## RTPS core

Firmware that uses `rosette::rtps` directly, without `rmw_rosette`, such as
`examples/rtps_chatter`, is sized by these.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_RTPS_MAX_PEERS` | integer ≥ 1 | 8 | Remote participants exchanging endpoint discovery at once |
| `ROSETTE_RTPS_MAX_KNOWN_PEERS` | integer ≥ `ROSETTE_RTPS_MAX_PEERS` | 8 | Remote participants known, active or parked |
| `ROSETTE_RTPS_MAX_REMOTE_ENDPOINTS` | integer ≥ 1 | 64 | Remote writers, and separately remote readers, known from SEDP |
| `ROSETTE_RTPS_MAX_DATAGRAM_SIZE` | octets | 1472 | Largest UDP payload the link carries; 1472 fits a 1500-octet MTU |
| `ROSETTE_RTPS_MAX_SAMPLE_SIZE` | octets, above the datagram class and at most 65532 | 4096 | Largest serialized sample sent or received |
| `ROSETTE_RTPS_MAX_SAMPLE_BLOCKS` | integer ≥ 1 | 2 | Samples larger than one datagram held at once |
| `ROSETTE_RTPS_MAX_WRITERS` | integer ≥ 0 | 4 | Writers the application creates |
| `ROSETTE_RTPS_MAX_READERS` | integer ≥ 0 | 4 | Readers the application creates |
| `ROSETTE_RTPS_MAX_WRITER_DEPTH` | 1 to 255 | 8 | Deepest history a writer keeps |
| `ROSETTE_RTPS_MAX_MATCHED_ENDPOINTS` | integer ≥ 1 | 8 | Remote matches per local writer or reader |
| `ROSETTE_RTPS_MATCHED_READERS` | integer ≥ 1, or empty | | ReaderProxy pool all writers share; empty: every writer at its cap |
| `ROSETTE_RTPS_MATCHED_WRITERS` | integer ≥ 1, or empty | | WriterProxy pool all readers share; empty: every reader at its cap |
| `ROSETTE_RTPS_MATCH_WAITERS` | integer ≥ 0 | 8 | Matches waiting at once for a proxy |
| `ROSETTE_RTPS_LOCAL_NAME_BYTES` | octets, or empty | | Octets for every local endpoint's topic and type names; empty: 128 per endpoint |

## micro-ROS agent backend

Read when `ROSETTE_ENABLE_MICRO_ROS` is `ON`.
[micro_ros_agent_client.md](micro_ros_agent_client.md) describes the backend.

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_MICRO_ROS_DISTRO` | `humble`, `jazzy`, `kilted`, `rolling` | `humble` | ROS 2 distribution and `micro_ros_setup` branch |
| `ROSETTE_MICRO_ROS_ROS_SETUP` | path | `/opt/ros/<distro>/setup.bash` | ROS 2 setup script sourced before building `micro_ros_setup` |
| `ROSETTE_MICRO_ROS_SETUP_PATH` | directory | empty | A local `micro_ros_setup` checkout |
| `ROSETTE_MICRO_ROS_FETCH_SETUP` | `ON`, `OFF` | `ON` | Fetch `micro_ros_setup` when no local path is given |
| `ROSETTE_MICRO_ROS_WORKSPACE_DIR` | directory | `<build>/micro_ros_ws` | Workspace that builds `libmicroros` |
| `ROSETTE_MICRO_ROS_BOOTSTRAP_ON_BUILD` | `ON`, `OFF` | `ON` | Build `libmicroros` as part of the default build |
| `ROSETTE_MICRO_ROS_RUN_ROSDEP` | `ON`, `OFF` | `OFF` | Run `rosdep install` while bootstrapping the workspace |
| `ROSETTE_MICRO_ROS_EXTRA_INTERFACE_PACKAGES` | list of directories | empty | Extra ROS 2 interface packages compiled into `libmicroros` |
| `ROSETTE_MICRO_ROS_EXTRA_C_FLAGS` | flags | empty | C flags appended to the `libmicroros` toolchain |
| `ROSETTE_MICRO_ROS_EXTRA_CXX_FLAGS` | flags | empty | C++ flags appended to the `libmicroros` toolchain |
| `ROSETTE_MICRO_ROS_RMW_ERROR_HANDLING` | `ON`, `OFF` | `ON` | `rmw_microxrcedds` error reporting, so `rmw_get_error_string()` explains failures |
| `ROSETTE_MICRO_ROS_MAX_NODES` | integer ≥ 1 | 2 | `rmw_microxrcedds` nodes |
| `ROSETTE_MICRO_ROS_MAX_PUBLISHERS` | integer ≥ 0 | 10 | `rmw_microxrcedds` publishers |
| `ROSETTE_MICRO_ROS_MAX_SUBSCRIPTIONS` | integer ≥ 0 | 10 | `rmw_microxrcedds` subscriptions |
| `ROSETTE_MICRO_ROS_MAX_SERVICES` | integer ≥ 0 | 8 | `rmw_microxrcedds` services |
| `ROSETTE_MICRO_ROS_MAX_CLIENTS` | integer ≥ 0 | 6 | `rmw_microxrcedds` clients |
| `ROSETTE_MICRO_ROS_MAX_HISTORY` | integer ≥ 1 | 8 | `rmw_microxrcedds` history depth |
| `ROSETTE_MICRO_ROS_MAX_INPUT_BUFFER_SIZE` | octets | 8192 | `rmw_microxrcedds` deserialization buffer |
| `ROSETTE_MICRO_ROS_MAX_OUTPUT_BUFFER_SIZE` | octets | 8192 | `rmw_microxrcedds` serialization buffer |
| `ROSETTE_MICRO_ROS_MAX_TRANSPORT_MTU` | octets | 1400 | Micro XRCE-DDS octets per datagram |
| `ROSETTE_MICRO_ROS_STREAM_HISTORY` | integer ≥ 1 | 8 | Micro XRCE-DDS reliable stream fragment-buffer depth |
| `ROSETTE_MICRO_ROS_AGENT_IP` | IPv4 address, or empty | empty: discover the agent | Fixed agent address |
| `ROSETTE_MICRO_ROS_AGENT_PORT` | UDP port | 8888 | Agent UDP port |
| `ROSETTE_MICRO_ROS_DISCOVERY` | `mdns`, `xrce` | `mdns` | How the agent is discovered without a fixed address |
| `ROSETTE_MICRO_ROS_MDNS_SERVICE` | DNS-SD service type | `_microrosagent._udp.local` | Service type the mDNS locator browses |
| `ROSETTE_MICRO_ROS_MDNS_HOSTNAME` | host name, or empty | empty: browse the service type | Host name the mDNS locator resolves instead |
| `ROSETTE_MICRO_ROS_MDNS_ATTEMPTS` | integer ≥ 1 | 3 | mDNS queries before the locator gives up |
| `ROSETTE_MICRO_ROS_MDNS_TIMEOUT_MS` | milliseconds | 1000 | Receive timeout of each mDNS query |
| `ROSETTE_MICRO_ROS_DISCOVERY_GROUP` | IPv4 multicast group | 239.255.0.2 | Group the XRCE locator probes |
| `ROSETTE_MICRO_ROS_DISCOVERY_PORT` | UDP port | 7400 | Port the XRCE locator probes |
| `ROSETTE_MICRO_ROS_DISCOVERY_ATTEMPTS` | integer ≥ 1 | 3 | XRCE probes before the locator gives up |
| `ROSETTE_MICRO_ROS_DISCOVERY_TIMEOUT_MS` | milliseconds | 750 | Receive timeout of each XRCE probe |

## Logging and diagnostics

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_RTPS_LOG_LEVEL` | 0 (off) to 5 (trace) | 2 | `rosette::rtps` log level, compiled in; a higher level costs flash, not RAM |
| `ROSETTE_RMW_LOG_LEVEL` | 0 (off) to 5 (trace) | 2 | `rosette::rtps` log level inside `rmw_rosette` |
| `ROSETTE_RTPS_POOL_STATS` | `ON`, `OFF` | `OFF` | Count buffer-pool use per class and warn on refusals |

## Development

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `ROSETTE_WERROR` | `ON`, `OFF` | `OFF` | Treat warnings in Rosette's own code as errors |
| `ROSETTE_SANITIZE` | `ON`, `OFF` | `OFF` | Host builds with AddressSanitizer and UndefinedBehaviorSanitizer |
| `ROSETTE_SANITIZE_THREAD` | `ON`, `OFF` | `OFF` | Host builds with ThreadSanitizer instead |

## Examples

| Setting | Values | Default | What it sets |
| --- | --- | --- | --- |
| `UDP_ECHO_NTP_SERVER` | IPv4 address, or empty | empty: only the DHCP-offered server | NTP server `udp_echo` asks first |

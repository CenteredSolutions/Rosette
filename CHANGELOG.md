# Changelog

All notable changes to Rosette are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Before 1.0, a minor
version may change the public API.

## [Unreleased]

### Added

- NXP i.MX RT chips, on the SparkFun MicroMod Teensy with a WIZnet W5500.
- `platform::run_main_task()`, which starts an application's main loop on bare metal
  or as a FreeRTOS task. `examples/udp_echo` (formerly `wiznet_udp_echo`),
  `rtps_chatter`, and `rclc_chatter` use it and build for any board with a network.
- The WIZnet driver supports the W5500.
- `ROSETTE_RTPS_MAX_WRITERS`, `ROSETTE_RTPS_MAX_READERS`, and the settings beside them
  in `docs/configuration.md` size the RTPS participant for the endpoints a firmware
  creates. The defaults allow four of each, as in 0.2.0, and hold 1 KiB of topic and
  type names, where 0.2.0 held 2 KiB; `ROSETTE_RTPS_LOCAL_NAME_BYTES` raises that.
- The `ROSETTE_RAM_CODE` CMake option selects code that an RP2040 or RP2350 image
  runs from RAM instead of flash: `os` (the FreeRTOS kernel's interrupt path, the
  default), `rtps_rx` (the RTPS receive path), and `wiznet_rx` (the WIZnet
  driver's receive path). The RP2350 boards select both receive groups by
  default, which answers service calls 13 to 23 percent faster for about 17 KB of
  RAM; see [docs/mcu_memory_model.md](docs/mcu_memory_model.md#code-in-ram-rosette_ram_code).
- `examples/led_files` links its image through `rosette_add_image_outputs()`, as
  the other examples do, so it gets the chip port's code placement.

### Changed

- Boards are grouped by vendor: `boards/wiznet/w5100s-evb-pico2`.
  `ROSETTE_BOARD` names are unchanged, and a project's own `ROSETTE_BOARD_DIRS` may keep its boards one level deep.
- **Breaking:** `ROSETTE_BOARD_COMMON` is `wiznet` for every board with a WIZnet chip
  (formerly `rp2_wiznet`), and names the folder `boards/wiznet/`. There is no
  `boards/common/`: the RP2 `FreeRTOSConfig.h` is in `ports/chip/rp2/freertos/`.
- A build that names no `CMAKE_BUILD_TYPE` is a Release build.

### Fixed

- Submessages that follow a zero-length INFO_TS or PAD are received. The parser
  took the zero length to mean "the rest of the message", so a DATA sent behind
  an INFO_TS with the invalidate flag was dropped without an error.
- A HEARTBEAT or GAP with an out-of-range sequence number is rejected, along with
  the rest of its message, as DDSI-RTPS requires. Such a HEARTBEAT could mark
  every outstanding change from its writer as lost.

## [0.2.0] - 2026-12-24

### Added

- `rmw_rosette` serializes C++ messages from `rosidl_typesupport_introspection_cpp`,
  so `rclcpp` programs on POSIX hosts run on it. The `RMW_ROSETTE_CXX_TYPESUPPORT`
  CMake option controls this and is off for firmware, which stays free of C++
  message containers and their heap use.
- Topic and service listings on POSIX hosts, so `ros2 topic list` and
  `ros2 service list` work on `rmw_rosette`. The `RMW_ROSETTE_GRAPH_CACHE` CMake
  option controls this and is off for firmware, which keeps no endpoint names.
- `ros2 node list` on POSIX hosts: with the same option, `rmw_rosette` reads other
  participants' `ros_discovery_info`. Firmware has no such reader. The reader skips
  its own participant's writer.
- Samples above the largest pool block on POSIX hosts, stored on the heap up to
  `RMW_ROSETTE_MAX_SAMPLE_SIZE` (1 MiB by default) and a total of
  `RMW_ROSETTE_HEAP_BUDGET` (64 MiB, half each for written and received samples).
  `RMW_ROSETTE_HEAP_SAMPLES` controls this and is off
  for firmware. A NACK_FRAG on a host can name any fragment of a sample.
- `ghcr.io/centeredsolutions/rosette:<distro>-ros-base` images for Humble and
  Jazzy on amd64 and arm64: stock `ros:<distro>-ros-base` with `rmw_rosette` as
  the default RMW, built from `tools/containers/rosette_ros_base.Dockerfile` and
  smoke-tested in CI against the `ros2` CLI and Fast DDS.
- `RMW_ROSETTE_REMOTE_LOCATOR_LISTS` sizes the table of remote endpoints that
  announce a unicast locator of their own. Stock Fast DDS does this for every
  participant's `ros_discovery_info` reader, so each Fast DDS peer needs one.
  It defaults to one per remote participant.

### Changed

- POSIX host builds default to graph-sized limits: 128 remote participants, 128
  matches per endpoint, 512 remote endpoints, 8 nodes, 64 publishers, 64
  subscriptions, and 16 services. Other firmware limits are unchanged.

### Fixed

- Flash reads on the RP2350 work from an image booted out of a flash partition.
  The boot ROM maps only that partition at the execute-in-place address, so
  reading storage outside it bus-faulted; `rosette_platform_flash_read()` now
  reads physical flash through the untranslated alias, like erase and write.
- Every Fast DDS peer learns `rmw_rosette`'s node names. `rmw_rosette` kept 4
  endpoint locator lists, so it left the `ros_discovery_info` reader of every
  Fast DDS peer past the fourth unmatched; firmware now keeps one list per active
  peer (8, +336 B of RAM). On hosts, `ros2 node list` showed 28 of 60 peers with
  the firmware-sized limits and now shows all 60.
- Services and clients interoperate with stock `rmw_cyclonedds_cpp`, on firmware
  and on hosts. Cyclone DDS carries a request's identity in a header at the front
  of the payload, not in the DDS-RPC related sample identity, so `rmw_rosette`
  picks the format for each remote participant from the vendor ID it announces
  in SPDP. Requests and replies decode in the format of the participant that sent
  them, even after that participant has left. Clients and services announce the
  `clientid` and `serviceid` USER_DATA that `rmw_cyclonedds_cpp` pairs service
  endpoints by, so a Cyclone client sees a Rosette service as available and a
  Cyclone service replies to a Rosette client.

## [0.1.0] - 2026-11-02

First public release, under the Apache License 2.0.

### Added

- `rosette::rtps`: a DDSI-RTPS 2.5 stack with SPDP and SEDP discovery, stateful
  reliable writers and readers, and fragmentation, which allocates nothing at
  runtime. A two-tier peer table keeps a board discoverable on networks larger
  than its peer table, and shared proxy pools size per-match state by the
  matches that exist.
- `rmw_rosette`: a ROS 2 middleware implementation over it, for stock `rclc`
  firmware and for `rcl`, `rclc` and `rclpy` programs on POSIX hosts, built and
  tested in CI on ROS 2 Humble and Jazzy. It has C type support only, so
  `rclcpp` programs reach Rosette nodes over another rmw; the README lists this
  and the other known limitations.
- A micro-ROS agent backend (`rmw_microxrcedds`) for firmware built against the
  same `rclc` application code.
- A register-level WIZnet driver for the W5100S, W6100 and W6300, with DHCP,
  RFC 3927 link-local addressing, and IPv6 link-local and SLAAC on the W6100 and
  W6300.
- Ports for RP2040 and RP2350 (bare metal) and POSIX hosts, and the boards
  `posix`, `w5100s-evb-pico2`, `w6100-evb-pico`, `w6100-evb-pico2` and
  `w6300-evb-pico2`. `PORTING.md` describes the port contracts.
- A LittleFS volume and file store for on-board configuration.
- Conformance tests keyed to DDSI-RTPS spec sections, fuzzing of the network
  parsers, and interoperability tests against stock `rmw_fastrtps_cpp` and
  `rmw_cyclonedds_cpp` using the upstream ROS 2 test suites.

### Notes

- The development history is published in full. For publication, references
  to unrelated private projects were removed, author addresses were unified,
  and commits were signed off; dates are as recorded.

[Unreleased]: https://github.com/CenteredSolutions/Rosette/compare/v0.2...HEAD
[0.2.0]: https://github.com/CenteredSolutions/Rosette/releases/tag/v0.2
[0.1.0]: https://github.com/CenteredSolutions/Rosette/releases/tag/v0.1.0

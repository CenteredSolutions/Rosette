# Changelog

All notable changes to Rosette are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Before 1.0, a minor
version may change the public API.

## [Unreleased]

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
- The SPDP known-peer table can grow at runtime: `RTPS_KNOWN_PEERS_BLOCK` records
  are static, and further blocks of that size come from the heap as participants
  join, up to `RTPS_MAX_KNOWN_PEERS`. The block defaults to the whole budget, so
  firmware keeps one static table of exactly its configured size and never
  allocates. A smaller block must be a power of two that divides the budget.
- The remote writer and reader tables can grow at runtime the same way:
  `RTPS_DISCOVERED_WRITERS_BLOCK` and `RTPS_DISCOVERED_READERS_BLOCK` records are
  static, and further blocks come from the heap as endpoints are discovered, up
  to `RTPS_MAX_DISCOVERED_WRITERS` and `RTPS_MAX_DISCOVERED_READERS`. Each block
  defaults to its whole budget. A smaller block must be a power of two; the
  budget need not be a multiple of it.
- Remote origins and locator lists grow at runtime too:
  `RTPS_REMOTE_ORIGINS_BLOCK` and `RTPS_REMOTE_LOCATOR_LISTS_BLOCK` entries are
  static, and further blocks come from the heap up to `RTPS_MAX_REMOTE_ORIGINS`
  and `RTPS_MAX_REMOTE_LOCATOR_LISTS`. Each block defaults to its whole budget.
  A smaller block must be a power of two that divides the budget.
- The participant's proxy pools grow at runtime too:
  `RTPS_READER_PROXY_POOL_BLOCK` and `RTPS_WRITER_PROXY_POOL_BLOCK` proxies are
  static, and further blocks come from the heap up to `RTPS_READER_PROXY_POOL`
  and `RTPS_WRITER_PROXY_POOL` as endpoints borrow above their floors or take
  larger floors. Each block defaults to its whole pool. A smaller block must be
  a power of two that divides the pool and holds every endpoint slot's floor.
  Setting either block macro compiles growth in (`RTPS_PROXY_POOLS_GROW`);
  without it each pool stays one array indexed directly, as on firmware.
- Active participants and match records grow at runtime too, so no discovery
  table needs its whole budget up front. `RTPS_ACTIVE_PEERS_BLOCK` sizes the
  static active slots and the four builtin SEDP endpoints' proxies together, up
  to `RTPS_MAX_PEERS`; `RTPS_MATCH_RECORDS_BLOCK` sizes the static match records,
  up to `RTPS_MAX_MATCH_RECORDS`. Each block defaults to its whole budget. When
  the heap refuses a block, an idle peer is parked to make room, or the new peer
  waits, as when the budget is reached.
- `RMW_ROSETTE_GROW_TABLES` chooses whether `rmw_rosette`'s discovery tables grow
  from the heap or hold their limits statically, and derives every block size.
  It is on for POSIX hosts and off for firmware, which keeps fixed tables. Turn
  it on for a library built before its graph is known.
- `ghcr.io/centeredsolutions/rosette:<distro>-ros-base` images for Humble and
  Jazzy on amd64 and arm64: stock `ros:<distro>-ros-base` with `rmw_rosette` as
  the default RMW, built from `tools/containers/rosette_ros_base.Dockerfile` and
  smoke-tested in CI against the `ros2` CLI and Fast DDS.
- `RMW_ROSETTE_REMOTE_LOCATOR_LISTS` sizes the table of remote endpoints that
  announce a unicast locator of their own. Stock Fast DDS does this for every
  participant's `ros_discovery_info` reader, so each Fast DDS peer needs one.
  It defaults to one per remote participant.
- A build can track more than 254 remote participants: set
  `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS`, up to 32767. Table handles and
  per-endpoint match counts take two octets in a table of 255 entries or more
  and one below that, so firmware keeps its size.

### Changed

- POSIX host builds default to graph-sized limits: 320 remote participants, 320
  matches per endpoint, 3072 remote endpoints, 8 nodes, 64 publishers, 64
  subscriptions, and 16 services. With `RMW_ROSETTE_GROW_TABLES=OFF` the first
  three are 128, 128 and 512. Other firmware limits are unchanged.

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

[Unreleased]: https://github.com/CenteredSolutions/Rosette/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/CenteredSolutions/Rosette/releases/tag/v0.1.0

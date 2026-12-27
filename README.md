# Rosette

**Your microcontroller, on the ROS 2 graph, as a real node.**

Rosette runs ROS 2 on microcontrollers. Write the firmware in stock `rclc`,
flash it to an RP2040 or RP2350 board with a WIZnet Ethernet chip, and plug it
in. `ros2 topic echo`, `ros2 node list`, and every node on stock ROS 2
middleware ([compatibility](#compatibility)) see it as one more node. The board speaks DDSI-RTPS itself, so nothing else has
to run on the network for it to join.

```c
// examples/rclc_chatter: the whole ROS side of a firmware is stock rclc
net::bring_up_board_network("rosette-rclc");                  // DHCP / link-local
rclc_support_init(&support, 0, nullptr, &allocator);          // rmw_rosette underneath
rclc_node_init_default(&node, "rclc_chatter", "rosette", &support);
rclc_publisher_init_default(&pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "chatter");
...
for (;;) rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
```

```console
$ ros2 topic echo /rosette/chatter std_msgs/msg/String      # stock Fast DDS, no configuration
data: hello from rclc #42
$ ros2 node list
/rosette/rclc_chatter
```

## Why Rosette

**A real DDS participant.** `rmw_rosette` is a ROS 2 middleware built on
`rosette::rtps`, a DDSI-RTPS 2.5 stack with SPDP/SEDP discovery, reliable
delivery, and fragmentation for messages up to 64 KB. The board talks to every
peer directly.

**Stock ROS 2, no dialect.** There is no Rosette client API to learn. Firmware
uses `rcl` and `rclc`; on a host, `rclcpp`, `rclpy`, and `rclc` programs run on
Rosette with `RMW_IMPLEMENTATION=rmw_rosette`. Publishers, subscriptions,
services, timers, parameters, and any `.msg` / `.srv` package work as they do
on any other middleware.

**Memory you can read in the linker map.** Every table and pool is sized at
build time from a few application limits, and nothing is allocated per message.
On an RP2350, `rclc_chatter` takes about 106 KB of static RAM and 188 KB of
flash ([where it goes](docs/mcu_memory_model.md#where-the-ram-goes)).

**Trade RAM for speed.** Running the receive hot path from RAM instead of flash
is an option that costs about 17 KB more RAM and answers service calls 13 to 23
percent faster on an RP2350. RP2350 boards turn it on by default, and RP2040
boards leave it off;
[`ROSETTE_RAM_CODE`](docs/mcu_memory_model.md#code-in-ram-rosette_ram_code)
selects it.

**Networking in silicon.** WIZnet W5100S, W6100, and W6300 chips run UDP in
hardware over SPI and wake the firmware on their INT pin; the driver also
supports the W5500, for a board of your own. Rosette brings the
address up for you: DHCP with link-local fallback, lease renewal, recovery
when the cable returns, and IPv6 link-local and SLAAC on the W6100 and W6300.

**Checked against the real thing.** Interop is tested against stock ROS 2
middleware, not against Rosette itself, and the protocol stack has
conformance tests named for the spec section they check
(`TC-<AREA>-<section>-<seq>`).

## Two ways onto the graph

The same `rclc` application builds against either ROS 2 backend; pick one per
project. Only session setup differs.

| | `rmw_rosette` | micro-ROS agent |
| --- | --- | --- |
| On the wire | DDSI-RTPS, directly to every peer | XRCE-DDS to a `micro_ros_agent`, which joins the graph for the board |
| Extra process on the network | none | `micro_ros_agent` |
| Choose it for | no infrastructure to run or keep up | a smaller image on the board |

[docs/micro_ros_agent_client.md](docs/micro_ros_agent_client.md) covers the
agent backend: finding the agent, pinging it, and reconnecting.

## How it fits together

```
 rclc firmware / rclpy
 stock rcl, rclc, type supports
 ─────────────────────────────── rmw ABI
 rmw_rosette          entity pools, CDR, services, graph, take rings
 rosette::rtps        SPDP/SEDP, StatefulWriter/Reader, DATA_FRAG, buffer pool
 rosette::net         SocketProvider: POSIX │ WIZnet hardware UDP │ FreeRTOS+TCP
 rosette::platform    OS (posix │ freertos │ baremetal) × chip (host │ rp2)
 boards/<vendor>/<name>  pins, chip, Pico SDK board
```

[docs/architecture.md](docs/architecture.md) follows a sample through every
layer, and [PORTING.md](PORTING.md) shows how to add a chip, OS, or network
stack. A LittleFS volume and file store hold on-board configuration.

## Boards

Select a board at configure time with `-DROSETTE_BOARD=<name>`.

| Board | MCU | Ethernet | Bus | IPv6 | Verified on hardware |
| --- | --- | --- | --- | :---: | --- |
| `w5100s-evb-pico` | RP2040 | W5100S | SPI | | – |
| `w5100s-evb-pico2` | RP2350 | W5100S | SPI | | `rclc_chatter`, `rtps_chatter`, `led_files` |
| `w6100-evb-pico` | RP2040 | W6100 | SPI | ✔ | `udp_echo`, `rclc_chatter`, `led_files` |
| `w6100-evb-pico2` | RP2350 | W6100 | SPI | ✔ | – |
| `w6300-evb-pico2` | RP2350 | W6300 | QSPI, single lane | ✔ | – |

Every board builds every firmware example and runs bare metal; `led_files` on
`rmw_rosette` needs `-DRMW_ROSETTE_MAX_SERVICES=5` for its five services.
`udp_echo`, `rtps_chatter`, and `rclc_chatter` also build on FreeRTOS, with one
settings line
([configuration](docs/configuration.md#freertos)); the FreeRTOS images have
not been run on these boards. "Verified on
hardware" names the examples run on the board against stock ROS 2, or for
`udp_echo` against a Linux host; an image not listed links and has not
been run. The W6300 has no `SEND_MAC` command, so whether it addresses RTPS
discovery multicast correctly is checked when a ROS example first runs on one;
the W6100 does, as `rclc_chatter` shows. On a host, `ROSETTE_BOARD=posix` builds `rmw_rosette` over
BSD sockets for `RMW_IMPLEMENTATION=rmw_rosette`; it is the default board on
macOS, and `w5100s-evb-pico2` is the default elsewhere. The
[examples](examples/README.md) list what each one shows, per board.

## Compatibility

`rmw_rosette` interoperates with these stock ROS 2 middlewares, with no
configuration on either side.

| Middleware | Topics | Services | Large messages | Graph |
| --- | :---: | :---: | :---: | :---: |
| `rmw_fastrtps_cpp` (Fast DDS) | ✔ | ✔ | ✔ | ✔ |
| `rmw_cyclonedds_cpp` (Cyclone DDS) | ✔ | ✔ | ✔ | ✔ |

- **Topics**: publish and subscribe both ways, default and reliable QoS
  ([`run_rmw_interop_loopback.sh`](tests/ros2/run_rmw_interop_loopback.sh),
  [`run_rmw_reliable_burst_loopback.sh`](tests/ros2/run_rmw_reliable_burst_loopback.sh)).
- **Services**: calls both ways, parameter services included. Each vendor
  correlates requests differently, and `rmw_rosette` answers each peer in its
  own format.
- **Large messages**: Rosette sends samples up to 64 KB over a link that drops
  datagrams above 1472 octets
  ([`run_rmw_frag_loopback.sh`](tests/ros2/run_rmw_frag_loopback.sh)). A stock
  peer sends a large sample as one IP-fragmented datagram, so the reverse
  direction needs the peer's message size capped
  ([datagram size](docs/network_configuration.md#datagram-size)).
- **Graph**: each side lists the other's nodes and endpoints, and graph waits
  wake on discovery
  ([`run_rmw_graph_loopback.sh`](tests/ros2/run_rmw_graph_loopback.sh)).

The sessions run on ROS 2 Humble, and CI runs the upstream ROS 2
`test_communication` suite across all three middlewares on Humble and Jazzy.
[tests/ros2/README.md](tests/ros2/README.md) runs any session against a peer of
your choice with `ROSETTE_PEER_RMW`.

## Quick start

Host tests, no hardware:

```bash
cmake -S tests/spec -B build/tests-spec && cmake --build build/tests-spec -j
ctest --test-dir build/tests-spec --output-on-failure
```

`rmw_rosette` on a host, talking to stock Fast DDS:

```bash
mkdir -p ~/rosette_ws/src && ln -s "$PWD/rmw_rosette" ~/rosette_ws/src/
cd ~/rosette_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select rmw_rosette && source install/setup.bash
export ROS_DOMAIN_ID=42
RMW_IMPLEMENTATION=rmw_rosette ros2 topic pub /hello std_msgs/msg/String "{data: hi}" &
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 topic echo /hello std_msgs/msg/String
```

An `rclc` firmware for the W5100S-EVB-Pico2 (RP2350), with the C client
stack built for Cortex-M33:

```bash
cmake -S . -B build-hw/pico2 -DROSETTE_BOARD=w5100s-evb-pico2 \
      -DROSETTE_ROS2_C_STACK_DIR=$PWD/build-micro-ros-pico2/firmware/mcu_ws/install
cmake --build build-hw/pico2 --target rclc_chatter
tools/pico_uf2_flash.py build-hw/pico2/examples/rclc_chatter/rclc_chatter.uf2 --monitor 60
```

The W6100-EVB-Pico (RP2040) takes its own Cortex-M0+ stack; check its network
first with the echo example:

```bash
cmake -S . -B build-hw/w6100-pico -DROSETTE_BOARD=w6100-evb-pico \
      -DROSETTE_ROS2_C_STACK_DIR=$PWD/build-micro-ros-pico/firmware/mcu_ws/install
cmake --build build-hw/w6100-pico --target udp_echo rclc_chatter
tools/pico_uf2_flash.py build-hw/w6100-pico/examples/udp_echo/udp_echo.uf2 --monitor 30
```

[GETTING_STARTED.md](GETTING_STARTED.md) walks through each step: installing
ROS 2 and the toolchain, building the C client stack for each CPU, and
starting your own firmware project.

## Status

| Proven | How |
| --- | --- |
| Interop with stock ROS 2 middleware: topics, services, large messages, graph | [Compatibility](#compatibility) |
| A stock `rclc` node on an RP2350 + W5100S board, no RTOS, talking to unconfigured Fast DDS; rcl heap steady at ~4 KB | `examples/rclc_chatter` on the W5100S-EVB-Pico2 |
| Dual-stack networking on an RP2040 + W6100 board: DHCP, IPv6 link-local and SLAAC global, ping and UDP echo over each | `examples/udp_echo` on the W6100-EVB-Pico |
| DDSI-RTPS protocol statements, by spec section | `tests/spec` (`TC-<AREA>-<section>-<seq>`) |

### Known limitations

- **Graph queries.** On a host, every graph query works, so `ros2 topic list`,
  `ros2 topic info -v`, `ros2 node list`, and `ros2 node info` run on
  `rmw_rosette`; a remote node's enclave is listed as empty. In firmware, name
  listings, per-node queries, and per-topic endpoint queries return
  `RMW_RET_UNSUPPORTED`; endpoint counts work. Stock tools on other nodes see
  Rosette nodes normally.
- **QoS events.** Deadline, liveliness, matched, and the other QoS events are
  not offered.
- **Discovery scope.** Discovery covers the subnet. On Jazzy, a node started
  with `ROS_AUTOMATIC_DISCOVERY_RANGE` set to `LOCALHOST` or `OFF`, or with
  `ROS_STATIC_PEERS`, fails to initialize rather than discover more widely than
  it was asked to; on Humble, `ROS_LOCALHOST_ONLY` has no effect.
- **Sample size.** A sample is at most `RMW_ROSETTE_MAX_SAMPLE_SIZE` bytes:
  1 MiB on a host, where samples above 65,532 bytes are stored on the heap, and
  4,096 in the firmware profile by default, with no heap use. A larger sample
  is refused on publish and dropped on receipt.
- **Reported QoS.** Actual QoS is reported as requested (system defaults are
  not resolved, and depth is capped by the history pool), and
  `ignore_local_publications` is not applied.
- **Network stacks.** Boards use WIZnet hardware sockets, and hosts use BSD
  sockets. The FreeRTOS+TCP port compiles but no board links it, and there is
  no lwIP port ([PORTING.md](PORTING.md#port-status)).

[`rmw_rosette/README.md`](rmw_rosette/README.md#known-gaps) describes the
`rmw_rosette` limitations, and
`rmw_rosette/test/conformance_known_failures_<distro>.txt` lists the upstream
ROS 2 conformance cases known to fail, with the reason for each.

## Documentation

| Document | Read it for |
| --- | --- |
| [GETTING_STARTED.md](GETTING_STARTED.md) | installing, building, flashing, and writing a firmware |
| [examples/README.md](examples/README.md) | what each example shows, per-board status, planned examples |
| [docs/configuration.md](docs/configuration.md) | `rosette_config.cmake` and every setting: board, OS, pins, limits |
| [docs/network_configuration.md](docs/network_configuration.md) | addresses, ROS domain, ports and multicast, datagram size, checking the network |
| [docs/architecture.md](docs/architecture.md) | layers, runtime model, life of a sample, source map |
| [docs/mcu_memory_model.md](docs/mcu_memory_model.md) | how objects are held, measured costs, the capacity knobs |
| [rmw_rosette/README.md](rmw_rosette/README.md) | rmw capabilities, serialization, large messages, known gaps |
| [tests/spec/README.md](tests/spec/README.md) | conformance coverage reports and fuzzing |
| [tests/ros2/README.md](tests/ros2/README.md) | the interop harness |
| [docs/design/network_address_bringup.md](docs/design/network_address_bringup.md) | how the address layer is built: providers, DHCP, link-local, SLAAC, conflicts |
| [docs/design/wiznet_w61xx_w63xx.md](docs/design/wiznet_w61xx_w63xx.md) | the W6100/W6300 driver and its hardware IPv6 |
| [docs/design/two_tier_peer_table.md](docs/design/two_tier_peer_table.md) | staying discoverable on networks larger than the peer table |
| [docs/design/shared_proxy_pools.md](docs/design/shared_proxy_pools.md) | per-match state from shared pools: floors, caps, waiting matches |
| [PORTING.md](PORTING.md) | the chip, OS and network contracts, the boundary rules, and adding a port |
| [docs/micro_ros_agent_client.md](docs/micro_ros_agent_client.md) | the agent-based micro-ROS examples |

<details>
<summary>Repository map</summary>

| Path | Contents |
| --- | --- |
| `include/rosette/rtps`, `src/rtps` | DDSI-RTPS protocol stack |
| `rmw_rosette/` | ROS 2 `rmw` implementation (colcon package) |
| `include/rosette/net`, `src/net` | socket contract, WIZnet driver, address providers |
| `include/rosette/platform` | the platform contract (OS × chip) |
| `ports/` | ports: `ports/os/<name>`, `ports/chip/<name>` (`stub` in each is the template for a new one), `ports/net/<name>` |
| `include/rosette/storage`, `src/storage` | LittleFS volume and file store |
| `boards/` | board definitions by vendor; `boards/wiznet/` also holds what every board with a WIZnet chip shares |
| `cmake/` | board selection, port lookup, RTPS and firmware build modules, dependency fetchers |
| `examples/` | firmware and host examples, current and planned: [examples/README.md](examples/README.md) |
| `tests/` | `spec` (conformance), `ros2` (interop), `formal` (TLA+ models), `loopback`, and suites per subsystem |
| `tools/` | `pico_uf2_flash.py` (flash a board, follow its console), `udp_echo_probe.py` (ping and echo every board address) |

</details>

## License

Rosette is licensed under the [Apache License, Version 2.0](LICENSE).
Copyright Centered Solutions, LLC; see [NOTICE](NOTICE). Every file states its
license with an SPDX tag, following the [REUSE](https://reuse.software)
specification. The Pico SDK board headers keep their BSD-3-Clause license.

Firmware images also link dependencies under their own licenses: the Raspberry
Pi Pico SDK and littlefs (BSD-3-Clause), the micro-ROS C client stack (`rcl`,
`rclc`, Micro XRCE-DDS Client; Apache-2.0), and the FreeRTOS kernel and
FreeRTOS+TCP (MIT) on boards that use them. Whoever distributes a firmware
image carries those notices with it.

## Development and intellectual property

Rosette is developed and maintained by Centered Solutions, LLC. AI-assisted
engineering tools are a substantial part of the implementation process; system
architecture, technical direction, requirements, review, integration,
validation on hardware, and maintenance are the engineering team's.
[AI_ASSISTANCE.md](AI_ASSISTANCE.md) describes the tools and how their output
is verified.

Rosette is an independent implementation of published standards and
interfaces: OMG DDSI-RTPS 2.5, OMG CDR as profiled by DDS-XTypes, the ROS 2
middleware interface (`rmw`), and OMG DDS-XRCE through micro-ROS; its socket
layer is modeled on the POSIX sockets interface. It does not claim ownership
of those standards or of the intellectual property of their owners. ROS is a
trademark of Open Robotics, which does not endorse this project.

Copyright in the copyrightable portions of this project is held by Centered
Solutions, LLC, subject to applicable third-party rights and the limitations
of copyright protection for AI-generated material. The project is released
under the Apache License, Version 2.0, to encourage adoption, collaboration,
modification, and further engineering by the community. Contributions are
welcome; see [CONTRIBUTING.md](CONTRIBUTING.md) and [AUTHORS.md](AUTHORS.md).

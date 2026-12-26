# Examples

Every example builds from the repository root: configure once per board, then
build the example's target. Board firmware lands at
beside its name under `<build>/examples/`; flash it with
`tools/pico_uf2_flash.py <uf2> --monitor 60`.
[GETTING_STARTED.md](../GETTING_STARTED.md) walks through the setup.

## Current

| Example | What it shows | Needs | Hardware-verified on |
| --- | --- | --- | --- |
| [`udp_echo`](udp_echo/main.cpp) | The network below ROS: DHCP / link-local IPv4, IPv6 link-local and SLAAC on the W6100 / W6300, UDP echo (port 7) and a status port (port 8) per family. The first thing to flash on a new board. Also builds on FreeRTOS, from [`rosette_config.freertos.cmake`](udp_echo/rosette_config.freertos.cmake). | any board with a network | W6100-EVB-Pico (IPv4, IPv6 link-local and global), MIMXRT1020-EVK (IPv4, IPv6 link-local) |
| [`rclc_chatter`](rclc_chatter/main.cpp) | A stock `rclc` node on `rmw_rosette`: publishes `/rosette/chatter` every second, prints `/rosette/command`, reports the rcl heap. The template for your own firmware. | any board with a network, the C client stack for the board's CPU | W5100S-EVB-Pico2, W6100-EVB-Pico, MIMXRT1020-EVK |
| [`rtps_chatter`](rtps_chatter/main.cpp) | The same topics on the RTPS core directly, with no `rcl`: participant, writer, reader, and hand-written CDR. The smallest ROS-visible image. | any board with a network | W5100S-EVB-Pico2, MIMXRT1020-EVK |
| [`storage_demo`](storage_demo/main.cpp) | The LittleFS volume, a `DeviceConfig` record, and the `FileStore` blob API. | host (`ROSETTE_BOARD=posix`) | host |
| [`led_files`](led_files/main.cpp) | Stock `rclc` services on either ROS 2 backend: an LED and a `FileStore`, over its own `rosette_msgs` package. On the agent backend, `AgentSessionGate` locates, pings, and follows the `micro_ros_agent`. | a WIZnet board; `ROSETTE_ENABLE_MICRO_ROS=ON` and an agent, or the C client stack for `rmw_rosette` | W5100S-EVB-Pico2, W6100-EVB-Pico |

### Network

How a firmware gets its addresses and serves UDP of its own. Each is one loop
that never blocks: it sleeps in one place, and what takes time is a state in a
state machine.

| Example | What it shows | UDP port |
| --- | --- | --- |
| [`net/addresses`](net/addresses/networks.hpp) | Four `NetworkConfig`s to copy: DHCP with a static fallback, DHCP with a link-local one, static, and IPv4 with IPv6. Prints every address change and where the address came from. | – |
| [`net/udp_poll`](net/udp_poll/main.cpp) | One socket, polled from a loop that also has work due every 10 ms. | 7001 |
| [`net/udp_poll_many`](net/udp_poll_many/main.cpp) | A list of sockets under one wait: two services over IPv4 and IPv6, served fairly. | 7002, 7003 |
| [`net/udp_service`](net/udp_service/measure_service.hpp) | A service whose answer takes 200 ms to prepare, written as a state machine with a `poll()`. | 7004 |
| [`ros/rclc_udp_service`](ros/rclc_udp_service/main.cpp) | That same service beside an `rclc` node. Only on chips with more than four sockets ([why](../docs/network_configuration.md#a-udp-service-of-your-own)). | 7004 |

Measured on a W5100S-EVB-Pico2 from a host on the same switch:

| Example | Result |
| --- | --- |
| `net_udp_poll` | 5500 requests answered a second, and the 10 ms work never more than 1 ms late |
| `net_udp_poll_many` | the counter port answers in at most 0.65 ms while the echo port is busy |
| `net_udp_service` | a measurement in 200 ms; `busy` to a second client in 0.5 ms |
| `rclc_udp_service` | `busy` in 5.6 ms, at most 6.6 ms: one 5 ms executor spin (socket check removed for this run) |

The agent backend and `led_files` are described in
[docs/micro_ros_agent_client.md](../docs/micro_ros_agent_client.md). Network
settings that every board example shares (addresses, domain, ports) are in
[docs/network_configuration.md](../docs/network_configuration.md).

## Board support

| Board | `udp_echo` | `rtps_chatter` | `rclc_chatter` |
| --- | --- | --- | --- |
| `w5100s-evb-pico2` | builds (IPv4 only) | runs | runs |
| `w5100s-evb-pico` | builds (IPv4 only) | builds | builds with the RP2040 C client stack |
| `w6100-evb-pico` | runs | builds | runs, with the RP2040 C client stack |
| `w6100-evb-pico2` | builds | builds | builds |
| `w6300-evb-pico2` | builds | builds | builds |
| `micromod-teensy-w5500` | builds (IPv4 only) | builds | – |
| `mimxrt1020-evk` | runs (IPv4, IPv6 link-local) | runs | runs, with the Cortex-M7 C client stack |

"Runs" means verified on the board against stock ROS 2 (or, for the echo, a
Linux host); "builds" means the image links and has not been run.

## Planned

| Example | What it will show |
| --- | --- |
| `rclc_service` | An `rclc` service server (`std_srvs/SetBool`) on a board, called with `ros2 service call`. |
| `rclc_action` | An `rclc` action server on a board, sized by an action-server capacity input. |
| `rclc_chatter` over the agent | The same `rclc` application built against `rmw_microxrcedds` and a `micro_ros_agent`, showing that an application moves between the two backends without changes. |

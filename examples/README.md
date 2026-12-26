# Examples

Every example builds from the repository root: configure once per board, then
build the example's target. Board firmware lands at
`<build>/examples/<name>/<name>.uf2`; flash it with
`tools/pico_uf2_flash.py <uf2> --monitor 60`.
[GETTING_STARTED.md](../GETTING_STARTED.md) walks through the setup.

## Current

| Example | What it shows | Needs | Hardware-verified on |
| --- | --- | --- | --- |
| [`udp_echo`](udp_echo/main.cpp) | The network below ROS: DHCP / link-local IPv4, IPv6 link-local and SLAAC on the W6100 / W6300, UDP echo (port 7) and a status port (port 8) per family. The first thing to flash on a new board. Also builds on FreeRTOS, from [`rosette_config.freertos.cmake`](udp_echo/rosette_config.freertos.cmake). | any board with a network | W6100-EVB-Pico (IPv4, IPv6 link-local and global) |
| [`rclc_chatter`](rclc_chatter/main.cpp) | A stock `rclc` node on `rmw_rosette`: publishes `/rosette/chatter` every second, prints `/rosette/command`, reports the rcl heap. The template for your own firmware. | any board with a network, the C client stack for the board's CPU | W5100S-EVB-Pico2, W6100-EVB-Pico |
| [`rtps_chatter`](rtps_chatter/main.cpp) | The same topics on the RTPS core directly, with no `rcl`: participant, writer, reader, and hand-written CDR. The smallest ROS-visible image. | any board with a network | W5100S-EVB-Pico2 |
| [`storage_demo`](storage_demo/main.cpp) | The LittleFS volume, a `DeviceConfig` record, and the `FileStore` blob API. | host (`ROSETTE_BOARD=posix`) | host |
| [`led_files`](led_files/main.cpp) | Stock `rclc` services on either ROS 2 backend: an LED and a `FileStore`, over its own `rosette_msgs` package. On the agent backend, `AgentSessionGate` locates, pings, and follows the `micro_ros_agent`. | a WIZnet board; `ROSETTE_ENABLE_MICRO_ROS=ON` and an agent, or the C client stack for `rmw_rosette` | W5100S-EVB-Pico2, W6100-EVB-Pico |
| [`ros/control_loop`](ros/control_loop/main.cpp) | An `rclc` node on core 0 and a 5 ms control loop on core 1, with no RTOS: how the cores share a request and a state, what a flash write does to the loop, and a service that reports the loop's timing. | an RP2040 / RP2350 WIZnet board, the C client stack for the board's CPU | W5100S-EVB-Pico2 |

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

"Runs" means verified on the board against stock ROS 2 (or, for the echo, a
Linux host); "builds" means the image links and has not been run.

## Control loop timing

What `axis/timing` reported for `ros/control_loop` on the W5100S-EVB-Pico2
(RP2350, 150 MHz), 15 s for each row. "Busy network" is 90 other ROS 2
participants in the same domain, some leaving and rejoining.

| Core 0 is doing | Latest start of a 5 ms cycle | Cycles skipped |
| --- | --- | --- |
| publishing only | 11 µs | 0 |
| publishing only, busy network | 12 µs | 0 |
| about 500 service calls and target updates a second, busy network | 17 µs | 0 |
| writing flash about 4 times a second (`axis/save`) | 42 ms | about 5 per 100 |

## Planned

| Example | What it will show |
| --- | --- |
| `rclc_service` | An `rclc` service server (`std_srvs/SetBool`) on a board, called with `ros2 service call`. |
| `rclc_action` | An `rclc` action server on a board, sized by an action-server capacity input. |
| `rclc_chatter` over the agent | The same `rclc` application built against `rmw_microxrcedds` and a `micro_ros_agent`, showing that an application moves between the two backends without changes. |

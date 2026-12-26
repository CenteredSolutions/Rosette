# lwIP on a TAP device

These tests run a firmware image with no board. The `linux-tap` board
(`boards/host/linux-tap`) is a Linux process whose network is Rosette's lwIP
port on a TAP device, so everything from the socket API down to the Ethernet
frame is the code a lwIP board runs. A chip's Ethernet driver, its DMA and
cache handling, and real timing still need the board.

```
test script, stock ROS 2 peers -- Linux IP stack -- TAP -- lwIP -- firmware image
```

| File | Role |
| --- | --- |
| `run_lwip_tap.py` | `udp_echo` against the Linux IP stack: link-local address, DHCP lease, SLAAC, echo at each size over IPv4 and IPv6, a burst, and link loss. `--renewal` adds a lease renewal (two minutes). |
| `run_net_examples_tap.py` | The `examples/net` images: the static address without a DHCP server and the lease that replaces it, periodic work under load, two ports over both families, and the measurement service. |
| `run_rtps_chatter_tap.py` | `rtps_chatter` against each stock middleware named on its command line: multicast reception, discovery, ordered reliable exchange both ways, and unmatching when the peer leaves. |
| `stock_chatter_peer.py` | The stock `rclpy` side of that session. |
| `tap_network.py` | What they share: the network namespace, the TAP device, the DHCP server, and the running image. |

Each script makes a network namespace of its own, so it needs no root and two
can run at once. In a container this takes `--privileged`; on Ubuntu 23.10 and
later the host may first need
`sudo sysctl -w kernel.apparmor_restrict_unprivileged_userns=0`.

```bash
cmake -S . -B build/tap -DROSETTE_BOARD=linux-tap -DROSETTE_ENABLE_MICRO_ROS=OFF -DROSETTE_SANITIZE=ON
cmake --build build/tap --target udp_echo rtps_chatter \
    net_addresses net_udp_poll net_udp_poll_many net_udp_service
tests/lwip_tap/run_lwip_tap.py build/tap/examples/udp_echo/udp_echo
tests/lwip_tap/run_net_examples_tap.py build/tap

source /opt/ros/humble/setup.bash
tests/lwip_tap/run_rtps_chatter_tap.py build/tap/examples/rtps_chatter/rtps_chatter \
    rmw_fastrtps_cpp rmw_cyclonedds_cpp
```

The `lwip-tap` workflow runs them on Humble and Jazzy.

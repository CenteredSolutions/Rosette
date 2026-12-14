#!/bin/bash
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# Smoke test of the rosette_ros_base image: the stock ros2 CLI on rmw_rosette
# against an rclpy talker, interop with Fast DDS in both directions, and a
# graph larger than a microcontroller's peer table. Runs inside the image:
#
#   docker run --rm -v "$PWD/tools/containers:/t:ro" rosette:jazzy-ros-base \
#       /t/rosette_ros_base_smoke.sh
#
# Prints one PASS or FAIL line per check and exits non-zero on any failure.
# ROSETTE_SMOKE_PEERS sets the size of the large graph (default 40, above the
# 32 participants a microcontroller build tracks).

. "/opt/ros/${ROS_DISTRO}/setup.bash"
. /opt/rosette/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((RANDOM % 100 + 100))}
peers=${ROSETTE_SMOKE_PEERS:-40}
failures=0
work=$(mktemp -d)

# expect <name> <pattern> <command...>: the command's output must contain the
# pattern. Discovery is asynchronous, so each check gets five tries.
expect() {
    local name=$1 pattern=$2
    shift 2
    for _ in 1 2 3 4 5; do
        if timeout 20 "$@" > "$work/out" 2>&1 && grep -q -- "$pattern" "$work/out"; then
            echo "PASS  $name"
            return
        fi

        sleep 1
    done

    echo "FAIL  $name"
    sed 's/^/      /' "$work/out" | tail -15
    failures=$((failures + 1))
}

cat > "$work/talker.py" <<'EOF'
import sys, rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node(sys.argv[1])
pub = node.create_publisher(String, sys.argv[2], 10)
node.create_timer(0.2, lambda: pub.publish(String(data="hello")))
rclpy.spin(node)
EOF

cat > "$work/peers.py" <<'EOF'
import sys, time, rclpy
from rclpy.node import Node
keep = []
for i in range(int(sys.argv[1])):
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    keep.append(Node(f"peer_{i:03d}", context=ctx))
print("ready", flush=True)
time.sleep(3600)
EOF

# Each middleware's talker has a topic of its own, so an echo run on the other
# middleware passes only when samples cross between the two.
python3 "$work/talker.py" smoke_talker /smoke_rosette &
talker=$!
RMW_IMPLEMENTATION=rmw_fastrtps_cpp python3 "$work/talker.py" fastdds_talker /smoke_fastdds &
fastdds_talker=$!
trap 'kill $talker $fastdds_talker ${peer_pid:-} 2>/dev/null; rm -rf "$work"' EXIT

expect "topic list"          /smoke_rosette ros2 topic list --no-daemon --spin-time 3
expect "topic echo"          hello          ros2 topic echo --once /smoke_rosette
expect "topic info -v"       smoke_talker   ros2 topic info -v --no-daemon /smoke_rosette
expect "node list"           /smoke_talker  ros2 node list --no-daemon --spin-time 3
expect "node list (daemon)"  /smoke_talker  ros2 node list
expect "node info"           /smoke_rosette ros2 node info --no-daemon /smoke_talker
expect "param list"          use_sim_time   ros2 param list --no-daemon /smoke_talker
expect "param get"           False          ros2 param get --no-daemon /smoke_talker use_sim_time
expect "node list (fastdds)" fastdds_talker ros2 node list --no-daemon --spin-time 3
expect "fastdds -> rosette"  hello          ros2 topic echo --once /smoke_fastdds
expect "rosette -> fastdds"  hello          env RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
                                            ros2 topic echo --once /smoke_rosette

# A graph larger than a microcontroller's peer table: every peer is listed.
ulimit -n 65536
RMW_IMPLEMENTATION=rmw_fastrtps_cpp python3 "$work/peers.py" "$peers" > "$work/peers.log" 2>&1 &
peer_pid=$!
for _ in $(seq 120); do
    grep -q ready "$work/peers.log" && break
    sleep 1
done

count=$(ros2 node list --no-daemon --spin-time 8 2>/dev/null | grep -c peer_)
if [ "$count" -eq "$peers" ]; then
    echo "PASS  large graph ($count of $peers peers)"
else
    echo "FAIL  large graph ($count of $peers peers)"
    failures=$((failures + 1))
fi

echo "$failures failure(s)"
[ "$failures" -eq 0 ]

#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""The stock ROS 2 side of run_rtps_chatter_tap.py: an rclpy node that talks to rtps_chatter.

It waits until /rosette/chatter is heard and /rosette/command has a
subscriber, prints "matched", and reads a line from stdin: the runner sends
it once the board reports the match too, since a volatile topic owes nothing
to a reader that has yet to match. It then publishes each remaining line of
stdin as one command, and exits 0 once CHATTER_COUNT messages of the board's
have arrived in unbroken order. RMW_IMPLEMENTATION picks the middleware.
"""

from __future__ import annotations

import re
import sys
import time

import rclpy
from rclpy.utilities import get_rmw_implementation_identifier
from std_msgs.msg import String

CHATTER_COUNT = 5


def main() -> None:
    """Runs one session with the board."""
    rclpy.init()
    node = rclpy.create_node("stock_chatter_peer")
    heard: list[int] = []
    node.create_subscription(
        String, "/rosette/chatter",
        lambda m: heard.append(int(re.fullmatch(r"hello from rosette #(\d+)", m.data).group(1))), 10)
    commands = node.create_publisher(String, "/rosette/command", 10)

    def spin_until(done, seconds: float, what: str) -> None:
        deadline = time.monotonic() + seconds
        while not done():
            assert time.monotonic() < deadline, f"no {what} in {seconds} s"
            rclpy.spin_once(node, timeout_sec=0.1)

    spin_until(lambda: heard and commands.get_subscription_count() > 0, 30, "match with the board")
    print(f"matched on {get_rmw_implementation_identifier()}", flush=True)
    sys.stdin.readline()
    for line in sys.stdin:
        commands.publish(String(data=line.rstrip("\n")))
        rclpy.spin_once(node, timeout_sec=0.02)

    spin_until(lambda: len(heard) >= CHATTER_COUNT, 10, f"{CHATTER_COUNT} messages")
    assert heard == list(range(heard[0], heard[0] + len(heard))), f"messages lost or reordered: {heard}"
    # Keeps the writer alive while it may still have to repeat a command.
    assert commands.wait_for_all_acked(rclpy.duration.Duration(seconds=5)), "commands not acknowledged"
    print(f"heard {len(heard)} messages in order", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

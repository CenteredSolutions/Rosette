#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""Runs rtps_chatter on the linux-tap board against stock ROS 2 middleware.

Architecture:
    The image runs on a TAP device in a network namespace of its own
    (tap_network.py), without root. One board serves every middleware named
    on the command line in turn, each a fresh stock_chatter_peer.py process
    on the host's IP stack, so discovery crosses lwIP's multicast and every
    sample its UDP sockets and receive rings.

    First, datagrams sent to the SPDP group must reach the board. Discovery
    alone would not show that: a stock peer that hears the board's
    announcement answers it by unicast.

    Then, for each middleware:
      1. The board and the peer discover each other and match both topics.
      2. The peer hears the board's messages in order, none missing.
      3. The board prints every command the peer sent, once each, in order,
         at lengths up to a nearly full datagram.
      4. When the peer leaves, the board unmatches it.
    And at the end: no datagram above the limit either way, none truncated.

Usage (with a ROS 2 installation sourced):
    cmake -S . -B build/tap -DROSETTE_BOARD=linux-tap -DROSETTE_ENABLE_MICRO_ROS=OFF
    cmake --build build/tap --target rtps_chatter
    tests/lwip_tap/run_rtps_chatter_tap.py build/tap/examples/rtps_chatter/rtps_chatter \
        rmw_fastrtps_cpp rmw_cyclonedds_cpp

References:
    OMG DDSI-RTPS 2.5 §8.5 (discovery), §8.4 (reliable exchange).
"""

from __future__ import annotations

import os
import pathlib
import re
import socket
import subprocess
import sys
import tempfile
import threading

from tap_network import LEASE, TAP, Board, create_tap, enter_namespace, serve_dhcp, sh

SPDP_GROUP = ("239.255.0.1", 7400)
PEER = pathlib.Path(__file__).with_name("stock_chatter_peer.py")
COMMAND_LENGTHS = (1, 40, 200, 700, 1200)
COMMANDS = 50


def check_multicast(board: Board) -> None:
    """Sends the group datagrams while nothing else talks to the board, and expects its count of them."""
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for _ in range(5):
        sender.sendto(b"not RTPS", SPDP_GROUP)

    board.wait_for(r"( rx=5 )", 10)
    print("PASS multicast: 5 of 5 datagrams reached the board", flush=True)


def run_peer(board: Board, rmw: str) -> None:
    """Takes one stock peer through discovery, exchange, and departure."""
    del board.log[:]
    commands = []
    for index in range(COMMANDS):
        commands.append(f"{index} " + "x" * COMMAND_LENGTHS[index % len(COMMAND_LENGTHS)])

    # The board is in domain 0, and the namespace holds nothing else.
    environment = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_DOMAIN_ID": "0"}
    peer = subprocess.Popen([sys.executable, str(PEER)], env=environment, text=True,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        matched = peer.stdout.readline().strip()
        assert matched == f"matched on {rmw}", f"{rmw}: the peer said '{matched}'"
        board.wait_for(r"(matched readers=1 writers=1)", 10)
        output, _ = peer.communicate("go\n" + "\n".join(commands) + "\n", timeout=40)
        assert peer.returncode == 0, f"{rmw}: the peer exited with {peer.returncode}"
    finally:
        peer.kill()

    # The peer leaves only once the board has acknowledged every command.
    board.wait_for(rf"/rosette/command: ({re.escape(commands[-1])})\n", 5)
    received = re.findall(r"/rosette/command: (.*)\n", "".join(board.log))
    assert received == commands, f"{rmw}: {len(received)} of {COMMANDS} commands, or out of order"
    print(f"PASS {rmw}: {output.strip()}; the board got {COMMANDS} commands in order", flush=True)

    del board.log[:]
    board.wait_for(r"(matched readers=0 writers=0)", 40)
    print(f"PASS {rmw}: unmatched after it left", flush=True)


def run(image: str, rmws: list[str]) -> None:
    """The whole session, inside the namespace."""
    create_tap()
    sh(f"ip route add 224.0.0.0/4 dev {TAP}")
    threading.Thread(target=serve_dhcp, daemon=True).start()
    with tempfile.TemporaryDirectory() as ros_logs, Board(image) as board:
        # The home directory may belong to a user the namespace does not map, as in
        # a GitHub job container, and then rclpy cannot create ~/.ros/log.
        os.environ["ROS_LOG_DIR"] = ros_logs
        board.wait_for(rf"participant up: SPDP ({re.escape(LEASE)})", 30)
        check_multicast(board)
        for rmw in rmws:
            run_peer(board, rmw)

        counters = re.findall(r"\[chatter\] matched .*", "".join(board.log))[-1]
        assert "oversize_tx=0 oversize_rx=0 truncated_rx=0" in counters, counters
        print(f"PASS datagram limits: {counters}")
        board.check_running()


if __name__ == "__main__":
    enter_namespace()
    run(sys.argv[1], sys.argv[2:])

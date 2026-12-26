#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""Runs udp_echo on the linux-tap board against the host's own network stack.

Architecture:
    The image runs on a TAP device in a network namespace of its own
    (tap_network.py), without root. The kernel answers ARP and neighbor
    discovery, and the script is the DHCP server and the IPv6 router.

    Checks, in order:
      1. With no DHCP server the board takes a 169.254/16 address.
      2. A DHCP server that appears later moves it to the leased address.
      3. A router advertisement gives it a global IPv6 address.
      4. Ping and UDP echo at each size pass on every address.
      5. A burst that fits the board's 8-frame receive ring is echoed whole.
      6. With the link down the board reports no address; with it back, the
         leased address returns and the echo passes again.
      7. With --renewal (about two minutes more): the board renews a
         120 s lease before it ends and keeps answering throughout.

Usage:
    cmake -S . -B build/tap -DROSETTE_BOARD=linux-tap -DROSETTE_ENABLE_MICRO_ROS=OFF
    cmake --build build/tap --target udp_echo
    tests/lwip_tap/run_lwip_tap.py build/tap/examples/udp_echo/udp_echo

References:
    RFC 2131 / 2132 (DHCP), RFC 3927 (IPv4 link-local), RFC 4861 / 4862
    (router advertisement, SLAAC), RFC 862 (echo).
"""

from __future__ import annotations

import ipaddress
import os
import re
import socket
import statistics
import struct
import sys
import threading
import time

from tap_network import (HOST, LEASE, LEASE_SECONDS, TAP, Board, create_tap, enter_namespace, renewals,
                         serve_dhcp, sh)

# The board's receive ring holds 8 frames (ROSETTE_TAP_RX_BUFFERS); two are left for the ARP and
# multicast frames the host sends on its own.
BURST = 6
PREFIX = "fd00:9::"
SIZES = (1, 64, 512, 1024, 1472)


def advertise_router() -> None:
    """Sends one router advertisement with an autonomous /64 prefix."""
    router = socket.socket(socket.AF_INET6, socket.SOCK_RAW, socket.IPPROTO_ICMPV6)
    router.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_MULTICAST_HOPS, 255)
    prefix = struct.pack("!BBBBIII16s", 3, 4, 64, 0xC0, 7200, 3600, 0,
                         ipaddress.IPv6Address(PREFIX).packed)
    advert = struct.pack("!BBHBBHII", 134, 0, 0, 64, 0, 1800, 0, 0) + prefix
    router.sendto(advert, ("ff02::1", 0, 0, socket.if_nametoindex(TAP)))


def echo_socket(address: str) -> socket.socket:
    """A socket connected to the board's echo port."""
    info = socket.getaddrinfo(address, 7, type=socket.SOCK_DGRAM)[0]
    s = socket.socket(info[0], socket.SOCK_DGRAM)
    s.settimeout(1.0)
    s.connect(info[4])
    return s


def check_echo(address: str) -> None:
    """Pings the address and echoes every size through it, byte for byte."""
    sh(f"ping -q -c 3 -i 0.2 -W 1 {address}")
    s = echo_socket(address)
    s.send(b"resolve")
    s.recv(2048)
    times = []
    for size in SIZES:
        if ":" in address and size > 1452:
            size = 1452

        for _ in range(50):
            payload = os.urandom(size)
            start = time.perf_counter()
            s.send(payload)
            assert s.recv(2048) == payload, f"echo of {size} octets differs"
            times.append((time.perf_counter() - start) * 1e6)

    print(f"PASS echo {address}: median {statistics.median(times):.0f} us, max {max(times):.0f} us")


def check_burst(address: str) -> None:
    """Sends BURST datagrams back to back, 50 times; none may be lost."""
    s = echo_socket(address)
    returned = 0
    for _ in range(50):
        for index in range(BURST):
            s.send(bytes([index]) * 200)

        for _ in range(BURST):
            try:
                s.recv(2048)
                returned += 1
            except socket.timeout:
                break

    print(f"{'PASS' if returned == 50 * BURST else 'FAIL'} burst of {BURST}: {returned}/{50 * BURST} returned")
    assert returned == 50 * BURST


def check_link_loss(board: Board) -> None:
    """Takes the link away until the board notices, then brings it back."""
    sh(f"ip link set {TAP} down")
    del board.log[:]
    board.wait_for(r"ipv4 (0\.0\.0\.0)", 12)
    sh(f"ip link set {TAP} up")
    started = time.monotonic()
    del board.log[:]
    board.wait_for(rf"ipv4 ({re.escape(LEASE)})", 40)
    print(f"PASS link loss: address back within {time.monotonic() - started:.0f} s")
    check_echo(LEASE)


def check_renewal() -> None:
    """Echoes once a second past the end of the first lease."""
    del renewals[:]
    s = echo_socket(LEASE)
    lost = 0
    for _ in range(LEASE_SECONDS + 15):
        s.send(b"still there?")
        try:
            s.recv(99)
        except socket.timeout:
            lost += 1

        time.sleep(1)

    assert renewals and lost == 0, f"{len(renewals)} renewals, {lost} echoes lost"
    print(f"PASS renewal: {len(renewals)} renewals, no echo lost in {LEASE_SECONDS + 15} s")


def status(address: str) -> str:
    """The board's status text (udp_echo's port 8)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.0)
    s.sendto(b"?", (address, 8))
    return s.recv(2048).decode()


def run(image: str, renewal: bool) -> None:
    """The whole test, inside the namespace."""
    create_tap()
    sh(f"ip addr add 169.254.1.1/16 dev {TAP}")
    with Board(image) as board:
        link_local = board.wait_for(r"\[net\] address (169\.254\.\d+\.\d+)/16", 25)
        v6_local = board.wait_for(r"IPv6 address (fe80:\S+)/64", 5)
        board.wait_for(r"(udp/7 ipv4)", 5)
        print(f"PASS link-local {link_local}")
        check_echo(link_local)

        threading.Thread(target=serve_dhcp, daemon=True).start()
        started = time.monotonic()
        board.wait_for(rf"ipv4 ({re.escape(LEASE)})", 75)
        print(f"PASS lease {time.monotonic() - started:.0f} s after the server appeared")
        advertise_router()
        v6_global = board.wait_for(r"ipv6-global (fd00:9:\S+)", 12)
        print(f"PASS SLAAC {v6_global}")
        sh(f"ip addr add {PREFIX}1/64 dev {TAP} nodad")
        for address in (LEASE, f"{v6_local}%{TAP}", v6_global):
            check_echo(address)

        check_burst(LEASE)
        check_link_loss(board)
        if renewal:
            check_renewal()

        print(status(LEASE))
        board.check_running()


if __name__ == "__main__":
    enter_namespace()
    run(sys.argv[1], "--renewal" in sys.argv[2:])

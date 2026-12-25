#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""Runs udp_echo on the linux-tap board against the host's own network stack.

Architecture:
    The script re-executes itself in a new user and network namespace
    (`unshare -Urn`), so it needs no root and touches no host interface.
    There it creates the TAP device, starts the firmware image on it, and
    acts as the rest of the network: the kernel answers ARP and neighbor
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
import subprocess
import sys
import threading
import time

TAP = "rosette0"
HOST = "10.9.0.1"
# The board's receive ring holds 8 frames (ROSETTE_TAP_RX_BUFFERS); two are left for the ARP and
# multicast frames the host sends on its own.
BURST = 6
LEASE = "10.9.0.50"
PREFIX = "fd00:9::"
SIZES = (1, 64, 512, 1024, 1472)
LEASE_SECONDS = 120

renewals: list[float] = []


def sh(command: str) -> None:
    """Runs a command that must succeed."""
    subprocess.run(command.split(), check=True)


def serve_dhcp() -> None:
    """Answers every DISCOVER and REQUEST with one lease, naming an NTP server (option 42)."""
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, TAP.encode())
    server.bind(("", 67))
    host = socket.inet_aton(HOST)
    while True:
        request = server.recv(1500)
        kind = request[request.index(b"\x35\x01", 240) + 2]
        reply_kind = {1: 2, 3: 5}.get(kind)
        if reply_kind is None:
            continue

        # A renewing client fills in its address (ciaddr, RFC 2131 section 4.3.2).
        if kind == 3 and request[12:16] == socket.inet_aton(LEASE):
            renewals.append(time.monotonic())

        head = struct.pack("!BBBBIHH4s4s4s4s16s192x", 2, 1, 6, 0,
                           struct.unpack("!I", request[4:8])[0], 0, 0x8000, bytes(4),
                           socket.inet_aton(LEASE), host, bytes(4), request[28:44])
        options = (b"\x63\x82\x53\x63" + bytes([53, 1, reply_kind]) + b"\x36\x04" + host
                   + b"\x33\x04" + struct.pack("!I", LEASE_SECONDS)
                   + b"\x01\x04\xff\xff\xff\x00" + b"\x03\x04" + host + b"\x2a\x04" + host + b"\xff")
        server.sendto(head + options, ("255.255.255.255", 68))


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


def check_link_loss(log: list[str]) -> None:
    """Takes the link away until the board notices, then brings it back."""
    sh(f"ip link set {TAP} down")
    del log[:]
    wait_for(log, r"ipv4 (0\.0\.0\.0)", 12)
    sh(f"ip link set {TAP} up")
    started = time.monotonic()
    del log[:]
    wait_for(log, rf"ipv4 ({re.escape(LEASE)})", 40)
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


def wait_for(log: list[str], pattern: str, seconds: float) -> str:
    """The first group of `pattern` once the board's log matches it."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        match = re.search(pattern, "".join(log))
        if match:
            return match.group(1)

        time.sleep(0.05)

    raise AssertionError(f"no '{pattern}' in {seconds} s; log:\n{''.join(log)}")


def run(image: str, renewal: bool) -> None:
    """The whole test, inside the namespace."""
    sh("ip link set lo up")
    sh(f"ip tuntap add dev {TAP} mode tap")
    sh(f"ip addr add {HOST}/24 dev {TAP}")
    sh(f"ip addr add 169.254.1.1/16 dev {TAP}")
    sh(f"ip link set {TAP} up")
    board = subprocess.Popen([image], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log: list[str] = []
    threading.Thread(target=lambda: log.extend(iter(board.stdout.readline, "")), daemon=True).start()
    try:
        link_local = wait_for(log, r"\[net\] address (169\.254\.\d+\.\d+)/16", 25)
        v6_local = wait_for(log, r"IPv6 address (fe80:\S+)/64", 5)
        wait_for(log, r"(udp/7 ipv4)", 5)
        print(f"PASS link-local {link_local}")
        check_echo(link_local)

        threading.Thread(target=serve_dhcp, daemon=True).start()
        started = time.monotonic()
        wait_for(log, rf"ipv4 ({re.escape(LEASE)})", 75)
        print(f"PASS lease {time.monotonic() - started:.0f} s after the server appeared")
        advertise_router()
        v6_global = wait_for(log, r"ipv6-global (fd00:9:\S+)", 12)
        print(f"PASS SLAAC {v6_global}")
        sh(f"ip addr add {PREFIX}1/64 dev {TAP} nodad")
        for address in (LEASE, f"{v6_local}%{TAP}", v6_global):
            check_echo(address)

        check_burst(LEASE)
        check_link_loss(log)
        if renewal:
            check_renewal()

        print(status(LEASE))
        assert board.poll() is None, "the board exited"
    except BaseException:
        print("".join(log))
        raise
    finally:
        board.kill()


if __name__ == "__main__":
    if os.environ.get("ROSETTE_TAP_NAMESPACE") is None:
        os.environ["ROSETTE_TAP_NAMESPACE"] = "1"
        os.execvp("unshare", ["unshare", "-Urn", sys.executable, *sys.argv])

    run(sys.argv[1], "--renewal" in sys.argv[2:])

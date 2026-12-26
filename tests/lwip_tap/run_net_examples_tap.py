#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""Runs the examples/net images on the linux-tap board against the host's own network stack.

Architecture:
    Each image runs in turn on one TAP device in a network namespace
    (tap_network.py), without root. Checks:

      addresses      With no DHCP server the board takes the static address of
                     kDhcpThenStatic, and answers on it. A server that appears
                     later moves it to the leased address.
      udp_poll       Under back-to-back requests the 10 ms work still runs 100
                     times a second, and nothing has held the loop up.
      udp_poll_many  Both ports answer over IPv4 and IPv6, and the counter port
                     answers while the echo port is flooded.
      udp_service    A measurement takes its 200 ms, a request made meanwhile is
                     told `busy` at once, and the next measurement works.

Usage:
    cmake -S . -B build/tap -DROSETTE_BOARD=linux-tap -DROSETTE_ENABLE_MICRO_ROS=OFF
    cmake --build build/tap --target net_addresses net_udp_poll net_udp_poll_many net_udp_service
    tests/lwip_tap/run_net_examples_tap.py build/tap

References:
    RFC 2131 (DHCP), RFC 4862 (IPv6 link-local addresses).
"""

from __future__ import annotations

import re
import socket
import sys
import threading
import time

from tap_network import LEASE, TAP, Board, create_tap, enter_namespace, serve_dhcp, sh

# kFixedAddress and its gateway, from examples/net/addresses/networks.hpp.
STATIC = "192.168.1.50"
STATIC_GATEWAY = "192.168.1.1"


def udp(address: str, port: int, timeout: float = 1.0) -> socket.socket:
    """A UDP socket connected to a port of the board."""
    info = socket.getaddrinfo(address, port, type=socket.SOCK_DGRAM)[0]
    s = socket.socket(info[0], socket.SOCK_DGRAM)
    s.settimeout(timeout)
    s.connect(info[4])
    return s


def ask(s: socket.socket, request: bytes = b"?") -> str:
    """One request and its reply."""
    s.send(request)
    return s.recv(2048).decode()


def wait_until_answering(address: str, port: int) -> socket.socket:
    """A socket to a port of the board, once the board has answered there and gone quiet.

    The host queues the requests it cannot deliver yet, so their replies can
    come in a bunch; none may be left to pass for the answer to a later one.
    """
    s = udp(address, port, 0.3)
    answered = False
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        try:
            if not answered:
                s.send(b"?")

            s.recv(2048)
            answered = True
        except (socket.timeout, ConnectionRefusedError):
            if answered:
                s.settimeout(1.0)
                return s

    raise AssertionError(f"no answer from {address} port {port}")


def check_addresses(build: str) -> None:
    """The static fallback, then the lease that replaces it. Starts the DHCP server."""
    sh(f"ip addr add {STATIC_GATEWAY}/24 dev {TAP}")
    with Board(f"{build}/examples/net/addresses/net_addresses") as board:
        started = time.monotonic()
        board.wait_for(rf"(\[addresses\] ready: {re.escape(STATIC)}/24 static\n)", 12)
        print(f"PASS static address {time.monotonic() - started:.0f} s after start", flush=True)
        sh(f"ping -q -c 2 -i 0.2 -W 1 {STATIC}")

        threading.Thread(target=serve_dhcp, daemon=True).start()
        started = time.monotonic()
        board.wait_for(rf"(\[addresses\] ready: {re.escape(LEASE)}/24 dhcp\n)", 40)
        print(f"PASS lease {time.monotonic() - started:.0f} s after the server appeared", flush=True)
        sh(f"ping -q -c 2 -i 0.2 -W 1 {LEASE}")
        board.check_running()


def check_udp_poll(build: str) -> None:
    """Requests as fast as they are answered, for two seconds."""
    with Board(f"{build}/examples/net/udp_poll/net_udp_poll") as board:
        s = wait_until_answering(LEASE, 7001)
        first = int(re.match(r"runs=(\d+) ", ask(s)).group(1))
        started = time.monotonic()
        answered = 0
        while time.monotonic() - started < 2:
            reply = ask(s)
            answered += 1

        runs = int(re.match(r"runs=(\d+) ", reply).group(1)) - first
        rate = runs / (time.monotonic() - started)
        latest_ms = int(reply.split("latest_ms=")[1])
        assert 95 <= rate <= 105, f"the 10 ms work ran {rate:.0f} times a second"
        # The DHCP server names an NTP server that never answers, and waiting for it takes 200 ms.
        assert latest_ms < 150, f"the 10 ms work once started {latest_ms} ms late"
        print(f"PASS udp_poll: {rate:.0f} runs/s beside {answered} answers; {reply.strip()}", flush=True)
        board.check_running()


def check_udp_poll_many(build: str) -> None:
    """Both ports over both families, then the quiet port beside a busy one."""
    with Board(f"{build}/examples/net/udp_poll_many/net_udp_poll_many") as board:
        wait_until_answering(LEASE, 7002)
        for address in (LEASE, f"{link_local_of_board()}%{TAP}"):
            assert ask(wait_until_answering(address, 7002), b"hello") == "hello"
            before = int(ask(udp(address, 7003)))
            assert int(ask(udp(address, 7003))) == before + 1

        print("PASS udp_poll_many: both ports over IPv4 and IPv6", flush=True)
        flood = udp(LEASE, 7002)
        counter = udp(LEASE, 7003)
        worst = 0.0
        for _ in range(200):
            for _ in range(4):
                flood.send(b"x" * 1000)

            started = time.monotonic()
            ask(counter)
            worst = max(worst, time.monotonic() - started)
            for _ in range(4):
                flood.recv(2048)

        print(f"PASS udp_poll_many: 200 counts beside 800 echoes, slowest {worst * 1000:.1f} ms", flush=True)
        board.check_running()


def link_local_of_board() -> str:
    """The board's fe80:: address, from its Ethernet address (RFC 4291 Appendix A)."""
    neighbors = open("/proc/net/arp", encoding="ascii").read()
    mac = re.search(rf"{re.escape(LEASE)}\s+\S+\s+\S+\s+(\S+)", neighbors).group(1)
    octets = [int(octet, 16) for octet in mac.split(":")]
    octets = [octets[0] ^ 2, *octets[1:3], 0xFF, 0xFE, *octets[3:]]
    return "fe80::" + ":".join(f"{octets[i] << 8 | octets[i + 1]:x}" for i in range(0, 8, 2))


def check_udp_service(build: str) -> None:
    """One measurement, a request that meets it half way, and a second measurement."""
    with Board(f"{build}/examples/net/udp_service/net_udp_service") as board:
        client = wait_until_answering(LEASE, 7004)
        started = time.monotonic()
        client.send(b"measure")
        time.sleep(0.05)
        asked = time.monotonic()
        assert ask(udp(LEASE, 7004)) == "busy\n"
        busy_ms = (time.monotonic() - asked) * 1000
        mean = client.recv(64).decode()
        took_ms = (time.monotonic() - started) * 1000
        assert re.fullmatch(r"mean=(99\d|100\d|1010)\n", mean), mean
        assert took_ms >= 180, f"ten samples 20 ms apart took {took_ms:.0f} ms"
        assert ask(client).startswith("mean=")
        print(f"PASS udp_service: mean in {took_ms:.0f} ms, busy in {busy_ms:.1f} ms", flush=True)
        board.check_running()


def run(build: str) -> None:
    """Every example in turn, inside the namespace."""
    create_tap()
    check_addresses(build)
    check_udp_poll(build)
    check_udp_poll_many(build)
    check_udp_service(build)


if __name__ == "__main__":
    enter_namespace()
    run(sys.argv[1])

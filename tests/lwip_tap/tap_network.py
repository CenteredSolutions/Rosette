# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""The network a linux-tap board is tested on: a namespace, a TAP device, a DHCP server.

Architecture:
    A test script re-executes itself in a new user and network namespace
    (`unshare -Urn`), so it needs no root, touches no host interface, and
    runs beside another copy of itself. There it creates the TAP device,
    starts the firmware image on it, and acts as the rest of the network
    with ordinary host sockets:

        test script, stock peers -- Linux IP stack -- TAP -- lwIP -- firmware image

References:
    RFC 2131 / 2132 (DHCP).
"""

from __future__ import annotations

import os
import re
import socket
import struct
import subprocess
import sys
import threading
import time

TAP = "rosette0"
HOST = "10.9.0.1"
LEASE = "10.9.0.50"
LEASE_SECONDS = 120

# When the board asked to renew its lease, by time.monotonic().
renewals: list[float] = []


def enter_namespace() -> None:
    """Restarts the script in network and user namespaces of its own, once."""
    if os.environ.get("ROSETTE_TAP_NAMESPACE") is None:
        os.environ["ROSETTE_TAP_NAMESPACE"] = "1"
        os.execvp("unshare", ["unshare", "-Urn", sys.executable, *sys.argv])


def sh(command: str) -> None:
    """Runs a command that must succeed."""
    subprocess.run(command.split(), check=True)


def create_tap() -> None:
    """Creates the TAP device with the host's address on it and brings it up."""
    sh("ip link set lo up")
    sh(f"ip tuntap add dev {TAP} mode tap")
    sh(f"ip addr add {HOST}/24 dev {TAP}")
    sh(f"ip link set {TAP} up")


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


class Board:
    """A firmware image running on the TAP device, with its console collected in `log`."""

    def __init__(self, image: str) -> None:
        self.log: list[str] = []
        self.process = subprocess.Popen([image], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, errors="replace")
        threading.Thread(target=self._collect, daemon=True).start()

    def __enter__(self) -> Board:
        return self

    def __exit__(self, failure: type[BaseException] | None, *_: object) -> None:
        """Stops the image; after a failure, prints its console."""
        self.process.kill()
        self.process.wait()
        if failure is not None:
            print("".join(self.log))

    def _collect(self) -> None:
        for line in self.process.stdout:
            self.log.append(line)

    def wait_for(self, pattern: str, seconds: float) -> str:
        """The first group of `pattern` once the console matches it.

        Raises:
            AssertionError: The image exited, or `seconds` passed without a match.
        """
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            match = re.search(pattern, "".join(self.log))
            if match:
                return match.group(1)

            self.check_running()
            time.sleep(0.05)

        raise AssertionError(f"no '{pattern}' in {seconds} s")

    def check_running(self) -> None:
        """Raises AssertionError when the image has exited."""
        assert self.process.poll() is None, f"the board exited with {self.process.returncode}"

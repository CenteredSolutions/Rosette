# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# A Linux process as a board: lwIP on a TAP device, so the examples run the
# firmware's IP stack and socket code against the host's own network stack.
# The process opens the TAP device named by ROSETTE_TAP (default rosette0),
# which exists already or which it may create; tests/lwip_tap/run_lwip_tap.py
# runs one in a network namespace of its own, without root.
set(ROSETTE_CHIP      "host"  PARENT_SCOPE)
set(ROSETTE_OS        "posix" PARENT_SCOPE)
set(ROSETTE_NET_STACK "lwip"  PARENT_SCOPE)
set(ROSETTE_PROCESSOR "HOST"  PARENT_SCOPE)

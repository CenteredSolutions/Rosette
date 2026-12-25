# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# boards/host/linux-tap/bsp.cmake — the TAP device as the board's lwIP interface.
target_sources(rosette_bsp PRIVATE ${CMAKE_CURRENT_LIST_DIR}/tap_netif.cpp)

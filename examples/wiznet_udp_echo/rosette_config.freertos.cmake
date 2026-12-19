# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# Rosette settings for wiznet_udp_echo on FreeRTOS, on any RP2040 or RP2350
# WIZnet board (docs/configuration.md):
#
#   cmake -S . -B build/echo-freertos -DROSETTE_BOARD=w6100-evb-pico2 \
#         -DROSETTE_CONFIG=$PWD/examples/wiznet_udp_echo/rosette_config.freertos.cmake
#   cmake --build build/echo-freertos --target wiznet_udp_echo
#
# The board picks the kernel port from its processor and the kernel
# configuration from boards/common/freertos/FreeRTOSConfig.h.
set(ROSETTE_OS freertos)

# Both cores (SMP) instead of one; docs/configuration.md#one-core-or-two says
# when that helps.
# set(ROSETTE_FREERTOS_CORES 2)

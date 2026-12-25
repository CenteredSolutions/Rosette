# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# SparkFun MicroMod Teensy (NXP i.MX RT1062) on a MicroMod Main Board, with
# the SparkFun MicroMod Ethernet Function Board (WIZnet W5500) in function
# slot 0. No RTOS: the W5500 runs the TCP/IP stack in hardware, and the
# firmware is a cooperative superloop.
set(ROSETTE_CHIP      "imxrt"     PARENT_SCOPE)
set(ROSETTE_OS        "baremetal" PARENT_SCOPE)
set(ROSETTE_NET_STACK "wiznet"    PARENT_SCOPE)

# The composition every WIZnet board shares (boards/wiznet/): the
# driver types over the chip port's bus, and the board network.
set(ROSETTE_BOARD_COMMON "wiznet" PARENT_SCOPE)

# The chip port's inputs (ports/chip/imxrt/prelude.cmake, port.cmake). The
# processor board carries the MIMXRT1062DVL6A and a 16 MiB Winbond
# W25Q128JV QSPI NOR (PJRC Teensyduino bootdata.c, ARDUINO_TEENSY_MICROMOD).
# Its clock tree is the SDK's evkmimxrt1060 one: both have a 24 MHz crystal.
set(ROSETTE_PROCESSOR              "IMXRT1062"       PARENT_SCOPE)
set(ROSETTE_IMXRT_DEVICE           "MIMXRT1062"      PARENT_SCOPE)
set(ROSETTE_IMXRT_CPU              "MIMXRT1062DVL6A" PARENT_SCOPE)
set(ROSETTE_IMXRT_SDK_BOARD        "evkmimxrt1060"   PARENT_SCOPE)
set(ROSETTE_IMXRT_FLASH_SIZE_BYTES "0x1000000"       PARENT_SCOPE)

# W5500 lines through the MicroMod connector, as i.MX RT GPIO port and pin
# (board_config.h lists the MicroMod signals and Teensy pins behind them).
# The SPI clock and data pads belong to LPSPI4 and are muxed in board_init.c.
set(ROSETTE_SPI_CS     "ROSETTE_IMXRT_GPIO(2,0)" PARENT_SCOPE)
set(ROSETTE_WIZNET_RST "ROSETTE_IMXRT_GPIO(4,5)" PARENT_SCOPE)
set(ROSETTE_WIZNET_INT "ROSETTE_IMXRT_GPIO(4,6)" PARENT_SCOPE)

# Console: the processor's USB port as a CDC ACM serial port (TinyUSB), and
# the MicroMod UART1 (TX1/RX1) beside it. Setting the USB port to 134 baud
# enters the Teensy bootloader for teensy_loader_cli.
set(ROSETTE_IMXRT_USB_CONSOLE ON                        PARENT_SCOPE)
set(ROSETTE_IMXRT_USB_PRODUCT "Rosette MicroMod Teensy" PARENT_SCOPE)

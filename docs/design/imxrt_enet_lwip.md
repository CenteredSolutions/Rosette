# The i.MX RT ENET under lwIP

The MIMXRT1020-EVK carries an i.MX RT1021 (Cortex-M7, 500 MHz, 256 KiB FlexRAM) with the chip's own 10/100 ENET
MAC, a KSZ8081RNB PHY over RMII, 8 MiB of QSPI NOR, and 32 MiB of SDRAM. The IP stack runs on the microcontroller:
lwIP over the ENET, where the WIZnet boards run it in the network chip.

Three parts meet, and each knows only the contract between them:

| Part | Where | Knows |
|---|---|---|
| lwIP port | `ports/net/lwip/` | lwIP; four hooks in `board_netif.hpp` |
| Board netif | `boards/nxp/mimxrt1020-evk/enet_netif.cpp` | both sides |
| ENET driver | `ports/chip/imxrt/imxrt_enet_zero_copy_device.hpp`, `imxrt_enet_link.hpp` | the MAC and PHY; no IP stack |

## Where the bytes go

```
receive   wire ─DMA→ frame buffer ─lwIP parses in place→ copy ─→ socket's receive ring ─recv_from()→ application
                         ↑____________ buffer reposted ____|
transmit  application payload + lwIP headers ─one copy→ transmit buffer ─DMA→ wire
```

The receive ring's eight frame buffers (`ROSETTE_ENET_RX_BUFFERS`) are the only place a frame waits while the
application computes, since lwIP runs inside the application's own network calls. Copying each datagram into its
socket's ring frees the full-frame buffer at once, so a burst on one socket does not take the buffers another needs.

Received frames reach lwIP as `pbuf_custom`, whose free function posts the buffer back to the ENET. The ENET's
SHIFT16 accelerators write two octets of padding first, which leaves the DMA buffer 64-octet aligned and the IP header
word-aligned. All frame buffers are in the DTCM, which the DMA reaches and the CPU does not cache.

## The ENET driver

`MacLink` (`include/rosette/net/mac.hpp`) is what every MAC has: bring-up, address, PHY status, receive notification,
multicast filter. `ZeroCopyMacDevice` (`include/rosette/net/zero_copy_mac.hpp`) adds buffer exchange, with the
ownership model of Linux AF_XDP: the consumer owns every buffer, and the device holds one only from the call that
posts it until the call that hands it back.

- **Descriptors are driven directly.** fsl_enet's own zero-copy calls allocate the replacement buffer inside the
  receive call. fsl_enet only brings the MAC up.
- **Multicast.** The ENET drops groups whose CRC-32 hash bucket is not set in `GAUR`/`GALR`, so SPDP on 239.255.0.1
  arrives only once it is programmed. lwIP's IGMP and MLD filter callbacks do that; the driver counts references per
  bucket, because two groups can share one.
- **Link changes.** `phy_status()` reads the PHY over MDIO and reprograms speed and duplex when they change.
- **Interrupt.** Reception signals a `platform::Event`. Its NVIC priority also satisfies FreeRTOS's rule for
  interrupts that call the kernel, so one image source serves both OS ports.

## Bare metal or FreeRTOS

The board runs bare metal by default; `-DROSETTE_OS=freertos` runs the same loop in a task. Measured on the EVK
from a host on the same switchless link, `udp_echo` for round trips and `rtps_chatter` for memory:

| | bare metal | FreeRTOS |
|---|---|---|
| UDP round trip, median, 64 / 1400 octets | 195 / 439 µs | 231 / 481 µs |
| 32 datagrams of 1400 octets back to back, echoed | 100 % | 98 to 99 % |
| 5000-frame ping flood, 1400 octets | none lost | none lost |

## Sizing the receive ring

| Load on the board | Received | Lost at the MAC, 8 frames | 16 frames |
|---|---|---|---|
| 1000 commands in bursts of 10, each printed on the UART | about 2,390 | 0 to 2 | 0 |
| 40 DDS participants joining at once, then 800 commands | about 9,900 | 0 | not run |
| 200 commands of 900 octets, 80 ms of printing for each | about 550 | 39 | 13 |

Reliable RTPS recovered every loss: the subscriber received every command in all of these runs. Eight frames cost
12 KiB of DTCM, and sixteen reduce the loss of a stalled application without ending it. An application that computes
for tens of milliseconds at a time is better served by servicing the network in between.

## Bench

The EVK's DAPLink USB port is the only connection the board needs: it flashes and debugs the RT1021 over CMSIS-DAP,
bridges LPUART1 to a virtual serial port, and powers the board with the default jumpers. Flashing uses pyOCD
(`pyocd flash -t mimxrt1020`) or a copy to the DAPLink's mass-storage disk. The ENET counts frames received at
`0x402D8284` and lost to a full receive ring at `0x402D82D8` (`IEEE_R_MACERR`), readable over SWD while the image runs.

`tests/lwip_tap/run_lwip_tap.py` checks the lwIP port without a board: addressing, echo, bursts, link loss, and lease
renewal on a Linux TAP device.

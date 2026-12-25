# i.MX RT1021 memory budget: rtps_chatter on the MIMXRT1020-EVK

The RT1021 has 256 KiB of on-chip RAM, all of it FlexRAM: eight 32 KiB banks, each of which serves as ITCM, DTCM,
or OCRAM. `rclc_chatter`, a full ROS 2 node on `rmw_rosette` and lwIP, takes about half of it. This document gives the budget
and the layout that holds it.

## The regions

| Region | Fuse default | Properties | Holds |
|---|---|---|---|
| ITCM | 64 KiB at `0x00000000` | single-cycle instruction and data, uncached | nothing (code executes in place from QSPI flash through the 16 KiB I-cache) |
| DTCM | 64 KiB at `0x20000000` | single-cycle, uncached, reachable by the ENET's DMA | `.data`, `.bss`, the newlib heap, the main stack (MSP) |
| OCRAM | 128 KiB at `0x20200000` | on the AXI bus behind the 16 KiB D-cache | the sockets' receive rings, and the FreeRTOS heap (`ROSETTE_IMXRT_OCRAM_BSS`) |

The DTCM is the right default home for data: it is the fastest RAM on the part, and because it is uncached a DMA
buffer placed there is coherent with no cache maintenance. The OCRAM suits data only the CPU touches.

## Capacity is sized to what the firmware creates

Every writer, reader, proxy, and name octet is RAM in the participant whether the application uses it or not. A
firmware that states what it creates gets a participant sized for exactly that: `cmake/rosette_rtps.cmake` takes
`ROSETTE_RTPS_MAX_WRITERS`, `_MAX_READERS`, `_MAX_WRITER_DEPTH`, `_MAX_MATCHED_ENDPOINTS`, `_MATCHED_READERS`,
`_MATCHED_WRITERS`, `_MATCH_WAITERS`, and `_LOCAL_NAME_BYTES`, the same model `rmw_rosette`'s `RMW_ROSETTE_*`
capacity inputs apply one layer up (`rmw_rosette/cmake/rmw_rosette_capacity.cmake`). `rtps_chatter` creates one
writer of depth 4 and one reader, whose names take 67 octets, and says so in its `CMakeLists.txt`. The network-sized
inputs (peers, remote endpoints, matches per endpoint) stay at their board or command-line values.

`rtps_chatter` on the W5100S-EVB-Pico2 (`build-hw/pico2`), the same 32-bit ABI and RTPS configuration the EVK
builds:

| Symbol | Sized for 4 writers and 4 readers | Sized for what it creates |
|---|---|---|
| `main::participant` (`rtps::RTPSParticipant`: endpoints, proxies, peer tables, match records) | 26,864 | 13,664 |
| `rtps::g_buf_pool` (`MultiBufPool`: the 256 / 512 / 1024 / datagram / sample classes) | 26,988 | 26,988 |
| `g_rx_buffer` (one datagram) | 1,472 | 1,472 |
| transport, driver, writer, reader handles | about 200 | about 200 |
| **RTPS total** | **55.2 KiB** | **41.3 KiB** |
| image `.data` + `.bss` | 70,256 | 57,056 |

The buffer pool is the largest item. Its classes are sized by formula; sizing them from use needs the
requested-size histogram (`RTPS_BUFPOOL_DEBUG`).

## Measured on the EVK

Every image reports its reservations' peaks: `rosette::platform::format_memory_report()`
(`rosette/platform/memory_report.hpp`) over the platform contract's `main_stack_use()`, `c_heap_use()`,
`rtos_heap_use()`, and `visit_task_stacks()`. Every link prints each region's fill (`--print-memory-usage`).

The default bare-metal images, as linked:

| Region | `udp_echo` | `rtps_chatter` | `rclc_chatter` |
|---|---|---|---|
| DTCM (128 KiB): `.data`, `.bss`, newlib heap, main stack | 47,768 B (36 %) | 89,432 B (68 %) | 106,584 B (81 %) |
| OCRAM (128 KiB): the sockets' receive rings | 20,480 B | 20,480 B | 20,480 B |

The reservations inside the DTCM, against their peaks under Fast DDS and Cyclone DDS sessions:

| Item | Peak, `rtps_chatter` | Peak, `rclc_chatter` | Reserved |
|---|---|---|---|
| newlib heap (`ROSETTE_IMXRT_HEAP_BYTES`) | 2,728 B | 6,056 B | 8,192 B |
| main stack (`ROSETTE_IMXRT_STACK_BYTES`): the application, lwIP, and interrupts | 2,880 B | 3,312 B | 6,144 B |

With `-DROSETTE_OS=freertos` the application moves to a task, whose stack comes from a 32 KiB FreeRTOS heap in the
OCRAM (peak 11,296 B for `rtps_chatter`), and the main stack serves interrupts only (peak 1,624 B).

## The layout

Reallocate the FlexRAM banks at reset: **ITCM 0, DTCM 128 KiB (4 banks), OCRAM 128 KiB (4 banks)**.

| Region | Size | Holds | `rtps_chatter` |
|---|---|---|---|
| DTCM | 128 KiB | everything the linker places by default: `.data`, `.bss` (the network, RTPS, the application), the newlib heap, the MSP | about 87 of 128 KiB |
| OCRAM | 128 KiB | the sockets' receive rings; the FreeRTOS heap; large CPU-only pools when DTCM runs short | 20 of 128 KiB |

Why this layout:

- **The default section stays the right answer.** Rosette's statics, the application's, and the DMA buffers all
  land in fast, uncached, DMA-reachable RAM with no placement attributes in portable code and no per-library rules
  in the linker script.
- **No RAM sits idle.** The fuse default leaves 64 KiB of ITCM unused, a quarter of the part. Execute-in-place from
  flash through the I-cache is fast enough for a network node; when a hot path (an ISR, a checksum) wants ITCM, one
  bank can come back (ITCM 32, DTCM 128, OCRAM 96).
- **The OCRAM keeps a clear role** as the home of large CPU-only storage, where the D-cache hides its latency.

The reallocation's cost is a port-owned reset handler (`ports/chip/imxrt/flexram_reset_handler.S`). The boot ROM
applies the fuse layout and enters `Reset_Handler` with the stack pointer loaded from the vector table, which is the
top of the board's 128 KiB DTCM and so lies past the fuse layout's 64 KiB; the new layout must be in place before
the stack is used. The handler writes `IOMUXC_GPR17` (`FLEXRAM_BANK_CFG`, `0xAA55`: banks 0 to 3 OCRAM, 4 to 7 DTCM)
and sets `GPR16.FLEXRAM_BANK_CFG_SEL` using registers alone, the same two writes as the SDK's
`FLEXRAM_AllocateRam()` for the RT1021, then runs the SDK startup's sequence: VTOR and the MSP, `SystemInit()`,
the `.data` copy, and the `.bss` clear. The RT1021 sizes its TCM interfaces from the bank assignment, so it has no
`GPR14` TCM-size fields to write; the RT1062 does, which the Teensy 4 core's `ResetHandler()` writes. The SDK
defines its `Reset_Handler` weak, so the port's strong one replaces it only in a board that sets a layout. The
layout is a board parameter in `board.cmake` (`ROSETTE_IMXRT_FLEXRAM_ITCM_KIB`, `_DTCM_KIB`, `_OCRAM_KIB`), from
which `ports/chip/imxrt/flexram_layout.cmake` derives both the `GPR17` value and the linker `MEMORY` lengths, so the
two cannot disagree; a board that keeps the fuse default (the Teensy MicroMod) changes nothing.

`tools/imxrt_flexram_check.py` verifies the layout on the board: `GPR16` and `GPR17` read back as written, an
address-tagged pattern passes over all of the DTCM and OCRAM, and the word past the DTCM's end faults.

## References

- i.MX RT1020 Processor Reference Manual: system memory map; FlexRAM chapter; IOMUXC_GPR `GPR16`, `GPR17`.
- NXP AN12077, "Using the i.MX RT FlexRAM".
- MCUXpresso SDK `devices/MIMXRT1021/drivers/fsl_flexram_allocate.h` (`FLEXRAM_AllocateRam()`); bank size and count
  from `MIMXRT1021_features.h` (`FSL_FEATURE_FLEXRAM_INTERNAL_RAM_BANK_SIZE`, `..._TOTAL_BANK_NUMBERS`).
- Teensy 4 core, `cores/teensy4/startup.c` `ResetHandler()`: FlexRAM configured before the stack is used.
- CMake policy CMP0126 (`set(CACHE)` and a normal variable of the same name), which `cmake/rosette_rtps.cmake`
  sets so that a firmware's stated capacity wins over the cache default.
- `docs/design/imxrt_enet_lwip.md`: the ENET and its buffers, whose placement this layout keeps in DTCM.

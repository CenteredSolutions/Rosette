# Growable pools

Scope: how an `rmw_rosette` build sizes its discovery tables while it runs,
from a static minimum up to a budget, without moving any entry. Firmware keeps
its fixed tables, and no table calls `malloc` there. Hosts grow and shrink. An Arduino
library, which cannot easily pass per-sketch `-D` options, grows up to a budget
and never shrinks.

## The problem

Every discovery table is a static array sized in
`rmw_rosette/cmake/rmw_rosette_capacity.cmake`. That suits firmware: the
linker map shows the worst case, and nothing fails at runtime that did not fail
at boot. On a host it means guessing:

| Table | Host default | Setting | Fails when |
|---|---:|---|---|
| known and active participants | 128 | `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS`, `..._KNOWN_PARTICIPANTS` | the 129th process joins |
| remote endpoints, per direction | 512 | `RMW_ROSETTE_MAX_REMOTE_ENDPOINTS` | a large graph announces more |
| origins | 254 | participants + locator lists | a one-octet index caps them at 254 |
| locator lists | 126 | `RMW_ROSETTE_REMOTE_LOCATOR_LISTS` | more Fast DDS peers than lists |
| matched readers, writers | 1024 | `RMW_ROSETTE_MATCHED_READERS`, `..._WRITERS` | `/rosout` on a big graph |

Every entry is static storage whether the graph uses it or not; a known
participant alone is 72 octets on a Cortex-M0+. A laptop running
`ros2 topic list` on a 5-process graph pays for 128, and a plant with 300
processes is turned away at 128. Raising the defaults raises the idle cost of
every process and only moves the limit. No one number is right, because the
graph size is known only at runtime.

Full-capacity scans have the same flaw: `SpdpReader` walks all
`RTPS_MAX_KNOWN_PEERS` slots (`spdp.hpp`), so a larger static table also costs
CPU when it is empty. A table that grows walks only the blocks it has
allocated, which follow the largest graph it has seen.

## Goals

- A table starts with a static block and grows a block at a time to a budget.
- An entry another table refers to never moves, so its handle stays valid
  while it lives. Every other table stays dense, as the match table is.
- Firmware builds compile to today's fixed tables: one block of exactly the
  configured size, indexed directly, with no call to `malloc` and no change in
  RAM.
- Running out of memory or budget takes the path that table takes today when
  full (dropping, parking, displacement, or refusal, and a warning), not a new
  error path.
- Scans walk the blocks a table has allocated, not its budget.

## Handles

An entry is named by a handle: the block number in the high bits and the
slot in the low bits. A table that grows fixes a power-of-two block size at
compile time, so decoding is a shift and a mask:

```text
 uint16_t handle, block size 64 (kShift = 6)

  15                     6 5           0
 +-----------------------+-------------+
 |     block (0..1022)   | slot (0..63)|
 +-----------------------+-------------+

 entry = blocks_[handle >> kShift][handle & kMask]
 0xFFFF is "none"
```

`blocks_` is a fixed array of block pointers, the same storage under both
kinds of table below. `blocks_[0]` points at a
static array, so a table always holds its minimum without `malloc`. The other
pointers start null and are filled by `malloc` as the table grows.

A table of one block, as every firmware table is, keeps its configured size
exactly (96 known peers, not 128) and its handle is the plain index: there is
no decode, and the Cortex-M0+, which has no divide instruction, never needs
one.

The handle width follows the table's budget. A table whose budget is under 255
keeps a `uint8_t` handle (all-ones is "none"), as origins, locator lists and
active peers have today. A table whose budget is larger uses `uint16_t`. The
proxy pools already use a `uint16_t` `ProxyIndex`. On a host, raising the
participant budget past 254 widens the known-peer, origin and list handles to
16 bits. Firmware, at 8 active and 96 known peers, keeps one octet.

## Two kinds of table

The match table already keeps its records dense: when a pair is dropped, the
last live record moves into its slot (`EndpointMatchTable::drop_pair`), so a
scan visits `[0, live)` and nothing past it. That works because nothing holds
a match record's index; a record names its endpoints by GUID. Which kind a
table is depends on one question: does any other structure hold its handles?

| Table | Held by | Kind |
|---|---|---|
| Match records | nothing; looked up by GUID | moving |
| Remote endpoints | nothing; found by GUID (`find_remote`) | moving |
| Participants (active slots) | proxies, the SPDP active index | fixed |
| Origins | every remote endpoint (`RemoteEndpoint::origin`) | fixed |
| Locator lists | origins (`RemoteOrigin::list`), proxies | fixed |
| Reader and writer proxies | local endpoints (`ProxyIndex`) | fixed |

Moving a fixed entry would leave every holder pointing at the wrong one, so a
fixed table leaves holes where entries were released, and its scans skip them.

### Moving tables

Live entries are `[0, count)`. Release moves the last live entry into the
freed slot, as `drop_pair` does. A scan therefore runs from `count - 1` down to
0: the entry moved into a released slot came from above it and was visited
already.
Allocation takes slot `count`, so a moving table needs no free list, and it
never has a hole, so its blocks drain from the top on their own.

- **Grow:** when `count` reaches the end of the top block, `malloc` the next
  block.
- **Free (hosts):** when `count` falls a whole block below the top block,
  that block is empty and becomes the spare; a block above the spare is freed.

### Fixed tables

Entries stay at their handles. Each entry carries the `alive` flag it has
today, and each block counts its live entries. Release clears the flag and
decrements the count; nothing moves, so a visitor may release the entry it is
visiting and the scan goes on to the next slot.

```text
 scan:   for each allocated block b:
             for each slot s in b:
                 if (entry(b, s).alive) visit(entry(b, s))
```

A scan skips empty slots, as the plain arrays do today, at the same cost per
slot. An index of the live entries (a sparse set, Briggs and Torczon 1993)
would let a scan visit only those, at 2 octets per entry. On the
W5100S-EVB-Pico2 with 96 known peers it saved at most 0.12 percentage points
of CPU and about 3% of a receive pass's time (686 to 674 µs) under a
90-participant graph, left the longest passes unchanged, and made a lookup
among 3 peers slower (190 to 415 cycles), so fixed tables keep the flag.

Allocation takes a free slot from the lowest-numbered block that has one. Packing
entries low lets the high blocks drain, the rule the slab allocator follows
when it prefers partial slabs (Bonwick 1994). Allocations are discovery
events, a few per second at most, so walking the per-block live counts (at
most `kMaxBlocks`, tens on a host) costs nothing that matters. A fixed block
is freed only when its live count is zero, so no live handle ever points at
freed memory. Block 0 is never freed.

The proxy pools are fixed tables of their own kind: they already thread a
free list through each proxy's 16-bit link (`shared_proxy_pools.md`), so
allocation pops that list rather than scanning for the lowest free slot, and
a grown block's proxies go on the list ahead of any free ones. The links are
one array of the whole budget, outside the blocks: walking a list is a chain
of link loads, each index read from the link before it, and a link reached
through a block table makes that chain twice as long. Only the proxies grow
in blocks, and finding one through its block is off the chain. Endpoint
floors are reserved when the pool is built and when an endpoint asks for a
larger one, and `reserve()` grows the pool, within its budget, until the
floor fits. A reserved proxy lives in a block that is not freed while the
reservation holds, so a floor stays guaranteed. An endpoint above its floor
that finds every free proxy promised grows the pool in `bind()`.

Growth in the proxy pools is compiled in only where a build sets a block
size smaller than the budget (`RTPS_READER_PROXY_POOL_BLOCK`,
`RTPS_WRITER_PROXY_POOL_BLOCK`, or `RTPS_PROXY_POOLS_GROW` directly). A writer
walks its reader proxies on every heartbeat and every send, so on firmware
each proxy lookup stays a plain array index: a one-block pool that still
decodes `(block << shift) | slot` cost +144 B of bss and +0.05 ms at p25
and p50 of the RP2040 board's service round trip in every run, which the
plain index recovers.

### When the table is full

1. If the table is under budget, `malloc` one block and take a slot.
2. Otherwise, or if `malloc` returns null, report the table full. Each caller
   takes the path it takes today when that table is full:

| Table | When it cannot grow |
|---|---|
| Known participants | `SpdpReader::on_data()` drops the announcement with a warning; the peer is admitted from a later announcement once a lease expiry frees a record |
| Active participants | the two-tier table parks an idle peer or displaces one (`two_tier_peer_table.md`) |
| Remote endpoints | an endpoint that matches a local one displaces one that matches none |
| Origins, locator lists | an endpoint that completes a match evicts an origin whose endpoints match nothing (`evict_unmatched_origin`); any other endpoint is not stored |
| Proxy pools | the pair is refused and waits for a proxy (`shared_proxy_pools.md`) |

Parking keeps a peer's known record, so it cannot make room in the
known-participant table; that table has only the drop.

### The spare block (hosts)

Both kinds keep one empty block as a spare, so a peer that leaves and rejoins
across a block boundary does not `malloc` and `free` each time. A second empty
block is freed.

```mermaid
stateDiagram-v2
    [*] --> Unallocated
    Unallocated --> Live: no free slot, under budget, malloc succeeds
    Live --> Empty: last entry released
    Empty --> Live: allocation from this block
    Empty --> Unallocated: another empty block is already the spare (hosts only)
```

Arduino and other grow-only builds never take the last transition: on a small
heap, freeing and re-allocating blocks of mixed sizes fragments the heap until
a later grow fails.

## Scans

A moving table walks its `count` entries. A fixed table walks the slots of
its allocated blocks and skips the empty ones. Loops of the form
`for (i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i)` become a range over the table, so
on a host a 5-peer graph walks one block, not 128 slots.

Each block's scan indexes from the block's base pointer held in a local. At
`-Os` on a Cortex-M0+ a one-block table then compiles to the same loop as a
plain array, 8 cycles per empty slot, and a grown table costs 10.

## Threads

Growth and freeing run in the protocol pass that inserts or releases the
entry, under the participant lock that already guards the table. That pass is
`ParticipantDriver::pump_locked()`, which parses received datagrams
synchronously (`parse_received()`, then `SpdpReader::on_data()` and the SEDP
readers), and any thread holding the lock may run it: the pump thread, or an
application thread waiting in `ParticipantDriver::spin_until()` or
`ParticipantPump::wait_until()`. So a table grows during receive processing,
on whichever thread drives it. Interrupt handlers and socket-notification
callbacks only signal the pump and never allocate.

A block pointer is written only after its block is initialized, so a reader
under the lock never sees a half-filled block. The allocator must be safe
against other threads' `malloc` calls; newlib on the RP2040 SDK takes
`malloc_mutex`, and glibc is thread-safe.

A pointer into a moving table is valid only until the next release, which
may move another entry into its slot. The match table already follows this
rule; code that holds a remote endpoint across a release looks it up again by
GUID.

## Build modes

| Build | Blocks | Grows | Frees | `malloc` |
|---|---:|---|---|---|
| Firmware (`rmw_rosette_firmware.cmake`) | 1 | no | no | never called by a table |
| Arduino library | 1 static + up to budget | yes | no | at grow only |
| POSIX host | 1 static + up to budget | yes | yes, past one spare | at grow and free |

With one block, `kMaxBlocks == 1`, and the handle decode and growth branch
fold away at compile time. `malloc` itself is already linked into firmware
images (the Pico SDK's `pico_malloc`, and rcl allocates through it), so the
check is that a one-block table's code references no allocator, not that the
image has none.

A table is described by two numbers. They map onto Fast DDS's allocation limits
(`ResourceLimitedContainerConfig`: initial, maximum, increment), with the
increment fixed to the initial size so every block decodes the same way:

| Number | RTPS macro | Meaning |
|---|---|---|
| block | `RTPS_<TABLE>_BLOCK` | the static block; also the size of each grown block, so it must be a power of two when the budget exceeds it |
| budget | `RTPS_MAX_<TABLE>`, `RTPS_*_PROXY_POOL` | most entries the table may hold; for a fixed table, a whole number of blocks |

`rmw_rosette` sets neither by hand. `RMW_ROSETTE_GROW_TABLES`, on for POSIX
hosts and off elsewhere, picks the profile, the `RMW_ROSETTE_*` limits set the
budgets, and `rmw_rosette_capacity.cmake` derives the blocks:

| Table | Host block | Other block |
|---|---|---|
| known and active participants, locator lists | 32 | 4 |
| origins | 64 | 8 |
| remote endpoints, per direction | 64 | 16 |
| proxy pools | the power of two that holds every endpoint's floor | the same |
| match records | the power of two that holds both static proxy blocks and the waiting matches | the same |

A budget within one block is a static table of exactly that size. A larger one
rounds up to whole blocks, so a build gets at least the limit it asked for, and
a block doubles until 256 of them reach the budget.

A fixed table allocates from any free slot of an allocated block, so a
partial last block would hand out slots past the budget. A moving table
counts its entries and stops at the budget, so its last block may be partly
used: `rmw_rosette`'s computed firmware budgets, 74 remote writers and 75
remote readers on a W5100S-EVB-Pico, are multiples of no power of two above
2. Firmware sets the budget equal to the static size, which may then be any
count.

## Which tables

| Table | Entry | First | Why |
|---|---:|---|---|
| Known and active participants | SPDP record | yes | the 129th process is turned away today |
| Remote endpoints | SEDP record | yes | grows with nodes per process |
| Match records | 36 B | yes | one per proxy, so the second largest table on a host |
| Builtin SEDP proxies | 80 B, 72 B | yes | one in each of four endpoints per active participant |
| Origins and locator lists | 16 B, 52 B | yes | one per participant, and one more per Fast DDS peer |
| Reader and writer proxy pools | 80 B, 64 B | yes | `/rosout` matches every node |
| Fragment assembly, held changes | | later | bounded by the buffer pool, not the graph |
| Local endpoints, nodes | | no | set by the application, known at build |
| Buffer pool | | no | hosts already store large samples on the heap |

## Per-endpoint match limits

Widening a table's handles is not enough on its own: the per-endpoint counts
in `ProxyList` (`count`, `floor`, `cap`) are one octet, and the
`ros_discovery_info` reader and writer set both `floor` and `cap` to the
static `RTPS_MAX_PEERS`. At 300 participants those endpoints need a cap above
255 and a floor the static proxy block cannot reserve. So:

- `ProxyList`'s count, floor and cap take the active-participant handle's
  width: one octet while that budget is under 255, two above it.
- The `ros_discovery_info` endpoints take a floor of the active-participant
  table's static block and a cap of its budget. The floor stays a guaranteed
  reservation in the proxy pool's static block, as today. Matches above it
  bind from grown proxy blocks, and when the pool cannot grow they wait like
  any other refused pair; `ros2 node list` then lists those peers late, not
  never.
- On firmware the static block is the budget, so floor equals cap and nothing
  changes.

## Firmware proof of concept

The fixed kind, `StableTable`, holds the known-participant table. Measured with `arm-none-eabi-size` on
`rclc_chatter` for the W5100S-EVB-Pico (RP2040, 96 known peers):

| Configuration | text | bss |
|---|---:|---:|
| One block (the firmware mode) | +16 | 0 |
| Static block of 32, budget 96 | +512 | −4,592 |

On an RP2040 + W5100S board running a 91-participant soak for 300 s, the
32-entry build grew two blocks within 10 s of the graph starting (heap
+4,624 octets: two 2,304-octet blocks and their allocator headers), logged
no table-full warning, and answered service probes as the fixed build did. At
full load growth only moves the table from `.bss` to the heap, which is why
firmware keeps one block: a board is still sized for its worst case.

The moving kind, `MovingTable`, holds the remote writer and reader tables.
On `rclc_chatter` for the W5100S-EVB-Pico:

| Configuration | text | bss |
|---|---:|---:|
| One block (the firmware mode) | +656 | +8 |
| Static blocks of 16, budgets 74 and 75 | +1,504 | −1,816 |

The text is two copies of the table code, since the writer and reader
tables have different budgets and so are different types. A scan visits only
live records, about a dozen on a typical board, where the fixed array walked
all 74 slots. On a W5100S-EVB-Pico2 running `led_files` against a
90-participant graph, the table's share of CPU fell from 0.73% to 0.58% and
its longest call from 378 to 352 µs, with `SetLed` round trips unchanged
(p50 1.51 against 1.54 ms, p99 8.4 against 8.6 ms, 0 timeouts in about 5,200
calls each). On an RP2040 + W5100S application board in a 90-participant
soak, a separate service probe measured p50 2.88 against 2.91 ms and p99 19.7
ms in both, over 11,600 calls each with no timeouts. With blocks of 16 on the
W5100S-EVB-Pico2, the graph's discovery took all eight blocks: 1,848 octets
left `.bss` and 2,112 went to the heap, which again leaves one block as the
firmware choice.

## Firmware and host profiles

The tables are the same code everywhere; only the block sizes differ. The
whole choice is one question, whether the graph's size is known when the
image is built, so a build sets `RMW_ROSETTE_GROW_TABLES` rather than tuning each
table:

| Profile | Blocks | Reason |
|---|---|---|
| Firmware | each block equals its budget | the linker map shows the worst case, and a table cannot fail after boot |
| Host | small blocks, budget of 320 participants | idle RAM follows the graph, and the 129th process is served |
| Arduino or other prebuilt library | small blocks, budget set by the library | a sketch cannot pass `-D` options, so the size can only be found at runtime |

Growing is a poor trade on firmware. Sizes of the RTPS core, built with the
settings `led_files` uses on a Pico 2 board, for both cores:

| Configuration | Participant, static | text, Cortex-M0+ | text, Cortex-M33 |
|---|---:|---:|---:|
| One block | 54,072 | 67,242 | 64,486 |
| Every table grows | 31,520 | 71,397 | 68,243 |

The 22.5 KB leaves `.bss`, but a board at its budget takes it back from the
heap with allocator headers added, and a board is sized for its budget. It
also pays the proxy decode on each lookup, described under "Fixed tables".

A host gains. One participant on a Raspberry Pi 5 (`-O2`), with every peer
active and matching one local writer and one local reader; medians of five
runs, without the `ros_discovery_info` endpoints:

| Peers | Budget | Tables | RSS | Last proxy found | Write to every reader |
|---:|---:|---|---:|---:|---:|
| 5 | 128 | fixed | 640 KB | 0.013 µs | 0.71 µs |
| 5 | 128 | grow | 400 KB | 0.016 µs | 0.72 µs |
| 120 | 128 | fixed | 656 KB | 0.35 µs | 13.6 µs |
| 120 | 128 | grow | 544 KB | 0.35 µs | 13.4 µs |
| 300 | 320 | fixed | 1,136 KB | 0.88 µs | 33.4 µs |
| 300 | 320 | grow | 784 KB | 0.88 µs | 34.3 µs |

A growing pool finds a proxy as fast as a fixed one, because its links are
one array and only the proxies sit in blocks; with links in the blocks too,
the last of 300 took 1.66 µs. A write costs at most 3% more, because building
and sending the messages dominates it. A larger budget costs an idle growing
context little: 394 KB static at 320 participants against 387 KB at 128.

In a whole process the gain is reach rather than memory. An `rclpy` node in the
Humble image, on a network of 300 Fast DDS participants that ignore each other,
with the default limits of each setting:

| Build | Nodes listed after 10 s | Peak RSS | CPU, 10 s run |
|---|---:|---:|---:|
| `RMW_ROSETTE_GROW_TABLES=ON` | 300 of 300 | 44.5 MB | 0.7 s |
| `RMW_ROSETTE_GROW_TABLES=OFF` | 128 of 300 | 45.1 MB | 0.6 s |
| `rmw_fastrtps_cpp` | 300 of 300 | 70.2 MB | 5.3 s |

Alone on the network both settings peak at 43.5 MB, since Python accounts for
nearly all of it.

## Not in this design

- **Linked lists of separately allocated entries.** Each 16-octet origin
  would carry 8 to 16 octets of allocator header, entries would scatter
  across the heap, and a handle would become a pointer, which doubles its
  size and cannot be checked against a bound.
- **`std::vector` growth.** Reallocation moves every entry, which breaks the
  pointers the match table and proxies hold, and doubling makes the peak
  twice the need.
- **Growing on firmware.** A board that boots with its tables allocated fails
  at boot or never; one that grows can fail on a production floor when the
  graph changes.

## Verification

- A table grows past its static block, and handles taken before the growth
  still name the same entries.
- Releasing every entry of a block frees it only when another empty block is
  already kept, and never frees block 0.
- After any sequence of inserts and releases, a scan visits each live entry
  exactly once, and a fixed entry's handle names it until it is released.
- Releasing the entry under a scan, from inside the visitor, in either kind of
  table, visits every other live entry exactly once: release A from
  `[A, B, C]` mid-scan, and B and C are each visited once.
- With `malloc` made to fail, each table takes its row of the table under
  "When the table is full": a new known participant is dropped with one
  warning and admitted after a lease expiry frees a record; a new active
  participant parks or displaces as the two-tier table does today.
- At the budget, each table refuses in the same way.
- A `ros_discovery_info` endpoint at a budget above 255 matches every active
  participant, keeping its static floor while the proxy pool cannot grow.
- A firmware build has one block per table of exactly the configured size,
  the same `.bss` as before, and no allocator reference from table code.
- The image smoke test lists every peer at 300 participants with an idle RSS
  below today's.

## References

- P. Briggs and L. Torczon, "An Efficient Representation for Sparse Sets",
  ACM LOPLAS 2(1-4), 1993 (the live index fixed tables leave out).
- J. Bonwick, "The Slab Allocator: An Object-Caching Kernel Memory
  Allocator", USENIX Summer 1994, §3 (slab layout, reclaiming empty slabs).
- eProsima Fast DDS, `RTPSParticipantAllocationAttributes` and
  `ResourceLimitedContainerConfig` (initial, maximum, increment).
- `docs/design/two_tier_peer_table.md`, the parking and displacement this
  design falls back on.
- `docs/design/shared_proxy_pools.md`, the proxy pools and their refusal path.

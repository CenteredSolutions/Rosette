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

| Table | Default | Setting | Fails when |
|---|---:|---|---|
| known and active participants | 32 | `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS`, `..._KNOWN_PARTICIPANTS` | the 33rd process joins |
| remote endpoints, per direction | 128 | `RMW_ROSETTE_MAX_REMOTE_ENDPOINTS` | a large graph announces more |
| origins | 32 | `RTPS_MAX_REMOTE_ORIGINS` (participants) | a one-octet index caps them at 254 |
| locator lists | 4 | `RTPS_MAX_REMOTE_LOCATOR_LISTS` | more than 4 Fast DDS peers |
| matched readers, writers | derived | `RMW_ROSETTE_MATCHED_READERS`, `..._WRITERS` | `/rosout` on a big graph |

Every entry is static storage whether the graph uses it or not; a known
participant alone is 72 octets on a Cortex-M0+. A laptop running
`ros2 topic list` on a 5-process graph pays for 32, and a plant with 300
processes is turned away at 32. Raising the defaults, as a container image's
host profile does (128 participants, 512 remote endpoints), raises the idle
cost of every container and still turns away the 129th process. Neither number
is right, because the graph size is known only at runtime.

Full-capacity scans have the same flaw: `SpdpReader` walks all
`RTPS_MAX_KNOWN_PEERS` slots (`spdp.hpp`), so a larger static table also costs
CPU when it is empty.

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
- Scans cost what is live, not what could be.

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

`blocks_` is a fixed array of block pointers. `blocks_[0]` points at a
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
fixed table gets its dense scans from a separate list instead.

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

Entries stay at their handles, and a free list threaded through each block
supplies new ones. Beside the entries, the table keeps a live list: a moving
table of handles, `[0, count)`. Each entry stores its position in that list,
so release is O(1):

```text
 release(h):   p = entry(h).pos
               live[p] = live[--count]       last handle fills the hole
               entry(live[p]).pos = p
               push h on its block's free list

 scan:         for (p = count; p-- > 0;) visit(entry(live[p]))
```

The scan runs downward for the same reason a moving table's does: when the
visitor releases `live[p]`, the handle moved into position `p` came from
`count - 1`, which the scan has passed. Every other live entry is still
visited once, with no result for the visitor to report.

This is the sparse-set layout (Briggs and Torczon 1993). It costs a handle in
the live list and a position in the entry: 2 octets per entry on a one-octet
table and 4 on a 16-bit one, which is 12% of a 16-octet origin.

Allocation takes a slot from the lowest-numbered block that has one. Packing
entries low lets the high blocks drain, the rule the slab allocator follows
when it prefers partial slabs (Bonwick 1994). Allocations are discovery
events, a few per second at most, so walking the per-block live counts (at
most `kMaxBlocks`, tens on a host) costs nothing that matters. A fixed block
is freed only when its live count is zero, so no live handle ever points at
freed memory. Block 0 is never freed.

### When the table is full

1. If the table is under budget, `malloc` one block and take a slot. A fixed
   table's live list grows with it, as a moving table.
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

Every scan is a dense walk of `count` entries: a moving table walks its
entries, and a fixed table walks its live list. Loops of the form
`for (i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i)` become a range over the table, so
a 5-peer graph visits 5 entries, not 128 slots.

On firmware the moving tables are dense for free. The live list of a fixed
table costs 2 octets per entry, 192 B for 96 known peers, and turns a 96-slot
SPDP scan into a walk of the peers present. Whether firmware takes that trade
is a measured choice on the board benches, not part of this design's goals.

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

Each table takes two settings. They map onto Fast DDS's allocation limits
(`ResourceLimitedContainerConfig`: initial, maximum, increment), with the
increment fixed to the initial size so every block decodes the same way:

| Setting | Meaning |
|---|---|
| `RMW_ROSETTE_<TABLE>` | the static block; also the size of each grown block, so it must be a power of two when the budget exceeds it |
| `RMW_ROSETTE_<TABLE>_BUDGET` | most entries the table may hold; a whole number of blocks, so the last block cannot hand out slots past it |

Firmware sets the budget equal to the static size, which may then be any
count. The capacity table in
`rmw_rosette_capacity.cmake` gains a budget column.

## Which tables

| Table | Entry | First | Why |
|---|---:|---|---|
| Known and active participants | SPDP record | yes | the 129th process is turned away today |
| Remote endpoints | SEDP record | yes | grows with nodes per process |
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

A prototype of the fixed kind, `StableTable`, holds the known-participant
table. Measured with `arm-none-eabi-size` on
`rclc_chatter` for the W5100S-EVB-Pico (RP2040, 96 known peers):

| Configuration | text | bss |
|---|---:|---:|
| One block (the firmware mode) | +40 | 0 |
| One block, live list | +384 | +192 |
| Static block of 32, budget 96 | +528 | −4,592 |
| Static block of 32, budget 96, live list | +848 | −4,464 |

On an RP2040 + W5100S board running a 91-participant soak for 300 s, the
32-entry build grew two blocks within 10 s of the graph starting (heap
+4,624 octets: two 2,304-octet blocks and their allocator headers), logged
no table-full warning, and answered service probes as the fixed build did. At
full load growth only moves the table from `.bss` to the heap, which is why
firmware keeps one block: a board is still sized for its worst case.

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
- Releasing the entry under a scan, in either kind of table, still visits
  every other live entry once.
- Releasing the entry under a scan, from inside the visitor, visits every
  other live entry exactly once: release A from `[A, B, C]` mid-scan, and B
  and C are each visited once.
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
  ACM LOPLAS 2(1-4), 1993 (dense list with a back index, O(1) insert and
  delete).
- J. Bonwick, "The Slab Allocator: An Object-Caching Kernel Memory
  Allocator", USENIX Summer 1994, §3 (slab layout, reclaiming empty slabs).
- eProsima Fast DDS, `RTPSParticipantAllocationAttributes` and
  `ResourceLimitedContainerConfig` (initial, maximum, increment).
- `docs/design/two_tier_peer_table.md`, the parking and displacement this
  design falls back on.
- `docs/design/shared_proxy_pools.md`, the proxy pools and their refusal path.

# Growable pools

Scope: how an `rmw_rosette` build sizes its discovery tables while it runs,
from a static minimum up to a budget, without moving any entry. Firmware keeps
its fixed tables and never calls `malloc`. Hosts grow and shrink. An Arduino
library, which cannot easily pass per-sketch `-D` options, grows up to a budget
and never shrinks.

## The problem

Every discovery table is a static array sized in
`rmw_rosette/cmake/rmw_rosette_capacity.cmake`. That suits firmware: the
linker map shows the worst case, and nothing fails at runtime that did not fail
at boot. On a host it means guessing:

| Host default | Count | Cost when idle | Fails when |
|---|---:|---:|---|
| remote participants | 128 | most of 0.8 MB of bss | the 129th process joins |
| remote endpoints | 512 | | a large graph announces more |
| origins, locator lists | 254, 126 | | a one-octet index caps them |
| matched readers + writers | 1024 | | `/rosout` on a big graph |

A laptop running `ros2 topic list` on a 5-process graph pays for 128, and a
plant with 300 processes is turned away at 128. Raising the defaults raises
the idle cost of every container. Neither number is right, because the graph
size is known only at runtime.

Full-capacity scans have the same flaw: `SpdpReader` walks all
`RTPS_MAX_KNOWN_PEERS` slots (`spdp.hpp`), so a larger static table also costs
CPU when it is empty.

## Goals

- A table starts with a static block and grows a block at a time to a budget.
- An entry never moves, so pointers and indices stay valid while it lives.
- Firmware builds compile to today's fixed tables: one block, no `malloc`
  linked, no change in RAM or flash.
- Running out of memory or budget takes the path a full table takes today
  (displacement, parking, refusal, and a warning), not a new error path.
- Scans cost what is live, not what could be.

## Handles

An entry is named by a handle: the block number in the high bits and the
slot in the low bits. Each table fixes a power-of-two block size at compile
time, so decoding is a shift and a mask:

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

The handle width follows the table's budget. A table whose budget is under 255
keeps a `uint8_t` handle (all-ones is "none"), as origins, locator lists and
active peers have today. A table whose budget is larger uses `uint16_t`. The
proxy pools already use a `uint16_t` `ProxyIndex`. On a host, raising the
participant budget past 254 widens the known-peer, origin and list handles to
16 bits. Firmware, at 8 active and 96 known peers, keeps one octet.

## Allocation

Each block keeps a live count and a free list threaded through its free slots.
Allocation takes a slot from the lowest-numbered block that has one. Keeping
entries packed low lets the high blocks drain, which is the rule the slab
allocator uses when it prefers partial slabs (Bonwick 1994). Allocations are
discovery events, a few per second at most, so a scan of the per-block live
counts (at most `kMaxBlocks`, tens on a host) costs nothing that matters.

When no block has a free slot:

1. If the table is under budget, `malloc` one block, add its slots to the
   free list, and take one.
2. Otherwise, or if `malloc` returns null, report the table full. The caller
   takes the path it takes today: the two-tier peer table parks or displaces
   a peer, the remote endpoint table displaces an entry, and a proxy pool
   refuses the pair and keeps it waiting. The first refusal logs one warning
   naming the budget setting.

## Freeing a block (hosts)

Only a block with no live entry is freed, so no live handle is ever left
pointing at freed memory. Block 0 is never freed. One empty block is kept as a
spare, so a peer that leaves and rejoins across a block boundary does not
`malloc` and `free` each time. A second empty block is freed.

```mermaid
stateDiagram-v2
    [*] --> Unallocated
    Unallocated --> Live: no free slot, under budget, malloc succeeds
    Live --> Empty: last entry released
    Empty --> Live: allocation from this block
    Empty --> Unallocated: another empty block is already the spare (hosts only)
```

Arduino and other grow-only builds never take the last transition: on a small
heap, freeing and re-allocating mixed block sizes fragments the heap until a
later grow fails.

## Scans

A scan walks the allocated blocks and, in each, the live slots. Loops of the
form `for (i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i)` become a range over the
table. On a host, a 5-peer graph scans one block of 64, not 128 slots. On
firmware, with one block, the loop is the one it is today.

## Threads

The receive path and any interrupt handler never allocate. Growth and freeing
run on the pump thread, in the same step that inserts or releases the entry,
under the lock that already guards the table's entries, so a reader under that
lock never sees a half-filled block pointer. A block pointer is written only
after its block is initialized.

## Build modes

| Build | Blocks | Grows | Frees | `malloc` |
|---|---:|---|---|---|
| Firmware (`rmw_rosette_firmware.cmake`) | 1 | no | no | not linked |
| Arduino library | 1 static + up to budget | yes | no | at grow only |
| POSIX host | 1 static + up to budget | yes | yes, past one spare | at grow and free |

With one block, `kMaxBlocks == 1`, and the handle decode and growth branch
fold away at compile time. A firmware image is checked by `nm` for `malloc`
as it is today.

Each table takes two settings. They map onto Fast DDS's allocation limits
(`ResourceLimitedContainerConfig`: initial, maximum, increment), with the
increment fixed to the initial size so every block decodes the same way:

| Setting | Meaning |
|---|---|
| `RMW_ROSETTE_<TABLE>` | the static block, rounded up to a power of two; also the size of each grown block |
| `RMW_ROSETTE_<TABLE>_BUDGET` | most entries the table may hold |

Firmware sets the budget equal to the static size. The capacity table in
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
- With `malloc` made to fail, a new participant takes the two-tier table's
  park or displacement path and one warning is logged.
- At the budget, the table refuses in the same way.
- A firmware build has one block per table, the same `.bss` as before, and no
  `malloc` symbol.
- The image smoke test lists every peer at 300 participants with an idle RSS
  below today's.

## References

- J. Bonwick, "The Slab Allocator: An Object-Caching Kernel Memory
  Allocator", USENIX Summer 1994, §3 (slab layout, reclaiming empty slabs).
- eProsima Fast DDS, `RTPSParticipantAllocationAttributes` and
  `ResourceLimitedContainerConfig` (initial, maximum, increment).
- `docs/design/two_tier_peer_table.md`, the parking and displacement this
  design falls back on.
- `docs/design/shared_proxy_pools.md`, the proxy pools and their refusal path.

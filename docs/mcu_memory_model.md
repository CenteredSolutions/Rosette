# Memory on a Microcontroller

How Rosette holds its objects, why it holds them that way, and which knobs
change how much RAM a firmware image needs. Every number here was measured on
the W5100S-EVB-Pico2 (RP2350, Cortex-M33, the default `-Os` Release build) with the example firmwares,
using the methods in [Measuring](#measuring).

## The rule: no heap in the stack

Rosette's RTPS core and `rmw_rosette` never call `malloc` or `new`. Every
object either lives in a fixed table inside its owner or comes from a fixed
pool, and every table and pool is sized at build time from a handful of
limits. The consequences are deliberate:

- **Failure moves to creation time.** Running out of room shows up as a
  `create_writer()` that returns null, or an `rmw_create_*()` that returns an
  error, when the firmware boots, not as fragmentation after a week in the
  field.
- **The RAM budget is visible in the linker map.** `arm-none-eabi-size`
  reports it, and `nm --size-sort` names each piece.
- **Steady state allocates nothing.** Publishing, receiving, discovery, and
  repair reuse the same blocks forever.

Two things outside Rosette do use the heap:

| Heap user | When | Measured |
| --- | --- | --- |
| `rcl` / `rclc` (stock C client libraries) | Initialization: context, node, entity handles, executor | `heap_in_use` steady at about 4 KB on `rclc_chatter`, unchanged across thousands of messages |
| Your messages | Whatever your message structs own | Zero if you give strings and sequences fixed buffers, as `rclc_chatter` does |

`rclc_chatter` prints `heap_in_use` (newlib `mallinfo().uordblks`) every five
seconds; a number that grows is a leak in application code.

## Where the RAM goes

Flash and static RAM (`.data` plus `.bss`) of the two example firmwares.
`rtps_chatter` declares its one writer and one reader; `rclc_chatter` is built
with the default firmware capacity:

| | `rtps_chatter` (RTPS core, direct) | `rclc_chatter` (rclc over `rmw_rosette`) |
| --- | ---: | ---: |
| Flash | 116,184 B | 188,296 B |
| Static RAM, receive path in flash | **54,512 B** | **106,368 B** |
| Static RAM, receive path in RAM (the RP2350 boards' default) | 71,872 B | 123,728 B |
| RTPS participant (all tables below) | 14,608 | 51,528 |
|   writer slots | 1 × 444 | 7 × 716 + 4 × 444 |
|   reader slots | 1 × 88 | 10 × 88 |
|   `ReaderProxy` / `WriterProxy` pools | 8 × 82 + 8 × 74 | 88 × 82 + 80 × 74 |
|   assembly pool | 6 × 144 | 6 × 144 |
|   `EndpointMatchTable` | 3,504 | 13,172 |
|   SEDP writer + reader | 2,032 + 3,272 | 3,872 + 3,272 |
|   SPDP reader (peer table) | 1,564 | 7,900 |
| Buffer pool (`rosette::rtps::g_buf_pool`) | 26,988 | 34,080 |
| Receive buffer (one datagram) | 1,472 | (inside the rmw context) |
| rmw entity pools (publishers, subscriptions, guard conditions, ...) | – | ~6 KB |
| USB stdio, Pico SDK, C library, board network | ~11 KB | ~13 KB |

The receive path in RAM is a choice of speed over 17 KB of RAM:
[Code in RAM](#code-in-ram-rosette_ram_code) measures both and says when to take
it.

Two observations drive most tuning:

1. **Declared capacity drives the participant.** Writer slots, both proxy
   pools, and the match records all scale with the number of local
   endpoints, and in `rclc_chatter` they are sized for the firmware defaults
   of 4 publishers, 4 subscriptions, 4 services, and 2 clients. The example
   uses one publisher and one subscription.
2. **The buffer pool is the largest single item**, and its small-block
   counts scale with the number of local endpoints.

Declaring what the firmware actually creates fixes both at once (see
[Worked example](#worked-example-rclc_chatter-sized-to-what-it-creates)).

## Object model

```
RTPSParticipant ─────────────────────────────── one per process / firmware
├── SpdpWriter, SpdpReader        participant discovery; SpdpReader holds the
│                                 peer table: RTPS_MAX_KNOWN_PEERS × PeerEntry
│                                 records, RTPS_MAX_PEERS active slots
├── SedpWriter, SedpReader        endpoint discovery (ordinary reliable
│                                 StatefulWriter/StatefulReader underneath)
├── EndpointMatchTable            local endpoints with full names; remote
│                                 endpoints as 16-byte records; match pairs
├── writer_storage_[RTPS_MAX_USER_WRITERS]   each slot holds one
│       SharedPoolStatefulWriter<Depth>
│         └── HistoryCache of Depth changes ────► BufRef into the pool
├── reader_storage_[RTPS_MAX_USER_READERS]   each slot holds one
│       SharedPoolStatefulReader (a FragmentAssembler view, no slots)
├── reader_proxies_   RTPS_READER_PROXY_POOL × ReaderProxy, bound by the
│                     user writers as remote readers match
├── writer_proxies_   RTPS_WRITER_PROXY_POOL × WriterProxy, bound by the
│                     user readers as remote writers match
└── assembly_slots_   RTPS_ASSEMBLY_SLOTS × AssemblySlot, each a fragmented
                      sample in reassembly ─► BufRef into the pool

rosette::rtps::g_buf_pool   five size classes of reference-counted blocks; every
                   payload in the system lives in one of these blocks

rmw_rosette        Pool<T, N> per entity kind (context, node, publisher,
                   subscription, service, client, guard condition, wait set);
                   each subscription/service/client owns a ChangeRing of
                   BufRefs waiting for rmw_take()
```

### Endpoints are placement-constructed into fixed slots

`RTPSParticipant::create_writer<Depth>()` placement-constructs a
`SharedPoolStatefulWriter<Depth>` into a free byte slot and returns a
`StatefulWriter*`; `delete_writer()` runs its destructor, which releases every
payload its history holds, and frees the slot. Readers work the same way with
`create_reader()` and `delete_reader()`. Nothing is ever allocated.

`SharedPoolStatefulWriter<D>` is a template only over *storage*: all writer
logic is compiled once in `src/rtps/stateful_writer.cpp` and works on the
history the storage hands it and the proxies it binds from the pool. A writer of depth 1 and one of
depth 8 differ in layout, never in code, so adding depths costs RAM, not
flash.

**Writer slots come in two sizes.** A deep slot is
`RTPS_PARTICIPANT_MAX_WRITER_BYTES` long, by default
`sizeof(SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>)` (716 B at the
default depth of 8), and holds a writer of any depth up to
`RTPS_DEEP_WRITER_DEPTH` (1 to 255; `RMW_ROSETTE_MAX_WRITER_DEPTH` in
`rmw_rosette`). `RTPS_SHALLOW_WRITER_DEPTH` is at most that, so a shallow slot
is never larger than a deep one. A shallow slot is `sizeof(SharedPoolStatefulWriter<RTPS_SHALLOW_WRITER_DEPTH>)`
long; `RTPS_MAX_SHALLOW_WRITERS` of the `RTPS_MAX_USER_WRITERS` slots are
shallow. The creator names the class (`WriterConfig::slotClass`): a shallow
writer takes only shallow slots and every other writer only deep ones. The
participant does not infer the class from a writer's depth, because a
shallow-depth writer in a shallow slot, or a shallow writer in a deep one,
would leave the other class short after endpoint churn. Each class is sized for
its own writers, so writers can be created and destroyed in any order while
each class stays within its count.

`rmw_rosette` gives each service reply writer a shallow slot. A reply writer
drops each reply once its client has it, so its history holds only the
replies in flight, `RMW_ROSETTE_REPLY_DEPTH` (4) of them, whatever the
service's QoS requests: a depth-4 reply writer takes 444 B where a deep slot
takes 716 B. Every other writer takes a deep slot, where a depth-1 writer
(240 B) still occupies 716 B.

### Per-match state lives in shared pools

A writer's `ReaderProxy`s, a reader's `WriterProxy`s, and a reader's partial
fragmented samples are not stored in the endpoint. They come from three
participant-wide pools, so RAM follows the matches the firmware has at once
rather than endpoints × the most matches any one endpoint could have:

- **Proxies.** Each endpoint slot has `RTPS_MIN_MATCHES_PER_ENDPOINT`
  proxies reserved from the start (its floor), and borrows unreserved ones up
  to its cap (`RTPS_MAX_MATCHED_READERS` / `_WRITERS`) as it matches. A match
  the pool or the cap refuses waits, up to `RTPS_MAX_WAITING_MATCHES` at once,
  and binds oldest first as proxies free; a pair turned away beyond that is
  found again from the stored endpoints once room frees.
- **Assembly slots.** A fragmented sample takes one slot and one pool block
  until its last fragment arrives. The default `RTPS_ASSEMBLY_SLOTS` is the
  number of blocks that can hold such a sample (the datagram and largest
  classes), because a slot without a block assembles nothing. A reader holds
  at most `RTPS_ASSEMBLY_SLOTS_PER_READER` (by default all but one) and
  replaces only its own partial samples, so a burst on one topic never
  discards another topic's.

The SEDP builtin endpoints keep private pools, so discovery never waits on
user traffic. The rules, and why they are what they are, are in
[`docs/design/shared_proxy_pools.md`](design/shared_proxy_pools.md).

### Per-object costs

Measured `sizeof` on Cortex-M (the RP2040 and RP2350 lay structures out
identically) at the firmware defaults:

| Object | Size | Scales with |
| --- | ---: | --- |
| `HistoryChange` (one history entry) | 68 B | writer depth |
| `ReaderProxy` (one matched remote reader) and its pool link | 80 + 2 B | `RTPS_READER_PROXY_POOL` |
| `WriterProxy` (one matched remote writer) and its pool link | 72 + 2 B | `RTPS_WRITER_PROXY_POOL` |
| `SharedPoolStatefulWriter<1>` / `<4>` / `<8>` | 240 / 444 / 716 B | depth × 68 + ~172 |
| Writer slot | 716 B | `RTPS_PARTICIPANT_MAX_WRITER_BYTES` |
| Reader slot (`SharedPoolStatefulReader`) | 88 B | `RTPS_MAX_USER_READERS` |
| `AssemblySlot` (one fragmented sample in reassembly) | 144 B | `RTPS_ASSEMBLY_SLOTS` |
| SEDP builtin reader (`BoundedStatefulReader<8>`: private proxies and 5 assembly slots) | 1,632 B | `RTPS_MAX_PEERS` |
| `PeerEntry` (one known remote participant: identity, lease, one locator) | 72 B | `RTPS_MAX_KNOWN_PEERS` |
| Active slot (`DiscoveredParticipant`: both ranked locator lists) | 120 B | `RTPS_MAX_PEERS` |
| Remote origin (GUID prefix + locator list index) | 16 B | `RTPS_MAX_REMOTE_ORIGINS` (16: peers + locator lists) |
| Remote locator list (endpoint locators other than its participant's defaults) | 52 B | `RTPS_MAX_REMOTE_LOCATOR_LISTS` (8, one per peer) |
| Remote endpoint record | 16 B | `RTPS_MAX_DISCOVERED_WRITERS` / `_READERS` |
| Local endpoint record (QoS and offsets into the shared name arena) | 32 B, plus its names | local endpoints |
| Match record (one writer-reader pair) | 36 B | `RTPS_MAX_MATCH_RECORDS`: one per pooled proxy plus `RTPS_MAX_WAITING_MATCHES` |
| `ChangeRing` (rmw take history), `PendingChange` 72 B each | 732 B | `RMW_ROSETTE_MAX_PENDING_CHANGES` (10) |
| Pool block header | 12 B | every pool block |

A writer's `ReaderProxy` records each reader's progress as sequence-number
bounds plus a 64-bit window of requested changes, not a row per history slot,
so its size does not grow with depth (DDSI-RTPS 2.5 §8.4.7 describes the
reader-proxy state; Rosette keeps it in this bounded form).

Neither proxy stores locators. Each keeps a pointer to the one locator it
sends to, inside the record that already holds it: the SPDP peer record for a
participant's locators, or a remote locator list for locators an endpoint
announced itself. The proxy therefore costs the same however many locators
its peer announced, and a peer that keeps its GUID and moves to a new address
is reached there as soon as its SPDP refresh updates the record.

### Remote endpoints are kept small, and displaced when full

A network can announce far more endpoints than a microcontroller can record.
`EndpointMatchTable` keeps each remote endpoint as a 16-byte record: its
EntityId, QoS, a 32-bit FNV-1a key of the topic name and one of the type name,
and an index into a shared 16-byte *origin*. All endpoints of one participant
share its origin: its GUID prefix, and no locators, because Fast DDS and
Rosette endpoints announce their participant's default locators and Cyclone DDS
endpoints announce none, so they are reached at the defaults the peer record
already keeps. Only an endpoint that announces other locators takes an origin
with one of `RTPS_MAX_REMOTE_LOCATOR_LISTS` locator lists, and when those are
all taken it is kept under the same rule as a full table, below. Names are
compared exactly while the announcement is in hand; later comparisons use the
keys, and a false match needs both 32-bit keys of two different endpoints to
collide.

When the remote table is full, an announcement that completes a match with a
local endpoint takes the slot of a record that is in no match; one that
completes none is dropped. A record in a match is never displaced. The table
therefore needs room only for the remote endpoints the firmware actually
matches, not for the whole graph. This works because only `rmw_wait()` (or
`ParticipantDriver::spin_until()`) runs the participant: a firmware that
creates all its entities before it first spins, as `rclc` applications do, is
matching against its full endpoint set from the first SEDP datagram.

### Payloads live once, in the buffer pool

A sample is serialized once, into one pool block, and sent from that block. A
received sample is copied once, from the receive buffer into a block, and
handed along by reference from then on:

```
rcl_publish ─► serialize into a pool block ─► writer history (BufRef)
            ─► DATA, or DATA_FRAG pieces of the same block ─► wire

wire ─► receive buffer (one datagram) ─► DATA payload copied into a block,
                                         or DATA_FRAG pieces assembled into one
     ─► reader callback ─► ChangeRing keeps the BufRef ─► rmw_take deserializes
```

Blocks are reference-counted (`BufRef`), so the writer history, an in-flight
send, and a subscription's `ChangeRing` can share one block; it returns to the
pool when the last reference is released. The pool has five size classes;
`buf_alloc(n)` takes the smallest class that fits, and when that class is
empty it tries larger ones, **except the largest**. The largest class exists
only for samples bigger than one datagram, so small traffic draining the
small classes cannot starve large samples.

A sample is always stored contiguously in one block (fragmented only on the
wire). This keeps serialization, repair, and reassembly simple: every
operation sees one span of octets, never a chain.

Who holds blocks at any moment:

| Holder | Blocks held | Released when |
| --- | --- | --- |
| Writer history | up to depth samples per writer | every matched reliable reader acknowledges, or depth is exceeded |
| SEDP writers | one announcement per local endpoint, plus one disposal | the endpoint is deleted |
| Fragment reassembly | one per sample being reassembled, at most `RTPS_ASSEMBLY_SLOTS` | the last fragment arrives, the reader replaces the sample with a newer one, or the writer is unmatched |
| `ChangeRing` (rmw) | up to the entity's KEEP_LAST depth | `rmw_take()`, or replaced by a newer sample |
| Message builder | one while a datagram is built | the datagram is sent |
| Changes held for in-order delivery | up to `RTPS_HELD_CHANGES` (8) shared by the user readers, a reader at most `RTPS_HELD_CHANGES_PER_READER` (4); 2 more for each SEDP reader; none while nothing is lost | the lost change before them is repaired, or a GAP or HEARTBEAT gives it up; a change that closes a gap in an exhausted pool takes a held change's block |

A subscription that is not taken keeps up to its depth of samples pinned. A
firmware that subscribes to large messages with depth 10 needs room for ten
of them.

Held changes appear only under loss, so a pool sized from a lossless run
can run short on a lossy network. A reader never holds a change if that
would leave no block for its ACKNACK (`MultiBufPool::can_alloc()`), so held
changes cannot stop it from requesting the change that releases them; they
can still crowd out other senders, such as a writer building a datagram.

### Concurrency

One mutex guards the participant and everything its callbacks touch
(`ParticipantDriver::mutex()`); RTPS objects take no locks of their own. The
buffer pool has its own mutex so any thread or core can allocate and release.
Interrupt handlers must not allocate or release blocks; the WIZnet INT pin
only signals the driver's wake event.

## What happens when a limit is reached

| Limit reached | Behavior |
| --- | --- |
| Writer or reader slot table full | `create_writer()`/`create_reader()` return null; `rmw_create_*()` returns null with an error message |
| rmw entity pool full | `rmw_create_*()` returns null; the error message names the exhausted pool |
| Topic or type name longer than `RTPS_MAX_TOPIC_NAME_LEN - 1` | local endpoint refused; remote endpoint ignored, never matched by a truncated prefix |
| Serialized sample larger than the largest class | publish fails; a received one is marked LOST on its first fragment |
| Buffer pool exhausted | publish returns an error; a received DATA is not recorded, so a reliable writer repairs it later |
| `ChangeRing` full | the oldest unread sample is released (KEEP_LAST semantics) |
| Remote endpoint table full | displacement rule above; an unmatched announcement is dropped |
| Proxy pool empty, or an endpoint at its cap | the match waits (it still counts as matched for discovery but not in `rmw_*_count_matched_*`) and binds oldest first when a proxy frees (`endpoint match waits for a proxy`) |
| `RTPS_MAX_WAITING_MATCHES` matches waiting | a further match is not recorded (`waiting matches full`); once a match dissolves or a waiter binds, the next `tick()` rescans the stored endpoints and finds it again |
| Assembly pool full, and the reader holds no slot | the fragmented sample is refused; a reliable writer repairs it once a slot frees |
| Peer table full | a new participant is dropped (logged as `peer table full`) until an entry frees by lease expiry or disposal |

## Knobs

### rmw_rosette firmware (`rclc` applications)

Set these as CMake cache variables (`-D` on the command line, or `set(... CACHE
...)` before Rosette is added). `rmw_rosette/cmake/rmw_rosette_capacity.cmake`
derives every RTPS table and pool size from them, and
`rmw_rosette/include/rmw_rosette/capacity.hpp` `static_assert`s the
relationships, so an inconsistent set fails to compile.

The cost per unit of the entity counts is the growth in static RAM (`.data`
plus `.bss`) when one is added to the worked example's declared `rclc_chatter`
(1 publisher, 1 subscription) on the RP2350, plus the 992 B handle of a service
or client, which that firmware does not link. It includes the entity's share of
the proxy pools and match records at the default cap of 8, and the small pool
blocks and local endpoint record that follow the larger of the writer and reader
counts, which is why a publisher costs more than a subscription there.

| Knob | Firmware default | What it sizes | Cost per unit |
| --- | ---: | --- | --- |
| `RMW_ROSETTE_MAX_PUBLISHERS` | 4 | writer slot, 8 reader proxies, local endpoint and match records, SEDP history, publisher handle | 2,556 B |
| `RMW_ROSETTE_MAX_SUBSCRIPTIONS` | 4 | reader slot, 8 writer proxies, match records, subscription handle with its `ChangeRing` | 2,160 B |
| `RMW_ROSETTE_MAX_SERVICES` | 4 | one reply writer in a shallow slot **and** one reader, with their proxies, records, and handle | 4,252 B |
| `RMW_ROSETTE_MAX_CLIENTS` | 2 | one writer and one reader, with their proxies, records, and handle | 4,532 B |
| `RMW_ROSETTE_MAX_NODES` | 1 | node pool; multiplies the per-node entities below | |
| `RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE` | 0 | 6 for `rclc_parameter_server`, 0 without | 6 services per node (≈ 26 KB) |
| `RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE` | 0 | `/rosout`, `/parameter_events` | 0 when rcl logging is off, as in the firmware C stack |
| `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS` | 8 | active peers: active slot, SEDP reader and writer proxies, remote origins | ≈ 700 B |
| `RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS` | 96 | known-peer records, active or parked (`PeerEntry`) | 72 B |
| `RMW_ROSETTE_MAX_REMOTE_ENDPOINTS` | 64 | remote writer and reader records | 32 B (16 B in each table) |
| `RMW_ROSETTE_MAX_MATCHED_ENDPOINTS` | 8 | cap: the most remote readers one writer serves, or remote writers one reader hears; sizes the proxy pools when they are left empty | through the pools |
| `RMW_ROSETTE_MATCHED_READERS` | empty: (writers − 1) × cap + remote participants | the `ReaderProxy` pool, shared by every writer | 82 B, plus a 36 B match record |
| `RMW_ROSETTE_MATCHED_WRITERS` | empty: readers × cap | the `WriterProxy` pool, shared by every reader | 74 B, plus a 36 B match record |
| `RMW_ROSETTE_MIN_MATCHED_ENDPOINTS` | 1 | floor: proxies reserved for every endpoint slot, so its first matches never wait | raises the pools' minimum size |
| `RMW_ROSETTE_MATCH_WAITERS` | 8 (`MAX_MATCHED_ENDPOINTS`) | matches waiting for a proxy at once, oldest bound first | 36 B (one match record) |
| `RMW_ROSETTE_ASSEMBLY_SLOTS` | empty: the datagram and large block counts (6) | fragmented samples in reassembly at once, across all readers | 144 B |
| `RMW_ROSETTE_MAX_WRITER_DEPTH` | 8 | deepest KEEP_LAST history a publisher keeps (1 to 255); deeper requests and KEEP_ALL run at this depth; sizes the deep writer slots | 68 B per history slot per deep writer |
| `RMW_ROSETTE_REPLY_DEPTH` | 4 | replies each service holds until acknowledged (1 to `RMW_ROSETTE_MAX_WRITER_DEPTH`); a reply written while this many are unacknowledged displaces the oldest; sizes the shallow writer slots | 68 B per reply per service |
| `RMW_ROSETTE_HELD_CHANGES` | 8 | changes the reliable subscriptions, services, and clients together hold behind a lost one, so each writer's changes are delivered in order | 96 B per slot, plus the block each held change pins |
| `RMW_ROSETTE_READER_HELD_CHANGES` | 4 (host: `MAX_PENDING_CHANGES`) | most of those one reader holds, and how far past its next expected change it holds one; a reader hearing a KEEP_LAST writer that outpaces one change per round trip needs at least that writer's depth, or it refuses changes the writer evicts before repairing them | none |
| `RMW_ROSETTE_MAX_PENDING_CHANGES` | 10 | `ChangeRing` depth ceiling per subscription, service, and client | 72 B per entry per entity, plus the blocks unread entries pin |
| `RMW_ROSETTE_MAX_DATAGRAM_SIZE` | 1472 | receive buffer, datagram pool class, DATA_FRAG threshold | the datagram class × 4 blocks |
| `RMW_ROSETTE_MAX_SAMPLE_SIZE` | 4096 | largest pool class: the biggest message sent or received | × `RMW_ROSETTE_LARGE_BUFFERS` |
| `RMW_ROSETTE_LARGE_BUFFERS` | 2 | blocks of `MAX_SAMPLE_SIZE`: large samples in flight at once | `MAX_SAMPLE_SIZE` each |
| `RMW_ROSETTE_POOL_PROFILE` | `firmware` | pool layout: `firmware` sizes classes by role; `host` for many peers and deep histories | |

Each service and client is one RTPS writer plus one RTPS reader, and the
participant adds one writer of its own for `ros_discovery_info`, which is how
stock `ros2 node list` sees the firmware's node.

### RTPS core used directly (`rosette_rtps`, as in `rtps_chatter`)

`cmake/rosette_rtps.cmake` takes the same model as the rmw inputs, at the RTPS
level. The network-sized inputs come from the board or the command line:

| Knob | Default | What it sizes |
| --- | ---: | --- |
| `ROSETTE_RTPS_MAX_DATAGRAM_SIZE` | 1472 | receive buffer, datagram pool class |
| `ROSETTE_RTPS_MAX_SAMPLE_SIZE` | 4096 | largest pool class |
| `ROSETTE_RTPS_MAX_SAMPLE_BLOCKS` | 2 | count of the largest class |
| `ROSETTE_RTPS_MAX_PEERS` | 8 | peer table |
| `ROSETTE_RTPS_MAX_KNOWN_PEERS` | 8 | known participants, active or parked (72 octets each) |
| `ROSETTE_RTPS_MAX_REMOTE_ENDPOINTS` | 64 | remote writer and reader records |
| `ROSETTE_RTPS_MAX_MATCHED_ENDPOINTS` | 8 | per-endpoint match cap |
| `ROSETTE_RTPS_MATCHED_READERS` / `_WRITERS` | every endpoint at its cap | the shared proxy pools |
| `ROSETTE_RTPS_MATCH_WAITERS` | 8 | matches waiting for a proxy |
| `ROSETTE_RTPS_LOG_LEVEL` | 2 | log verbosity (flash, not RAM) |

The inputs the code decides are set by the firmware before the include, as
normal variables, since every slot is RAM whether it is used or not
(`examples/rtps_chatter/CMakeLists.txt` sets one writer, one reader, depth 4,
and 128 octets of names, which takes its participant from 24,424 octets to
14,608):

| Knob | Default | What it sizes |
| --- | ---: | --- |
| `ROSETTE_RTPS_MAX_WRITERS` | 4 | writer slots and local writer records |
| `ROSETTE_RTPS_MAX_READERS` | 4 | reader slots and local reader records |
| `ROSETTE_RTPS_MAX_WRITER_DEPTH` | 8 | every writer slot (the deepest `create_writer<D>()`) |
| `ROSETTE_RTPS_LOCAL_NAME_BYTES` | 128 per endpoint | the local name arena |

### WIZnet socket receive buffers

The WIZnet chip holds received datagrams in per-socket receive memory until
firmware reads them, and drops any that no longer fit. Every fragment of a
large sample arrives back to back, so the socket that carries RTPS user
traffic needs room for a whole sample; a DHCP or SNTP socket needs one
datagram. The driver therefore sizes the sockets unevenly. This memory is on
the chip, not in MCU RAM.

| Chip | Receive memory | Default layout (KiB per socket) |
| --- | ---: | --- |
| W5100S | 8 KiB, 4 sockets | 4 / 2 / 1 / 1 |
| W6100 | 16 KiB, 8 sockets | 8 / 2 / 1 / 1 / 1 / 1 / 1 / 1 |
| W6300 | 32 KiB, 8 sockets | 16 / 4 / 2 / 2 / 2 / 2 / 2 / 2 |

A plain `open()` takes the smallest free buffer. A socket that needs more asks
before `bind()` with `Socket::set_receive_buffer_size()` and moves to the
smallest buffer that holds the request, or the largest free one. The RTPS
user socket asks for the largest pool block plus an eighth for fragment
framing (`RTPS_USER_SOCKET_RECEIVE_BUFFER`, 4608 B with
`RMW_ROSETTE_MAX_SAMPLE_SIZE` 4096), the metatraffic socket for 2 KiB
(`RTPS_META_SOCKET_RECEIVE_BUFFER`), and the micro-ROS agent backend's XRCE
socket for a reliable-stream window (`ROSETTE_XRCE_SOCKET_RECEIVE_BUFFER`,
stream history × MTU). Transmit memory stays split evenly: a socket holds one
outgoing datagram at a time.

Set `ROSETTE_WIZNET_RX_LAYOUT_KIB` (for example `8;4;1;1;1;1;0;0`) to override
the layout; `boards/wiznet/wiznet_board_types.hpp` rejects at
compile time a size that is not 0 or a power of two, or a layout that exceeds
the chip's memory, and a socket given 0 KiB is never handed out. When the user
socket's buffer is smaller than a sample's fragments (the W5100S's 4 KiB against
a full 4096-octet sample), the reader
requests the dropped fragments with NACK_FRAG and the sample still arrives, one
writer heartbeat period later.

### Code in RAM (`ROSETTE_RAM_CODE`)

The RP2040 and RP2350 execute code in place from QSPI flash through a 16 KB
XIP cache, and an instruction fetch that misses the cache stalls for the flash
read. Moving a hot path into RAM removes those stalls and spends RAM that the
tables and pools above no longer have. `ROSETTE_RAM_CODE` lists the named groups
of code to move, from `cmake/rosette_ram_code.cmake`:

| Group | Code | RAM (RP2040, W5100S) |
| --- | --- | ---: |
| `os` | the FreeRTOS kernel's interrupt path, on the RP2040 and RP2350 kernel ports | 1.6 KB (2.7 KB dual-core) |
| `rtps_rx` | the participant driver's receive loop, message parsing, the stateful reader, sequence windows, held changes, reader proxies, and the buffer pool | 15.1 KB |
| `wiznet_rx` | the WIZnet driver's `recv_from()`, register and RX-ring reads, interrupt re-arm, and the ARP cache refresh a datagram makes | 2.9 KB |

The default is `os`; the RP2350 boards (`w5100s-evb-pico2`, `w6100-evb-pico2`,
`w6300-evb-pico2`) default to all three groups through
`ROSETTE_RAM_CODE_DEFAULT` in their `board.cmake`. Interrupt handlers that must
run while flash is being programmed are `ROSETTE_RAM_FUNCTION` in their source
and always run from RAM, whatever the list says. A chip that already runs from
RAM, a host build, and a `copy_to_ram` or `no_flash` image ignore the option.

Select `rtps_rx` and `wiznet_rx` together or not at all. Each run below is a
10-minute soak with 90 simulated DDS participants on the network (Fast DDS,
with participants leaving and joining), measured from a stock `rclpy` client;
the runs alternate the two images (ABBA).

| Board, firmware | Calls (p50) | Receive path in flash | Receive path in RAM | RAM |
| --- | --- | ---: | ---: | ---: |
| W5100S-EVB-Pico2 (RP2350, bare metal), `examples/led_files` | `SetLed` | 1.49, 1.51 ms | 1.17, 1.14 ms | +17.4 KB |
| | `GetFile` (16 B) | 4.12, 4.13 ms | 3.58, 3.62 ms | |
| | `ListFiles` | 3.00, 3.01 ms | 2.54, 2.53 ms | |
| RP2040 + W5100S (FreeRTOS, one core), a service firmware | six steady services | 4.73 to 5.02 ms (six runs) | 4.17, 4.37 ms | +18 KB |

On the RP2350 every call is 13 to 23 percent faster, `SetLed`'s p99 drops from
about 10.8 to 8.2 ms, and the board answered 11 percent more calls in the same
time. On the RP2040 either receive group alone measured the same as `os`: the
loop's code and the kernel code it calls together overflow the XIP cache, and
only moving all of it stops the evictions. The RP2040's p99 did not change; on
that bench it is set by the host.

- **RP2350**: the boards' default. 17 KB of 520 KB costs little.
- **RP2040**: 18 KB of 264 KB comes out of the participant's tables and buffer
  pools. Select `os;rtps_rx;wiznet_rx` where service latency matters more than
  capacity.

Set it in the firmware's `rosette_config.cmake`
([configuration.md](configuration.md)) or on the configure line. A board sets
`ROSETTE_RAM_CODE_DEFAULT` instead, so that either still wins:

```cmake
set(ROSETTE_RAM_CODE os rtps_rx wiznet_rx)
```

```sh
cmake -S . -B build -DROSETTE_BOARD=w5100s-evb-pico2 "-DROSETTE_RAM_CODE=os;rtps_rx;wiznet_rx"
```

The rp2 chip port links each image with a rewritten linker script,
`<target>_ram_placement.ld` in the target's build directory, whose first lines
name the groups it placed; a name the build does not register (a typo, or
`os` on a bare-metal board) is skipped. `arm-none-eabi-nm` then shows the moved
functions at `0x2000xxxx`, and `arm-none-eabi-size -A` shows `.data` grown by
the group's cost. [PORTING.md](../PORTING.md) describes how a port or library
registers a group of its own.

### Low-level macros

Both paths end in these preprocessor definitions, which the headers read. Set
them through the CMake modules above rather than by hand: the participant's
tables are laid out in headers that application code includes too, so every
translation unit must see the same values (the one-definition rule).

| Macro | Header | Notes |
| --- | --- | --- |
| `RTPS_MAX_USER_WRITERS`, `RTPS_MAX_USER_READERS` | `participant.hpp` | slot counts |
| `RTPS_DEEP_WRITER_DEPTH` | `participant.hpp` | deepest history any writer keeps (1 to 255), which deep writer slots are sized for; `rmw_rosette` sets it to `RMW_ROSETTE_MAX_WRITER_DEPTH` |
| `RTPS_MAX_SHALLOW_WRITERS`, `RTPS_SHALLOW_WRITER_DEPTH` | `participant.hpp` | shallow writer slots, out of `RTPS_MAX_USER_WRITERS`, and the deepest history one holds (at most `RTPS_DEEP_WRITER_DEPTH`); `rmw_rosette` sets one per service at `RMW_ROSETTE_REPLY_DEPTH` |
| `RTPS_PARTICIPANT_MAX_WRITER_BYTES` | `participant.hpp` | deep slot size; lowering it below `StatefulWriterStorage<8, R>` saves ~480 B per slot but makes `create_writer<8>()` fail to compile, and `rmw_rosette` instantiates depths 1, 4, and 8 (`kSupportedWriterDepths` in `qos.hpp`) |
| `RTPS_MAX_MATCHED_READERS`, `RTPS_MAX_MATCHED_WRITERS` | `stateful_writer.hpp`, `types.hpp` | cap: proxies per endpoint |
| `RTPS_READER_PROXY_POOL`, `RTPS_WRITER_PROXY_POOL`, `RTPS_MIN_MATCHES_PER_ENDPOINT` | `participant.hpp`, `proxy_pool.hpp` | shared proxy pools and the floor reserved per endpoint slot; a `static_assert` proves the pools hold every floor |
| `RTPS_MAX_WAITING_MATCHES` | `endpoint_match_table.hpp` | matches waiting for a proxy; `RTPS_MAX_MATCH_RECORDS` must cover both pools plus these |
| `RTPS_ASSEMBLY_SLOTS`, `RTPS_ASSEMBLY_SLOTS_PER_READER` | `fragment_assembler.hpp` | shared reassembly slots (default: datagram and largest class block counts) and the most one reader holds (default: all but one) |
| `RTPS_MAX_PEERS`, `RTPS_MAX_PEER_LOCATORS` | `types.hpp`, `spdp.hpp` | peer table |
| `RTPS_MAX_DISCOVERED_WRITERS/_READERS`, `RTPS_MAX_REMOTE_ORIGINS`, `RTPS_MAX_REMOTE_LOCATOR_LISTS`, `RTPS_MAX_MATCH_RECORDS` | `endpoint_match_table.hpp` | remote records, endpoint locator lists, and match pairs |
| `RTPS_MAX_TOPIC_NAME_LEN` | `endpoint_match_table.hpp` | 128; ROS 2 service topics embed the node name, so shorter limits refuse real names |
| `RTPS_POOL_CLASS<n>_SIZE/_COUNT` | `buf_pool.hpp` | buffer pool layout |

## Worked example: `rclc_chatter` sized to what it creates

`rclc_chatter` creates one publisher, one subscription, and one timer. Telling
the build so:

```bash
cmake -S . -B build-hw/pico2-lean -DROSETTE_BOARD=w5100s-evb-pico2 \
      -DROSETTE_ROS2_C_STACK_DIR=<micro-ROS workspace>/firmware/mcu_ws/install \
      -DRMW_ROSETTE_MAX_PUBLISHERS=1 -DRMW_ROSETTE_MAX_SUBSCRIPTIONS=1 \
      -DRMW_ROSETTE_MAX_SERVICES=0 -DRMW_ROSETTE_MAX_CLIENTS=0
cmake --build build-hw/pico2-lean --target rclc_chatter
```

| | Default capacity | Declared capacity | Saved |
| --- | ---: | ---: | ---: |
| Static RAM, receive path in flash | 106,368 B | **72,020 B** | 34,348 B |
| Static RAM, receive path in RAM | 123,728 B | 89,380 B | 34,348 B |
| rmw context (participant, transport, rx buffer) | 53,712 | 25,496 | 28,216 |
| buffer pool | 34,080 | 31,668 | 2,412 |
| subscription + publisher pools | 4,976 | 1,256 | 3,720 |
| Flash | 188,296 | 184,768 | 3,528 |

The participant now has two writer slots (the publisher and
`ros_discovery_info`), one reader slot, and proxy pools sized for them (16
reader proxies, 8 writer proxies). The SPDP peer table, 7.9 KB for 96 known
participants, is the largest part left; it is sized by the network, not the
firmware. Nothing about the protocol changed.

## Sizing a new firmware

1. **Count local entities.** Publishers, subscriptions, services, clients per
   node, plus what the client library adds (parameter services if you start
   `rclc_parameter_server`; `/rosout` if rcl logging is on). Set the
   `RMW_ROSETTE_MAX_*` limits to exactly those counts.
2. **Count the network.** `RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS` must cover
   every ROS 2 process on the domain (each process is one participant; a peer
   beyond it is ignored). `RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS` is how many of
   them exchange endpoint discovery at once: the peers the firmware has a
   match with, plus a few slots through which the rest of the network rotates
   (a settled peer with no match is parked to make room; see
   `src/rtps/participant_peer_tiers.cpp`). More rotating slots let a large
   network find the firmware's matches sooner after power-up.
   `RMW_ROSETTE_MAX_REMOTE_ENDPOINTS` needs to cover only the remote endpoints
   your endpoints match, thanks to displacement; more lets
   `rmw_count_publishers()` see more of the graph.
3. **Match fan-out.** `RMW_ROSETTE_MAX_MATCHED_ENDPOINTS` is the most remote
   readers any one of your writers serves, or remote writers any one of your
   readers hears. Left alone, the proxy pools hold every endpoint at that cap
   at once, which serves every match but pays for the worst case. To pay for
   the matches you have, list the endpoints that need more than one match at
   once (a status topic many nodes read, a service several clients call) and
   set `RMW_ROSETTE_MATCHED_READERS` to one floor per writer, plus one per
   active peer for `ros_discovery_info`, plus those endpoints' extra; likewise
   `RMW_ROSETTE_MATCHED_WRITERS` for readers. A match beyond the pool waits
   and is served when another leaves; the build rejects a pool smaller than
   its floors.
4. **Fragmented samples.** `RMW_ROSETTE_ASSEMBLY_SLOTS` defaults to the blocks
   that can hold a large sample, which is the most that can ever reassemble
   at once; it need not be set unless you want fewer.
5. **Largest message.** `RMW_ROSETTE_MAX_SAMPLE_SIZE` is the largest
   serialized message in either direction (CDR size, including the 4-octet
   encapsulation header). `RMW_ROSETTE_LARGE_BUFFERS` is how many such
   messages can be in flight at once: writer histories awaiting
   acknowledgment, reassembly, and unread subscription entries.
6. **Link.** Keep `RMW_ROSETTE_MAX_DATAGRAM_SIZE` at 1472 on WIZnet hardware
   UDP, which cannot reassemble IP fragments.
7. **Depth.** Ask for the QoS depth you mean. A depth-10 subscription (the
   `rclc` default) pins up to ten samples; depth 1 pins one.
8. **Build and read the numbers** (below). Then run the firmware against the
   real network and watch for creation failures and pool errors.

## Measuring

**Totals and the largest objects**:

```bash
arm-none-eabi-size build-hw/pico2/examples/rclc_chatter/rclc_chatter.elf
arm-none-eabi-nm -C -S --size-sort build-hw/pico2/examples/rclc_chatter/rclc_chatter.elf \
  | grep -E ' [bBdD] ' | tail -20
```

**The size of one type** at the board's exact configuration: compile a
translation unit with the firmware's flags (copy them from
`compile_commands.json`) and `-S`, then read the constants from the assembly:

```cpp
#include "rosette/rtps/participant.hpp"
extern const unsigned s_participant = sizeof(rosette::rtps::RTPSParticipant);
extern const unsigned s_match       = sizeof(rosette::rtps::EndpointMatchTable);
extern const unsigned s_reader      = sizeof(rosette::rtps::DefaultStatefulReader);
```

```bash
grep -A1 '^s_' probe.s
```

**Reservations at run time**: `rosette::platform::format_memory_report()`
(`rosette/platform/memory_report.hpp`) writes each reservation's peak against
its size, from the platform contract's `main_stack_use()` (painted at boot),
`c_heap_use()`, `rtos_heap_use()`, and `visit_task_stacks()`. A region the
platform does not track is left out: the RP2 port tracks neither the main stack
nor the C heap, so a bare-metal RP2 image reports nothing. A FreeRTOS build adds
the kernel heap, and each task's stack when `FreeRTOSConfig.h` sets
`configUSE_TRACE_FACILITY` and `configRECORD_STACK_HIGH_ADDRESS` to 1 (the RP2
one leaves them off). `net::board_network_buffer_use()` adds the network
buffers of an IP stack that shares a pool. Run a representative workload, read the
peaks, and size each reservation from them with margin. `examples/udp_echo`
prints the report every five seconds and answers it on UDP port 8:

```text
mem main-stack=2880/6144 c-heap=2728/8192
```

**Heap in use now**: print `mallinfo().uordblks` periodically, as
`rclc_chatter` does.

**Pool pressure**: configure with `-DROSETTE_RTPS_POOL_STATS=ON` and call
`rosette::rtps::buf_pool_stats_log(true)` from a periodic status report
(`rtps/buf_pool_stats.hpp`). For each class it logs supply (blocks served,
live, peak) and demand: the requests whose best fit is that class, their
smallest, mean, and largest size, a histogram of those sizes across the
class's range, how many spilled up to a larger class because this one was
empty, and how many got no block. A refusal is also logged as it happens, on
the 1st, 2nd, 4th, ... of its class. Sizes are what the caller requested,
headroom included; the pool does not see how much of the block is then
written.

Read it as: a peak well below the count means the class can shrink; spills
or refusals mean it is too small; a histogram crowded at the top of a class's
range means the class below just misses a common size, and one crowded at
the bottom means most of each block goes unused.

For a single leak or a block held too long, `-DRTPS_BUFPOOL_DEBUG` adds an
allocation event ring and the allocating PC of every live block
(`MultiBufPool::debug_class_stats()`, `debug_recent_event()`).

**Datagrams**: `rtps_chatter` prints the transport counters (largest datagram
sent and received, oversize, truncated); on a host, `RMW_ROSETTE_TRANSPORT_STATS=1`
prints them at shutdown.

## Design decisions

| Decision | Rationale |
| --- | --- |
| No heap in the stack | Bounded, visible RAM; failures at boot; no fragmentation over long uptimes. The same discipline as MISRA C:2012 Rule 21.3 and the JPL/NASA "Power of Ten" rule 3. |
| Capacity from a few application limits, derived in one CMake module | An application states what it creates; the derived tables cannot be sized inconsistently, and `capacity.hpp` asserts it. |
| Templates lay out storage; logic compiles once | `SharedPoolStatefulWriter<D>`, `HistoryCacheStorage<N>`, `ProxyPoolStorage<P, N>`, and `FragmentAssemblyPoolStorage<N>` hold arrays; `StatefulWriter`, `HistoryCache`, `ProxyPool`, and `FragmentAssembler` are plain classes in `.cpp` files. Depth is a RAM decision that costs no flash (the approach of LLVM's `SmallVector` / `SmallVectorImpl`). |
| Two writer slot classes | A deep slot takes any depth and a shallow slot only the writers the creator names as shallow (service replies), so creation and deletion order never fragment either class, while shallow writers do not pay for the deepest history. |
| Per-match state in shared pools, with floors | RAM follows the matches a firmware has at once, not endpoints × cap; a floor per slot means an endpoint's first match never depends on what others borrowed, and a refused match waits instead of being dropped. A shared buffer with per-queue guarantees, as in shared-memory packet switches (Choudhury and Hahne, 1998). |
| Contiguous samples, fragmented only on the wire | Serialization, repair, and reassembly work on one span; the largest pool class is reserved so small traffic cannot starve large samples. |
| Reference-counted blocks | Zero-copy from serialization to the wire and from reassembly to `rmw_take()`. |
| Remote endpoints as keyed 16-byte records with displacement | A board on a network of dozens of participants records only what it matches; a matched record is never displaced, so matching never loses a pair it reported. |
| `ChangeRing` depth equals the requested QoS depth | The RTPS reader has already acknowledged what the ring holds, so the ring is the reader history, with KEEP_LAST semantics (DDS 1.4 §2.2.3.18). |
| One participant lock, no locks inside RTPS objects | Simple lock ordering; interrupt handlers only signal a wake event. |

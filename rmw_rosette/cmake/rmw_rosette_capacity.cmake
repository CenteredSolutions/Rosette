# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# rmw_rosette capacity model.
#
# Every entity comes from a fixed pool and every RTPS endpoint from a fixed
# participant table. The discovery tables, which follow the network rather than
# the application, are fixed too, or grow from a static block up to their limit
# with RMW_ROSETTE_GROW_TABLES. This module is
# the one place those sizes are chosen. Applications set the limits below;
# everything else is derived, so a board configuration cannot size, say, the
# SEDP tables smaller than the endpoints its nodes will create.
#
# Client libraries create entities of their own for every node:
#   - rclcpp and rclpy create six parameter services per node (get, get_types,
#     set, set_atomically, list, describe). rclc creates them only when the
#     application starts rclc_parameter_server; set the per-node count to 0 on
#     a microcontroller that does not.
#   - Every node publishes /rosout (when rcl logging is enabled) and rclcpp and
#     rclpy nodes publish /parameter_events.
# Those per-node entities are added on top of the application's own counts.
#
# Each ROS 2 service or client uses one RTPS writer and one RTPS reader. The
# participant adds one writer of its own on ros_discovery_info, the topic that
# tells stock peers which nodes it hosts.
#
# A writer's slot is sized for its history depth. Service reply writers hold
# only the replies in flight, RMW_ROSETTE_REPLY_DEPTH of them, and take
# shallow slots sized for that depth, one per service; every other writer
# takes a deep slot, sized for the deepest history a publisher can request.
# On a 32-bit target a writer is about 256 octets plus 100 per history slot,
# so a depth-4 reply writer saves 400 octets over a depth-8 slot. The role
# picks the slot class, not the depth, so a publisher can never take a slot
# a service needs. No writer is deeper than RMW_ROSETTE_MAX_WRITER_DEPTH, the
# depth deep slots are sized for, and the reply depth is bounded by it too: a
# shallow slot is never larger than a deep one.
#
# The proxies of matched remote endpoints come from two participant-wide
# pools, one for the readers matched to local writers and one for the writers
# matched to local readers (docs/design/shared_proxy_pools.md). Every local
# endpoint is guaranteed RMW_ROSETTE_MIN_MATCHED_ENDPOINTS matches and may
# borrow up to RMW_ROSETTE_MAX_MATCHED_ENDPOINTS; the ros_discovery_info
# writer, which every active peer reads, is guaranteed one match per active
# peer. Left empty, each pool holds every endpoint at its cap at once; a
# firmware sizes them to the matches it has at once instead.
#
# include/rmw_rosette/capacity.hpp states the same relationships and
# static_asserts them, so an inconsistent override fails to compile.

# RMW_ROSETTE_GROW_TABLES says whether the graph's size is known when the image
# is built (docs/design/growable_pools.md, "Firmware and host profiles"):
#
#   OFF  every discovery table is static storage of exactly its limit, and no
#        table calls malloc. A board is sized for its worst case, which the
#        linker map then shows.
#   ON   each table starts with a small static block and takes more blocks from
#        the heap as the graph grows, up to its limit, and never gives one
#        back. For a host, and for a library built before its graph is known.
#
# It chooses the default limits below, so set it when a build directory is first
# configured: limits already in the CMake cache keep their values.
if(ROSETTE_OS STREQUAL "posix")
  set(_rr_grow_default ON)
else()
  set(_rr_grow_default OFF)
endif()
option(RMW_ROSETTE_GROW_TABLES
       "Grow the discovery tables from the heap, up to their limits, instead of holding every limit statically"
       ${_rr_grow_default})

# Default limits for the two kinds of build. A microcontroller is sized for
# itself and a handful of peers. A hosted build is a workstation or CI job on
# a whole robot's graph (the rosette_ros_base image ships it), and Linux pages
# in only the pool memory a process touches, so its limits follow the graph. The
# limits of the last five rows are the discovery tables'; a host that grows them
# pays for the graph it meets, so its limits are higher than a fixed host's:
#
# | Limit                     | MCU | Host, fixed | Host | Why the host value                     |
# |---------------------------|-----|-------------|------|----------------------------------------|
# | contexts                  |   1 |           4 |    4 | the CLI opens one beside a daemon/node |
# | nodes                     |   4 |           8 |    8 | a small composed container             |
# | publishers, subscriptions |  16 |          64 |   64 | a test harness or bridge script        |
# | services                  |   4 |          16 |   16 | a driver or composed container's API   |
# | clients                   |   4 |          16 |   16 | Jazzy `ros2 param` opens 6 at once     |
# | remote participants       |  32 |         128 |  320 | one per ROS 2 process on the network   |
# | matched endpoints (cap)   |  16 |         128 |  320 | /rosout hears every node               |
# | matched readers, writers  | sum |        1024 | 2048 | the shared proxy pools under that cap  |
# | remote endpoints          | 128 |         512 | 3072 | about 9 per node; extras are displaced |
# | endpoint locator lists    |  32 |         128 |  320 | one per Fast DDS peer (see below)      |
#
# Stock Fast DDS gives each participant's ros_discovery_info reader a unicast
# port of its own, so every Fast DDS peer holds one endpoint locator list
# (52 octets) and a second origin (16 octets) beside its participant's; a peer
# without a free list cannot learn this build's node names. Lists default to
# one per remote participant (8 on rmw_rosette firmware, which keeps 8 active
# peers), and origins to participants + lists.
#
# A table's handles are one octet while it holds fewer than 255 entries and two
# above that (rosette/rtps/table_index.hpp), so a build may track any number of
# participants up to 32767. RMW_ROSETTE_MATCHED_READERS and
# RMW_ROSETTE_MATCHED_WRITERS must hold one ros_discovery_info match for each
# participant beside every other endpoint's.
if(ROSETTE_OS STREQUAL "posix")
  set(_rr_contexts_default 4)
  set(_rr_nodes_default 8)
  set(_rr_topics_default 64)
  set(_rr_services_default 16)
  set(_rr_clients_default 16)
  if(RMW_ROSETTE_GROW_TABLES)
    set(_rr_participants_default 320)
    set(_rr_matched_default 320)
    set(_rr_proxies_default 2048)
    set(_rr_remote_endpoints_default 3072)
  else()
    set(_rr_participants_default 128)
    set(_rr_matched_default 128)
    set(_rr_proxies_default 1024)
    set(_rr_remote_endpoints_default 512)
  endif()
else()
  set(_rr_contexts_default 1)
  set(_rr_nodes_default 4)
  set(_rr_topics_default 16)
  set(_rr_services_default 4)
  set(_rr_clients_default 4)
  set(_rr_participants_default 32)
  set(_rr_matched_default 16)
  set(_rr_proxies_default "")
  set(_rr_remote_endpoints_default 128)
endif()
set(RMW_ROSETTE_MAX_CONTEXTS ${_rr_contexts_default} CACHE STRING
    "rmw contexts (RTPS participants) per process")
set(RMW_ROSETTE_MAX_NODES ${_rr_nodes_default} CACHE STRING
    "Nodes per process")
set(RMW_ROSETTE_MAX_PUBLISHERS ${_rr_topics_default} CACHE STRING
    "Application publishers, excluding per-node builtin publishers")
set(RMW_ROSETTE_MAX_SUBSCRIPTIONS ${_rr_topics_default} CACHE STRING
    "Application subscriptions")
set(RMW_ROSETTE_MAX_SERVICES ${_rr_services_default} CACHE STRING
    "Application services, excluding per-node parameter services")
set(RMW_ROSETTE_MAX_CLIENTS ${_rr_clients_default} CACHE STRING
    "Application service clients")
set(RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE 6 CACHE STRING
    "Parameter services each node creates (6 for rclcpp/rclpy; 0 for rclc without a parameter server)")
set(RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE 2 CACHE STRING
    "Publishers each node creates itself (/rosout, /parameter_events)")
set(RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS ${_rr_participants_default} CACHE STRING
    "Remote DDS participants tracked at once (every ROS 2 process is one)")
set(RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS ${RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS} CACHE STRING
    "Remote DDS participants known at once, active or parked; size it for the whole network. Only RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS of them exchange endpoint discovery at a time. Keep it equal to that with RMW_ROSETTE_GRAPH_CACHE: the ros_discovery_info reader keeps every ROS 2 peer active")
set(RMW_ROSETTE_MAX_MATCHED_ENDPOINTS ${_rr_matched_default} CACHE STRING
    "Remote readers per local writer and remote writers per local reader")
set(RMW_ROSETTE_MIN_MATCHED_ENDPOINTS 1 CACHE STRING
    "Remote matches every local endpoint is always granted, reserved in the proxy pools for every endpoint slot")
set(RMW_ROSETTE_MATCHED_READERS "${_rr_proxies_default}" CACHE STRING
    "Remote readers matched across all local writers at once (the ReaderProxy pool); empty: every writer at RMW_ROSETTE_MAX_MATCHED_ENDPOINTS and ros_discovery_info at RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS")
set(RMW_ROSETTE_MATCH_WAITERS 64 CACHE STRING
    "Matches waiting at once for a proxy their pool or cap refused; they bind oldest first as proxies free. Each costs one match record")
set(RMW_ROSETTE_MATCHED_WRITERS "${_rr_proxies_default}" CACHE STRING
    "Remote writers matched across all local readers at once (the WriterProxy pool); empty: every reader at RMW_ROSETTE_MAX_MATCHED_ENDPOINTS")
set(RMW_ROSETTE_MAX_REMOTE_ENDPOINTS ${_rr_remote_endpoints_default} CACHE STRING
    "Remote writers (and, separately, remote readers) known from SEDP; a stock rclpy/rclcpp node has about 9 of each. When full, an endpoint that matches a local one displaces one that matches none, so on a large network this need only cover the remote endpoints this process matches")
set(RMW_ROSETTE_REMOTE_LOCATOR_LISTS "" CACHE STRING
    "Remote participants whose endpoints announce a unicast locator of their own; stock Fast DDS does for every participant's ros_discovery_info reader, so a peer beyond this many cannot learn this build's node names. Empty derives one per remote participant")
set(RMW_ROSETTE_MAX_DATAGRAM_SIZE 65500 CACHE STRING
    "Largest UDP datagram sent or received: 65500 on hosts, the largest message Fast DDS accepts; 1472 (1500-byte MTU) where IP fragmentation is unavailable (WIZnet hardware UDP). Larger samples go out as DATA_FRAG; peers must cap their datagrams to this too")
set(RMW_ROSETTE_MAX_SAMPLE_SIZE 1048576 CACHE STRING
    "Largest serialized message (publish, service request or reply) in octets. At most 65532 without RMW_ROSETTE_HEAP_SAMPLES, when it sizes the largest buffer-pool class")
set(RMW_ROSETTE_MAX_PENDING_CHANGES 10 CACHE STRING
    "Deepest KEEP_LAST history a subscription, service, or client keeps between takes; deeper requests and KEEP_ALL run at this depth (10 holds rmw_qos_profile_default whole)")
set(RMW_ROSETTE_MAX_WRITER_DEPTH 8 CACHE STRING
    "Deepest KEEP_LAST history a publisher keeps, 1 to 255; deeper requests and KEEP_ALL run at this depth. Writer slots that hold any writer are sized for it, at about 100 octets per history slot on a 32-bit target")
set(RMW_ROSETTE_REPLY_DEPTH 4 CACHE STRING
    "Replies each service holds until their clients acknowledge them, 1 to RMW_ROSETTE_MAX_WRITER_DEPTH: a reply written while this many are unacknowledged displaces the oldest, whose client never receives it. Every service reply writer has this depth whatever its QoS requests, and takes a writer slot sized for it rather than for the deepest writer")
# A reader holds the changes that arrive behind a lost one until the lost one
# is repaired, and refuses a change further than its hold window past it. A
# refused change is requested again, but a KEEP_LAST writer publishing faster
# than one change per round trip displaces it from its history first, so the
# reader then receives only what repairs reach before eviction and never
# catches up. The window must therefore span the deepest history of a writer
# the reader hears: a writer runs at most its depth ahead of the oldest change
# it can still repair. The host default is the reader's own KEEP_LAST bound,
# RMW_ROSETTE_MAX_PENDING_CHANGES, which also covers RMW_ROSETTE_MAX_WRITER_DEPTH
# and the depth-10 default QoS of stock writers. The shared pool lets four
# readers stall at their full window at once.
set(RMW_ROSETTE_READER_HELD_CHANGES ${RMW_ROSETTE_MAX_PENDING_CHANGES} CACHE STRING
    "Most changes one reader holds behind a lost one, 1 to 63 and at most RMW_ROSETTE_HELD_CHANGES, and how far past the next change it expects from a writer it holds one. A later change is refused on arrival and requested again with the lost one, so this must span the history depth of the fastest writer the reader hears")
math(EXPR _rr_held_default "4 * ${RMW_ROSETTE_READER_HELD_CHANGES}")
if(_rr_held_default GREATER 255)
  set(_rr_held_default 255)
endif()
set(RMW_ROSETTE_HELD_CHANGES ${_rr_held_default} CACHE STRING
    "Changes all reliable subscriptions, services, and clients together hold behind a lost one, 1 to 255, so each is delivered in the order written once the lost one is repaired; each takes a 104-octet slot and pins a buffer-pool block until then, and a quiet reader holds none")
set(RMW_ROSETTE_LARGE_BUFFERS 48 CACHE STRING
    "Blocks of RMW_ROSETTE_MAX_SAMPLE_SIZE (and, in the host pool profile, of 16 KiB): samples held in writer histories, reassembly, and take rings")
set(RMW_ROSETTE_ASSEMBLY_SLOTS "" CACHE STRING
    "Fragmented samples in reassembly at once across all subscriptions, services, and clients; empty: one per block of the two largest buffer-pool classes, the blocks a reassembled sample can occupy")
set(RMW_ROSETTE_LOCAL_NAME_BYTES "" CACHE STRING
    "Octets for the topic and type names of every local RTPS endpoint at once, plus the USER_DATA of every service and client (strlen + 1 for each distinct string, a string endpoints share counted once; a service is two endpoints sharing one 59-octet USER_DATA); empty: RTPS_LOCAL_NAME_BYTES_PER_ENDPOINT (128) octets per endpoint, above the 40-110 a ROS 2 endpoint's names take, plus 59 per service and client. Creating an endpoint whose strings do not fit fails and logs RTPS_LOCAL_NAME_BYTES")

math(EXPR _rr_publishers
     "${RMW_ROSETTE_MAX_PUBLISHERS} + ${RMW_ROSETTE_MAX_NODES} * ${RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE}")
math(EXPR _rr_services
     "${RMW_ROSETTE_MAX_SERVICES} + ${RMW_ROSETTE_MAX_NODES} * ${RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE}")
math(EXPR _rr_rtps_writers "${_rr_publishers} + ${_rr_services} + ${RMW_ROSETTE_MAX_CLIENTS} + 1")
# A build with the graph cache adds the participant's ros_discovery_info reader.
if(RMW_ROSETTE_GRAPH_CACHE)
  set(_rr_participant_readers 1)
else()
  set(_rr_participant_readers 0)
endif()
math(EXPR _rr_rtps_readers
     "${RMW_ROSETTE_MAX_SUBSCRIPTIONS} + ${_rr_services} + ${RMW_ROSETTE_MAX_CLIENTS} + ${_rr_participant_readers}")
if(_rr_rtps_writers GREATER _rr_rtps_readers)
  set(_rr_local_endpoints ${_rr_rtps_writers})
else()
  set(_rr_local_endpoints ${_rr_rtps_readers})
endif()
if(RMW_ROSETTE_MAX_WRITER_DEPTH LESS 1 OR RMW_ROSETTE_MAX_WRITER_DEPTH GREATER 255)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MAX_WRITER_DEPTH (${RMW_ROSETTE_MAX_WRITER_DEPTH}) must be 1 to 255")
endif()
if(RMW_ROSETTE_HELD_CHANGES LESS 1 OR RMW_ROSETTE_HELD_CHANGES GREATER 255)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_HELD_CHANGES (${RMW_ROSETTE_HELD_CHANGES}) must be 1 to 255")
endif()
if(RMW_ROSETTE_READER_HELD_CHANGES LESS 1
   OR RMW_ROSETTE_READER_HELD_CHANGES GREATER RMW_ROSETTE_HELD_CHANGES
   OR RMW_ROSETTE_READER_HELD_CHANGES GREATER 63)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_READER_HELD_CHANGES (${RMW_ROSETTE_READER_HELD_CHANGES}) must be 1 to "
                      "RMW_ROSETTE_HELD_CHANGES (${RMW_ROSETTE_HELD_CHANGES}) and below the 64-change sequence "
                      "number window")
endif()
if(RMW_ROSETTE_REPLY_DEPTH LESS 1 OR RMW_ROSETTE_REPLY_DEPTH GREATER RMW_ROSETTE_MAX_WRITER_DEPTH)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_REPLY_DEPTH (${RMW_ROSETTE_REPLY_DEPTH}) must be 1 to "
                      "RMW_ROSETTE_MAX_WRITER_DEPTH (${RMW_ROSETTE_MAX_WRITER_DEPTH})")
endif()
if(_rr_local_endpoints GREATER 253)
  message(FATAL_ERROR "rmw_rosette: ${_rr_local_endpoints} local RTPS endpoints exceed the "
                      "SEDP history limit of 253; lower the RMW_ROSETTE_MAX_* limits")
endif()

# Blocks of the tables that grow. A host takes larger blocks, since a block it
# does not fill costs it little; a board takes small ones.
if(ROSETTE_OS STREQUAL "posix")
  set(_rr_participant_block 32)
  set(_rr_endpoint_block 64)
else()
  set(_rr_participant_block 4)
  set(_rr_endpoint_block 16)
endif()

#[[
Sizes one table's static block, which is also the size of each block it grows by.

`limit` names the variable holding the table's limit and `block` the one to
write. `smallest` is the least a block may hold; the block is a power of two of
at least that, large enough to reach the limit in 256 blocks
(grow_only_blocks.hpp). A limit past one block is rounded up to whole blocks,
as a fixed-handle table requires, so a table that grows holds at least what was
asked for. A limit within one block, and every limit without
RMW_ROSETTE_GROW_TABLES, is the block itself: a static table of exactly that
size.
]]
function(_rr_size_table limit block smallest)
  set(entries ${${limit}})
  set(size 1)
  while(size LESS smallest)
    math(EXPR size "${size} * 2")
  endwhile()

  math(EXPR reach "${size} * 256")
  while(reach LESS entries)
    math(EXPR size "${size} * 2")
    math(EXPR reach "${size} * 256")
  endwhile()

  if(RMW_ROSETTE_GROW_TABLES AND entries GREATER size)
    math(EXPR entries "((${entries} + ${size} - 1) / ${size}) * ${size}")
  else()
    set(size ${entries})
  endif()

  set(${limit} ${entries} PARENT_SCOPE)
  set(${block} ${size} PARENT_SCOPE)
endfunction()

set(_rr_active_peers ${RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS})
_rr_size_table(_rr_active_peers _rr_active_peers_block ${_rr_participant_block})
set(_rr_known_peers ${RMW_ROSETTE_MAX_KNOWN_PARTICIPANTS})
_rr_size_table(_rr_known_peers _rr_known_peers_block ${_rr_participant_block})

# The endpoint match table holds local and remote endpoints alike, and
# tracks only pairs that involve a local endpoint.
math(EXPR _rr_known_writers "${_rr_rtps_writers} + ${RMW_ROSETTE_MAX_REMOTE_ENDPOINTS}")
math(EXPR _rr_known_readers "${_rr_rtps_readers} + ${RMW_ROSETTE_MAX_REMOTE_ENDPOINTS}")
_rr_size_table(_rr_known_writers _rr_known_writers_block ${_rr_endpoint_block})
_rr_size_table(_rr_known_readers _rr_known_readers_block ${_rr_endpoint_block})

# Every participant's endpoints share one origin, and each that holds a
# locator list takes a second (endpoint_match_table.hpp, Storage).
if(RMW_ROSETTE_REMOTE_LOCATOR_LISTS STREQUAL "")
  set(_rr_locator_lists ${_rr_active_peers})
else()
  set(_rr_locator_lists ${RMW_ROSETTE_REMOTE_LOCATOR_LISTS})
endif()
if(_rr_locator_lists LESS 1)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_REMOTE_LOCATOR_LISTS "
                      "(${_rr_locator_lists}) must be at least 1")
endif()

_rr_size_table(_rr_locator_lists _rr_locator_lists_block ${_rr_participant_block})

# One origin per participant and one per list, so a block holds both.
math(EXPR _rr_remote_origins "${_rr_active_peers} + ${_rr_locator_lists}")
math(EXPR _rr_origin_block "2 * ${_rr_participant_block}")
_rr_size_table(_rr_remote_origins _rr_remote_origins_block ${_rr_origin_block})
if(_rr_remote_origins GREATER 65534)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MAX_REMOTE_PARTICIPANTS + "
                      "RMW_ROSETTE_REMOTE_LOCATOR_LISTS (${_rr_remote_origins}) must be at most 65534")
endif()

# Proxy pools. The ros_discovery_info endpoints' cap is one proxy per active
# participant and their floor the active participants held statically; every
# other endpoint's cap is RMW_ROSETTE_MAX_MATCHED_ENDPOINTS.
if(RMW_ROSETTE_MATCHED_READERS STREQUAL "")
  math(EXPR _rr_reader_proxies
       "(${_rr_rtps_writers} - 1) * ${RMW_ROSETTE_MAX_MATCHED_ENDPOINTS} + ${_rr_active_peers}")
else()
  set(_rr_reader_proxies ${RMW_ROSETTE_MATCHED_READERS})
endif()
if(RMW_ROSETTE_MATCHED_WRITERS STREQUAL "")
  math(EXPR _rr_writer_proxies
       "(${_rr_rtps_readers} - ${_rr_participant_readers}) * ${RMW_ROSETTE_MAX_MATCHED_ENDPOINTS} + ${_rr_participant_readers} * ${_rr_active_peers}")
else()
  set(_rr_writer_proxies ${RMW_ROSETTE_MATCHED_WRITERS})
endif()
math(EXPR _rr_min_reader_proxies
     "(${_rr_rtps_writers} - 1) * ${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS} + ${_rr_active_peers}")
math(EXPR _rr_min_writer_proxies
     "(${_rr_rtps_readers} - ${_rr_participant_readers}) * ${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS} + ${_rr_participant_readers} * ${_rr_active_peers}")
if(_rr_reader_proxies LESS _rr_min_reader_proxies OR _rr_reader_proxies GREATER 65534)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MATCHED_READERS (${_rr_reader_proxies}) must be "
                      "${_rr_min_reader_proxies} to 65534: one floor per writer and one proxy per "
                      "active peer for ros_discovery_info")
endif()
if(_rr_writer_proxies LESS _rr_min_writer_proxies OR _rr_writer_proxies GREATER 65534)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MATCHED_WRITERS (${_rr_writer_proxies}) must be "
                      "${_rr_min_writer_proxies} to 65534: one floor per reader")
endif()

# A static proxy block holds every endpoint's floor, so no floor waits on the heap.
set(_rr_discovery_floor ${_rr_active_peers_block})
if(_rr_discovery_floor LESS RMW_ROSETTE_MIN_MATCHED_ENDPOINTS)
  set(_rr_discovery_floor ${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS})
endif()
math(EXPR _rr_reader_floors
     "(${_rr_rtps_writers} - 1) * ${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS} + ${_rr_discovery_floor}")
math(EXPR _rr_writer_floors
     "(${_rr_rtps_readers} - ${_rr_participant_readers}) * ${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS} + ${_rr_participant_readers} * ${_rr_discovery_floor}")
_rr_size_table(_rr_reader_proxies _rr_reader_proxies_block ${_rr_reader_floors})
_rr_size_table(_rr_writer_proxies _rr_writer_proxies_block ${_rr_writer_floors})

# Match records: every bound match holds a proxy, so one record per proxy in
# both pools, plus the matches that wait for one.
if(RMW_ROSETTE_MATCH_WAITERS LESS 0)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MATCH_WAITERS must not be negative")
endif()
math(EXPR _rr_match_records
     "${_rr_reader_proxies} + ${_rr_writer_proxies} + ${RMW_ROSETTE_MATCH_WAITERS}")
math(EXPR _rr_static_records
     "${_rr_reader_proxies_block} + ${_rr_writer_proxies_block} + ${RMW_ROSETTE_MATCH_WAITERS}")
_rr_size_table(_rr_match_records _rr_match_records_block ${_rr_static_records})

if(RMW_ROSETTE_MAX_DATAGRAM_SIZE LESS 512 OR RMW_ROSETTE_MAX_DATAGRAM_SIZE GREATER 65507)
  message(FATAL_ERROR "RMW_ROSETTE_MAX_DATAGRAM_SIZE must be between 512 and 65507")
endif()

# Buffer pools (rosette/rtps/buf_pool.hpp): five size classes, chosen so
# each use lands in a block near its size. A sample is stored whole in one
# block (fragmented only on the wire) and alloc() takes the smallest class
# that fits. Counts are uint8_t. Large-sample blocks are the scarce resource:
# a writer keeps up to its history depth of samples until acknowledged, and a
# reader holds one per in-flight reassembly plus each unread take-ring entry.
#
# RMW_ROSETTE_POOL_PROFILE picks the layout:
#   host      class 0  256 B       control messages (HEARTBEAT, ACKNACK, GAP)
#             class 1  512 B       SPDP/SEDP announcements
#             class 2  2 KiB       DATA/DATA_FRAG framing; small samples
#             class 3  16 KiB      medium samples
#             class 4  MAX_SAMPLE  large samples
#   firmware  class 0  256 B       control messages and short samples
#             class 1  512 B       SPDP's announcement, each SEDP
#                                  announcement while it is rebuilt and sent,
#                                  received discovery data while it is
#                                  applied, samples of 257-512 octets
#             class 2  1 KiB       received discovery data, mid-size samples
#             class 3  datagram    one datagram plus its RTPS headers (44
#                                  octets), rounded to 8: received DATA,
#                                  built messages, unfragmented samples
#             class 4  MAX_SAMPLE  samples larger than one datagram
#   The firmware counts follow what a board holds at once; the host counts
#   leave room for many peers and deep histories.
#
# SEDP announcements (RTPS_SEDP_REBUILD_ANNOUNCEMENTS, rosette/rtps/sedp.hpp)
# follow the profile too. The firmware profile rebuilds each announcement
# from the endpoint table whenever it is sent, so class 1 holds only blocks
# in flight rather than two per local endpoint for the endpoint's lifetime:
# at 33 local endpoints that is 8 blocks instead of 68 (about 30 KiB). The
# host profile keeps each announcement serialized, so replaying it to many
# peers costs no serialization. -DRTPS_SEDP_REBUILD_ANNOUNCEMENTS=0 or =1
# overrides the profile's choice, and class 1 is sized for the mode chosen.
set(RMW_ROSETTE_POOL_PROFILE host CACHE STRING
    "Buffer-pool layout: host (large, many peers) or firmware (sized by role for a microcontroller)")
set_property(CACHE RMW_ROSETTE_POOL_PROFILE PROPERTY STRINGS host firmware)

# ROSETTE_RTPS_POOL_STATS=ON counts buffer pool use per class and warns when a
# request gets no block (rosette/rtps/buf_pool_stats.hpp,
# docs/mcu_memory_model.md "Pool pressure"): the measurements the class sizes
# and counts above are chosen from.
option(ROSETTE_RTPS_POOL_STATS "Count buffer pool use per class and warn on refusals" OFF)

function(_rr_clamp_count out value)
  if(value GREATER 255)
    set(value 255)
  endif()
  set(${out} ${value} PARENT_SCOPE)
endfunction()

if(DEFINED RTPS_SEDP_REBUILD_ANNOUNCEMENTS)
  set(_rr_sedp_rebuild ${RTPS_SEDP_REBUILD_ANNOUNCEMENTS})
elseif(RMW_ROSETTE_POOL_PROFILE STREQUAL "firmware")
  set(_rr_sedp_rebuild 1)
else()
  set(_rr_sedp_rebuild 0)
endif()
if(NOT _rr_sedp_rebuild MATCHES "^[01]$")
  message(FATAL_ERROR "RTPS_SEDP_REBUILD_ANNOUNCEMENTS must be 0 or 1")
endif()

# A hosted build stores samples above the largest static block on the heap,
# bounded by the sample limit and a budget. Firmware has no heap path: its
# largest block is the sample limit.
if(RMW_ROSETTE_POOL_PROFILE STREQUAL "host")
  set(_rr_heap_default ON)
else()
  set(_rr_heap_default OFF)
endif()
option(RMW_ROSETTE_HEAP_SAMPLES "Store samples above the largest pool block on the heap" ${_rr_heap_default})
set(RMW_ROSETTE_HEAP_BUDGET 67108864 CACHE STRING
    "Most octets heap-stored samples of a process may hold at once, half for samples it writes and half for samples peers send")
if(RMW_ROSETTE_MAX_SAMPLE_SIZE GREATER 16777215)
  message(FATAL_ERROR "RMW_ROSETTE_MAX_SAMPLE_SIZE must be below 16 MiB (a 24-bit block capacity)")
endif()

# Heap blocks exist only when a sample can outgrow the largest class, whose
# size is 16-bit (65532). At or below it, the class holds every sample and
# the build has no heap path, even with RMW_ROSETTE_HEAP_SAMPLES on.
if(RMW_ROSETTE_MAX_SAMPLE_SIZE GREATER 65532)
  if(NOT RMW_ROSETTE_HEAP_SAMPLES)
    message(FATAL_ERROR "RMW_ROSETTE_MAX_SAMPLE_SIZE above 65532 needs RMW_ROSETTE_HEAP_SAMPLES")
  endif()

  math(EXPR _rr_min_heap_budget "2 * ${RMW_ROSETTE_MAX_SAMPLE_SIZE}")
  if(RMW_ROSETTE_HEAP_BUDGET LESS _rr_min_heap_budget)
    message(FATAL_ERROR "RMW_ROSETTE_HEAP_BUDGET must hold two RMW_ROSETTE_MAX_SAMPLE_SIZE samples, one per half")
  endif()

  set(_rr_large_block 65532)
  set(_rr_heap_blocks 1)
  # A sample above 64 KiB may span every fragment a NACK_FRAG can name.
  set(_rr_repair_words 8)
else()
  set(_rr_large_block ${RMW_ROSETTE_MAX_SAMPLE_SIZE})
  set(_rr_heap_blocks 0)
  set(_rr_repair_words 2)
endif()

if(RMW_ROSETTE_POOL_PROFILE STREQUAL "host")
  set(_rr_size0 256)
  set(_rr_size1 512)
  set(_rr_size2 2048)
  set(_rr_size3 16384)
  math(EXPR _rr_pool0 "32 + ${_rr_local_endpoints}")
  math(EXPR _rr_pool1 "32 + 2 * ${_rr_local_endpoints}")
  math(EXPR _rr_pool2 "64 + ${_rr_local_endpoints}")
  set(_rr_pool3 ${RMW_ROSETTE_LARGE_BUFFERS})
elseif(RMW_ROSETTE_POOL_PROFILE STREQUAL "firmware")
  set(_rr_size0 256)
  set(_rr_size1 512)
  set(_rr_size2 1024)
  math(EXPR _rr_size3 "((${RMW_ROSETTE_MAX_DATAGRAM_SIZE} + 44 + 7) / 8) * 8")
  if(NOT _rr_large_block GREATER _rr_size3)
    message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_MAX_SAMPLE_SIZE (${RMW_ROSETTE_MAX_SAMPLE_SIZE}) must "
                        "exceed the datagram class (${_rr_size3} octets) in the firmware profile")
  endif()
  math(EXPR _rr_pool0 "16 + ${_rr_local_endpoints}")
  if(_rr_sedp_rebuild)
    set(_rr_pool1 8)
  else()
    math(EXPR _rr_pool1 "2 * (${_rr_local_endpoints} + 1)")
  endif()
  set(_rr_pool2 8)
  set(_rr_pool3 4)
else()
  message(FATAL_ERROR "RMW_ROSETTE_POOL_PROFILE='${RMW_ROSETTE_POOL_PROFILE}' is not host or firmware")
endif()
_rr_clamp_count(_rr_pool0 ${_rr_pool0})
_rr_clamp_count(_rr_pool1 ${_rr_pool1})
_rr_clamp_count(_rr_pool2 ${_rr_pool2})
_rr_clamp_count(_rr_pool3 ${_rr_pool3})
_rr_clamp_count(_rr_pool4 ${RMW_ROSETTE_LARGE_BUFFERS})

# Assembly slots (rosette/rtps/fragment_assembler.hpp): a slot holds the
# block its fragmented sample assembles in, so slots beyond the blocks of the
# two largest classes would never hold a sample.
if(RMW_ROSETTE_ASSEMBLY_SLOTS STREQUAL "")
  math(EXPR _rr_assembly_slots "${_rr_pool3} + ${_rr_pool4}")
else()
  set(_rr_assembly_slots ${RMW_ROSETTE_ASSEMBLY_SLOTS})
endif()
if(_rr_assembly_slots LESS 1 OR _rr_assembly_slots GREATER 65535)
  message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_ASSEMBLY_SLOTS (${_rr_assembly_slots}) must be 1 to 65535")
endif()

# Local endpoint names (rosette/rtps/string_arena.hpp): the match table
# keeps every local endpoint's names and USER_DATA packed in one arena, each
# distinct string once. Left empty, it allows the RTPS header's 128 octets
# per endpoint, above the 40-110 a ROS 2 endpoint's names take, plus one
# Cyclone USER_DATA string per service and client
# (compat/cyclone_service_user_data.hpp: kCycloneServiceUserDataSize, 59);
# a firmware that knows its endpoints sets their total.
math(EXPR _rr_service_user_data_bytes "(${_rr_services} + ${RMW_ROSETTE_MAX_CLIENTS}) * 59")
set(_rr_local_name_definition
    "RTPS_LOCAL_NAME_BYTES=((RTPS_MAX_LOCAL_WRITERS+RTPS_MAX_LOCAL_READERS)*RTPS_LOCAL_NAME_BYTES_PER_ENDPOINT+${_rr_service_user_data_bytes})")
if(NOT RMW_ROSETTE_LOCAL_NAME_BYTES STREQUAL "")
  if(RMW_ROSETTE_LOCAL_NAME_BYTES LESS 4 OR RMW_ROSETTE_LOCAL_NAME_BYTES GREATER 65534)
    message(FATAL_ERROR "rmw_rosette: RMW_ROSETTE_LOCAL_NAME_BYTES (${RMW_ROSETTE_LOCAL_NAME_BYTES}) "
                        "must be 4 to 65534")
  endif()
  set(_rr_local_name_definition RTPS_LOCAL_NAME_BYTES=${RMW_ROSETTE_LOCAL_NAME_BYTES})
endif()

message(STATUS "rmw_rosette capacity: ${_rr_publishers} publishers, "
               "${RMW_ROSETTE_MAX_SUBSCRIPTIONS} subscriptions, ${_rr_services} services, "
               "${RMW_ROSETTE_MAX_CLIENTS} clients -> ${_rr_rtps_writers} RTPS writers "
               "(${_rr_services} of them depth-${RMW_ROSETTE_REPLY_DEPTH} reply writers), "
               "${_rr_rtps_readers} RTPS readers, ${_rr_reader_proxies} reader proxies, "
               "${_rr_writer_proxies} writer proxies, ${_rr_assembly_slots} assembly slots")
if(RMW_ROSETTE_GROW_TABLES)
  message(STATUS "rmw_rosette discovery tables grow (static block/limit): "
                 "participants ${_rr_active_peers_block}/${_rr_active_peers}, "
                 "known ${_rr_known_peers_block}/${_rr_known_peers}, "
                 "writers ${_rr_known_writers_block}/${_rr_known_writers}, "
                 "readers ${_rr_known_readers_block}/${_rr_known_readers}, "
                 "reader proxies ${_rr_reader_proxies_block}/${_rr_reader_proxies}, "
                 "writer proxies ${_rr_writer_proxies_block}/${_rr_writer_proxies}, "
                 "match records ${_rr_match_records_block}/${_rr_match_records}")
endif()

#[[
Applies the capacity model to a target as compile definitions.

Every translation unit of the target, including the RTPS core sources, sees
the same values, which the one-definition rule requires: the participant's
tables are sized by these macros in headers shared across both layers.
RMW_ROSETTE_PUMP_THREAD and RMW_ROSETTE_GRAPH_CACHE travel with them because
they, too, change the layout of rmw_rosette::Context, which the tests include.
]]
function(rmw_rosette_apply_capacity target)
  target_compile_definitions(${target} PRIVATE
    RMW_ROSETTE_MAX_CONTEXTS=${RMW_ROSETTE_MAX_CONTEXTS}
    RMW_ROSETTE_MAX_NODES=${RMW_ROSETTE_MAX_NODES}
    RMW_ROSETTE_MAX_PUBLISHERS=${RMW_ROSETTE_MAX_PUBLISHERS}
    RMW_ROSETTE_MAX_SUBSCRIPTIONS=${RMW_ROSETTE_MAX_SUBSCRIPTIONS}
    RMW_ROSETTE_MAX_SERVICES=${RMW_ROSETTE_MAX_SERVICES}
    RMW_ROSETTE_MAX_CLIENTS=${RMW_ROSETTE_MAX_CLIENTS}
    RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE=${RMW_ROSETTE_PARAMETER_SERVICES_PER_NODE}
    RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE=${RMW_ROSETTE_BUILTIN_PUBLISHERS_PER_NODE}
    RMW_ROSETTE_MAX_DATAGRAM_SIZE=${RMW_ROSETTE_MAX_DATAGRAM_SIZE}
    RMW_ROSETTE_MAX_SAMPLE_SIZE=${RMW_ROSETTE_MAX_SAMPLE_SIZE}
    RMW_ROSETTE_MAX_PENDING_CHANGES=${RMW_ROSETTE_MAX_PENDING_CHANGES}
    RMW_ROSETTE_MAX_WRITER_DEPTH=${RMW_ROSETTE_MAX_WRITER_DEPTH}
    RMW_ROSETTE_REPLY_DEPTH=${RMW_ROSETTE_REPLY_DEPTH}
    RMW_ROSETTE_PUMP_THREAD=$<BOOL:${RMW_ROSETTE_PUMP_THREAD}>
    RMW_ROSETTE_GRAPH_CACHE=$<BOOL:${RMW_ROSETTE_GRAPH_CACHE}>
    RTPS_DEEP_WRITER_DEPTH=${RMW_ROSETTE_MAX_WRITER_DEPTH}
    RTPS_HELD_CHANGES=${RMW_ROSETTE_HELD_CHANGES}u
    RTPS_HELD_CHANGES_PER_READER=${RMW_ROSETTE_READER_HELD_CHANGES}u
    RTPS_SEDP_REBUILD_ANNOUNCEMENTS=${_rr_sedp_rebuild}
    RTPS_MAX_USER_WRITERS=${_rr_rtps_writers}
    RTPS_MAX_SHALLOW_WRITERS=${_rr_services}
    RTPS_SHALLOW_WRITER_DEPTH=${RMW_ROSETTE_REPLY_DEPTH}
    RTPS_MAX_USER_READERS=${_rr_rtps_readers}
    RTPS_MAX_LOCAL_ENDPOINTS=${_rr_local_endpoints}
    RTPS_MAX_LOCAL_WRITERS=${_rr_rtps_writers}
    RTPS_MAX_LOCAL_READERS=${_rr_rtps_readers}
    ${_rr_local_name_definition}
    RTPS_MAX_PEERS=${_rr_active_peers}
    RTPS_MAX_KNOWN_PEERS=${_rr_known_peers}
    RTPS_MAX_REMOTE_LOCATOR_LISTS=${_rr_locator_lists}
    RTPS_MAX_REMOTE_ORIGINS=${_rr_remote_origins}
    RTPS_MAX_MATCHED_READERS=${RMW_ROSETTE_MAX_MATCHED_ENDPOINTS}
    RTPS_MAX_MATCHED_WRITERS=${RMW_ROSETTE_MAX_MATCHED_ENDPOINTS}
    RTPS_MIN_MATCHES_PER_ENDPOINT=${RMW_ROSETTE_MIN_MATCHED_ENDPOINTS}
    RTPS_READER_PROXY_POOL=${_rr_reader_proxies}
    RTPS_WRITER_PROXY_POOL=${_rr_writer_proxies}
    RTPS_MAX_DISCOVERED_WRITERS=${_rr_known_writers}
    RTPS_MAX_DISCOVERED_READERS=${_rr_known_readers}
    RTPS_MAX_MATCH_RECORDS=${_rr_match_records}
    RTPS_MAX_WAITING_MATCHES=${RMW_ROSETTE_MATCH_WAITERS}
    RTPS_POOL_CLASS0_SIZE=${_rr_size0}u
    RTPS_POOL_CLASS0_COUNT=${_rr_pool0}u
    RTPS_POOL_CLASS1_SIZE=${_rr_size1}u
    RTPS_POOL_CLASS1_COUNT=${_rr_pool1}u
    RTPS_POOL_CLASS2_SIZE=${_rr_size2}u
    RTPS_POOL_CLASS2_COUNT=${_rr_pool2}u
    RTPS_POOL_CLASS3_SIZE=${_rr_size3}u
    RTPS_POOL_CLASS3_COUNT=${_rr_pool3}u
    RTPS_POOL_CLASS4_SIZE=${_rr_large_block}u
    RTPS_HEAP_BLOCKS=${_rr_heap_blocks}
    RTPS_MAX_HEAP_BLOCK_SIZE=${RMW_ROSETTE_MAX_SAMPLE_SIZE}u
    RTPS_HEAP_BLOCK_BUDGET=${RMW_ROSETTE_HEAP_BUDGET}u
    RTPS_FRAGMENT_REPAIR_WORDS=${_rr_repair_words}
    RTPS_POOL_CLASS4_COUNT=${_rr_pool4}u
    RTPS_ASSEMBLY_SLOTS=${_rr_assembly_slots}u
    RTPS_ACTIVE_PEERS_BLOCK=${_rr_active_peers_block}
    RTPS_KNOWN_PEERS_BLOCK=${_rr_known_peers_block}
    RTPS_DISCOVERED_WRITERS_BLOCK=${_rr_known_writers_block}
    RTPS_DISCOVERED_READERS_BLOCK=${_rr_known_readers_block}
    RTPS_REMOTE_LOCATOR_LISTS_BLOCK=${_rr_locator_lists_block}
    RTPS_REMOTE_ORIGINS_BLOCK=${_rr_remote_origins_block}
    RTPS_MATCH_RECORDS_BLOCK=${_rr_match_records_block}
  )
  # Defining a proxy block compiles growth into every proxy lookup
  # (proxy_pool.hpp), so a pool that is one static block leaves it undefined.
  if(_rr_reader_proxies_block LESS _rr_reader_proxies)
    target_compile_definitions(${target} PRIVATE
      RTPS_READER_PROXY_POOL_BLOCK=${_rr_reader_proxies_block})
  endif()
  if(_rr_writer_proxies_block LESS _rr_writer_proxies)
    target_compile_definitions(${target} PRIVATE
      RTPS_WRITER_PROXY_POOL_BLOCK=${_rr_writer_proxies_block})
  endif()
  if(ROSETTE_RTPS_POOL_STATS)
    target_compile_definitions(${target} PRIVATE RTPS_BUFPOOL_STATS=1)
  endif()
endfunction()

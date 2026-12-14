// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/participant.hpp
 * @brief RTPSParticipant — §8.5.1 (OMG formal/2022-04-01).
 *
 * Writers
 * -------
 * create_writer() is a function template over the writer's history depth:
 *
 *   template<uint8_t CacheDepth = 1>
 *   StatefulWriter* create_writer(const WriterConfig&);
 *
 * so each writer carries its own history depth:
 *
 *   auto* w1 = participant.create_writer<1>(cfg);  // KEEP_LAST(1)
 *   auto* w8 = participant.create_writer<8>(cfg);  // KEEP_LAST(8)
 *
 * It constructs a SharedPoolStatefulWriter<CacheDepth>; the depth changes the
 * writer's data layout only, and every writer runs the one compiled
 * StatefulWriter. The participant keeps its writers in one table of
 * StatefulWriter* and routes ACKNACK, NACK_FRAG, ticks, and matching to
 * them; the application writes through the StatefulWriter* returned.
 *
 * Storage model
 * -------------
 * Writer slots are opaque byte arrays (aligned storage) constructed via
 * placement-new, in two classes. A deep slot is
 * RTPS_PARTICIPANT_MAX_WRITER_BYTES long and holds a writer of any depth; a
 * SharedPoolStatefulWriter<D> that does not fit one fails a static_assert at
 * compile time. A shallow slot holds a SharedPoolStatefulWriter of at most
 * RTPS_SHALLOW_WRITER_DEPTH, and costs only that writer's size: a history
 * slot is about 100 octets on a 32-bit target, so a depth-4 writer takes
 * 656 octets where a depth-8 slot takes 1,056.
 *
 * Of the RTPS_MAX_USER_WRITERS slots, RTPS_MAX_SHALLOW_WRITERS are shallow.
 * The slot class is a role the creator names (WriterConfig::slotClass), not
 * something the participant infers from a writer's depth: a SHALLOW writer
 * takes only shallow slots and a DEEP writer only deep ones. A shallow writer
 * that borrowed a deep slot, or a shallow-depth writer that took a shallow
 * one, would leave the other class short after endpoint churn, so each class
 * is sized for its own writers and any create/delete order succeeds while
 * each class stays within its count. A board that knows its writers sizes the
 * classes to them, choosing which of its writers are shallow; by default every
 * slot is deep, and a SHALLOW request then takes a deep slot because no class
 * was sized for it.
 * Reader slots each hold one SharedPoolStatefulReader.
 *
 * Matched-endpoint proxies
 * ------------------------
 * The proxies of the user endpoints' matches live in two participant-wide
 * pools (proxy_pool.hpp): RTPS_READER_PROXY_POOL ReaderProxies for the user
 * writers and RTPS_WRITER_PROXY_POOL WriterProxies for the user readers,
 * each a static block of RTPS_*_PROXY_POOL_BLOCK proxies and heap blocks up
 * to that budget. An endpoint binds a proxy when it matches and returns it
 * when it unmatches. Every endpoint slot has RTPS_MIN_MATCHES_PER_ENDPOINT
 * proxies reserved in the static block from the start, created or not, so
 * an endpoint's first matches never depend on the order endpoints are
 * created in, on what other endpoints have borrowed, or on the heap; a
 * static_assert proves the static blocks hold those floors. An
 * endpoint above its floor borrows unreserved proxies up to its cap
 * (RTPS_MAX_MATCHED_READERS / RTPS_MAX_MATCHED_WRITERS, or the config's own).
 * The SEDP builtin endpoints keep private pools of up to RTPS_MAX_PEERS
 * proxies, RTPS_ACTIVE_PEERS_BLOCK of them static, so discovery never waits for a proxy a user
 * endpoint holds.
 *
 * Fragment reassembly
 * -------------------
 * The user readers reassemble fragmented samples in one participant-wide
 * pool of RTPS_ASSEMBLY_SLOTS slots (fragment_assembler.hpp), each reader
 * holding at most RTPS_ASSEMBLY_SLOTS_PER_READER. A slot holds the
 * buffer-pool block its sample assembles in, so the pool is sized by the
 * blocks that can hold a sample, not by readers × matches. A reader replaces
 * only its own partial samples, so a burst on one topic never discards
 * another topic's. The SEDP builtin readers keep private pools. Design:
 * docs/design/shared_proxy_pools.md.
 *
 * Changes held for in-order delivery
 * ----------------------------------
 * The user readers share one pool of RTPS_HELD_CHANGES hold slots, each
 * reader holding at most RTPS_HELD_CHANGES_PER_READER; the SEDP builtin
 * readers keep private pools. held_changes.hpp gives the rules.
 *
 * Spec references (all OMG formal/2022-04-01)
 * -------------------------------------------
 *   RTPSParticipant            — §8.5.1,   p. 149
 *   Participant GUID           — §8.5.1.2, p. 151
 *   SPDP builtin endpoints     — §8.5.3.3, p. 162
 *   SEDP builtin endpoints     — §8.5.4.3, p. 167
 *   Endpoint matching          — §8.5.5.1, p. 169
 */

#pragma once

#include "types.hpp"
#include "stateful_writer.hpp"
#include "stateful_reader.hpp"
#include "spdp.hpp"
#include "sedp.hpp"
#include "endpoint_match_table.hpp"
#include "message_parser.hpp"
#include <new>

namespace rosette::rtps {

// ============================================================
// GUID prefix
// ============================================================
/**
 * @brief Builds the GUID prefix of a local participant.
 *
 * Layout (§9.3.1.5 recommends the vendor ID in the first two octets):
 *   0-1   VENDORID_THIS_IMPL
 *   2-5   platform::device_unique_id() hashed to 32 bits (FNV-1a): tells
 *         devices, and processes on a host, apart
 *   6-9   platform::boot_nonce(), big-endian: tells successive boots of one
 *         device apart
 *   10    instance counter: differs for each participant this process
 *         creates
 *   11    participant_id
 *
 * A participant must never reuse its predecessor's GUID while peers still
 * hold the predecessor's lease, whether the predecessor was shut down by this
 * process (the counter) or lost to a reset (the nonce). A peer that sees a
 * known GUID announce again treats it as a lease refresh and keeps its
 * per-writer state, so the new participant's samples, numbered from 1 again,
 * are dropped as already received, and discovery and services stay broken
 * until the peer restarts or the old lease runs out.
 *
 * @param[in] participant_id Participant ID from the port mapping (§9.6.1.1).
 * @return The 12-octet prefix; participant and endpoint GUIDs share it.
 *
 * Verification:
 * - Correct means: distinct across devices, processes, boots of one device,
 *   and successive participants of one process; octets 0-1 are the vendor ID,
 *   6-9 the boot nonce, and 11 equals `participant_id`.
 * - Covered by: TC-PART-8.5.1-003 (layout); a device reset while a ROS 2
 *   host stays up, the host then rediscovering it (boots).
 *
 * References:
 * - OMG DDSI-RTPS 2.5 §8.2.4.2 (GuidPrefix_t), §9.3.1.5 (vendor ID octets)
 */
GuidPrefix make_participant_guid_prefix(uint8_t participant_id) noexcept;

// ============================================================
// Configuration
// ============================================================

#ifndef RTPS_MAX_USER_WRITERS
#  define RTPS_MAX_USER_WRITERS 4
#endif
#ifndef RTPS_MAX_USER_READERS
#  define RTPS_MAX_USER_READERS 4
#endif
#ifndef RTPS_TICK_PERIOD_MS
#  define RTPS_TICK_PERIOD_MS 10u
#endif

/// 1: SEDP rebuilds each local endpoint's announcement for every send from
/// the endpoint table, so no pool block stays allocated per endpoint; 0:
/// SEDP serializes each announcement once and keeps it (see "Announcement
/// storage" in sedp.hpp). Firmware capacity profiles select 1, where the
/// 512-octet blocks are scarce; hosts keep 0, where replaying stored bytes
/// to many peers is cheaper than serializing them again.
#ifndef RTPS_SEDP_REBUILD_ANNOUNCEMENTS
#define RTPS_SEDP_REBUILD_ANNOUNCEMENTS 0
#endif

/// Deepest history a writer may keep, 1 to 255: the depth deep writer slots
/// are sized for. A depth is a template argument of create_writer<D>(), so a
/// deeper writer fails a static_assert at compile time.
#ifndef RTPS_DEEP_WRITER_DEPTH
#  define RTPS_DEEP_WRITER_DEPTH 8
#endif

static_assert(RTPS_DEEP_WRITER_DEPTH >= 1 && RTPS_DEEP_WRITER_DEPTH <= 255,
              "RTPS_DEEP_WRITER_DEPTH must be a writer depth, 1 to 255");

/// Byte size of one deep writer slot in the participant's storage table.
/// Must be >= sizeof(SharedPoolStatefulWriter<D>) for every depth D you intend to use.
/// Default covers SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>.
#ifndef RTPS_PARTICIPANT_MAX_WRITER_BYTES
#  define RTPS_PARTICIPANT_MAX_WRITER_BYTES \
      (sizeof(SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>))
#endif

/// Writer slots, out of RTPS_MAX_USER_WRITERS, sized for a writer of at most
/// RTPS_SHALLOW_WRITER_DEPTH rather than for any writer ("Storage model"
/// above). The default makes every slot deep.
#ifndef RTPS_MAX_SHALLOW_WRITERS
#  define RTPS_MAX_SHALLOW_WRITERS 0
#endif

/// Deepest history a shallow writer slot holds, 1 to RTPS_DEEP_WRITER_DEPTH:
/// a shallow slot larger than a deep one would defeat the split. A board that sets
/// RTPS_MAX_SHALLOW_WRITERS states it too, since only the board knows which
/// writers it sized the slots for. With no shallow slots it sizes nothing,
/// and defaults to 1.
#if RTPS_MAX_SHALLOW_WRITERS > 0 && !defined(RTPS_SHALLOW_WRITER_DEPTH)
static_assert(RTPS_MAX_SHALLOW_WRITERS == 0,
              "RTPS_MAX_SHALLOW_WRITERS is set: set RTPS_SHALLOW_WRITER_DEPTH to the deepest "
              "history its writers keep");
#endif
#ifndef RTPS_SHALLOW_WRITER_DEPTH
#  define RTPS_SHALLOW_WRITER_DEPTH 1
#endif

static_assert(RTPS_MAX_SHALLOW_WRITERS <= RTPS_MAX_USER_WRITERS,
              "RTPS_MAX_SHALLOW_WRITERS counts slots out of RTPS_MAX_USER_WRITERS");
static_assert(RTPS_SHALLOW_WRITER_DEPTH >= 1 && RTPS_SHALLOW_WRITER_DEPTH <= RTPS_DEEP_WRITER_DEPTH,
              "RTPS_SHALLOW_WRITER_DEPTH must be a writer depth no deeper than "
              "RTPS_DEEP_WRITER_DEPTH, 1 to RTPS_DEEP_WRITER_DEPTH");

/// ReaderProxies shared by the user writers: remote readers matched across
/// all of them at once. The default is the per-writer cap for every slot.
#ifndef RTPS_READER_PROXY_POOL
#  define RTPS_READER_PROXY_POOL (RTPS_MAX_USER_WRITERS * RTPS_MAX_MATCHED_READERS)
#endif

/// WriterProxies shared by the user readers: remote writers matched across
/// all of them at once. The default is the per-reader cap for every slot.
#ifndef RTPS_WRITER_PROXY_POOL
#  define RTPS_WRITER_PROXY_POOL (RTPS_MAX_USER_READERS * RTPS_MAX_MATCHED_WRITERS)
#endif

/// ReaderProxies (WriterProxies) in the static block of their pool; heap
/// blocks of the same size follow up to RTPS_READER_PROXY_POOL
/// (RTPS_WRITER_PROXY_POOL). Each defaults to its whole pool, one static
/// block that never allocates. Smaller, it must be a power of two that
/// divides the pool, and it must hold every endpoint slot's floor.
#ifndef RTPS_READER_PROXY_POOL_BLOCK
#  define RTPS_READER_PROXY_POOL_BLOCK RTPS_READER_PROXY_POOL
#endif
#ifndef RTPS_WRITER_PROXY_POOL_BLOCK
#  define RTPS_WRITER_PROXY_POOL_BLOCK RTPS_WRITER_PROXY_POOL
#endif

// The floors are reserved from the static block, so they never wait on the heap.
static_assert(
    RTPS_READER_PROXY_POOL_BLOCK >= RTPS_MAX_USER_WRITERS * RTPS_MIN_MATCHES_PER_ENDPOINT,
    "RTPS_READER_PROXY_POOL_BLOCK cannot hold RTPS_MIN_MATCHES_PER_ENDPOINT for every writer slot");
static_assert(
    RTPS_WRITER_PROXY_POOL_BLOCK >= RTPS_MAX_USER_READERS * RTPS_MIN_MATCHES_PER_ENDPOINT,
    "RTPS_WRITER_PROXY_POOL_BLOCK cannot hold RTPS_MIN_MATCHES_PER_ENDPOINT for every reader slot");
static_assert(RTPS_MIN_MATCHES_PER_ENDPOINT <= RTPS_MAX_MATCHED_READERS
                  && RTPS_MIN_MATCHES_PER_ENDPOINT <= RTPS_MAX_MATCHED_WRITERS,
              "an endpoint's floor cannot exceed its cap");
// The static records cover the static proxies and every waiting match, so a
// participant within its static blocks never waits on the heap.
static_assert(RTPS_MATCH_RECORDS_BLOCK >= RTPS_READER_PROXY_POOL_BLOCK
                                              + RTPS_WRITER_PROXY_POOL_BLOCK
                                              + RTPS_MAX_WAITING_MATCHES,
              "RTPS_MATCH_RECORDS_BLOCK cannot hold a record for every static proxy and "
              "RTPS_MAX_WAITING_MATCHES waiting matches");
// Every bound match holds at least one proxy, and at most
// RTPS_MAX_WAITING_MATCHES others wait, so this many records always leave
// one for a match that binds (see Waiting matches in endpoint_match_table.hpp).
static_assert(RTPS_MAX_MATCH_RECORDS
                  >= RTPS_READER_PROXY_POOL + RTPS_WRITER_PROXY_POOL + RTPS_MAX_WAITING_MATCHES,
              "RTPS_MAX_MATCH_RECORDS cannot hold a record for every proxy in both pools and "
              "RTPS_MAX_WAITING_MATCHES waiting matches");
// The match table records every user endpoint the participant creates.
static_assert(RTPS_MAX_LOCAL_WRITERS >= RTPS_MAX_USER_WRITERS,
              "RTPS_MAX_LOCAL_WRITERS cannot record every user writer");
static_assert(RTPS_MAX_LOCAL_READERS >= RTPS_MAX_USER_READERS,
              "RTPS_MAX_LOCAL_READERS cannot record every user reader");

/**
 * @brief Aligned storage for @p Count writer slots of @p Bytes octets each.
 *
 * The participant keeps one per writer slot class ("Storage model" above).
 *
 * @tparam Count Slots in the class; 0 takes no storage.
 * @tparam Bytes Octets in one slot.
 */
template <uint32_t Count, size_t Bytes>
struct WriterSlotStorage {
    /// @brief The first octet of slot @p i, which must be below Count.
    Octet* slot(uint32_t i) noexcept { return slots[i]; }

    alignas(alignof(SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>)) Octet slots[Count][Bytes];
};

/// @brief An empty writer slot class.
template <size_t Bytes>
struct WriterSlotStorage<0u, Bytes> {
    /// @brief Never called: an empty class has no slot to name.
    Octet* slot(uint32_t) noexcept { return nullptr; }
};

// ============================================================
// WriterConfig / ReaderConfig
// ============================================================

/// The writer slot class a writer is created in ("Storage model" above).
enum class WriterSlotClass : uint8_t {
    DEEP,     ///< A slot sized for a writer of any depth.
    SHALLOW,  ///< A slot sized for a writer of at most RTPS_SHALLOW_WRITER_DEPTH.
};

struct WriterConfig {
    EntityId        entityId    = entity_id::UNKNOWN;
    TopicName       topicName   = {};
    TopicName       typeName    = {};
    ReliabilityKind reliability = ReliabilityKind::RELIABLE;
    DurabilityKind  durability  = DurabilityKind::VOLATILE;
    TopicKind       topicKind   = TopicKind::NO_KEY;
    uint32_t        nackDelayMs = RTPS_NACK_RESPONSE_DELAY_MS;
    uint32_t        hbPeriodMs  = RTPS_HEARTBEAT_PERIOD_MS;
    /// USER_DATA QoS (DDS 1.4 §2.2.3.1) announced in SEDP as PID_USER_DATA, or
    /// null for none. Copied when the endpoint is created; it takes room in
    /// the match table's name arena (RTPS_LOCAL_NAME_BYTES), shared with any
    /// endpoint announcing the same string.
    const char*     userData = nullptr;
    /// A service reply writer: drop each reply once its requester has it
    /// (StatefulWriter::release_replies_on_delivery()).
    bool            releaseRepliesOnDelivery = false;
    /// The slot class the writer takes. SHALLOW needs a writer of at most
    /// RTPS_SHALLOW_WRITER_DEPTH and is created in a shallow slot only; with
    /// no shallow slots configured it takes a deep one. DEEP takes a deep
    /// slot only.
    WriterSlotClass slotClass = WriterSlotClass::DEEP;
    /// Readers always granted a proxy (the floor); raised to
    /// RTPS_MIN_MATCHES_PER_ENDPOINT when lower. The part above that is
    /// reserved in the pool when the writer is created.
    MatchCount minMatchedReaders = RTPS_MIN_MATCHES_PER_ENDPOINT;
    /// Most readers matched at once (the cap); raised to the floor when lower.
    MatchCount maxMatchedReaders = RTPS_MAX_MATCHED_READERS;
};

struct ReaderConfig {
    EntityId        entityId    = entity_id::UNKNOWN;
    TopicName       topicName   = {};
    TopicName       typeName    = {};
    ReliabilityKind reliability = ReliabilityKind::RELIABLE;
    DurabilityKind  durability  = DurabilityKind::VOLATILE;
    TopicKind       topicKind   = TopicKind::NO_KEY;
    uint32_t        hbResponseMs= RTPS_HEARTBEAT_RESPONSE_DELAY_MS;
    /// USER_DATA QoS (DDS 1.4 §2.2.3.1) announced in SEDP as PID_USER_DATA, or
    /// null for none. Copied when the endpoint is created; it takes room in
    /// the match table's name arena (RTPS_LOCAL_NAME_BYTES), shared with any
    /// endpoint announcing the same string.
    const char*     userData = nullptr;
    /// Writers always granted a proxy (the floor), as WriterConfig::minMatchedReaders.
    MatchCount minMatchedWriters = RTPS_MIN_MATCHES_PER_ENDPOINT;
    /// Most writers matched at once (the cap); raised to the floor when lower.
    MatchCount maxMatchedWriters = RTPS_MAX_MATCHED_WRITERS;
    /// Pairs with remote writers only, never with a writer of this
    /// participant: for a topic each participant both writes and reads,
    /// such as `ros_discovery_info`, where the participant's own sample
    /// would cost a proxy and a loopback send and tell it nothing new.
    bool            ignoresLocalWriters = false;
};

// ============================================================
// RTPSParticipant
// ============================================================

class RTPSParticipant {
public:

    RTPSParticipant(uint8_t     domain_id,
                    uint8_t     participant_id,
                    ITransport& transport,
                    VendorId    vendor_id = VENDORID_THIS_IMPL) noexcept;

    RTPSParticipant(const RTPSParticipant&)            = delete;
    RTPSParticipant& operator=(const RTPSParticipant&) = delete;

    /**
     * @brief Creates a writer with a KEEP_LAST(CacheDepth) history in a free writer slot.
     *
     * Constructs a SharedPoolStatefulWriter<CacheDepth> in the
     * participant's writer storage, assigns its entity ID, and registers the
     * endpoint so SEDP announces it (§8.5.4). The writer takes a free slot of
     * the class `cfg.slotClass` names ("Storage model" above). The writer binds its reader
     * proxies from the participant's ReaderProxy pool, with the floor and
     * cap `cfg` names; the slot's RTPS_MIN_MATCHES_PER_ENDPOINT is already
     * reserved, and any floor above it is reserved here.
     *
     * @tparam CacheDepth KEEP_LAST depth of the writer's history (§8.3.3).
     * @param[in] cfg Topic, type, QoS, timing, floor and cap of the writer.
     * @return The writer, owned by the participant until delete_writer();
     *   null when no free slot of the requested class holds the writer
     *   (a SHALLOW request deeper than RTPS_SHALLOW_WRITER_DEPTH, or a DEEP
     *   one too large for a deep slot, is refused outright), a name exceeds the
     *   name limit, or the pool cannot reserve a floor above
     *   RTPS_MIN_MATCHES_PER_ENDPOINT.
     *
     * Verification:
     * - Correct means: the writer is announced through SEDP, binds proxies
     *   by ProxyPool admission with its floor reserved, takes a slot of the
     *   class it names and never one too small for it, leaves the other
     *   class's slots free however the writers come and go, and its slot and
     *   reservation are reused after delete_writer().
     * - Covered by: TC-PART-8.5.1-* (tests/spec/src/test_participant_8_5_1.cpp),
     *   TC-PART-8.5.1-011, TC-PART-8.5.1-013.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.1 (the participant creates its endpoints),
     *   §8.4.1.1 (ReaderProxy)
     *
     * Example:
     * @code{.cpp}
     * rosette::rtps::WriterConfig cfg{};
     * cfg.topicName.assign("rt/chatter");
     * cfg.typeName.assign("std_msgs::msg::dds_::String_");
     * rosette::rtps::StatefulWriter* writer = participant.create_writer<4>(cfg);
     * if (writer == nullptr) {
     *     return;  // slot table full, or a floor the pool cannot reserve
     * }
     * writer->write_async(rosette::rtps::ChangeKind::ALIVE, cdr, cdr_size);
     * participant.delete_writer(writer);
     * @endcode
     * Full program: examples/rtps_chatter/main.cpp
     */
    template <uint8_t CacheDepth = 1>
    StatefulWriter* create_writer(const WriterConfig& cfg) noexcept {
        using W = SharedPoolStatefulWriter<CacheDepth>;
        constexpr bool fits_deep = sizeof(W) <= RTPS_PARTICIPANT_MAX_WRITER_BYTES;
        constexpr bool fits_shallow = kShallowWriterSlots > 0u && sizeof(W) <= kShallowWriterBytes;

        static_assert(fits_deep || fits_shallow,
                      "SharedPoolStatefulWriter<D> exceeds RTPS_PARTICIPANT_MAX_WRITER_BYTES. "
                      "Increase RTPS_PARTICIPANT_MAX_WRITER_BYTES in your config.");
        static_assert(
            alignof(W) <= alignof(SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>),
            "writer storage is aligned for SharedPoolStatefulWriter<RTPS_DEEP_WRITER_DEPTH>");

        if (!local_endpoint_fits(cfg.topicName, cfg.typeName, cfg.userData, /*is_writer=*/true)) {
            return nullptr;
        }

        const bool shallow = cfg.slotClass == WriterSlotClass::SHALLOW && kShallowWriterSlots > 0u;
        const int  slot = find_free_writer_slot(shallow, shallow ? fits_shallow : fits_deep);
        if (slot < 0) {
            return nullptr;
        }

        MatchCount floor = 0u;
        MatchCount cap = 0u;
        if (!reserve_endpoint_floor(reader_proxies_, cfg.minMatchedReaders, cfg.maxMatchedReaders,
                                    floor, cap)) {
            return nullptr;
        }

        const Guid writer_guid{ participant_guid_.prefix,
                                assign_entity_id(cfg.entityId, true, cfg.topicKind) };

        // Placement-new into the pre-allocated, correctly aligned storage.
        W* w = new (writer_slot_storage(slot))
            W(writer_guid, cfg.reliability, cfg.durability, transport_, reader_proxies_, floor, cap,
              cfg.nackDelayMs, cfg.hbPeriodMs);
        w->release_replies_on_delivery(cfg.releaseRepliesOnDelivery);
        w->set_waiting_reader_query(&RTPSParticipant::has_waiting_reader, this);
        w->set_timers_stale_flag(&timers_stale_);

        writers_[slot] = w;
        writer_alive_[slot] = true;

        // Register endpoint for SEDP announcements.
        register_writer_endpoint(writer_guid, cfg);

        return w;
    }

    /**
     * @brief Creates a reader in a free reader slot.
     *
     * Every user reader is a SharedPoolStatefulReader: it binds its writer
     * proxies from the participant's WriterProxy pool, with the floor and
     * cap `cfg` names (by default RTPS_MIN_MATCHES_PER_ENDPOINT and
     * RTPS_MAX_MATCHED_WRITERS), and has no history-depth parameter.
     *
     * @param[in] cfg             Topic, type, QoS, floor and cap of the reader.
     * @param[in] on_change_avail Callback for each delivered change; null discards.
     * @param[in] user_data       Forwarded to on_change_avail.
     * @return The reader, owned by the participant until delete_reader();
     *   null when the slot table is full, a name exceeds the name limit, or
     *   the pool cannot reserve a floor above RTPS_MIN_MATCHES_PER_ENDPOINT.
     *
     * Verification:
     * - Correct means: as for create_writer(), with the WriterProxy pool.
     * - Covered by: TC-PART-8.5.1-005, TC-PART-8.5.1-011.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.1, §8.4.7.1 (WriterProxy)
     */
    StatefulReader* create_reader(const ReaderConfig&               cfg,
                                  StatefulReader::OnChangeAvailable on_change_avail = nullptr,
                                  void*                             user_data       = nullptr) noexcept;

    // ----------------------------------------------------------
    // delete_writer() / delete_reader()
    //
    // Destroy a local endpoint created by create_writer()/create_reader():
    // withdraw it from SEDP (peers receive a disposal and unmatch it),
    // dissolve its local matches, run its destructor, and free its slot
    // for reuse.
    //
    // §8.5.1, p. 150 (Participant owns endpoint lifecycle); §8.5.4.1
    // (endpoint removal is announced through SEDP).
    //
    // Verification: TC-PART-8.5.1-005 (slot reuse and disposal sent).
    //
    // @returns false when the pointer is not a live endpoint of this
    //          participant.
    // ----------------------------------------------------------
    bool delete_writer(StatefulWriter* writer) noexcept;
    bool delete_reader(StatefulReader* reader) noexcept;

    // ----------------------------------------------------------
    // parse_received() — §8.3.4, p. 69.
    // ----------------------------------------------------------
    ParseResult parse_received(const Octet* buf, uint32_t len) noexcept;

    /**
     * @brief Runs the participant's timed work: SPDP, lease expiry, waiting
     *   matches, and every endpoint's heartbeats and repairs.
     *
     * The driver calls this on every pass, and the call returns at once
     * unless a timer is due or the timers are stale. A walk ticks every
     * endpoint, and each endpoint's tick() returns how long until its next
     * timer, so the same walk yields the participant's next deadline. Until
     * that deadline passes, a pass walks nothing. Anything that may bring a
     * timer nearer marks the timers stale, which makes the next pass walk.
     * The marks sit where events enter the participant: a datagram other
     * than a known peer's SPDP renewal, an application write (through
     * StatefulWriter::set_timers_stale_flag()), a created or deleted
     * endpoint, an address; and where a timer is born due, an unmatch that
     * may let a waiting match bind. A match needs no mark of its own: it
     * comes from one of those events, or from a step of the walk that runs
     * before the endpoints it matches are ticked. Nothing runs until the
     * participant has an address.
     *
     * After a user endpoint's proxy frees (an unmatch or a deleted
     * endpoint), each tick binds at most one waiting match, the oldest the
     * pools can now serve (EndpointMatchTable::match_oldest_waiting()), and
     * keeps doing so on later ticks until none can bind. On a tick that binds
     * no waiting match, a pair turned away earlier for want of a record or a
     * waiting place is found again once room has freed
     * (EndpointMatchTable::rescan_unrecorded()), again binding at most one.
     * A tick therefore replays at most one TRANSIENT_LOCAL history for such
     * a match.
     *
     * @param[in] now_ms Current platform::monotonic_ms().
     *
     * Verification:
     * - Correct means: no timer runs late by more than the driver's wake-up
     *   latency; after a walk, ms_until_next_timer() equals the minimum of
     *   every endpoint's own ms_until_next_timer(), the SPDP announcement
     *   and the lease expiries; a waiting match binds within one tick per
     *   match ahead of it once a proxy is free for it; a turned-away pair is
     *   recorded on the first tick after room frees that binds no waiting
     *   match.
     * - Covered by: TC-PART-8.5.1-006, TC-PART-8.5.1-015, TC-PART-8.5.1-016,
     *   TC-PART-8.4.1.4-001, TC-PART-8.4.1.4-002,
     *   TC-PART-8.4.1.4-005, TC-PART-8.4.1.4-008.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (lease), §8.4.1.4 (matched_reader_add),
     *   §8.4.7.4 (matched_writer_add)
     */
    void tick(uint32_t now_ms) noexcept;

    // ----------------------------------------------------------
    // ms_until_next_timer()
    //
    // How long tick() can be deferred: the soonest of the SPDP
    // announcement, any peer lease expiry, and every builtin and user
    // writer's and reader's pending timer, or now while a freed proxy may
    // let a waiting match bind or a rescan is due. tick() finds it as it
    // walks; this reads what the last walk found, and answers 0 while the
    // timers are stale. A driver that sleeps between ticks waits no longer
    // than this, so no heartbeat, repair, lease expiry, or waiting match is
    // late.
    //
    // Verification: TC-PART-8.5.1-006, TC-PART-8.5.1-016.
    //
    // @param now_ms  Current platform::monotonic_ms().
    // @returns Milliseconds until the next timed action; 0 when one is due;
    //          UINT32_MAX when nothing is scheduled (no addresses yet).
    // ----------------------------------------------------------
    uint32_t ms_until_next_timer(uint32_t now_ms) const noexcept;

    // ----------------------------------------------------------
    // announce() — force immediate SPDP send.
    // ----------------------------------------------------------
    void announce() noexcept;

    // ----------------------------------------------------------
    // Address configuration (application-managed)
    //
    // The application is responsible for adding/removing local
    // interface addresses as they become available/unavailable.
    // ----------------------------------------------------------

    /**
     * @brief Announces an IPv4 address this participant can be reached at.
     *
     * The address becomes a metatraffic and a default unicast locator in the
     * next SPDP announcement (§8.5.3.2). With its on-link prefix, it also
     * decides which of a peer's announced locators this participant sends to:
     * the SPDP peer table and the endpoint match table rank every locator
     * list against the addresses held here (rtps/locator_ranking.hpp).
     *
     * @param[in] ipv4_be    The address as a number (192.168.1.5 is
     *   0xC0A80105).
     * @param[in] prefix_len On-link prefix length in bits (24 for a
     *   255.255.255.0 netmask), at most 32; 0 when the netmask is unknown, in
     *   which case no peer address counts as on link.
     * @return `false` when RTPS_MAX_LOCATORS_PER_PARTICIPANT addresses are
     *   already announced; `true` once the address is announced. Adding an
     *   announced address again replaces its prefix length.
     *
     * Verification:
     * - Correct means: the next SPDP announcement lists the address at the
     *   metatraffic and default unicast ports, and a peer's locator inside
     *   the prefix is preferred over its other locators.
     * - Covered by: TC-PART-8.5.1-002, TC-PART-8.5.1-010.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2, §9.6.1.1 (port mapping); RFC 6724 §6
     *
     * Example:
     * @code{.cpp}
     * const auto& v4 = rosette::net::board_address_snapshot().v4;
     * participant.add_ipv4_address(rosette::net::board_ipv4_address(),
     *                              v4.primary().prefix_len);
     * @endcode
     * Full program: examples/rtps_chatter/main.cpp
     */
    bool add_ipv4_address(uint32_t ipv4_be, uint8_t prefix_len = 0u) noexcept;

    /**
     * @brief As add_ipv4_address(), for an IPv6 address.
     *
     * @param[in] ipv6       The 16 address octets in network order.
     * @param[in] prefix_len On-link prefix length in bits (64 for a SLAAC
     *   address), at most 128; 0 when unknown.
     * @return As add_ipv4_address().
     */
    bool add_ipv6_address(const uint8_t ipv6[16], uint8_t prefix_len = 0u) noexcept;

    bool remove_ipv4_address(uint32_t ipv4_be) noexcept;
    bool remove_ipv6_address(const uint8_t ipv6[16]) noexcept;
    void clear_addresses() noexcept;
    bool has_addresses() const noexcept;

    /**
     * @brief The vendor a remote participant announced in SPDP.
     *
     * Layers above RTPS use it to speak a peer's vendor dialect where its
     * middleware departs from the standard, such as rmw_cyclonedds_cpp's
     * service request header. Call it under the participant lock.
     *
     * @param[in] remote_prefix GUID prefix of the participant.
     * @return Its PID_VENDOR_ID; VENDORID_UNKNOWN for this participant and for
     *   a prefix with no peer record.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (vendorId), §9.3.1.5 (vendor ID registry)
     */
    VendorId peer_vendor_id(const GuidPrefix& remote_prefix) const noexcept;

    /// Called when the discovered graph changed; see set_on_graph_change().
    using OnGraphChange = void (*)(void* user_data) noexcept;

    /**
     * @brief Registers the one observer told when the discovered graph changes.
     *
     * The graph is what discovery knows: the participants SPDP has found
     * and the endpoints, local or remote, in the match table. The observer
     * fires when a participant is discovered or leaves, and when an
     * endpoint is recorded, changes topic or type, or is forgotten. It is
     * a hint to re-query (for rmw, to trigger the graph guard condition),
     * not a description of the change; several changes may fire it several
     * times.
     *
     * The observer runs on the thread that drives the participant, inside
     * parse_received(), tick(), or endpoint creation and deletion, with
     * whatever lock that caller holds; it must not call back into the
     * participant.
     *
     * @param[in] fn        Observer, or null to clear it.
     * @param[in] user_data Passed to `fn` unchanged.
     *
     * Verification:
     * - Correct means: the observer fires when SPDP adds or removes a peer
     *   and when SEDP adds or withdraws an endpoint, and not for a repeated
     *   identical announcement.
     * - Covered by: TC-PART-8.5.1-009.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3 (SPDP), §8.5.4 (SEDP)
     * - rmw_dds_common/context.hpp (Humble), `graph_guard_condition`
     */
    void set_on_graph_change(OnGraphChange fn, void* user_data) noexcept {
        on_graph_change_ = fn;
        graph_change_user_ = user_data;
    }

    /**
     * @brief Names the local writer that every participant on the network reads.
     *
     * A ROS 2 participant's `ros_discovery_info` writer is matched by every
     * other ROS 2 participant, so a match with it says nothing about whether
     * a peer needs to stay active. The participant ignores this writer's
     * matches when it chooses a peer to park, and requires instead that the
     * peer's readers have acknowledged everything it wrote; peers parked
     * while it changes are reactivated to receive the change (see
     * participant_peer_tiers.cpp).
     *
     * @param[in] writer_guid The writer's GUID, or GUID_UNKNOWN for none.
     *
     * Verification:
     * - Correct means: a peer whose only match is with this writer is
     *   parked once settled; a peer matching any other local endpoint is not.
     * - Covered by: TC-PART-8.5.3-012.
     */
    void set_discovery_writer(const Guid& writer_guid) noexcept {
        discovery_writer_guid_ = writer_guid;
    }

    /**
     * @brief Owes every parked peer the discovery writer's new sample.
     *
     * A parked peer's readers are unmatched from the discovery writer
     * (set_discovery_writer()), so a sample written while it is parked never
     * reaches it. The writer's owner calls this after writing a sample whose
     * contents changed, which marks every parked peer owed; each is then
     * reactivated in turn, its reader of the discovery writer is matched
     * again, and the TRANSIENT_LOCAL history delivers the new sample. A
     * republish of identical contents does not call it.
     *
     * Verification:
     * - Correct means: a stock peer parked before a node is added or removed
     *   lists the device's new node set once the change is written.
     * - Covered by: TC-PART-8.5.3-013.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.7.2.2.1 (TRANSIENT_LOCAL history to new readers)
     * - rmw_dds_common/msg/ParticipantEntitiesInfo.msg (Humble)
     */
    void discovery_info_changed() noexcept { owe_parked_peers(); }

    // ----------------------------------------------------------
    // Accessors
    // ----------------------------------------------------------
    const Guid&       participant_guid() const noexcept { return participant_guid_; }
    const GuidPrefix& guid_prefix()      const noexcept { return participant_guid_.prefix; }
    uint8_t           domain_id()        const noexcept { return domain_id_; }
    SpdpReader&       spdp_reader()            noexcept { return spdp_reader_; }
    EndpointMatchTable& match_table()          noexcept { return match_table_; }

    /// @brief The ReaderProxy pool the user writers bind from.
    const ProxyPool& reader_proxy_pool() const noexcept { return reader_proxies_; }

    /// @brief The WriterProxy pool the user readers bind from.
    const ProxyPool& writer_proxy_pool() const noexcept { return writer_proxies_; }

    /// @brief The SEDP announcers; tick() drives their replay to new peers.
    SedpWriter& sedp_writer() noexcept { return sedp_writer_; }

    /// @brief The slots the user readers reassemble fragmented samples in.
    const FragmentAssemblyPool& assembly_pool() const noexcept { return assembly_slots_; }

    /**
     * @brief Free writer slots of one class.
     *
     * A board checks with it that its writers landed in the classes it sized
     * for them: a shallow-sized writer in a deep slot means the shallow slots
     * ran out ("Storage model" above).
     *
     * @param[in] shallow True for the shallow slots, false for the deep ones.
     * @return Slots of that class no writer holds.
     *
     * Verification:
     * - Correct means: creating a writer lowers the count of the class it
     *   took, and deleting it raises that count again.
     * - Covered by: TC-PART-8.5.1-013.
     */
    uint32_t free_writer_slots(bool shallow) const noexcept;

    /**
     * @brief Changes the user writers' histories evicted before their readers had them.
     *
     * The sum of StatefulWriter::evicted_unacknowledged() over every user
     * writer this participant has had, deleted ones included, so a board can
     * read one number for the whole session: a count above zero means a
     * reader that needed a change lost it to a history shallower than the
     * writer's backlog, which a writer of latest values causes by design.
     *
     * @return Evictions counted since the participant was created; wraps at 2^32.
     *
     * Verification:
     * - Correct means: equals the live writers' counts plus those of the
     *   writers deleted, so deleting a writer never lowers it.
     * - Covered by: TC-PART-8.5.1-014.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.3.3.1 (KEEP_LAST)
     */
    uint32_t evicted_unacknowledged() const noexcept;

    // ----------------------------------------------------------
    // assign_entity_id()
    //
    // Returns `requested` unchanged when the caller chose an EntityId,
    // and otherwise allocates a fresh user-defined one: a 3-octet
    // entityKey from a per-participant counter (starting at 1, never
    // reused) and the entityKind Table 9.1 prescribes for a user writer
    // (0x02 with key, 0x03 without) or reader (0x07 with key, 0x04
    // without). create_writer()/create_reader() call this, so endpoints
    // created from a default WriterConfig/ReaderConfig get distinct GUIDs.
    //
    // §8.2.4.3, p. 29: "the EntityId_t uniquely identifies the Endpoint
    //  within the Participant"; §9.3.1.2, Table 9.1 (entityKind values).
    //
    // Verification: TC-PART-8.2.4-001 (tests/spec) checks that default
    // endpoints get distinct, correctly-kinded IDs and explicit IDs are kept.
    // ----------------------------------------------------------
    EntityId assign_entity_id(const EntityId& requested,
                              bool            is_writer,
                              TopicKind       topic_kind) noexcept;

private:
    /// @brief StatefulWriter::WaitingReaderQuery answered from the match table.
    static bool has_waiting_reader(void* self, const Guid& writer,
                                   const GuidPrefix& requester) noexcept {
        return static_cast<RTPSParticipant*>(self)->match_table_.has_waiting_reader(writer,
                                                                                    requester);
    }

    /// Next entityKey handed out by assign_entity_id().
    uint32_t next_entity_key_ = 1u;

    // ── Discovery callbacks ───────────────────────────────────
    static void on_spdp_new_peer    (const PeerEntry&, void*) noexcept;
    static void on_spdp_peer_removed(const PeerEntry&, void*) noexcept;
    /**
     * @brief Binds a proxy for every local half of a matched pair.
     *
     * The match table's OnMatch: called once when a pair is reported and
     * again for a waiting pair from match_oldest_waiting(). A half that
     * already holds its proxy is left alone, so offering a pair again binds
     * only the half that waited.
     *
     * @param[in] writer The pair's writer, with the locators it announced.
     * @param[in] reader The pair's reader, with the locators it announced.
     * @param[in] topic  The local endpoint's topic name, for the log.
     * @param[in] self   The participant.
     * @return `true` when every local half holds its proxy; `false` when a
     *   pool or an endpoint's cap refused one, and the pair waits.
     *
     * Verification:
     * - Correct means: a half is bound at most once; a refused half leaves
     *   the pool unchanged.
     * - Covered by: TC-PART-8.5.1-011, TC-PART-8.4.1.4-001, TC-PART-8.4.1.4-003.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_add), §8.4.7.4 (matched_writer_add)
     */
    static bool on_endpoint_match(const MatchedEndpoint& writer, const MatchedEndpoint& reader,
                                  const char* topic, void* self) noexcept;

    /// @brief The match table's MayMatch: whether every local half of the pair
    /// that holds no proxy yet could bind one now.
    static bool may_bind_pair(const Guid& writer_guid, const Guid& reader_guid,
                              void* self) noexcept;
    static void on_endpoint_unmatch (const Guid&, const Guid&, void*) noexcept;
    static void on_endpoints_changed(void*) noexcept;

    /**
     * @brief The LocalEndpointSource SEDP rebuilds announcements from, or an
     *   invalid one when RTPS_SEDP_REBUILD_ANNOUNCEMENTS is 0.
     *
     * Called while the participant is constructed; the source only captures
     * `this`, and its functions run after construction.
     */
    LocalEndpointSource sedp_endpoint_source() noexcept;

    /**
     * @brief LocalEndpointSource::DescribeWriter over the match table's
     *   record of a local writer plus the participant's unicast locators.
     *
     * @param[in]  user The participant.
     * @param[in]  guid A local writer's GUID.
     * @param[out] out  The writer's DiscoveredWriterData as
     *   register_writer_endpoint() announced it, with the current locators.
     * @return `false` when the writer is not (or no longer) in the table.
     *
     * Verification:
     * - Correct means: SEDP rebuilds the same PL_CDR bytes it would have
     *   stored at creation, apart from locators added or removed since.
     * - Covered by: TC-SEDP-8.5.4-017.
     */
    static bool describe_local_writer(void* user, const Guid& guid,
                                      DiscoveredWriterData& out) noexcept;

    /// @brief As describe_local_writer(), for a local reader.
    static bool describe_local_reader(void* user, const Guid& guid,
                                      DiscoveredReaderData& out) noexcept;

    // ── Peer tiers (participant_peer_tiers.cpp) ─────────────

    /**
     * @brief Makes a pending or parked peer active, parking an idle one when the tier is full.
     *
     * SPDP calls this for a new peer and again for every announcement of a
     * pending one; SEDP traffic from a parked or pending peer calls it too
     * (on_announcer_traffic()), and serve_owed_peer() calls it for an owed
     * one. The active tier holds at most RTPS_MAX_PEERS peers, the capacity
     * of the builtin SEDP endpoints' proxies, or as many as the heap gave
     * room for where those tables grow. A peer turned away because no
     * active peer is idle is marked owed, so the tick retries it in its turn
     * with the other owed peers instead of leaving it to its own next
     * announcement.
     *
     * @param[in,out] peer   The peer's record in the SPDP table; `owed` is
     *   set when every slot is busy.
     * @param[in]     now_ms rosette::platform::monotonic_ms().
     * @return `true` when the peer is active on return; `false` when it has
     *   no metatraffic locator, no proxy can be built for it, or every slot
     *   is busy (the peer is then owed).
     *
     * Verification:
     * - Correct means: a peer is admitted while fewer than RTPS_MAX_PEERS
     *   are active, or when an idle peer can be parked for it, and is owed
     *   otherwise; a peer with a match that counts is never parked for it;
     *   a reachable peer turned away is admitted while unreachable peers
     *   take turns in the slots.
     * - Covered by: TC-PART-8.5.3-011, TC-PART-8.5.3-012, TC-PART-8.5.3-026,
     *   tests/ros2/run_rmw_peer_lockout_loopback.sh; RosettePeerTable
     *   (tests/formal), EveryPeerServed with TurnedAway "owed".
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (SPDP), §8.5.4.1 (SEDP builtin endpoints)
     */
    bool admit_peer(PeerEntry& peer, uint32_t now_ms) noexcept;

    /**
     * @brief Secures everything one more active peer needs: its slot and its four SEDP proxies.
     *
     * The tables grow independently, so admit_peer() asks for all of them
     * before it activates a peer: a heap that refuses one leaves the peer
     * waiting its turn instead of active with part of its SEDP matches.
     *
     * @return `true` when activate_peer() will not need the heap; `false` at
     *   RTPS_MAX_PEERS active peers or when the heap refuses a block. Blocks
     *   grown on the way stay for the next peer.
     *
     * Verification:
     * - Correct means: a peer is active only with a match in every builtin
     *   SEDP endpoint it announced.
     * - Covered by: TC-PART-8.5.3-031.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.1 (SEDP builtin endpoints)
     */
    bool make_room_for_active_peer() noexcept;

    /// @brief Matches a peer's builtin SEDP endpoints, which replays this
    /// participant's announcements to it and requests all of its own.
    void activate_peer(PeerEntry& peer, uint32_t now_ms) noexcept;

    /// @brief Whether an active peer may give up its slot, and on what terms
    /// (the table in participant_peer_tiers.cpp).
    enum class PeerIdleness : uint8_t {
        busy,     ///< Keeps its slot: matched, exchanging, or not quiet long enough.
        settled,  ///< May be parked with nothing owed.
        stalled,  ///< May be parked, owed, so it is tried again when a slot is free.
    };

    /**
     * @brief Classifies an active peer as busy, settled or stalled.
     *
     * park_idle_peer() asks this of each active peer that could be the one
     * it parks. A peer is idle only once RTPS_PEER_SETTLE_MS has passed
     * since its last SEDP DATA or activation, its slot can be rebuilt, and it
     * shares no match that counts (one other than with the discovery
     * writer). Such a peer is settled when its SEDP exchange is complete in
     * both directions, and stalled when it is not complete
     * RTPS_PEER_EXCHANGE_TIMEOUT_MS after its last SEDP DATA.
     *
     * Complete means: both of its SEDP announcers heard since activation,
     * the local SEDP reader caught up with them, and its readers have
     * acknowledged every local SEDP announcement and every user write.
     * The shared checks, the match table walk among them, run once per call.
     *
     * @param[in] peer   A known peer; any peer that is not active is busy.
     * @param[in] now_ms rosette::platform::monotonic_ms(); ages are taken
     *   wrap-safely against peer.lastSedpMs.
     * @return PeerIdleness::settled when park_peer() may be applied with
     *   nothing owed; PeerIdleness::stalled when its slot may be given away
     *   and it parked owed; PeerIdleness::busy otherwise.
     *
     * Verification:
     * - Correct means: a peer is never settled while it lacks this
     *   participant's latest announcement or discovery sample, and is
     *   eventually settled once the exchange completes; a peer with a match
     *   that counts is never idle; an unreachable peer is stalled once the
     *   deadline passes.
     * - Covered by: TC-PART-8.5.3-011, TC-PART-8.5.3-012, TC-PART-8.5.3-019,
     *   TC-PART-8.5.3-020; RosettePeerOutbound (tests/formal),
     *   NoParkUninformed and EventuallyParkable; RosettePeerTable,
     *   EveryPeerServed with an unreachable peer and StallRule "deadline".
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.1 (SEDP builtin endpoints), §8.4.7.5 and
     *   §8.4.10.4 (reader and writer proxies)
     * - docs/design/two_tier_peer_table.md
     */
    PeerIdleness peer_idleness(const PeerEntry& peer, uint32_t now_ms) noexcept;

    /**
     * @brief Moves an active peer to the parked tier.
     *
     * Side effects: keeps the highest sequence number of each of its SEDP
     * announcers, or a refresh's target when higher (finish_peer_refreshes());
     * releases its builtin SEDP proxies and remote endpoint records, which
     * unmatches its readers of the discovery writer; clears its owed flag.
     * The graph observer is not told (EndpointMatchTable::release_participant()).
     *
     * @param[in,out] peer A settled or stalled peer.
     *
     * Verification:
     * - Correct means: the peer holds no active slot, no proxy and no
     *   endpoint record; the graph observer receives no callback; a kept
     *   number never falls below an unfinished refresh's target.
     * - Covered by: TC-PART-8.5.3-011, TC-PART-8.5.3-012, TC-PART-8.5.3-015,
     *   TC-PART-8.5.3-018.
     *
     * References:
     * - docs/design/two_tier_peer_table.md
     */
    void park_peer(PeerEntry& peer) noexcept;

    /**
     * @brief Parks one idle active peer to free a slot: the oldest settled one, else the oldest
     * stalled one.
     *
     * admit_peer() calls this when every slot is taken. A settled peer is
     * preferred whatever its age: a stalled peer is parked owed, so parking
     * one while a settled peer could go would have the next
     * serve_owed_peer() park the settled peer to bring it straight back,
     * replaying every announcement to a locator that does not answer. Among
     * peers of the same kind the one whose last SEDP DATA or activation is
     * oldest goes. Only a peer that could be chosen is classified.
     *
     * @param[in] now_ms rosette::platform::monotonic_ms().
     * @return `true` when a peer was parked and a slot is free; `false`
     *   when no active peer is idle, and nothing changes.
     *
     * Verification:
     * - Correct means: only an idle peer is parked; a stalled peer only
     *   when no active peer is settled; the oldest of its kind; owed
     *   exactly when it was stalled; a stalled peer's stall count rises
     *   by one (saturating) and a settled peer's is cleared.
     * - Covered by: TC-PART-8.5.3-011, TC-PART-8.5.3-020, TC-PART-8.5.3-022,
     *   TC-PART-8.5.3-028;
     *   RosettePeerTable (tests/formal), EveryPeerServed.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (SPDP lease), §8.5.4.1 (SEDP builtin endpoints)
     * - docs/design/two_tier_peer_table.md
     */
    bool park_idle_peer(uint32_t now_ms) noexcept;

    /**
     * @brief Notes a DATA or HEARTBEAT from a peer's SEDP announcer before it is routed.
     *
     * DATA from an active peer restarts its settle time, and DATA from any
     * peer clears its stall backoff (PeerEntry::stalls). A parked peer
     * whose announcer sends a sequence number above the one kept when it
     * was parked has a new or withdrawn endpoint, and a pending peer is
     * still waiting for a slot: both are admitted, when a slot can be made,
     * before the submessage is routed, so the new proxy processes it.
     *
     * @param[in] prefix    GUID prefix of the sending participant.
     * @param[in] writer_id The SEDP announcer that sent it.
     * @param[in] sn        DATA writerSN, or HEARTBEAT lastSN.
     * @param[in] is_data   `true` for DATA.
     * @param[in] now_ms    rosette::platform::monotonic_ms().
     */
    void on_announcer_traffic(const GuidPrefix& prefix, const EntityId& writer_id,
                              const SequenceNumber& sn, bool is_data, uint32_t now_ms) noexcept;

    /// @brief Marks every parked peer owed this participant's changed announcements.
    void owe_parked_peers() noexcept;

    /**
     * @brief Admits the owed peer with the oldest lastSedpMs when a slot can be had.
     *
     * tick() calls this once per pass, and wakes at least every
     * RTPS_PEER_SETTLE_MS / 4 while any peer is owed. One peer is admitted
     * per call; admit_peer() parks an idle peer for it when the tier is full,
     * and leaves it owed for the next call when none is idle. A peer that
     * stalled is passed over until its stall backoff, counted from its last
     * activation, has run out, so a peer that cannot be reached is
     * activated at most once per backoff. A peer whose record cannot
     * rebuild it (SpdpReader::can_activate()) is passed over too: only its
     * own announcement can activate it.
     *
     * The same walk over the known peers caps each peer's age
     * (now_ms - lastSedpMs) at 2^31 - 1 ms, about 24.8 days, by moving
     * lastSedpMs forward. Every age comparison in the peer tiers is then
     * exact below the cap, and a peer quiet for longer than 2^32 ms never
     * looks newer than one stamped seconds ago; peers past the cap tie.
     *
     * @param[in] now_ms rosette::platform::monotonic_ms(); ages are taken
     *   wrap-safely against lastSedpMs.
     *
     * Verification:
     * - Correct means: the owed peer with the oldest stamp whose backoff
     *   has run out, among those that can be activated, is the one
     *   admitted; no owed peer waits forever while
     *   slots can be made, nor longer than RTPS_PEER_STALL_BACKOFF_MAX_MS
     *   plus one exchange timeout among peers that keep stalling
     *   (TC-PART-8.5.3-027); no
     *   peer's age exceeds 2^31 - 1 ms after the call, however long it
     *   has been quiet.
     * - Covered by: TC-PART-8.5.3-021; TC-PART-8.5.3-026 (a never-active
     *   peer turned away); RosettePeerTable (tests/formal), EveryPeerServed
     *   with two unreachable peers and ServeOrder "oldest";
     *   TC-PART-8.5.3-023 (age cap); TC-PART-8.5.3-029 (a peer that
     *   cannot be activated holds no one back).
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.1 (SEDP builtin endpoints, TRANSIENT_LOCAL replay)
     * - docs/design/two_tier_peer_table.md
     */
    void serve_owed_peer(uint32_t now_ms) noexcept;

    /**
     * @brief Completes the graph observer's refresh of each reactivated peer whose replay is done.
     *
     * Reactivating a parked peer replays its live endpoint announcements, but
     * an endpoint it withdrew while parked is skipped by a GAP rather than
     * withdrawn again (§8.5.4.1: a late joiner receives only live
     * announcements). activate_peer() therefore starts a refresh, in which the
     * graph observer holds the peer's endpoints as unconfirmed. The replay is
     * done once each of the peer's SEDP announcers has nothing missing and
     * either has resolved every change up to the number kept when the peer
     * was parked or has sent a HEARTBEAT since it was matched again
     * (SedpReader::heard_heartbeat_from()). The HEARTBEAT case covers an announcer
     * whose sequence numbers restarted below the kept number, as a peer that
     * restarts under the same GUID prefix within its lease does. The observer
     * then forgets the endpoints the replay did not confirm.
     *
     * A refresh is under way while an active peer's parked numbers are not
     * both 0 (PeerEntry::parkedPublicationsSn); completing it clears them.
     * A participant whose graph observer tracks no refreshes
     * (EndpointMatchTable::tracks_refreshes()) never starts one, and this
     * returns at once without visiting the peers.
     *
     * Verification:
     * - Correct means: participant_refreshed() is called once per refresh,
     *   only after both announcers either resolved the kept numbers or were
     *   sent a HEARTBEAT, with nothing missing, never earlier.
     * - Covered by: TC-PART-8.5.3-015, TC-PART-8.5.3-016, TC-PART-8.5.3-018,
     *   TC-PART-8.5.3-024.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.1 (SEDP builtin endpoints), §8.4.10.4 (WriterProxy)
     * - docs/design/two_tier_peer_table.md
     */
    void finish_peer_refreshes() noexcept;

    /// @brief Tells the graph observer, if any, that the graph changed.
    void notify_graph_change() noexcept {
        if (on_graph_change_) on_graph_change_(graph_change_user_);
    }

    // ── ParseOps trampolines ─────────────────────────────────
    static void dispatch_data          (const ParseContext&, const ParsedData&) noexcept;
    static void dispatch_data_frag     (const ParseContext&, const ParsedDataFrag&) noexcept;
    static void dispatch_heartbeat     (const ParseContext&, const ParsedHeartbeat&) noexcept;
    static void dispatch_heartbeat_frag(const ParseContext&, const ParsedHeartbeatFrag&) noexcept;
    static void dispatch_acknack       (const ParseContext&, const ParsedAckNack&) noexcept;
    static void dispatch_nack_frag     (const ParseContext&, const ParsedNackFrag&) noexcept;
    static void dispatch_gap           (const ParseContext&, const ParsedGap&) noexcept;

    // ── Internal helpers ─────────────────────────────────────
    /// Deep writer slots: indices 0 to kDeepWriterSlots - 1 of writers_.
    static constexpr uint32_t kDeepWriterSlots = RTPS_MAX_USER_WRITERS - RTPS_MAX_SHALLOW_WRITERS;
    /// Shallow writer slots: the indices after the deep ones.
    static constexpr uint32_t kShallowWriterSlots = RTPS_MAX_SHALLOW_WRITERS;
    /// Size of one shallow slot.
    static constexpr size_t   kShallowWriterBytes =
        sizeof(SharedPoolStatefulWriter<RTPS_SHALLOW_WRITER_DEPTH>);

    /**
     * @brief The index of a free writer slot of one class.
     *
     * @param[in] shallow True to search the shallow slots, false the deep ones.
     * @param[in] fits    The writer fits a slot of that class.
     * @return The lowest free slot of the class, or -1 when the writer does
     *   not fit the class or every slot of it is taken.
     *
     * Verification:
     * - Correct means: as create_writer().
     * - Covered by: TC-PART-8.5.1-013.
     */
    int find_free_writer_slot(bool shallow, bool fits) const noexcept;

    /// @brief The storage of writer slot @p slot, of the class its index names.
    Octet* writer_slot_storage(int slot) noexcept;

    /**
     * @brief Settles a new endpoint's floor and cap and reserves the floor above its slot's.
     *
     * Every endpoint slot has RTPS_MIN_MATCHES_PER_ENDPOINT proxies reserved
     * from construction, so only a floor above that needs a reservation now.
     * A requested floor below it is raised to it, and a cap below the floor
     * (or 0) is raised to the floor.
     *
     * @param[in,out] pool          The pool the endpoint will bind from.
     * @param[in]     requested_min The config's floor.
     * @param[in]     requested_max The config's cap.
     * @param[out]    floor         The endpoint's floor.
     * @param[out]    cap           The endpoint's cap.
     * @return `false`, with nothing reserved, when the pool has too few
     *   unpromised proxies for the floor above the slot's.
     *
     * Verification:
     * - Correct means: after every create and delete, the pool's reserved
     *   count equals the unused floors of all slots, empty ones counting
     *   RTPS_MIN_MATCHES_PER_ENDPOINT.
     * - Covered by: TC-PART-8.5.1-011.
     */
    static bool reserve_endpoint_floor(ProxyPool& pool, MatchCount requested_min,
                                       MatchCount requested_max, MatchCount& floor,
                                       MatchCount& cap) noexcept;

    /// @brief Returns a deleted endpoint's floor above its slot's to the pool
    ///   (the reverse of reserve_endpoint_floor()).
    static void release_endpoint_floor(ProxyPool& pool, MatchCount floor) noexcept;

    /**
     * @brief True when a new local endpoint can be named, recorded and announced.
     *
     * An endpoint announced under a truncated name would be matched by
     * whatever shares the prefix, and one the match table cannot record
     * would never be announced (a rebuilding SEDP writer reads its
     * announcement from that record), so create_writer() and create_reader()
     * refuse either instead, before anything is built, and log why.
     *
     * @param[in] topic     The endpoint's topic name.
     * @param[in] type      The endpoint's type name.
     * @param[in] user_data The endpoint's USER_DATA string, or null for none.
     * @param[in] is_writer `true` for a writer, `false` for a reader.
     * @return `false` when either name did not fit a TopicName, or the match
     *   table has no record or arena room for it
     *   (EndpointMatchTable::has_room_for_local()).
     *
     * Verification:
     * - Correct means: no local endpoint with a truncated name, or that the
     *   match table could not record, is created.
     * - Covered by: TC-PART-8.5.1-008, TC-PART-8.5.1-012.
     */
    bool local_endpoint_fits(const TopicName& topic, const TopicName& type, const char* user_data,
                             bool is_writer) const noexcept;

    /// @brief The local writer (SEDP builtin or user) with entity ID `eid`, or null.
    StatefulWriter* find_writer(const EntityId& eid) noexcept;
    StatefulReader* find_reader(const EntityId& eid) noexcept;

    /**
     * @brief Resolves the record a matched endpoint's proxy refers to for its locators.
     *
     * Proxies keep a pointer into the list they are matched with and follow
     * it as its owner updates it (see "Locator reference" in
     * rtps/reader_proxy.hpp), so this chooses the owner. The
     * EndpointMatchTable reports an endpoint that announced no unicast
     * locators, or exactly its participant's defaultUnicastLocatorList (Fast
     * DDS and Rosette endpoints do), with none; such an endpoint is resolved
     * to that list in the peer's active slot (peer_default_locators()), or
     * in this participant's own data for a local endpoint. A peer that moves
     * to a new address re-announces SPDP, the slot takes the new address in
     * place, and every such proxy sends there next. An endpoint that
     * announced other locators keeps its own list, which lives in an
     * EndpointMatchTable locator list.
     *
     * @param[in]     remote_prefix GUID prefix of the endpoint's participant
     *   (this participant's own prefix for a local endpoint).
     * @param[in,out] locators      The reported list (the table's, or null);
     *   replaced by the participant's default list when `count` is 0. Either
     *   list outlives the match: the active slot until the peer is parked
     *   or removed, which unmatches its endpoints first; the table's list while the
     *   endpoint is in a match.
     * @param[in,out] count         Entries in `locators`; stays 0 when the
     *   participant is unknown or announced no defaults either.
     *
     * Verification:
     * - Correct means: DATA to a matched remote reader and ACKNACKs to a
     *   matched remote writer that announced no locators, or its
     *   participant's defaults, go to its participant's current default
     *   unicast locator, including after an SPDP refresh changes it.
     * - Covered by: TC-PART-8.5.1-007, TC-PART-8.5.3-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (defaultUnicastLocatorList),
     *   §8.5.4.2 (DiscoveredWriterData / DiscoveredReaderData)
     */
    void resolve_endpoint_locators(const GuidPrefix& remote_prefix,
                                   const Locator*&   locators,
                                   uint8_t&          count) const noexcept;

    /**
     * @brief The default unicast locators the SPDP peer table keeps for an active peer.
     *
     * The EndpointMatchTable's lookup (set_participant_defaults()): the table
     * compares a remote endpoint's kept locators with these and keeps no
     * list for an endpoint announcing exactly them, and
     * resolve_endpoint_locators() reaches such an endpoint here.
     *
     * @param[in]  prefix    GUID prefix of the remote participant.
     * @param[out] locators  The defaultUnicastLocatorList of the peer's active
     *   slot; valid until the peer is parked or removed, either of which
     *   unmatches its endpoints first. Written only when the peer is found.
     * @param[out] count     Entries in `locators`; written only when found.
     * @return `false` when no active peer has `prefix`: only active peers
     *   have endpoints in the match table.
     *
     * Verification:
     * - Correct means: the result is the active slot's own list, so a
     *   refresh that rewrites it in place is seen through it.
     * - Covered by: TC-PART-8.5.1-007, TC-PART-8.5.3-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (defaultUnicastLocatorList)
     */
    bool peer_default_locators(const GuidPrefix& prefix, const Locator*& locators,
                               uint8_t& count) const noexcept;

    template <typename Deliver>
    void for_each_addressed_reader(const EntityId& writer_id, const EntityId& reader_id,
                                   Deliver&& deliver) noexcept;

    /// @brief The user reader in slot `i`; valid only while reader_alive_[i].
    SharedPoolStatefulReader* user_reader(int i) noexcept {
        return aligned_as<SharedPoolStatefulReader>(reader_storage_[i]);
    }

    const SharedPoolStatefulReader* user_reader(int i) const noexcept {
        return aligned_as<SharedPoolStatefulReader>(reader_storage_[i]);
    }

    void register_writer_endpoint(const Guid& guid, const WriterConfig& cfg) noexcept;
    /**
     * @brief Announces one address as a metatraffic and a default unicast locator.
     *
     * @param[in] meta       The address at the metatraffic unicast port.
     * @param[in] user       The same address at the default unicast port.
     * @param[in] prefix_len Its on-link prefix length in bits; 0 when unknown.
     * @return `false`, with nothing changed, when either list or the
     *   participant's LocalSubnets is full or the address is unspecified.
     */
    bool add_address_locator_pair(const Locator& meta, const Locator& user,
                                  uint8_t prefix_len) noexcept;
    bool remove_address_locator_pair(const Locator& meta, const Locator& user) noexcept;
    void refresh_spdp_multicast_locator() noexcept;
    uint8_t append_metatraffic_multicast_locators(Locator* out, uint8_t cap) const noexcept;
    uint8_t append_metatraffic_unicast_locators(Locator* out, uint8_t cap) const noexcept;
    uint8_t append_default_unicast_locators(Locator* out, uint8_t cap) const noexcept;

    // ── Data members ─────────────────────────────────────────
    uint8_t     domain_id_;
    uint8_t     participant_id_;
    ITransport& transport_;
    Guid        participant_guid_;
    Locator     spdp_multicast_locator_;

    SPDPdiscoveredParticipantData local_participant_data_;
    /// The announced addresses with their on-link prefixes; peer locator
    /// lists are ranked against them.
    LocalSubnets local_subnets_;

    EndpointMatchTable match_table_;
    /// Local writer every participant reads; its matches keep no peer active.
    Guid discovery_writer_guid_ = GUID_UNKNOWN;
    SpdpWriter         spdp_writer_;
    SpdpReader         spdp_reader_;
    SedpWriter         sedp_writer_;
    SedpReader         sedp_reader_;

    // Proxies of the user endpoints' matches, bound and released as remote
    // endpoints match and unmatch. Declared before the endpoint storage
    // that binds from them.
    ProxyPoolStorage<ReaderProxy, RTPS_READER_PROXY_POOL_BLOCK, RTPS_READER_PROXY_POOL>
        reader_proxies_;
    ProxyPoolStorage<WriterProxy, RTPS_WRITER_PROXY_POOL_BLOCK, RTPS_WRITER_PROXY_POOL>
        writer_proxies_;

    // Assembly slots of the user readers' fragmented samples; declared
    // before the reader storage, whose readers return their slots on
    // destruction.
    FragmentAssemblyPoolStorage<RTPS_ASSEMBLY_SLOTS> assembly_slots_;

    // Hold slots of the user readers' changes waiting behind a gap;
    // declared before the reader storage for the same reason.
    static_assert(RTPS_HELD_CHANGES_PER_READER >= 1u
                      && RTPS_HELD_CHANGES_PER_READER <= RTPS_HELD_CHANGES,
                  "RTPS_HELD_CHANGES_PER_READER must be 1 to RTPS_HELD_CHANGES");
    // A change past a writer proxy's sequence-number window is then also
    // past the hold window, so StatefulReader::refuse_beyond_window() sees
    // every change too far ahead to record and starts its gap repair.
    static_assert(RTPS_HELD_CHANGES_PER_READER < SequenceNumberWindow::kCapacity,
                  "RTPS_HELD_CHANGES_PER_READER must be below the writer proxy's SN window");
    HeldChangePoolStorage<RTPS_HELD_CHANGES> held_slots_;

    // Writer storage: opaque byte arrays, each holding one
    // SharedPoolStatefulWriter<D>; writers_ points at the StatefulWriter
    // inside each live one. A class with no slots takes no storage.
    WriterSlotStorage<kDeepWriterSlots, RTPS_PARTICIPANT_MAX_WRITER_BYTES> deep_writer_storage_;
    WriterSlotStorage<kShallowWriterSlots, kShallowWriterBytes>            shallow_writer_storage_;

    StatefulWriter* writers_[RTPS_MAX_USER_WRITERS]      = {};
    uint32_t        evicted_by_deleted_writers_ = 0u;  ///< See evicted_unacknowledged().
    bool            writer_alive_[RTPS_MAX_USER_WRITERS] = {};

    // Reader storage: one SharedPoolStatefulReader per slot, placement-new'd
    // by create_reader().
    alignas(SharedPoolStatefulReader) Octet
        reader_storage_[RTPS_MAX_USER_READERS][sizeof(SharedPoolStatefulReader)];
    bool  reader_alive_[RTPS_MAX_USER_READERS] = {};

    ParseOps parse_ops_;

    OnGraphChange on_graph_change_   = nullptr;
    void*         graph_change_user_ = nullptr;

    /// A user endpoint's proxy freed since the last tick that bound no
    /// waiting match, so one may bind now.
    bool rebind_due_ = false;

    /// When the soonest timer the last walk found falls due. Stale once
    /// anything may have brought a timer nearer; a timer that only moved
    /// later leaves it alone, and costs one early walk.
    uint32_t next_timer_due_ms_ = 0u;
    bool     timers_stale_ = true;

    /// @brief True while an owed parked peer waits for a peer to settle, or a
    ///   reactivated peer's SEDP refresh is unfinished; tick() then looks
    ///   again every RTPS_PEER_SETTLE_MS / 4.
    bool peers_settling() const noexcept;

    /// @brief Lets each reply writer release the replies a just-bound reader
    ///   was the last to hold (StatefulWriter::on_waiting_reader_bound()).
    void release_replies_to_bound_readers() noexcept;
};

}  // namespace rosette::rtps

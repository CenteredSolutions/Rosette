// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/endpoint_match_table.hpp
 * @brief Endpoint discovery data and matching — §8.5.4–§8.5.5
 *        (OMG formal/2022-04-01).
 *
 * DiscoveredWriterData and DiscoveredReaderData (§8.5.4.2) carry an
 * endpoint's attributes as SEDP announces them, or as the participant
 * describes one of its own endpoints. EndpointMatchTable keeps what matching
 * needs and reports every compatible (writer, reader) pair that involves a
 * local endpoint.
 *
 * Storage
 * -------
 * Only pairs with a local endpoint are ever wired, so the table keeps two
 * kinds of record:
 *
 *   Local endpoints   32 octets: the GUID, QoS, the 32-bit keys of the
 *                     topic and type names, and the offsets of the full names
 *                     and of any USER_DATA string in a StringArena of
 *                     RTPS_LOCAL_NAME_BYTES, which packs them end to end and
 *                     keeps a string endpoints share once.
 *                     At most RTPS_MAX_LOCAL_WRITERS writers and
 *                     RTPS_MAX_LOCAL_READERS readers.
 *   Remote endpoints  16 octets: EntityId, QoS, a 32-bit key of the topic
 *                     name and one of the type name (name_key()), and the
 *                     index of the endpoint's origin. No names. At most
 *                     RTPS_MAX_DISCOVERED_WRITERS writers and
 *                     RTPS_MAX_DISCOVERED_READERS readers, in MovingTables:
 *                     a static block of RTPS_DISCOVERED_*_BLOCK records,
 *                     then heap blocks as endpoints are discovered.
 *   Origins           16 octets: a GUID prefix and, for endpoints that
 *                     announced locators of their own, the handle of a
 *                     locator list. At most RTPS_MAX_REMOTE_ORIGINS.
 *   Locator lists     the UDP locators an endpoint announced when they are
 *                     not its participant's defaults. At most
 *                     RTPS_MAX_REMOTE_LOCATOR_LISTS.
 *
 * Those handles are one octet while their table's budget is below 255 and two
 * above it (TableIndex), where a remote endpoint takes 20 octets and an
 * origin 18.
 *
 * Origins and locator lists are StableTables: a remote endpoint holds its
 * origin's handle and an origin its list's, so neither entry moves while it
 * is held. Each starts with a static block of RTPS_REMOTE_ORIGINS_BLOCK
 * (RTPS_REMOTE_LOCATOR_LISTS_BLOCK) entries and takes heap blocks as they
 * fill.
 *
 * The endpoints of one participant share its GUID prefix and nearly all
 * announce its default unicast locators (Fast DDS and Rosette list them,
 * Cyclone DDS lists none), so they share one origin that keeps no locators:
 * they are reached at the defaults the SPDP peer table keeps for their
 * participant (RTPSParticipant resolves them),
 * and follow those defaults when an SPDP refresh changes them. The table
 * asks the participant for those defaults (set_participant_defaults()) and
 * compares an announced list with them once, when it is stored, by the
 * entry a proxy is addressed at (drop_participant_defaults()); a remote
 * endpoint's cost is then the same however many locators its participant
 * announced, and a participant adds one origin. Only an endpoint that
 * announces other locators, as a stock Fast DDS participant's
 * ros_discovery_info reader does, takes an origin with a locator list of its
 * own.
 * At most RTPS_MAX_REMOTE_ENDPOINT_LOCATORS UDP locators are kept, the most
 * reachable first: SedpReader ranks an announced list as it decodes it
 * (LocalSubnets::offer()), and add_writer() and add_reader() narrow it
 * (LocalSubnets::select()), as the SPDP peer table narrows a participant's
 * defaults, so an endpoint announcing those defaults keeps the same list.
 *
 * The arena is the one copy of a local endpoint's names: matching, count()
 * and a rebuilding SEDP writer (local_writer_data()) read them there. The
 * participant asks has_room_for_local() before it creates an endpoint, so a
 * full arena refuses the endpoint rather than leaving it unannounced.
 *
 * A remote endpoint is compared by name, exactly, against the local
 * endpoints when it is announced, while its full names are at hand (keys
 * first, then the names of the locals whose keys agree). A local
 * endpoint created later is compared against stored remote endpoints by
 * key. A false match needs the topic keys and the type keys of two distinct
 * endpoints to collide together (about 2^-64 per pair). Graph queries that
 * select by topic alone (count()) compare the topic key only, so a false
 * count needs a 32-bit collision (about 2^-32 per pair of topic names); a
 * count can be wrong in that case, a match cannot.
 *
 * Capacity
 * --------
 * A network can announce far more endpoints than a microcontroller can
 * record, and the announcements a participant needs are rarely the first to
 * arrive. While a remote table has room, every announcement is kept, so a
 * local endpoint created later still finds its peers and count() sees the
 * whole graph. When the table is full, an announcement that completes a
 * match with a local endpoint replaces a remote record that is in no match; an announcement that
 * completes none is not kept. Likewise, when it needs an origin, or an origin with a locator list,
 * and none is free, it frees such an origin none of whose endpoints is in a match, forgetting those
 * endpoints. A record in a match is never displaced, so matching never loses a pair it reported.
 * The table therefore needs room only for the remote endpoints the local
 * ones match; beyond that, what it keeps of the rest decides only what
 * count() sees and what a later local endpoint can match without a fresh
 * announcement.
 *
 * Matching rules (§8.5.5.1, p. 169)
 * ------------------------------------
 * Two endpoints match when ALL of the following hold:
 *
 *   1. topicName must be equal (case-sensitive). — §8.5.5.1, p. 169.
 *   2. typeName must be equal (case-sensitive). — §8.5.5.1, p. 169.
 *   3. Durability QoS compatibility (§8.5.5.1, p. 169; §7.6.3.4):
 *        writer.durabilityKind >= reader.durabilityKind
 *        (VOLATILE=0 < TRANSIENT_LOCAL=1 < TRANSIENT=2 < PERSISTENT=3)
 *   4. Reliability QoS compatibility (§8.5.5.1, p. 169; §7.6.3.3):
 *        if reader.reliability == RELIABLE
 *            then writer.reliability must also be RELIABLE.
 *        A BEST_EFFORT writer is incompatible with a RELIABLE reader.
 *
 * Callbacks
 * ---------
 * on_match(writer, reader, topic): a compatible pair was found; the owner
 *   (RTPSParticipant) adds the matching proxies and returns whether it could.
 * on_unmatch(writer_guid, reader_guid): a reported pair was dissolved.
 * on_change(): the set of known endpoints changed (one was recorded, its
 *   topic or type changed, or it was forgotten); the owner tells graph
 *   observers to re-query.
 *
 * Order
 * -----
 * The table keeps no order. Local endpoints take whatever slot is free;
 * remote endpoint records and pair records are packed, and forgetting one
 * moves the last record into its place.
 * So the order in which on_match and on_unmatch report pairs, including the
 * pairs one call reports or dissolves together, is unspecified, and an owner
 * must not depend on it. The one promise is the binding order of waiting
 * pairs, which follows their tickets (see Waiting matches).
 *
 * Waiting matches
 * ---------------
 * The owner binds a proxy from a fixed pool for every local half of a pair
 * (rtps/proxy_pool.hpp), and a pool can refuse. A refused pair keeps its
 * record, marked waiting, with the ticket it drew from a counter when it
 * was reported. It counts as a match for everything the table decides
 * (has_match_with(), displacement, dissolving), so a later unmatch still
 * pairs with its report. When a proxy frees, the owner calls
 * match_oldest_waiting(), which reports again the waiting pair with the
 * oldest ticket among those the owner says may now bind (set_may_match()).
 * A pair reported while an older waiting pair may bind waits behind it
 * rather than take the freed proxy first, so pairs bind in the order they
 * were reported.
 *
 * At most RTPS_MAX_WAITING_MATCHES records wait at once. A pair that would
 * wait beyond them is not recorded, and the owner binds no proxy for it, so
 * a topic many peers read cannot take the records that pairs which bind at
 * once need: an owner that sizes the table to its proxy pools plus
 * RTPS_MAX_WAITING_MATCHES always has a record for a pair that binds.
 *
 * Rescan
 * ------
 * A pair is derived, not announced: it exists because a stored local and a
 * stored remote endpoint are compatible. A pair turned away (waiting
 * matches full, or no free record) loses only its record; both endpoints
 * stay stored, and SEDP announces an endpoint again only when it changes.
 * So the table remembers only that some pair was turned away, and once a
 * record frees or a waiting pair binds, rescan_unrecorded() matches the
 * stored endpoints again and reports every compatible pair without a
 * record. A remote endpoint in no record is one that displacement may
 * clear for a newcomer (see Capacity); a pair whose endpoint was cleared is
 * found again only when that endpoint is announced again.
 *
 * Spec references (all OMG formal/2022-04-01)
 * -------------------------------------------
 *   DiscoveredWriterData       — §8.5.4.2, Table 8.78, p. 166
 *   DiscoveredReaderData       — §8.5.4.2, Table 8.79, p. 166
 *   Endpoint matching          — §8.5.5.1, p. 169
 *   Durability compatibility   — §7.6.3.4, p. 84 (QoS spec)
 *   Reliability compatibility  — §7.6.3.3, p. 83 (QoS spec)
 *   SEDP builtin endpoints     — §8.5.4.3, Table 8.80, p. 167
 */

#pragma once

#include <string.h>
#include "locator_ranking.hpp"
#include "moving_table.hpp"
#include "stable_table.hpp"
#include "string_arena.hpp"
#include "table_index.hpp"
#include "types.hpp"

namespace rosette::rtps {

// ============================================================
// Topic / type name storage
//
// No std::string: a name is a fixed-size NUL-terminated array. The spec
// sets no length limit, and ROS 2 service topics embed the node name
// (rq/<node>/set_parameters_atomicallyRequest), so 128 octets are kept by
// default. A name that does not fit is never truncated silently: the
// TopicName records that it was cut, the participant refuses to create a
// local endpoint with such a name, and the match table ignores a remote
// endpoint announced with one, so a cut name can never match by its prefix.
// ============================================================

#ifndef RTPS_MAX_TOPIC_NAME_LEN
#  define RTPS_MAX_TOPIC_NAME_LEN 128
#endif

struct TopicName {
    char str[RTPS_MAX_TOPIC_NAME_LEN] = {};
    bool truncated = false;   ///< The assigned name did not fit.

    /**
     * @brief Stores a NUL-terminated name.
     *
     * @param[in] s Name to store; null stores the empty name.
     * @return `true` when the whole name fits; `false` when it was cut to
     *   RTPS_MAX_TOPIC_NAME_LEN - 1 octets (fits() is then false).
     */
    bool assign(const char* s) noexcept {
        return assign(s, s ? static_cast<uint32_t>(strlen(s)) : 0u);
    }

    /**
     * @brief Stores a name of `len` octets that need not be NUL-terminated.
     *
     * @param[in] s   Name octets, as a PL_CDR string carries them.
     * @param[in] len Octets of `s`, without any terminating NUL.
     * @return As assign(const char*).
     */
    bool assign(const char* s, uint32_t len) noexcept {
        const uint32_t n = len < RTPS_MAX_TOPIC_NAME_LEN ? len : RTPS_MAX_TOPIC_NAME_LEN - 1u;
        if (n > 0u) memcpy(str, s, n);
        str[n] = '\0';
        truncated = n < len;
        return !truncated;
    }

    /// @brief True when the stored name is the whole name that was assigned.
    bool fits() const noexcept { return !truncated; }

    bool operator==(const TopicName& o) const noexcept {
        // Case-sensitive comparison — §8.5.5.1, p. 169.
        return strcmp(str, o.str) == 0;
    }
    bool operator!=(const TopicName& o) const noexcept { return !(*this == o); }
    bool empty() const noexcept { return str[0] == '\0'; }
};

// ============================================================
// §8.5.4.2  DiscoveredWriterData — Table 8.78, p. 166
//
// Attributes announced by a remote writer via SEDP.
// writerProxy carries the locators needed to address the writer.
// ============================================================

struct DiscoveredWriterData {
    Guid            writerGuid         = GUID_UNKNOWN;
    TopicName       topicName          = {};
    TopicName       typeName           = {};
    ReliabilityKind reliabilityKind    = ReliabilityKind::BEST_EFFORT;
    DurabilityKind  durabilityKind     = DurabilityKind::VOLATILE;
    TopicKind       topicKind          = TopicKind::NO_KEY;
    /// USER_DATA QoS (DDS 1.4 §2.2.3.1), announced as PID_USER_DATA when
    /// non-null: a NUL-terminated string sent without its NUL. Set for a local
    /// endpoint only; the data borrows it, and SEDP does not decode it from
    /// remote announcements.
    const char*     userData = nullptr;

    // Locators at which the writer can be reached for data.
    // §8.5.4.2, Table 8.78: unicastLocatorList.
    Locator  unicastLocatorList[RTPS_MAX_LOCATORS_PER_PARTICIPANT] = {};
    uint8_t  unicastLocatorCount = 0;

    bool is_valid() const noexcept { return writerGuid != GUID_UNKNOWN; }
};

// ============================================================
// §8.5.4.2  DiscoveredReaderData — Table 8.79, p. 166
// ============================================================

struct DiscoveredReaderData {
    Guid            readerGuid         = GUID_UNKNOWN;
    TopicName       topicName          = {};
    TopicName       typeName           = {};
    ReliabilityKind reliabilityKind    = ReliabilityKind::BEST_EFFORT;
    DurabilityKind  durabilityKind     = DurabilityKind::VOLATILE;
    TopicKind       topicKind          = TopicKind::NO_KEY;
    bool            expectsInlineQos   = false;
    /// A local reader that pairs with remote writers only, never with a
    /// writer of its own participant (ReaderConfig::ignoresLocalWriters).
    /// Never on the wire; SEDP leaves it false for a remote reader.
    bool            ignoresLocalWriters = false;
    /// USER_DATA QoS (DDS 1.4 §2.2.3.1), announced as PID_USER_DATA when
    /// non-null: a NUL-terminated string sent without its NUL. Set for a local
    /// endpoint only; the data borrows it, and SEDP does not decode it from
    /// remote announcements.
    const char*     userData = nullptr;

    // Locators at which ACKNACK / NACK_FRAG are sent to the reader.
    Locator  unicastLocatorList[RTPS_MAX_LOCATORS_PER_PARTICIPANT] = {};
    uint8_t  unicastLocatorCount = 0;

    bool is_valid() const noexcept { return readerGuid != GUID_UNKNOWN; }
};

/**
 * @brief True when an offered (writer) QoS satisfies a requested (reader) QoS.
 *
 * @param[in] writer_reliability Writer's reliability kind.
 * @param[in] writer_durability  Writer's durability kind.
 * @param[in] reader_reliability Reader's reliability kind.
 * @param[in] reader_durability  Reader's durability kind.
 * @return `false` when a RELIABLE reader meets a BEST_EFFORT writer, or the
 *   writer's durability is below the reader's; `true` otherwise.
 *
 * Verification:
 * - Correct means: the request/offer rules of DDS 1.4 §2.2.3 hold.
 * - Covered by: TC-SEDP-8.5.5.1-002, TC-SEDP-8.5.5.1-003.
 *
 * References:
 * - OMG DDSI-RTPS 2.5 §8.5.5.1; OMG DDS 1.4 §2.2.3.4 (DURABILITY),
 *   §2.2.3.14 (RELIABILITY)
 */
inline bool qos_compatible(ReliabilityKind writer_reliability,
                           DurabilityKind  writer_durability,
                           ReliabilityKind reader_reliability,
                           DurabilityKind  reader_durability) noexcept
{
    if (reader_reliability == ReliabilityKind::RELIABLE &&
        writer_reliability != ReliabilityKind::RELIABLE) {
        return false;
    }
    return static_cast<uint32_t>(writer_durability) >=
           static_cast<uint32_t>(reader_durability);
}

/// @brief qos_compatible() for two discovered endpoints.
inline bool qos_compatible(const DiscoveredWriterData& writer,
                           const DiscoveredReaderData& reader) noexcept
{
    return qos_compatible(writer.reliabilityKind, writer.durabilityKind,
                          reader.reliabilityKind, reader.durabilityKind);
}

/**
 * @brief 32-bit FNV-1a hash of a topic or type name.
 *
 * The key a remote endpoint's topic and type are remembered by (see the
 * file comment). A 32-bit multiply is one instruction on every supported
 * core, including the Cortex-M0+.
 *
 * @param[in] name Null-terminated name; null hashes as the empty name.
 * @return The key; equal names always give equal keys.
 *
 * Verification:
 * - Correct means: the FNV-1a test vectors hold (the empty name gives the
 *   offset basis 0x811C9DC5, "a" gives 0xE40C292C).
 * - Covered by: TC-SEDP-8.5.5.1-007.
 *
 * References:
 * - Fowler, Noll, Vo: FNV-1a, 32-bit parameters (IETF draft-eastlake-fnv)
 */
uint32_t name_key(const char* name) noexcept;

// Remote writers and readers recorded from SEDP. When a table is full, only
// an endpoint that completes a match with a local one is admitted, in place
// of one that completes none (see Capacity in the file comment).
#ifndef RTPS_MAX_DISCOVERED_WRITERS
#  define RTPS_MAX_DISCOVERED_WRITERS 8
#endif
#ifndef RTPS_MAX_DISCOVERED_READERS
#  define RTPS_MAX_DISCOVERED_READERS 8
#endif
// Remote writer (reader) records held in the table itself; further blocks of
// this size come from the heap as endpoints are discovered, up to the
// RTPS_MAX_DISCOVERED_* budget. The default, the whole budget, is one static
// table that never allocates. Smaller, it must be a power of two; the budget
// need not be a multiple of it.
#ifndef RTPS_DISCOVERED_WRITERS_BLOCK
#  define RTPS_DISCOVERED_WRITERS_BLOCK RTPS_MAX_DISCOVERED_WRITERS
#endif
#ifndef RTPS_DISCOVERED_READERS_BLOCK
#  define RTPS_DISCOVERED_READERS_BLOCK RTPS_MAX_DISCOVERED_READERS
#endif
#ifndef RTPS_MAX_LOCAL_ENDPOINTS
#  define RTPS_MAX_LOCAL_ENDPOINTS 8
#endif
/// Local writers and readers recorded. A participant needs one record per
/// user writer (reader) it can create, so these follow its writer and reader
/// tables rather than the larger of the two.
#ifndef RTPS_MAX_LOCAL_WRITERS
#  define RTPS_MAX_LOCAL_WRITERS RTPS_MAX_LOCAL_ENDPOINTS
#endif
#ifndef RTPS_MAX_LOCAL_READERS
#  define RTPS_MAX_LOCAL_READERS RTPS_MAX_LOCAL_ENDPOINTS
#endif
/// The average octets one local endpoint's names take (strlen(topic) +
/// strlen(type) + 2), which sizes the default name arena. ROS 2 entries run
/// to about 40-110 octets with a short node name: rt/rosout takes 42, a
/// node's parameter services 86-107 (rq/<node>/get_parametersRequest with
/// rcl_interfaces::srv::dds_::GetParameters_Request_ is 86), and a node of 59
/// topics, services and actions under <node>/<area>/ averages 95, or 89 once
/// the names its endpoints share are stored once. 128 leaves a third above
/// that average, and is half of the 2 * RTPS_MAX_TOPIC_NAME_LEN one endpoint
/// can take at most.
#ifndef RTPS_LOCAL_NAME_BYTES_PER_ENDPOINT
#  define RTPS_LOCAL_NAME_BYTES_PER_ENDPOINT 128
#endif
/// Octets for the names of every local endpoint at once. The arena is
/// shared, so one endpoint with long names fits as long as the total does.
/// When it does not, creating the endpoint fails and logs
/// RTPS_LOCAL_NAME_BYTES; a build that knows its names sets their total
/// instead (rmw_rosette: RMW_ROSETTE_LOCAL_NAME_BYTES).
#ifndef RTPS_LOCAL_NAME_BYTES
#  define RTPS_LOCAL_NAME_BYTES \
      ((RTPS_MAX_LOCAL_WRITERS + RTPS_MAX_LOCAL_READERS) * RTPS_LOCAL_NAME_BYTES_PER_ENDPOINT)
#endif
/// UDP locators kept per remote endpoint, as the SPDP peer record keeps
/// RTPS_MAX_PEER_LOCATORS. Equal limits let an endpoint announcing its
/// participant's defaults compare equal to them, so it keeps no list of its
/// own (see Storage in the file comment).
#ifndef RTPS_MAX_REMOTE_ENDPOINT_LOCATORS
#  define RTPS_MAX_REMOTE_ENDPOINT_LOCATORS 2
#endif
/// Distinct (GUID prefix, announced locators) pairs among the stored remote
/// endpoints. One per remote participant covers every stack this one
/// interoperates with (see Storage in the file comment).
#ifndef RTPS_MAX_REMOTE_ORIGINS
#  define RTPS_MAX_REMOTE_ORIGINS RTPS_MAX_PEERS
#endif
static_assert(RTPS_MAX_REMOTE_ORIGINS >= 1 && RTPS_MAX_REMOTE_ORIGINS <= kMaxTableBudget,
              "RTPS_MAX_REMOTE_ORIGINS must leave a 16-bit index free");
/// Origins whose endpoints announced locators other than their participant's
/// defaults. Stock Fast DDS gives each participant's ros_discovery_info reader
/// a unicast port of its own, so every Fast DDS peer holds one list; a reader
/// that finds none free stays unmatched. Rosette and Cyclone DDS endpoints use
/// their participant's defaults and hold none.
#ifndef RTPS_MAX_REMOTE_LOCATOR_LISTS
#  define RTPS_MAX_REMOTE_LOCATOR_LISTS 4
#endif
static_assert(RTPS_MAX_REMOTE_LOCATOR_LISTS >= 1
                  && RTPS_MAX_REMOTE_LOCATOR_LISTS <= kMaxTableBudget,
              "RTPS_MAX_REMOTE_LOCATOR_LISTS must leave a 16-bit index free");
/// Origins (locator lists) in the static block of their table; heap blocks of
/// the same size follow up to the budget. Each defaults to its whole budget,
/// one static table that never allocates. Smaller, it must be a power of two
/// that divides the budget.
#ifndef RTPS_REMOTE_ORIGINS_BLOCK
#  define RTPS_REMOTE_ORIGINS_BLOCK RTPS_MAX_REMOTE_ORIGINS
#endif
#ifndef RTPS_REMOTE_LOCATOR_LISTS_BLOCK
#  define RTPS_REMOTE_LOCATOR_LISTS_BLOCK RTPS_MAX_REMOTE_LOCATOR_LISTS
#endif
// Pairs that wait for a proxy at once (see Waiting matches in the file
// comment). A pair that would wait beyond this many is not recorded.
#ifndef RTPS_MAX_WAITING_MATCHES
#  define RTPS_MAX_WAITING_MATCHES 8
#endif
// Writer-reader pairs tracked at once. Only pairs that involve a local
// endpoint are tracked, so this scales with local endpoints times their
// matched peers rather than with the whole graph. A participant needs one
// record per proxy in its pools plus RTPS_MAX_WAITING_MATCHES, and checks
// that it has them (rtps/participant.hpp).
#ifndef RTPS_MAX_MATCH_RECORDS
#  define RTPS_MAX_MATCH_RECORDS \
      (RTPS_MAX_DISCOVERED_WRITERS * RTPS_MAX_DISCOVERED_READERS + RTPS_MAX_WAITING_MATCHES)
#endif
// Records held statically; the table takes more from the heap, a block of this
// many at a time, up to RTPS_MAX_MATCH_RECORDS. Equal to it, the table never
// touches the heap; smaller, it must be a power of two.
#ifndef RTPS_MATCH_RECORDS_BLOCK
#  define RTPS_MATCH_RECORDS_BLOCK RTPS_MAX_MATCH_RECORDS
#endif
static_assert(RTPS_MAX_WAITING_MATCHES < RTPS_MAX_MATCH_RECORDS,
              "RTPS_MAX_WAITING_MATCHES leaves no record for a pair that binds");

/// One side of a matched pair, as on_match reports it.
struct MatchedEndpoint {
    Guid           guid             = GUID_UNKNOWN;
    /// Announced unicast locators; none (count 0) means the endpoint is
    /// reached at its participant's default unicast locators (§8.5.3.2),
    /// because it announced none or announced exactly those.
    /// Owned by a locator list of the table, which stays in place while the
    /// pair is reported: the table dissolves the pair before it releases the
    /// list's origin (unmatch_if_relocated()), so a proxy may refer to them.
    const Locator* locators         = nullptr;
    uint8_t        locatorCount     = 0;
    bool           expectsInlineQos = false;   ///< Readers only.
    /// The endpoint's announced RELIABILITY kind. A writer serves each reader
    /// by the weaker of the two kinds (StatefulWriter::matched_reader_add()).
    ReliabilityKind reliability = ReliabilityKind::BEST_EFFORT;
};

/**
 * @brief Receives each endpoint's names as the match table learns them.
 *
 * The table keeps remote endpoints as name keys and forgets the names. An owner
 * that must list them registers this observer and stores what it needs; the
 * table itself still allocates nothing. Every callback runs on the thread
 * driving the participant, which holds the participant lock.
 *
 * The observer sees every endpoint SEDP has delivered from a live peer, not
 * only those the table holds: a peer the participant parks
 * (RTPSParticipant::park_peer()) leaves the table but stays alive, so the
 * observer is not told and its endpoints remain listed. A peer still waiting
 * for an active slot has had no SEDP read from it, so the observer hears of
 * its endpoints once the peer is first activated.
 *
 * - `on_endpoint` fires for every valid local or remote endpoint, including
 *   one the table has no room for, and again for a repeated announcement. It
 *   carries the reliability and durability the announcement offers or requests.
 * - `on_endpoint_gone` fires for each endpoint its participant withdraws.
 * - `on_participant_gone` is the one notice that a participant left, for all
 *   of its endpoints.
 * - `on_participant_refreshing` fires when a parked participant is
 *   reactivated: its SEDP announcers replay every endpoint still alive, but an
 *   endpoint withdrawn while it was parked is skipped, not withdrawn again.
 *   The observer marks the participant's endpoints as unconfirmed, and each
 *   replayed `on_endpoint` confirms one.
 * - `on_participant_refreshed` fires once the replay is complete; the
 *   observer forgets every endpoint of the participant still unconfirmed.
 *
 * Either refresh callback may be null; the participant then tracks no refresh.
 */
struct GraphEndpointObserver {
    void* user = nullptr;
    void (*on_endpoint)(void* user, const Guid& guid, const char* topic, const char* type,
                        bool is_writer, ReliabilityKind reliability,
                        DurabilityKind durability) noexcept = nullptr;
    void (*on_endpoint_gone)(void* user, const Guid& guid) noexcept = nullptr;
    void (*on_participant_gone)(void* user, const GuidPrefix& prefix) noexcept = nullptr;
    void (*on_participant_refreshing)(void* user, const GuidPrefix& prefix) noexcept = nullptr;
    void (*on_participant_refreshed)(void* user, const GuidPrefix& prefix) noexcept = nullptr;
};

/**
 * @brief Endpoints known to a participant, and the pairs among them that match.
 *
 * See the file comment for what is stored and how matching works. The
 * table is filled by SEDP (remote endpoints) and by the participant (its
 * own endpoints); it tells local from remote by the participant's GUID
 * prefix (set_local_prefix()), and matches nothing until that is set.
 */
class EndpointMatchTable {
public:
    /// A writer-reader pair became compatible, or a waiting pair is offered
    /// again. `topic` is the topic name of the pair's local endpoint, valid
    /// for the call. Returns `true` when every local endpoint of the pair
    /// holds a proxy for its partner, `false` when the pair waits for one.
    /// The pair is already recorded, and counts as matched and not waiting,
    /// while the callback runs. The callback must not add or remove endpoints
    /// or pairs in this table: the table holds the pair's record across the
    /// call, and removing a pair moves records.
    using OnMatch = bool (*)(const MatchedEndpoint& writer, const MatchedEndpoint& reader,
                             const char* topic, void* user_data) noexcept;

    /// Whether the owner could now bind every local half of the waiting pair
    /// (`writer_guid`, `reader_guid`) that holds no proxy yet.
    using MayMatch = bool (*)(const Guid& writer_guid, const Guid& reader_guid,
                              void* user_data) noexcept;

    /// A previously reported pair was dissolved.
    using OnUnmatch = void (*)(const Guid& writer_guid,
                               const Guid& reader_guid,
                               void* user_data) noexcept;

    /// The set of known endpoints changed.
    using OnChange  = void (*)(void* user_data) noexcept;

    /// Sets `locators` and `count` to the default unicast locators the SPDP
    /// peer table keeps for the participant with GUID prefix `prefix`;
    /// returns `false`, leaving them alone, when it keeps no such participant.
    using ParticipantDefaults = bool (*)(const GuidPrefix& prefix, const Locator*& locators,
                                         uint8_t& count, void* user_data) noexcept;

    EndpointMatchTable(OnMatch   on_match   = nullptr,
                       OnUnmatch on_unmatch = nullptr,
                       void*     user_data  = nullptr,
                       OnChange  on_change  = nullptr) noexcept
        : on_match_(on_match)
        , on_unmatch_(on_unmatch)
        , on_change_(on_change)
        , user_data_(user_data)
    {}

    /**
     * @brief Sets the addresses remote endpoint locator lists are ranked against.
     *
     * @param[in] subnets This participant's addresses; must outlive the
     *   table. Until it is set, lists are ranked against no addresses, which
     *   keeps every usable locator in announced order.
     */
    void set_local_subnets(const LocalSubnets& subnets) noexcept { subnets_ = &subnets; }

    /// @brief The addresses remote endpoint locator lists are ranked against.
    const LocalSubnets& local_subnets() const noexcept { return *subnets_; }

    /**
     * @brief Sets where the table finds a remote participant's default unicast locators.
     *
     * add_writer() and add_reader() compare a remote endpoint's kept
     * locators with its participant's defaults; when they are equal the
     * endpoint keeps no list and is reported with none, so the owner reaches
     * it at the defaults (see Storage in the file comment).
     *
     * @param[in] defaults The lookup, called with this table's user_data;
     *   null (the default) treats every announced list as the endpoint's own.
     */
    void set_participant_defaults(ParticipantDefaults defaults) noexcept {
        participant_defaults_ = defaults;
    }

    /// @brief Sets the owner's test for whether a waiting pair could bind now.
    /// Without it, a waiting pair never binds again and a new pair never waits behind one.
    void set_may_match(MayMatch may_match) noexcept { may_match_ = may_match; }

    /// @brief Sets the GUID prefix that marks an endpoint as local.
    void set_local_prefix(const GuidPrefix& prefix) noexcept {
        local_prefix_ = prefix;
        has_local_prefix_ = true;
    }

    /**
     * @brief Records a writer and reports every local pair it now completes.
     *
     * A local writer is compared with every local reader by name and with
     * every remote reader by topic and type key (name_key()); a remote
     * writer is compared with every local reader by name. A local reader
     * recorded with DiscoveredReaderData::ignoresLocalWriters pairs with no
     * local writer, whichever of the two is added first. Adding a known
     * GUID updates its record and reports only pairs not reported before.
     * A writer whose topic or type name did not fit a TopicName is ignored.
     * When the remote writer table is full, a remote writer that pairs with
     * a local reader displaces a remote writer in no match, and one that
     * pairs with none is not kept (see Capacity in the file comment).
     * on_change fires when the writer is new or its topic or type changed.
     *
     * @param[in] wd The writer; for a remote writer, as SEDP announced it.
     *
     * Verification:
     * - Correct means: every compatible pair with a local endpoint is
     *   reported exactly once until it is dissolved; remote-remote pairs
     *   never are; a full table still admits a remote endpoint that
     *   completes a match unless every stored record is in one; a reader
     *   that ignores local writers is paired with remote writers alone.
     * - Covered by: TC-SEDP-8.5.5.1-001..005, TC-SEDP-8.5.5.1-008,
     *   TC-SEDP-8.5.5.1-009, TC-SEDP-8.5.5.1-018, TC-SEDP-8.5.4-002.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.5.1
     */
    void add_writer(const DiscoveredWriterData& wd) noexcept;

    /// @brief As add_writer(), for a reader.
    void add_reader(const DiscoveredReaderData& rd) noexcept;

    /**
     * @brief Registers the observer told about every endpoint's names.
     *
     * @param[in] observer Observer that outlives the table, or null for none.
     *
     * Verification:
     * - Correct means: a local or remote endpoint is reported before matching,
     *   and each withdrawal and departed participant is reported.
     * - Covered by: rmw_rosette/test/test_graph_cache.cpp.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4 (SEDP)
     */
    void set_graph_endpoint_observer(const GraphEndpointObserver* observer) noexcept {
        graph_observer_ = observer;
    }

    /**
     * @brief Whether a new local endpoint with these names can be recorded.
     *
     * The participant asks before it creates a local writer or reader, so an
     * endpoint the table could not record (and SEDP could therefore not
     * announce) is never created. A record is needed in the writer or reader
     * table, and the strings the arena does not hold yet must fit its free
     * octets.
     *
     * @param[in] topic     The endpoint's topic name.
     * @param[in] type      The endpoint's type name.
     * @param[in] user_data The endpoint's USER_DATA string, or null for none.
     * @param[in] is_writer `true` for a writer, `false` for a reader.
     * @return `true` when add_writer() (add_reader()) would record it.
     *
     * Verification:
     * - Correct means: true exactly when a free record exists and
     *   StringArena::cost() of each distinct string among the topic, the
     *   type and the USER_DATA is at most the free octets; the
     *   participant's create_writer() and create_reader() return null
     *   otherwise.
     * - Covered by: TC-SEDP-8.5.5.1-015, TC-PART-8.5.1-012.
     */
    bool has_room_for_local(const TopicName& topic, const TopicName& type, const char* user_data,
                            bool is_writer) const noexcept;

    /// @brief Octets the local endpoints' names take in the arena (RTPS_LOCAL_NAME_BYTES).
    uint32_t local_name_bytes_used() const noexcept { return names_.used(); }

    /// @brief Forgets a writer and reports every pair it was part of as dissolved.
    void remove_writer(const Guid& writer_guid) noexcept;

    /// @brief Forgets a reader and reports every pair it was part of as dissolved.
    void remove_reader(const Guid& reader_guid) noexcept;

    /**
     * @brief Whether a reader of participant `reader_prefix` waits to match local writer
     * `writer_guid`.
     *
     * A waiting pair is compatible but holds no proxy yet, so the writer
     * cannot see its reader among its matched proxies. A writer that must
     * know whether a participant still expects its samples asks here.
     *
     * @param[in] writer_guid   GUID of the local writer.
     * @param[in] reader_prefix GUID prefix of the remote participant.
     * @return `true` when a waiting record pairs the writer with a reader of that participant.
     *
     * Verification:
     * - Correct means: true exactly while a record of the writer with such a reader is marked
     *   waiting; false once it binds or is dissolved.
     * - Covered by: TC-SWR-8.4.7-010.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4 (endpoint matching)
     */
    bool has_waiting_reader(const Guid& writer_guid,
                            const GuidPrefix& reader_prefix) const noexcept;

    /**
     * @brief Forgets every endpoint of a departed participant (§8.5.3.2).
     *
     * The graph observer is told once, through `on_participant_gone`, and every
     * pair the participant's endpoints were part of is reported as dissolved.
     *
     * @param[in] gone_prefix GUID prefix of the participant whose lease
     *   expired or that disposed itself.
     *
     * Verification:
     * - Correct means: no endpoint of the participant remains, each of its
     *   pairs is unmatched, and the observer hears of the departure once.
     * - Covered by: TC-SEDP-8.5.4-014, TC-PART-8.5.3-015.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.3.2 (participant lease)
     */
    void remove_participant(const GuidPrefix& gone_prefix) noexcept;

    /**
     * @brief Forgets every endpoint of a participant that stays alive.
     *
     * RTPSParticipant::park_peer() releases a settled peer's records and pairs
     * to make room for another peer. Unlike remove_participant(), the graph
     * observer is not told: the peer's endpoints still exist on the network,
     * and reactivating the peer replays them (participant_refreshing()).
     *
     * @param[in] prefix GUID prefix of the participant being parked.
     *
     * Verification:
     * - Correct means: as remove_participant() for the table and its pairs:
     *   each pair with the participant on either side, bound or waiting, is
     *   reported unmatched once and no other pair is, and on_change fires
     *   once per forgotten endpoint; the graph observer receives no callback.
     *   Its cost is one pass over the pairs, whatever the endpoint count.
     * - Covered by: TC-SEDP-8.5.5.1-017, TC-PART-8.5.3-015.
     *
     * References:
     * - docs/design/two_tier_peer_table.md
     */
    void release_participant(const GuidPrefix& prefix) noexcept;

    /**
     * @brief Tells the graph observer that a parked participant's endpoints are being replayed.
     *
     * @param[in] prefix GUID prefix of the participant just reactivated.
     * @return `true` when the observer tracks refreshes, and so expects
     *   participant_refreshed() once the replay is complete; `false` when it
     *   does not, and the caller need not watch the replay.
     */
    bool participant_refreshing(const GuidPrefix& prefix) noexcept;

    /**
     * @brief Whether the graph observer tracks refreshes of reactivated participants.
     *
     * A firmware build registers no observer, so no refresh is ever under way
     * and the participant skips looking for one to finish.
     *
     * @return `true` exactly when participant_refreshing() would return `true`.
     */
    bool tracks_refreshes() const noexcept {
        return graph_observer_ != nullptr && graph_observer_->on_participant_refreshing != nullptr
               && graph_observer_->on_participant_refreshed != nullptr;
    }

    /// @brief Tells the graph observer that a reactivated participant's replay is complete.
    void participant_refreshed(const GuidPrefix& prefix) noexcept;

    /**
     * @brief True when a remote participant has an endpoint in a match that counts.
     *
     * The participant keeps a peer active while this is true and may park it
     * otherwise (RTPSParticipant::peer_idleness()). A match with
     * `except_local` does not count: that is the endpoint every participant
     * on the network matches, such as `ros_discovery_info` for ROS 2, whose
     * readers are served by reactivating parked peers instead.
     *
     * @param[in] prefix       GUID prefix of the remote participant.
     * @param[in] except_local A local endpoint whose matches are ignored, or
     *   GUID_UNKNOWN to count every match.
     * @return `true` when some active match pairs an endpoint of `prefix`
     *   with a local endpoint other than `except_local`.
     *
     * Verification:
     * - Correct means: only matches naming `prefix` count, and a peer whose
     *   only match is with `except_local` reports false.
     * - Covered by: TC-PART-8.5.3-012.
     */
    bool has_match_with(const GuidPrefix& prefix, const Guid& except_local) const noexcept;

    /**
     * @brief Reports again the oldest waiting pair the owner may now bind.
     *
     * A pair whose proxy a pool refused waits in its record (see Waiting
     * matches in the file comment). The owner calls this after a proxy
     * frees; it binds at most one pair per call, so the work a single call
     * does, one TRANSIENT_LOCAL replay at most, stays bounded, and the owner
     * calls again while calls succeed.
     *
     * Among waiting records for which the owner's MayMatch holds, the one with the
     * oldest ticket is described from the stored
     * endpoints exactly as report() first described it and passed to
     * on_match; its waiting mark follows what on_match returns. Records whose
     * endpoint cannot bind yet are skipped, so a full endpoint does not hold
     * up a pair of another endpoint.
     *
     * @return `true` when a waiting pair bound, so another may bind too;
     *   `false` when no waiting pair could.
     *
     * Verification:
     * - Correct means: the bound pair is the oldest waiting one MayMatch
     *   accepts; at most one pair binds per call; a pair that binds again
     *   is reported to on_match with the same locators and topic as when
     *   first reported, and is never reported twice while bound.
     * - Covered by: TC-PART-8.4.1.4-001, TC-PART-8.4.1.4-002, TC-PART-8.4.1.4-003.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_add), §8.4.7.4 (matched_writer_add)
     */
    bool match_oldest_waiting() noexcept;

    /// @brief Whether a pair was turned away and a record or waiting place has
    /// freed since, so rescan_unrecorded() may now record it.
    bool rescan_due() const noexcept { return turned_away_ && room_freed_; }

    /**
     * @brief Reports again the compatible pairs that have no record.
     *
     * A pair turned away by a full record table or full waiting matches has
     * no record, and nothing announces it again (see Rescan in the file
     * comment). The owner calls this when rescan_due(); it walks every local
     * endpoint against the stored endpoints of the other kind and reports
     * each compatible pair through report(), which records it, binds it, or
     * turns it away again under the usual rules.
     *
     * The walk stops after the first pair that binds, so one call replays at
     * most one TRANSIENT_LOCAL history, and the rescan stays due so the next
     * call resumes; pairs already recorded cost one record scan each. A walk
     * that binds nothing ends the rescan until a pair is turned away and room
     * frees again. Cost: O(local × stored endpoints × match records).
     *
     * Verification:
     * - Correct means: after room frees, every compatible pair without a
     *   record is reported once per walk; a pair reported again keeps the
     *   order rules of report() (it queues behind older waiting pairs); a
     *   call binds at most one pair; with nothing turned away, no walk runs.
     * - Covered by: TC-PART-8.4.1.4-005.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.5.1 (matching discovered endpoints),
     *   §8.4.1.4 (matched_reader_add), §8.4.7.4 (matched_writer_add)
     */
    void rescan_unrecorded() noexcept;

    /**
     * @brief Counts the known writers or readers on one topic.
     *
     * Answers the graph queries rmw_count_publishers() and
     * rmw_count_subscribers() ask: every endpoint on the topic counts,
     * local or remote, whatever its type or QoS. Local endpoints are
     * compared by name; remote endpoints by topic key, which is exact
     * unless two topic names share a 32-bit key (see the file comment).
     *
     * @param[in] topic   Null-terminated topic name, as SEDP announces it
     *   (for ROS, the mangled name, e.g. "rt/chatter").
     * @param[in] writers `true` to count writers; `false` to count readers.
     * @return Endpoints on `topic` in the table. A remote endpoint the
     *   table had no room for (RTPS_MAX_DISCOVERED_WRITERS/READERS), or
     *   displaced to make room for one that completes a match, is not
     *   counted.
     *
     * Verification:
     * - Correct means: local and remote endpoints on the topic are counted
     *   once each, endpoints on other topics are not, and a forgotten
     *   endpoint no longer counts.
     * - Covered by: TC-SEDP-8.5.4-014.
     *
     * References:
     * - rmw/rmw.h (Humble), `rmw_count_publishers`, `rmw_count_subscribers`
     */
    uint32_t count(const char* topic, bool writers) const noexcept;

    /**
     * @brief Fills the discovery data of a local writer the table holds.
     *
     * Lets SEDP rebuild a local writer's announcement from the record kept
     * here for matching instead of storing its own copy (see
     * LocalEndpointSource in sedp.hpp). The table keeps no locators, so
     * `out` carries none; the caller adds the participant's.
     *
     * @param[in]  guid A local writer's GUID.
     * @param[out] out  Its GUID, topic and type names, reliability,
     *   durability, and USER_DATA; written only when the writer is found.
     *   `out.userData` points into the table and is valid until the next
     *   local endpoint is added or removed.
     * @return `false` when the table holds no local writer with that GUID.
     *
     * Verification:
     * - Correct means: the fields equal those of the DiscoveredWriterData
     *   add_writer() recorded.
     * - Covered by: TC-SEDP-8.5.4-017, TC-SEDP-9.6.3.2-005.
     */
    bool local_writer_data(const Guid& guid, DiscoveredWriterData& out) const noexcept;

    /// @brief As local_writer_data(), for a local reader; also fills expectsInlineQos and
    /// ignoresLocalWriters.
    bool local_reader_data(const Guid& guid, DiscoveredReaderData& out) const noexcept;

private:
    using Names = StringArena<RTPS_LOCAL_NAME_BYTES>;

    struct LocalEndpoint {
        Guid     guid = GUID_UNKNOWN;
        uint32_t topicKey = 0;          ///< name_key() of the topic name.
        uint32_t typeKey = 0;           ///< name_key() of the type name.
        uint16_t topic = Names::kNone;  ///< Topic name in names_.
        uint16_t type = Names::kNone;   ///< Type name in names_.
        uint16_t userData = Names::kNone;  ///< USER_DATA string in names_, or kNone.
        uint8_t  reliability = 1u;      ///< ReliabilityKind.
        /// DurabilityKind in the low bits, kIgnoresLocalWriters and
        /// kExpectsInlineQos above them: one octet, so the record stays 32
        /// octets with userData.
        uint8_t  flags = 0u;

        static constexpr uint8_t kExpectsInlineQos = 0x80u;
        /// A reader that pairs with remote writers only.
        static constexpr uint8_t kIgnoresLocalWriters = 0x40u;
        static constexpr uint8_t kDurabilityMask = 0x3Fu;

        static uint8_t make_flags(DurabilityKind durability, bool expects_inline_qos,
                                  bool ignores_local_writers) noexcept {
            return static_cast<uint8_t>(static_cast<uint8_t>(durability)
                                        | (expects_inline_qos ? kExpectsInlineQos : 0u)
                                        | (ignores_local_writers ? kIgnoresLocalWriters : 0u));
        }

        bool valid() const noexcept { return guid != GUID_UNKNOWN; }

        ReliabilityKind reliability_kind() const noexcept {
            return static_cast<ReliabilityKind>(reliability);
        }

        DurabilityKind durability_kind() const noexcept {
            return static_cast<DurabilityKind>(flags & kDurabilityMask);
        }

        bool expects_inline_qos() const noexcept { return (flags & kExpectsInlineQos) != 0u; }

        bool ignores_local_writers() const noexcept { return (flags & kIgnoresLocalWriters) != 0u; }
    };

    static_assert(sizeof(LocalEndpoint) == 32u, "a local endpoint record is 32 octets");

    /// @brief The topic name of a stored local endpoint.
    const char* topic_of(const LocalEndpoint& l) const noexcept { return names_.str(l.topic); }

    /// @brief The type name of a stored local endpoint.
    const char* type_of(const LocalEndpoint& l) const noexcept { return names_.str(l.type); }

    /// @brief The USER_DATA string of a stored local endpoint, or null when it has none.
    const char* user_data_of(const LocalEndpoint& l) const noexcept {
        return l.userData == Names::kNone ? nullptr : names_.str(l.userData);
    }

    /// @brief True when stored local endpoint @p l has exactly these names; keys are compared
    /// first, so the names are read only for an endpoint that very likely matches.
    bool has_names(const LocalEndpoint& l, uint32_t topic_key, const char* topic, uint32_t type_key,
                   const char* type) const noexcept {
        return l.topicKey == topic_key && l.typeKey == type_key && strcmp(topic_of(l), topic) == 0
               && strcmp(type_of(l), type) == 0;
    }

    /// @brief True when two stored local endpoints have the same topic and type names: the
    /// arena keeps one copy of each name, so equal names are equal offsets.
    static bool same_names(const LocalEndpoint& a, const LocalEndpoint& b) noexcept {
        return a.topic == b.topic && a.type == b.type;
    }

    /// @brief Octets the arena needs to store @p topic, @p type and @p user_data (null for
    /// none), sharing the strings it holds.
    uint32_t names_cost(const char* topic, const char* type, const char* user_data) const noexcept {
        const bool user_data_new =
            user_data != nullptr && strcmp(user_data, topic) != 0 && strcmp(user_data, type) != 0;
        return names_.cost(topic) + (strcmp(topic, type) == 0 ? 0u : names_.cost(type))
               + (user_data_new ? names_.cost(user_data) : 0u);
    }

    /// @brief True when stored local endpoint @p l has exactly USER_DATA @p user_data.
    bool has_user_data(const LocalEndpoint& l, const char* user_data) const noexcept {
        const char* stored = user_data_of(l);
        return stored == nullptr || user_data == nullptr ? stored == user_data
                                                         : strcmp(stored, user_data) == 0;
    }

    /**
     * @brief Records a local writer or reader, its strings in the arena.
     *
     * The record is the one already stored for `guid`, else a free one. A
     * stored endpoint whose names and USER_DATA are unchanged keeps them.
     * Otherwise the update is admitted when the new strings fit in the free
     * octets plus the octets the old ones free (reclaimable_bytes()), so a
     * rename fits a full arena whenever the final set of strings does. An
     * admitted update releases the old strings, then interns the new ones; a
     * refused update leaves the record and the arena as they were, and an
     * old string another record still uses stays in the arena.
     *
     * @param[in,out] table     local_writers_ or local_readers_.
     * @param[in]     n         Entries in `table`.
     * @param[in]     endpoint  The record to store, its arena offsets ignored.
     * @param[in]     topic     The endpoint's topic name.
     * @param[in]     type      The endpoint's type name.
     * @param[in]     user_data The endpoint's USER_DATA string, or null for none.
     * @param[out]    is_change `true` when the endpoint is new or its strings changed.
     * @return The stored record, or null when no record or no arena room was free.
     *
     * Verification:
     * - Correct means: topic_of(), type_of() and user_data_of() of the
     *   record read the strings back, a string already in the arena is not
     *   stored again, and a refusal changes neither the table nor the arena.
     * - Covered by: TC-SEDP-8.5.5.1-014, TC-SEDP-8.5.5.1-015, TC-SEDP-8.5.5.1-016,
     *   TC-SEDP-9.6.3.2-005.
     */
    LocalEndpoint* store_local(LocalEndpoint* table, uint32_t n, const LocalEndpoint& endpoint,
                               const char* topic, const char* type, const char* user_data,
                               bool& is_change) noexcept;

    /// @brief Octets the arena frees when stored local endpoint @p slot is renamed to
    /// @p topic and @p type with @p user_data: its old strings that no other record refers to and
    /// that the new strings do not repeat.
    uint32_t reclaimable_bytes(const LocalEndpoint& slot, const char* topic, const char* type,
                               const char* user_data) const noexcept;

    /// @brief Frees a stored local endpoint and its names.
    void clear_local(LocalEndpoint& l) noexcept;

    /**
     * @brief Releases the strings a record no longer uses, unless another record still does.
     *
     * Each string is released only when no local writer or reader refers to
     * it, and every record's offsets above it are lowered. Offsets are
     * released highest first, so releasing one never moves the others.
     *
     * @param[in] topic     The released record's topic offset, or Names::kNone.
     * @param[in] type      The released record's type offset, or Names::kNone.
     * @param[in] user_data The released record's USER_DATA offset, or Names::kNone.
     *
     * Verification:
     * - Correct means: a name another record shares stays readable through
     *   that record, and the arena ends holding exactly the names the
     *   records refer to.
     * - Covered by: TC-SEDP-8.5.5.1-014.
     */
    void release_names(uint16_t topic, uint16_t type, uint16_t user_data) noexcept;

    /// @brief Releases the arena string at @p at when no record refers to it.
    void release_if_unused(uint16_t at) noexcept;

    /// Handle in origins_.
    using OriginIndex = TableIndex<RTPS_MAX_REMOTE_ORIGINS>;

    /// Handle in lists_.
    using ListIndex = TableIndex<RTPS_MAX_REMOTE_LOCATOR_LISTS>;

    /// Origin index of a free RemoteEndpoint.
    static constexpr OriginIndex kNoOrigin = kNoTableIndex<RTPS_MAX_REMOTE_ORIGINS>;

    /// List index of an origin whose endpoints follow their participant's defaults.
    static constexpr ListIndex kNoList = kNoTableIndex<RTPS_MAX_REMOTE_LOCATOR_LISTS>;

    /// A remote endpoint's participant prefix and, when the endpoint
    /// announced locators of its own, their list; shared by every stored
    /// endpoint that has both in common.
    struct RemoteOrigin {
        GuidPrefix prefix = {};
        uint16_t users = 0;        ///< Stored endpoints naming this origin; released at 0.
        ListIndex list = kNoList;  ///< Handle in lists_, or kNoList.
        bool alive = false;        ///< Held by origins_ (StableTable).
    };

    /// UDP locators an endpoint announced, owned by exactly one origin.
    struct RemoteLocatorList {
        uint8_t count = 0;
        bool alive = false;  ///< Held by lists_ (StableTable).
        Locator locators[RTPS_MAX_REMOTE_ENDPOINT_LOCATORS] = {};
    };

    struct RemoteEndpoint {
        EntityId entityId         = entity_id::UNKNOWN;
        uint32_t topicKey         = 0;   ///< name_key() of the topic name.
        uint32_t typeKey          = 0;   ///< name_key() of the type name.
        OriginIndex origin = kNoOrigin;  ///< Handle in origins_.
        uint8_t  reliability      = 0;   ///< ReliabilityKind.
        uint8_t  durability       = 0;   ///< DurabilityKind.
        bool     expectsInlineQos = false;
        bool valid() const noexcept { return origin != kNoOrigin; }
        ReliabilityKind reliability_kind() const noexcept {
            return static_cast<ReliabilityKind>(reliability);
        }
        DurabilityKind durability_kind() const noexcept {
            return static_cast<DurabilityKind>(durability);
        }
    };

    struct MatchRecord {
        Guid writer_guid = GUID_UNKNOWN;
        Guid reader_guid = GUID_UNKNOWN;
        /// Drawn from next_ticket_ when the pair was reported; orders waiting pairs.
        uint16_t ticket = 0u;
        /// The owner could not bind a proxy for some local half of the pair.
        bool     waiting = false;
    };

    static constexpr uint32_t kMaxMatches = RTPS_MAX_MATCH_RECORDS;

    /// Ticket count at which report() renumbers the waiting records; well below the 16-bit range.
    static constexpr uint16_t kRenumberTicketsAt = 0x4000u;

    bool is_local(const Guid& g) const noexcept {
        return has_local_prefix_ && g.prefix == local_prefix_;
    }

    static LocalEndpoint* find(LocalEndpoint* table, uint32_t n, const Guid& g) noexcept;

    /// @brief The record for `g` in `table` (remote_writers_ or remote_readers_), or null.
    template <typename Table>
    RemoteEndpoint* find_remote(Table& table, const Guid& g) noexcept;

    /// @brief The record for `g` in `table` (remote_writers_ or remote_readers_), or null.
    template <typename Table>
    const RemoteEndpoint* find_remote(const Table& table, const Guid& g) const noexcept;

    /// @brief The full GUID of a stored remote endpoint.
    Guid guid_of(const RemoteEndpoint& r) const noexcept {
        return Guid{origins_.at(r.origin).prefix, r.entityId};
    }

    /// @brief A stored remote endpoint as on_match reports it; its locators
    /// live in lists_ and stay valid while the record is stored.
    MatchedEndpoint matched(const RemoteEndpoint& r) const noexcept {
        const RemoteOrigin& o = origins_.at(r.origin);
        if (o.list == kNoList) {
            return MatchedEndpoint{guid_of(r), nullptr, 0u, r.expectsInlineQos,
                                   r.reliability_kind()};
        }

        const RemoteLocatorList& l = lists_.at(o.list);
        return MatchedEndpoint{guid_of(r), l.locators, l.count, r.expectsInlineQos,
                               r.reliability_kind()};
    }

    /// @brief A stored local endpoint as on_match reports it; it is reached
    /// at its participant's own locators, so it carries none.
    static MatchedEndpoint matched(const LocalEndpoint& l) noexcept {
        return MatchedEndpoint{l.guid, nullptr, 0u, l.expects_inline_qos(), l.reliability_kind()};
    }

    /**
     * @brief Drops an endpoint's kept locators when they are its participant's defaults.
     *
     * Applied to every remote endpoint's kept list before it is compared with
     * the stored origins, so an endpoint announcing its participant's
     * defaults shares the origin of one announcing none (see Storage in the
     * file comment).
     *
     * A proxy is addressed at one locator, the preferred entry of the list it
     * is matched with (preferred_unicast_locator()), so the kept list counts
     * as the defaults when its preferred entry is the defaults' preferred
     * entry, whatever follows it. A peer reactivated from its known-peer
     * record has an active slot holding only that preferred default until its
     * next SPDP announcement, while its replayed SEDP endpoints announce the
     * full list; both name the same preferred entry, so those endpoints take
     * no locator list, and the refresh that restores the rest in place leaves
     * them addressed where they were.
     *
     * An endpoint so classified follows its participant's defaults from then
     * on. One that announced a list of its own sharing only the preferred
     * entry with the defaults (endpoint [A, B], defaults [A, C]) is therefore
     * addressed at the participant's new preferred default if a later SPDP
     * announcement changes it, not at A from its own list. No stack Rosette interoperates with
     * announces such a list unconfigured: Fast DDS and Rosette announce the
     * defaults, and Cyclone DDS announces none.
     *
     * @param[in]     prefix The endpoint's GUID prefix.
     * @param[in]     kept   Its kept locators (LocalSubnets::select()).
     * @param[in,out] count  Entries in `kept`; set to 0 when its preferred
     *   entry equals that of the defaults participant_defaults_ returns for
     *   `prefix`.
     *
     * Verification:
     * - Correct means: an endpoint whose preferred locator is its
     *   participant's default preferred locator is reported with no locators
     *   and takes no locator list, including while the participant's defaults
     *   are rebuilt to that one entry; one addressed elsewhere keeps its list.
     * - Covered by: TC-SEDP-8.5.4.2-001, TC-SEDP-8.5.4.2-004,
     *   TC-PART-8.5.3-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.2 (unicastLocatorList of discovered
     *   endpoints), §8.5.3.2 (defaultUnicastLocatorList)
     */
    void drop_participant_defaults(const GuidPrefix& prefix, const Locator* kept,
                                   uint8_t& count) const noexcept;

    /// @brief True when origin `o` holds exactly `locators` (none: it has no list).
    bool origin_holds(const RemoteOrigin& o, const Locator* locators,
                      uint8_t locator_count) const noexcept;

    /// @brief The handle of a free locator list (StableTable::free_slot()), else kNoList.
    ListIndex free_list() noexcept;

    /// @brief Drops one user of an origin, freeing it and its locator list at the last.
    void release_origin(OriginIndex origin) noexcept;

    /**
     * @brief Finds or makes room for a remote endpoint's record and origin.
     *
     * The record is the one already stored for `guid`, else a new one; the
     * origin is the one already holding `guid`'s prefix and `locators`, else
     * a free one, with a free locator list when `locators` is not empty.
     * When any of these is missing and the endpoint completes a match
     * (`completes_match`), room is made as the Capacity rule in the file
     * comment says: evict_unmatched_origin() for an origin (one with a list
     * when only a list is missing), then displace_unmatched() for a record.
     * The list of the origin the endpoint leaves counts as free when the
     * endpoint is its last user, since store_remote() releases it first.
     * A new record is in `table` with no origin until store_remote() fills it.
     *
     * @param[in,out] table           remote_writers_ or remote_readers_.
     * @param[in]     is_writer       `true` when `table` holds writers.
     * @param[in]     guid            The announced endpoint's GUID.
     * @param[in]     locators        Its kept UDP locators (LocalSubnets::select()),
     *   none when they are its participant's defaults (drop_participant_defaults()).
     * @param[in]     locator_count   Entries in `locators`.
     * @param[in]     completes_match pairs_with_local() for the endpoint.
     * @param[out]    origin          The origin index to store, when a record is returned.
     * @return The record to store the endpoint in, or null when it is not kept.
     *
     * Verification:
     * - Correct means: a stored endpoint in a match is never cleared, and an
     *   endpoint that completes a match is refused only when every record,
     *   every origin, or (for one with locators of its own) every origin with
     *   a locator list it could take belongs to a match.
     * - Covered by: TC-SEDP-8.5.5.1-008, TC-SEDP-8.5.5.1-009, TC-SEDP-8.5.5.1-011,
     *   TC-SEDP-8.5.4.2-002, TC-SEDP-8.5.4.2-003.
     */
    template <typename Table>
    RemoteEndpoint* admit_remote(Table& table, bool is_writer, const Guid& guid,
                                 const Locator* locators, uint8_t locator_count,
                                 bool completes_match, OriginIndex& origin) noexcept;

    /// @brief The origin holding `prefix` and `locators`, else a free one, else kNoOrigin.
    ///
    /// A free origin is returned whether or not a locator list is free for it,
    /// and stays free until store_remote() claims it.
    OriginIndex find_origin(const GuidPrefix& prefix, const Locator* locators,
                            uint8_t locator_count) noexcept;

    /**
     * @brief Frees an origin none of whose stored endpoints is in a match.
     *
     * Every stored endpoint of that origin, writer or reader, is forgotten
     * without notification; the caller's store fires on_change for them.
     * Freeing an origin frees its locator list too.
     *
     * @param[in] with_list `true` to free only an origin that has a locator
     *   list, when the caller needs a list rather than an origin.
     * @return The freed origin's index, or kNoOrigin when every origin in use
     *   (with a list, when `with_list`) has an endpoint in a match.
     *
     * Verification:
     * - Correct means: no endpoint in a match is forgotten.
     * - Covered by: TC-SEDP-8.5.5.1-008, TC-SEDP-8.5.5.1-011, TC-SEDP-8.5.4.2-002.
     */
    OriginIndex evict_unmatched_origin(bool with_list) noexcept;

    /// @brief Stores an endpoint in `slot`, naming `origin`, and releases the origin it named
    /// before.
    ///
    /// Moving to another origin releases the old one first, then a free
    /// `origin` is claimed for `guid`'s prefix, with a free locator list
    /// holding `locators` when there are any; admit_remote() has made sure
    /// one is free by then.
    void store_remote(RemoteEndpoint& slot, const Guid& guid, OriginIndex origin,
                      const Locator* locators, uint8_t locator_count, uint32_t topic_key,
                      uint32_t type_key, ReliabilityKind reliability, DurabilityKind durability,
                      bool expects_inline_qos) noexcept;

    /// @brief Releases `r`'s origin and removes `r` from `table`, moving another record into it.
    template <typename Table>
    void forget_remote(Table& table, RemoteEndpoint& r) noexcept;

    /**
     * @brief True when a remote endpoint would complete a match with a local one.
     *
     * Decides whether an announcement may displace a stored remote record
     * when its table is full (see Capacity in the file comment). The test is
     * the one matching applies: equal topic and type names and compatible
     * QoS (§8.5.5.1), against local endpoints of the opposite kind.
     *
     * @param[in] topic            The remote endpoint's topic name.
     * @param[in] topic_key        name_key() of `topic`.
     * @param[in] type             The remote endpoint's type name.
     * @param[in] type_key         name_key() of `type`.
     * @param[in] reliability      The remote endpoint's reliability kind.
     * @param[in] durability       The remote endpoint's durability kind.
     * @param[in] remote_is_writer `true` for a remote writer (compared with
     *   local readers); `false` for a remote reader (with local writers).
     * @return `true` when some local endpoint pairs with it.
     *
     * Verification:
     * - Correct means: true exactly when adding the endpoint to a table with
     *   room would report at least one pair.
     * - Covered by: TC-SEDP-8.5.5.1-008.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.5.1
     */
    bool pairs_with_local(const TopicName& topic, uint32_t topic_key, const TopicName& type,
                          uint32_t type_key, ReliabilityKind reliability, DurabilityKind durability,
                          bool remote_is_writer) const noexcept;

    /// @brief True when a reported pair names `guid` as its writer (`is_writer`) or reader.
    bool in_match(const Guid& guid, bool is_writer) const noexcept;

    /**
     * @brief Replaces the first remote record that is in no match with a new one.
     *
     * The record is forgotten, and its origin released, without notifying
     * anyone: the caller stores the announcement that needed the room in the
     * new record, and the on_change that store fires covers the forgotten record too. No
     * pair is dissolved, since a record in no match has none.
     *
     * @param[in,out] table     remote_writers_ or remote_readers_.
     * @param[in]     is_writer `true` when `table` holds writers.
     * @return The new record, with no origin, or null when every stored
     *   record is in a match.
     *
     * Verification:
     * - Correct means: a record in a match is never cleared.
     * - Covered by: TC-SEDP-8.5.5.1-008, TC-SEDP-8.5.5.1-009.
     */
    template <typename Table>
    RemoteEndpoint* displace_unmatched(Table& table, bool is_writer) noexcept;

    /**
     * @brief Records a compatible pair and asks the owner to bind it.
     *
     * Every match the table finds passes through here once. A pair that
     * would bind ahead of an older waiting pair that may bind, or that the
     * owner's MayMatch says cannot bind, is to wait; it is recorded waiting
     * without calling on_match when the waiting records are below
     * RTPS_MAX_WAITING_MATCHES, and not recorded at all otherwise. A pair
     * that may bind is recorded and passed to on_match, and waits only if
     * on_match refuses it after all; an owner whose MayMatch answers from the
     * same admission rule as on_match never does.
     *
     * @param[in] writer The pair's writer, as on_match describes it.
     * @param[in] reader The pair's reader, as on_match describes it.
     * @param[in] topic  The topic name of the pair's local endpoint.
     * @return `true` when a pair not recorded before was recorded and bound;
     *   `false` when it was recorded already, waits, or was turned away. A
     *   pair turned away marks a rescan (rescan_unrecorded()).
     *
     * Verification:
     * - Correct means: a pair is recorded at most once; a pair the table
     *   does not record holds no proxy, so it is never unmatched; no more
     *   than RTPS_MAX_WAITING_MATCHES records wait at once, while a pair that
     *   may bind is recorded whenever a record is free.
     * - Covered by: TC-PART-8.4.1.4-001, TC-PART-8.4.1.4-004, TC-PART-8.4.1.4-005.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.5.1 (matching discovered endpoints),
     *   §8.4.1.4 (matched_reader_add), §8.4.7.4 (matched_writer_add)
     */
    bool report(const MatchedEndpoint& writer, const MatchedEndpoint& reader,
                const char* topic) noexcept;

    /// @brief Reports every pair of local writer `w` with a stored reader;
    /// with `stop_at_bind`, returns `true` at the first pair that binds.
    bool report_writer_pairs(const LocalEndpoint& w, bool stop_at_bind) noexcept;

    /// @brief Reports every pair of local reader `r` with a stored writer;
    /// with `stop_at_bind`, returns `true` at the first pair that binds.
    bool report_reader_pairs(const LocalEndpoint& r, bool stop_at_bind) noexcept;

    /// @brief Describes a recorded pair as report() described it; false when
    /// either endpoint is no longer stored, which no live record allows:
    /// every path that forgets an endpoint dissolves its pairs first, and
    /// displacement spares an endpoint in any record, waiting or not.
    bool describe(const MatchRecord& m, MatchedEndpoint& writer, MatchedEndpoint& reader,
                  const char*& topic) noexcept;

    /// @brief The waiting record with the oldest ticket MayMatch accepts, or null.
    MatchRecord* oldest_bindable() noexcept;

    /**
     * @brief Gives the waiting records the tickets 0 to k-1 in their current order.
     *
     * Tickets order the waiting pairs by when they were reported, and the
     * counter that issues them is 16 bits wide. report() renumbers once the
     * counter reaches kRenumberTicketsAt, so it never wraps and a pair that
     * waits for any length of time still compares older than every pair
     * reported after it.
     *
     * Verification:
     * - Correct means: the relative order of the waiting records is unchanged, their tickets are
     *   0 to k-1, and the next ticket is k.
     * - Covered by: TC-PART-8.4.1.4-007.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.5.1 (endpoint matching)
     */
    void renumber_waiting_tickets() noexcept;
    /// Forgets the pair in `record` and reports it through on_unmatch. The last
    /// record moves into its place, so a scan that drops visits that index again.
    void drop_pair(MatchRecord& record) noexcept;

    /// Reports every recorded pair involving `guid` as dissolved and forgets it.
    void dissolve(const Guid& guid, bool is_writer) noexcept;

    /// Dissolves the pairs of a local or remote writer or reader and forgets its records.
    void remove_endpoint(const Guid& guid, bool is_writer) noexcept;

    /**
     * @brief Unmatches a stored remote endpoint that re-announced different locators.
     *
     * The proxies of a matched endpoint that announced locators of its own
     * refer to its origin's locator list rather than copying it (see "Locator
     * reference" in rtps/reader_proxy.hpp). Storing the re-announcement moves
     * the endpoint to another origin and can free the old one, and its list,
     * for another participant, so every pair of the endpoint is dissolved
     * first; an endpoint moving between its own locators and its
     * participant's defaults is rematched the same way. The
     * caller then stores the announcement and reports those pairs again, and
     * the participant matches fresh proxies at the new locators.
     *
     * @param[in] table     remote_writers_ or remote_readers_.
     * @param[in] is_writer `true` when `table` holds writers.
     * @param[in] guid      The announced endpoint.
     * @param[in] locators  Its kept UDP locators, after drop_participant_defaults().
     * @param[in] count     Entries in `locators`.
     *
     * Verification:
     * - Correct means: no reported pair outlives a change of its remote
     *   endpoint's origin, so no proxy refers to a released origin; an
     *   unchanged re-announcement dissolves nothing.
     * - Covered by: TC-SEDP-8.5.5.1-012, TC-SEDP-8.5.4.2-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.5.4.2 (unicastLocatorList of discovered endpoints),
     *   §8.4.7.4 and §8.4.1.4 (matched_writer_remove, matched_reader_remove)
     */
    template <typename Table>
    void unmatch_if_relocated(Table& table, bool is_writer, const Guid& guid,
                              const Locator* locators, uint8_t count) noexcept;

    /// @brief Observer told every endpoint's names, or null; not owned, and outlives the table.
    const GraphEndpointObserver* graph_observer_ = nullptr;

    /// @brief Tells the owner the set of known endpoints changed.
    void changed() noexcept { if (on_change_) on_change_(user_data_); }

    LocalEndpoint     local_writers_[RTPS_MAX_LOCAL_WRITERS] = {};
    LocalEndpoint     local_readers_[RTPS_MAX_LOCAL_READERS] = {};
    Names             names_;
    // Moving tables: a record moves when another is released, so code that
    // holds one across a release finds it again by GUID.
    using RemoteWriters =
        MovingTable<RemoteEndpoint, RTPS_DISCOVERED_WRITERS_BLOCK, RTPS_MAX_DISCOVERED_WRITERS>;
    using RemoteReaders =
        MovingTable<RemoteEndpoint, RTPS_DISCOVERED_READERS_BLOCK, RTPS_MAX_DISCOVERED_READERS>;
    RemoteWriters remote_writers_;
    RemoteReaders remote_readers_;
    // Fixed tables: endpoints hold origin handles and origins hold list
    // handles, so an entry stays put while it is held.
    using Origins = StableTable<RemoteOrigin, RTPS_REMOTE_ORIGINS_BLOCK, RTPS_MAX_REMOTE_ORIGINS>;
    using LocatorLists = StableTable<RemoteLocatorList, RTPS_REMOTE_LOCATOR_LISTS_BLOCK,
                                     RTPS_MAX_REMOTE_LOCATOR_LISTS>;
    Origins origins_;
    LocatorLists lists_;
    /// The recorded pairs, dense, so a scan costs the pairs that exist. Nothing
    /// holds a record across a release.
    MovingTable<MatchRecord, RTPS_MATCH_RECORDS_BLOCK, RTPS_MAX_MATCH_RECORDS> matches_;

    /// Ranks against no addresses until set_local_subnets() is called.
    static const LocalSubnets kNoSubnets;

    const LocalSubnets* subnets_ = &kNoSubnets;
    ParticipantDefaults participant_defaults_ = nullptr;
    MayMatch may_match_ = nullptr;
    OnMatch    on_match_;
    OnUnmatch  on_unmatch_;
    OnChange   on_change_;
    void*      user_data_;
    GuidPrefix local_prefix_ = {};
    /// Next ticket to issue; below kRenumberTicketsAt after every report().
    uint16_t next_ticket_ = 0u;
    /// Records marked waiting. Bounds the waiting limit, and lets every scan
    /// for a waiting record end at once in the common case of none.
    uint32_t            waiting_count_ = 0u;
    /// A pair found no record since the last complete rescan.
    bool turned_away_ = false;
    /// A record was dissolved or a waiting pair bound since the last complete rescan.
    bool room_freed_ = false;
    bool       has_local_prefix_ = false;
};

}  // namespace rosette::rtps

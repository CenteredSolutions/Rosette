// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/stateful_writer.hpp
 * @brief StatefulWriter — the reliable RTPS writer of §8.4.1–§8.4.9.
 *        (OMG formal/2022-04-01)
 *
 * History depth and matched readers
 * ---------------------------------
 * A writer keeps KEEP_LAST(depth) changes (§8.3.3) and one ReaderProxy per
 * matched reader (§8.4.1.1). A proxy records a reader's progress as
 * sequence-number bounds over the history (reader_proxy.hpp), so its size
 * does not depend on the depth. The proxies come from a ProxyPool
 * (proxy_pool.hpp): the writer binds one when a reader matches and returns
 * it when the reader unmatches, and keeps the bound ones on a list, so every
 * pass over its readers visits only the matched ones. All of that storage is
 * fixed-size and chosen at build time.
 *
 * One compiled writer, storage by template
 * ----------------------------------------
 * StatefulWriter is a plain class: every operation lives once in
 * src/rtps/stateful_writer.cpp and works on storage it is handed (a
 * HistoryCache and a ReaderProxyPool). Two templates own that storage and
 * derive from StatefulWriter, so writers differ only in their data layout,
 * never in their code:
 *
 *   SharedPoolStatefulWriter<8>   — KEEP_LAST(8), proxies from a pool its
 *                                   owner shares among writers (a
 *                                   participant's user writers)
 *   StatefulWriterStorage<4, 8>   — KEEP_LAST(4), a private pool of 8
 *                                   proxies (the SEDP builtin writers)
 *
 * Everything outside the object that owns a writer uses StatefulWriter& or
 * StatefulWriter*: RTPSParticipant keeps its writers of every depth in one
 * table of StatefulWriter*, and rmw_rosette publishes through the same type.
 * The only virtual function is the destructor, so a participant can destroy
 * a writer through that pointer and the storage's payload references are
 * released.
 *
 * Spec references (all OMG formal/2022-04-01)
 * -------------------------------------------
 *   KEEP_LAST(N) history         — §8.3.3,   p. 68
 *   StatefulWriter               — §8.4.1,   p. 101
 *   ReaderProxy                  — §8.4.1.1, p. 103
 *   new_change / add_change      — §8.4.1.4, p. 107
 *   matched_reader_add / remove  — §8.4.1.4, p. 108
 *   send_heartbeat               — §8.4.2.2, p. 113
 *   on_acknack                   — §8.4.3,   p. 118
 *   on_nack_frag                 — §8.4.4,   p. 122
 *   nackResponseDelay            — §8.4.1.1, p. 104
 *   heartbeatPeriod              — §8.4.1.1, p. 104
 *   piggybacked HEARTBEAT        — §8.4.15.4
 *   TRANSIENT_LOCAL replay       — §8.7.2.2, p. 196
 *
 * Heartbeats under load
 * ---------------------
 * A reliable reader requests a lost change only in answer to a HEARTBEAT,
 * and it tracks a bounded window of sequence numbers past its oldest hole.
 * A writer that heartbeats only once per heartbeatPeriod therefore parks a
 * reader behind one lost datagram for up to that period, discarding every
 * change beyond its window, and by the time it asks, KEEP_LAST has evicted
 * the change. So a reliable writer also piggybacks a HEARTBEAT on the DATA
 * of every depth/2-th write (§8.4.15.4), the write paths calling
 * send_unsent_changes(heartbeat_due()): a lost change is requested while
 * the history still holds it. The HEARTBEAT travels in the same datagram as
 * the DATA, in kRtpsHeartbeatTailroom reserved after the payload, so it
 * costs 32 octets rather than a datagram; only when the DATA already fills
 * the datagram limit does it go in a datagram of its own.
 *
 * Heartbeats after a write
 * ------------------------
 * A reader answers only a HEARTBEAT, so a writer learns that its newest
 * change arrived, or that it was lost, only by asking. Losing the last
 * change of a burst leaves the reader nothing later to notice a gap by, and
 * a writer that asks only once per heartbeatPeriod stalls that change for
 * up to the whole period. So each write also starts a short HEARTBEAT
 * schedule (RTPS_FAST_HEARTBEAT_DELAY_MS and RTPS_FAST_HEARTBEAT_ROUNDS):
 *
 * @verbatim
 *   write    +20   +60      +140          +300                  +620    +1260 ms
 *     | DATA  | HB  | HB     | HB            | HB                   | HB     | HB
 *     +-------+-----+--------+---------------+----------------------+-- .. -+--> period
 *        20     40      80          160                320            640   (wait)
 *
 *   every reliable reader ACKs the newest change  -> the schedule ends
 *   another write                                 -> it restarts at 20 ms
 *   a NACK or NACK_FRAG requests a repair         -> the next round moves one wait later
 * @endverbatim
 *
 * The first wait bounds how long a lost last change goes unnoticed, so the
 * worst case for repairing one lost change is that wait, a round trip, and
 * RTPS_REPAIR_FIRST_DELAY_MS: about 25 ms on a wired LAN. The default leaves
 * about four times the slowest acknowledgment seen there, a busy board's
 * and a stock reader's delay before it answers a HEARTBEAT included; a
 * slower link wants a longer wait, or each write is probed before its
 * acknowledgment can arrive. A probe that comes early costs a HEARTBEAT and
 * an ACKNACK, never a resent DATA. The doubling rounds
 * keep asking for about as long as a peer's receive buffer takes to drain
 * after an overflow.
 *
 * - The write itself asks: its DATA carries the piggybacked HEARTBEAT when
 *   it comes at least the first wait after the writer's previous write,
 *   when RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS has passed since the writer
 *   last asked every reader, and on every depth/2-th write. A topic slower
 *   than the first wait, such as a 50 Hz stream or a service, so has every
 *   sample acknowledged within a round trip, for one ACKNACK per sample and
 *   no extra datagram from the writer, and a round fires only when a DATA
 *   or its ACKNACK is lost. A faster topic restarts the schedule before a
 *   round is due and is asked once per spacing, so it draws at most one
 *   ACKNACK per reader per spacing; the round after its last write asks for
 *   the tail.
 * - A round sends a non-final HEARTBEAT directed to each reader served
 *   reliably that has not acknowledged the newest change, so a reader that
 *   is up to date receives nothing. A reader whose repair is waiting out
 *   nackResponseDelay is skipped: the HEARTBEAT after its repair asks it.
 * - A NACK or NACK_FRAG that requests a repair means the reader is already
 *   repairing: the HEARTBEAT after the repair asks it, and for a NACK_FRAG
 *   its own fragment-repair timer asks for the rest. So the request moves
 *   the next round one wait later instead of probing that reader again.
 *   There is one schedule per writer, so this delays the round for all its
 *   readers.
 * - After the last round the periodic HEARTBEAT takes over, so a reader that
 *   has gone away costs a bounded number of HEARTBEATs.
 *
 * Repair backoff
 * --------------
 * nackResponseDelay (§8.4.1.1) lets a writer fold the NACKs of many readers
 * into one multicast repair. This writer repairs each reader by unicast, so
 * the delay folds only one reader's own requests, and its 200 ms default
 * adds a fixed stall to every lost change. A reader that cannot take a
 * repair, such as a fragmented change larger than its receive buffer,
 * NACKs it again after each attempt, and the delay is then all that limits
 * how fast the writer resends it. So each reader's repair waits
 * RTPS_REPAIR_FIRST_DELAY_MS, doubled for every repair sent to it since its
 * cumulative acknowledgment last advanced, and never more than the
 * configured nackResponseDelay:
 *
 * @verbatim
 *   NACK     repair      NACK     repair      NACK     repair    ...   NACK      repair
 *     |-5 ms--|            |-10 ms-|            |-20 ms-|                |-200 ms-|
 *
 *   the reader's cumulative acknowledgment advances  -> the next repair waits 5 ms
 * @endverbatim
 *
 * A single lost change is repaired 5 ms after its NACK; a change that keeps
 * failing is resent no faster than the spec default within seven attempts.
 *
 * Releasing finished changes
 * --------------------------
 * KEEP_LAST(depth) bounds a history; it does not keep it full. A VOLATILE
 * writer drops a change as soon as every matched reader has acknowledged it
 * (RELIABLE) or been sent it (BEST_EFFORT), since a reader matched later
 * starts after it (§8.7.2.2.1). A TRANSIENT_LOCAL writer keeps depth changes
 * for readers that match later, except a service reply writer
 * (release_replies_on_delivery()): it is TRANSIENT_LOCAL so a reply reaches
 * a client whose reply reader matches late, and it drops each reply once
 * that client has it, or once every reader of that client has unmatched.
 * Payload blocks then stay in the pool only while some
 * reader may still ask for them, which matters on a board whose pool holds a
 * few large blocks: a reply writer holding its last depth replies exhausts
 * it. A NACK for a dropped change is answered with GAP, as for an evicted one.
 */

#pragma once

#include "history_cache.hpp"
#include "message_builder.hpp"
#include "message_parser.hpp"
#include "proxy_pool.hpp"
#include "reader_proxy.hpp"
#include "transport.hpp"
#include "types.hpp"

namespace rosette::rtps {

#ifndef RTPS_FRAGMENT_REPAIR_WORDS
#  define RTPS_FRAGMENT_REPAIR_WORDS 2
#endif

static_assert(RTPS_FRAGMENT_REPAIR_WORDS >= 2 && RTPS_FRAGMENT_REPAIR_WORDS <= 8,
              "a repair set covers 64 to 256 fragments");

/**
 * @brief The fragments of one change a reader asked to have resent.
 *
 * Firmware keeps two words because its samples span a handful of fragments. A
 * hosted build keeps eight, which covers every fragment a FragmentNumberSet
 * can name, so a repair of a large sample never degrades to a whole resend.
 *
 * Verification:
 * - Correct means: contains(k) holds exactly for the fragments added, and
 *   add() refuses a number outside 1..kMaxFragment.
 * - Covered by: tests/host/buf_pool_heap_block_test.cpp.
 *
 * References:
 * - OMG DDSI-RTPS 2.5 §8.3.7.5 (NACK_FRAG), §8.4.14.1
 */
struct FragmentRepairSet {
    static constexpr uint32_t kMaxFragment = RTPS_FRAGMENT_REPAIR_WORDS * 32u;

    uint32_t words[RTPS_FRAGMENT_REPAIR_WORDS] = {};

    /// @brief Adds fragment `k`; false when the set cannot name it.
    bool add(uint32_t k) noexcept {
        if (k < 1u || k > kMaxFragment) {
            return false;
        }

        words[(k - 1u) / 32u] |= 1u << ((k - 1u) % 32u);
        return true;
    }

    /// @brief True when fragment `k` was added.
    bool contains(uint32_t k) const noexcept {
        return k >= 1u && k <= kMaxFragment
               && (words[(k - 1u) / 32u] >> ((k - 1u) % 32u) & 1u) != 0u;
    }

    /// @brief Adds every fragment of `other`.
    void merge(const FragmentRepairSet& other) noexcept {
        for (uint32_t i = 0u; i < RTPS_FRAGMENT_REPAIR_WORDS; ++i) {
            words[i] |= other.words[i];
        }
    }
};

// ============================================================
// Configuration defaults
// ============================================================

/// Most readers one user writer matches at once (its cap in the pool).
#ifndef RTPS_MAX_MATCHED_READERS
#  define RTPS_MAX_MATCHED_READERS 8
#endif

/// Most datagrams one writer sends per tick() replaying its TRANSIENT_LOCAL
/// history to newly matched readers (StatefulWriter::drain_replays()). Bounds
/// how long one pump pass spends on a replay; the rest waits for the next pass.
#ifndef RTPS_REPLAY_DATAGRAMS_PER_TICK
#  define RTPS_REPLAY_DATAGRAMS_PER_TICK 4u
#endif

/// The first wait of the HEARTBEAT schedule a write starts (StatefulWriter,
/// "Heartbeats after a write"): how long a lost last change can go unnoticed.
#ifndef RTPS_FAST_HEARTBEAT_DELAY_MS
#  define RTPS_FAST_HEARTBEAT_DELAY_MS 20u
#endif

/// Rounds of that schedule, each waiting twice as long as the one before; 0
/// leaves only the periodic HEARTBEAT.
#ifndef RTPS_FAST_HEARTBEAT_ROUNDS
#  define RTPS_FAST_HEARTBEAT_ROUNDS 6u
#endif

/// The shortest time between two HEARTBEATs that writes piggyback on account
/// of time (StatefulWriter, "Heartbeats after a write"), so a topic faster
/// than RTPS_FAST_HEARTBEAT_DELAY_MS draws at most one ACKNACK per reader
/// per spacing.
#ifndef RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS
#  define RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS 50u
#endif

/// How long a reader's first repair waits after its NACK (StatefulWriter,
/// "Repair backoff"); each repair sent before its acknowledgment advances
/// doubles the wait, up to the writer's nackResponseDelay.
#ifndef RTPS_REPAIR_FIRST_DELAY_MS
#  define RTPS_REPAIR_FIRST_DELAY_MS 5u
#endif

static_assert(RTPS_FAST_HEARTBEAT_DELAY_MS >= 1u, "RTPS_FAST_HEARTBEAT_DELAY_MS must be >= 1");
static_assert(RTPS_FAST_HEARTBEAT_ROUNDS <= 8u, "RTPS_FAST_HEARTBEAT_ROUNDS must be 0 to 8");
static_assert(RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS >= 1u,
              "RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS must be >= 1");

/// The pool a writer takes its reader proxies from.
using ReaderProxyPool = TypedProxyPool<ReaderProxy>;

// ============================================================
// StatefulWriter
// ============================================================

/**
 * @brief Reliable (or best-effort) RTPS writer with per-reader state (§8.4.9).
 *
 * The writer assigns sequence numbers, keeps changes in its HistoryCache,
 * sends each change to every matched reader, and — when RELIABLE — repairs
 * what readers NACK (after nackResponseDelay), GAPs what they may not have,
 * and HEARTBEATs readers that still owe it an acknowledgment.
 *
 * Construct one through SharedPoolStatefulWriter<Depth> or
 * StatefulWriterStorage<Depth, MaxReaders>, which own the storage this class
 * operates on. Not copyable or movable.
 *
 * Thread safety: not thread-safe; the caller holds the participant lock
 * (ParticipantDriver::mutex()) for every call.
 */
class StatefulWriter {
public:
    StatefulWriter(const StatefulWriter&)            = delete;
    StatefulWriter& operator=(const StatefulWriter&) = delete;

    /// @brief Destroys the writer, returning its proxies to their pool and
    /// releasing every payload reference its history holds. Virtual, so a
    /// writer is destroyed correctly through StatefulWriter*.
    virtual ~StatefulWriter() noexcept;

    /**
     * @brief Creates a change of `kind` with a fresh pool buffer for its payload.
     *
     * The first half of the §8.4.1.4 write: the caller writes the serialized
     * payload through `change.payload.data`, sets `change.payload.size`, and
     * moves the change into add_change(), which numbers it and stores it.
     * The change lives in the caller until then, so the writer keeps no slot
     * for it; a change that is never added releases its buffer when it goes
     * out of scope.
     *
     * @param[in] kind         ChangeKind of the change (ALIVE, NOT_ALIVE_*).
     * @param[in] payload_size Octets the caller will write; the pool may
     *   return a larger block.
     * @return The change, with no sequence number yet and no inline QoS, and
     *   the only reference to its payload block. Its payload is invalid when
     *   the pool has no block that size.
     *
     * Verification:
     * - Correct means: adding the change numbers it nextSN; changes held
     *   unadded own separate blocks, and dropping them returns every block
     *   to the pool and takes no sequence number.
     * - Covered by: TC-SWR-8.4.1.4-001, TC-SWR-8.4.1.4-016, TC-SWR-8.2.2-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (new_change)
     */
    HistoryChange new_change(ChangeKind kind, size_t payload_size = kPoolMaxBlockSize) noexcept;

    /**
     * @brief Assigns the next sequence number and adds the change to the history.
     *
     * When the history is full, KEEP_LAST evicts its oldest change; a reader
     * that later NACKs it is sent a GAP. The added change is UNSENT on every
     * matched proxy, since each proxy's highest sent change is below it;
     * add_change() itself sends nothing. A RELIABLE writer also counts the
     * change toward its next piggybacked HEARTBEAT (see heartbeat_due()) and
     * starts the HEARTBEAT schedule after a write over from its first round.
     *
     * A change whose payload would need more DATA_FRAGs over this writer's
     * transport than a reader can track (FragmentNumberSet::kMaxBits) is
     * refused: no reader could ever complete it, and a reliable one would
     * stall behind it.
     *
     * @param[in] change Change from new_change() (or built by the caller);
     *   the history takes ownership of its payload.
     * @return `true` when added; `false` when the change needs too many
     *   fragments, which takes no sequence number, or the history cannot
     *   take it.
     *
     * Verification:
     * - Correct means: sequence numbers increase by one per added change; the
     *   new change is the next UNSENT change of every matched proxy that has
     *   been sent everything before it; a change of more than kMaxBits
     *   fragments is refused and the next change takes the number it would
     *   have had.
     * - Covered by: TC-SWR-8.4.1.4-001, TC-SWR-8.2.2-001, TC-SWR-8.2.2-002,
     *   rmw_rosette test_publish_fragment_limit.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (add_change), §8.3.3 (KEEP_LAST)
     */
    bool add_change(HistoryChange&& change) noexcept;

    /**
     * @brief Removes a change from the history.
     *
     * No proxy sends it afterwards, and a reader that NACKs it is sent a GAP.
     *
     * @param[in] sn Sequence number to remove; absent numbers are ignored.
     *
     * Verification:
     * - Covered by: TC-SWR-8.2.2-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (remove_change)
     */
    void remove_change(const SequenceNumber& sn) noexcept;

    /**
     * @brief Writes a change by copy and sends it to every matched reader now.
     *
     * Copies `payload_data` (the CDR body; the CDR_LE encapsulation header is
     * added on the wire) into a pool buffer, adds the change, and sends every
     * UNSENT change. Returns without waiting for acknowledgments: repairs run
     * from on_acknack() and tick().
     *
     * @param[in]  kind         ChangeKind of the change.
     * @param[in]  payload_data CDR body; not retained.
     * @param[in]  payload_size Its length in octets, at least 1.
     * @param[in]  inline_qos   Inline QoS sent with the change (§9.6.4).
     * @param[out] out_sn       Receives the assigned sequence number when non-null.
     * @return `false` when the payload is empty, the pool is exhausted, or
     *   the history rejects the change; `true` otherwise, whether or not the
     *   transport accepted every datagram.
     *
     * Verification:
     * - Covered by: TC-SWR-8.4.1.4-002, TC-SWR-8.4.9-005.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4, §8.4.9.2
     */
    bool write_async(ChangeKind       kind,
                     const Octet*     payload_data,
                     uint32_t         payload_size,
                     const InlineQos& inline_qos = InlineQos{},
                     SequenceNumber*  out_sn     = nullptr) noexcept;

    /**
     * @brief Writes a change whose payload the caller already serialized
     *   into a pool buffer, without copying it.
     *
     * Samples above the transport's datagram limit go out as DATA_FRAG.
     *
     * @param[in]  kind       ChangeKind of the change.
     * @param[in]  payload    Pool buffer holding the CDR body (size set);
     *   ownership passes to the writer.
     * @param[in]  inline_qos Inline QoS sent with the change.
     * @param[out] out_sn     Receives the assigned sequence number when non-null.
     * @return `false` when `payload` is empty or the history rejects it.
     *
     * Verification:
     * - Covered by: TC-SWR-8.4.14-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4, §8.4.14.1
     */
    bool write_async_owned(ChangeKind       kind,
                           BufRef&&         payload,
                           const InlineQos& inline_qos = InlineQos{},
                           SequenceNumber*  out_sn     = nullptr) noexcept;

    /**
     * @brief Writes a change whose payload is a complete serializedPayload.
     *
     * For payloads that carry their own encapsulation header (SEDP's PL_CDR
     * parameter lists). The copy is made with headroom for the RTPS and DATA
     * headers and the largest inline QoS, so the DATA is framed in place.
     *
     * @param[in]  kind               ChangeKind of the change.
     * @param[in]  serialized_payload Encapsulation header plus data; not retained.
     * @param[in]  payload_size       Its length in octets, at least 1.
     * @param[out] out_sn             Receives the assigned sequence number when non-null.
     * @param[in]  inline_qos         Inline QoS sent with the change.
     * @return `false` when the payload is empty, the pool is exhausted, or
     *   the history rejects the change.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §9.4.5.3 (DATA), §10 (serializedPayload)
     */
    bool write_preframed_async(ChangeKind       kind,
                               const Octet*     serialized_payload,
                               uint32_t         payload_size,
                               SequenceNumber*  out_sn     = nullptr,
                               const InlineQos& inline_qos = InlineQos{}) noexcept;

    /**
     * @brief Builds the serializedPayload of a change the history holds without one.
     *
     * Called each time such a change is sent (first send, repair, or replay
     * to a reader that matches later), with the stored change: its kind,
     * sequence number, and inline QoS identify what to build.
     *
     * @param[in] user   The pointer given to set_payload_builder().
     * @param[in] change The stored change; its payload is empty.
     * @return A complete serializedPayload (encapsulation header included)
     *   in a pool block the writer releases after the send. Allocating it
     *   with buf_alloc_with_headroom(size + kRtpsHeartbeatTailroom,
     *   kRtpsDataHeadroom + inline_qos_serialized_size(change.inlineQos))
     *   lets the DATA be framed in place. An invalid BufRef means the payload
     *   cannot be built now; the send is then a lost datagram.
     */
    using PayloadBuilder = BufRef (*)(void* user, const HistoryChange& change) noexcept;

    /**
     * @brief Reports how many octets the PayloadBuilder would build for a change.
     *
     * Lets a replay decide whether the next change fits in the datagram
     * being packed before paying for the build (send_replay_datagram()).
     *
     * @param[in] user   The pointer given to set_payload_builder().
     * @param[in] change The stored change; its payload is empty.
     * @return The serializedPayload size in octets, never less than the
     *   builder produces for the same change; 0 when it cannot be built.
     */
    using PayloadSizer = uint32_t (*)(void* user, const HistoryChange& change) noexcept;

    /**
     * @brief Installs the builder that supplies payloads for write_on_demand_async() changes.
     *
     * A writer whose changes are a pure function of state its owner already
     * keeps (SEDP announcements, rebuilt from the participant's endpoint
     * table) stores no payload block per change; the builder recreates the
     * bytes for each send instead, trading a serialization per send for the
     * pool block the history would otherwise hold for the change's lifetime.
     *
     * A sizer lets a TRANSIENT_LOCAL replay pack several built changes per
     * datagram; without one each goes in a datagram of its own.
     *
     * @param[in] builder Builder, or null to remove it.
     * @param[in] user    Passed back to `builder` and `sizer`; must outlive
     *   the writer.
     * @param[in] sizer   Size of what `builder` builds, or null.
     *
     * Verification:
     * - Correct means: a change stored without a payload goes on the wire
     *   exactly as if its built payload had been stored.
     * - Covered by: TC-SEDP-8.5.4-015, TC-SEDP-8.5.4-016, TC-SWR-8.4.1.4-011.
     */
    void set_payload_builder(PayloadBuilder builder, void* user,
                             PayloadSizer sizer = nullptr) noexcept {
        payloadBuilder_ = builder;
        payloadBuilderUser_ = user;
        payloadSizer_ = sizer;
    }

    /**
     * @brief Writes a change whose payload the PayloadBuilder builds each time it is sent.
     *
     * Adds a change with no payload, then sends every UNSENT change, as
     * write_preframed_async() does. The builder must be installed first, and
     * the change's `inline_qos` (for SEDP, its key hash) must identify what
     * it builds. The history slot costs its HistoryChange alone; no pool block
     * stays allocated for the change.
     *
     * @param[in]  kind       ChangeKind of the change.
     * @param[in]  inline_qos Inline QoS sent with the change; the builder
     *   reads it to know which payload to build.
     * @param[out] out_sn     Receives the assigned sequence number when non-null.
     * @return `false` when no builder is installed or the history rejects
     *   the change; `true` otherwise, whether or not every send succeeded.
     *
     * Verification:
     * - Correct means: the change takes a sequence number like any other,
     *   and every reader receives the payload the builder returns for it.
     * - Covered by: TC-SEDP-8.5.4-015.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (add_change), §9.4.5.3 (DATA)
     */
    bool write_on_demand_async(ChangeKind kind, const InlineQos& inline_qos,
                               SequenceNumber* out_sn = nullptr) noexcept;

    /**
     * @brief Matches a remote reader.
     *
     * A TRANSIENT_LOCAL writer then replays every cached change to the new
     * reader, in sequence order (§8.7.2.2), from tick() rather than from this
     * call: the proxy is marked replaying and tick() sends at most
     * RTPS_REPLAY_DATAGRAMS_PER_TICK datagrams of it per call
     * (drain_replays()), so matching a reader never blocks its caller for the
     * whole history. When the writer is reliable, the newest change carries a
     * non-final HEARTBEAT so the reader immediately acknowledges a complete
     * replay or requests any missing cached changes, rather than waiting for
     * the next periodic HEARTBEAT. A service reply written before the client's
     * reply reader matched therefore reaches the client on the next tick(),
     * which the participant driver runs in the same pass that matched it. A
     * VOLATILE writer makes only changes written after this relevant to the
     * new reader.
     *
     * The proxy refers to one entry of `unicast_locators` rather than copying
     * it (ReaderProxy::init()), so the reader's traffic follows the owning
     * record when it takes a new address.
     *
     * The writer serves the reader reliably only when both are RELIABLE
     * (§8.4.4; serves_reliably()). A BEST_EFFORT reader of a RELIABLE writer
     * is served as a best-effort writer serves every reader (§8.4.9.1): it is
     * pushed each change once, is sent no HEARTBEAT, and never holds a change
     * in the history, delays a release, or counts toward
     * evicted_unacknowledged(), because it never acknowledges anything.
     *
     * The proxy is bound from the writer's pool (ProxyPool::bind()): always
     * while the writer has fewer matches than its floor, and above it only
     * while the pool has a proxy no other writer's floor is promised, up to
     * the writer's cap.
     *
     * @param[in] reader_guid        The remote reader's GUID.
     * @param[in] unicast_locators   Its unicast locators, owned by a record
     *   that stays valid until the reader is unmatched (the SPDP peer record
     *   or an EndpointMatchTable locator list in a participant). May be null when
     *   `locator_count` is 0.
     * @param[in] locator_count      Number of locators.
     * @param[in] expects_inline_qos Its expectsInlineQos.
     * @param[in] reader_reliability The RELIABILITY kind the reader announced;
     *   SEDP's built-in readers are RELIABLE.
     * @return `false` when the reader is already matched or the pool refuses
     *   a proxy (the writer is at its cap, or above its floor with every
     *   free proxy promised to other floors). RTPSParticipant keeps a refused
     *   match waiting and calls this again once may_add_reader() holds.
     *
     * Verification:
     * - Correct means: the new reader is sent nothing by this call, then every
     *   cached change of a TRANSIENT_LOCAL writer over the following tick()
     *   calls, and a reliable writer's newest one arrives
     *   with a non-final HEARTBEAT spanning the cache; a best-effort writer
     *   sends no HEARTBEAT; a BEST_EFFORT reader is sent each change once and
     *   no HEARTBEAT; writers sharing a pool are refused exactly as ProxyPool
     *   admission decides.
     * - Covered by: TC-SWR-8.4.1.1-001, TC-SWR-8.4.1.4-002, TC-SWR-8.4.1.4-003,
     *   TC-SWR-8.4.1.4-008, TC-SWR-8.4.1.4-009, TC-SWR-8.4.1.4-010,
     *   TC-SWR-8.4.9.1-001, TC-SWR-8.4.9.1-002.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_add), §8.4.1.1, §8.7.2.2,
     *   §8.4.15.4 (piggybacked HEARTBEAT), §8.4.4 (behavior per matched reader),
     *   §8.4.9.1 (best-effort StatefulWriter)
     */
    bool matched_reader_add(
        const Guid& reader_guid, const Locator* unicast_locators, uint8_t locator_count,
        bool            expects_inline_qos = false,
        ReliabilityKind reader_reliability = ReliabilityKind::RELIABLE) noexcept;

    /**
     * @brief Unmatches a remote reader; a GUID that is neither bound nor waiting changes nothing
     *   on a writer that is not a service reply writer.
     *
     * The reader is done with every change from then on, so changes it alone
     * held are released (release_finished_changes()). A service reply writer
     * (release_replies_on_delivery()) also drops the replies to a requester
     * whose last reader, bound or waiting for a proxy, this was: no reader of
     * that participant is left to receive or acknowledge them, and kept, they
     * would be replayed to every later client and pin their blocks until
     * KEEP_LAST evicts them. The owner calls this for a waiting reader too,
     * after it has removed the reader from the waiting query
     * (set_waiting_reader_query()).
     *
     * @param[in] reader_guid The remote reader's GUID.
     *
     * Verification:
     * - Correct means: the proxy is cleared and returned to the pool; a reply naming a request
     * writer of the reader's participant leaves the history once no reader of that participant is
     * matched or waiting, and stays while one still is.
     * - Covered by: TC-SWR-8.4.7-003, TC-SWR-8.4.7-009, TC-SWR-8.4.7-011.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_remove), §8.4.7.1;
     *   OMG DDS-RPC 1.0 §7.8.2 (related sample identity)
     */
    void matched_reader_remove(const Guid& reader_guid) noexcept;

    /// @brief The proxy of a matched reader, or null (§8.4.1.4 matched_reader_lookup).
    ReaderProxy* matched_reader_lookup(const Guid& reader_guid) noexcept {
        return find_proxy(reader_guid);
    }

    /**
     * @brief Sends a HEARTBEAT advertising the history's sequence-number range.
     *
     * firstSN and lastSN are the history's minimum and maximum; an empty
     * history advertises firstSN = lastSN + 1 ("nothing available").
     *
     * @param[in] final_flag  FinalFlag: the reader need not answer when up to date.
     * @param[in] directed_to When known, send only to this reader, with its
     *   readerId; otherwise send to every matched reader with readerId UNKNOWN.
     *   Either way only readers served reliably (serves_reliably()) are sent
     *   one: a best-effort reader ignores HEARTBEATs (§8.4.9.1).
     *
     * Verification:
     * - Covered by: TC-SWR-8.2.2-002, TC-SWR-8.4.3-002, TC-SWR-8.4.9.1-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.2.2, §8.3.7.5 (HEARTBEAT)
     */
    void send_heartbeat(bool final_flag = false, const Guid directed_to = GUID_UNKNOWN) noexcept;

    /**
     * @brief Processes an ACKNACK from a matched reader.
     *
     * Ignores unknown readers, readers served best-effort (serves_reliably();
     * best-effort behavior receives no ACKNACK, §8.4.9.1), and non-increasing
     * counts. Marks everything
     * below readerSNState.bitmapBase acknowledged, marks the NACKed numbers
     * that are relevant to the reader and still in the history REQUESTED
     * (repaired by tick() after nackResponseDelay), GAPs the other NACKed
     * numbers the writer has assigned, and answers a preemptive ACKNACK (no
     * NACK bits, base below the next number, from a reader that has
     * acknowledged nothing yet) with a directed HEARTBEAT; a writer that has
     * written nothing answers a non-final one with a directed final
     * HEARTBEAT, so a reader waiting to hear from it does. A plain ACK from
     * a reader that has acknowledged before gets no answer, even while the
     * writer has written past it: the piggybacked HEARTBEATs and the
     * schedule after each write keep such a reader current, and answering
     * would pair every HEARTBEAT with another for as long as the writer
     * streams. A NACK that requests a repair moves the next round of that
     * schedule one wait later (see "Heartbeats after a write").
     *
     * A reader that acknowledges less than it did before has started over:
     * its participant lost this participant's SPDP lease, forgot this
     * writer, and matched it again (§8.5.3.2), while this side kept the
     * proxy. The proxy restarts as a new match (rematch_reader()) before the
     * ACKNACK is applied, so the reader receives what a newly matched reader
     * would, and the rematch listener (set_rematch_listener()) runs once the
     * ACKNACK is applied. An ACKNACK that acknowledges nothing (base 0 or 1)
     * restarts a reader that had acknowledged changes even when its count is
     * not above the last one, since a re-matched reader may restart its
     * count; a delayed ACKNACK that acknowledges something stays a duplicate.
     *
     * @param[in] ctx Parse context; supplies the sender's GUID prefix.
     * @param[in] msg The decoded ACKNACK.
     *
     * Verification:
     * - Correct means: no ACKNACK from a reader that has acknowledged before
     *   elicits a HEARTBEAT unless it NACKs, so a streaming writer sends about
     *   one datagram per sample to such a reader; and a reader that matched
     *   this writer again receives what a newly matched reader would; a
     *   non-final announcement is always answered, by a final HEARTBEAT
     *   when the writer has written nothing.
     * - Covered by: TC-SWR-8.4.3-001, TC-SWR-8.4.3-002, TC-SWR-8.4.3-003, TC-SWR-8.4.3-004,
     *   TC-SWR-8.4.9-001, TC-SWR-8.2.2-003, TC-SWR-8.4.1.4-004,
     *   TC-SWR-8.4.1.4-005, TC-SWR-8.4.1.4-006, TC-SWR-8.4.9.1-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.3, §8.4.9.2.8, §8.4.9.2.12, §8.4.15.4,
     *   §8.4.1.4, §8.5.3.2
     * - Fast DDS 2.6 (Humble) src/cpp/rtps/writer/ReaderProxy.cpp,
     *   `acked_changes_set`: non-volatile writers rewind a reader that
     *   acknowledges 0 after losing its lease.
     */
    void on_acknack(const ParseContext& ctx, const ParsedAckNack& msg) noexcept;

    /**
     * @brief Callback for a matched reader that started over (set_rematch_listener()).
     *
     * @param[in] context The pointer given to set_rematch_listener().
     */
    using RematchListener = void (*)(void* context) noexcept;

    /**
     * @brief Installs the callback on_acknack() makes when a matched reader started over.
     *
     * A reader starts over when its participant lost this participant's SPDP
     * lease and matched this writer again (on_acknack()). The writer then
     * replays its history to it, but a stock reader that saw those changes
     * before the lease loss treats them as duplicates: Fast DDS keeps the
     * last sequence number it delivered from a writer it dropped by lease
     * expiry and discards anything at or below it. An owner whose newest
     * change that reader must take again writes a new change from the
     * callback. The callback runs once the ACKNACK is fully applied, under
     * the caller's participant lock, and may write to this writer.
     *
     * @param[in] listener Callback, or null to remove it.
     * @param[in] context  Passed back to `listener`; must outlive the writer.
     *
     * Verification:
     * - Correct means: the callback runs once per ACKNACK that restarts a
     *   reader and never for any other ACKNACK, including a newly matched
     *   reader's first one.
     * - Covered by: TC-SWR-8.4.1.4-004, TC-SWR-8.4.1.4-007.
     *
     * References:
     * - Fast DDS 2.6 (Humble) src/cpp/rtps/reader/RTPSReader.cpp,
     *   `may_remove_history_record`; src/cpp/rtps/builtin/discovery/endpoint/EDP.cpp,
     *   `unpairWriterProxy` (removed_by_lease)
     */
    void set_rematch_listener(RematchListener listener, void* context) noexcept {
        rematchListener_.fn = listener;
        rematchListener_.context = context;
    }

    /**
     * @brief Callback asking whether a participant has a reader waiting to match this writer.
     *
     * @param[in] context   The pointer given to set_waiting_reader_query().
     * @param[in] writer    GUID of the asking writer.
     * @param[in] requester GUID prefix of the remote participant.
     * @return `true` when a reader of `requester` is compatible with this writer but holds no
     *   proxy yet.
     */
    using WaitingReaderQuery = bool (*)(void* context, const Guid& writer,
                                        const GuidPrefix& requester) noexcept;

    /**
     * @brief Installs the query a service reply writer uses to see readers that have not bound.
     *
     * A reader waiting for a proxy is absent from matched(). A reply for a
     * requester with such a reader must stay in the history, even when the
     * requester's bound readers have acknowledged it, so that it is replayed
     * once the waiting reader binds.
     *
     * @param[in] query   Query, or null for none.
     * @param[in] context Passed back to `query`; must outlive the writer.
     *
     * Verification:
     * - Correct means: a reply is neither released by delivery nor dropped on unmatch while the
     *   query reports a waiting reader of its requester.
     * - Covered by: TC-SWR-8.4.7-010.
     *
     * References:
     * - OMG DDS-RPC 1.0 §7.8.2 (related sample identity)
     */
    void set_waiting_reader_query(WaitingReaderQuery query, void* context) noexcept {
        waitingReaderQuery_.fn = query;
        waitingReaderQuery_.context = context;
    }

    /**
     * @brief Processes a NACK_FRAG: the named fragments are resent after nackResponseDelay.
     *
     * A reader that has part of a fragmented change asks for the rest with
     * a NACK_FRAG. The change is requested as for a NACK, so the repair goes
     * out from tick() once nackResponseDelay has passed, and a change no
     * longer held is answered with GAP; the repair carries only the named
     * fragments (record_fragment_repair()). Resending every fragment would
     * put the fragments the reader lacks back behind the ones it holds, and
     * on a link whose receive buffer takes fewer than all of them the same
     * ones would be lost on every retry. A NACK_FRAG whose count is not above
     * the last one processed for the reader is a duplicate and is ignored, and
     * so is any NACK_FRAG from a reader served best-effort (serves_reliably()).
     * Like a NACK, it moves the next round of the HEARTBEAT schedule after a
     * write one wait later (see "Heartbeats after a write").
     *
     * @param[in] ctx Parse context; supplies the sender's GUID prefix.
     * @param[in] msg The decoded NACK_FRAG.
     *
     * Verification:
     * - Correct means: after nackResponseDelay the reader receives exactly the
     *   fragments it named (the whole change when it is not fragmented, or
     *   when the request cannot be recorded), a HEARTBEAT follows, and a
     *   repeated count sends nothing; a scheduled round after a write is no
     *   sooner than one wait after the NACK_FRAG.
     * - Covered by: TC-SWR-8.4.4-001, TC-SWR-8.4.4-002, TC-SWR-8.4.4-003,
     *   TC-SWR-8.4.15-010.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.4, §8.3.7.7 (NACK_FRAG)
     */
    void on_nack_frag(const ParseContext& ctx, const ParsedNackFrag& msg) noexcept;

    /**
     * @brief Runs the writer's timed behavior.
     *
     * First, while a TRANSIENT_LOCAL replay is pending, sends up to
     * RTPS_REPLAY_DATAGRAMS_PER_TICK datagrams of it (drain_replays()). Then,
     * for each reader whose nackResponseDelay has elapsed, resends
     * its REQUESTED changes (GAPping any the history evicted) and follows
     * them with a directed final HEARTBEAT. Then, once per heartbeatPeriod,
     * sends a HEARTBEAT to each reader served reliably that still has
     * unacknowledged changes, and restarts the count toward the next
     * piggybacked HEARTBEAT. Then, when a round of the HEARTBEAT schedule
     * after a write is due and the periodic HEARTBEAT did not just go out,
     * sends a non-final HEARTBEAT directed to each reader served reliably
     * that has not acknowledged the newest change and has no repair waiting;
     * the schedule ends once no reader is behind. A reader served best-effort
     * requests nothing and is never announcing, so tick() sends it nothing.
     *
     * The repair pass over the matched readers also finds the next timer, so
     * the participant learns when to tick this writer again without a second
     * pass (RTPSParticipant::tick()).
     *
     * @param[in] now_ms Current rosette::platform::monotonic_ms().
     * @return What ms_until_next_timer(now_ms) returns once the call is done:
     *   0 while a replay still has datagrams to send, UINT32_MAX when no
     *   timer runs.
     *
     * Verification:
     * - Correct means: the return equals ms_until_next_timer(now_ms) called
     *   right after; the sends follow the order above.
     * - Covered by: TC-PART-8.5.1-016, TC-SWR-8.4.2.2-001, TC-SWR-8.4.9-004, TC-SWR-8.4.9-002,
     *   TC-SWR-8.2.2-003, TC-SWR-8.4.4-001, TC-SWR-8.4.9.1-001,
     *   TC-SWR-8.4.1.4-003, TC-SWR-8.4.1.4-010, TC-SWR-8.4.15-006 to TC-SWR-8.4.15-009.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.1 (nackResponseDelay, heartbeatPeriod), §8.4.9.2,
     *   §8.4.9.1, §8.4.15.4
     */
    uint32_t tick(uint32_t now_ms) noexcept;

    const Guid&     guid()        const noexcept { return guid_; }
    ReliabilityKind reliability() const noexcept { return reliability_; }
    DurabilityKind  durability()  const noexcept { return durability_; }
    const HistoryCache& cache()   const noexcept { return writer_cache_; }

    /// @brief nackResponseDelay (§8.4.1.1): the longest a repair waits after its NACK.
    ///
    /// A reader's first repair waits RTPS_REPAIR_FIRST_DELAY_MS, or this value
    /// when it is shorter; see "Repair backoff" in the file comment.
    uint32_t nack_response_delay() const noexcept { return nack_delay_ms_; }

    void nack_response_delay(uint32_t ms) noexcept {
        nack_delay_ms_ = ms;
        mark_timers_stale();
    }

    /// heartbeat_period() — §8.4.1.1, p. 104.
    uint32_t heartbeat_period() const noexcept { return hb_period_ms_; }

    void heartbeat_period(uint32_t ms) noexcept {
        hb_period_ms_ = ms;
        mark_timers_stale();
    }

    /**
     * @brief Names the participant's stale-timers flag, which this writer
     *   sets when the application brings one of its timers nearer.
     *
     * A participant walks its endpoints only when its soonest timer is due
     * or its timers are stale (RTPSParticipant::tick()). Datagrams, matches
     * and endpoint changes pass through the participant, which marks the
     * flag itself; the application calls the writer directly, so the writer
     * marks it for those calls: a write starts the heartbeat period for
     * readers that were fully acknowledged, and a changed heartbeat period
     * or NACK response delay moves a running timer.
     *
     * @param[in] stale Set to true on each such call, never cleared here;
     *   null for a writer no participant caches the timers of. Must outlive
     *   the writer.
     *
     * Verification:
     * - Correct means: after any application call that can make
     *   ms_until_next_timer() return less than before, `*stale` is true.
     * - Covered by: TC-PART-8.5.1-015, TC-PART-8.5.1-016 (tests/spec).
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.9.2 (heartbeat and repair timers)
     */
    void set_timers_stale_flag(bool* stale) noexcept { timersStale_ = stale; }

    /**
     * @brief Makes this a service reply writer that drops each reply once its requester has it.
     *
     * A ROS 2 service answers every request on one reply writer, and each
     * reply names its request in PID_RELATED_SAMPLE_IDENTITY. The requesting
     * client's reply reader lives in the same participant as the request
     * writer named there, so it shares that GUID prefix. With this on, a
     * reply leaves the history as soon as every matched reader with that
     * prefix is done with it (ReaderProxy::is_done_with), whatever the
     * writer's durability and whatever other clients' readers have seen:
     * those readers discard replies to other clients' requests. A reply
     * whose requester has no matched reader yet stays, so a TRANSIENT_LOCAL
     * reply writer still delivers it when that reader matches late, until
     * KEEP_LAST evicts it. A change without a related sample identity is
     * left to the writer's durability rule.
     *
     * @param[in] on True for a service reply writer.
     *
     * Verification:
     * - Correct means: a reply is released once, and only once, the
     *   requester's matched readers are done with it; a reply whose
     *   requester has not matched stays and reaches that reader when it
     *   matches.
     * - Covered by: TC-SWR-8.4.7-007 (with its per-reply HEARTBEAT), TC-SWR-8.4.7-008.
     *
     * References:
     * - OMG DDS-RPC 1.0 §7.8.2 (related sample identity)
     * - rmw_rosette/src/service_endpoints.cpp (reply writer configuration)
     */
    void release_replies_on_delivery(bool on) noexcept { releaseRepliesOnDelivery_ = on; }

    /// @brief True for a service reply writer (see release_replies_on_delivery(bool)).
    bool release_replies_on_delivery() const noexcept { return releaseRepliesOnDelivery_; }

    /**
     * @brief Releases the replies a reader that has just bound was the last to hold.
     *
     * A reader waiting for a proxy keeps the replies to its requester in the
     * history (reply_delivered()), and the match table clears its waiting mark
     * only after matched_reader_add() returns. A BEST_EFFORT reader that binds
     * is sent the replay and never acknowledges, so no ACKNACK follows to
     * trigger the release; the participant calls this once the mark is clear.
     * Only a service reply writer holds replies for waiting readers, so any
     * other writer does nothing.
     *
     * Verification:
     * - Correct means: after a waiting best-effort reader binds and this runs,
     *   the reply sent to it is released unless another reader of a requester
     *   still waits; a writer that is not a reply writer keeps its history.
     * - Covered by: TC-PART-8.4.1.4-008.
     *
     * References:
     * - OMG DDS-RPC 1.0 §7.8.2 (related sample identity)
     * - OMG DDSI-RTPS 2.5 §8.4.9.1 (best-effort StatefulWriter)
     */
    void on_waiting_reader_bound() noexcept;

    /**
     * @brief Changes KEEP_LAST evicted before their readers had them.
     *
     * A full history evicts its oldest change to make room for a new one
     * (§8.3.3.1). That is the point of KEEP_LAST when every reader already
     * has the oldest change, and a loss when one does not: a reader that
     * then asks for it is sent a GAP and never receives it. This counts the
     * losses on a RELIABLE writer. A change counts when a matched reader
     * served reliably has not acknowledged it, and, on a service reply
     * writer, when its requester has not received it (reply_delivered()),
     * which includes a reply waiting for its client to match. A BEST_EFFORT
     * writer repairs nothing, so it counts nothing, and a BEST_EFFORT reader
     * of a RELIABLE writer is never repaired, so a change only it lacks does
     * not count either. The 1st, 2nd, 4th, 8th, ... eviction
     * counted also logs a warning naming the writer and the sequence number.
     *
     * On a service reply writer any count is a lost reply: more replies were
     * in flight at once than its depth (RMW_ROSETTE_REPLY_DEPTH) while one of
     * them needed a repair or waited for its client to match. On a publisher
     * of latest values (a state topic at KEEP_LAST(1)), evicting a sample a
     * slow reader has not acknowledged is what KEEP_LAST is for, and the
     * count measures how many samples that reader missed.
     *
     * @return Evictions counted since the writer was created; wraps at 2^32.
     *
     * Verification:
     * - Correct means: evicting a change some matched reader has not
     *   acknowledged, or an undelivered reply, counts once; evicting a change
     *   every reader acknowledged, one with no reader matched on a writer
     *   that is not a reply writer, or one only best-effort readers lack,
     *   counts nothing.
     * - Covered by: TC-SWR-8.4.7-013, TC-SWR-8.4.7-014, TC-SWR-8.4.9.1-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.3.3.1 (KEEP_LAST), §8.4.9.2.12 (GAP for an
     *   irrelevant change)
     */
    uint32_t evicted_unacknowledged() const noexcept { return evictedUnacknowledged_; }

    /**
     * @brief True when every matched reader has acknowledged the newest change.
     *
     * Acknowledgments are cumulative, so this means every change in the
     * history is acknowledged. Only readers served reliably are asked: an
     * empty history, any BEST_EFFORT writer, and a writer whose readers are
     * all BEST_EFFORT report true.
     *
     * Verification:
     * - Covered by: TC-SWR-8.4.7-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.7.1
     */
    bool acknowledged_by_all() const noexcept;

    /**
     * @brief True when every matched reader of one remote participant has acknowledged the newest
     * change.
     *
     * The participant asks this of each of its writers before it parks a
     * peer (RTPSParticipant::park_peer()): once parked, the peer's readers
     * are unmatched, and a change they had not acknowledged would reach
     * them only when the peer is reactivated.
     *
     * @param[in] prefix GUID prefix of the remote participant.
     * @return `true` when no matched reader served reliably has that prefix,
     *   for a BEST_EFFORT writer, for an empty history, and when every such
     *   reader with that prefix has acknowledged the newest change.
     *
     * Verification:
     * - Correct means: the answer ignores readers of other participants,
     *   and is false while any reader of `prefix` has an unacknowledged
     *   change.
     * - Covered by: TC-PART-8.5.3-012 (a peer with unacknowledged SEDP is
     *   not parked).
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.7.1 (is_acked_by_all), §8.4.7.5 (ReaderProxy)
     */
    bool acknowledged_by_participant(const GuidPrefix& prefix) const noexcept;

    /**
     * @brief Milliseconds tick() can be deferred at `now_ms`.
     *
     * 0 while a TRANSIENT_LOCAL replay is pending, so the next tick() goes on
     * with it; otherwise the soonest of the next periodic HEARTBEAT and the
     * next round of the HEARTBEAT schedule after a write (both only while
     * some matched reader has unacknowledged changes) and the end of any
     * pending nackResponseDelay; UINT32_MAX when none applies, so an idle
     * writer never wakes the CPU.
     *
     * @param[in] now_ms Current rosette::platform::monotonic_ms().
     * @return Delay in milliseconds; 0 when overdue.
     *
     * Verification:
     * - Covered by: TC-SWR-8.4.7-002, TC-SWR-8.4.9-004, TC-SWR-8.4.1.4-010.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.7.1, §8.4.9.2 (T5-T7)
     */
    uint32_t ms_until_next_timer(uint32_t now_ms) const noexcept;

    /// @brief True while some matched reader is being replayed this writer's
    ///   TRANSIENT_LOCAL history from tick() (drain_replays()).
    bool replay_pending() const noexcept { return replayPending_; }

    /// @brief Number of matched readers (§8.4.7.1 matched_readers).
    uint8_t matched_reader_count() const noexcept { return readers_.count; }

    /**
     * @brief Calls `visit(const Guid&)` with the GUID of each matched reader, in match order.
     *
     * `visit` returns `true` to stop early. A reader still waiting for a proxy is not visited.
     *
     * @return `true` when `visit` stopped the walk.
     */
    template <typename Visit>
    bool any_matched_reader(Visit&& visit) const noexcept {
        for (const ReaderProxy& proxy : matched()) {
            if (visit(proxy.remoteReaderGuid)) {
                return true;
            }
        }

        return false;
    }

    /**
     * @brief The sequence number the next write assigns: lastChangeSequenceNumber + 1
     *   (§8.4.7.1).
     *
     * Lets a caller embed the number in a payload before writing it, as the
     * Cyclone DDS service request header requires; the caller must hold the
     * lock that serializes writes to this writer until the write.
     */
    SequenceNumber next_sequence_number() const noexcept { return nextSN_; }

    /// @brief Readers this writer is always granted proxies for (its floor).
    uint8_t min_matched_readers() const noexcept { return readers_.floor; }

    /// @brief Most readers this writer matches at once (its cap).
    uint8_t max_matched_readers() const noexcept { return readers_.cap; }

    /// @brief Whether matched_reader_add() of a new reader would now get a
    /// proxy: below the cap, and below the floor or with an unpromised one free.
    bool may_add_reader() const noexcept { return pool_.may_bind(readers_); }

protected:
    /**
     * @brief Binds the writer to storage owned by the derived object.
     *
     * The storage must be constructed before this constructor runs
     * (StatefulWriterStorage holds it in a base class initialized first) and
     * outlive the writer.
     *
     * @param[in] guid          This writer's GUID (§8.2.4).
     * @param[in] reliability   RELIABLE or BEST_EFFORT (§8.3.3).
     * @param[in] durability    VOLATILE or TRANSIENT_LOCAL (§8.3.3).
     * @param[in] transport     Transport the writer sends on; outlives the writer.
     * @param[in] history       The writer's history; its capacity is the KEEP_LAST depth.
     * @param[in] pool          The pool the writer binds reader proxies from.
     *   Its owner has reserved `min_readers` proxies for this writer
     *   (ProxyPool::reserve()); it outlives the writer.
     * @param[in] min_readers   The writer's floor: matches always granted.
     * @param[in] max_readers   The writer's cap, at least `min_readers` and 1.
     * @param[in] nack_delay_ms nackResponseDelay (§8.4.1.1).
     * @param[in] hb_period_ms  heartbeatPeriod (§8.4.1.1).
     */
    StatefulWriter(const Guid& guid, ReliabilityKind reliability, DurabilityKind durability,
                   ITransport& transport, HistoryCache& history, ReaderProxyPool& pool,
                   uint8_t min_readers, uint8_t max_readers, uint32_t nack_delay_ms,
                   uint32_t hb_period_ms) noexcept;

private:
    /**
     * @brief Sends `proxy` a GAP declaring the sequence numbers in `irrelevant` irrelevant.
     *
     * @param[in] proxy      Reader to address (its best unicast locator).
     * @param[in] irrelevant Sequence numbers the writer will not send it.
     *
     * Verification:
     * - Correct means: the GAP decodes (run plus bitmap) to exactly
     *   `irrelevant`, addressed to the proxy's readerId.
     * - Covered by: TC-SWR-8.4.9-001.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.3.7.4, §8.4.9.2.12
     */
    void send_gap(const ReaderProxy& proxy, const SequenceNumberSet& irrelevant) noexcept;

    /**
     * @brief Sorts NACKed changes into repairs for `proxy` and one GAP.
     *
     * A NACKed change that is relevant to the reader and still in the
     * history becomes REQUESTED, repaired by tick() after nackResponseDelay.
     * Every other NACKed change the writer has assigned is irrelevant to the
     * reader and is named in one GAP sent now: a change written before a
     * VOLATILE reader matched (its HEARTBEAT advertises the whole history,
     * so a reader that matched mid-stream NACKs those), and a change KEEP_LAST
     * evicted or remove_change() dropped. Without that GAP the reader
     * requests the change until HEARTBEAT firstSN passes it and then reports
     * it as a lost sample (Fast DDS raises SAMPLE_LOST, which rclpy prints as
     * "A message was lost"). Sequence numbers not yet written are ignored.
     *
     * @param[in,out] proxy     Reader that sent the ACKNACK or NACK_FRAG.
     * @param[in]     requested The sequence numbers it lacks.
     * @param[in]     now_ms    Current rosette::platform::monotonic_ms().
     *
     * Verification:
     * - Correct means: every requested SN below the next SN to be written is
     *   either REQUESTED (relevant and held) or named in the GAP, never both.
     * - Covered by: TC-SWR-8.4.9-001, TC-SWR-8.4.9-002.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.9.2.8 (requested changes), §8.4.9.2.12
     *   (irrelevant changes are sent as GAP), §8.7.2.2.1 (VOLATILE durability)
     */
    void answer_nack(ReaderProxy& proxy, const SequenceNumberSet& requested,
                     uint32_t now_ms) noexcept;

    /**
     * @brief Lowest sequence number a reader matched now is to receive.
     *
     * @return 1 for a TRANSIENT_LOCAL writer, which replays its history to
     *   the reader (§8.7.2.2); the next sequence number for a VOLATILE one,
     *   whose earlier changes are irrelevant to it (§8.7.2.2.1).
     */
    SequenceNumber first_relevant_for_new_reader() const noexcept;

    /**
     * @brief Restarts a matched reader's proxy as a new match.
     *
     * on_acknack() calls this for a reader that has started over after its
     * participant lost this participant's SPDP lease and matched this writer
     * again. The proxy then starts where matched_reader_add() would start
     * it, and any fragment repair pending for it is dropped; on_acknack()
     * then replays a TRANSIENT_LOCAL writer's history to it.
     *
     * @param[in,out] proxy The reader's proxy; it stays matched.
     *
     * Verification:
     * - Correct means: the reader then receives exactly what a newly matched
     *   reader receives: the history for TRANSIENT_LOCAL, GAPs for earlier
     *   changes it NACKs for VOLATILE.
     * - Covered by: TC-SWR-8.4.1.4-004, TC-SWR-8.4.1.4-006.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_add), §8.7.2.2
     */
    void rematch_reader(ReaderProxy& proxy) noexcept;

    /// @brief The matched proxy for `g`, or null.
    ReaderProxy* find_proxy(const Guid& g) noexcept;

    /// @brief The proxies of the matched readers, in match order.
    ReaderProxyPool::Range<ReaderProxy> matched() noexcept { return pool_.bound(readers_); }

    ReaderProxyPool::Range<const ReaderProxy> matched() const noexcept {
        return static_cast<const ReaderProxyPool&>(pool_).bound(readers_);
    }

    /**
     * @brief Sends one change to one matched reader, as DATA or DATA_FRAGs,
     *   optionally followed by a HEARTBEAT in the same datagram.
     *
     * The proxy's sent and requested state is the caller's to update: a
     * send the transport refuses, or a reader with no locator, is treated
     * as a datagram lost on the wire, which reliable repair recovers.
     *
     * A change whose payload has headroom is framed in place
     * (send_data_in_place()); any other is copied into a message built for
     * it. With `heartbeat`, a HEARTBEAT (final flag clear, addressed to the
     * reader) follows the DATA, or the last DATA_FRAG, in the same RTPS
     * message whenever that message still fits the datagram limit and, when
     * framed in place, the payload block has kRtpsHeartbeatTailroom to spare;
     * otherwise it is sent in a datagram of its own right after.
     *
     * @param[in] ch        Change from the writer history.
     * @param[in] proxy     Reader to send to, at its best unicast locator.
     * @param[in] heartbeat Also send a HEARTBEAT advertising the history's
     *   current range; heartbeatCount_ must already be advanced for it.
     * @param[in] only_fragments For a fragmented change, the fragments to
     *   send; null for all.
     *   Ignored for a change sent as one DATA.
     * @return `true` when every DATA or DATA_FRAG datagram was handed to the
     *   transport.
     *
     * Verification:
     * - Correct means: every datagram is within the limit; with `heartbeat`,
     *   exactly one HEARTBEAT reaches the reader, inside the DATA's datagram
     *   when it fits, and parses as a valid submessage after the DATA.
     * - Covered by: TC-SWR-8.4.15-001, TC-SWR-8.4.15-003, TC-SWR-8.4.15-004.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.9.2 (reliable StatefulWriter), §8.4.14.1,
     *   §8.4.15.4 (piggybacked HEARTBEAT), §8.3.3 (a message carries any
     *   number of submessages)
     */
    bool send_data_to(const HistoryChange& ch, ReaderProxy& proxy, bool heartbeat = false,
                      const FragmentRepairSet* only_fragments = nullptr) noexcept;

    /**
     * @brief Sends a change stored without a payload, building the payload for this send.
     *
     * Asks the PayloadBuilder for the bytes, sends a copy of the change
     * carrying them through send_data_to(), and releases the block when the
     * send returns (ITransport::send_unicast() does not keep it). When the
     * builder returns nothing the change is treated as a lost datagram: a
     * requested HEARTBEAT still goes out, so a reliable reader learns the
     * range and NACKs the change again.
     *
     * @param[in] ch             Stored change with an empty payload.
     * @param[in] proxy          Reader to send to.
     * @param[in] heartbeat      As for send_data_to().
     * @param[in] only_fragments As for send_data_to().
     * @return `true` when every datagram was handed to the transport.
     *
     * Verification:
     * - Correct means: the reader receives the same DATA it would for a
     *   stored payload; a failed build leaves the change for repair.
     * - Covered by: TC-SEDP-8.5.4-015, TC-SEDP-8.5.4-016.
     */
    bool send_built_data_to(const HistoryChange& ch, ReaderProxy& proxy, bool heartbeat,
                            const FragmentRepairSet* only_fragments) noexcept;

    /**
     * @brief Frames a change as DATA inside its own payload block and sends it.
     *
     * The zero-copy path of §9.4.5.3: the RTPS header, DATA submessage
     * header, and inline QoS are prepended into the headroom the payload was
     * allocated with, and with `heartbeat` a HEARTBEAT submessage is appended
     * into its tailroom, so the datagram is sent without copying the
     * payload. The caller has checked that the headroom (and, with
     * `heartbeat`, the tailroom) is there.
     *
     * @param[in] ch        Change whose payload has kRtpsDataHeadroom plus
     *   its inline QoS size of headroom.
     * @param[in] proxy     Reader to address the DATA to.
     * @param[in] dest      The reader's locator.
     * @param[in] heartbeat Append a HEARTBEAT; the payload has
     *   kRtpsHeartbeatTailroom past its size.
     * @return `true` when the transport accepted the datagram.
     *
     * Verification:
     * - Correct means: the datagram parses as header, DATA, and (with
     *   `heartbeat`) HEARTBEAT, and the change's stored payload bytes and
     *   size are unchanged afterwards.
     * - Covered by: TC-SWR-8.4.15-003.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §9.4.5.3 (DATA), §9.4.5.5 (HEARTBEAT), §8.4.15.4
     */
    bool send_data_in_place(const HistoryChange& ch, ReaderProxy& proxy, const Locator& dest,
                            bool heartbeat) noexcept;

    /**
     * @brief Sends a change too large for one datagram as DATA_FRAG submessages.
     *
     * Splits the serializedPayload (the stored payload, preceded by the
     * CDR_LE header when the change is not preframed) into fragments whose
     * size is a multiple of 4 octets, so each RTPS message, one DATA_FRAG
     * per datagram, fits the transport's datagram limit. Fragment 1 carries
     * the encapsulation header; inline QoS rides in every fragment, so a
     * reader holding any fragment knows the sample's related identity. A
     * NACK resends every fragment; a NACK_FRAG resends the fragments it names
     * (`only_fragments`).
     *
     * With `heartbeat`, the HEARTBEAT rides after the last fragment when that
     * datagram has room for it under the limit, and otherwise follows in a
     * datagram of its own.
     *
     * @param[in] ch        Change from the writer history.
     * @param[in] proxy     Reader to send to.
     * @param[in] dest      The reader's locator.
     * @param[in] heartbeat Also send a HEARTBEAT, as for send_data_to().
     * @param[in] only_fragments The fragments to send; null sends every fragment.
     * @return `true` when every fragment was handed to the transport.
     *
     * Verification:
     * - Correct means: every datagram is within the limit, reassembly
     *   restores the header plus payload, and with `heartbeat` exactly one
     *   HEARTBEAT reaches the reader.
     * - Covered by: TC-SWR-8.4.14-001, TC-SWR-8.4.15-004;
     *   tests/ros2/run_rmw_frag_loopback.sh.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.14.1, §9.4.5.4 (DATA_FRAG), §8.4.15.4
     */
    bool send_fragments_to(const HistoryChange& ch, ReaderProxy& proxy, const Locator& dest,
                           bool                     heartbeat,
                           const FragmentRepairSet* only_fragments = nullptr) noexcept;

    /**
     * @brief Records which fragments of change `sn` a NACK_FRAG from `proxy` asked for.
     *
     * The writer holds one pending fragment repair: a board rarely has more
     * than one reader repairing a fragmented change at once, and the record
     * costs a pointer, a sequence number and a FragmentRepairSet rather than
     * a FragmentNumberSet per reader proxy. A second NACK_FRAG from the same
     * reader for the same change adds its fragments; one from another
     * reader, or for another change, while the record is taken, leaves its
     * change to be resent whole, as is one naming a fragment the set cannot
     * hold (above FragmentRepairSet::kMaxFragment). tick()
     * consumes the record when it repairs that reader.
     *
     * @param[in] proxy     Reader that sent the NACK_FRAG.
     * @param[in] sn        The fragmented change it names.
     * @param[in] fragments The fragment numbers it asks for.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.3.7.5 (NACK_FRAG), §8.4.14.1
     */
    void record_fragment_repair(const ReaderProxy& proxy, const SequenceNumber& sn,
                                const FragmentNumberSet& fragments) noexcept;

    /// A NACK_FRAG waiting for nackResponseDelay (record_fragment_repair()).
    struct FragmentRepair {
        const ReaderProxy* proxy     = nullptr;  ///< Requesting reader; null when free.
        SequenceNumber     sn        = {};
        FragmentRepairSet  fragments = {};
    };

    /**
     * @brief Sends every UNSENT change to every matched reader.
     *
     * Each change is marked sent before it goes to the transport, as the
     * repair path marks a change underway before resending it. A send that
     * fails (pool exhausted, transport refused, reader without a locator)
     * is thereby a lost datagram: a reliable reader requests it again, a
     * best-effort reader loses it, and the loop always terminates.
     *
     * A reader being replayed to (ReaderProxy::replaying) is skipped: its
     * UNSENT changes, the new one included, go out in sequence order from
     * drain_replays(), within its budget.
     *
     * With `with_heartbeat`, the newest change goes to each reader with a
     * HEARTBEAT in the same datagram (send_data_to()), all sharing one count,
     * and the write count toward the next one restarts. Older changes sent in
     * the same pass carry none: the HEARTBEAT after the newest one advertises
     * them too. The write paths pass heartbeat_due().
     *
     * @param[in] with_heartbeat Piggyback a HEARTBEAT on the newest change's
     *   datagram to each reader served reliably; a reader served best-effort
     *   gets the change alone.
     *
     * Verification:
     * - Correct means: every UNSENT change is attempted once per reader and
     *   leaves UNSENT whether or not the send succeeds; a HEARTBEAT reaches
     *   every matched reader with the piggyback_interval()-th write since the
     *   last HEARTBEAT, with a write RTPS_FAST_HEARTBEAT_DELAY_MS or more after
     *   the previous write, or with the first write
     *   RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS after the last HEARTBEAT, and with
     *   no write before it.
     * - Covered by: TC-SWR-8.4.9-005, TC-SWR-8.4.15-001, TC-SWR-8.4.15-002,
     *   TC-SWR-8.4.15-009, TC-SWR-8.4.15-011, TC-SWR-8.4.15-012.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.9.2 (reliable StatefulWriter, UNSENT ->
     *   UNACKNOWLEDGED), §8.4.8.1 (best-effort), §8.4.15.4 (piggybacked
     *   HEARTBEAT)
     */
    void send_unsent_changes(bool with_heartbeat = false) noexcept;

    /**
     * @brief Sends the next part of each pending TRANSIENT_LOCAL replay,
     *   spending RTPS_REPLAY_DATAGRAMS_PER_TICK datagrams for the whole writer.
     *
     * matched_reader_add(), and on_acknack() for a reader that started over,
     * mark the proxy replaying instead of sending its history at once. This
     * runs from tick() and walks the replaying proxies in match order,
     * starting where the previous pass stopped, sending each its UNSENT
     * changes in sequence order (send_replay_datagram()) until the budget is
     * spent. The budget is charged in datagrams actually sent, fragments and
     * HEARTBEATs included, and one datagram for an attempt that sends none
     * (a payload that could not be built or framed is a lost datagram the
     * reader repairs), so an exhausted pool cannot make a pass attempt the
     * whole history; a change already being sent is not split, so a pass
     * overshoots by at most the rest of one change's datagrams. The next
     * pass starts at the proxy after the last one served, so a reader that
     * keeps receiving new changes cannot hold the budget against the others.
     * A proxy with nothing left UNSENT stops replaying; the writer's replay
     * is pending while any proxy still is.
     *
     * Packing sizes each following change before building it, so every
     * change built is sent in the datagram it was built for and nothing is
     * held between datagrams or ticks.
     *
     * Verification:
     * - Correct means: a tick() stops attempting once the budget of datagrams
     *   is spent (an attempt that sends none costs one), finishing at most
     *   the change in progress; every cached
     *   change reaches every replaying reader exactly once, in sequence
     *   order, the newest with the replay's HEARTBEAT when the writer serves
     *   the reader reliably; every replaying reader is served within as many
     *   passes as there are replaying readers; once nothing is UNSENT the
     *   writer reports no pending replay.
     * - Covered by: TC-SWR-8.4.1.4-003, TC-SWR-8.4.1.4-008, TC-SWR-8.4.1.4-010,
     *   TC-SWR-8.4.1.4-011, TC-SWR-8.4.1.4-012, TC-SWR-8.4.1.4-013,
     *   TC-SWR-8.4.1.4-015.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.7.2.2 (TRANSIENT_LOCAL replay), §8.4.9.2,
     *   §8.4.15.4 (piggybacked HEARTBEAT)
     */
    void drain_replays() noexcept;

    /**
     * @brief Sends one replay datagram to @p proxy: its lowest UNSENT change,
     *   and after it as many of the next ones as fit in the same block.
     *
     * A change with a stored payload, or one too large for one datagram,
     * goes alone through send_data_to(). A writer that builds payloads on
     * demand (set_payload_builder(), the SEDP announcers) frames the first
     * change in its own block, as send_data_in_place() does, then appends
     * each following change's DATA submessage into the space left in that
     * block for as long as the next one fits (pack_following_changes()), the
     * block being whatever size class the first payload needed: nothing
     * larger is taken to make room. The datagram holding the newest change
     * takes the replay's HEARTBEAT when the writer serves the reader
     * reliably, in the same block when it fits and in a datagram of its own
     * when not.
     *
     * @param[in,out] proxy A replaying reader.
     * @return true when a datagram was sent or attempted (a change left
     *   UNSENT); false when the proxy had nothing UNSENT.
     *
     * Verification:
     * - Correct means: every DATA in a datagram is a well-formed §9.4.5.3
     *   submessage for its own sequence number, in order, and the datagram
     *   never exceeds its block or the transport's datagram limit.
     * - Covered by: TC-SWR-8.4.1.4-011.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.3.3 (a message carries several submessages),
     *   §9.4.1, §9.4.5.3 (DATA), §8.4.15.4
     */
    bool send_replay_datagram(ReaderProxy& proxy) noexcept;

    /// @brief Frames @p view, which holds @p ch's payload (@p payload_size
    ///   octets) with headroom, as an RTPS message with one DATA for
    ///   @p reader_id: prepends the inline QoS, the DATA header and the message
    ///   header (§9.4.5.3). Sends nothing; false, leaving the headers partly
    ///   written, when the headroom is short.
    bool frame_data_in_place(BufRef& view, const HistoryChange& ch, uint32_t payload_size,
                             const EntityId& reader_id) const noexcept;

    /**
     * @brief Fills the rest of the block holding a framed replay datagram with
     *   @p proxy's following UNSENT changes, each as one more DATA submessage.
     *
     * Moves the framed message to the start of its block first, so the room
     * left is the whole rest of the block even when the builder reserved
     * more headroom than the change used. Then, for each next UNSENT change,
     * asks the PayloadSizer for its size and, when its DATA submessage fits
     * in what is left, builds it, appends it (append_built_data()), and marks
     * it sent. Stops at the first change that does not fit, a change with a
     * stored payload, a payload that cannot be built, a writer with no
     * sizer, or after a payload whose length is not a multiple of 4, since
     * every submessage starts on a 4-octet boundary (§9.4.1). A payload
     * built larger than its size said is released unsent, the change left
     * UNSENT for the next datagram.
     *
     * @param[in,out] proxy    The reader the datagram is for.
     * @param[in,out] datagram Its framed message, in the first change's block.
     * @param[in]     aligned  The message ends on a 4-octet boundary.
     * @param[out]    last     The newest change the datagram now holds; left
     *   unchanged when nothing was appended.
     * @return Whether the message still ends on a 4-octet boundary, so a
     *   HEARTBEAT may follow it.
     */
    bool pack_following_changes(ReaderProxy& proxy, BufRef& datagram, bool aligned,
                                SequenceNumber& last) noexcept;

    /// @brief Appends a DATA submessage for @p ch, whose built payload is
    ///   @p payload, after the region of @p datagram; false, changing nothing,
    ///   when it does not fit (the block, or the transport's datagram limit).
    bool append_built_data(BufRef& datagram, const HistoryChange& ch, const BufRef& payload,
                           const EntityId& reader_id) const noexcept;

    /// @brief The range a HEARTBEAT advertises: the history's oldest and
    ///   newest change, or lastSN + 1 and lastSN when it is empty (§8.4.2.2).
    void heartbeat_range(SequenceNumber& first, SequenceNumber& last) const noexcept;

    /// @brief Sends one datagram through the transport and counts it, so
    ///   drain_replays() charges the datagrams a send actually put on the wire
    ///   (a fragmented sample is many, a HEARTBEAT alone is one).
    bool send_counted(const BufRef& datagram, const Locator& dest) noexcept {
        ++datagramsSent_;
        return transport_.send_unicast(datagram, dest);
    }

    /// @brief Sends a HEARTBEAT for the current history range to one locator.
    void send_heartbeat_to(const EntityId& reader_id, const Locator& dest, bool final_flag) noexcept;

    /**
     * @brief Writes since the last HEARTBEAT that make the next one due: half
     *   the history depth, at least 1; 1 for a service reply writer.
     *
     * Half the depth leaves the other half of the history holding a lost
     * change while the reader's NACK and the repair travel, so a reader that
     * answers the HEARTBEAT promptly gets the change itself rather than a GAP.
     * A service reply is the last write of its exchange, and the requester
     * acknowledges it only in answer to a HEARTBEAT; carrying one on every
     * reply brings that acknowledgement back within a round trip, so the
     * reply's block returns to the pool (release_replies_on_delivery())
     * before the next request's reply needs one, instead of after a
     * heartbeatPeriod.
     */
    uint32_t piggyback_interval() const noexcept;

    /// @brief True when a RELIABLE writer has made piggyback_interval() writes
    ///   since its last HEARTBEAT, its newest write came at least
    ///   RTPS_FAST_HEARTBEAT_DELAY_MS after the one before, or it last asked
    ///   every reader at least RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS ago, so the
    ///   next send should carry one.
    bool heartbeat_due() const noexcept;

    /// @brief The wait before the next round of the schedule after a write:
    ///   RTPS_FAST_HEARTBEAT_DELAY_MS doubled once per round already sent.
    uint32_t fast_heartbeat_wait() const noexcept {
        return static_cast<uint32_t>(RTPS_FAST_HEARTBEAT_DELAY_MS)
               << (RTPS_FAST_HEARTBEAT_ROUNDS - fastHbRoundsLeft_);
    }

    /// @brief How long `proxy`'s pending repair waits after its NACK ("Repair backoff").
    uint32_t repair_delay(const ReaderProxy& proxy) const noexcept {
        const uint32_t backoff = static_cast<uint32_t>(RTPS_REPAIR_FIRST_DELAY_MS)
                                 << proxy.repairStreak;
        return backoff < nack_delay_ms_ ? backoff : nack_delay_ms_;
    }

    /// @brief Sends the periodic non-final HEARTBEAT to every announcing reader (tick() phase 2).
    void send_periodic_heartbeats(uint32_t now_ms, const SequenceNumber& newest) noexcept;

    /**
     * @brief Spends one round of the schedule after a write (tick() phase 3).
     *
     * @param[in] newest        The newest change; readers that acknowledged it are not asked.
     * @param[in] periodic_sent The periodic HEARTBEAT went out this tick and already asked them.
     */
    void send_fast_heartbeats(uint32_t now_ms, const SequenceNumber& newest,
                              bool periodic_sent) noexcept;

    /// @brief Fills `out` (kRtpsHeartbeatTailroom octets) with a non-final
    ///   HEARTBEAT to `reader_id` for the current range and heartbeatCount_.
    void encode_heartbeat(Octet* out, const EntityId& reader_id) const noexcept;

    /**
     * @brief True when this writer serves `proxy`'s reader by the reliable protocol.
     *
     * The protocol toward each matched reader follows the reliabilityLevel of
     * both the writer and the reader (§8.4.4). A RELIABLE writer may match a
     * BEST_EFFORT reader, and serves it as a best-effort writer would
     * (§8.4.9.1); a BEST_EFFORT writer never matches a RELIABLE reader.
     *
     * @param[in] proxy A proxy of this writer.
     * @return `true` when the writer and the reader are both RELIABLE: the
     *   reader is sent HEARTBEATs, repaired, and waited for. `false` when
     *   either is BEST_EFFORT: the reader is pushed each change once.
     *
     * Verification:
     * - Correct means: no HEARTBEAT, repair or GAP goes to a reader served
     *   best-effort, and its acknowledgment state never holds a change in the
     *   history or counts an eviction.
     * - Covered by: TC-SWR-8.4.9.1-001, TC-SWR-8.4.9.1-002.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.4, §8.4.9.1 (Table 8.65), §8.4.9.2
     * - OMG DDS 1.4 §2.2.3 (RELIABILITY is requested/offered: a RELIABLE
     *   DataWriter matches a BEST_EFFORT DataReader)
     */
    bool serves_reliably(const ReaderProxy& proxy) const noexcept {
        return reliability_ == ReliabilityKind::RELIABLE && proxy.isReliable;
    }

    /// @brief True when every matched reader served reliably has acknowledged `sn`.
    bool all_readers_acked(const SequenceNumber& sn) const noexcept;

    /// @brief True when no matched reader still needs `sn`: each has
    ///   acknowledged it or never had it relevant (ReaderProxy::is_done_with).
    bool all_readers_done_with(const SequenceNumber& sn) const noexcept;

    /**
     * @brief Drops every change no reader still needs.
     *
     * Runs after each event that can finish a change: an ACKNACK, a send
     * pass, and an unmatch. Two rules release a change, and dropping it
     * returns its payload block to the pool instead of holding it until
     * KEEP_LAST evicts it:
     * - VOLATILE durability: a reader that matches later is sent only later
     *   changes, so a change every matched reader is done with
     *   (ReaderProxy::is_done_with) is never sent again. With no reader
     *   matched, every change goes.
     * - A service reply writer (release_replies_on_delivery()): a reply
     *   goes once its requester's matched readers are done with it
     *   (reply_delivered()), whatever the durability.
     * Otherwise a TRANSIENT_LOCAL writer keeps its history for readers that
     * match later.
     *
     * Verification:
     * - Correct means: after the call the history holds exactly the changes
     *   neither rule releases; a NACK for a dropped change is answered with GAP.
     * - Covered by: TC-SWR-8.4.7-003 through TC-SWR-8.4.7-008.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.7.1 (is_acked_by_all), §8.7.2.2.1 (VOLATILE
     *   durability); OMG DDS 1.4 §2.2.3.4 (DURABILITY)
     */
    void release_finished_changes() noexcept;

    /// @brief Drops the replies to `requester` when none of its readers is
    ///   matched or waiting any more (see matched_reader_remove()).
    void drop_replies_to_departed(const GuidPrefix& requester) noexcept;

    /// @brief True when the owner reports a reader of `requester` waiting to bind.
    bool requester_has_waiting_reader(const GuidPrefix& requester) const noexcept;

    /// @brief True when `reply` names a requester whose matched readers are
    ///   all done with it (ReaderProxy::is_done_with(), as each is served), at
    ///   least one of them is matched, and none waits to bind.
    bool reply_delivered(const HistoryChange& reply) const noexcept;

    /// @brief Counts and logs the oldest change, about to be evicted from a
    ///   full history, when a reader still needs it (evicted_unacknowledged()).
    void note_eviction() noexcept;

    Guid            guid_;
    ReliabilityKind reliability_;
    DurabilityKind  durability_;
    ITransport&     transport_;

    HistoryCache& writer_cache_;
    ReaderProxyPool& pool_;
    ProxyList readers_;  ///< Bound proxies, floor and cap.

    int32_t        heartbeatCount_ = 0;
    SequenceNumber nextSN_         = SequenceNumber::from_int64(1);
    uint32_t       nack_delay_ms_;
    uint32_t       hb_period_ms_;
    uint32_t       lastHbSentMs_   = 0;
    uint32_t       writesSinceHb_  = 0;  ///< RELIABLE writes since any HEARTBEAT.
    uint32_t lastAskedMs_ = 0;           ///< When a HEARTBEAT last asked every behind reader.
    uint32_t fastHbDueMs_ = 0;           ///< When the next round after a write is due.
    uint32_t lastWriteMs_ = 0;           ///< When the newest RELIABLE write was added.
    bool           releaseRepliesOnDelivery_ = false;  ///< Service reply writer.
    uint8_t fastHbRoundsLeft_ = 0;  ///< Rounds left after the last write; 0 = none.
    bool writeAfterQuiet_ = false;  ///< The newest write came a first wait after the one before.
    uint32_t       evictedUnacknowledged_ = 0;         ///< See evicted_unacknowledged().
    FragmentRepair fragRepair_{};                      ///< Pending NACK_FRAG repair.
    bool           replayPending_ = false;  ///< Some proxy is replaying (drain_replays()).
    uint32_t       replayCursor_ = 0;   ///< Match-order index where the next replay pass starts.
    uint32_t       datagramsSent_ = 0;  ///< Datagrams sent so far (send_counted()); wraps.

    /// Called when a matched reader started over (set_rematch_listener()).
    struct {
        RematchListener fn = nullptr;
        void* context = nullptr;
    } rematchListener_;

    /// Asks whether a participant has a reader not yet bound (set_waiting_reader_query()).
    struct {
        WaitingReaderQuery fn = nullptr;
        void* context = nullptr;
    } waitingReaderQuery_;

    bool* timersStale_ = nullptr;  ///< See set_timers_stale_flag().

    /// @brief Marks the participant's timers stale (set_timers_stale_flag()).
    void mark_timers_stale() noexcept {
        if (timersStale_ != nullptr) {
            *timersStale_ = true;
        }
    }

    PayloadBuilder payloadBuilder_ = nullptr;  ///< Builds payloads of on-demand changes.
    void* payloadBuilderUser_ = nullptr;
    PayloadSizer   payloadSizer_ = nullptr;  ///< Sizes them, for replay packing.
    MessageBuilder builder_;
};

namespace detail {
/// @brief The storage of a StatefulWriterStorage, as a base class so it is
/// constructed before the StatefulWriter base that points into it.
template<uint8_t Depth, uint8_t MaxReaders>
struct StatefulWriterSlots {
    HistoryCacheStorage<Depth> history;
    ProxyPoolStorage<ReaderProxy, MaxReaders> proxies;

    /// Promises the whole private pool to its one writer, whose floor is MaxReaders.
    StatefulWriterSlots() noexcept { (void)proxies.reserve(MaxReaders); }
};
}  // namespace detail

/**
 * @brief A StatefulWriter with a KEEP_LAST(Depth) history and a private pool
 *   of MaxReaders reader proxies.
 *
 * Its capacity is its own and always available: floor and cap are both
 * MaxReaders. The SEDP builtin writers, which must never wait for a proxy,
 * are of this kind. Holds only the storage; every operation is
 * StatefulWriter's.
 *
 * @tparam Depth      KEEP_LAST depth (§8.3.3), at least 1.
 * @tparam MaxReaders Most readers matched at once, at least 1.
 */
template<uint8_t Depth = 1, uint8_t MaxReaders = RTPS_MAX_MATCHED_READERS>
class StatefulWriterStorage : private detail::StatefulWriterSlots<Depth, MaxReaders>,
                              public StatefulWriter {
    static_assert(Depth >= 1, "Depth must be >= 1");
    static_assert(MaxReaders >= 1, "MaxReaders must be >= 1");

public:
    /**
     * @brief Creates a writer with no matched readers and an empty history.
     *
     * @param[in] guid          This writer's GUID (§8.2.4).
     * @param[in] reliability   RELIABLE or BEST_EFFORT (§8.3.3).
     * @param[in] durability    VOLATILE or TRANSIENT_LOCAL (§8.3.3).
     * @param[in] transport     Transport the writer sends on; outlives the writer.
     * @param[in] nack_delay_ms nackResponseDelay — §8.4.1.1, p. 104.
     * @param[in] hb_period_ms  heartbeatPeriod — §8.4.1.1, p. 104.
     */
    StatefulWriterStorage(const Guid& guid, ReliabilityKind reliability, DurabilityKind durability,
                          ITransport& transport,
                          uint32_t nack_delay_ms = RTPS_NACK_RESPONSE_DELAY_MS,
                          uint32_t hb_period_ms = RTPS_HEARTBEAT_PERIOD_MS) noexcept
        : StatefulWriter(guid, reliability, durability, transport, this->history, this->proxies,
                         MaxReaders, MaxReaders, nack_delay_ms, hb_period_ms) {}
};

namespace detail {
/// @brief The history of a SharedPoolStatefulWriter, as a base class so it
/// is constructed before the StatefulWriter base that points into it.
template <uint8_t Depth>
struct SharedPoolWriterSlots {
    HistoryCacheStorage<Depth> history;
};
}  // namespace detail

/**
 * @brief A StatefulWriter with a KEEP_LAST(Depth) history whose reader
 *   proxies come from a pool its owner shares among writers.
 *
 * RTPSParticipant creates its user writers as these, all binding from the
 * participant's ReaderProxy pool, so per-match storage scales with the
 * matches the participant has at once rather than with writers × cap.
 *
 * @tparam Depth KEEP_LAST depth (§8.3.3), at least 1.
 *
 * Example:
 * @code{.cpp}
 * rosette::rtps::ProxyPoolStorage<rosette::rtps::ReaderProxy, 16> pool;
 * (void)pool.reserve(1);                 // this writer's floor
 * rosette::rtps::SharedPoolStatefulWriter<8> writer(guid, rosette::rtps::ReliabilityKind::RELIABLE,
 *                                          rosette::rtps::DurabilityKind::VOLATILE, transport,
 *                                          pool, 1, 8);
 * if (writer.matched_reader_add(reader_guid, &locator, 1u)) {
 *     writer.write_async(rosette::rtps::ChangeKind::ALIVE, data, size);
 * }
 * @endcode
 * Full program: tests/spec/src/test_stateful_writer_8_4_1_4.cpp (TC-SWR-8.4.1.4-009)
 */
template <uint8_t Depth>
class SharedPoolStatefulWriter : private detail::SharedPoolWriterSlots<Depth>,
                                 public StatefulWriter {
    static_assert(Depth >= 1, "Depth must be >= 1");

public:
    /**
     * @brief Creates a writer with no matched readers and an empty history.
     *
     * @param[in] guid          This writer's GUID (§8.2.4).
     * @param[in] reliability   RELIABLE or BEST_EFFORT (§8.3.3).
     * @param[in] durability    VOLATILE or TRANSIENT_LOCAL (§8.3.3).
     * @param[in] transport     Transport the writer sends on; outlives the writer.
     * @param[in] pool          Pool shared with other writers; the caller has
     *   reserved `min_readers` proxies in it for this writer, and it outlives
     *   the writer.
     * @param[in] min_readers   Floor: matches always granted.
     * @param[in] max_readers   Cap: most matches at once, at least `min_readers` and 1.
     * @param[in] nack_delay_ms nackResponseDelay — §8.4.1.1, p. 104.
     * @param[in] hb_period_ms  heartbeatPeriod — §8.4.1.1, p. 104.
     */
    SharedPoolStatefulWriter(const Guid& guid, ReliabilityKind reliability,
                             DurabilityKind durability, ITransport& transport,
                             ReaderProxyPool& pool, uint8_t min_readers, uint8_t max_readers,
                             uint32_t nack_delay_ms = RTPS_NACK_RESPONSE_DELAY_MS,
                             uint32_t hb_period_ms = RTPS_HEARTBEAT_PERIOD_MS) noexcept
        : StatefulWriter(guid, reliability, durability, transport, this->history, pool, min_readers,
                         max_readers, nack_delay_ms, hb_period_ms) {}
};

}  // namespace rosette::rtps

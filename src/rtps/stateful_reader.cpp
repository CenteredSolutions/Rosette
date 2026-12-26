// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/stateful_reader.cpp
 * @brief StatefulReader implementation — §8.4.7–§8.4.9 (OMG formal/2022-04-01).
 */

#include "stateful_reader.hpp"
#include "gap_encoding.hpp"
#include "stateful_writer.hpp"   // ITransport
#include "log.hpp"
#include <string.h>

#include <algorithm>

namespace rosette::rtps {

namespace {

/**
 * @brief Derives the ChangeKind of an arriving DATA.
 *
 * The inline QoS StatusInfo says whether a change withdraws its instance:
 * DISPOSED takes precedence over UNREGISTERED, as a disposed instance is
 * also gone for this reader. Without StatusInfo, a DATA whose payload is the
 * serialized key (K flag) is a disposal, and any other DATA is ALIVE.
 *
 * @param[in] msg The DATA submessage.
 * @return ALIVE, NOT_ALIVE_DISPOSED or NOT_ALIVE_UNREGISTERED.
 *
 * Verification:
 * - Correct means: StatusInfo DISPOSED or UNREGISTERED always yields a
 *   NOT_ALIVE kind, whatever the D and K flags.
 * - Covered by: TC-SRR-8.4.8-003, TC-SEDP-8.5.4-009.
 *
 * References:
 * - OMG DDSI-RTPS 2.5 §8.2.1.2 (ChangeKind_t), §9.6.3.3 (StatusInfo_t)
 */
ChangeKind change_kind_of(const ParsedData& msg) noexcept
{
    if (msg.inlineQos.hasStatusInfo) {
        if ((msg.inlineQos.statusInfo & status_info::DISPOSED) != 0u)
            return ChangeKind::NOT_ALIVE_DISPOSED;
        if ((msg.inlineQos.statusInfo & status_info::UNREGISTERED) != 0u)
            return ChangeKind::NOT_ALIVE_UNREGISTERED;
    }
    return msg.keyFlag ? ChangeKind::NOT_ALIVE_DISPOSED : ChangeKind::ALIVE;
}

}  // namespace

StatefulReader::StatefulReader(const Guid& guid, ReliabilityKind reliability, ITransport& transport,
                               WriterProxyPool& pool, MatchCount min_writers,
                               MatchCount max_writers, FragmentAssemblyPool& assembly_pool,
                               uint16_t assembly_limit, HeldChangePool& held_pool,
                               uint8_t held_limit, OnChangeAvailable on_change_avail,
                               void* user_data, uint32_t hb_response_ms) noexcept
    : guid_(guid),
      reliability_(reliability),
      transport_(transport),
      on_change_avail_(on_change_avail),
      user_data_(user_data),
      pool_(pool),
      assembler_(assembly_pool, assembly_limit),
      held_(held_pool, this, held_limit),
      hb_response_ms_(hb_response_ms) {
    writers_.floor = min_writers;
    writers_.cap = max_writers;
}

StatefulReader::~StatefulReader() noexcept {
    while (writers_.head != kNoProxy) {
        const ProxyIndex index = writers_.head;
        pool_[index].clear();
        (void)pool_.release(writers_, index);
    }
}

// ============================================================
// §8.4.7.4  matched_writer_add()
// ============================================================

bool StatefulReader::matched_writer_add(const Guid& writer_guid, const Locator* unicast_locators,
                                        uint8_t locator_count,
                                        const VendorId& writer_vendor) noexcept {
    if (find_proxy(writer_guid)) {
        return false;
    }

    const ProxyIndex index = pool_.bind(writers_);
    if (index == kNoProxy) {
        RTPS_LOG_W("reader", "no writer proxy (matched=%u cap=%u pool free=%u reserved=%u)",
                   static_cast<unsigned>(writers_.count), static_cast<unsigned>(writers_.cap),
                   static_cast<unsigned>(pool_.free_count()),
                   static_cast<unsigned>(pool_.reserved()));
        return false;
    }

    WriterProxy* slot = &pool_[index];

    slot->init(writer_guid, unicast_locators, locator_count);
    slot->acknackCount = acknack_count_floor_;
    slot->zeroBaseAcknack =
        writer_vendor == VENDORID_EPROSIMA || writer_vendor == VENDORID_RTI_CONNEXT;
    // §9.3.1.2: an entityKind with both top bits set is a builtin entity.
    const bool builtin = (guid_.entityId.entityKind & 0xC0u) == 0xC0u;
    slot->preemptiveAcknacksLeft =
        builtin ? RTPS_BUILTIN_PREEMPTIVE_ACKNACK_ATTEMPTS : RTPS_PREEMPTIVE_ACKNACK_ATTEMPTS;
    RTPS_LOG_I("reader", "writer matched %02x%02x%02x%02x entity=%02x%02x%02x%02x",
               writer_guid.prefix.value[0], writer_guid.prefix.value[1],
               writer_guid.prefix.value[2], writer_guid.prefix.value[3],
               writer_guid.entityId.entityKey[0], writer_guid.entityId.entityKey[1],
               writer_guid.entityId.entityKey[2], writer_guid.entityId.entityKind);

    if (reliability_ == ReliabilityKind::RELIABLE) {
        send_preemptive_acknack(*slot, rosette::platform::monotonic_ms());
    }

    return true;
}

// ============================================================
// §8.4.7.4  matched_writer_remove()
//
// "Removes the WriterProxy from the set of matched writers."
//  — §8.4.7.4, p. 141
//
// The proxy's ACKNACK count raises the reader's floor, so a later match
// with the same writer counts on from it (§8.3.7.1). Any in-progress
// fragment assembly for this writer is discarded so that the pool buffer
// is returned immediately rather than waiting for the slot to be evicted
// by a future alloc.
// ============================================================

void StatefulReader::matched_writer_remove(const Guid& writer_guid) noexcept {
    WriterProxy* proxy = find_proxy(writer_guid);
    if (proxy) {
        if (proxy->acknackCount > acknack_count_floor_) {
            acknack_count_floor_ = proxy->acknackCount;
        }

        proxy->clear();
        (void)pool_.release(writers_, pool_.index_of(*proxy));
    }

    // Release partial assembly buffers for this writer — §8.4.14.
    assembler_.discard_writer(writer_guid);
    held_.discard_writer(writer_guid);
}

WriterProxy* StatefulReader::matched_writer_lookup(
        const Guid& writer_guid) noexcept
{
    return find_proxy(writer_guid);
}

// ============================================================
// §8.4.8  on_data()
//
// "Process an incoming DATA submessage."  — §8.4.8, p. 142
// ============================================================

void StatefulReader::on_data(const ParseContext& ctx,
                             const ParsedData&   msg) noexcept
{
    WriterProxy* proxy = find_proxy_by_sender(
        ctx.senderGuidPrefix, msg.writerId);

    if (!proxy && reliability_ == ReliabilityKind::RELIABLE) {
        RTPS_LOG_D("reader", "DATA from unmatched writer %02x%02x%02x%02x, dropped (RELIABLE)",
                   ctx.senderGuidPrefix.value[0], ctx.senderGuidPrefix.value[1],
                   ctx.senderGuidPrefix.value[2], ctx.senderGuidPrefix.value[3]);
        return;
    }

    // Heard even when the sample cannot be kept (no buffer), as in
    // on_data_frag(): the writer is talking, so the preemptive ACKNACK stops.
    if (proxy) {
        proxy->on_heard();
    }

    // A change too far past the lowest hole to record is not new to the
    // proxy's window, yet it is no duplicate: it shows the gap, and is
    // refused as beyond the hold window so its repair starts. A duplicate is
    // never beyond the hold window.
    if (proxy && !is_new_change(*proxy, msg.writerSN)) {
        if (refuse_beyond_window(proxy, msg.writerSN)) {
            return;
        }

        note_dropped(proxy, msg.writerSN);
        RTPS_LOG_T("reader", "DATA SN=%d:%lu from %02x%02x%02x%02x not new, dropped",
                   static_cast<int>(msg.writerSN.high),
                   static_cast<unsigned long>(msg.writerSN.low), ctx.senderGuidPrefix.value[0],
                   ctx.senderGuidPrefix.value[1], ctx.senderGuidPrefix.value[2],
                   ctx.senderGuidPrefix.value[3]);
        return;
    }

    const ChangeKind kind = change_kind_of(msg);

    // A DATA without payload or key (inline QoS only) carries nothing to
    // deliver unless it withdraws an instance; its sequence number is
    // accounted for either way so it is never requested again.
    if (!msg.dataFlag && !msg.keyFlag && kind == ChangeKind::ALIVE) {
        if (proxy) account_undelivered(*proxy, msg.writerSN);
        return;
    }

    // A payload above the build's sample limit is never deliverable; see
    // account_undelivered().
    if (msg.serializedPayloadSize > kMaxSampleOctets) {
        RTPS_LOG_W("reader", "DATA SN=%d:%lu of %lu octets exceeds the largest sample, lost",
                   static_cast<int>(msg.writerSN.high),
                   static_cast<unsigned long>(msg.writerSN.low),
                   static_cast<unsigned long>(msg.serializedPayloadSize));
        if (proxy) account_undelivered(*proxy, msg.writerSN);
        return;
    }

    if (refuse_beyond_window(proxy, msg.writerSN)) {
        return;
    }

    // A disposal sent as inline QoS alone has no payload to copy.
    BufRef payload{};
    if ((msg.dataFlag || msg.keyFlag) && !copy_payload(proxy, msg, payload)) {
        return;
    }

    CacheChange change{};
    change.kind            = kind;
    change.writerGuid      = Guid{ ctx.senderGuidPrefix, msg.writerId };
    change.sequenceNumber  = msg.writerSN;
    change.sourceTimestamp = ctx.sourceTimestamp;
    change.inlineQos       = msg.inlineQos;
    change.payload         = static_cast<BufRef&&>(payload);

    RTPS_LOG_D("reader", "DATA accepted SN=%d:%lu from %02x%02x%02x%02x size=%lu",
               static_cast<int>(msg.writerSN.high), static_cast<unsigned long>(msg.writerSN.low),
               ctx.senderGuidPrefix.value[0], ctx.senderGuidPrefix.value[1],
               ctx.senderGuidPrefix.value[2], ctx.senderGuidPrefix.value[3],
               static_cast<unsigned long>(change.payload.size));

    // A whole DATA supersedes any partial assembly of the same change from
    // earlier DATA_FRAGs, which would never be completed or requested; its
    // slot is freed now rather than left to a repair round that may never come.
    if (proxy) {
        assembler_.discard(change.writerGuid, msg.writerSN);
    }

    accept_change(proxy, change);
}

StatefulReader::BlockGrant StatefulReader::take_sample_block(WriterProxy*          proxy,
                                                             const SequenceNumber& sn,
                                                             uint32_t size, bool received,
                                                             BufRef& out) noexcept {
    out = received ? buf_alloc_received(size) : buf_alloc(size);

    // An exhausted pool must not wedge a writer: held changes pin blocks,
    // and the change that closes its gap would otherwise be dropped on every
    // resend. Only that change takes a held change's block; any other waits
    // for its repair.
    const bool   closes_gap = proxy != nullptr && sn == proxy->available_changes_max() + 1;
    HeldEviction evicted{};
    while (!out.valid() && closes_gap && held_.evict_for_block(proxy->remoteWriterGuid, evicted)) {
        withdraw_evicted(evicted);
        out = received ? buf_alloc_received(size) : buf_alloc(size);
    }

    // A change that will only be held must leave a block for the ACKNACK
    // that requests its gap: holding the last one would leave the reader
    // unable to ask for the change that releases it.
    if (out.valid() && proxy != nullptr && !closes_gap && reliability_ == ReliabilityKind::RELIABLE
        && !g_buf_pool.can_alloc(MessageBuilder::kControlMessageCapacity)) {
        RTPS_LOG_D("reader", "SN=%d:%lu not held: the pool keeps a block for the ACKNACK",
                   static_cast<int>(sn.high), static_cast<unsigned long>(sn.low));
        out = BufRef{};
        return BlockGrant::kRefused;
    }

    if (!out.valid()) {
        RTPS_LOG_E("reader", "no pool block for SN=%d:%lu of %lu octets", static_cast<int>(sn.high),
                   static_cast<unsigned long>(sn.low), static_cast<unsigned long>(size));
        return BlockGrant::kNone;
    }

    return BlockGrant::kTaken;
}

bool StatefulReader::copy_payload(WriterProxy* proxy, const ParsedData& msg, BufRef& out) noexcept {
    if (take_sample_block(proxy, msg.writerSN, msg.serializedPayloadSize, /*received=*/false, out)
        != BlockGrant::kTaken) {
        note_refused(proxy, msg.writerSN);
        return false;
    }

    const uint32_t copy_size =
        (msg.serializedPayloadSize <= out.capacity()) ? msg.serializedPayloadSize : out.capacity();
    if (copy_size > 0 && msg.serializedPayload) {
        memcpy(out.data, msg.serializedPayload, copy_size);
    }

    out.size = copy_size;
    return true;
}

bool StatefulReader::refuse_unassemblable(WriterProxy* proxy, const ParsedDataFrag& msg) noexcept {
    // Every fragment carries the sample's size and fragment size, so a sample
    // this reader could never reassemble is recognized on the first fragment
    // that arrives: one above the build's limit, or one split into more
    // fragments than a FragmentNumberSet names, as a peer capped at a small
    // datagram sends a large sample. Left MISSING, it would be requested
    // forever and hold back every later change.
    const bool too_many_fragments =
        msg.fragmentSize != 0u
        && (uint64_t{msg.dataSize} + msg.fragmentSize - 1u) / msg.fragmentSize
               > static_cast<uint64_t>(FragmentNumberSet::kMaxBits);
    if (msg.dataSize <= kMaxSampleOctets && !too_many_fragments) {
        return false;
    }

    RTPS_LOG_W("reader",
               "DATA_FRAG SN=%d:%lu of %lu octets in %u-octet fragments cannot be "
               "reassembled, lost",
               static_cast<int>(msg.writerSN.high), static_cast<unsigned long>(msg.writerSN.low),
               static_cast<unsigned long>(msg.dataSize), static_cast<unsigned>(msg.fragmentSize));
    if (proxy != nullptr) {
        account_undelivered(*proxy, msg.writerSN);
    }

    return true;
}

// ============================================================
// §8.4.8  on_data_frag()
//
// "Process an incoming DATA_FRAG submessage."  — §8.4.8, p. 142
//
// Delegates to FragmentAssembler::on_data_frag() (§8.4.14, p. 156).
// When the assembler returns true the sample is complete and
// out_change holds the fully assembled CacheChange.
// ============================================================

void StatefulReader::on_data_frag(const ParseContext&   ctx,
                                  const ParsedDataFrag& msg) noexcept
{
    const Guid writer_guid{ ctx.senderGuidPrefix, msg.writerId };

    WriterProxy* proxy = find_proxy(writer_guid);
    if (!proxy && reliability_ == ReliabilityKind::RELIABLE) {
        RTPS_LOG_D("reader", "DATA_FRAG from unmatched writer, dropped (RELIABLE)");
        return;
    }

    if (msg.fragmentStartingNum == 0 || msg.fragmentSize == 0 ||
        msg.dataSize == 0) {
        RTPS_LOG_W("reader", "DATA_FRAG invalid fields: startFrag=%lu fragSize=%lu dataSize=%lu",
                   static_cast<unsigned long>(msg.fragmentStartingNum),
                   static_cast<unsigned long>(msg.fragmentSize),
                   static_cast<unsigned long>(msg.dataSize));
        return;
    }

    // As in on_data(): the writer holds writerSN, so it is MISSING until it
    // assembles. Without this a reader that has heard only fragments, or one
    // past the proxy's window, reports itself caught up
    // (SedpReader::caught_up_with()), and a peer can settle with its
    // announcement half received.
    if (proxy) {
        proxy->on_heard();
        if (reliability_ == ReliabilityKind::RELIABLE) {
            proxy->missing_changes_update(msg.writerSN);
        }
    }

    // A fragment of a sample already delivered (the writer resends whole
    // samples on NACK_FRAG) must not assemble and deliver it again. As in
    // on_data(), one too far ahead to record starts the gap repair instead.
    if (proxy && !is_new_change(*proxy, msg.writerSN)) {
        if (!refuse_beyond_window(proxy, msg.writerSN)) {
            assembler_.discard(writer_guid, msg.writerSN);
        }

        return;
    }

    if (refuse_unassemblable(proxy, msg)) {
        return;
    }

    // A sample the reader could not hold is not reassembled either: it would
    // take an assembly slot and a block only to be refused when complete.
    if (refuse_beyond_window(proxy, msg.writerSN)) {
        return;
    }

    RTPS_LOG_T("reader", "DATA_FRAG SN=%d:%lu frag=%lu/%lu size=%lu",
               static_cast<int>(msg.writerSN.high), static_cast<unsigned long>(msg.writerSN.low),
               static_cast<unsigned long>(msg.fragmentStartingNum),
               static_cast<unsigned long>(msg.fragmentsInSubmessage),
               static_cast<unsigned long>(msg.dataSize));

    // The fragment that starts an assembly takes the sample's block, so the
    // pool rules a whole DATA follows (take_sample_block()) apply here: the
    // change that closes the gap may take a held change's block, and one
    // that would only be held leaves the ACKNACK's block; refused, it stays
    // MISSING. With no block at all, the assembler may still lend itself the
    // buffer of the writer's older partial sample.
    BufRef block{};
    if (proxy != nullptr && !assembler_.assembling(writer_guid, msg.writerSN)
        && take_sample_block(proxy, msg.writerSN, msg.dataSize, /*received=*/true, block)
               == BlockGrant::kRefused) {
        note_refused(proxy, msg.writerSN);
        return;
    }

    // §8.4.14, p. 156: the assembler returns true when the sample is
    // complete, with out_change holding the assembled payload.
    CacheChange out_change{};
    bool        stored_new = false;
    const bool  complete = assembler_.on_data_frag(
        writer_guid, msg.writerSN, msg.fragmentStartingNum, msg.fragmentsInSubmessage,
        msg.fragmentSize, msg.dataSize, msg.fragmentPayload, msg.fragmentPayloadSize,
        ctx.sourceTimestamp, out_change, msg.inlineQosPresent ? &msg.inlineQos : nullptr,
        &stored_new, block.valid() ? &block : nullptr);

    // An incomplete sample of a reliable writer is asked for again once new
    // fragments stop arriving (fragment_assembler.hpp, quiet-period repair).
    // A duplicate or rejected fragment is not progress and leaves the
    // deadline and the remaining rounds as they are.
    if (!complete) {
        if (stored_new && proxy != nullptr && reliability_ == ReliabilityKind::RELIABLE) {
            assembler_.schedule_repair(writer_guid, msg.writerSN,
                                       rosette::platform::monotonic_ms());
        }

        return;
    }

    // Sample is complete — treat identically to a full DATA reception.
    accept_change(proxy, out_change);
}

// ============================================================
// §8.4.9  on_heartbeat()
//
// "Process an incoming HEARTBEAT submessage."  — §8.4.9, p. 145
//
// FinalFlag rule — §8.3.7.5, p. 91:
//   F=0 → MUST send ACKNACK.
//   F=1 + missing changes → MUST send ACKNACK (with NACK bitmap).
//   F=1 + up-to-date → MAY suppress ACKNACK.
// ============================================================

void StatefulReader::on_heartbeat(const ParseContext&    ctx,
                                  const ParsedHeartbeat& msg) noexcept
{
    WriterProxy* proxy = find_proxy_by_sender(
        ctx.senderGuidPrefix, msg.writerId);
    if (!proxy) {
        RTPS_LOG_T("reader", "HEARTBEAT from unknown writer %02x%02x%02x%02x, ignored",
                   ctx.senderGuidPrefix.value[0], ctx.senderGuidPrefix.value[1],
                   ctx.senderGuidPrefix.value[2], ctx.senderGuidPrefix.value[3]);
        return;
    }

    // §8.4.11: a BEST_EFFORT reader takes no part in the reliable protocol.
    // Its newness test ignores the proxy's MISSING and LOST sets, so a
    // HEARTBEAT has nothing to tell it, and it must not owe an ACKNACK.
    if ((msg.readerId != entity_id::UNKNOWN && msg.readerId != guid_.entityId)
        || reliability_ != ReliabilityKind::RELIABLE) {
        return;
    }

    const uint32_t now_ms = rosette::platform::monotonic_ms();
    const bool needs_acknack = proxy->on_heartbeat(
        msg.firstSN, msg.lastSN, msg.count,
        msg.finalFlag, now_ms, hb_response_ms_);

    // A firstSN past a partial sample makes it lost (§8.4.10.4): the writer
    // will never send its remaining fragments. Its slot is freed here,
    // whether or not it has repair rounds left. The proxy, not the raw
    // firstSN, decides, so a HEARTBEAT the proxy rejected frees nothing.
    assembler_.discard_if(proxy->remoteWriterGuid, [&](const SequenceNumber& sn) noexcept {
        return !is_new_change(*proxy, sn);
    });

    // firstSN may have resolved the gap held changes wait behind.
    release_held(*proxy);

    // lastSN may show changes MISSING that no later change revealed, such
    // as the tail of a burst; if the resend this HEARTBEAT's answer asks
    // for is lost, the timer asks again well before the next HEARTBEAT.
    // It counts from the answer's deadline, so it never undercuts
    // heartbeatResponseDelay; sending the answer spends its first round.
    if (needs_acknack) {
        proxy->schedule_gap_repair(now_ms + hb_response_ms_);
    }

    RTPS_LOG_D("reader", "HEARTBEAT first=%d:%lu last=%d:%lu final=%d needs_ack=%d",
               static_cast<int>(msg.firstSN.high), static_cast<unsigned long>(msg.firstSN.low),
               static_cast<int>(msg.lastSN.high), static_cast<unsigned long>(msg.lastSN.low),
               static_cast<int>(msg.finalFlag), static_cast<int>(needs_acknack));

    if (needs_acknack && hb_response_ms_ == 0) {
        send_acknack(*proxy, !proxy->has_missing_changes());
        proxy->on_acknack_sent();
    }
}

// ============================================================
// §8.4.9 / §8.3.7.4  on_heartbeat_frag()
//
// "Process an incoming HEARTBEAT_FRAG submessage."
//  — §8.3.7.4, p. 90; §8.4.9, p. 145
//
// The writer is advertising that it has sent fragments up to
// lastFragmentNum for the given writerSN.  We ask the assembler
// which fragments we are missing and send a NACK_FRAG if any.
//
// §8.4.12, p. 153:
//   "The Reader sends a NACK_FRAG for any fragment numbers that
//    it has not received."
// ============================================================

void StatefulReader::on_heartbeat_frag(const ParseContext&       ctx,
                                       const ParsedHeartbeatFrag& msg) noexcept
{
    const Guid writer_guid{ ctx.senderGuidPrefix, msg.writerId };
    WriterProxy* proxy = find_proxy(writer_guid);
    if (!proxy) {
        return;
    }

    // §8.4.11: as in on_heartbeat(), a BEST_EFFORT reader repairs nothing.
    if ((msg.readerId != entity_id::UNKNOWN && msg.readerId != guid_.entityId)
        || reliability_ != ReliabilityKind::RELIABLE) {
        return;
    }

    proxy->on_heard();

    // §8.3.7.6: the writer holds writerSN. Marking it MISSING matters most
    // when no fragment of it arrived (no assembly slot): the next HEARTBEAT
    // then owes an ACKNACK for the whole sample, and the reader is not
    // caught up meanwhile.
    proxy->missing_changes_update(msg.writerSN);

    // Ask the assembler for the missing fragment set.
    FragmentNumberSet missing{};
    const bool has_slot = assembler_.missing_fragments(
        writer_guid, msg.writerSN, msg.lastFragmentNum, missing);

    if (!has_slot || missing.empty()) {
        return;
    }

    // This request is a repair round, so the quiet-period timer waits for
    // its answer instead of asking for the same fragments again.
    if (send_nack_frag(*proxy, msg.writerSN, missing)) {
        assembler_.repair_requested(writer_guid, msg.writerSN, rosette::platform::monotonic_ms());
    }
}

bool StatefulReader::send_nack_frag(WriterProxy& proxy, const SequenceNumber& sn,
                                    const FragmentNumberSet& missing) noexcept {
    const Locator& dest = proxy.best_locator();
    if (dest == LOCATOR_INVALID || !builder_.begin(guid_.prefix)) {
        return false;
    }

    builder_.append_info_dst(proxy.remoteWriterGuid.prefix);
    if (!builder_.append_nack_frag(guid_.entityId, proxy.remoteWriterGuid.entityId, sn, missing,
                                   ++proxy.acknackCount)) {
        RTPS_LOG_W("reader", "NACK_FRAG builder failed (pool exhausted?)");
        builder_.abort();
        return false;
    }

    RTPS_LOG_D("reader", "NACK_FRAG sent SN=%d:%lu from fragment %lu", static_cast<int>(sn.high),
               static_cast<unsigned long>(sn.low), static_cast<unsigned long>(missing.bitmapBase));
    BufRef     buf = builder_.finish();
    const bool sent = transport_.send_unicast(buf, dest);
    buf.reset();
    return sent;
}

void StatefulReader::send_due_fragment_repairs(uint32_t now_ms) noexcept {
    using Outcome = FragmentAssembler::RepairOutcome;
    assembler_.run_due_repairs(now_ms, [&](const Guid& writer, const SequenceNumber& sn,
                                           const FragmentNumberSet& missing) noexcept {
        // A sample accepted or declared irrelevant meanwhile (a whole DATA,
        // a GAP, a HEARTBEAT's firstSN) is no longer wanted.
        WriterProxy* proxy = find_proxy(writer);
        if (proxy == nullptr || !is_new_change(*proxy, sn)) {
            return Outcome::kUnwanted;
        }

        // Only a NACK_FRAG that went out spends a round; one that failed is
        // tried again after the same wait.
        const bool sent = !missing.empty() && send_nack_frag(*proxy, sn, missing);
        return sent ? Outcome::kSent : Outcome::kNotSent;
    });
}

// ============================================================
// §8.4.9  on_gap()
//
// "Process an incoming GAP submessage."  — §8.4.9, p. 145
//
// §9.4.5.11, p. 258: irrelevant SNs:
//   [gapStart .. gapList.bitmapBase - 1]
//   ∪ { individual SNs in gapList bitmap }
//
// For each irrelevant SN that has a partial assembly in progress,
// we discard the assembler slot — those fragments will never arrive.
// ============================================================

void StatefulReader::on_gap(const ParseContext& ctx,
                            const ParsedGap&   msg) noexcept
{
    WriterProxy* proxy = find_proxy_by_sender(
        ctx.senderGuidPrefix, msg.writerId);
    if (!proxy) {
        RTPS_LOG_T("reader", "GAP from unknown writer, ignored");
        return;
    }

    if (msg.readerId != entity_id::UNKNOWN &&
        msg.readerId != guid_.entityId) return;

    RTPS_LOG_D("reader", "GAP start=%d:%lu from %02x%02x%02x%02x",
               static_cast<int>(msg.gapStart.high), static_cast<unsigned long>(msg.gapStart.low),
               ctx.senderGuidPrefix.value[0], ctx.senderGuidPrefix.value[1],
               ctx.senderGuidPrefix.value[2], ctx.senderGuidPrefix.value[3]);

    const Guid writer_guid{ ctx.senderGuidPrefix, msg.writerId };

    // Discard any partial assemblies for SNs declared irrelevant.
    assembler_.discard_range(writer_guid, msg.gapStart,
                             gap_run_end(msg.gapStart, msg.gapList));
    msg.gapList.for_each([&](const SequenceNumber& sn) noexcept {
        assembler_.discard(writer_guid, sn);
    });

    const bool had_missing = proxy->has_missing_changes();
    proxy->irrelevant_change_set(msg.gapStart, msg.gapList);
    release_held(*proxy);
    if (had_missing) {
        request_next_repair(*proxy);
    }

    // If all previously missing changes are now LOST, send a pure ACK.
    if (proxy->acknackPending && !proxy->has_missing_changes()) {
        if (hb_response_ms_ == 0) {
            send_acknack(*proxy, /*final=*/true);
            proxy->on_acknack_sent();
        }
    }
}

// ============================================================
// §8.4.7.3  send_acknack()
//
// "Sends an ACKNACK to the matched writer."  — §8.4.7.3, p. 140
// ============================================================

bool StatefulReader::send_acknack(WriterProxy& proxy, bool final_flag) noexcept {
    const Locator& dest = proxy.best_locator();
    if (dest == LOCATOR_INVALID) {
        return false;
    }

    SequenceNumberSet missing{};
    proxy.missing_changes(missing, narrow_repairs() ? 1u : SequenceNumberSet::kMaxBits);

    // A MISSING change with fragments already here is requested fragment by
    // fragment (NACK_FRAG) and left out of the ACKNACK, which would have the
    // writer resend every fragment, including the ones that arrived. The
    // bitmap keeps its base, so the cumulative acknowledgement is unchanged.
    SequenceNumberSet sn_state{};
    sn_state.bitmapBase = missing.bitmapBase;
    SequenceNumber partial[kMaxNackFragsPerAcknack]{};
    FragmentNumberSet partial_missing[kMaxNackFragsPerAcknack]{};
    uint8_t partial_count = 0;
    missing.for_each([&](const SequenceNumber& sn) noexcept {
        if (partial_count < kMaxNackFragsPerAcknack
            && assembler_.missing_fragments(proxy.remoteWriterGuid, sn, UINT32_MAX,
                                            partial_missing[partial_count])
            && !partial_missing[partial_count].empty()) {
            partial[partial_count++] = sn;
            return;
        }

        (void)sn_state.set(static_cast<uint32_t>(sn - missing.bitmapBase));
    });
    if (sn_state.empty() && partial_count == 0u) {
        final_flag = true;
    }

    if (!builder_.begin(guid_.prefix)) {
        return false;
    }

    builder_.append_info_dst(proxy.remoteWriterGuid.prefix);

    bool ok = builder_.append_acknack(
        guid_.entityId,
        proxy.remoteWriterGuid.entityId,
        sn_state,
        proxy.acknackCount + 1,
        final_flag);
    for (uint8_t i = 0; ok && i < partial_count; ++i) {
        ok = builder_.append_nack_frag(guid_.entityId, proxy.remoteWriterGuid.entityId,
                                       partial[i], partial_missing[i], proxy.acknackCount + 1);
    }

    if (ok) {
        RTPS_LOG_D("reader", "ACKNACK sent base=%d:%lu final=%d",
                   static_cast<int>(sn_state.bitmapBase.high),
                   static_cast<unsigned long>(sn_state.bitmapBase.low),
                   static_cast<int>(final_flag));
        BufRef     buf = builder_.finish();
        const bool sent = transport_.send_unicast(buf, dest);
        buf.reset();

        // Each NACK_FRAG carried here is a repair round of its sample, so
        // the quiet-period timer does not ask for the same fragments again
        // while the writer's resend is on its way.
        const uint32_t now_ms = rosette::platform::monotonic_ms();
        for (uint8_t i = 0; sent && i < partial_count; ++i) {
            assembler_.repair_requested(proxy.remoteWriterGuid, partial[i], now_ms);
        }

        if (sent && !final_flag) {
            proxy.gap_repair_sent(now_ms);
        }

        return sent;
    } else {
        RTPS_LOG_W("reader", "ACKNACK builder failed (pool exhausted?)");
        builder_.abort();
        return false;
    }
}

bool StatefulReader::narrow_repairs() const noexcept
{
    return repairs_must_fit_datagram(transport_);
}

void StatefulReader::send_preemptive_acknack(WriterProxy& proxy, uint32_t now_ms) noexcept {
    // The next attempt is owed whether or not this one leaves: a locator
    // the peer's record does not have yet, or an exhausted buffer pool, is
    // retried with the rest.
    const Locator& dest = proxy.best_locator();
    if (dest == LOCATOR_INVALID || !builder_.begin(guid_.prefix)) {
        proxy.on_preemptive_acknack_sent(now_ms, RTPS_PREEMPTIVE_ACKNACK_RETRY_MS);
        return;
    }

    SequenceNumberSet sn_state{};
    sn_state.bitmapBase =
        proxy.zeroBaseAcknack ? SEQUENCENUMBER_ZERO : SequenceNumber::from_int64(1);

    builder_.append_info_dst(proxy.remoteWriterGuid.prefix);
    if (!builder_.append_acknack(guid_.entityId, proxy.remoteWriterGuid.entityId, sn_state,
                                 proxy.acknackCount + 1, /*final_flag=*/false)) {
        RTPS_LOG_W("reader", "preemptive ACKNACK builder failed (pool exhausted?)");
        builder_.abort();
        proxy.on_preemptive_acknack_sent(now_ms, RTPS_PREEMPTIVE_ACKNACK_RETRY_MS);
        return;
    }

    BufRef buf = builder_.finish();
    transport_.send_unicast(buf, dest);
    buf.reset();
    proxy.on_preemptive_acknack_sent(now_ms, RTPS_PREEMPTIVE_ACKNACK_RETRY_MS);
}

void StatefulReader::request_next_repair(WriterProxy& proxy) noexcept
{
    if (!narrow_repairs() || !proxy.has_missing_changes()) return;
    send_acknack(proxy, /*final=*/false);
    proxy.on_acknack_sent();
}

// ============================================================
// tick()
// ============================================================

uint32_t StatefulReader::tick(uint32_t now_ms) noexcept {
    uint32_t next = UINT32_MAX;
    for (WriterProxy& proxy : matched()) {
        if (proxy.acknack_response_due(now_ms)) {
            if (proxy.heard) {
                send_acknack(proxy, !proxy.has_missing_changes());
                proxy.on_acknack_sent();
            } else {
                send_preemptive_acknack(proxy, now_ms);
            }
        } else if (proxy.gap_repair_due(now_ms)) {
            // The writer went quiet with changes MISSING: ask now rather
            // than at its next HEARTBEAT. One that could not go out is
            // tried again after the same wait.
            if (send_acknack(proxy, /*final=*/false)) {
                proxy.on_acknack_sent();
            } else {
                proxy.gap_repair_postpone(now_ms);
            }
        }

        // A preemptive ACKNACK re-arms its own retry, and a gap repair sets
        // its next round, so both deadlines are read after the sends rather
        // than only for writers that were not yet due.
        next = std::min(next, proxy.ms_until_gap_repair(now_ms));
        if (proxy.acknackPending) {
            next = std::min(next, proxy.heartbeatResponseDeadlineMs - now_ms);
        }
    }

    send_due_fragment_repairs(now_ms);
    return std::min(next, assembler_.ms_until_repair_due(now_ms));
}

// ============================================================
// Internal helpers
// ============================================================

uint32_t StatefulReader::ms_until_next_timer(uint32_t now_ms) const noexcept {
    uint32_t next = UINT32_MAX;
    for (const WriterProxy& proxy : matched()) {
        const uint32_t gap = proxy.ms_until_gap_repair(now_ms);
        if (gap < next) {
            next = gap;
        }

        if (!proxy.acknackPending) {
            continue;
        }

        // Wrap-safe "is the deadline in the past" test, as in acknack_response_due().
        const uint32_t left = proxy.heartbeatResponseDeadlineMs - now_ms;
        const uint32_t wait = (left > 0x80000000u) ? 0u : left;
        if (wait < next) {
            next = wait;
        }
    }

    const uint32_t repair = assembler_.ms_until_repair_due(now_ms);
    return repair < next ? repair : next;
}

WriterProxy* StatefulReader::find_proxy(const Guid& guid) noexcept {
    for (WriterProxy& proxy : matched()) {
        if (proxy.remoteWriterGuid == guid) {
            return &proxy;
        }
    }

    return nullptr;
}

WriterProxy* StatefulReader::find_proxy_by_sender(
        const GuidPrefix& prefix, const EntityId& writer_eid) noexcept
{
    return find_proxy(Guid{ prefix, writer_eid });
}

bool StatefulReader::is_new_change(const WriterProxy&    proxy,
                                   const SequenceNumber& sn) const noexcept
{
    if (reliability_ == ReliabilityKind::RELIABLE) return proxy.is_new_change(sn);
    return proxy.available_changes_max() < sn;
}

void StatefulReader::record_change(WriterProxy& proxy, const SequenceNumber& sn) noexcept
{
    if (reliability_ != ReliabilityKind::RELIABLE) proxy.lost_changes_update(sn);
    proxy.received_change_set(sn);
}

void StatefulReader::note_dropped(WriterProxy* proxy, const SequenceNumber& sn) noexcept {
    // §8.4.10.4: the writer holds sn whatever became of this copy, so it is
    // MISSING until received or resolved: requested at the next HEARTBEAT,
    // and the reader is not caught up meanwhile. A change already resolved
    // stays so. Only a change that is dropped is marked here: on_data()
    // takes a change MISSING on arrival for a repair.
    if (proxy != nullptr && reliability_ == ReliabilityKind::RELIABLE) {
        proxy->missing_changes_update(sn);
    }
}

void StatefulReader::note_refused(WriterProxy* proxy, const SequenceNumber& sn) noexcept {
    note_dropped(proxy, sn);

    // The refused change is new, so it is evidence of a live writer and of a
    // gap: the repair starts now rather than at the writer's next HEARTBEAT.
    if (proxy != nullptr && reliability_ == ReliabilityKind::RELIABLE) {
        proxy->schedule_gap_repair(rosette::platform::monotonic_ms());
    }
}

void StatefulReader::account_undelivered(WriterProxy& proxy, const SequenceNumber& sn) noexcept
{
    const bool repair = proxy.is_missing(sn);
    record_change(proxy, sn);
    release_held(proxy);
    if (reliability_ == ReliabilityKind::RELIABLE) {
        proxy.schedule_gap_repair(rosette::platform::monotonic_ms());
    }

    if (repair) {
        request_next_repair(proxy);
    }
}

void StatefulReader::accept_change(WriterProxy* proxy, CacheChange& change) noexcept {
    if (proxy == nullptr) {
        deliver(change);
        return;
    }

    const SequenceNumber sn = change.sequenceNumber;
    const bool           repair = proxy->is_missing(sn);
    record_change(*proxy, sn);

    // Every change below the writer's first unresolved one is delivered,
    // held, or resolved without data, so `sn` is next in order exactly when
    // recording it moved that bound past it.
    if (proxy->available_changes_max() < sn) {
        hold_change(*proxy, change);
    } else {
        deliver(change);
        release_held(*proxy);
    }

    if (reliability_ == ReliabilityKind::RELIABLE) {
        proxy->schedule_gap_repair(rosette::platform::monotonic_ms());
    }

    if (repair) {
        request_next_repair(*proxy);
    }
}

void StatefulReader::hold_change(WriterProxy& proxy, CacheChange& change) noexcept {
    const SequenceNumber sn = change.sequenceNumber;
    if (!held_.hold(change)) {
        proxy.received_change_withdraw(sn);
        RTPS_LOG_D("reader", "SN=%d:%lu arrived behind a gap with no hold slot, requested again",
                   static_cast<int>(sn.high), static_cast<unsigned long>(sn.low));
    }
}

bool StatefulReader::beyond_hold_window(const WriterProxy&    proxy,
                                        const SequenceNumber& sn) const noexcept {
    return reliability_ == ReliabilityKind::RELIABLE
           && proxy.available_changes_max() + (1 + static_cast<int64_t>(held_.limit())) < sn;
}

bool StatefulReader::refuse_beyond_window(WriterProxy* proxy, const SequenceNumber& sn) noexcept {
    if (proxy == nullptr || !beyond_hold_window(*proxy, sn)) {
        return false;
    }

    // The writer has written `sn`, so every change up to it not yet here is
    // MISSING, `sn` included; the gap timer asks for the ones in the window.
    proxy->missing_changes_update(sn);
    proxy->schedule_gap_repair(rosette::platform::monotonic_ms());
    RTPS_LOG_D("reader", "SN=%d:%lu is beyond the hold window, requested again later",
               static_cast<int>(sn.high), static_cast<unsigned long>(sn.low));
    return true;
}

void StatefulReader::withdraw_evicted(const HeldEviction& evicted) noexcept {
    WriterProxy* proxy = evicted.owner->find_proxy(evicted.writer);
    if (proxy == nullptr) {
        return;
    }

    proxy->received_change_withdraw(evicted.sn);
    proxy->schedule_gap_repair(rosette::platform::monotonic_ms());
    RTPS_LOG_D("reader", "held SN=%d:%lu gave its block to a closing change, requested again",
               static_cast<int>(evicted.sn.high), static_cast<unsigned long>(evicted.sn.low));
}

void StatefulReader::release_held(WriterProxy& proxy) noexcept {
    const SequenceNumber limit = proxy.available_changes_max() + 1;
    CacheChange          next{};
    while (held_.take_below(proxy.remoteWriterGuid, limit, next)) {
        deliver(next);
        next.clear();
    }
}

void StatefulReader::deliver(const CacheChange& change) noexcept
{
    if (on_change_avail_) on_change_avail_(change, user_data_);
}

}  // namespace rosette::rtps

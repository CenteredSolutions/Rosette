// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file fuzz_parse_message.cpp
 * @brief Fuzz harness for parse_message() and the submessage views it dispatches.
 *
 * The input is one datagram, RTPS header included. Every ParseOps slot is filled, and each
 * callback checks what the endpoints rely on without checking again: payload views lie inside
 * the datagram, number sets are in range and can be walked, and sequence numbers satisfy the
 * validity rules the parser enforces. A violation aborts, which libFuzzer and the replay
 * driver both report as a crash.
 *
 * Correct means no input makes the parser read out of bounds, and no malformed submessage
 * reaches a callback as a valid one.
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rosette/rtps/message_parser.hpp"

using namespace rosette::rtps;

namespace {

constexpr size_t kPrefixOffset = 8u;  // guidPrefix in the RTPS header (§9.4.2)

/// The input under test, and how many callbacks it produced.
struct Datagram {
    const Octet* data;
    size_t       size;
    size_t       dispatched = 0u;
};

/// Aborts with `rule` when `holds` is false.
void require(bool holds, const char* rule) {
    if (!holds) {
        fprintf(stderr, "parse_message broke its contract: %s\n", rule);
        abort();
    }
}

/// Counts the dispatch and checks that the context describes this datagram.
Datagram& check_context(const ParseContext& ctx) {
    Datagram& datagram = *static_cast<Datagram*>(ctx.user_data);
    datagram.dispatched++;
    require(memcmp(ctx.senderGuidPrefix.value, datagram.data + kPrefixOffset,
                   sizeof(ctx.senderGuidPrefix.value)) == 0,
            "the sender prefix is the one in the RTPS header");
    return datagram;
}

void check_view(const Datagram& datagram, const Octet* view, size_t length) {
    const uintptr_t begin = reinterpret_cast<uintptr_t>(datagram.data);
    const uintptr_t start = reinterpret_cast<uintptr_t>(view);
    require(start >= begin && start - begin <= datagram.size
                && length <= datagram.size - (start - begin),
            "a payload view lies inside the datagram");
}

void check_inline_qos(bool present, const InlineQos& qos) {
    require(present
                || (!qos.hasRelatedSampleIdentity && !qos.hasKeyHash && !qos.hasStatusInfo),
            "inline QoS values appear only with the Q flag");
}

/// Walks the set the way the endpoints do, so UBSan sees the sequence-number arithmetic.
void check_sequence_set(const SequenceNumberSet& set) {
    require(set.numBits <= static_cast<uint32_t>(SequenceNumberSet::kMaxBits),
            "a SequenceNumberSet holds at most 256 bits");
    require(set.bitmapBase.to_int64() >= 0, "a SequenceNumberSet base is not negative");

    const int64_t base = set.bitmapBase.to_int64();
    set.for_each([base](const SequenceNumber& sn) {
        require(sn.to_int64() >= base, "a SequenceNumberSet member is not below its base");
    });
}

void on_data(const ParseContext& ctx, const ParsedData& m) noexcept {
    const Datagram& datagram = check_context(ctx);
    check_view(datagram, m.serializedPayload, m.serializedPayloadSize);
    check_inline_qos(m.inlineQosPresent, m.inlineQos);
}

void on_data_frag(const ParseContext& ctx, const ParsedDataFrag& m) noexcept {
    const Datagram& datagram = check_context(ctx);
    check_view(datagram, m.fragmentPayload, m.fragmentPayloadSize);
    check_inline_qos(m.inlineQosPresent, m.inlineQos);
}

void on_heartbeat(const ParseContext& ctx, const ParsedHeartbeat& m) noexcept {
    check_context(ctx);
    require(m.firstSN.to_int64() >= 1, "HEARTBEAT firstSN is at least 1");
    require(m.lastSN.to_int64() >= m.firstSN.to_int64() - 1,
            "HEARTBEAT lastSN is at least firstSN - 1");
}

void on_heartbeat_frag(const ParseContext& ctx, const ParsedHeartbeatFrag&) noexcept {
    check_context(ctx);
}

void on_acknack(const ParseContext& ctx, const ParsedAckNack& m) noexcept {
    check_context(ctx);
    check_sequence_set(m.readerSNState);
}

void on_nack_frag(const ParseContext& ctx, const ParsedNackFrag& m) noexcept {
    check_context(ctx);
    require(m.fragmentNumberState.numBits <= static_cast<uint32_t>(FragmentNumberSet::kMaxBits),
            "a FragmentNumberSet holds at most 256 bits");
}

void on_gap(const ParseContext& ctx, const ParsedGap& m) noexcept {
    check_context(ctx);
    require(m.gapStart.to_int64() >= 1, "GAP gapStart is at least 1");
    check_sequence_set(m.gapList);
}

void on_unknown(const ParseContext& ctx, const SubmessageHeader&, const Octet* body,
                uint16_t length) noexcept {
    check_view(check_context(ctx), body, length);
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    ParseOps ops{};
    ops.on_data = on_data;
    ops.on_data_frag = on_data_frag;
    ops.on_heartbeat = on_heartbeat;
    ops.on_heartbeat_frag = on_heartbeat_frag;
    ops.on_acknack = on_acknack;
    ops.on_nack_frag = on_nack_frag;
    ops.on_gap = on_gap;
    ops.on_unknown = on_unknown;

    Datagram          datagram{data, size};
    const ParseResult result =
        parse_message(data, static_cast<uint32_t>(size), GuidPrefix{}, ops, &datagram);

    const bool header_rejected =
        result == ParseResult::BAD_HEADER || result == ParseResult::VERSION_MISMATCH;
    require(!header_rejected || datagram.dispatched == 0u,
            "a message with a rejected header dispatches nothing");
    return 0;
}

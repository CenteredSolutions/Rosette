// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file test_stateful_writer_8_4_15_fast_heartbeat.cpp
 * @brief Reliable StatefulWriter: the HEARTBEAT schedule each write starts.
 *
 * A reader answers only a HEARTBEAT, so a lost last change of a burst is
 * repaired only when the writer next asks (§8.4.15.4). After each write the
 * writer asks every reader behind the newest change after each of a few
 * doubling waits, until each has acknowledged it; a slow topic's writes carry the
 * HEARTBEAT in their own DATA; a NACK_FRAG moves the next round one wait
 * later. See "Heartbeats after a write" in stateful_writer.hpp.
 */

#include "spec_test_common.hpp"

#include "rosette/rtps/stateful_writer.hpp"

namespace spec_test {

extern uint32_t g_stateful_writer_test_now_ms;

#define CHECK(COND, MSG)  \
    do {                  \
        if (!(COND)) {    \
            err = (MSG);  \
            return false; \
        }                 \
    } while (0)

namespace {

/// One HEARTBEAT the writer sent, with where it went.
struct SentHeartbeat {
    Locator dest{};
    bool with_data = false;
    ParsedHeartbeat hb{};
};

/// Records every HEARTBEAT in the datagrams the writer sends.
struct HeartbeatTransport : ITransport {
    std::vector<SentHeartbeat> sent{};

    bool send_unicast(const BufRef& buf, const Locator& dest) noexcept override {
        struct Scan {
            HeartbeatTransport* self;
            Locator dest;
            bool data;
        } scan{this, dest, false};

        ParseOps ops{};
        ops.on_data = [](const ParseContext& c, const ParsedData&) noexcept {
            static_cast<Scan*>(c.user_data)->data = true;
        };
        ops.on_heartbeat = [](const ParseContext& c, const ParsedHeartbeat& hb) noexcept {
            auto* s = static_cast<Scan*>(c.user_data);
            s->self->sent.push_back({s->dest, s->data, hb});
        };
        (void)parse_message(buf.data, buf.size, GuidPrefix{}, ops, &scan);
        return true;
    }

    bool send_multicast(const BufRef&, const Locator&) noexcept override { return true; }

    uint32_t max_datagram_size() const noexcept override { return 65507u; }

    /// HEARTBEATs sent on their own (not with a DATA) to `dest`.
    int probes_to(const Locator& dest) const {
        int n = 0;
        for (const SentHeartbeat& s : sent) {
            if (!s.with_data && !s.hb.finalFlag && s.dest == dest) {
                ++n;
            }
        }

        return n;
    }

    int probes() const {
        int n = 0;
        for (const SentHeartbeat& s : sent) {
            if (!s.with_data && !s.hb.finalFlag) {
                ++n;
            }
        }

        return n;
    }
};

Guid make_guid(Octet p0, const EntityId& eid) {
    Guid g{};
    g.prefix.value[0] = p0;
    g.prefix.value[1] = 0x5Cu;
    g.entityId = eid;
    return g;
}

const Guid kWriter = make_guid(0x31u, make_entity(1u, 2u, 3u, 0x02u));
const Guid kReaderA = make_guid(0x41u, make_entity(4u, 5u, 6u, 0x07u));
const Guid kReaderB = make_guid(0x42u, make_entity(4u, 5u, 6u, 0x07u));
const Locator kLocA = make_udpv4_locator(0xC0A801A1u, 7411u);
const Locator kLocB = make_udpv4_locator(0xC0A801A2u, 7411u);
const Octet kPayload[2] = {0x12u, 0x34u};

/// Long enough that no periodic HEARTBEAT falls inside a test.
constexpr uint32_t kPeriod = 60000u;

constexpr uint32_t kWait = RTPS_FAST_HEARTBEAT_DELAY_MS;
constexpr uint32_t kSpacing = RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS;
static_assert(kWait >= 4u && kSpacing >= 4u, "the tests place events between waits");

using Writer = StatefulWriterStorage<8, 2>;

void acknowledge(StatefulWriter& w, const Guid& reader, int64_t next_sn, int32_t count,
                 uint32_t now_ms) {
    ParsedAckNack ack{};
    ack.readerId = reader.entityId;
    ack.writerId = kWriter.entityId;
    ack.readerSNState.clear();
    ack.readerSNState.bitmapBase = SequenceNumber::from_int64(next_sn);
    ack.count = count;
    ParseContext ctx{};
    ctx.senderGuidPrefix = reader.prefix;
    g_stateful_writer_test_now_ms = now_ms;
    w.on_acknack(ctx, ack);
}

bool write_at(StatefulWriter& w, uint32_t now_ms) {
    g_stateful_writer_test_now_ms = now_ms;
    return w.write_async(ChangeKind::ALIVE, kPayload, 2u);
}

}  // namespace

// §8.4.15.4: an unacknowledged write is probed with a non-final HEARTBEAT
// directed to the reader after each of RTPS_FAST_HEARTBEAT_ROUNDS doubling
// waits, and then not again before the periodic HEARTBEAT.
static bool tc_swr_8_4_15_006(std::string& err) {
    HeartbeatTransport tx{};
    Writer w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx, 5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match");
    CHECK(write_at(w, 1000u), "write");
    CHECK(w.tick(1000u) == kWait, "the first round is due one wait after the write");
    CHECK(w.ms_until_next_timer(1000u) == kWait, "ms_until_next_timer agrees with tick");

    uint32_t at = 1000u;
    uint32_t wait = kWait;
    int expected = 0;
    for (uint32_t round = 0u; round < RTPS_FAST_HEARTBEAT_ROUNDS; ++round) {
        at += wait;
        wait *= 2u;
        (void)w.tick(at - 1u);
        CHECK(tx.probes() == expected, "no round before it is due");

        (void)w.tick(at);
        ++expected;
        CHECK(tx.probes() == expected, "one probe per round");
    }

    const SentHeartbeat& last = tx.sent.back();
    CHECK(last.dest == kLocA && last.hb.readerId == kReaderA.entityId,
          "the probe is directed to the reader");
    CHECK(last.hb.lastSN == SequenceNumber::from_int64(1), "the probe announces the write");
    CHECK(w.ms_until_next_timer(at) == kPeriod - at,
          "after the last round only the periodic HEARTBEAT is pending");
    (void)w.tick(5000u);
    (void)w.tick(30000u);
    CHECK(tx.probes() == expected, "no probe after the last round");
    return true;
}

// §8.4.15.4: once the reader acknowledges the newest change the schedule
// ends, and a new write starts it again from the first wait.
static bool tc_swr_8_4_15_007(std::string& err) {
    HeartbeatTransport tx{};
    Writer w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx, 5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match");
    CHECK(write_at(w, 1000u), "write SN 1");
    acknowledge(w, kReaderA, 2, 1, 1000u + kWait / 2u);
    CHECK(w.tick(1000u + kWait) == UINT32_MAX, "an acknowledged writer has no timer");
    CHECK(tx.probes() == 0, "an acknowledged write is not probed");

    CHECK(write_at(w, 2000u), "write SN 2");
    (void)w.tick(2000u + kWait);
    CHECK(tx.probes() == 1, "a new write is probed after the first wait");

    // SN 3 falls between the first and second rounds of SN 2's schedule.
    const uint32_t third = 2000u + kWait + kWait / 2u;
    CHECK(write_at(w, third), "write SN 3");
    (void)w.tick(third + kWait - 1u);
    CHECK(tx.probes() == 1, "a write restarts the schedule");

    (void)w.tick(third + kWait);
    CHECK(tx.probes() == 2 && tx.sent.back().hb.lastSN == SequenceNumber::from_int64(3),
          "the restarted schedule probes one wait after the newest write");
    return true;
}

// §8.4.9.1, §8.4.15.4: only readers behind the newest change are probed; a
// reader that acknowledged it and a reader served best-effort get nothing.
static bool tc_swr_8_4_15_008(std::string& err) {
    HeartbeatTransport tx{};
    Writer w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx, 5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match A");
    CHECK(w.matched_reader_add(kReaderB, &kLocB, 1u, false), "match B");
    CHECK(write_at(w, 1000u), "write");
    acknowledge(w, kReaderB, 2, 1, 1000u + kWait / 2u);
    (void)w.tick(1000u + kWait);
    CHECK(tx.probes_to(kLocA) == 1, "the reader behind is probed");
    CHECK(tx.probes_to(kLocB) == 0, "the reader that acknowledged is not");

    HeartbeatTransport tx2{};
    Writer w2(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx2, 5u, kPeriod);
    CHECK(w2.matched_reader_add(kReaderA, &kLocA, 1u, false, ReliabilityKind::BEST_EFFORT),
          "match best-effort");
    CHECK(write_at(w2, 1000u), "write to best-effort");
    CHECK(w2.tick(1000u) == UINT32_MAX, "a best-effort reader leaves no timer");
    (void)w2.tick(1000u + kWait);
    CHECK(tx2.sent.empty(), "a best-effort reader receives no HEARTBEAT");
    return true;
}

// §8.4.15.4: a write that comes at least one wait after the writer's
// previous write carries the HEARTBEAT in its own datagram, even inside the
// spacing; a sooner one does not, and the schedule probes one wait after it.
static bool tc_swr_8_4_15_009(std::string& err) {
    HeartbeatTransport tx{};
    Writer w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx, 5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match");
    CHECK(write_at(w, 1000u), "write 1");
    CHECK(tx.sent.size() == 1u && tx.sent[0].with_data, "the first write carries a HEARTBEAT");

    const uint32_t quick = 1000u + kWait / 2u;
    CHECK(write_at(w, quick), "write 2");
    CHECK(tx.sent.size() == 1u, "a write sooner than one wait after the previous does not");

    const uint32_t after_quiet = quick + kWait;
    CHECK(after_quiet - 1000u < kSpacing, "write 3 falls inside the spacing");
    CHECK(write_at(w, after_quiet), "write 3");
    CHECK(tx.sent.size() == 2u && tx.sent[1].with_data && !tx.sent[1].hb.finalFlag,
          "a write one wait after the previous carries a non-final HEARTBEAT");

    (void)w.tick(after_quiet + kWait - 1u);
    CHECK(tx.probes() == 0, "the schedule waits one wait after the write's own HEARTBEAT");

    acknowledge(w, kReaderA, 4, 1, after_quiet + 1u);
    (void)w.tick(after_quiet + kWait);
    CHECK(tx.probes() == 0, "a write acknowledged within the wait is never probed");
    return true;
}

// §8.4.15.4: a stream faster than one wait carries a HEARTBEAT once per
// RTPS_PIGGYBACK_HEARTBEAT_SPACING_MS, and the round after its last write
// asks for the tail.
static bool tc_swr_8_4_15_011(std::string& err) {
    HeartbeatTransport tx{};
    StatefulWriterStorage<32, 2> w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx,
                                   5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match");

    // Writes half a wait apart: the count rule (every 16th write) never
    // falls inside one spacing.
    const uint32_t step = kWait / 2u;
    CHECK(kSpacing / step < 16u, "the count rule stays out of the spacing");
    uint32_t at = 1000u;
    CHECK(write_at(w, at), "first write");
    while (at + step < 1000u + kSpacing) {
        at += step;
        CHECK(write_at(w, at), "write inside the spacing");
        (void)w.tick(at);
    }

    CHECK(tx.sent.size() == 1u && tx.probes() == 0,
          "inside the spacing only the first write asked, and no round fell due");

    at += step;
    CHECK(write_at(w, at), "write one spacing after the first");
    CHECK(tx.sent.size() == 2u && tx.sent[1].with_data,
          "the first write one spacing after the last HEARTBEAT carries one");

    (void)w.tick(at + kWait);
    CHECK(tx.probes() == 1, "the round after the last write asks for the tail");
    return true;
}

// §8.4.15.4: a probe does not keep the next write from asking. A stream
// whose period lies between one wait and one wait plus the spacing, with
// every acknowledgment lost, carries a HEARTBEAT in every DATA instead of
// sending each sample as a DATA and a probe that the next write leans on.
static bool tc_swr_8_4_15_012(std::string& err) {
    HeartbeatTransport tx{};
    StatefulWriterStorage<32, 2> w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx,
                                   5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match");

    const uint32_t period = kWait + kSpacing / 2u;
    uint32_t at = 1000u;
    for (int i = 0; i < 4; ++i) {
        CHECK(write_at(w, at), "write");
        (void)w.tick(at + kWait);
        at += period;
    }

    int piggybacked = 0;
    for (const SentHeartbeat& s : tx.sent) {
        if (s.with_data) {
            ++piggybacked;
        }
    }

    CHECK(piggybacked == 4, "each write carries a HEARTBEAT though a probe asked since");
    CHECK(tx.probes() == 4, "each unacknowledged write is probed one wait after it");
    return true;
}

// §8.4.4, §8.3.7.7: a NACK_FRAG moves the next round one wait later, for
// every reader of the writer.
static bool tc_swr_8_4_15_010(std::string& err) {
    HeartbeatTransport tx{};
    Writer w(kWriter, ReliabilityKind::RELIABLE, DurabilityKind::VOLATILE, tx, 5u, kPeriod);
    CHECK(w.matched_reader_add(kReaderA, &kLocA, 1u, false), "match A");
    CHECK(w.matched_reader_add(kReaderB, &kLocB, 1u, false), "match B");
    CHECK(write_at(w, 1000u), "write");

    ParsedNackFrag nf{};
    nf.readerId = kReaderA.entityId;
    nf.writerId = kWriter.entityId;
    nf.writerSN = SequenceNumber::from_int64(1);
    nf.fragmentNumberState.clear();
    (void)nf.fragmentNumberState.add(1u);
    nf.count = 1;
    ParseContext ctx{};
    ctx.senderGuidPrefix = kReaderA.prefix;
    const uint32_t nack_at = 1000u + kWait - 2u;
    g_stateful_writer_test_now_ms = nack_at;
    w.on_nack_frag(ctx, nf);

    (void)w.tick(1000u + kWait);
    (void)w.tick(nack_at + kWait - 1u);
    CHECK(tx.probes() == 0, "no round falls due inside one wait of the NACK_FRAG");

    (void)w.tick(nack_at + kWait);
    CHECK(tx.probes_to(kLocA) == 1 && tx.probes_to(kLocB) == 1,
          "the deferred round probes every reader still behind");
    return true;
}

void append_stateful_writer_tests_8_4_15_fast_heartbeat(std::vector<TestCase>& tests) {
    tests.push_back({"TC-SWR-8.4.15-006",
                     "§8.4.15.4: an unacknowledged write is probed after each doubling wait, "
                     "then only by the periodic HEARTBEAT.",
                     tc_swr_8_4_15_006});
    tests.push_back({"TC-SWR-8.4.15-007",
                     "§8.4.15.4: an ACKNACK of the newest change ends the schedule; a write "
                     "restarts it.",
                     tc_swr_8_4_15_007});
    tests.push_back({"TC-SWR-8.4.15-008",
                     "§8.4.9.1: only readers behind the newest change are probed; best-effort "
                     "readers never are.",
                     tc_swr_8_4_15_008});
    tests.push_back({"TC-SWR-8.4.15-009",
                     "§8.4.15.4: a write one wait after the previous write carries a "
                     "HEARTBEAT in its datagram.",
                     tc_swr_8_4_15_009});
    tests.push_back({"TC-SWR-8.4.15-010",
                     "§8.4.4: a NACK_FRAG moves the next round one wait later.",
                     tc_swr_8_4_15_010});
    tests.push_back({"TC-SWR-8.4.15-011",
                     "§8.4.15.4: a stream faster than one wait asks once per spacing, and "
                     "the round after its last write asks for the tail.",
                     tc_swr_8_4_15_011});
    tests.push_back({"TC-SWR-8.4.15-012",
                     "§8.4.15.4: a probe does not keep the next write from carrying a "
                     "HEARTBEAT, so a lost acknowledgment never turns a stream into DATA "
                     "plus probe per sample.",
                     tc_swr_8_4_15_012});
}

}  // namespace spec_test

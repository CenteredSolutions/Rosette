// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file test_participant_heap_refusal.cpp
 * @brief TC-PART-8.5.3-031, TC-POOL-8.4.1.1-008: a heap that refuses a table's next block.
 *
 * An active peer takes a slot and a proxy in each of the four builtin SEDP
 * endpoints' pools, five tables that each take their own heap block. Here
 * every one grows from a static block of two peers, and the program is linked
 * with --wrap=malloc so a case can refuse the Nth block and every later one.
 *
 *   ./participant_heap_refusal_spec_tests
 */

#include "participant_test_support.hpp"

#include "rosette/rtps/proxy_pool.hpp"

#include <cstdlib>
#include <memory>

namespace spec_test {
extern uint32_t g_participant_test_now_ms;

namespace {
/// Blocks the heap still grants; negative grants every one.
int g_blocks_granted = -1;
}  // namespace
}  // namespace spec_test

extern "C" void* __real_malloc(size_t size);

extern "C" void* __wrap_malloc(size_t size) {
    if (spec_test::g_blocks_granted == 0) {
        return nullptr;
    }

    if (spec_test::g_blocks_granted > 0) {
        --spec_test::g_blocks_granted;
    }

    return __real_malloc(size);
}

namespace spec_test {

#define CHECK(COND, MSG)  \
    do {                  \
        if (!(COND)) {    \
            err = (MSG);  \
            return false; \
        }                 \
    } while (0)

namespace {

using namespace participant_support;

constexpr Octet kPeers = RTPS_MAX_PEERS;
/// Five tables, each growing by one block from its static one to its budget.
constexpr int kBlocks = 5 * (RTPS_MAX_PEERS / RTPS_ACTIVE_PEERS_BLOCK - 1);

GuidPrefix peer_prefix(Octet n) {
    return make_prefix(0xB0u, 0x01u, n);
}

bool add_peer(RTPSParticipant& p, Octet n) {
    // Both locators at one address, so the owed peer's slot can be rebuilt
    // from its record on a later tick.
    std::vector<Octet> spdp{};
    return build_spdp_payload(peer_prefix(n), 30u, make_udpv4_locator(0xC0A80170u, 7410u + n), spdp,
                              make_udpv4_locator(0xC0A80170u, 7510u + n))
           && p.spdp_reader().on_data(peer_prefix(n), spdp.data(),
                                      static_cast<uint32_t>(spdp.size()),
                                      g_participant_test_now_ms);
}

/// Delivers the first announcement of one of peer `n`'s SEDP announcers: a
/// writer or a reader of "t". An announcer without a proxy is not heard.
bool announce(RTPSParticipant& p, Octet n, bool publication) {
    std::vector<Octet> payload{};
    DiscoveredWriterData wd{};
    wd.writerGuid = Guid{peer_prefix(n), make_entity(0u, 0u, 1u, 0x03u)};
    wd.topicName.assign("t");
    wd.typeName.assign("T_");
    wd.reliabilityKind = ReliabilityKind::RELIABLE;
    DiscoveredReaderData rd{};
    rd.readerGuid = Guid{peer_prefix(n), make_entity(0u, 0u, 2u, 0x04u)};
    rd.topicName.assign("t");
    rd.typeName.assign("T_");
    rd.reliabilityKind = ReliabilityKind::RELIABLE;
    if (!(publication ? build_publication_payload(wd, payload)
                      : build_subscription_payload(rd, payload))) {
        return false;
    }

    std::vector<Octet> msg{};
    return build_data_message(peer_prefix(n),
                              publication ? entity_id::SEDP_BUILTIN_PUBLICATIONS_DETECTOR
                                          : entity_id::SEDP_BUILTIN_SUBSCRIPTIONS_DETECTOR,
                              publication ? entity_id::SEDP_BUILTIN_PUBLICATIONS_ANNOUNCER
                                          : entity_id::SEDP_BUILTIN_SUBSCRIPTIONS_ANNOUNCER,
                              payload, msg)
           && p.parse_received(msg.data(), static_cast<uint32_t>(msg.size())) == ParseResult::OK;
}

/// Whether both local SEDP writers and both local SEDP readers are matched with active peer `n`.
bool fully_matched(RTPSParticipant& p, StatefulWriter& w, StatefulReader& r, Octet n) {
    SedpWriter& sedp = p.sedp_writer();
    const Guid publications{peer_prefix(n), entity_id::SEDP_BUILTIN_PUBLICATIONS_DETECTOR};
    const Guid subscriptions{peer_prefix(n), entity_id::SEDP_BUILTIN_SUBSCRIPTIONS_DETECTOR};
    return sedp.find_writer(entity_id::SEDP_BUILTIN_PUBLICATIONS_ANNOUNCER)
                   ->matched_reader_lookup(publications)
               != nullptr
           && sedp.find_writer(entity_id::SEDP_BUILTIN_SUBSCRIPTIONS_ANNOUNCER)
                      ->matched_reader_lookup(subscriptions)
                  != nullptr
           && announce(p, n, true) && announce(p, n, false)
           && r.matched_writer_lookup(Guid{peer_prefix(n), make_entity(0u, 0u, 1u, 0x03u)})
                  != nullptr
           && w.matched_reader_lookup(Guid{peer_prefix(n), make_entity(0u, 0u, 2u, 0x04u)})
                  != nullptr;
}

// TC-PART-8.5.3-031: whichever block the heap refuses, an active peer is
// matched with every builtin SEDP endpoint, one there was no room for waits
// owed, and it is served once the heap has room.
bool tc_part_8_5_3_031(std::string& err) {
    for (int granted = 0; granted <= kBlocks; ++granted) {
        CaptureTransport tx{};
        const auto owner = std::make_unique<RTPSParticipant>(0u, 1u, tx);
        RTPSParticipant& p = *owner;
        CHECK(p.add_ipv4_address(0xC0A8010Au), "local address setup");
        WriterConfig wc{};
        wc.topicName.assign("t");
        wc.typeName.assign("T_");
        wc.reliability = ReliabilityKind::RELIABLE;
        StatefulWriter* w = p.create_writer<1>(wc);
        ReaderConfig rc{};
        rc.topicName.assign("t");
        rc.typeName.assign("T_");
        rc.reliability = ReliabilityKind::RELIABLE;
        StatefulReader* r = p.create_reader(rc, nullptr, nullptr);
        CHECK(w != nullptr && r != nullptr, "both local endpoints are created");

        g_participant_test_now_ms = 100u;
        g_blocks_granted = granted;
        for (Octet n = 0u; n < kPeers; ++n) {
            (void)add_peer(p, n);
        }

        const uint16_t active = p.spdp_reader().active_count();
        const bool refused = g_blocks_granted == 0 && granted < kBlocks;
        g_blocks_granted = -1;
        CHECK(p.spdp_reader().peer_count() == kPeers, "every peer is known");
        CHECK(active >= RTPS_ACTIVE_PEERS_BLOCK, "the static block never waits on the heap");
        CHECK((active == kPeers) == !refused, "a refused block turns a peer away");
        for (Octet n = 0u; n < kPeers; ++n) {
            const PeerEntry* peer = p.spdp_reader().find_peer(peer_prefix(n));
            CHECK(peer != nullptr, "every peer keeps its record");
            CHECK(peer->active() ? fully_matched(p, *w, *r, n) : peer->owed,
                  "a peer is active with all its SEDP matches, or waits owed");
        }

        // tick() serves one owed peer each time a timer is due; every peer is
        // served well inside the 30 s lease.
        while (g_participant_test_now_ms < 20000u) {
            g_participant_test_now_ms += 100u;
            p.tick(g_participant_test_now_ms);
        }

        CHECK(p.spdp_reader().active_count() == kPeers, "every peer is served once there is room");
        for (Octet n = static_cast<Octet>(active); n < kPeers; ++n) {
            CHECK(fully_matched(p, *w, *r, n), "with all its SEDP matches");
        }
    }

    return true;
}

// TC-POOL-8.4.1.1-008: once the heap refuses a block, a list that needs one
// may not bind, so a match waiting for the heap does not hold back a list
// below its floor; a released proxy lets the list ask the heap again.
bool tc_pool_8_4_1_1_008(std::string& err) {
    ProxyPoolStorage<int, 2, 8> pool;
    CHECK(pool.reserve(2u), "two floors of 1 fill the static block of 2");

    ProxyList busy{kNoProxy, 0u, 1u, 8u};
    ProxyList quiet{kNoProxy, 0u, 1u, 8u};
    CHECK(pool.bind(busy) != kNoProxy, "busy binds its floor from the static block");
    CHECK(pool.may_bind(busy), "below the budget, busy may borrow from a block not yet grown");

    g_blocks_granted = 0;
    CHECK(pool.bind(busy) == kNoProxy, "the heap refuses the block busy would borrow from");
    CHECK(!pool.may_bind(busy), "after the refusal, busy may not bind until room frees");
    CHECK(pool.may_bind(quiet) && pool.bind(quiet) != kNoProxy,
          "quiet, below its floor, still binds its reserved proxy");

    g_blocks_granted = -1;
    CHECK(!pool.may_bind(busy), "a heap with room again is asked only when a proxy frees");
    CHECK(pool.release(quiet, quiet.head), "quiet releases its proxy");
    CHECK(pool.may_bind(busy), "a released proxy ends the refusal");
    CHECK(pool.bind(quiet) != kNoProxy && pool.bind(busy) != kNoProxy && pool.capacity() == 4u,
          "quiet rebinds its floor and busy borrows from a newly grown block");
    return true;
}

}  // namespace

}  // namespace spec_test

int main(int argc, char** argv) {
    const spec_test::TestCase tests[] = {
        {"TC-PART-8.5.3-031",
         "§8.5.3.2, §8.5.4.1: whichever heap block is refused, an active peer is matched with "
         "every builtin SEDP endpoint it announced, and a peer there was no room for waits owed "
         "and is served once the heap has room.",
         spec_test::tc_part_8_5_3_031},
        {"TC-POOL-8.4.1.1-008",
         "§8.4.1.4, §8.4.7.4: after the heap refuses a block, a list that needs one may not "
         "bind while a list below its floor still binds; a released proxy ends the refusal.",
         spec_test::tc_pool_8_4_1_1_008},
    };

    return spec_test::run_standalone_tests(tests, sizeof(tests) / sizeof(tests[0]), argc, argv);
}

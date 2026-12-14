// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file test_participant_many_participants.cpp
 * @brief TC-PART-8.5.3-030: discovery with as many remote participants as a host tracks.
 *
 * Built once per participant budget, RTPS_MAX_PEERS, on each side of the
 * budget where table handles widen from one octet to two
 * (rosette/rtps/table_index.hpp): 127, 254, 255, and 300, the last with every
 * table growing from a small static block. A handle that wrapped would name
 * another participant's slot, origin or locator list, so the case checks the
 * address every reader is sent to.
 *
 *   ./many_participants_300_spec_tests
 */

#include "participant_test_support.hpp"

#include <algorithm>
#include <memory>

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

constexpr uint16_t kPeers = RTPS_MAX_PEERS;
constexpr uint32_t kPeerAddress = 0xC0A80170u;

/// Ports no two peers share: the address tells which handle a proxy followed.
constexpr uint16_t default_port(uint16_t n) {
    return static_cast<uint16_t>(10000u + n);
}

constexpr uint16_t own_port(uint16_t n) {
    return static_cast<uint16_t>(20000u + n);
}

GuidPrefix peer_prefix(uint16_t n) {
    return make_prefix(0xB0u, static_cast<Octet>(n >> 8), static_cast<Octet>(n & 0xFFu));
}

bool add_peer(RTPSParticipant& p, uint16_t n) {
    std::vector<Octet> spdp{};
    return build_spdp_payload(peer_prefix(n), 30u, make_udpv4_locator(kPeerAddress, 7410u), spdp,
                              make_udpv4_locator(kPeerAddress, default_port(n)))
           && p.spdp_reader().on_data(peer_prefix(n), spdp.data(),
                                      static_cast<uint32_t>(spdp.size()), 100u);
}

/// Peer `n`'s reader of `topic`, at `port` when it is not 0, else at the peer's defaults.
Guid announce_reader(RTPSParticipant& p, uint16_t n, const char* topic, Octet key, uint16_t port) {
    DiscoveredReaderData rd{};
    rd.readerGuid = Guid{peer_prefix(n), make_entity(0x00u, 0x00u, key, 0x04u)};
    rd.topicName.assign(topic);
    rd.typeName.assign("T_");
    rd.reliabilityKind = ReliabilityKind::RELIABLE;
    rd.durabilityKind = DurabilityKind::TRANSIENT_LOCAL;
    if (port != 0u) {
        rd.unicastLocatorList[0] = make_udpv4_locator(kPeerAddress, port);
        rd.unicastLocatorCount = 1u;
    }

    p.match_table().add_reader(rd);
    return rd.readerGuid;
}

/// A writer of `topic` promised a match with every participant, as ros_discovery_info's is.
StatefulWriter* create_writer_to_all(RTPSParticipant& p, const char* topic) {
    WriterConfig cfg{};
    cfg.topicName.assign(topic);
    cfg.typeName.assign("T_");
    cfg.reliability = ReliabilityKind::RELIABLE;
    cfg.durability = DurabilityKind::TRANSIENT_LOCAL;
    cfg.minMatchedReaders = kPeers;
    cfg.maxMatchedReaders = kPeers;
    return p.create_writer<1>(cfg);
}

bool addressed_at(StatefulWriter& w, const Guid& reader, uint16_t port) {
    const ReaderProxy* proxy = w.matched_reader_lookup(reader);
    return proxy != nullptr && proxy->best_locator() == make_udpv4_locator(kPeerAddress, port);
}

// TC-PART-8.5.3-030: every participant up to the budget is active and reached
// at its own address, the one past it is not admitted, and a participant that
// takes a departed one's place takes its slot, origin and locator list too.
bool tc_part_8_5_3_030(std::string& err) {
    CaptureTransport tx{};
    const auto owner = std::make_unique<RTPSParticipant>(0u, 1u, tx);
    RTPSParticipant& p = *owner;
    CHECK(p.add_ipv4_address(0xC0A8010Au), "local address setup");

    StatefulWriter* at_defaults = create_writer_to_all(p, "defaults");
    StatefulWriter* at_own = create_writer_to_all(p, "own");
    CHECK(at_defaults != nullptr && at_own != nullptr, "both writers' floors fit the pool");
    CHECK(at_own->min_matched_readers() == kPeers && at_own->max_matched_readers() == kPeers,
          "a floor and cap hold the participant budget");

    for (uint16_t n = 0u; n < kPeers; ++n) {
        CHECK(add_peer(p, n), "a participant within the budget is admitted");
        announce_reader(p, n, "defaults", 1u, 0u);
        announce_reader(p, n, "own", 2u, own_port(n));
    }

    CHECK(p.spdp_reader().peer_count() == kPeers, "every participant is known");
    CHECK(p.spdp_reader().active_count() == kPeers, "every participant is active");
    CHECK(at_defaults->matched_reader_count() == kPeers && at_own->matched_reader_count() == kPeers,
          "both writers match a reader of every participant");

    for (uint16_t n = 0u; n < kPeers; ++n) {
        CHECK(addressed_at(*at_defaults, Guid{peer_prefix(n), make_entity(0u, 0u, 1u, 0x04u)},
                           default_port(n)),
              "a reader without locators is addressed at its own participant's default");
        CHECK(addressed_at(*at_own, Guid{peer_prefix(n), make_entity(0u, 0u, 2u, 0x04u)},
                           own_port(n)),
              "a reader with a locator is addressed at it");
    }

    (void)add_peer(p, kPeers);
    CHECK(p.spdp_reader().peer_count() == kPeers, "the table refuses one past its budget");

    // The last participant holds the highest handle of every table.
    const uint16_t gone = kPeers - 1u;
    p.spdp_reader().remove_peer(peer_prefix(gone));
    CHECK(p.spdp_reader().active_count() == kPeers - 1u, "the departed participant leaves");
    CHECK(at_defaults->matched_reader_count() == kPeers - 1u
              && at_own->matched_reader_count() == kPeers - 1u,
          "its readers, and no other, are unmatched");

    CHECK(add_peer(p, kPeers), "another participant takes its place");
    const Guid late_default = announce_reader(p, kPeers, "defaults", 1u, 0u);
    const Guid late_own = announce_reader(p, kPeers, "own", 2u, own_port(kPeers));
    CHECK(addressed_at(*at_defaults, late_default, default_port(kPeers))
              && addressed_at(*at_own, late_own, own_port(kPeers)),
          "and is reached at its own addresses");
    return true;
}

}  // namespace

}  // namespace spec_test

int main(int argc, char** argv) {
    const spec_test::TestCase tests[] = {
        {"TC-PART-8.5.3-030",
         "§8.5.3, §8.4.1.4: every remote participant up to the budget is active, each of its "
         "readers is matched and addressed at its own locator, and one that leaves makes room "
         "for another, with one-octet and two-octet table handles.",
         spec_test::tc_part_8_5_3_030},
    };

    return spec_test::run_standalone_tests(tests, sizeof(tests) / sizeof(tests[0]), argc, argv);
}

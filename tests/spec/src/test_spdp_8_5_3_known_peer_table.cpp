// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file test_spdp_8_5_3_known_peer_table.cpp
 * @brief Storage promises of the SPDP known-peer table (StableTable).
 *
 * The known-peer table starts with a static block of RTPS_KNOWN_PEERS_BLOCK
 * records and grows a block at a time up to RTPS_MAX_KNOWN_PEERS. The suite
 * runs twice: spdp_spec_tests with one block, and spdp_growth_spec_tests with
 * blocks of 4, so every case here also crosses a block boundary.
 */

#include "spdp_test_support.hpp"
#include "spec_test_common.hpp"

#include "rosette/rtps/spdp.hpp"

#include <set>

namespace spec_test {

#define CHECK(COND, MSG)  \
    do {                  \
        if (!(COND)) {    \
            err = (MSG);  \
            return false; \
        }                 \
    } while (0)

using spdp_support::build_payload_for_peer;

namespace {

struct Removals {
    uint32_t count = 0;
};

void on_new_peer(const PeerEntry&, void*) noexcept {}

void on_peer_removed(const PeerEntry&, void* user) noexcept {
    ++static_cast<Removals*>(user)->count;
}

GuidPrefix peer_prefix(uint32_t i) {
    GuidPrefix gp{};
    gp.value[0] = 0x7Bu;
    gp.value[1] = static_cast<Octet>(i);
    return gp;
}

bool announce(SpdpReader& r, const GuidPrefix& gp, uint32_t lease_s, uint32_t now_ms) {
    std::vector<Octet> payload{};
    return build_payload_for_peer(gp, lease_s, payload)
           && r.on_data(gp, payload.data(), static_cast<uint32_t>(payload.size()), now_ms)
                  != nullptr;
}

}  // namespace

// A known participant's record stays at one address while it is known,
// however many participants join after it, so the slots and match records
// that point at it stay valid as the table grows.
static bool tc_spdp_8_5_3_013(std::string& err) {
    Removals removals{};
    SpdpReader r(on_new_peer, on_peer_removed, &removals);
    std::vector<const PeerEntry*> records{};

    for (uint32_t i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i) {
        CHECK(announce(r, peer_prefix(i), 20u, 10u),
              "every participant up to the budget is admitted");
        records.push_back(r.find_peer(peer_prefix(i)));
        CHECK(records[i] != nullptr && records[i]->guidPrefix == peer_prefix(i),
              "a newly admitted participant is found by its prefix");
        for (uint32_t j = 0; j <= i; ++j) {
            CHECK(r.find_peer(peer_prefix(j)) == records[j],
                  "an earlier record stays at its address after later participants join");
        }
    }

    CHECK(r.peer_count() == RTPS_MAX_KNOWN_PEERS, "the table holds its budget");
    CHECK(removals.count == 0u, "admitting participants removes none");
    return true;
}

// A table at its budget drops a new participant's announcement and keeps
// every record it holds; once a lease expiry frees a record, the dropped
// participant's next announcement is admitted.
static bool tc_spdp_8_5_3_014(std::string& err) {
    Removals removals{};
    SpdpReader r(on_new_peer, on_peer_removed, &removals);

    CHECK(announce(r, peer_prefix(0), 1u, 0u), "the short-lease participant is admitted");
    for (uint32_t i = 1; i < RTPS_MAX_KNOWN_PEERS; ++i) {
        CHECK(announce(r, peer_prefix(i), 20u, 0u), "the table fills to its budget");
    }

    const GuidPrefix late = peer_prefix(0xEEu);
    CHECK(!announce(r, late, 20u, 100u), "a new participant is dropped at the budget");
    CHECK(r.find_peer(late) == nullptr && r.peer_count() == RTPS_MAX_KNOWN_PEERS,
          "the drop leaves the table as it was");

    r.tick(1300u);
    CHECK(removals.count == 1u && r.find_peer(peer_prefix(0)) == nullptr,
          "the 1 s lease expires and frees its record");
    CHECK(announce(r, late, 20u, 1400u),
          "the dropped participant is admitted on its next announcement");
    CHECK(r.peer_count() == RTPS_MAX_KNOWN_PEERS, "it takes the freed record");
    return true;
}

// tick() releases expired records while it walks the table; every other
// record is still visited and kept, and a scan afterwards visits each
// remaining record exactly once.
static bool tc_spdp_8_5_3_015(std::string& err) {
    Removals removals{};
    SpdpReader r(on_new_peer, on_peer_removed, &removals);

    uint32_t expiring = 0;
    for (uint32_t i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i) {
        const bool short_lease = (i % 2u) == 0u;
        expiring += short_lease ? 1u : 0u;
        CHECK(announce(r, peer_prefix(i), short_lease ? 1u : 20u, 0u), "the table fills");
    }

    r.tick(1300u);
    CHECK(removals.count == expiring, "every expired record is removed during the walk");

    for (uint32_t i = 0; i < RTPS_MAX_KNOWN_PEERS; ++i) {
        const bool kept = r.find_peer(peer_prefix(i)) != nullptr;
        CHECK(kept == ((i % 2u) != 0u), "exactly the unexpired records remain");
    }

    std::set<const PeerEntry*> visited{};
    uint32_t visits = 0;
    r.for_each_peer([&](const PeerEntry& peer) noexcept {
        visited.insert(&peer);
        ++visits;
    });
    CHECK(visits == RTPS_MAX_KNOWN_PEERS - expiring && visited.size() == visits,
          "a scan visits each remaining record once");
    return true;
}

void append_spdp_tests_8_5_3_known_peer_table(std::vector<TestCase>& tests) {
    tests.push_back({"TC-SPDP-8.5.3-013",
                     "§8.5.3: a known participant's record keeps its address while later "
                     "participants join and the table grows.",
                     tc_spdp_8_5_3_013});
    tests.push_back({"TC-SPDP-8.5.3-014",
                     "§8.5.3: at RTPS_MAX_KNOWN_PEERS a new participant is dropped, and admitted "
                     "from its next announcement once a lease expiry frees a record.",
                     tc_spdp_8_5_3_014});
    tests.push_back({"TC-SPDP-8.5.3-015",
                     "§8.5.3: lease expiry releases records during the walk without skipping "
                     "others; a later scan visits each remaining record once.",
                     tc_spdp_8_5_3_015});
}

}  // namespace spec_test

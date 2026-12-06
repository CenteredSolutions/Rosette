// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file test_sedp_8_5_5_1_remote_endpoint_table.cpp
 * @brief Storage promises of the remote endpoint tables (MovingTable).
 *
 * Remote writer and reader records are packed: forgetting one moves the last
 * record into its place. Cases 021 to 023 check that no record is lost,
 * duplicated or left unmatched by those moves. Origins and locator lists stay
 * in place while a record or origin holds their handle; cases 024 and 025
 * check that a handle names its own entry across the blocks and that a
 * released entry is taken again. sedp_spec_tests runs them with each table in
 * one static block, and sedp_spec_tests_growth with blocks of 4 (lists 2), so
 * the moves and handles also cross block boundaries.
 */

#include "spec_test_common.hpp"

#include <algorithm>
#include <vector>

#include "rosette/rtps/endpoint_match_table.hpp"

namespace spec_test {

#define CHECK(COND, MSG)  \
    do {                  \
        if (!(COND)) {    \
            err = (MSG);  \
            return false; \
        }                 \
    } while (0)

namespace {

constexpr const char* kTopic = "rt/chatter";
constexpr const char* kType = "std_msgs::msg::dds_::String_";

/// Pairs the table reported and dissolved, by remote writer GUID.
struct Pairs {
    std::vector<Guid> matched;
    std::vector<Locator> matched_at;  ///< The first announced locator of each match, else none.
    std::vector<Guid> unmatched;

    /// The first locator `g` was last matched with.
    Locator last_matched_at(const Guid& g) const {
        Locator at{};
        for (size_t i = 0; i < matched.size(); ++i) {
            if (matched[i] == g) {
                at = matched_at[i];
            }
        }

        return at;
    }

    size_t times_matched(const Guid& g) const {
        return static_cast<size_t>(std::count(matched.begin(), matched.end(), g));
    }

    size_t times_unmatched(const Guid& g) const {
        return static_cast<size_t>(std::count(unmatched.begin(), unmatched.end(), g));
    }
};

bool on_match(const MatchedEndpoint& writer, const MatchedEndpoint&, const char*,
              void* user) noexcept {
    Pairs* pairs = static_cast<Pairs*>(user);
    pairs->matched.push_back(writer.guid);
    pairs->matched_at.push_back(writer.locatorCount > 0u ? writer.locators[0] : Locator{});
    return true;
}

void on_unmatch(const Guid& writer, const Guid&, void* user) noexcept {
    static_cast<Pairs*>(user)->unmatched.push_back(writer);
}

GuidPrefix prefix(Octet p) {
    GuidPrefix gp{};
    gp.value[0] = 0x5Au;
    gp.value[1] = p;
    return gp;
}

Guid remote_writer(Octet p, Octet key) {
    return Guid{prefix(p), make_entity(0u, 0u, key, 0x03u)};
}

DiscoveredWriterData writer_data(const Guid& g) {
    DiscoveredWriterData wd{};
    wd.writerGuid = g;
    wd.topicName.assign(kTopic);
    wd.typeName.assign(kType);
    wd.reliabilityKind = ReliabilityKind::RELIABLE;
    wd.durabilityKind = DurabilityKind::VOLATILE;
    return wd;
}

/// A table whose one local reader pairs with every writer_data().
void add_local_reader(EndpointMatchTable& t) {
    const GuidPrefix local = prefix(0xFFu);
    t.set_local_prefix(local);

    DiscoveredReaderData rd{};
    rd.readerGuid = Guid{local, make_entity(0u, 0u, 1u, 0x04u)};
    rd.topicName.assign(kTopic);
    rd.typeName.assign(kType);
    rd.reliabilityKind = ReliabilityKind::RELIABLE;
    rd.durabilityKind = DurabilityKind::VOLATILE;
    t.add_reader(rd);
}

}  // namespace

// Forgetting records from the middle of a full table moves others into
// their places; every record left is still found by its GUID (a repeated
// announcement reports no new pair), and the freed room takes new endpoints.
static bool tc_sedp_8_5_5_1_021(std::string& err) {
    Pairs pairs{};
    EndpointMatchTable t(on_match, on_unmatch, &pairs);
    add_local_reader(t);

    std::vector<Guid> writers{};
    for (Octet k = 1u; k <= RTPS_MAX_DISCOVERED_WRITERS; ++k) {
        writers.push_back(remote_writer(1u, k));
        t.add_writer(writer_data(writers.back()));
    }

    CHECK(t.count(kTopic, true) == RTPS_MAX_DISCOVERED_WRITERS, "the table fills");
    CHECK(pairs.matched.size() == RTPS_MAX_DISCOVERED_WRITERS, "every writer is matched");

    const Guid first = writers[0];
    const Guid middle = writers[RTPS_MAX_DISCOVERED_WRITERS / 2u];
    t.remove_writer(first);
    t.remove_writer(middle);
    CHECK(pairs.unmatched.size() == 2u && pairs.times_unmatched(first) == 1u
              && pairs.times_unmatched(middle) == 1u,
          "exactly the two forgotten writers are unmatched");
    CHECK(t.count(kTopic, true) == RTPS_MAX_DISCOVERED_WRITERS - 2u, "two records are gone");

    for (const Guid& g : writers) {
        if (g == first || g == middle) {
            continue;
        }

        t.add_writer(writer_data(g));
    }

    CHECK(pairs.matched.size() == RTPS_MAX_DISCOVERED_WRITERS && pairs.unmatched.size() == 2u,
          "every remaining writer is found by its GUID, so repeating it reports nothing");

    const Guid late_a = remote_writer(2u, 1u);
    const Guid late_b = remote_writer(2u, 2u);
    t.add_writer(writer_data(late_a));
    t.add_writer(writer_data(late_b));
    CHECK(pairs.times_matched(late_a) == 1u && pairs.times_matched(late_b) == 1u,
          "the freed room takes two new writers");
    CHECK(t.count(kTopic, true) == RTPS_MAX_DISCOVERED_WRITERS, "the table is full again");

    t.add_writer(writer_data(remote_writer(2u, 3u)));
    CHECK(t.count(kTopic, true) == RTPS_MAX_DISCOVERED_WRITERS,
          "a full table of matched writers admits no more");
    return true;
}

// Forgetting one participant's endpoints, mixed with another's in the table,
// forgets each of them once while the walk moves records, and keeps every
// endpoint of the other participant stored and matched. The layout makes a
// walk in the wrong direction, across the table or within a block of 4, keep
// a leaving record and lose a staying one.
static bool tc_sedp_8_5_5_1_022(std::string& err) {
    Pairs pairs{};
    EndpointMatchTable t(on_match, on_unmatch, &pairs);
    add_local_reader(t);

    std::vector<Guid> leaving{};
    std::vector<Guid> staying{};
    constexpr const char* kLayout = "SSSSLLSLLS";  // L leaves, S stays; repeats past 10
    for (Octet k = 0u; k < RTPS_MAX_DISCOVERED_WRITERS; ++k) {
        const bool leaves = kLayout[k % 10u] == 'L';
        const Guid g = remote_writer(leaves ? 1u : 2u, static_cast<Octet>(k + 1u));
        (leaves ? leaving : staying).push_back(g);
        t.add_writer(writer_data(g));
    }

    CHECK(pairs.matched.size() == RTPS_MAX_DISCOVERED_WRITERS, "every writer is matched");

    t.remove_participant(prefix(1u));
    for (const Guid& g : leaving) {
        CHECK(pairs.times_unmatched(g) == 1u, "each leaving writer is unmatched once");
    }

    CHECK(pairs.unmatched.size() == leaving.size(), "no staying writer is unmatched");
    CHECK(t.count(kTopic, true) == staying.size(), "exactly the staying writers remain");

    // A forgotten writer announced again is matched as new.
    for (const Guid& g : leaving) {
        t.add_writer(writer_data(g));
        CHECK(pairs.times_matched(g) == 2u, "each leaving writer was forgotten");
    }

    CHECK(t.count(kTopic, true) == RTPS_MAX_DISCOVERED_WRITERS, "the table is full again");

    // Forgetting every writer by GUID empties the table, so no record was
    // lost or left behind by the walk.
    for (const Guid& g : staying) {
        t.remove_writer(g);
    }

    for (const Guid& g : leaving) {
        t.remove_writer(g);
    }

    CHECK(t.count(kTopic, true) == 0u, "no record is left behind");
    return true;
}

static_assert(RTPS_MAX_REMOTE_ORIGINS >= RTPS_MAX_REMOTE_LOCATOR_LISTS + 2,
              "TC-SEDP-8.5.5.1-023 needs a free origin besides the listed ones and E's");
static_assert(RTPS_MAX_DISCOVERED_WRITERS >= RTPS_MAX_REMOTE_LOCATOR_LISTS + 1,
              "TC-SEDP-8.5.5.1-023 needs a writer per list and one more");

// A stored writer that re-announces locators of its own, when every locator
// list is held by an unmatched writer, frees one of those writers to take
// its list. Forgetting that writer moves the announcing writer's record, so
// the record is found again before it is updated: the writer stays stored
// once, at its new locators, and announcing them again changes nothing.
static bool tc_sedp_8_5_5_1_023(std::string& err) {
    Pairs pairs{};
    EndpointMatchTable t(on_match, on_unmatch, &pairs);
    add_local_reader(t);

    for (uint8_t i = 0; i < RTPS_MAX_REMOTE_LOCATOR_LISTS; ++i) {
        DiscoveredWriterData listed = writer_data(remote_writer(static_cast<Octet>(0x10u + i), 1u));
        listed.topicName.assign("rt/rosout");
        listed.unicastLocatorList[0] = make_udpv4_locator(0xC0A80170u + i, 7411u);
        listed.unicastLocatorCount = 1u;
        t.add_writer(listed);
    }

    CHECK(t.count("rt/rosout", true) == RTPS_MAX_REMOTE_LOCATOR_LISTS,
          "an unmatched writer holds every locator list");

    // Stored last, so forgetting any earlier record moves this one.
    const Guid e = remote_writer(0x30u, 1u);
    t.add_writer(writer_data(e));
    CHECK(pairs.times_matched(e) == 1u, "E is matched at its participant's defaults");

    DiscoveredWriterData relocated = writer_data(e);
    relocated.unicastLocatorList[0] = make_udpv4_locator(0xC0A801A0u, 7411u);
    relocated.unicastLocatorCount = 1u;
    t.add_writer(relocated);
    CHECK(pairs.times_unmatched(e) == 1u && pairs.times_matched(e) == 2u,
          "E's new locators rematch it");
    CHECK(t.count("rt/rosout", true) == RTPS_MAX_REMOTE_LOCATOR_LISTS - 1u,
          "one unmatched listed writer is freed for E's list");
    CHECK(t.count(kTopic, true) == 1u, "E is stored once");

    t.add_writer(relocated);
    CHECK(pairs.times_unmatched(e) == 1u && pairs.times_matched(e) == 2u,
          "E is stored at its new locators, so announcing them again changes nothing");

    t.remove_writer(e);
    CHECK(pairs.times_unmatched(e) == 2u && t.count(kTopic, true) == 0u,
          "forgetting E leaves no copy of it behind");
    return true;
}

// Each remote participant's endpoints share an origin, named by its handle.
// Origins taken across the table's blocks each keep their own participant:
// every writer is found again by its GUID and leaves with its participant
// alone, and an origin released mid-table is taken again by a new one.
static bool tc_sedp_8_5_5_1_024(std::string& err) {
    Pairs pairs{};
    EndpointMatchTable t(on_match, on_unmatch, &pairs);
    add_local_reader(t);

    constexpr uint32_t n = RTPS_MAX_REMOTE_ORIGINS < RTPS_MAX_DISCOVERED_WRITERS
                               ? RTPS_MAX_REMOTE_ORIGINS
                               : RTPS_MAX_DISCOVERED_WRITERS;
    std::vector<Octet> present{};
    for (Octet p = 1u; p <= n; ++p) {
        present.push_back(static_cast<Octet>(0x40u + p));
        t.add_writer(writer_data(remote_writer(present.back(), 1u)));
    }

    CHECK(pairs.matched.size() == n, "a writer per participant is matched, one origin each");

    const Octet first = present.front();
    const Octet middle = present[n / 2u];
    t.remove_participant(prefix(first));
    t.remove_participant(prefix(middle));
    CHECK(pairs.unmatched.size() == 2u && pairs.times_unmatched(remote_writer(first, 1u)) == 1u
              && pairs.times_unmatched(remote_writer(middle, 1u)) == 1u,
          "a participant leaving unmatches its own writer only");
    present.erase(std::remove(present.begin(), present.end(), middle), present.end());
    present.erase(present.begin());

    for (Octet p : present) {
        t.add_writer(writer_data(remote_writer(p, 1u)));
    }

    CHECK(pairs.matched.size() == n, "every other writer keeps its origin's prefix");

    for (Octet p : {Octet{0x70u}, Octet{0x71u}}) {
        t.add_writer(writer_data(remote_writer(p, 1u)));
        CHECK(pairs.times_matched(remote_writer(p, 1u)) == 1u,
              "a released origin takes a new participant");
        present.push_back(p);
    }

    for (Octet p : present) {
        const size_t before = pairs.unmatched.size();
        t.remove_participant(prefix(p));
        CHECK(
            pairs.unmatched.size() == before + 1u && pairs.unmatched.back() == remote_writer(p, 1u),
            "each participant's origin names it to the last");
    }

    CHECK(t.count(kTopic, true) == 0u, "no writer is left behind");
    return true;
}

static_assert(RTPS_MAX_REMOTE_ORIGINS >= RTPS_MAX_REMOTE_LOCATOR_LISTS
                  && RTPS_MAX_DISCOVERED_WRITERS >= RTPS_MAX_REMOTE_LOCATOR_LISTS,
              "TC-SEDP-8.5.5.1-025 needs an origin and a record per locator list");

// A writer that announces locators of its own keeps them in a locator list,
// named by its origin. Lists taken across the table's blocks each report
// their own writer's locators, survive repeated announcements unchanged, and
// are released with their writer, so a full set of new writers takes them
// all again.
static bool tc_sedp_8_5_5_1_025(std::string& err) {
    Pairs pairs{};
    EndpointMatchTable t(on_match, on_unmatch, &pairs);
    add_local_reader(t);

    auto announce = [&](Octet p, uint32_t ip) {
        DiscoveredWriterData wd = writer_data(remote_writer(p, 1u));
        wd.unicastLocatorList[0] = make_udpv4_locator(ip, 7411u);
        wd.unicastLocatorCount = 1u;
        t.add_writer(wd);
        return wd.unicastLocatorList[0];
    };

    for (uint32_t round = 0u; round < 2u; ++round) {
        const uint32_t base = round * 0x20u;
        std::vector<Locator> own{};
        for (uint8_t i = 0; i < RTPS_MAX_REMOTE_LOCATOR_LISTS; ++i) {
            own.push_back(announce(static_cast<Octet>(0x20u + base + i), 0xC0A80100u + base + i));
        }

        for (uint8_t i = 0; i < RTPS_MAX_REMOTE_LOCATOR_LISTS; ++i) {
            const Guid g = remote_writer(static_cast<Octet>(0x20u + base + i), 1u);
            CHECK(pairs.times_matched(g) == 1u && pairs.last_matched_at(g) == own[i],
                  "each writer is matched at its own locators");
            announce(static_cast<Octet>(0x20u + base + i), 0xC0A80100u + base + i);
            CHECK(pairs.times_matched(g) == 1u,
                  "announcing the same locators again changes nothing");
        }

        for (uint8_t i = 0; i < RTPS_MAX_REMOTE_LOCATOR_LISTS; ++i) {
            t.remove_writer(remote_writer(static_cast<Octet>(0x20u + base + i), 1u));
        }

        CHECK(t.count(kTopic, true) == 0u, "forgetting the writers releases every list");
    }

    return true;
}

void append_sedp_tests_8_5_5_1_remote_endpoint_table(std::vector<TestCase>& tests) {
    tests.push_back({"TC-SEDP-8.5.5.1-021",
                     "§8.5.5.1: remote writers forgotten from the middle of a full table leave "
                     "every other one stored and matched, and their room takes new writers.",
                     tc_sedp_8_5_5_1_021});
    tests.push_back({"TC-SEDP-8.5.5.1-022",
                     "§8.5.5.1: forgetting one participant's interleaved endpoints forgets each "
                     "once and keeps every other participant's endpoint stored and matched.",
                     tc_sedp_8_5_5_1_022});
    tests.push_back({"TC-SEDP-8.5.5.1-023",
                     "§8.5.4.2 / §8.5.5.1: an endpoint whose record moves while room is made for "
                     "its new locators is stored once, at those locators.",
                     tc_sedp_8_5_5_1_023});
    tests.push_back({"TC-SEDP-8.5.5.1-024",
                     "§8.5.5.1: origins taken across the table's blocks each keep their own "
                     "participant, and a released origin is taken again.",
                     tc_sedp_8_5_5_1_024});
    tests.push_back({"TC-SEDP-8.5.5.1-025",
                     "§8.5.4.2 / §8.5.5.1: locator lists taken across the table's blocks each "
                     "report their own writer's locators and are released with it.",
                     tc_sedp_8_5_5_1_025});
}

}  // namespace spec_test

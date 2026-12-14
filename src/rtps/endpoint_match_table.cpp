// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/endpoint_match_table.cpp
 * @brief EndpointMatchTable: local and remote endpoint records and matching
 *        (§8.5.5.1, OMG formal/2022-04-01).
 */

#include "endpoint_match_table.hpp"

#include "log.hpp"
#include "rosette/support/fnv1a.hpp"

namespace rosette::rtps {

const LocalSubnets EndpointMatchTable::kNoSubnets{};

uint32_t name_key(const char* name) noexcept
{
    if (name == nullptr) {
        return rosette::support::kFnv1a32OffsetBasis;
    }

    return rosette::support::fnv1a32(reinterpret_cast<const uint8_t*>(name), strlen(name));
}

// ------------------------------------------------------------
// Record lookup and storage
// ------------------------------------------------------------

EndpointMatchTable::LocalEndpoint* EndpointMatchTable::find(LocalEndpoint* table, uint32_t n,
                                                            const Guid& g) noexcept
{
    LocalEndpoint* free_slot = nullptr;
    for (uint32_t i = 0; i < n; ++i) {
        if (table[i].guid == g) return &table[i];
        if (!free_slot && !table[i].valid()) free_slot = &table[i];
    }
    return g == GUID_UNKNOWN ? free_slot : nullptr;
}

template <typename Table>
EndpointMatchTable::RemoteEndpoint* EndpointMatchTable::find_remote(Table& table,
                                                                    const Guid& g) noexcept {
    return table.find_if([&](const RemoteEndpoint& r) {
        return r.valid() && r.entityId == g.entityId && origins_.at(r.origin).prefix == g.prefix;
    });
}

template <typename Table>
const EndpointMatchTable::RemoteEndpoint* EndpointMatchTable::find_remote(
    const Table& table, const Guid& g) const noexcept {
    return table.find_if([&](const RemoteEndpoint& r) {
        return r.valid() && r.entityId == g.entityId && origins_.at(r.origin).prefix == g.prefix;
    });
}

EndpointMatchTable::LocalEndpoint* EndpointMatchTable::store_local(
    LocalEndpoint* table, uint32_t n, const LocalEndpoint& endpoint, const char* topic,
    const char* type, const char* user_data, bool& is_change) noexcept {
    LocalEndpoint* slot = find(table, n, endpoint.guid);
    const bool     stored = slot != nullptr;
    if (!stored) {
        slot = find(table, n, GUID_UNKNOWN);
    }

    if (slot == nullptr) {
        return nullptr;
    }

    is_change = !stored || !has_names(*slot, endpoint.topicKey, topic, endpoint.typeKey, type)
                || !has_user_data(*slot, user_data);
    if (!is_change) {
        const LocalEndpoint kept = *slot;
        *slot = endpoint;
        slot->topic = kept.topic;
        slot->type = kept.type;
        slot->userData = kept.userData;
        return slot;
    }

    const uint32_t reclaimed = stored ? reclaimable_bytes(*slot, topic, type, user_data) : 0u;
    if (names_cost(topic, type, user_data) > names_.free_bytes() + reclaimed) {
        return nullptr;
    }

    // The check above admits the update, so nothing below can be refused.
    // The old strings are released first, because a full arena has room for
    // the new ones only once they are gone; the record refers to nothing
    // meanwhile, so a string only it used is released, and a string another
    // record shares stays in the arena.
    const LocalEndpoint old = stored ? *slot : LocalEndpoint{};
    *slot = endpoint;
    slot->topic = Names::kNone;
    slot->type = Names::kNone;
    slot->userData = Names::kNone;
    release_names(old.topic, old.type, old.userData);
    slot->topic = names_.intern(topic);
    slot->type = names_.intern(type);
    slot->userData = user_data == nullptr ? Names::kNone : names_.intern(user_data);
    return slot;
}

uint32_t EndpointMatchTable::reclaimable_bytes(const LocalEndpoint& slot, const char* topic,
                                               const char* type,
                                               const char* user_data) const noexcept {
    const auto shared = [&](uint16_t at) {
        const auto refers = [&](const LocalEndpoint& l) {
            return &l != &slot && (l.topic == at || l.type == at || l.userData == at);
        };
        for (const LocalEndpoint& w : local_writers_) {
            if (refers(w)) {
                return true;
            }
        }

        for (const LocalEndpoint& r : local_readers_) {
            if (refers(r)) {
                return true;
            }
        }

        return false;
    };
    const auto reclaim = [&](uint16_t at) -> uint32_t {
        if (at == Names::kNone || strcmp(names_.str(at), topic) == 0
            || strcmp(names_.str(at), type) == 0
            || (user_data != nullptr && strcmp(names_.str(at), user_data) == 0) || shared(at)) {
            return 0u;
        }

        return Names::size_of(names_.str(at));
    };

    // The arena keeps one copy of each string, so equal offsets are one string.
    const uint32_t topic_bytes = reclaim(slot.topic);
    const uint32_t type_bytes = slot.type == slot.topic ? 0u : reclaim(slot.type);
    const uint32_t user_data_bytes =
        slot.userData == slot.topic || slot.userData == slot.type ? 0u : reclaim(slot.userData);
    return topic_bytes + type_bytes + user_data_bytes;
}

void EndpointMatchTable::clear_local(LocalEndpoint& l) noexcept {
    const LocalEndpoint old = l;
    l = LocalEndpoint{};
    release_names(old.topic, old.type, old.userData);
}

void EndpointMatchTable::release_names(uint16_t topic, uint16_t type, uint16_t user_data) noexcept {
    // Highest offset first: releasing a string lowers only the offsets above
    // it. kNone is the highest offset and is never released, so it sorts
    // first harmlessly.
    uint16_t at[3] = {topic, type, user_data};
    for (int i = 0; i < 2; ++i) {
        for (int j = i + 1; j < 3; ++j) {
            if (at[j] > at[i]) {
                const uint16_t t = at[i];
                at[i] = at[j];
                at[j] = t;
            }
        }
    }

    release_if_unused(at[0]);
    if (at[1] != at[0]) {
        release_if_unused(at[1]);
    }

    if (at[2] != at[1]) {
        release_if_unused(at[2]);
    }
}

void EndpointMatchTable::release_if_unused(uint16_t at) noexcept {
    if (at == Names::kNone) {
        return;
    }

    const auto refers = [at](const LocalEndpoint& l) {
        return l.topic == at || l.type == at || l.userData == at;
    };
    for (const LocalEndpoint& w : local_writers_) {
        if (refers(w)) {
            return;
        }
    }

    for (const LocalEndpoint& r : local_readers_) {
        if (refers(r)) {
            return;
        }
    }

    const uint16_t gone = names_.release(at);
    const auto     lower = [at, gone](uint16_t& offset) {
        if (offset != Names::kNone && offset > at) {
            offset = static_cast<uint16_t>(offset - gone);
        }
    };
    for (LocalEndpoint& w : local_writers_) {
        lower(w.topic);
        lower(w.type);
        lower(w.userData);
    }

    for (LocalEndpoint& r : local_readers_) {
        lower(r.topic);
        lower(r.type);
        lower(r.userData);
    }
}

bool EndpointMatchTable::has_room_for_local(const TopicName& topic, const TopicName& type,
                                            const char* user_data, bool is_writer) const noexcept {
    const LocalEndpoint* table = is_writer ? local_writers_ : local_readers_;
    const uint32_t       n = is_writer ? RTPS_MAX_LOCAL_WRITERS : RTPS_MAX_LOCAL_READERS;
    bool                 free_record = false;
    for (uint32_t i = 0; i < n; ++i) {
        free_record = free_record || !table[i].valid();
    }

    return free_record && names_cost(topic.str, type.str, user_data) <= names_.free_bytes();
}

bool EndpointMatchTable::origin_holds(const RemoteOrigin& o, const Locator* locators,
                                      uint8_t locator_count) const noexcept {
    if (o.list == kNoList) {
        return locator_count == 0u;
    }

    const RemoteLocatorList& l = lists_.at(o.list);
    if (l.count != locator_count) {
        return false;
    }

    for (uint8_t k = 0; k < locator_count; ++k) {
        if (l.locators[k] != locators[k]) {
            return false;
        }
    }

    return true;
}

EndpointMatchTable::ListIndex EndpointMatchTable::free_list() noexcept {
    const RemoteLocatorList* l = lists_.free_slot();
    return l != nullptr ? static_cast<ListIndex>(lists_.handle_of(*l)) : kNoList;
}

void EndpointMatchTable::release_origin(OriginIndex origin) noexcept {
    RemoteOrigin& o = origins_.at(origin);
    --o.users;
    if (o.users != 0u) {
        return;
    }

    if (o.list != kNoList) {
        lists_.release(lists_.at(o.list));
    }

    origins_.release(o);
}

void EndpointMatchTable::drop_participant_defaults(const GuidPrefix& prefix, const Locator* kept,
                                                   uint8_t& count) const noexcept {
    const Locator* defaults = nullptr;
    uint8_t default_count = 0u;
    if ((count == 0u) || (participant_defaults_ == nullptr)
        || !participant_defaults_(prefix, defaults, default_count, user_data_)) {
        return;
    }

    // A proxy sends to one locator, the preferred entry of its list, so an
    // endpoint whose preferred entry is its participant's is reached the
    // same way through the defaults. Comparing that entry, not the whole
    // list, also holds for a peer reactivated from its record, whose active
    // slot keeps only that default until its next SPDP announcement
    // restores the rest in place.
    const Locator* own = preferred_unicast_locator(kept, count);
    const Locator* shared = preferred_unicast_locator(defaults, default_count);
    if ((shared != nullptr) && (*own == *shared)) {
        count = 0u;
    }
}

EndpointMatchTable::OriginIndex EndpointMatchTable::find_origin(const GuidPrefix& prefix,
                                                                const Locator* locators,
                                                                uint8_t locator_count) noexcept {
    const RemoteOrigin* held = origins_.find_if([&](const RemoteOrigin& o) {
        return (o.prefix == prefix) && origin_holds(o, locators, locator_count);
    });
    const RemoteOrigin* found = held != nullptr ? held : origins_.free_slot();
    return found != nullptr ? static_cast<OriginIndex>(origins_.handle_of(*found)) : kNoOrigin;
}

void EndpointMatchTable::store_remote(RemoteEndpoint& slot, const Guid& guid, OriginIndex origin,
                                      const Locator* locators, uint8_t locator_count,
                                      uint32_t topic_key, uint32_t type_key,
                                      ReliabilityKind reliability, DurabilityKind durability,
                                      bool expects_inline_qos) noexcept {
    // An endpoint moving to another origin releases the one it named first,
    // so a locator list it was the last user of is free for the new origin.
    const OriginIndex previous = slot.origin;
    if (previous != origin) {
        if (previous != kNoOrigin) {
            release_origin(previous);
        }

        RemoteOrigin& o = origins_.at(origin);
        if (!o.alive) {
            origins_.claim(o);
            o.prefix = guid.prefix;
            o.list = locator_count > 0u ? free_list() : kNoList;
            if (o.list != kNoList) {
                RemoteLocatorList& l = lists_.claim(lists_.at(o.list));
                l.count = locator_count;
                for (uint8_t k = 0; k < locator_count; ++k) {
                    l.locators[k] = locators[k];
                }
            }
        }

        ++o.users;
    }

    slot.entityId = guid.entityId;
    slot.topicKey = topic_key;
    slot.typeKey = type_key;
    slot.origin = origin;
    slot.reliability = static_cast<uint8_t>(reliability);
    slot.durability = static_cast<uint8_t>(durability);
    slot.expectsInlineQos = expects_inline_qos;
}

template <typename Table>
void EndpointMatchTable::forget_remote(Table& table, RemoteEndpoint& r) noexcept {
    if (r.valid()) {
        release_origin(r.origin);
    }

    table.release(r);
}

// ------------------------------------------------------------
// Capacity: which remote records are kept when a table is full
// ------------------------------------------------------------

bool EndpointMatchTable::pairs_with_local(const TopicName& topic, uint32_t topic_key,
                                          const TopicName& type, uint32_t type_key,
                                          ReliabilityKind reliability, DurabilityKind durability,
                                          bool remote_is_writer) const noexcept {
    const LocalEndpoint* locals = remote_is_writer ? local_readers_ : local_writers_;
    const uint32_t       n = remote_is_writer ? RTPS_MAX_LOCAL_READERS : RTPS_MAX_LOCAL_WRITERS;
    for (uint32_t i = 0; i < n; ++i) {
        const LocalEndpoint& l = locals[i];
        if (!l.valid() || !has_names(l, topic_key, topic.str, type_key, type.str)) {
            continue;
        }

        const bool compatible =
            remote_is_writer
                ? qos_compatible(reliability, durability, l.reliability_kind(), l.durability_kind())
                : qos_compatible(l.reliability_kind(), l.durability_kind(), reliability,
                                 durability);
        if (compatible) {
            return true;
        }
    }

    return false;
}

bool EndpointMatchTable::in_match(const Guid& guid, bool is_writer) const noexcept
{
    for (uint32_t i = 0u; i < live_; ++i) {
        const MatchRecord& m = matches_[i];
        if ((is_writer ? m.writer_guid : m.reader_guid) == guid) {
            return true;
        }
    }

    return false;
}

template <typename Table>
EndpointMatchTable::RemoteEndpoint* EndpointMatchTable::displace_unmatched(
    Table& table, bool is_writer) noexcept {
    RemoteEndpoint* unmatched = table.find_if(
        [&](const RemoteEndpoint& r) { return r.valid() && !in_match(guid_of(r), is_writer); });
    if (unmatched == nullptr) {
        return nullptr;
    }

    // The caller stores the new record and reports the change, which also
    // covers the record forgotten. Forgetting one leaves room in an allocated
    // block, so the allocation cannot fail.
    forget_remote(table, *unmatched);
    return table.allocate();
}

EndpointMatchTable::OriginIndex EndpointMatchTable::evict_unmatched_origin(
    bool with_list) noexcept {
    bool matched[RTPS_MAX_REMOTE_ORIGINS] = {};
    remote_writers_.for_each([&](const RemoteEndpoint& w) {
        if (w.valid() && in_match(guid_of(w), /*is_writer=*/true)) {
            matched[w.origin] = true;
        }
    });
    remote_readers_.for_each([&](const RemoteEndpoint& r) {
        if (r.valid() && in_match(guid_of(r), /*is_writer=*/false)) {
            matched[r.origin] = true;
        }
    });

    const RemoteOrigin* unmatched = origins_.find_if([&](const RemoteOrigin& o) {
        return !matched[origins_.handle_of(o)] && !(with_list && (o.list == kNoList));
    });
    if (unmatched == nullptr) {
        return kNoOrigin;
    }

    // As in displace_unmatched(), the caller's store reports the change.
    // Forgetting the origin's last endpoint releases it, which leaves it free
    // at the same handle.
    const OriginIndex i = static_cast<OriginIndex>(origins_.handle_of(*unmatched));
    remote_writers_.for_each([&](RemoteEndpoint& w) {
        if (w.origin == i) {
            forget_remote(remote_writers_, w);
        }
    });
    remote_readers_.for_each([&](RemoteEndpoint& r) {
        if (r.origin == i) {
            forget_remote(remote_readers_, r);
        }
    });

    return i;
}

template <typename Table>
EndpointMatchTable::RemoteEndpoint* EndpointMatchTable::admit_remote(
    Table& table, bool is_writer, const Guid& guid, const Locator* locators, uint8_t locator_count,
    bool completes_match, OriginIndex& origin) noexcept {
    RemoteEndpoint* stored = find_remote(table, guid);

    // A free origin is usable only with a free list when the endpoint keeps
    // locators; the endpoint's own list counts as free when it is the last
    // user of the origin it leaves (store_remote() releases that one first).
    origin = find_origin(guid.prefix, locators, locator_count);
    const bool frees_own_list = (stored != nullptr) && (origins_.at(stored->origin).users == 1u)
                                && (origins_.at(stored->origin).list != kNoList);
    const bool list_missing = (origin != kNoOrigin) && !origins_.at(origin).alive
                              && (locator_count > 0u) && (free_list() == kNoList)
                              && !frees_own_list;
    if (!completes_match) {
        if ((origin == kNoOrigin) || list_missing) {
            return nullptr;
        }

        return stored != nullptr ? stored : table.allocate();
    }

    // Evicting an origin forgets records, which moves others in the table and
    // may forget the endpoint's own earlier record, so the origin is found
    // first and the record is looked up again after. Evicting one with a list
    // frees an origin and a list together.
    if ((origin == kNoOrigin) || list_missing) {
        origin = evict_unmatched_origin(/*with_list=*/locator_count > 0u);
    }

    if (origin == kNoOrigin) {
        return nullptr;
    }

    RemoteEndpoint* slot = find_remote(table, guid);
    if (slot == nullptr) {
        slot = table.allocate();
    }

    if (slot == nullptr) {
        slot = displace_unmatched(table, is_writer);
    }

    // Displacing a record can release the origin just found when that record
    // was its only user; store_remote() then claims it again, with the list
    // that release freed when it needs one.
    return slot;
}

// ------------------------------------------------------------
// Matching
// ------------------------------------------------------------

void EndpointMatchTable::add_writer(const DiscoveredWriterData& wd) noexcept
{
    if (!wd.is_valid()) return;
    if (!wd.topicName.fits() || !wd.typeName.fits()) {
        RTPS_LOG_W("match", "writer name longer than RTPS_MAX_TOPIC_NAME_LEN - 1, ignored");
        return;
    }

    if (graph_observer_) {
        graph_observer_->on_endpoint(graph_observer_->user, wd.writerGuid, wd.topicName.str,
                                     wd.typeName.str, true, wd.reliabilityKind, wd.durabilityKind);
    }

    const uint32_t topic_key = name_key(wd.topicName.str);
    const uint32_t type_key  = name_key(wd.typeName.str);

    if (is_local(wd.writerGuid)) {
        const LocalEndpoint record{wd.writerGuid,
                                   topic_key,
                                   type_key,
                                   Names::kNone,
                                   Names::kNone,
                                   Names::kNone,
                                   static_cast<uint8_t>(wd.reliabilityKind),
                                   LocalEndpoint::make_flags(wd.durabilityKind, false, false)};
        bool                is_change = false;
        LocalEndpoint* w = store_local(local_writers_, RTPS_MAX_LOCAL_WRITERS, record,
                                       wd.topicName.str, wd.typeName.str, wd.userData, is_change);
        if (!w) {
            RTPS_LOG_E("match",
                       "local writer topic=%s not recorded: writer table "
                       "(RTPS_MAX_LOCAL_WRITERS=%d) or name arena (RTPS_LOCAL_NAME_BYTES=%lu, "
                       "%lu used) full",
                       wd.topicName.str, RTPS_MAX_LOCAL_WRITERS,
                       static_cast<unsigned long>(RTPS_LOCAL_NAME_BYTES),
                       static_cast<unsigned long>(names_.used()));
            return;
        }
        if (is_change) changed();
        (void)report_writer_pairs(*w, /*stop_at_bind=*/false);
        return;
    }

    Locator kept[RTPS_MAX_REMOTE_ENDPOINT_LOCATORS];
    uint8_t kept_count = subnets_->select(kept, RTPS_MAX_REMOTE_ENDPOINT_LOCATORS,
                                          wd.unicastLocatorList, wd.unicastLocatorCount);
    drop_participant_defaults(wd.writerGuid.prefix, kept, kept_count);
    unmatch_if_relocated(remote_writers_, /*is_writer=*/true, wd.writerGuid, kept, kept_count);
    const bool completes_match =
        pairs_with_local(wd.topicName, topic_key, wd.typeName, type_key, wd.reliabilityKind,
                         wd.durabilityKind, /*remote_is_writer=*/true);
    OriginIndex origin = kNoOrigin;
    RemoteEndpoint* w =
        admit_remote(remote_writers_,
                     /*is_writer=*/true, wd.writerGuid, kept, kept_count, completes_match, origin);
    if (!w) {
        if (completes_match) {
            RTPS_LOG_W(
                "match",
                "no room for remote writer, topic=%s not matched: every "
                "stored writer (RTPS_MAX_DISCOVERED_WRITERS=%d) or origin "
                "(RTPS_MAX_REMOTE_ORIGINS=%d, RTPS_MAX_REMOTE_LOCATOR_LISTS=%d) is in a match",
                wd.topicName.str, RTPS_MAX_DISCOVERED_WRITERS, RTPS_MAX_REMOTE_ORIGINS,
                RTPS_MAX_REMOTE_LOCATOR_LISTS);
        } else {
            RTPS_LOG_D("match", "remote writer table full, topic=%s not kept", wd.topicName.str);
        }
        return;
    }
    const bool is_change = !w->valid() || w->topicKey != topic_key || w->typeKey != type_key;
    store_remote(*w, wd.writerGuid, origin, kept, kept_count, topic_key, type_key,
                 wd.reliabilityKind, wd.durabilityKind, false);
    if (is_change) changed();

    // A copy, so no pointer into the moving table is held across the
    // owner's on_match callbacks below.
    const MatchedEndpoint writer = matched(*w);
    for (const LocalEndpoint& r : local_readers_) {
        if (!r.valid() || !has_names(r, topic_key, wd.topicName.str, type_key, wd.typeName.str)) {
            continue;
        }

        if (!qos_compatible(wd.reliabilityKind, wd.durabilityKind, r.reliability_kind(),
                            r.durability_kind())) {
            continue;
        }

        report(writer, matched(r), topic_of(r));
    }
}

void EndpointMatchTable::add_reader(const DiscoveredReaderData& rd) noexcept
{
    if (!rd.is_valid()) return;
    if (!rd.topicName.fits() || !rd.typeName.fits()) {
        RTPS_LOG_W("match", "reader name longer than RTPS_MAX_TOPIC_NAME_LEN - 1, ignored");
        return;
    }

    if (graph_observer_) {
        graph_observer_->on_endpoint(graph_observer_->user, rd.readerGuid, rd.topicName.str,
                                     rd.typeName.str, false, rd.reliabilityKind, rd.durabilityKind);
    }

    const uint32_t topic_key = name_key(rd.topicName.str);
    const uint32_t type_key  = name_key(rd.typeName.str);

    if (is_local(rd.readerGuid)) {
        const LocalEndpoint record{rd.readerGuid,
                                   topic_key,
                                   type_key,
                                   Names::kNone,
                                   Names::kNone,
                                   Names::kNone,
                                   static_cast<uint8_t>(rd.reliabilityKind),
                                   LocalEndpoint::make_flags(rd.durabilityKind, rd.expectsInlineQos,
                                                             rd.ignoresLocalWriters)};
        bool                is_change = false;
        LocalEndpoint* r = store_local(local_readers_, RTPS_MAX_LOCAL_READERS, record,
                                       rd.topicName.str, rd.typeName.str, rd.userData, is_change);
        if (!r) {
            RTPS_LOG_E("match",
                       "local reader topic=%s not recorded: reader table "
                       "(RTPS_MAX_LOCAL_READERS=%d) or name arena (RTPS_LOCAL_NAME_BYTES=%lu, "
                       "%lu used) full",
                       rd.topicName.str, RTPS_MAX_LOCAL_READERS,
                       static_cast<unsigned long>(RTPS_LOCAL_NAME_BYTES),
                       static_cast<unsigned long>(names_.used()));
            return;
        }
        if (is_change) changed();
        (void)report_reader_pairs(*r, /*stop_at_bind=*/false);
        return;
    }

    Locator kept[RTPS_MAX_REMOTE_ENDPOINT_LOCATORS];
    uint8_t kept_count = subnets_->select(kept, RTPS_MAX_REMOTE_ENDPOINT_LOCATORS,
                                          rd.unicastLocatorList, rd.unicastLocatorCount);
    drop_participant_defaults(rd.readerGuid.prefix, kept, kept_count);
    unmatch_if_relocated(remote_readers_, /*is_writer=*/false, rd.readerGuid, kept, kept_count);
    const bool completes_match =
        pairs_with_local(rd.topicName, topic_key, rd.typeName, type_key, rd.reliabilityKind,
                         rd.durabilityKind, /*remote_is_writer=*/false);
    OriginIndex origin = kNoOrigin;
    RemoteEndpoint* r =
        admit_remote(remote_readers_,
                     /*is_writer=*/false, rd.readerGuid, kept, kept_count, completes_match, origin);
    if (!r) {
        if (completes_match) {
            RTPS_LOG_W(
                "match",
                "no room for remote reader, topic=%s not matched: every "
                "stored reader (RTPS_MAX_DISCOVERED_READERS=%d) or origin "
                "(RTPS_MAX_REMOTE_ORIGINS=%d, RTPS_MAX_REMOTE_LOCATOR_LISTS=%d) is in a match",
                rd.topicName.str, RTPS_MAX_DISCOVERED_READERS, RTPS_MAX_REMOTE_ORIGINS,
                RTPS_MAX_REMOTE_LOCATOR_LISTS);
        } else {
            RTPS_LOG_D("match", "remote reader table full, topic=%s not kept", rd.topicName.str);
        }
        return;
    }
    const bool is_change = !r->valid() || r->topicKey != topic_key || r->typeKey != type_key;
    store_remote(*r, rd.readerGuid, origin, kept, kept_count, topic_key, type_key,
                 rd.reliabilityKind, rd.durabilityKind, rd.expectsInlineQos);
    if (is_change) changed();

    // A copy, as in add_writer().
    const MatchedEndpoint reader = matched(*r);
    for (const LocalEndpoint& w : local_writers_) {
        if (!w.valid() || !has_names(w, topic_key, rd.topicName.str, type_key, rd.typeName.str)) {
            continue;
        }

        if (!qos_compatible(w.reliability_kind(), w.durability_kind(), rd.reliabilityKind,
                            rd.durabilityKind)) {
            continue;
        }

        report(matched(w), reader, topic_of(w));
    }
}

bool EndpointMatchTable::report(const MatchedEndpoint& writer, const MatchedEndpoint& reader,
                                const char* topic) noexcept {
    for (uint32_t i = 0u; i < live_; ++i) {
        const MatchRecord& m = matches_[i];
        if (m.writer_guid == writer.guid && m.reader_guid == reader.guid) {
            return false;
        }
    }

    // Without a free record the pair is not reported, so every reported
    // match has a matching unmatch.
    if (live_ == kMaxMatches) {
        RTPS_LOG_W("match", "match record table full (RTPS_MAX_MATCH_RECORDS=%lu)",
                   static_cast<unsigned long>(kMaxMatches));
        turned_away_ = true;
        return false;
    }

    // A proxy freed since the last rebind belongs to the oldest waiting pair
    // that can take it, not to a pair reported after it. MayMatch tells
    // before anything binds whether the pair would wait, so a pair turned
    // away at the waiting limit holds no proxy and needs no unmatch.
    const bool may_bind =
        oldest_bindable() == nullptr
        && (may_match_ == nullptr || may_match_(writer.guid, reader.guid, user_data_));
    if (!may_bind && waiting_count_ >= RTPS_MAX_WAITING_MATCHES) {
        RTPS_LOG_W("match", "waiting matches full (RTPS_MAX_WAITING_MATCHES=%lu): topic=%s",
                   static_cast<unsigned long>(RTPS_MAX_WAITING_MATCHES), topic);
        turned_away_ = true;
        return false;
    }

    if (next_ticket_ >= kRenumberTicketsAt) {
        renumber_waiting_tickets();
    }

    // The record is live before on_match runs, so the owner sees the pair as
    // matched from inside the callback.
    MatchRecord& record = matches_[live_++];
    record = MatchRecord{writer.guid, reader.guid, next_ticket_++, false};
    record.waiting = !may_bind || (on_match_ && !on_match_(writer, reader, topic, user_data_));
    if (record.waiting) {
        ++waiting_count_;
    }

    return !record.waiting;
}

bool EndpointMatchTable::report_writer_pairs(const LocalEndpoint& w, bool stop_at_bind) noexcept {
    const MatchedEndpoint writer = matched(w);
    for (const LocalEndpoint& r : local_readers_) {
        if (!r.valid() || r.ignores_local_writers() || !same_names(r, w)
            || !qos_compatible(w.reliability_kind(), w.durability_kind(), r.reliability_kind(),
                               r.durability_kind())) {
            continue;
        }

        const MatchedEndpoint reader = matched(r);
        if (report(writer, reader, topic_of(w)) && stop_at_bind) {
            return true;
        }
    }

    // find_if() stops at the first pair that binds, when asked to.
    const RemoteEndpoint* bound = remote_readers_.find_if([&](const RemoteEndpoint& r) {
        if (!r.valid() || r.topicKey != w.topicKey || r.typeKey != w.typeKey
            || !qos_compatible(w.reliability_kind(), w.durability_kind(), r.reliability_kind(),
                               r.durability_kind())) {
            return false;
        }

        return report(writer, matched(r), topic_of(w)) && stop_at_bind;
    });
    return bound != nullptr;
}

bool EndpointMatchTable::report_reader_pairs(const LocalEndpoint& r, bool stop_at_bind) noexcept {
    const MatchedEndpoint reader = matched(r);
    for (const LocalEndpoint& w : local_writers_) {
        if (!w.valid() || r.ignores_local_writers() || !same_names(w, r)
            || !qos_compatible(w.reliability_kind(), w.durability_kind(), r.reliability_kind(),
                               r.durability_kind())) {
            continue;
        }

        if (report(matched(w), reader, topic_of(r)) && stop_at_bind) {
            return true;
        }
    }

    // find_if() stops at the first pair that binds, when asked to.
    const RemoteEndpoint* bound = remote_writers_.find_if([&](const RemoteEndpoint& w) {
        if (!w.valid() || w.topicKey != r.topicKey || w.typeKey != r.typeKey
            || !qos_compatible(w.reliability_kind(), w.durability_kind(), r.reliability_kind(),
                               r.durability_kind())) {
            return false;
        }

        return report(matched(w), reader, topic_of(r)) && stop_at_bind;
    });
    return bound != nullptr;
}

void EndpointMatchTable::rescan_unrecorded() noexcept {
    // Reports below set turned_away_ again for every pair that still finds
    // no room.
    turned_away_ = false;
    bool bound = false;
    for (const LocalEndpoint& w : local_writers_) {
        if (!bound && w.valid()) {
            bound = report_writer_pairs(w, /*stop_at_bind=*/true);
        }
    }

    for (const LocalEndpoint& r : local_readers_) {
        if (!bound && r.valid()) {
            bound = report_reader_pairs(r, /*stop_at_bind=*/true);
        }
    }

    // A walk cut short by a bind may have left pairs it did not reach; it
    // stays due and resumes on the next call.
    if (bound) {
        turned_away_ = true;
    } else {
        room_freed_ = false;
    }
}

bool EndpointMatchTable::describe(const MatchRecord& m, MatchedEndpoint& writer,
                                  MatchedEndpoint& reader, const char*& topic) noexcept {
    topic = nullptr;
    if (is_local(m.writer_guid)) {
        const LocalEndpoint* w = find(local_writers_, RTPS_MAX_LOCAL_WRITERS, m.writer_guid);
        if (w == nullptr) {
            return false;
        }

        writer = matched(*w);
        topic = topic_of(*w);
    } else {
        const RemoteEndpoint* w = find_remote(remote_writers_, m.writer_guid);
        if (w == nullptr || !w->valid()) {
            return false;
        }

        writer = matched(*w);
    }

    if (is_local(m.reader_guid)) {
        const LocalEndpoint* r = find(local_readers_, RTPS_MAX_LOCAL_READERS, m.reader_guid);
        if (r == nullptr) {
            return false;
        }

        reader = matched(*r);
        topic = topic_of(*r);
    } else {
        const RemoteEndpoint* r = find_remote(remote_readers_, m.reader_guid);
        if (r == nullptr || !r->valid()) {
            return false;
        }

        reader = matched(*r);
    }

    return topic != nullptr;
}

void EndpointMatchTable::renumber_waiting_tickets() noexcept {
    // Visits the waiting records in ascending ticket order. A record's new
    // ticket (its rank) never exceeds its old one, so a record already
    // renumbered is never above `last_old` and is not visited twice.
    uint32_t rank = 0u;
    int32_t last_old = -1;
    while (rank < waiting_count_) {
        MatchRecord* next = nullptr;
        for (uint32_t i = 0u; i < live_; ++i) {
            MatchRecord& m = matches_[i];
            if (m.waiting && static_cast<int32_t>(m.ticket) > last_old
                && (next == nullptr || m.ticket < next->ticket)) {
                next = &m;
            }
        }

        if (next == nullptr) {
            break;
        }

        last_old = next->ticket;
        next->ticket = static_cast<uint16_t>(rank++);
    }

    next_ticket_ = static_cast<uint16_t>(rank);
}

EndpointMatchTable::MatchRecord* EndpointMatchTable::oldest_bindable() noexcept {
    if (may_match_ == nullptr || waiting_count_ == 0u) {
        return nullptr;
    }

    MatchRecord* oldest = nullptr;
    for (uint32_t i = 0u; i < live_; ++i) {
        MatchRecord& m = matches_[i];
        if (!m.waiting) {
            continue;
        }

        // Tickets never wrap (renumber_waiting_tickets()), so order is numeric.
        const bool older = oldest == nullptr || m.ticket < oldest->ticket;
        if (older && may_match_(m.writer_guid, m.reader_guid, user_data_)) {
            oldest = &m;
        }
    }

    return oldest;
}

bool EndpointMatchTable::has_waiting_reader(const Guid& writer_guid,
                                            const GuidPrefix& reader_prefix) const noexcept {
    if (waiting_count_ == 0u) {
        return false;
    }

    for (uint32_t i = 0u; i < live_; ++i) {
        const MatchRecord& m = matches_[i];
        if (m.waiting && m.writer_guid == writer_guid && m.reader_guid.prefix == reader_prefix) {
            return true;
        }
    }

    return false;
}

bool EndpointMatchTable::match_oldest_waiting() noexcept {
    MatchRecord* oldest = oldest_bindable();
    MatchedEndpoint writer{};
    MatchedEndpoint reader{};
    const char*     topic = nullptr;
    if (oldest == nullptr || on_match_ == nullptr || !describe(*oldest, writer, reader, topic)) {
        return false;
    }

    oldest->waiting = !on_match_(writer, reader, topic, user_data_);
    if (!oldest->waiting) {
        --waiting_count_;
        room_freed_ = true;
    }

    return !oldest->waiting;
}

// ------------------------------------------------------------
// Removal
// ------------------------------------------------------------

void EndpointMatchTable::drop_pair(uint32_t i) noexcept {
    const MatchRecord gone = matches_[i];
    matches_[i] = matches_[--live_];
    matches_[live_] = MatchRecord{};
    room_freed_ = true;
    if (gone.waiting) {
        --waiting_count_;
    }

    if (on_unmatch_) {
        on_unmatch_(gone.writer_guid, gone.reader_guid, user_data_);
    }
}

void EndpointMatchTable::dissolve(const Guid& guid, bool is_writer) noexcept
{
    uint32_t i = 0u;
    while (i < live_) {
        if ((is_writer ? matches_[i].writer_guid : matches_[i].reader_guid) == guid) {
            drop_pair(i);
        } else {
            ++i;
        }
    }
}

template <typename Table>
void EndpointMatchTable::unmatch_if_relocated(Table& table, bool is_writer, const Guid& guid,
                                              const Locator* locators, uint8_t count) noexcept {
    const RemoteEndpoint* stored = find_remote(table, guid);
    if (stored == nullptr) {
        return;
    }

    if (origin_holds(origins_.at(stored->origin), locators, count)) {
        return;
    }

    RTPS_LOG_I("match", "remote %s re-announced with new locators, matching it again",
               is_writer ? "writer" : "reader");
    dissolve(guid, is_writer);
}

void EndpointMatchTable::remove_endpoint(const Guid& guid, bool is_writer) noexcept
{
    if (guid == GUID_UNKNOWN) {
        return;
    }

    dissolve(guid, is_writer);

    LocalEndpoint* locals = is_writer ? local_writers_ : local_readers_;
    const uint32_t local_count = is_writer ? RTPS_MAX_LOCAL_WRITERS : RTPS_MAX_LOCAL_READERS;
    bool forgotten = false;
    if (LocalEndpoint* local = find(locals, local_count, guid)) {
        clear_local(*local);
        forgotten = true;
    }

    auto forget_in = [&](auto& remotes) {
        if (RemoteEndpoint* remote = find_remote(remotes, guid)) {
            forget_remote(remotes, *remote);
            forgotten = true;
        }
    };
    if (is_writer) {
        forget_in(remote_writers_);
    } else {
        forget_in(remote_readers_);
    }

    if (forgotten) {
        changed();
    }
}

void EndpointMatchTable::remove_writer(const Guid& writer_guid) noexcept
{
    if (graph_observer_) {
        graph_observer_->on_endpoint_gone(graph_observer_->user, writer_guid);
    }

    remove_endpoint(writer_guid, /*is_writer=*/true);
}

void EndpointMatchTable::remove_reader(const Guid& reader_guid) noexcept
{
    if (graph_observer_) {
        graph_observer_->on_endpoint_gone(graph_observer_->user, reader_guid);
    }

    remove_endpoint(reader_guid, /*is_writer=*/false);
}

bool EndpointMatchTable::has_match_with(const GuidPrefix& prefix,
                                        const Guid& except_local) const noexcept {
    for (uint32_t i = 0u; i < live_; ++i) {
        const MatchRecord& m = matches_[i];
        const bool         counts = m.writer_guid != except_local && m.reader_guid != except_local;
        if (counts && (m.writer_guid.prefix == prefix || m.reader_guid.prefix == prefix)) {
            return true;
        }
    }

    return false;
}

void EndpointMatchTable::remove_participant(const GuidPrefix& gone_prefix) noexcept
{
    if (graph_observer_) {
        graph_observer_->on_participant_gone(graph_observer_->user, gone_prefix);
    }

    release_participant(gone_prefix);
}

void EndpointMatchTable::release_participant(const GuidPrefix& prefix) noexcept {
    // Every pair has one local and one remote side, so a pair with the
    // participant's prefix on either side is one of its endpoints' pairs. One
    // pass over the pairs replaces a pass per endpoint: a parked peer often
    // has a dozen or more endpoints, and walking every pair for each of them
    // stalled the pump for milliseconds. The pairs go before the records, as
    // remove_endpoint() orders them, so on_unmatch still sees the records.
    uint32_t i = 0u;
    while (i < live_) {
        const MatchRecord& m = matches_[i];
        if (m.writer_guid.prefix == prefix || m.reader_guid.prefix == prefix) {
            drop_pair(i);
        } else {
            ++i;
        }
    }

    // The graph observer is left alone; the caller decides what it hears.
    // on_change fires once per forgotten endpoint, as remove_endpoint() does.
    remote_writers_.for_each([&](RemoteEndpoint& w) {
        if (w.valid() && origins_.at(w.origin).prefix == prefix) {
            forget_remote(remote_writers_, w);
            changed();
        }
    });
    remote_readers_.for_each([&](RemoteEndpoint& r) {
        if (r.valid() && origins_.at(r.origin).prefix == prefix) {
            forget_remote(remote_readers_, r);
            changed();
        }
    });
}

bool EndpointMatchTable::participant_refreshing(const GuidPrefix& prefix) noexcept {
    if (!tracks_refreshes()) {
        return false;
    }

    graph_observer_->on_participant_refreshing(graph_observer_->user, prefix);
    return true;
}

void EndpointMatchTable::participant_refreshed(const GuidPrefix& prefix) noexcept {
    if (graph_observer_ != nullptr && graph_observer_->on_participant_refreshed != nullptr) {
        graph_observer_->on_participant_refreshed(graph_observer_->user, prefix);
    }
}

// ------------------------------------------------------------
// Graph queries
// ------------------------------------------------------------

uint32_t EndpointMatchTable::count(const char* topic, bool writers) const noexcept
{
    if (!topic) return 0u;
    const LocalEndpoint* locals = writers ? local_writers_ : local_readers_;
    const uint32_t        n_local = writers ? RTPS_MAX_LOCAL_WRITERS : RTPS_MAX_LOCAL_READERS;
    const uint32_t topic_key = name_key(topic);
    uint32_t n = 0u;
    for (uint32_t i = 0; i < n_local; ++i) {
        if (locals[i].valid() && locals[i].topicKey == topic_key
            && strcmp(topic_of(locals[i]), topic) == 0) {
            ++n;
        }
    }

    auto count_in = [&](const auto& remotes) {
        remotes.for_each([&](const RemoteEndpoint& r) {
            if (r.valid() && r.topicKey == topic_key) {
                ++n;
            }
        });
    };
    if (writers) {
        count_in(remote_writers_);
    } else {
        count_in(remote_readers_);
    }

    return n;
}

[[gnu::cold]] bool EndpointMatchTable::local_writer_data(const Guid& guid,
                                                         DiscoveredWriterData& out) const noexcept {
    for (const LocalEndpoint& w : local_writers_) {
        if (!w.valid() || w.guid != guid) {
            continue;
        }

        out.writerGuid = w.guid;
        (void)out.topicName.assign(topic_of(w));
        (void)out.typeName.assign(type_of(w));
        out.reliabilityKind = w.reliability_kind();
        out.durabilityKind = w.durability_kind();
        out.userData = user_data_of(w);
        return true;
    }

    return false;
}

[[gnu::cold]] bool EndpointMatchTable::local_reader_data(const Guid& guid,
                                                         DiscoveredReaderData& out) const noexcept {
    for (const LocalEndpoint& r : local_readers_) {
        if (!r.valid() || r.guid != guid) {
            continue;
        }

        out.readerGuid = r.guid;
        (void)out.topicName.assign(topic_of(r));
        (void)out.typeName.assign(type_of(r));
        out.reliabilityKind = r.reliability_kind();
        out.durabilityKind = r.durability_kind();
        out.expectsInlineQos = r.expects_inline_qos();
        out.ignoresLocalWriters = r.ignores_local_writers();
        out.userData = user_data_of(r);
        return true;
    }

    return false;
}

}  // namespace rosette::rtps

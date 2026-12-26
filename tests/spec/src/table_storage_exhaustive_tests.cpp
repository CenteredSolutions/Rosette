// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file table_storage_exhaustive_tests.cpp
 * @brief Every short sequence of operations on SlottedTable and PackedTable, against a model.
 *
 * Runs each sequence of add, remove and remove-while-scanning up to
 * kDepth long on tables of kCapacity entries, in storage filled with 0xA5 so
 * an entry read before it is written shows. After each step the table must
 * hold exactly the model's entries, visit each once, hand out only entries reset to Entry{}, and,
 * for SlottedTable, keep every entry at the index it was given.
 */

#include "rosette/rtps/packed_table.hpp"
#include "rosette/rtps/slotted_table.hpp"

#include <cstdio>
#include <cstring>
#include <map>
#include <new>
#include <set>
#include <type_traits>
#include <utility>

namespace {

constexpr size_t kCapacity = 4;
constexpr int kDepth = 7;

struct Entry {
    int key = 0;
    bool alive = false;
};

/// Operation 0 adds; 1..kCapacity remove the nth live key; the rest
/// remove it from inside a scan.
constexpr int kOps = 1 + 2 * static_cast<int>(kCapacity);

template <typename Table>
bool matches_model(Table& table, const std::map<int, size_t>& model) {
    std::set<int> seen;
    size_t visits = 0;
    table.for_each([&](Entry& e) {
        seen.insert(e.key);
        ++visits;
    });

    bool same = table.size() == model.size() && table.full() == (model.size() == kCapacity)
                && visits == model.size() && seen.size() == model.size();
    for (const auto& entry : model) {
        const int key = entry.first;
        const Entry* found =
            std::as_const(table).find_if([&](const Entry& e) { return e.key == key; });
        same = same && found != nullptr && seen.count(key) == 1u;
        if constexpr (std::is_same_v<Table, rosette::rtps::SlottedTable<Entry, kCapacity>>) {
            same = same && table.index_of(*found) == entry.second && &table[entry.second] == found;
        }
    }

    return same;
}

template <typename Table>
bool apply(Table& table, std::map<int, size_t>& model, int op, int& next_key) {
    if (op == 0) {
        Entry* e = table.add();
        if ((e != nullptr) != (model.size() < kCapacity) || (e != nullptr && e->key != 0)) {
            return false;
        }

        if (e != nullptr) {
            e->key = ++next_key;
            size_t index = 0;
            if constexpr (std::is_same_v<Table, rosette::rtps::SlottedTable<Entry, kCapacity>>) {
                index = table.index_of(*e);
            }

            model.emplace(e->key, index);
        }

        return true;
    }

    const bool scanning = op > static_cast<int>(kCapacity);
    const size_t nth = static_cast<size_t>(op - 1) % kCapacity;
    if (nth >= model.size()) {
        return true;
    }

    const int key = std::next(model.begin(), static_cast<long>(nth))->first;
    std::multiset<int> visited;
    table.for_each([&](Entry& e) {
        visited.insert(e.key);
        if (scanning && e.key == key) {
            table.remove(e);
        }
    });
    if (!scanning) {
        const Entry* const named =
            std::as_const(table).find_if([&](const Entry& e) { return e.key == key; });
        if (named == nullptr) {
            return false;
        }

        table.remove(const_cast<Entry&>(*named));
    }

    bool each_once = visited.size() == model.size();
    for (const auto& item : model) {
        each_once = each_once && visited.count(item.first) == 1u;
    }

    model.erase(key);
    return each_once;
}

/// Runs every sequence of kDepth operations; the sequence is `code` in base kOps.
template <typename Table>
long failures() {
    long sequences = 1;
    for (int i = 0; i < kDepth; ++i) {
        sequences *= kOps;
    }

    long failed = 0;
    alignas(Table) unsigned char storage[sizeof(Table)];
    for (long code = 0; code < sequences; ++code) {
        std::memset(storage, 0xA5, sizeof(storage));
        Table& table = *new (storage) Table;
        std::map<int, size_t> model;
        int next_key = 0;
        bool good = true;
        long rest = code;
        for (int i = 0; good && i < kDepth; ++i, rest /= kOps) {
            good = apply(table, model, static_cast<int>(rest % kOps), next_key)
                   && matches_model(table, model);
        }

        failed += good ? 0 : 1;
    }

    return failed;
}

}  // namespace

int main() {
    const long stable = failures<rosette::rtps::SlottedTable<Entry, kCapacity>>();
    const long moving = failures<rosette::rtps::PackedTable<Entry, kCapacity>>();
    std::printf("SlottedTable: %ld sequences fail, PackedTable: %ld\n", stable, moving);
    return stable == 0 && moving == 0 ? 0 : 1;
}

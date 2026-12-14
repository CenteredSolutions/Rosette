// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file stable_table.hpp
 * @brief A table whose entries never move, sized from a static block up to a budget.
 *
 * The "fixed" table kind of docs/design/growable_pools.md: other structures
 * hold pointers to its entries, so an entry stays at its address from
 * allocate() to release(). Storage is GrowOnlyBlocks: a static first block
 * plus, when the budget exceeds it, heap blocks taken one at a time as the
 * table fills, never freed, so no pointer ever dangles. When entries may
 * move instead, MovingTable scans only its live entries.
 *
 * A released entry stays where it is with `alive` cleared, so a scan skips it
 * and a visitor may release the entry it is visiting. Each block's scan
 * indexes from the block's base pointer held in a local: at -Os on a
 * Cortex-M0+ that compiles a one-block table to the same loop as a plain
 * array, where a range-for costs two cycles more per slot.
 *
 * T has a `bool alive` member, which the table sets on allocate() and clears
 * on release().
 */

#include "grow_only_blocks.hpp"

#include <cstddef>

namespace rosette::rtps {

template <typename T, size_t kBlock, size_t kBudget>
class StableTable {
    // take_free() takes any free slot of an allocated block, so a partial
    // last block would hand out entries past the budget.
    static_assert(kBudget % kBlock == 0, "the budget is a whole number of blocks");

public:
    StableTable() noexcept = default;
    StableTable(const StableTable&) = delete;
    StableTable& operator=(const StableTable&) = delete;

    /**
     * @brief Takes a free entry, growing by one block when none is left.
     * @return The entry, reset to T{} with `alive` set; null when the table
     *   holds its budget or the heap refuses a block.
     */
    T* allocate() noexcept {
        T* slot = take_free();
        if (slot == nullptr && blocks_.grow()) {
            slot = take_free();
        }

        if (slot == nullptr) {
            return nullptr;
        }

        *slot = T{};
        slot->alive = true;
        return slot;
    }

    /// @brief Returns `entry`, which is live in this table, to the free slots.
    void release(T& entry) noexcept { entry.alive = false; }

    /// @brief Calls fn(T&) for each live entry; fn may release that entry.
    template <typename Fn>
    void for_each(Fn&& fn) noexcept {
        for_each_in(*this, fn);
    }

    /// @brief Calls fn(const T&) for each live entry.
    template <typename Fn>
    void for_each(Fn&& fn) const noexcept {
        for_each_in(*this, fn);
    }

    /// @brief The first live entry `pred` accepts, or null.
    template <typename Pred>
    T* find_if(Pred&& pred) noexcept {
        return find_if_in(*this, pred);
    }

    /// @brief The first live entry `pred` accepts, or null.
    template <typename Pred>
    const T* find_if(Pred&& pred) const noexcept {
        return find_if_in(*this, pred);
    }

private:
    GrowOnlyBlocks<T, kBlock, kBudget> blocks_;

    /// @brief for_each() for a const or mutable table.
    template <typename Self, typename Fn>
    static void for_each_in(Self& self, Fn& fn) noexcept {
        for (size_t b = 0; b < self.blocks_.used(); ++b) {
            auto* const entries = self.blocks_.entries(b);
            for (size_t s = 0; s < kBlock; ++s) {
                if (entries[s].alive) {
                    fn(entries[s]);
                }
            }
        }
    }

    /// @brief find_if() for a const or mutable table.
    template <typename Self, typename Pred>
    static auto* find_if_in(Self& self, Pred& pred) noexcept {
        decltype(self.blocks_.entries(0)) found = nullptr;
        for (size_t b = 0; b < self.blocks_.used() && found == nullptr; ++b) {
            auto* const entries = self.blocks_.entries(b);
            for (size_t s = 0; s < kBlock; ++s) {
                if (entries[s].alive && pred(entries[s])) {
                    found = &entries[s];
                    break;
                }
            }
        }

        return found;
    }

    T* take_free() noexcept {
        T* found = nullptr;
        for (size_t b = 0; b < blocks_.used() && found == nullptr; ++b) {
            T* const entries = blocks_.entries(b);
            for (size_t s = 0; s < kBlock; ++s) {
                if (!entries[s].alive) {
                    found = &entries[s];
                    break;
                }
            }
        }

        return found;
    }
};

}  // namespace rosette::rtps

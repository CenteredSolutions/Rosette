// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file moving_table.hpp
 * @brief A dense table whose entries move on release, sized from a static block up to a budget.
 *
 * The "moving" table kind of docs/design/growable_pools.md, for entries that
 * nothing points at across a release (callers find an entry again by key).
 * The live entries are always indices [0, size()):
 *
 * @verbatim
 *   allocate()         release(e)                       size()
 *   takes index n      copies entry n-1 into e's slot   n -> n-1
 *
 *   [ A | B | C | D ]  release(B)  ->  [ A | D | C ]
 * @endverbatim
 *
 * So the table needs no free list, a scan visits only live entries, and it
 * never holds a hole. Storage is GrowOnlyBlocks: a static first block, then
 * heap blocks taken as the table fills, never freed while the table lives.
 * allocate() stops at kBudget entries, so kBlock need not divide kBudget;
 * the last block is then partly unused.
 *
 * for_each() runs from the last entry down to the first, so its visitor may
 * release the entry it visits: the entry moved into that slot came from
 * above and was visited already. A visitor must not release any other entry.
 * find_if() runs upward and its predicate releases nothing.
 *
 * A pointer to an entry is valid until the next release.
 */

#include "grow_only_blocks.hpp"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rosette::rtps {

template <typename T, size_t kBlock, size_t kBudget>
class MovingTable {
    using Blocks = GrowOnlyBlocks<T, kBlock, kBudget>;

public:
    MovingTable() noexcept = default;
    MovingTable(const MovingTable&) = delete;
    MovingTable& operator=(const MovingTable&) = delete;

    /// @brief Live entries, which are indices [0, size()).
    size_t size() const noexcept { return count_; }

    /// @brief Live entry `i`, below size(). A loop that releases entry `i`
    /// visits `i` again, since the last entry has moved there.
    T& at(size_t i) noexcept {
        // With one block, a plain index, else a shift and a mask.
        if constexpr (Blocks::kGrows) {
            return blocks_.entries(i / kBlock)[i % kBlock];
        } else {
            return blocks_.entries(0)[i];
        }
    }

    /**
     * @brief Appends an entry, growing by one block when the top block is full.
     * @return The entry, reset to T{}; null when the table holds its budget or
     *   the heap refuses a block.
     */
    T* allocate() noexcept {
        if (count_ == kBudget) {
            return nullptr;
        }

        if ((count_ == blocks_.used() * kBlock) && !blocks_.grow()) {
            return nullptr;
        }

        T& entry = at(count_);
        entry = T{};
        ++count_;
        return &entry;
    }

    /// @brief Removes `entry`, which is live in this table, by moving the last entry into it.
    void release(T& entry) noexcept {
        T& last = at(count_ - 1u);
        if (&entry != &last) {
            entry = last;
        }

        --count_;
    }

    /// @brief Calls fn(T&) for each live entry, last first; fn may release that entry.
    template <typename Fn>
    void for_each(Fn&& fn) noexcept {
        for_each_in(*this, fn);
    }

    /// @brief Calls fn(const T&) for each live entry, last first.
    template <typename Fn>
    void for_each(Fn&& fn) const noexcept {
        for_each_in(*this, fn);
    }

    /// @brief The lowest live entry `pred` accepts, or null.
    template <typename Pred>
    T* find_if(Pred&& pred) noexcept {
        return find_if_in(*this, pred);
    }

    /// @brief The lowest live entry `pred` accepts, or null.
    template <typename Pred>
    const T* find_if(Pred&& pred) const noexcept {
        return find_if_in(*this, pred);
    }

private:
    Blocks blocks_;
    std::conditional_t<(kBudget > 0xFFFFu), uint32_t, uint16_t> count_ = 0u;

    /// @brief for_each() for a const or mutable table: block by block, top first.
    template <typename Self, typename Fn>
    static void for_each_in(Self& self, Fn& fn) noexcept {
        if constexpr (!Blocks::kGrows) {
            auto* const entries = self.blocks_.entries(0);
            for (size_t i = self.count_; i-- > 0u;) {
                fn(entries[i]);
            }
        } else {
            size_t end = self.count_;
            while (end > 0u) {
                const size_t b = (end - 1u) / kBlock;
                auto* const entries = self.blocks_.entries(b);
                for (size_t s = end - (b * kBlock); s-- > 0u;) {
                    fn(entries[s]);
                }

                end = b * kBlock;
            }
        }
    }

    /// @brief find_if() for a const or mutable table: block by block, bottom first.
    template <typename Self, typename Pred>
    static auto* find_if_in(Self& self, Pred& pred) noexcept {
        decltype(self.blocks_.entries(0)) found = nullptr;
        if constexpr (!Blocks::kGrows) {
            auto* const entries = self.blocks_.entries(0);
            for (size_t i = 0u; i < self.count_; ++i) {
                if (pred(entries[i])) {
                    found = &entries[i];
                    break;
                }
            }
        } else {
            for (size_t start = 0u; start < self.count_ && found == nullptr; start += kBlock) {
                auto* const entries = self.blocks_.entries(start / kBlock);
                const size_t n = (self.count_ - start) < kBlock ? (self.count_ - start) : kBlock;
                for (size_t s = 0u; s < n; ++s) {
                    if (pred(entries[s])) {
                        found = &entries[s];
                        break;
                    }
                }
            }
        }

        return found;
    }
};

}  // namespace rosette::rtps

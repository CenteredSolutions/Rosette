// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file stable_table.hpp
 * @brief A table whose entries never move, sized from a static block up to a budget.
 *
 * The "fixed" table kind of docs/design/growable_pools.md: other structures
 * hold pointers to its entries, so an entry stays at its address from
 * allocate() to release(). Storage is a static first block plus, when the
 * budget exceeds it, blocks taken from the heap one at a time as the table
 * fills. Blocks are never freed (grow-only), so no pointer ever dangles.
 *
 * With one block (kBudget == kBlock) the table is a plain array of exactly
 * kBudget entries: no rounding, no heap, no block decode.
 *
 * A released entry stays where it is with `alive` cleared, so a scan skips it
 * and a visitor may release the entry it is visiting. Each block's scan
 * indexes from the block's base pointer held in a local: at -Os on a
 * Cortex-M0+ that compiles a one-block table to the same loop as a plain
 * array, and a grown block to two cycles more per slot, where a range-for
 * costs two cycles more in both.
 *
 * T has a `bool alive` member, which the table sets on allocate() and clears
 * on release().
 */

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <type_traits>

namespace rosette::rtps {

template <typename T, size_t kBlock, size_t kBudget>
class StableTable {
    static_assert(kBlock > 0 && kBudget >= kBlock, "a table holds at least its static block");

    static constexpr size_t kMaxBlocks = (kBudget + kBlock - 1) / kBlock;
    static constexpr bool kGrows = kMaxBlocks > 1;

    // A block size that is a power of two lets a later handle decode be a
    // shift and a mask; a one-block table keeps its exact configured size.
    static_assert(!kGrows || (kBlock & (kBlock - 1)) == 0,
                  "a table that grows needs a power-of-two block size");

    // A partial last block would let take_free() hand out slots past the
    // budget.
    static_assert(kBudget % kBlock == 0, "the budget is a whole number of blocks");

    struct None {};

    struct Block {
        T entries[kBlock] = {};
    };

public:
    StableTable() noexcept {
        if constexpr (kGrows) {
            blocks_[0] = &first_;
        }
    }

    StableTable(const StableTable&) = delete;
    StableTable& operator=(const StableTable&) = delete;

    ~StableTable() {
        if constexpr (kGrows) {
            for (size_t b = 1; b < blocks_used(); ++b) {
                blocks_[b]->~Block();
                std::free(blocks_[b]);
            }
        }
    }

    /**
     * @brief Takes a free entry, growing by one block when none is left.
     * @return The entry, reset to T{} with `alive` set; null when the table
     *   holds its budget or the heap refuses a block.
     */
    T* allocate() noexcept {
        T* slot = take_free();
        if (slot == nullptr && grow()) {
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
    Block first_;
    [[no_unique_address]] std::conditional_t<kGrows, Block* [kMaxBlocks], None> blocks_ = {};
    [[no_unique_address]] std::conditional_t<kGrows, uint8_t, None> grown_ = {};

    size_t blocks_used() const noexcept {
        if constexpr (kGrows) {
            return 1u + grown_;
        } else {
            return 1u;
        }
    }

    Block& block(size_t b) noexcept {
        if constexpr (kGrows) {
            return *blocks_[b];
        } else {
            return first_;
        }
    }

    const Block& block(size_t b) const noexcept {
        if constexpr (kGrows) {
            return *blocks_[b];
        } else {
            return first_;
        }
    }

    /// @brief for_each() for a const or mutable table.
    template <typename Self, typename Fn>
    static void for_each_in(Self& self, Fn& fn) noexcept {
        for (size_t b = 0; b < self.blocks_used(); ++b) {
            auto* const entries = self.block(b).entries;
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
        decltype(&self.block(0).entries[0]) found = nullptr;
        for (size_t b = 0; b < self.blocks_used() && found == nullptr; ++b) {
            auto* const entries = self.block(b).entries;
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
        for (size_t b = 0; b < blocks_used() && found == nullptr; ++b) {
            T* const entries = block(b).entries;
            for (size_t s = 0; s < kBlock; ++s) {
                if (!entries[s].alive) {
                    found = &entries[s];
                    break;
                }
            }
        }

        return found;
    }

    /// @brief Adds one heap block, or reports that the table cannot grow.
    bool grow() noexcept {
        if constexpr (!kGrows) {
            return false;
        } else {
            if (blocks_used() == kMaxBlocks) {
                return false;
            }

            void* raw = std::malloc(sizeof(Block));
            if (raw == nullptr) {
                return false;
            }

            // The pointer is published only once the block is built, so a
            // reader under the owner's lock never sees a half-filled block.
            blocks_[blocks_used()] = new (raw) Block{};
            ++grown_;
            return true;
        }
    }
};

}  // namespace rosette::rtps

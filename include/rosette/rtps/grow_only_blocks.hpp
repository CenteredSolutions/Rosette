// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file grow_only_blocks.hpp
 * @brief Block storage for the growable tables: a static block, then heap blocks up to a budget.
 *
 * The storage under StableTable and MovingTable (docs/design/growable_pools.md).
 * Block 0 is a member array, so a table always holds its first block without
 * the heap. When the budget exceeds one block, grow() takes the next block
 * from the heap. Blocks are never freed while the table lives, so an entry's
 * storage never goes away under a pointer. When kBlock does not divide
 * kBudget, the last block is a whole block of which the table uses only the
 * entries up to its budget.
 *
 * With one block (kBudget == kBlock) the storage is a plain array of exactly
 * kBudget entries: no block pointers, no heap, no rounding.
 */

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <type_traits>

namespace rosette::rtps {

template <typename T, size_t kBlock, size_t kBudget>
class GrowOnlyBlocks {
    static_assert(kBlock > 0 && kBudget >= kBlock, "a table holds at least its static block");

public:
    static constexpr size_t kMaxBlocks = (kBudget + kBlock - 1u) / kBlock;
    static constexpr bool kGrows = kMaxBlocks > 1;

    // A power-of-two block makes an index decode a shift and a mask, which
    // the Cortex-M0+ (no divide instruction) needs; a one-block table keeps
    // its exact configured size.
    static_assert(!kGrows || (kBlock & (kBlock - 1)) == 0,
                  "a table that grows needs a power-of-two block size");

    GrowOnlyBlocks() noexcept {
        if constexpr (kGrows) {
            blocks_[0] = &first_;
        }
    }

    GrowOnlyBlocks(const GrowOnlyBlocks&) = delete;
    GrowOnlyBlocks& operator=(const GrowOnlyBlocks&) = delete;

    ~GrowOnlyBlocks() {
        if constexpr (kGrows) {
            for (size_t b = 1; b < used(); ++b) {
                blocks_[b]->~Block();
                std::free(blocks_[b]);
            }
        }
    }

    /// @brief Blocks allocated, the static one included.
    size_t used() const noexcept {
        if constexpr (kGrows) {
            return 1u + grown_;
        } else {
            return 1u;
        }
    }

    /// @brief The kBlock entries of block `b`, which is below used().
    T* entries(size_t b) noexcept {
        if constexpr (kGrows) {
            return blocks_[b]->entries;
        } else {
            return first_.entries;
        }
    }

    /// @brief The kBlock entries of block `b`, which is below used().
    const T* entries(size_t b) const noexcept {
        if constexpr (kGrows) {
            return blocks_[b]->entries;
        } else {
            return first_.entries;
        }
    }

    /**
     * @brief Adds one heap block of value-initialized entries.
     * @return False when the table holds its budget or the heap refuses the
     *   block; the storage is then unchanged.
     */
    bool grow() noexcept {
        if constexpr (!kGrows) {
            return false;
        } else {
            if (used() == kMaxBlocks) {
                return false;
            }

            void* raw = std::malloc(sizeof(Block));
            if (raw == nullptr) {
                return false;
            }

            // The pointer is published only once the block is built, so a
            // reader under the owner's lock never sees a half-filled block.
            blocks_[used()] = new (raw) Block{};
            ++grown_;
            return true;
        }
    }

private:
    // Two distinct empty types: [[no_unique_address]] members of one type
    // may not share an address, so a single type would cost a padded octet.
    struct NoBlocks {};

    struct NoCount {};

    struct Block {
        T entries[kBlock] = {};
    };

    Block first_;
    [[no_unique_address]] std::conditional_t<kGrows, Block* [kMaxBlocks], NoBlocks> blocks_ = {};
    [[no_unique_address]] std::conditional_t<kGrows, uint8_t, NoCount> grown_ = {};

    static_assert(!kGrows || kMaxBlocks <= 256, "grown_ counts at most 255 heap blocks");
};

}  // namespace rosette::rtps

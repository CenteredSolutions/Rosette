// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file slotted_table.hpp
 * @brief A table whose entries keep their slot, for entries other records refer to by index.
 *
 * An entry keeps its address and its index from add() to remove(). Removing
 * one leaves a hole, which a later add() fills:
 *
 * @verbatim
 *   [ A | B | C | D | . | . ]   remove(B)   [ A | _ | C | D | . | . ]
 *                     ^ end_                                  ^ end_
 *                               remove(D)   [ A | _ | C | . | . | . ]
 *                                                         ^ end_
 * @endverbatim
 *
 * `end_` is one past the highest live entry. A scan stops there, so it costs
 * the entries in use and not the capacity, and nothing at or past `end_` is
 * read, since it may never have been constructed (uninitialized_array.hpp).
 *
 * When nothing refers to an entry by index, PackedTable has no holes to scan.
 *
 * T has a `bool alive` member, which the table sets and clears.
 */

#include "table_index.hpp"
#include "uninitialized_array.hpp"

#include <cstddef>
#include <new>

namespace rosette::rtps {

template <typename T, size_t kCapacity>
class SlottedTable {
    static_assert(kCapacity <= kMaxTableCapacity, "an entry's index must fit in 16 bits");

public:
    /// @brief Live entries.
    size_t size() const noexcept { return size_; }

    /// @brief True when add() would return null.
    bool full() const noexcept { return size_ == kCapacity; }

    /// @brief Adds an entry, T{} with `alive` set, in the lowest free slot; null when full.
    T* add() noexcept {
        if (full()) {
            return nullptr;
        }

        size_t slot = end_;
        if (size_ < end_) {
            slot = 0u;
            while ((*this)[slot].alive) {
                ++slot;
            }
        } else {
            ++end_;
        }

        ++size_;
        T* const entry = new (&(*this)[slot]) T{};
        entry->alive = true;
        return entry;
    }

    /// @brief Removes `entry`, which is live in this table; every other entry stays put.
    void remove(T& entry) noexcept {
        entry.alive = false;
        --size_;
        while (end_ > 0u && !(*this)[end_ - 1u].alive) {
            --end_;
        }
    }

    /// @brief The live entry at `index`.
    T& operator[](size_t index) noexcept { return entries_.data()[index]; }

    /// @brief The live entry at `index`.
    const T& operator[](size_t index) const noexcept { return entries_.data()[index]; }

    /// @brief The index of `entry`, which is live in this table.
    TableIndex<kCapacity> index_of(const T& entry) const noexcept {
        return static_cast<TableIndex<kCapacity>>(&entry - entries_.data());
    }

    /// @brief Calls fn(T&) for each live entry, in index order; fn may remove any entry.
    template <typename Fn>
    void for_each(Fn&& fn) noexcept {
        for (size_t i = 0u; i < end_; ++i) {
            if ((*this)[i].alive) {
                fn((*this)[i]);
            }
        }
    }

    /// @brief Calls fn(const T&) for each live entry, in index order.
    template <typename Fn>
    void for_each(Fn&& fn) const noexcept {
        for (size_t i = 0u; i < end_; ++i) {
            if ((*this)[i].alive) {
                fn((*this)[i]);
            }
        }
    }

    /// @brief The lowest live entry `pred` accepts, or null.
    template <typename Pred>
    const T* find_if(Pred&& pred) const noexcept {
        for (size_t i = 0u; i < end_; ++i) {
            if ((*this)[i].alive && pred((*this)[i])) {
                return &(*this)[i];
            }
        }

        return nullptr;
    }

private:
    UninitializedArray<T, kCapacity> entries_;
    TableIndex<kCapacity> end_ = 0u;
    TableIndex<kCapacity> size_ = 0u;
};

}  // namespace rosette::rtps

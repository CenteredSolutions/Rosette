// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file packed_table.hpp
 * @brief A table without holes: removing an entry moves the last one into its place.
 *
 * For entries nothing refers to by index or address across a remove():
 * callers find an entry again by its key. The live entries are always indices
 * [0, size()), so a scan visits only them:
 *
 * @verbatim
 *   [ A | B | C | D | . | . ]   remove(B)   [ A | D | C | . | . | . ]
 *                     ^ size()                          ^ size()
 * @endverbatim
 *
 * Nothing at or past size() is read, since it may never have been constructed
 * (uninitialized_array.hpp). When other records hold an entry's index,
 * SlottedTable keeps it.
 */

#include "uninitialized_array.hpp"

#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

namespace rosette::rtps {

template <typename T, size_t kCapacity>
class PackedTable {
public:
    /// @brief Live entries, which are indices [0, size()).
    size_t size() const noexcept { return size_; }

    /// @brief True when add() would return null.
    bool full() const noexcept { return size_ == kCapacity; }

    /// @brief Adds an entry, T{}, after the last; null when full.
    T* add() noexcept { return full() ? nullptr : new (&(*this)[size_++]) T{}; }

    /// @brief Removes `entry`, which is live in this table, moving the last entry into its place.
    void remove(T& entry) noexcept {
        --size_;
        if (&entry != &(*this)[size_]) {
            entry = (*this)[size_];
        }
    }

    /// @brief The entry at `index`, below size(). A loop that removes it visits
    /// `index` again, since the last entry has moved there.
    T& operator[](size_t index) noexcept { return entries_.data()[index]; }

    /// @brief The entry at `index`, below size().
    const T& operator[](size_t index) const noexcept { return entries_.data()[index]; }

    /**
     * @brief Calls fn(T&) for each entry, last first.
     *
     * fn may remove the entry it is given, whose place then takes one already
     * visited, and no other.
     */
    template <typename Fn>
    void for_each(Fn&& fn) noexcept {
        for (size_t i = size_; i-- > 0u;) {
            fn((*this)[i]);
        }
    }

    /// @brief Calls fn(const T&) for each entry, last first.
    template <typename Fn>
    void for_each(Fn&& fn) const noexcept {
        for (size_t i = size_; i-- > 0u;) {
            fn((*this)[i]);
        }
    }

    /// @brief The lowest entry `pred` accepts, or null.
    template <typename Pred>
    T* find_if(Pred&& pred) noexcept {
        return const_cast<T*>(static_cast<const PackedTable*>(this)->find_if(pred));
    }

    /// @brief The lowest entry `pred` accepts, or null.
    template <typename Pred>
    const T* find_if(Pred&& pred) const noexcept {
        for (size_t i = 0u; i < size_; ++i) {
            if (pred((*this)[i])) {
                return &(*this)[i];
            }
        }

        return nullptr;
    }

private:
    UninitializedArray<T, kCapacity> entries_;
    std::conditional_t<(kCapacity > 0xFFFFu), uint32_t, uint16_t> size_ = 0u;
};

}  // namespace rosette::rtps

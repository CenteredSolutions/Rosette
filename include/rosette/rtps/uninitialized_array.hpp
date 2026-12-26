// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file uninitialized_array.hpp
 * @brief Room for a table's entries, none of them constructed.
 *
 * Every discovery table is one array of its capacity. A host's capacity is
 * far above a typical graph, and Linux gives a page of static storage memory
 * only when something first writes to it. This array writes nothing: the
 * table that owns it constructs an entry when it adds one, so a process's
 * memory follows its graph:
 *
 * @verbatim
 *   [ A | B | C | . | . | . | . . . . . . . . . . . . . ]
 *     written     never written: no memory behind whole pages of these
 * @endverbatim
 *
 * On a microcontroller the array is static storage in the linker map, as any
 * member array is.
 */

#include <cstddef>
#include <type_traits>

namespace rosette::rtps {

template <typename T, size_t kCapacity>
class UninitializedArray {
    static_assert(kCapacity > 0, "a table holds at least one entry");
    static_assert(std::is_trivially_destructible_v<T>, "entries are dropped, not destroyed");

public:
    // Not defaulted: `UninitializedArray{}` would then zero every octet.
    UninitializedArray() noexcept {}

    UninitializedArray(const UninitializedArray&) = delete;
    UninitializedArray& operator=(const UninitializedArray&) = delete;

    /// @brief The entries; construct one with placement new before reading it.
    T* data() noexcept { return static_cast<T*>(static_cast<void*>(bytes_)); }

    /// @brief The entries; only those already constructed may be read.
    const T* data() const noexcept {
        return static_cast<const T*>(static_cast<const void*>(bytes_));
    }

private:
    alignas(T) unsigned char bytes_[kCapacity * sizeof(T)];
};

}  // namespace rosette::rtps

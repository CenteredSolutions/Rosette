// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file table_index.hpp
 * @brief The integer that names an entry of a table, as narrow as the table's budget allows.
 *
 * Records hold these by the hundred (every remote endpoint names its origin),
 * so a firmware table of a few dozen entries spends one octet on each and only
 * a table that can hold hundreds, as a host's can, spends two:
 *
 * | Budget       | TableIndex | kNoTableIndex |
 * |--------------|------------|---------------|
 * | 1 - 254      | uint8_t    | 0xFF          |
 * | 255 - 65534  | uint16_t   | 0xFFFF        |
 */

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rosette::rtps {

/// Most entries a table may hold and still leave a 16-bit index free for "none".
constexpr size_t kMaxTableBudget = 65534u;

/// Holds every index and every count of a table of `kBudget` entries, and a
/// value above both, kNoTableIndex<kBudget>.
template <size_t kBudget>
using TableIndex = std::conditional_t<(kBudget < 0xFFu), uint8_t, uint16_t>;

/// The TableIndex that names no entry.
template <size_t kBudget>
constexpr TableIndex<kBudget> kNoTableIndex = static_cast<TableIndex<kBudget>>(0xFFFFu);

}  // namespace rosette::rtps

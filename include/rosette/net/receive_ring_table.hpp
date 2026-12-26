// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file rosette/net/receive_ring_table.hpp
 * @brief The board's socket receive memory, cut into rings of fixed sizes and lent to sockets.
 *
 * Each socket an lwIP build opens borrows one ring
 * (DatagramRing, datagram_ring.hpp) from this table for as long as it is
 * open. The sizes follow a layout fixed at build time, the way a WIZnet chip
 * divides its receive memory among its hardware sockets
 * (ports/net/wiznet/socket_provider.hpp), and sockets choose among them by
 * the same rule: a plain open() takes the smallest free ring, so whichever
 * protocol opens first does not take the ring a bulk socket needs, and
 * Socket::set_receive_buffer_size() trades it, before bind(), for the
 * smallest free ring that holds the request, or else the largest free one.
 *
 * The default layout is 8, 4, 4 and 4 KiB (ports/net/lwip/socket.cpp): the RTPS user socket
 * asks for a whole fragmented sample (RTPS_USER_SOCKET_RECEIVE_BUFFER, 4608
 * octets) and takes the 8 KiB ring, and the metatraffic socket (which asks
 * for 2 KiB) and the SPDP socket each take a 4 KiB ring. Discovery arrives
 * in bursts that grow with the participants on the network: Fast DDS sends
 * about three SPDP announcements at once on a one-host bench, and a 1 KiB
 * SPDP ring, the size of a W6100's smallest socket, drops the third. The
 * fourth ring serves the application's own socket; open() fails once every
 * ring is lent.
 *
 * The table holds no lock: the socket backend calls it under its own.
 */

#include <array>
#include <cstddef>
#include <cstdint>

namespace rosette::net {

/**
 * @brief Receive rings of `kRings` fixed sizes in one static block, each lent to one socket.
 *
 * @tparam kRings The number of rings in the layout.
 *
 * Verification:
 * - Correct means: claim() returns the smallest free ring of at least the
 *   requested size, or the largest free ring when none is that large, ties to
 *   the lower number, and kNone only when every nonzero ring is lent; a
 *   released ring can be claimed again; rings never overlap.
 * - Covered by: TC-NET-RING-003 (tests/host/receive_ring_test.cpp).
 *
 * References:
 * - ports/net/wiznet/socket_provider.hpp, WiznetSocketProvider::best_free_socket(),
 *   whose choice this mirrors.
 *
 * Example:
 * @code{.cpp}
 * ReceiveRingTable<3> table({8u, 2u, 1u});
 * const uint8_t ring = table.claim(0u, ReceiveRingTable<3>::kNone);  // the 1 KiB ring
 * const uint8_t bulk = table.claim(4608u, ring);                     // traded for 8 KiB
 * datagram_ring.attach(table.storage(bulk), table.size(bulk));
 * table.release(bulk);
 * @endcode
 * Full program: ports/net/lwip/socket.cpp.
 */
template <std::size_t kRings>
class ReceiveRingTable {
public:
    /// claim()'s answer when no ring is free.
    static constexpr uint8_t kNone = 0xFFu;

    static_assert(kRings >= 1u && kRings < kNone, "a ring number fits one octet");

    /**
     * @brief Lays the rings out back to back in `storage`.
     *
     * @param[in] layout_kib Each ring's size in KiB, in ring-number order; 0
     *   leaves a ring unused.
     * @param[in] storage    The block the rings share; at least
     *   total_bytes(layout_kib) octets, owned by the caller for the table's
     *   lifetime.
     */
    ReceiveRingTable(const std::array<uint16_t, kRings>& layout_kib, uint8_t* storage) noexcept {
        std::size_t offset = 0u;
        for (std::size_t i = 0u; i < kRings; ++i) {
            offset_[i] = offset;
            size_[i] = std::size_t{layout_kib[i]} * 1024u;
            offset += size_[i];
        }

        storage_ = storage;
    }

    /// @brief The octets a layout needs.
    static constexpr std::size_t total_bytes(const std::array<uint16_t, kRings>& layout_kib) {
        std::size_t total = 0u;
        for (const uint16_t kib : layout_kib) {
            total += std::size_t{kib} * 1024u;
        }

        return total;
    }

    /**
     * @brief Trades `held` (or nothing) for the free ring that best fits `bytes`.
     *
     * `held` counts as free, so it is kept when it is already the best fit.
     * The best fit is the smallest ring of at least `bytes`, or, when none is
     * that large, the largest; ties go to the lower number.
     *
     * @param[in] bytes Receive memory wanted, in octets; 0 asks for the smallest ring.
     * @param[in] held  The ring the caller holds, or kNone.
     * @return The ring now lent to the caller, or kNone when it holds none and
     *   every ring is lent.
     */
    uint8_t claim(std::size_t bytes, uint8_t held) noexcept {
        if (held != kNone) {
            lent_[held] = false;
        }

        uint8_t fit = kNone;
        uint8_t largest = kNone;
        for (uint8_t ring = 0u; ring < kRings; ++ring) {
            if (lent_[ring] || size_[ring] == 0u) {
                continue;
            }

            if (size_[ring] >= bytes && (fit == kNone || size_[ring] < size_[fit])) {
                fit = ring;
            }

            if (largest == kNone || size_[ring] > size_[largest]) {
                largest = ring;
            }
        }

        const uint8_t taken = fit != kNone ? fit : largest;
        if (taken != kNone) {
            lent_[taken] = true;
        }

        return taken;
    }

    /// @brief Returns ring `ring` to the table; kNone is ignored.
    void release(uint8_t ring) noexcept {
        if (ring != kNone) {
            lent_[ring] = false;
        }
    }

    /// @brief The memory of ring `ring`.
    uint8_t* storage(uint8_t ring) const noexcept { return storage_ + offset_[ring]; }

    /// @brief The size of ring `ring` in octets.
    std::size_t size(uint8_t ring) const noexcept { return size_[ring]; }

private:
    uint8_t* storage_ = nullptr;
    std::array<std::size_t, kRings> offset_{};
    std::array<std::size_t, kRings> size_{};
    std::array<bool, kRings> lent_{};
};

}  // namespace rosette::net

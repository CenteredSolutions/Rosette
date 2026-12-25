// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file rosette/net/datagram_ring.hpp
 * @brief A socket's receive memory: received datagrams packed back to back in a byte ring.
 *
 * An IP stack that queues a received datagram in the network buffer that
 * carried it holds a full-frame buffer (1536 octets on the MIMXRT1020-EVK)
 * for each, whatever its size, and a burst on one socket takes the buffers
 * that reception needs. A socket backend (ports/net/lwip/socket.cpp) instead
 * copies each datagram out of its network buffer as the stack delivers it,
 * into this ring, and frees the buffer at once.
 * A datagram then costs its own length plus a small record header, and one
 * that does not fit is dropped at its socket alone, as a WIZnet chip drops one
 * that does not fit the socket's receive memory.
 *
 * Record layout, written with wrap-around at any octet:
 *
 *     offset 0  uint16 payload length
 *            2  uint16 source port
 *            4  uint8  SocketDomain of the source
 *            5  uint8  source address octets that follow (4, or 16 + 4 scope id)
 *            6  uint16 reserved (zero)
 *            8  source address, then the payload
 *
 * Concurrency: one producer (whatever runs the IP stack) and one consumer (the task that
 * receives on the socket). The producer publishes `head_` after writing a
 * record and the consumer publishes `tail_` after reading one, each with
 * release order, and each reads the other's index with acquire order, so
 * neither needs a lock. Both indices count modulo twice the capacity, so a
 * full ring (difference = capacity) differs from an empty one (difference 0)
 * for any capacity, not only a power of two.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "rosette/net/socket.hpp"

namespace rosette::net {

/**
 * @brief A single-producer, single-consumer FIFO of datagrams over caller-owned storage.
 *
 * The storage is lent by ReceiveRingTable (receive_ring_table.hpp) while a socket holds it;
 * attach() and detach() run only while no producer or consumer is active on
 * the ring.
 *
 * Verification:
 * - Correct means: datagrams pop in push order with their payload and source
 *   address intact across every wrap point; a push that does not fit changes
 *   nothing and is counted as dropped; a pop into a short buffer returns the
 *   leading octets and discards the rest of that datagram; a concurrent
 *   producer and consumer never see a torn record.
 * - Covered by: TC-NET-RING-001, TC-NET-RING-002
 *   (tests/host/receive_ring_test.cpp).
 *
 * References:
 * - POSIX.1-2017 recvfrom(): a datagram longer than the buffer is truncated
 *   and its excess discarded.
 * - POSIX.1-2017 recvfrom(): a datagram longer than the buffer is truncated.
 *
 * Example:
 * @code{.cpp}
 * static uint8_t storage[2048];
 * DatagramRing ring;
 * ring.attach(storage, sizeof(storage));
 * ring.push(from, payload, payload_length);        // the IP stack
 * uint8_t buffer[1472];
 * SocketAddress source{};
 * const std::ptrdiff_t n = ring.pop(buffer, sizeof(buffer), &source);  // receiving task
 * @endcode
 * Full program: tests/host/receive_ring_test.cpp.
 */
class DatagramRing {
public:
    /// Octets a record spends before its payload for an IPv4 source.
    static constexpr std::size_t kIpv4RecordOverhead = 8u + 4u;
    /// Octets a record spends before its payload for an IPv6 source.
    static constexpr std::size_t kIpv6RecordOverhead = 8u + 16u + 4u;

    /**
     * @brief Lends the ring `bytes` octets at `storage` and empties it.
     *
     * @param[in] storage Receive memory; owned by the caller and unused
     *   elsewhere until detach().
     * @param[in] bytes   Its size in octets; 0 leaves the ring without memory.
     */
    void attach(uint8_t* storage, std::size_t bytes) noexcept {
        storage_ = storage;
        capacity_ = static_cast<uint32_t>(bytes);
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        dropped_ = 0u;
    }

    /// @brief Takes the memory back; the ring holds nothing afterwards.
    void detach() noexcept { attach(nullptr, 0u); }

    /// @brief The receive memory in octets, including record headers; 0 when detached.
    std::size_t capacity() const noexcept { return capacity_; }

    /// @brief Datagrams dropped because they did not fit; written by the producer.
    uint32_t dropped() const noexcept { return dropped_; }

    /// @brief Whether a datagram is waiting; called by the consumer.
    bool has_datagram() const noexcept {
        return head_.load(std::memory_order_acquire) != tail_.load(std::memory_order_relaxed);
    }

    /**
     * @brief Appends one datagram, or drops it when the free space cannot hold its record.
     *
     * Called only by the producer. The record is written in full before
     * `head_` moves, so the consumer never sees part of it.
     *
     * @param[in] from    The datagram's source address and port.
     * @param[in] payload The UDP payload; read only during the call.
     * @param[in] length  Payload octets, at most 65535.
     * @return True when the datagram was stored; false when it was dropped
     *   (the ring is detached, too full, or the datagram cannot fit at all).
     */
    bool push(const SocketAddress& from, const void* payload, std::size_t length) noexcept {
        const uint8_t address_bytes = from.is_ipv6() ? 20u : 4u;
        const std::size_t record = 8u + address_bytes + length;
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t used = distance(tail_.load(std::memory_order_acquire), head);
        if (length > 0xFFFFu || record > capacity_ - used) {
            ++dropped_;
            return false;
        }

        uint8_t header[8 + 20] = {};
        const uint16_t payload_length = static_cast<uint16_t>(length);
        std::memcpy(&header[0], &payload_length, sizeof(payload_length));
        std::memcpy(&header[2], &from.port, sizeof(from.port));
        header[4] = static_cast<uint8_t>(from.domain);
        header[5] = address_bytes;
        std::memcpy(&header[8], from.address.data(), from.is_ipv6() ? 16u : 4u);
        if (from.is_ipv6()) {
            std::memcpy(&header[24], &from.scope_id, sizeof(from.scope_id));
        }

        write(head, header, 8u + address_bytes);
        write(advance(head, 8u + address_bytes), payload, length);
        head_.store(advance(head, static_cast<uint32_t>(record)), std::memory_order_release);
        return true;
    }

    /**
     * @brief Removes the oldest datagram, copying up to `capacity` octets of its payload.
     *
     * Called only by the consumer. A payload longer than `capacity` is
     * truncated and the rest of it discarded, as recvfrom() does.
     *
     * @param[out] data     Receives the payload's leading octets.
     * @param[in]  capacity Size of `data` in octets.
     * @param[out] from     Receives the source address and port; may be null.
     * @return The octets copied into `data`, or -1 when the ring is empty.
     */
    std::ptrdiff_t pop(void* data, std::size_t capacity, SocketAddress* from) noexcept {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        if (head_.load(std::memory_order_acquire) == tail) {
            return -1;
        }

        uint8_t header[8 + 20] = {};
        read(tail, header, 8u);
        read(advance(tail, 8u), &header[8], header[5]);

        uint16_t length = 0u;
        std::memcpy(&length, &header[0], sizeof(length));
        if (from != nullptr) {
            *from = SocketAddress{};
            std::memcpy(&from->port, &header[2], sizeof(from->port));
            from->domain = static_cast<SocketDomain>(header[4]);
            std::memcpy(from->address.data(), &header[8], header[5] == 20u ? 16u : 4u);
            if (header[5] == 20u) {
                std::memcpy(&from->scope_id, &header[24], sizeof(from->scope_id));
            }
        }

        const std::size_t copied = length < capacity ? length : capacity;
        read(advance(tail, 8u + header[5]), data, copied);
        tail_.store(advance(tail, 8u + header[5] + length), std::memory_order_release);
        return static_cast<std::ptrdiff_t>(copied);
    }

private:
    /// @brief Index `at` moved forward by `octets`, modulo twice the capacity.
    uint32_t advance(uint32_t at, uint32_t octets) const noexcept {
        const uint32_t moved = at + octets;
        return moved >= 2u * capacity_ ? moved - 2u * capacity_ : moved;
    }

    /// @brief Octets from index `from` forward to index `to`.
    uint32_t distance(uint32_t from, uint32_t to) const noexcept {
        return to >= from ? to - from : to + 2u * capacity_ - from;
    }

    /// @brief Copies `length` octets into the ring at index `at`, wrapping once.
    void write(uint32_t at, const void* source, std::size_t length) noexcept {
        // An empty datagram may come with a null pointer, which memcpy() does not accept.
        if (length == 0u) {
            return;
        }

        const uint32_t offset = at % capacity_;
        const auto* bytes = static_cast<const uint8_t*>(source);
        const std::size_t first = length < capacity_ - offset ? length : capacity_ - offset;
        std::memcpy(&storage_[offset], bytes, first);
        std::memcpy(storage_, bytes + first, length - first);
    }

    /// @brief Copies `length` octets out of the ring at index `at`, wrapping once.
    void read(uint32_t at, void* destination, std::size_t length) const noexcept {
        // An empty datagram may come with a null pointer, which memcpy() does not accept.
        if (length == 0u) {
            return;
        }

        const uint32_t offset = at % capacity_;
        auto* bytes = static_cast<uint8_t*>(destination);
        const std::size_t first = length < capacity_ - offset ? length : capacity_ - offset;
        std::memcpy(bytes, &storage_[offset], first);
        std::memcpy(bytes + first, storage_, length - first);
    }

    uint8_t* storage_ = nullptr;
    uint32_t capacity_ = 0u;
    std::atomic<uint32_t> head_{0u};
    std::atomic<uint32_t> tail_{0u};
    uint32_t dropped_ = 0u;
};

}  // namespace rosette::net

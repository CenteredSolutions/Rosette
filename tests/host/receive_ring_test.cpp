// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file receive_ring_test.cpp
 * @brief The lwIP backend's socket receive memory: the datagram ring and the ring table.
 *
 * The IP stack copies each datagram for a socket into that socket's ring and
 * the receiving task reads it back (rosette/net/datagram_ring.hpp);
 * sockets borrow rings of fixed sizes from a table that chooses among them as
 * a WIZnet chip's socket provider does (receive_ring_table.hpp). Neither
 * header depends on lwIP, so both are checked here on the host.
 *
 * Test cases: TC-NET-RING-001 (order, contents, source addresses and
 * truncation across every wrap point of a ring whose size is not a power of
 * two), TC-NET-RING-002 (a datagram that does not fit is dropped and
 * counted, and a producer and consumer on separate threads never see a torn
 * record), TC-NET-RING-003 (smallest-first claim, best fit, largest
 * fallback, release, zero-size rings never lent).
 *
 * Build and run: `cmake -S tests/host -B build/tests-host && ctest --test-dir build/tests-host`.
 */

#include "test_util.hpp"

#include "rosette/net/datagram_ring.hpp"
#include "rosette/net/receive_ring_table.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

namespace {

using rosette::net::DatagramRing;
using rosette::net::make_socket_address_v4;
using rosette::net::ReceiveRingTable;
using rosette::net::SocketAddress;
using rosette::net::SocketDomain;

/// The payload octet at `index` of datagram `sequence`.
uint8_t pattern(uint32_t sequence, std::size_t index) {
    return static_cast<uint8_t>(sequence * 131u + index * 7u);
}

std::vector<uint8_t> payload_for(uint32_t sequence, std::size_t length) {
    std::vector<uint8_t> payload(length);
    for (std::size_t i = 0u; i < length; ++i) {
        payload[i] = pattern(sequence, i);
    }

    return payload;
}

bool payload_matches(const uint8_t* data, uint32_t sequence, std::size_t length) {
    for (std::size_t i = 0u; i < length; ++i) {
        if (data[i] != pattern(sequence, i)) {
            return false;
        }
    }

    return true;
}

SocketAddress ipv6_source(uint32_t sequence) {
    SocketAddress from{};
    from.domain = SocketDomain::ipv6;
    for (std::size_t i = 0u; i < from.address.size(); ++i) {
        from.address[i] = static_cast<uint8_t>(0xFE + sequence + i);
    }

    from.port = static_cast<uint16_t>(7400u + sequence);
    from.scope_id = 3u + sequence;
    return from;
}

// TC-NET-RING-001: one datagram at a time through a 1000-octet ring, with
// lengths chosen so the records start at every offset and wrap at every
// point inside the header, the address and the payload.
void check_order_and_wrap() {
    std::array<uint8_t, 1000> storage{};
    DatagramRing ring;
    ring.attach(storage.data(), storage.size());
    std::array<uint8_t, 600> out{};
    check(ring.pop(out.data(), out.size(), nullptr) == -1 && !ring.has_datagram(),
          "RING-001: an empty ring pops nothing");

    bool intact = true;
    for (uint32_t sequence = 0u; sequence < 3000u; ++sequence) {
        const std::size_t length = (sequence * 37u) % 500u;
        const bool v6 = sequence % 3u == 0u;
        const SocketAddress from =
            v6 ? ipv6_source(sequence % 50u)
               : make_socket_address_v4({10, 42, 0, static_cast<uint8_t>(sequence)},
                                        static_cast<uint16_t>(sequence));
        const std::vector<uint8_t> payload = payload_for(sequence, length);
        if (!ring.push(from, payload.data(), payload.size())) {
            intact = false;
            break;
        }

        SocketAddress source{};
        const std::ptrdiff_t copied = ring.pop(out.data(), out.size(), &source);
        intact = intact && copied == static_cast<std::ptrdiff_t>(length)
                 && payload_matches(out.data(), sequence, length) && source.domain == from.domain
                 && source.address == from.address && source.port == from.port
                 && source.scope_id == from.scope_id;
    }

    check(intact,
          "RING-001: 3000 datagrams of IPv4 and IPv6 sources come back intact through every "
          "wrap point");

    const std::vector<uint8_t> long_one = payload_for(7u, 400u);
    const std::vector<uint8_t> next_one = payload_for(8u, 20u);
    ring.push(make_socket_address_v4({10, 0, 0, 1}, 1u), long_one.data(), long_one.size());
    ring.push(make_socket_address_v4({10, 0, 0, 1}, 1u), next_one.data(), next_one.size());
    std::array<uint8_t, 100> short_buffer{};
    const std::ptrdiff_t truncated = ring.pop(short_buffer.data(), short_buffer.size(), nullptr);
    const std::ptrdiff_t following = ring.pop(out.data(), out.size(), nullptr);
    check(truncated == 100 && payload_matches(short_buffer.data(), 7u, 100u) && following == 20
              && payload_matches(out.data(), 8u, 20u),
          "RING-001: a short buffer gets the leading octets and the rest of that datagram is "
          "discarded");
}

// TC-NET-RING-002, single thread: the ring fills to exactly its capacity,
// a datagram that does not fit changes nothing, and space comes back on pop.
void check_drop_when_full() {
    std::array<uint8_t, 1024> storage{};
    DatagramRing ring;
    ring.attach(storage.data(), storage.size());
    const std::size_t payload_length = 256u - DatagramRing::kIpv4RecordOverhead;
    const std::vector<uint8_t> payload = payload_for(1u, payload_length);
    const SocketAddress from = make_socket_address_v4({192, 168, 1, 2}, 7410u);
    bool filled = true;
    for (int i = 0; i < 4; ++i) {
        filled = filled && ring.push(from, payload.data(), payload.size());
    }

    check(filled && !ring.push(from, payload.data(), 1u) && ring.dropped() == 1u,
          "RING-002: four 256-octet records fill a 1 KiB ring and a fifth datagram is dropped");

    std::array<uint8_t, 256> out{};
    ring.pop(out.data(), out.size(), nullptr);
    check(ring.push(from, payload.data(), payload.size()) && ring.dropped() == 1u,
          "RING-002: a pop makes room for exactly one more record");

    const std::vector<uint8_t> oversize = payload_for(2u, 1100u);
    DatagramRing empty;
    empty.attach(storage.data(), storage.size());
    check(!empty.push(from, oversize.data(), oversize.size()) && !empty.has_datagram(),
          "RING-002: a datagram larger than the whole ring is dropped");

    DatagramRing detached;
    check(!detached.push(from, payload.data(), 1u) && detached.capacity() == 0u,
          "RING-002: a ring without memory drops everything");
}

// TC-NET-RING-002, two threads: the producer pushes numbered datagrams as
// fast as it can, dropping when full; the consumer must see every stored one
// in order and intact.
void check_concurrent_producer_and_consumer() {
    std::array<uint8_t, 3000> storage{};
    DatagramRing ring;
    ring.attach(storage.data(), storage.size());
    constexpr uint32_t kDatagrams = 200000u;
    std::atomic<bool> done{false};
    std::atomic<uint32_t> stored{0u};

    std::thread producer([&] {
        for (uint32_t sequence = 0u; sequence < kDatagrams; ++sequence) {
            const std::size_t length = 4u + (sequence * 13u) % 300u;
            std::vector<uint8_t> payload = payload_for(sequence, length);
            std::memcpy(payload.data(), &sequence, sizeof(sequence));
            if (ring.push(make_socket_address_v4({10, 1, 2, 3}, 9u), payload.data(), length)) {
                stored.fetch_add(1u, std::memory_order_relaxed);
            }
        }

        done.store(true, std::memory_order_release);
    });

    uint32_t received = 0u;
    uint32_t last = 0u;
    bool ordered = true;
    bool intact = true;
    std::array<uint8_t, 400> out{};
    for (;;) {
        const bool finished = done.load(std::memory_order_acquire);
        const std::ptrdiff_t copied = ring.pop(out.data(), out.size(), nullptr);
        if (copied < 0) {
            if (finished) {
                break;
            }

            continue;
        }

        uint32_t sequence = 0u;
        std::memcpy(&sequence, out.data(), sizeof(sequence));
        ordered = ordered && (received == 0u || sequence > last);
        const std::size_t length = 4u + (sequence * 13u) % 300u;
        intact = intact && copied == static_cast<std::ptrdiff_t>(length)
                 && std::equal(out.begin() + 4, out.begin() + copied,
                               payload_for(sequence, length).begin() + 4);
        last = sequence;
        ++received;
    }

    producer.join();
    check(ordered && intact && received == stored.load() && received + ring.dropped() == kDatagrams,
          "RING-002: across threads, every stored datagram arrives once, in order and intact, and "
          "stored + dropped = sent");
}

// TC-NET-RING-003: the W6100-like default and a layout with a hole.
void check_table() {
    using Table = ReceiveRingTable<3>;
    std::array<uint8_t, Table::total_bytes({8u, 2u, 1u})> storage{};
    Table table({8u, 2u, 1u}, storage.data());

    const uint8_t spdp = table.claim(0u, Table::kNone);
    const uint8_t user = table.claim(0u, Table::kNone);
    const uint8_t user_sized = table.claim(4608u, user);
    const uint8_t meta = table.claim(0u, Table::kNone);
    const uint8_t meta_sized = table.claim(2048u, meta);
    check(spdp == 2u && user == 1u && user_sized == 0u && meta == 1u && meta_sized == 1u,
          "RING-003: plain claims take the smallest free ring; a request trades for the best fit "
          "and keeps a ring that already fits");
    check(table.claim(0u, Table::kNone) == Table::kNone,
          "RING-003: with every ring lent, a claim gets none");
    check(table.storage(0u) == storage.data() && table.storage(1u) == storage.data() + 8192
              && table.storage(2u) == storage.data() + 10240 && table.size(0u) == 8192u,
          "RING-003: rings lie back to back in layout order without overlap");

    table.release(user_sized);
    table.release(spdp);
    check(table.claim(65536u, Table::kNone) == 0u,
          "RING-003: a request no ring can hold gets the largest free ring");

    using Holey = ReceiveRingTable<4>;
    std::array<uint8_t, Holey::total_bytes({1u, 0u, 1u, 4u})> holey_storage{};
    Holey holey({1u, 0u, 1u, 4u}, holey_storage.data());
    const uint8_t a = holey.claim(0u, Holey::kNone);
    const uint8_t b = holey.claim(0u, Holey::kNone);
    const uint8_t c = holey.claim(0u, Holey::kNone);
    check(a == 0u && b == 2u && c == 3u && holey.claim(0u, Holey::kNone) == Holey::kNone,
          "RING-003: ties go to the lower number and a 0 KiB ring is never lent");
}

}  // namespace

int main() {
    check_order_and_wrap();
    check_drop_when_full();
    check_concurrent_producer_and_consumer();
    check_table();
    return test_summary();
}

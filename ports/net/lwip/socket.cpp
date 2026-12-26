// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ports/net/lwip/socket.cpp
 * @brief rosette::net::Socket over an lwIP udp_pcb and a borrowed receive ring; see socket.hpp.
 */

#include "ports/net/lwip/socket.hpp"

#include <array>
#include <cstring>
#include <iterator>
#include <new>

#include "lwip/igmp.h"
#include "lwip/mld6.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "ports/net/lwip/stack.hpp"
#include "rosette/net/datagram_ring.hpp"
#include "rosette/net/receive_ring_table.hpp"

namespace rosette::net::lwip {
namespace {

namespace pf = rosette::platform;

#if defined(ROSETTE_NET_RX_RINGS_KIB)
constexpr uint16_t kRingKib[] = {ROSETTE_NET_RX_RINGS_KIB};
#else
constexpr uint16_t kRingKib[] = {8u, 4u, 4u, 4u};
#endif

// Only the CPU touches the rings, so a board may place them in cached RAM away
// from its DMA memory.
#if defined(ROSETTE_NET_RX_RINGS_SECTION)
#  define ROSETTE_LWIP_RING_PLACEMENT __attribute__((section(ROSETTE_NET_RX_RINGS_SECTION)))
#else
#  define ROSETTE_LWIP_RING_PLACEMENT
#endif

constexpr std::size_t kRingCount = std::size(kRingKib);
using RingTable = ReceiveRingTable<kRingCount>;

constexpr std::array<uint16_t, kRingCount> ring_layout() {
    std::array<uint16_t, kRingCount> layout{};
    for (std::size_t i = 0u; i < kRingCount; ++i) {
        layout[i] = kRingKib[i];
    }

    return layout;
}

ROSETTE_LWIP_RING_PLACEMENT alignas(4) uint8_t g_ring_memory[RingTable::total_bytes(ring_layout())];
RingTable g_ring_table{ring_layout(), g_ring_memory};
std::array<DatagramRing, kRingCount> g_rings;

/// Datagrams dropped by rings since given back to the table.
uint32_t g_released_drops = 0u;

/// @brief Returns ring `ring` to the table, keeping its drop count; kNone is ignored.
void release_ring(uint8_t ring) noexcept {
    if (ring != RingTable::kNone) {
        g_released_drops += g_rings[ring].dropped();
        g_rings[ring].detach();
        g_ring_table.release(ring);
    }
}

/// @brief Trades ring `held` (or none) for the free ring that best fits `bytes`; kNone if none.
uint8_t claim_ring(std::size_t bytes, uint8_t held) noexcept {
    release_ring(held);
    const uint8_t taken = g_ring_table.claim(bytes, RingTable::kNone);
    if (taken != RingTable::kNone) {
        g_rings[taken].attach(g_ring_table.storage(taken), g_ring_table.size(taken));
    }

    return taken;
}

/// @brief An address in lwIP's form; all zeros of either family is lwIP's any-family address.
ip_addr_t to_lwip_address(SocketDomain domain, const std::array<uint8_t, 16>& bytes) noexcept {
    if (bytes == std::array<uint8_t, 16>{}) {
        return *IP_ANY_TYPE;
    }

    ip_addr_t out{};
    if (domain == SocketDomain::ipv6) {
        std::memcpy(ip_2_ip6(&out)->addr, bytes.data(), 16u);
        IP_SET_TYPE_VAL(out, IPADDR_TYPE_V6);
    } else {
        std::memcpy(&ip_2_ip4(&out)->addr, bytes.data(), 4u);
        IP_SET_TYPE_VAL(out, IPADDR_TYPE_V4);
    }

    return out;
}

SocketAddress from_lwip_address(const ip_addr_t& address, uint16_t port) noexcept {
    SocketAddress out{};
    out.port = port;
    if (IP_IS_V6_VAL(address)) {
        out.domain = SocketDomain::ipv6;
        std::memcpy(out.address.data(), ip_2_ip6(&address)->addr, 16u);
    } else {
        std::memcpy(out.address.data(), &ip_2_ip4(&address)->addr, 4u);
    }

    return out;
}

SocketError map_lwip_error(err_t error) noexcept {
    switch (error) {
        case ERR_OK:
            return SocketError::none;
        case ERR_MEM:
        case ERR_BUF:
            return SocketError::no_buffer_space;
        case ERR_RTE:
            return SocketError::network_down;
        case ERR_VAL:
        case ERR_ARG:
            return SocketError::invalid_argument;
        default:
            return SocketError::io;
    }
}

/// @brief udp_recv() callback: stores the datagram in the socket's ring and frees the frame.
void on_datagram(void* ring, udp_pcb*, pbuf* p, const ip_addr_t* from, u16_t port) {
    // A driver that chains small buffers needs the payload in one piece first.
    p = pbuf_coalesce(p, PBUF_RAW);
    if (p->next == nullptr) {
        (void)static_cast<DatagramRing*>(ring)->push(from_lwip_address(*from, port), p->payload,
                                                     p->len);
    }

    pbuf_free(p);
}

/// @brief Joins (or leaves) a group on the board's one interface.
err_t change_membership(const SocketMulticastMembership& membership, bool join) noexcept {
    const ip_addr_t group = to_lwip_address(membership.domain, membership.group);
    if (!ip_addr_ismulticast(&group)) {
        return ERR_VAL;
    }

    if (IP_IS_V6_VAL(group)) {
        return join ? mld6_joingroup_netif(netif_default, ip_2_ip6(&group))
                    : mld6_leavegroup_netif(netif_default, ip_2_ip6(&group));
    }

    return join ? igmp_joingroup_netif(netif_default, ip_2_ip4(&group))
                : igmp_leavegroup_netif(netif_default, ip_2_ip4(&group));
}

}  // namespace

/// @brief One udp_pcb with its receive ring and at most one multicast group.
class LwipDatagramSocket final : public Socket {
public:
    LwipDatagramSocket(udp_pcb* pcb, uint8_t ring) noexcept : pcb_(pcb), ring_(ring) {
        udp_recv(pcb_, &on_datagram, &g_rings[ring_]);
    }

    ~LwipDatagramSocket() override { close(); }

    bool is_open() const noexcept override { return pcb_ != nullptr; }

    int joinMulticastGroup(const SocketMulticastMembership& membership) noexcept override {
        if (!is_open()) {
            return fail(SocketError::closed);
        }

        if (joined_) {
            return membership_ == membership ? succeed() : fail(SocketError::no_buffer_space);
        }

        const err_t error = change_membership(membership, true);
        if (error != ERR_OK) {
            return fail(map_lwip_error(error));
        }

        membership_ = membership;
        joined_ = true;
        return succeed();
    }

    int leaveMulticastGroup(const SocketMulticastMembership& membership) noexcept override {
        if (!joined_ || !(membership_ == membership)) {
            return fail(SocketError::invalid_argument);
        }

        joined_ = false;
        const err_t error = change_membership(membership_, false);
        return error == ERR_OK ? succeed() : fail(map_lwip_error(error));
    }

    int bind(const SocketAddress& local) noexcept override {
        if (!is_open()) {
            return fail(SocketError::closed);
        }

        if (bound_) {
            return fail(SocketError::invalid_argument);
        }

        const ip_addr_t address = to_lwip_address(local.domain, local.address);
        const err_t error = udp_bind(pcb_, &address, local.port);
        bound_ = error == ERR_OK;
        return bound_ ? succeed() : fail(map_lwip_error(error));
    }

    int set_receive_timeout(uint32_t timeout_ms) noexcept override {
        receive_timeout_ms_ = timeout_ms;
        return is_open() ? succeed() : fail(SocketError::closed);
    }

    /// @brief Trades this socket's ring for the free one that best fits; before bind() only.
    int set_receive_buffer_size(std::size_t bytes) noexcept override {
        if (!is_open() || bound_) {
            (void)fail(is_open() ? SocketError::invalid_argument : SocketError::closed);
            return static_cast<int>(last_error_);
        }

        // The ring just released is free again, so the claim always finds one.
        ring_ = claim_ring(bytes, ring_);
        udp_recv(pcb_, &on_datagram, &g_rings[ring_]);
        return succeed();
    }

    std::size_t receive_buffer_size() const noexcept override {
        return is_open() ? g_rings[ring_].capacity() : 0u;
    }

    std::ptrdiff_t send_to(const void* data, std::size_t length,
                           const SocketAddress& remote) noexcept override {
        if (!is_open()) {
            return fail(SocketError::closed);
        }

        if (length > UINT16_MAX) {
            return fail(SocketError::invalid_argument);
        }

        // The pbuf borrows the caller's payload; lwIP copies it only if it must
        // hold the datagram for ARP or neighbor discovery.
        pbuf* const payload = pbuf_alloc(PBUF_RAW, static_cast<u16_t>(length), PBUF_REF);
        if (payload == nullptr) {
            return fail(SocketError::no_buffer_space);
        }

        payload->payload = const_cast<void*>(data);
        const ip_addr_t address = to_lwip_address(remote.domain, remote.address);
        const err_t error = udp_sendto(pcb_, payload, &address, remote.port);
        pbuf_free(payload);
        if (error != ERR_OK) {
            return fail(map_lwip_error(error));
        }

        last_error_ = SocketError::none;
        return static_cast<std::ptrdiff_t>(length);
    }

    /**
     * @brief The oldest datagram in the ring, waiting up to the receive timeout for one.
     *
     * Services lwIP first, so a reader working through a burst keeps emptying
     * the driver's receive ring between datagrams.
     */
    std::ptrdiff_t recv_from(void* data, std::size_t capacity,
                             SocketAddress* remote) noexcept override {
        if (!is_open()) {
            return fail(SocketError::closed);
        }

        (void)service();
        std::ptrdiff_t copied = g_rings[ring_].pop(data, capacity, remote);
        if (copied < 0 && receive_timeout_ms_ == 0u) {
            return fail(SocketError::would_block);
        }

        if (copied < 0) {
            wait_for_datagram();
            copied = g_rings[ring_].pop(data, capacity, remote);
        }

        if (copied < 0) {
            return fail(SocketError::timed_out);
        }

        last_error_ = SocketError::none;
        return copied;
    }

    void close() noexcept override {
        if (is_open()) {
            if (joined_) {
                (void)leaveMulticastGroup(membership_);
            }

            udp_remove(pcb_);
            pcb_ = nullptr;
            release_ring(ring_);
        }

        last_error_ = SocketError::none;
    }

    SocketError last_error() const noexcept override { return last_error_; }

    /// @brief Whether a datagram waits in the ring.
    bool has_datagram() const noexcept { return is_open() && g_rings[ring_].has_datagram(); }

private:
    int succeed() noexcept {
        last_error_ = SocketError::none;
        return 0;
    }

    int fail(SocketError error) noexcept {
        last_error_ = error;
        return -1;
    }

    /// @brief Runs lwIP until this socket has a datagram or its receive timeout passes.
    void wait_for_datagram() noexcept {
        static pf::Event arrived;
        const uint32_t start = pf::monotonic_ms();
        listen_with(arrived);
        while (!has_datagram()) {
            const uint32_t waited = pf::monotonic_ms() - start;
            if (receive_timeout_ms_ != pf::kWaitForever && waited >= receive_timeout_ms_) {
                return;
            }

            (void)wait_for_frame(arrived, receive_timeout_ms_ == pf::kWaitForever
                                              ? pf::kWaitForever
                                              : receive_timeout_ms_ - waited);
        }
    }

    udp_pcb* pcb_;
    uint8_t ring_;
    bool bound_ = false;
    bool joined_ = false;
    uint32_t receive_timeout_ms_ = 0u;
    SocketMulticastMembership membership_{};
    SocketError last_error_ = SocketError::none;
};

std::unique_ptr<Socket> LwipSocketProvider::open(SocketDomain, SocketType type,
                                                 SocketProtocol protocol) noexcept {
    if (!stack_started() || type != SocketType::datagram || protocol != SocketProtocol::udp) {
        return {};
    }

    const uint8_t ring = claim_ring(0u, RingTable::kNone);
    udp_pcb* const pcb = ring != RingTable::kNone ? udp_new_ip_type(IPADDR_TYPE_ANY) : nullptr;
    if (pcb == nullptr) {
        release_ring(ring);
        return {};
    }

    std::unique_ptr<Socket> socket(new (std::nothrow) LwipDatagramSocket(pcb, ring));
    if (!socket) {
        udp_remove(pcb);
        release_ring(ring);
    }

    return socket;
}

/**
 * @brief Sleeps between lwIP's timers until there is something for the caller to do.
 *
 * lwIP's timers run every 100 ms or so; they are handled here rather than
 * returning, so an idle caller is not woken for them.
 */
void LwipSocketProvider::wait_readable(Socket* const* sockets, std::size_t count, pf::Event& wake,
                                       uint32_t timeout_ms) noexcept {
    const auto any_readable = [sockets, count] {
        for (std::size_t i = 0u; i < count; ++i) {
            // Every socket this provider hands out is an LwipDatagramSocket.
            const auto* const socket = static_cast<const LwipDatagramSocket*>(sockets[i]);
            if (socket != nullptr && socket->has_datagram()) {
                return true;
            }
        }

        return false;
    };

    const uint32_t start = pf::monotonic_ms();
    listen_with(wake);
    while (!any_readable()) {
        const uint32_t waited = pf::monotonic_ms() - start;
        if (timeout_ms != pf::kWaitForever && waited >= timeout_ms) {
            return;
        }

        if (wait_for_frame(
                wake, timeout_ms == pf::kWaitForever ? pf::kWaitForever : timeout_ms - waited)) {
            return;
        }
    }
}

uint32_t receive_ring_drops() noexcept {
    uint32_t drops = g_released_drops;
    for (const DatagramRing& ring : g_rings) {
        drops += ring.dropped();
    }

    return drops;
}

}  // namespace rosette::net::lwip

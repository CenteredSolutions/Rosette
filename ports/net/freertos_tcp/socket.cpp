// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#include "ports/net/freertos_tcp/socket.hpp"

#include <array>
#include <atomic>
#include <cstring>
#include <iterator>
#include <new>

#include "ports/net/freertos_tcp/igmp.hpp"
#include "rosette/net/datagram_ring.hpp"
#include "rosette/net/receive_ring_table.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "FreeRTOS_IPv6.h"
#include "FreeRTOS_Sockets.h"
#include "semphr.h"
#include "task.h"
}

namespace rosette::net::freertos {

namespace {

// ── socket receive memory ──
//
// Each socket borrows a ring from the table while it is open (see
// receive_ring_table.hpp for the layout and the choice of ring). The IP task
// copies each datagram for the socket into its ring from
// on_udp_receive() and frees the network buffer at once.
//
// A ring's semaphores live with the ring, not with the socket, so a give
// that races a socket's close lands on memory that is never freed: at worst
// the ring's next borrower wakes once for nothing.

#if defined(ROSETTE_NET_RX_RINGS_KIB)
constexpr uint16_t kRingKib[] = {ROSETTE_NET_RX_RINGS_KIB};
#else
constexpr uint16_t kRingKib[] = {8u, 4u, 4u};
#endif

// Only the CPU touches the rings (the IP task writes them, the reader reads
// them), so a board may place them in cached RAM away from its DMA memory.
#if defined(ROSETTE_NET_RX_RINGS_SECTION)
#  define ROSETTE_RX_RING_PLACEMENT __attribute__((section(ROSETTE_NET_RX_RINGS_SECTION)))
#else
#  define ROSETTE_RX_RING_PLACEMENT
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

/// One ring with what the IP task signals when it stores a datagram there.
struct ReceiveRing {
    DatagramRing ring;
    /// Given per stored datagram; recv_from() with a timeout waits on it. Created on the ring's
    /// first claim and kept for good.
    SemaphoreHandle_t ready = nullptr;
    /// The semaphore of the event wait_readable() last pointed this ring at, or null.
    std::atomic<SemaphoreHandle_t> wake{nullptr};
};

ROSETTE_RX_RING_PLACEMENT alignas(4) uint8_t g_ring_memory[RingTable::total_bytes(ring_layout())];
RingTable g_ring_table{ring_layout(), g_ring_memory};
std::array<ReceiveRing, kRingCount> g_rings;

/// Datagrams dropped by rings since given back to the table.
uint32_t g_released_drops = 0u;

/// @brief Returns ring `ring` to the table, keeping its drop count; kNone is ignored.
void release_ring(uint8_t ring) noexcept {
    if (ring == RingTable::kNone) {
        return;
    }

    taskENTER_CRITICAL();
    g_released_drops += g_rings[ring].ring.dropped();
    g_rings[ring].ring.detach();
    g_ring_table.release(ring);
    taskEXIT_CRITICAL();
}

/**
 * @brief Trades the ring `held` (or none) for the free ring that best fits `bytes`.
 *
 * Runs in the task opening or sizing a socket; the table is guarded by a
 * critical section because claims are short and sockets open rarely.
 *
 * @param[in] bytes Receive memory wanted, in octets; 0 asks for the smallest ring.
 * @param[in] held  The ring the socket holds, or RingTable::kNone.
 * @return The ring the socket now holds, attached and empty, or
 *   RingTable::kNone when every ring is lent (or the ring's semaphore could
 *   not be created, which leaves the ring free).
 */
uint8_t claim_ring(std::size_t bytes, uint8_t held) noexcept {
    taskENTER_CRITICAL();
    if (held != RingTable::kNone) {
        g_released_drops += g_rings[held].ring.dropped();
        g_rings[held].ring.detach();
    }

    const uint8_t taken = g_ring_table.claim(bytes, held);
    if (taken != RingTable::kNone) {
        g_rings[taken].ring.attach(g_ring_table.storage(taken), g_ring_table.size(taken));
        g_rings[taken].wake.store(nullptr, std::memory_order_relaxed);
    }

    taskEXIT_CRITICAL();

    if (taken != RingTable::kNone && g_rings[taken].ready == nullptr) {
        g_rings[taken].ready = xSemaphoreCreateBinary();
    }

    if (taken != RingTable::kNone && g_rings[taken].ready == nullptr) {
        release_ring(taken);
        return RingTable::kNone;
    }

    return taken;
}

bool is_supported_request(SocketDomain domain, SocketType type, SocketProtocol protocol) noexcept {
    return ((domain == SocketDomain::ipv4) || (domain == SocketDomain::ipv6))
           && (type == SocketType::datagram) && (protocol == SocketProtocol::udp);
}

freertos_sockaddr to_freertos_address(const SocketAddress& address) noexcept {
    freertos_sockaddr out{};
    out.sin_len = static_cast<uint8_t>(sizeof(out));
    out.sin_family = static_cast<uint8_t>(address.domain == SocketDomain::ipv6 ? FREERTOS_AF_INET6
                                                                               : FREERTOS_AF_INET);
    out.sin_port = FreeRTOS_htons(address.port);
    out.sin_flowinfo = address.scope_id;

    if (address.domain == SocketDomain::ipv6) {
        std::memcpy(out.sin_address.xIP_IPv6.ucBytes, address.address.data(),
                    sizeof(out.sin_address.xIP_IPv6.ucBytes));
    } else {
        out.sin_address.ulIP_IPv4 = FreeRTOS_inet_addr_quick(
            address.address[0], address.address[1], address.address[2], address.address[3]);
    }

    return out;
}

SocketAddress from_freertos_address(const freertos_sockaddr& address) noexcept {
    if (address.sin_family == FREERTOS_AF_INET6) {
        std::array<uint8_t, 16> bytes{};
        std::memcpy(bytes.data(), address.sin_address.xIP_IPv6.ucBytes, bytes.size());
        return make_socket_address_v6(bytes, FreeRTOS_ntohs(address.sin_port),
                                      address.sin_flowinfo);
    }

    const uint32_t host_order = FreeRTOS_ntohl(address.sin_address.ulIP_IPv4);
    return make_socket_address_v4(
        {
            static_cast<uint8_t>((host_order >> 24) & 0xFFu),
            static_cast<uint8_t>((host_order >> 16) & 0xFFu),
            static_cast<uint8_t>((host_order >> 8) & 0xFFu),
            static_cast<uint8_t>(host_order & 0xFFu),
        },
        FreeRTOS_ntohs(address.sin_port));
}

SocketError map_freertos_error(BaseType_t result) noexcept {
    if (result >= 0) {
        return SocketError::none;
    }

    switch (result) {
#ifdef pdFREERTOS_ERRNO_EWOULDBLOCK
        case -pdFREERTOS_ERRNO_EWOULDBLOCK:
            return SocketError::would_block;
#endif
#ifdef pdFREERTOS_ERRNO_ETIMEDOUT
        case -pdFREERTOS_ERRNO_ETIMEDOUT:
            return SocketError::timed_out;
#endif
#ifdef pdFREERTOS_ERRNO_ENOSPC
        case -pdFREERTOS_ERRNO_ENOSPC:
            return SocketError::no_buffer_space;
#endif
#ifdef pdFREERTOS_ERRNO_ENETDOWN
        case -pdFREERTOS_ERRNO_ENETDOWN:
            return SocketError::network_down;
#endif
#ifdef pdFREERTOS_ERRNO_EINVAL
        case -pdFREERTOS_ERRNO_EINVAL:
            return SocketError::invalid_argument;
#endif
        default:
            return SocketError::io;
    }
}

/**
 * @brief FreeRTOS+TCP's receive handler for every socket that holds a ring: stores the datagram.
 *
 * The IP task calls it once it has matched a UDP datagram to the socket,
 * with the payload still in the network buffer. The handler copies the
 * payload and its source into the socket's ring and reports the datagram
 * consumed, so the stack frees the network buffer instead of queuing it. A
 * datagram the ring cannot hold is dropped and counted, as a WIZnet chip
 * drops one its socket's receive memory cannot hold. The socket's ID is the
 * ring (xSocketSetSocketID()); the ring is read and filled inside a critical
 * section, so a ring returned to the table by close() is never written.
 *
 * @param[in] socket The socket the stack matched the datagram to.
 * @param[in] data   The UDP payload, in the network buffer.
 * @param[in] length Payload octets.
 * @param[in] from   The source address and port.
 * @return 1 always: the datagram is consumed, stored or dropped.
 *
 * Verification:
 * - Correct means: no datagram for a ring-holding socket stays in a network
 *   buffer after the IP task delivers it, every stored datagram wakes its
 *   reader, and a datagram larger than the ring's free space is dropped.
 * - Covered by: TC-NET-FRT-RING-001 and TC-NET-FRT-RING-002 (the ring);
 *   examples/rclc_chatter on the MIMXRT1020-EVK (the netbuf report line).
 *
 * References: FreeRTOS+TCP FreeRTOS_UDP_IPv4.c xProcessReceivedUDPPacket_IPv4()
 * (a nonzero handler return keeps the packet off xWaitingPacketsList);
 * FreeRTOS_Sockets.h FOnUDPReceive_t.
 */
BaseType_t on_udp_receive(Socket_t socket, void* data, size_t length, const freertos_sockaddr* from,
                          const freertos_sockaddr*) {
    const SocketAddress source = from_freertos_address(*from);
    SemaphoreHandle_t ready = nullptr;
    SemaphoreHandle_t wake = nullptr;

    taskENTER_CRITICAL();
    auto* const owner = static_cast<ReceiveRing*>(pvSocketGetSocketID(socket));
    if (owner != nullptr && owner->ring.push(source, data, length)) {
        ready = owner->ready;
        wake = owner->wake.load(std::memory_order_relaxed);
    }

    taskEXIT_CRITICAL();

    if (ready != nullptr) {
        (void)xSemaphoreGive(ready);
    }

    if (wake != nullptr) {
        (void)xSemaphoreGive(wake);
    }

    return 1;
}

}  // namespace

/**
 * @brief A FreeRTOS+TCP UDP socket, receiving into a borrowed ring when one is free.
 *
 * With a ring, the IP task stores each datagram there (on_udp_receive()) and
 * recv_from() reads it back; without one, the socket uses FreeRTOS+TCP's own
 * queue of network buffers.
 */
class FreeRtosDatagramSocket final : public Socket {
public:
    explicit FreeRtosDatagramSocket(Socket_t handle) noexcept : handle_(handle) {
        attach_ring(claim_ring(0u, RingTable::kNone));
    }

    ~FreeRtosDatagramSocket() override {
        leave_all_multicast_groups();
        close();
    }

    bool is_open() const noexcept override { return handle_ != FREERTOS_INVALID_SOCKET; }

    int joinMulticastGroup(const SocketMulticastMembership& membership) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return -1;
        }

        if ((membership.domain != SocketDomain::ipv4)
            && (membership.domain != SocketDomain::ipv6)) {
            last_error_ = SocketError::not_supported;
            return -1;
        }

        if (multicast_joined_ && multicast_membership_ == membership) {
            last_error_ = SocketError::none;
            return 0;
        }

        if (multicast_joined_) {
            last_error_ = SocketError::no_buffer_space;
            return -1;
        }

        if (freertos_multicast_service().join_group(membership) != 0) {
            last_error_ = SocketError::io;
            return -1;
        }

        multicast_membership_ = membership;
        multicast_joined_ = true;
        last_error_ = SocketError::none;
        return 0;
    }

    int leaveMulticastGroup(const SocketMulticastMembership& membership) noexcept override {
        if (!multicast_joined_ || !(multicast_membership_ == membership)) {
            last_error_ = SocketError::invalid_argument;
            return -1;
        }

        if (freertos_multicast_service().leave_group(membership) != 0) {
            last_error_ = SocketError::io;
            return -1;
        }

        multicast_membership_ = {};
        multicast_joined_ = false;
        last_error_ = SocketError::none;
        return 0;
    }

    int bind(const SocketAddress& local) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return -1;
        }

        const freertos_sockaddr address = to_freertos_address(local);
        const BaseType_t rc = FreeRTOS_bind(handle_, &address, sizeof(address));
        last_error_ = map_freertos_error(rc);
        bound_ = bound_ || rc == 0;
        return rc == 0 ? 0 : -1;
    }

    /**
     * @brief Trades this socket's ring for the free ring that best fits `bytes`.
     *
     * The ring decides how large a burst the socket absorbs while its reader
     * is busy (receive_ring_table.hpp). Before bind() no datagram can arrive,
     * so the trade loses nothing.
     *
     * @param[in] bytes Receive memory wanted, in octets.
     * @return 0 with the socket on the best-fitting free ring, or on its own
     *   when it held none and none is free (receive_buffer_size() then reports
     *   0); SocketError::invalid_argument once bound; SocketError::closed
     *   after close().
     *
     * Verification:
     * - Correct means: the socket ends on the ring ReceiveRingTable::claim()
     *   picks, and the ring it held is free again unless it was that ring.
     * - Covered by: TC-NET-FRT-RING-003 (the choice); examples/rclc_chatter on
     *   the MIMXRT1020-EVK (the RTPS transport logs each grant).
     */
    int set_receive_buffer_size(std::size_t bytes) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return static_cast<int>(last_error_);
        }

        if (bound_) {
            last_error_ = SocketError::invalid_argument;
            return static_cast<int>(last_error_);
        }

        attach_ring(claim_ring(bytes, ring_));
        last_error_ = SocketError::none;
        return 0;
    }

    std::size_t receive_buffer_size() const noexcept override {
        return ring_ == RingTable::kNone ? 0u : g_rings[ring_].ring.capacity();
    }

    int set_receive_timeout(uint32_t timeout_ms) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return -1;
        }

        const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
        const BaseType_t rc = FreeRTOS_setsockopt(handle_, 0, FREERTOS_SO_RCVTIMEO, &timeout_ticks,
                                                  sizeof(timeout_ticks));
        last_error_ = map_freertos_error(rc);
        if (rc == 0) {
            receive_timeout_ = timeout_ticks;
        }

        return rc == 0 ? 0 : -1;
    }

    std::ptrdiff_t send_to(const void* data, std::size_t length,
                           const SocketAddress& remote) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return -1;
        }

        const freertos_sockaddr address = to_freertos_address(remote);
        const BaseType_t rc = FreeRTOS_sendto(handle_, data, length, 0, &address, sizeof(address));
        last_error_ = map_freertos_error(rc);
        return rc < 0 ? -1 : static_cast<std::ptrdiff_t>(rc);
    }

    std::ptrdiff_t recv_from(void* data, std::size_t capacity,
                             SocketAddress* remote) noexcept override {
        if (!is_open()) {
            last_error_ = SocketError::closed;
            return -1;
        }

        if (ring_ != RingTable::kNone) {
            return receive_from_ring(data, capacity, remote);
        }

        freertos_sockaddr from{};
        socklen_t from_length = sizeof(from);
        const BaseType_t rc = FreeRTOS_recvfrom(handle_, data, capacity, 0, &from, &from_length);
        last_error_ = map_freertos_error(rc);

        if (rc < 0) {
            return -1;
        }

        if (remote != nullptr) {
            *remote = from_freertos_address(from);
        }

        return static_cast<std::ptrdiff_t>(rc);
    }

    void close() noexcept override {
        leave_all_multicast_groups();

        if (handle_ != FREERTOS_INVALID_SOCKET) {
            // The handler stops writing the ring before the ring goes back to the table.
            taskENTER_CRITICAL();
            (void)xSocketSetSocketID(handle_, nullptr);
            taskEXIT_CRITICAL();
            FreeRTOS_closesocket(handle_);
            handle_ = FREERTOS_INVALID_SOCKET;
        }

        release_ring(ring_);
        ring_ = RingTable::kNone;
        bound_ = false;
        last_error_ = SocketError::none;
    }

    SocketError last_error() const noexcept override { return last_error_; }

    /**
     * @brief Makes FreeRTOS+TCP give @p semaphore whenever it queues a datagram for this socket.
     *
     * @param[in] semaphore A platform::Event's semaphore.
     * @return True when the socket was bound to another semaphore before (or
     *   none), so a datagram may already be waiting unannounced.
     */
    bool bind_wake_semaphore(SemaphoreHandle_t semaphore) noexcept {
        if (!is_open() || semaphore == wake_semaphore_) {
            return false;
        }

        if (ring_ != RingTable::kNone) {
            g_rings[ring_].wake.store(semaphore, std::memory_order_relaxed);
        } else {
            (void)FreeRTOS_setsockopt(handle_, 0, FREERTOS_SO_SET_SEMAPHORE, &semaphore,
                                      sizeof(semaphore));
        }

        wake_semaphore_ = semaphore;
        return true;
    }

    /// @brief Whether a datagram is queued, without taking it.
    bool has_datagram() noexcept {
        if (ring_ != RingTable::kNone) {
            return g_rings[ring_].ring.has_datagram();
        }

        uint8_t* data = nullptr;
        return is_open()
               && FreeRTOS_recvfrom(handle_, &data, 0u,
                                    FREERTOS_ZERO_COPY | FREERTOS_MSG_PEEK | FREERTOS_MSG_DONTWAIT,
                                    nullptr, nullptr)
                      > 0;
    }

private:
    /**
     * @brief Makes `ring` this socket's receive memory, or leaves it on the stack's queue.
     *
     * Points the stack's receive handler and the socket's ID at the ring, or
     * clears both when `ring` is kNone, so datagrams queue in network buffers
     * as on a stock FreeRTOS+TCP socket.
     */
    void attach_ring(uint8_t ring) noexcept {
        ring_ = ring;
        // A new ring has no wake semaphore yet; the next wait_readable() points it at one.
        wake_semaphore_ = nullptr;
        F_TCP_UDP_Handler_t handler{};
        handler.pxOnUDPReceive = ring == RingTable::kNone ? nullptr : &on_udp_receive;
        taskENTER_CRITICAL();
        (void)xSocketSetSocketID(handle_, ring == RingTable::kNone ? nullptr : &g_rings[ring]);
        taskEXIT_CRITICAL();
        (void)FreeRTOS_setsockopt(handle_, 0, FREERTOS_SO_UDP_RECV_HANDLER, &handler, 0u);
    }

    /**
     * @brief recv_from() for a socket with a ring: the oldest datagram, waiting up to the timeout.
     *
     * A zero timeout (set_receive_timeout(0)) polls. Otherwise the call waits
     * on the ring's ready semaphore, which the IP task gives per stored
     * datagram; a give left over from a datagram already read only repeats
     * the check.
     *
     * @return The octets copied (a longer datagram is truncated), or -1 with
     *   SocketError::would_block when none arrived in time, which is what
     *   FreeRTOS_recvfrom() reports.
     */
    std::ptrdiff_t receive_from_ring(void* data, std::size_t capacity,
                                     SocketAddress* remote) noexcept {
        ReceiveRing& owner = g_rings[ring_];
        const TickType_t start = xTaskGetTickCount();
        for (;;) {
            const std::ptrdiff_t copied = owner.ring.pop(data, capacity, remote);
            if (copied >= 0) {
                last_error_ = SocketError::none;
                return copied;
            }

            const TickType_t waited = xTaskGetTickCount() - start;
            if (receive_timeout_ == 0u || waited >= receive_timeout_) {
                last_error_ = SocketError::would_block;
                return -1;
            }

            const TickType_t remaining =
                receive_timeout_ == portMAX_DELAY ? portMAX_DELAY : receive_timeout_ - waited;
            (void)xSemaphoreTake(owner.ready, remaining);
        }
    }

    void leave_all_multicast_groups() noexcept {
        if (multicast_joined_) {
            (void)freertos_multicast_service().leave_group(multicast_membership_);
            multicast_membership_ = {};
            multicast_joined_ = false;
        }
    }

    Socket_t handle_ = FREERTOS_INVALID_SOCKET;
    /// The ring this socket borrowed, or RingTable::kNone for the stack's own queue.
    uint8_t ring_ = RingTable::kNone;
    bool bound_ = false;
    TickType_t receive_timeout_ = ipconfigSOCK_DEFAULT_RECEIVE_BLOCK_TIME;
    SemaphoreHandle_t wake_semaphore_ = nullptr;
    SocketMulticastMembership multicast_membership_{};
    bool multicast_joined_ = false;
    SocketError last_error_ = SocketError::none;
};

std::unique_ptr<Socket> FreeRtosSocketProvider::open(SocketDomain domain, SocketType type,
                                                     SocketProtocol protocol) noexcept {
    if (!is_supported_request(domain, type, protocol)) {
        return {};
    }

    const BaseType_t freertos_domain =
        (domain == SocketDomain::ipv6) ? FREERTOS_AF_INET6 : FREERTOS_AF_INET;
    const Socket_t handle =
        FreeRTOS_socket(freertos_domain, FREERTOS_SOCK_DGRAM, FREERTOS_IPPROTO_UDP);
    if (handle == FREERTOS_INVALID_SOCKET) {
        return {};
    }

    auto socket = std::unique_ptr<Socket>(new (std::nothrow) FreeRtosDatagramSocket(handle));
    if (!socket) {
        FreeRTOS_closesocket(handle);
    }

    return socket;
}

void FreeRtosSocketProvider::wait_readable(Socket* const* sockets, std::size_t count,
                                           rosette::platform::Event& wake,
                                           uint32_t timeout_ms) noexcept {
    bool pending = false;
    for (std::size_t i = 0u; i < count; ++i) {
        // Every socket this provider hands out is a FreeRtosDatagramSocket.
        auto* const socket = static_cast<FreeRtosDatagramSocket*>(sockets[i]);
        if (socket != nullptr && socket->bind_wake_semaphore(wake.native_handle())) {
            pending = pending || socket->has_datagram();
        }
    }

    if (!pending) {
        (void)wake.wait_for(timeout_ms);
    }
}

}  // namespace rosette::net::freertos

namespace rosette::net::freertos {

uint32_t receive_ring_drops() noexcept {
    taskENTER_CRITICAL();
    uint32_t drops = g_released_drops;
    for (const ReceiveRing& ring : g_rings) {
        drops += ring.ring.dropped();
    }

    taskEXIT_CRITICAL();
    return drops;
}

}  // namespace rosette::net::freertos

// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "rosette/net/socket.hpp"

namespace rosette::net::lwip {

/**
 * @brief UDP sockets on lwIP's raw API.
 *
 * Each open socket borrows a receive ring (rosette/net/
 * receive_ring_table.hpp, datagram_ring.hpp). lwIP hands a datagram to the
 * socket's callback while the frame is still in the network driver's buffer;
 * the callback copies it into the ring, and the driver has its buffer back at
 * once. Sending copies nothing: lwIP puts the headers in front of the
 * caller's payload and the driver takes both before send_to() returns.
 *
 * A socket carries IPv4 and IPv6 alike (dual_stack_sockets()). open() returns
 * null before the board network is up or when every ring or lwIP socket is in
 * use.
 *
 * Concurrency: one task makes every call, since lwIP runs inside them
 * (stack.hpp).
 */
class LwipSocketProvider final : public SocketProvider {
public:
    std::unique_ptr<Socket> open(SocketDomain domain = SocketDomain::ipv4,
                                 SocketType type = SocketType::datagram,
                                 SocketProtocol protocol = SocketProtocol::udp) noexcept override;

    /// @brief True: an lwIP socket bound to any address receives both families.
    bool dual_stack_sockets() const noexcept override { return true; }

    /// @brief Runs lwIP until a socket has a datagram, @p wake is signaled, or the timeout passes.
    void wait_readable(Socket* const* sockets, std::size_t count, rosette::platform::Event& wake,
                       uint32_t timeout_ms) noexcept override;
};

/// @brief Datagrams the sockets' receive rings have dropped since boot for want of room.
uint32_t receive_ring_drops() noexcept;

}  // namespace rosette::net::lwip

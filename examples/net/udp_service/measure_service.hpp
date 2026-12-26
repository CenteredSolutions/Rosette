// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#pragma once

/**
 * @file examples/net/udp_service/measure_service.hpp
 * @brief A UDP service whose answer takes 200 ms to prepare, and which never blocks for it.
 *
 * A client sends any datagram; the service takes ten samples 20 ms apart and
 * replies with their mean. A blocking version would be a loop around a sleep,
 * and nothing else on the board would run for those 200 ms. Here each wait is
 * a state, and poll() takes one step and returns:
 *
 *                  network ready,           a request
 *       ┌────────┐ socket opened  ┌──────┐ ─────────────────> ┌───────────┐
 *       │ closed │ ─────────────> │ idle │                    │ measuring │ ──┐ sample due:
 *       └────────┘                └──────┘ <───────────────── └───────────┘ <─┘ take it
 *            ^                       │       tenth sample:          │
 *            │                       │       reply with the mean    │
 *            └───────────────────────┴──────────────────────────────┘
 *                            the socket failed
 *
 * A request that arrives while it measures is answered `busy` at once.
 *
 * The owner's loop decides when poll() runs, so the same object serves a loop
 * of its own (main.cpp) and one it shares with ROS (examples/ros/rclc_udp_service).
 */

#include <array>
#include <cstdint>
#include <memory>

#include "rosette/net/socket.hpp"

/// Takes measurements for UDP clients, one at a time.
class MeasureService {
public:
    /// @param[in] port The UDP port to serve.
    explicit MeasureService(uint16_t port) : port_(port) {}

    /**
     * @brief Takes one step: opens the socket, answers one datagram, or takes one sample.
     *
     * @param[in] now_ms platform::monotonic_ms().
     */
    void poll(uint32_t now_ms);

    /// @brief The socket to list in wait_readable(); null while closed, which the wait skips.
    rosette::net::Socket* socket() const { return socket_.get(); }

    /// @brief How long the owner may sleep before the next poll() is due, a datagram aside.
    uint32_t idle_ms(uint32_t now_ms) const;

    /// @brief The mean of the last finished measurement, 0 before the first.
    int32_t last_mean() const { return last_mean_; }

private:
    enum class State : uint8_t { closed, idle, measuring };

    void open();
    void answer_one_request(uint32_t now_ms);
    void take_sample();

    uint16_t port_;
    State state_ = State::closed;
    std::unique_ptr<rosette::net::Socket> socket_;

    rosette::net::SocketAddress client_{};  ///< Who the running measurement is for.
    uint32_t sample_due_ms_ = 0u;
    int32_t samples_ = 0;
    int32_t sum_ = 0;
    int32_t last_mean_ = 0;
};

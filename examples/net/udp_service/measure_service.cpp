// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file examples/net/udp_service/measure_service.cpp
 * @brief The states of MeasureService; see measure_service.hpp.
 */

#include "measure_service.hpp"

#include <cstdio>

#include "rosette/net/board_network.hpp"

namespace {

namespace net = rosette::net;

constexpr uint32_t kSamplePeriodMs = 20u;
constexpr int32_t kSamplesPerMeasurement = 10;
/// Longest sleep between polls, which is how soon a closed service sees the network come up.
constexpr uint32_t kIdleMs = 100u;
/// Requests and replies are a few bytes, so the board's smallest receive buffer will do.
constexpr std::size_t kTextBytes = 32u;

/// @brief Stands for the sensor: a value between 990 and 1010.
int32_t read_sensor() {
    static int32_t step = 0;
    step = (step + 7) % 21;
    return 990 + step;
}

}  // namespace

void MeasureService::poll(uint32_t now_ms) {
    if (state_ == State::closed) {
        if (net::board_network_ready()) {
            open();
        }

        return;
    }

    answer_one_request(now_ms);
    if (state_ == State::measuring && static_cast<int32_t>(now_ms - sample_due_ms_) >= 0) {
        take_sample();
    }
}

uint32_t MeasureService::idle_ms(uint32_t now_ms) const {
    if (state_ != State::measuring) {
        return kIdleMs;
    }

    const int32_t left = static_cast<int32_t>(sample_due_ms_ - now_ms);
    return left > 0 ? static_cast<uint32_t>(left) : 0u;
}

/// @brief closed -> idle, once the board gives a socket and the port is free.
void MeasureService::open() {
    socket_ = net::board_socket_provider().open();
    if (!socket_) {
        return;
    }

    net::SocketAddress local{};
    local.port = port_;
    if (socket_->bind(local) != 0) {
        socket_.reset();
        return;
    }

    (void)socket_->set_receive_timeout(0u);  // recv_from() returns at once, data or not
    state_ = State::idle;
}

/// @brief idle -> measuring on a request; while measuring, a request is told `busy`.
void MeasureService::answer_one_request(uint32_t now_ms) {
    std::array<uint8_t, kTextBytes> request;
    net::SocketAddress from{};
    if (socket_->recv_from(request.data(), request.size(), &from) < 0) {
        if (socket_->last_error() != net::SocketError::would_block) {
            socket_.reset();
            state_ = State::closed;
        }

        return;
    }

    if (state_ == State::measuring) {
        (void)socket_->send_to("busy\n", 5u, from);
        return;
    }

    client_ = from;
    samples_ = 0;
    sum_ = 0;
    sample_due_ms_ = now_ms + kSamplePeriodMs;
    state_ = State::measuring;
}

/// @brief Takes the sample that is due; after the last one, replies: measuring -> idle.
void MeasureService::take_sample() {
    sum_ += read_sensor();
    ++samples_;
    sample_due_ms_ += kSamplePeriodMs;
    if (samples_ < kSamplesPerMeasurement) {
        return;
    }

    last_mean_ = sum_ / samples_;
    char reply[kTextBytes];
    const int length =
        std::snprintf(reply, sizeof(reply), "mean=%ld\n", static_cast<long>(last_mean_));
    (void)socket_->send_to(reply, static_cast<std::size_t>(length), client_);
    state_ = State::idle;
}

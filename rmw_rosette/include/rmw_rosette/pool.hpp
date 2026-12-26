// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rmw_rosette/pool.hpp
 * @brief Fixed-capacity, no-heap object pool for rmw entity handles.
 *
 * rmw's convention (see rmw_create_node/rmw_create_publisher/...) is to
 * allocate handles as needed and free them on rmw_destroy_*(). On a host
 * that's normally just `new`/`delete`. On an MCU with a bounded, small
 * number of nodes/publishers/subscriptions known at firmware-image build
 * time, heap allocation buys nothing but fragmentation risk — so every
 * rmw_rosette entity lives in one of these instead: a fixed array plus a
 * parallel "in use" flag, linear-scanned on acquire/release. This mirrors
 * the pattern rosette::rtps::RTPSParticipant itself already uses for its writer/
 * reader storage tables (see participant.hpp's writer_storage_/
 * writer_alive_).
 */

#pragma once

#include <cstddef>
#include <new>

#include "rosette/platform/platform.hpp"

namespace rmw_rosette {

template <typename T, std::size_t N>
class Pool {
public:
    Pool() noexcept = default;

    ~Pool() {
        for (std::size_t i = 0; i < N; ++i) {
            if (built_[i]) {
                slot(i).~T();
            }
        }
    }

    Pool(const Pool&) = delete;
    Pool& operator=(const Pool&) = delete;

    /**
     * @brief Claims one slot from the pool's fixed storage array.
     *
     * `rmw_create_*()` entry points across rmw_rosette call this in place
     * of `new` to hand back the backing storage for one entity handle.
     *
     * Scans `used_` linearly for the first free slot. Slot order is not
     * preserved across acquire/release cycles. A slot is built the first
     * time it is claimed, so on a host the slots a process never claims
     * take no memory.
     *
     * @return Pointer to a value-initialized `T`, or `nullptr` when all `N`
     *   slots are in use.
     */
    T* acquire() noexcept {
        rosette::platform::LockGuard guard(mutex_);
        for (std::size_t i = 0; i < N; ++i) {
            if (used_[i]) {
                continue;
            }

            if (!built_[i]) {
                new (storage_[i]) T{};
                built_[i] = true;
            }

            used_[i] = true;
            return &slot(i);
        }

        return nullptr;
    }

    /**
     * @brief Returns a previously acquired slot to the pool.
     *
     * Called from the matching `rmw_destroy_*()` entry point once an
     * entity's resources (writers, readers, etc.) have already been torn
     * down.
     *
     * Scans the slots linearly for the one at `obj`'s address, resets it to
     * `T{}`, so a handle used after its destruction reads as empty, and
     * marks it free.
     *
     * @param[in] obj Pointer previously returned by `acquire()` on this
     *   same pool, not already released.
     */
    void release(T* obj) noexcept {
        rosette::platform::LockGuard guard(mutex_);
        for (std::size_t i = 0; i < N; ++i) {
            if (&slot(i) == obj) {
                // Rebuilt in place: some entities (the context, with its
                // participant and receive buffer) are far larger than a
                // stack frame should hold.
                obj->~T();
                new (storage_[i]) T{};
                used_[i] = false;
                return;
            }
        }
    }

    /// @return The fixed slot count `N` this pool was instantiated with.
    static constexpr std::size_t capacity() noexcept { return N; }

private:
    T& slot(std::size_t i) noexcept { return *static_cast<T*>(static_cast<void*>(storage_[i])); }

    alignas(T) unsigned char storage_[N][sizeof(T)];
    bool built_[N] = {};  ///< Slots that hold a T.
    bool used_[N] = {};
    /// Serializes acquire()/release() across threads and cores; entity
    /// creation and destruction may happen on any thread, even after the
    /// owning context's participant is gone.
    rosette::platform::Mutex mutex_;
};

}  // namespace rmw_rosette

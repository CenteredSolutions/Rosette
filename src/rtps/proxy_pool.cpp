// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file proxy_pool.cpp
 * @brief ProxyPool free list and admission, compiled once for every proxy type and pool size.
 *
 * See rtps/proxy_pool.hpp. This file works on proxy indices and links only;
 * the proxies themselves, and the heap blocks a pool grows by, belong to the
 * ProxyPoolStorage that derives from ProxyPool.
 */

#include "rosette/rtps/proxy_pool.hpp"

#include "rosette/rtps/log.hpp"

namespace rosette::rtps {

#if RTPS_PROXY_POOLS_GROW
ProxyPool::ProxyPool(ProxyIndex* first_links, ProxyIndex* const* link_blocks, uint16_t per_block,
                     uint16_t max_proxies, GrowFn grow_fn) noexcept
    : link_blocks_(link_blocks),
      grow_(grow_fn),
      block_(per_block),
      budget_(max_proxies),
      mask_(0xFFFFu),
      shift_(16u),
      capacity_(per_block),
      free_count_(per_block) {
    (void)first_links;

    // A pool that grows decodes an index by its power-of-two block; one
    // block keeps a shift of 16, so every index lands in block 0.
    if (budget_ > block_) {
        shift_ = 0u;
        while ((1u << shift_) < block_) {
            ++shift_;
        }

        mask_ = static_cast<ProxyIndex>(block_ - 1u);
    }

    chain_free(0u, per_block);
}
#else
ProxyPool::ProxyPool(ProxyIndex* first_links, ProxyIndex* const* link_blocks, uint16_t per_block,
                     uint16_t max_proxies, GrowFn grow_fn) noexcept
    : links_(first_links), capacity_(per_block), free_count_(per_block) {
    (void)link_blocks;
    (void)max_proxies;
    (void)grow_fn;
    chain_free(0u, per_block);
}
#endif

void ProxyPool::chain_free(ProxyIndex first, uint16_t count) noexcept {
    for (uint16_t i = 0u; i + 1u < count; ++i) {
        link(static_cast<ProxyIndex>(first + i)) = static_cast<ProxyIndex>(first + i + 1u);
    }

    link(static_cast<ProxyIndex>(first + count - 1u)) = free_head_;
    free_head_ = first;
}

bool ProxyPool::grow() noexcept {
#if !RTPS_PROXY_POOLS_GROW
    return false;
#else
    if (grow_ == nullptr || capacity_ >= budget_) {
        return false;
    }

    const uint16_t b = static_cast<uint16_t>(capacity_ >> shift_);
    if (!grow_(*this, b)) {
        heap_refused_ = true;
        RTPS_LOG_W("proxy_pool", "heap refused a block of %u proxies (%u of %u allocated)",
                   static_cast<unsigned>(block_), static_cast<unsigned>(capacity_),
                   static_cast<unsigned>(budget_));
        return false;
    }

    // The new block's proxies go ahead of any free ones, in index order.
    heap_refused_ = false;
    chain_free(capacity_, block_);
    free_count_ = static_cast<uint16_t>(free_count_ + block_);
    capacity_ = static_cast<uint16_t>(capacity_ + block_);
    return true;
#endif
}

bool ProxyPool::reserve(uint16_t n) noexcept {
    while (free_count_ - reserved_ < n) {
        if (!grow()) {
            return false;
        }
    }

    reserved_ = static_cast<uint16_t>(reserved_ + n);
    return true;
}

void ProxyPool::unreserve(uint16_t n) noexcept {
    reserved_ = n < reserved_ ? static_cast<uint16_t>(reserved_ - n) : 0u;
}

bool ProxyPool::fits(const ProxyList& list) const noexcept {
    if (list.count >= list.cap || free_head_ == kNoProxy) {
        return false;
    }

    return list.count < list.floor || free_count_ > reserved_;
}

bool ProxyPool::may_bind(const ProxyList& list) const noexcept {
#if RTPS_PROXY_POOLS_GROW
    // After a refusal, only a proxy already allocated can bind: a pair that
    // waits for the heap must not count as bindable, or every pair reported
    // after it waits behind it (EndpointMatchTable::oldest_bindable()).
    const bool may_grow = capacity_ < budget_ && !heap_refused_;
#else
    const bool may_grow = false;
#endif
    return fits(list) || (list.count < list.cap && may_grow);
}

bool ProxyPool::make_room(const ProxyList& list) noexcept {
    // A grown block holds only unpromised proxies, so after a grow the list
    // may borrow one.
    return fits(list) || (list.count < list.cap && grow());
}

ProxyIndex ProxyPool::bind(ProxyList& list) noexcept {
    if (!make_room(list)) {
        return kNoProxy;
    }

    // A list below its floor spends one of the proxies reserved for it.
    if (list.count < list.floor) {
        --reserved_;
    }

    const ProxyIndex index = free_head_;
    free_head_ = link(index);
    --free_count_;
    link(index) = kNoProxy;

    if (list.head == kNoProxy) {
        list.head = index;
    } else {
        ProxyIndex tail = list.head;
        while (link(tail) != kNoProxy) {
            tail = link(tail);
        }

        link(tail) = index;
    }

    ++list.count;
    return index;
}

bool ProxyPool::release(ProxyList& list, ProxyIndex index) noexcept {
    ProxyIndex* at = &list.head;
    while (*at != kNoProxy && *at != index) {
        at = &link(*at);
    }

    if (*at == kNoProxy) {
        return false;
    }

    *at = link(index);
#if RTPS_PROXY_POOLS_GROW
    // A free proxy is the room a refused pair waits for; the next grow()
    // asks the heap again.
    heap_refused_ = false;
#endif
    link(index) = free_head_;
    free_head_ = index;
    ++free_count_;
    --list.count;

    // Below its floor, the list is promised this proxy back.
    if (list.count < list.floor) {
        ++reserved_;
    }

    return true;
}

}  // namespace rosette::rtps

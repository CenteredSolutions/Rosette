// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rtps/proxy_pool.hpp
 * @brief A fixed pool of matched-endpoint proxies shared by a participant's endpoints.
 *
 * Why a pool
 * ----------
 * A writer keeps one ReaderProxy per matched reader (§8.4.1.1) and a reader
 * one WriterProxy per matched writer (§8.4.7.1). Sizing that storage inside
 * every endpoint reserves the most matches any endpoint could have, in every
 * endpoint at once, while a firmware's endpoints differ widely: a service
 * with one occasional client next to a status topic read by a dozen nodes.
 * A pool sized for the matches the participant has at once spends RAM only
 * on those, and lets the busy endpoint borrow what the quiet ones leave.
 *
 * Structure
 * ---------
 * The proxies are held in blocks: a static block, then heap blocks of the
 * same size up to the pool's budget (docs/design/growable_pools.md). A block
 * is never freed or moved while the pool lives, so a proxy never moves while
 * it is bound and pointers held into it stay valid. Each proxy has a 16-bit
 * link. A bound proxy's link chains it into its endpoint's ProxyList (the
 * endpoint keeps the head, so iterating its matches touches only its own
 * proxies); a free proxy's link chains it into the pool's free list. A proxy
 * is on exactly one of those lists, so one link per proxy serves both, and
 * taking a free proxy is O(1).
 *
 * Growth is compiled in only where a build asks for it
 * (RTPS_PROXY_POOLS_GROW). Without it, as on firmware, a pool is one array and
 * a proxy's index is a plain array index. With it, an index is
 * (block << shift) | slot: a pool that grows has power-of-two blocks, and a
 * pool of one block has a shift of 16, so every index decodes to block 0.
 *
 *   ProxyPool                    links, free list, admission, growth (proxy_pool.cpp)
 *   └── TypedProxyPool<Proxy>    typed access to the blocks and an endpoint's proxies
 *       └── ProxyPoolStorage<Proxy, kBlock, kBudget>   owns the blocks
 *
 * Admission
 * ---------
 * Every list has a floor (matches it is always granted) and a cap (matches
 * it may never exceed). The pool keeps `reserved`, the free proxies promised
 * to floors not yet used, and binds a proxy to a list when
 *
 *   count < cap   and   (count < floor  or  free > reserved)
 *
 * so a list below its floor always succeeds and a list at or above it only
 * borrows proxies nobody is promised. The pool's owner reserves each
 * endpoint's floor (reserve()) before the endpoint binds; the invariant
 * `free >= reserved` then holds after every bind and release. This is the
 * shared-buffer admission of Choudhury and Hahne: a guaranteed share per
 * queue and a bounded claim on the rest.
 *
 * Floors are reserved from the static block, so they never wait on the heap.
 * A list that may borrow but finds no unpromised proxy grows the pool by a
 * block while it is under its budget; when the budget is reached or the heap
 * refuses the block, bind() refuses, and the endpoint's match waits as it
 * does for a full pool.
 *
 * Spec references (all OMG formal/2022-04-01)
 * -------------------------------------------
 *   ReaderProxy                  — §8.4.1.1
 *   matched_reader_add / remove  — §8.4.1.4
 *   WriterProxy                  — §8.4.7.1
 *   matched_writer_add / remove  — §8.4.7.4
 *
 * Design: docs/design/shared_proxy_pools.md.
 */

#pragma once

#include "table_index.hpp"
#include "types.hpp"

#include <stdint.h>
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <new>
#include <type_traits>

namespace rosette::rtps {

// ============================================================
// Configuration defaults
// ============================================================

/// Matches every user endpoint is always granted, reserved in its pool for
/// every endpoint slot whether or not an endpoint is created in it.
#ifndef RTPS_MIN_MATCHES_PER_ENDPOINT
#  define RTPS_MIN_MATCHES_PER_ENDPOINT 1
#endif

/// Compiles proxy pools that grow past their static block. On by default when
/// a build sets RTPS_READER_PROXY_POOL_BLOCK or RTPS_WRITER_PROXY_POOL_BLOCK,
/// or an RTPS_ACTIVE_PEERS_BLOCK below RTPS_MAX_PEERS;
/// off, every pool is one array and an index needs no block decode, which is
/// what firmware's hot paths (a writer walking its readers) pay for.
#ifndef RTPS_PROXY_POOLS_GROW
#  if defined(RTPS_READER_PROXY_POOL_BLOCK) || defined(RTPS_WRITER_PROXY_POOL_BLOCK) \
      || (RTPS_ACTIVE_PEERS_BLOCK < RTPS_MAX_PEERS)
#    define RTPS_PROXY_POOLS_GROW 1
#  else
#    define RTPS_PROXY_POOLS_GROW 0
#  endif
#endif

/// Index of a proxy in its pool.
using ProxyIndex = uint16_t;

/// The end of a list, and the link of no proxy.
constexpr ProxyIndex kNoProxy = 0xFFFFu;

/// A number of one endpoint's matches: one octet, or two where an endpoint may
/// match 255 or more. A cap is RTPS_MAX_MATCHED_READERS or
/// RTPS_MAX_MATCHED_WRITERS, or RTPS_MAX_PEERS for an endpoint that matches
/// every active participant (SEDP, ros_discovery_info).
using MatchCount = TableIndex<std::max<size_t>(
    {RTPS_MAX_PEERS, RTPS_MAX_MATCHED_READERS, RTPS_MAX_MATCHED_WRITERS})>;
static_assert(RTPS_MAX_PEERS <= kMaxTableBudget && RTPS_MAX_MATCHED_READERS <= kMaxTableBudget
                  && RTPS_MAX_MATCHED_WRITERS <= kMaxTableBudget,
              "an endpoint's matches must fit a 16-bit count");

/**
 * @brief One endpoint's bound proxies: the head of its list and its admission bounds.
 *
 * The endpoint owns the list; the pool links and unlinks its proxies and
 * keeps `count`. `floor` and `cap` are set once when the endpoint is
 * created, with floor <= cap.
 */
struct ProxyList {
    ProxyIndex head = kNoProxy;  ///< First bound proxy, in bind order.
    MatchCount count = 0u;       ///< Proxies bound.
    MatchCount floor = 0u;       ///< Matches always granted.
    MatchCount cap = 0u;         ///< Most matches at once.
};

/**
 * @brief The free list and admission of a proxy pool, by index.
 *
 * Holds no proxies: TypedProxyPool adds typed access to the array, and
 * ProxyPoolStorage owns it. Every operation is compiled once, in
 * proxy_pool.cpp, for pools of every proxy type and size.
 *
 * Thread safety: not thread-safe; the caller holds the participant lock
 * (ParticipantDriver::mutex()) for every call.
 */
class ProxyPool {
public:
    ProxyPool(const ProxyPool&) = delete;
    ProxyPool& operator=(const ProxyPool&) = delete;

    /**
     * @brief Promises `n` more free proxies to floors not yet used.
     *
     * The pool's owner calls this for each endpoint's floor before the
     * endpoint binds: for every slot when the pool is created, and for the
     * part of an endpoint's floor above the slot's when it is created. The
     * pool grows by blocks, within its budget, until `n` free proxies are
     * unpromised; a reserved proxy is then held until the floor is withdrawn.
     *
     * @param[in] n Proxies to set aside.
     * @return `false`, with nothing reserved, when fewer than `n` free
     *   proxies are unpromised even at the budget or the heap refuses a
     *   block; blocks grown on the way stay in the pool.
     *
     * Verification:
     * - Correct means: free >= reserved holds after the call.
     * - Covered by: TC-POOL-8.4.1.1-003, TC-POOL-8.4.1.1-007.
     */
    bool reserve(uint16_t n) noexcept;

    /**
     * @brief Withdraws a promise reserve() made.
     *
     * @param[in] n Proxies no longer set aside; at most reserved().
     */
    void unreserve(uint16_t n) noexcept;

    /**
     * @brief True when bind() would bind a proxy to `list` now, growing the pool if it must.
     *
     * @param[in] list The endpoint's list.
     * @return `true` when the list is below its cap and either below its
     *   floor, or a free proxy exists beyond those reserved for floors, or
     *   the pool is below its budget and the heap has not refused a block
     *   since a proxy was last released. bind() can still refuse in the last
     *   case, when the heap refuses the next block.
     *
     * Verification:
     * - Correct means: once the heap refuses a block, a list that would need
     *   one may not bind while a list below its floor still may, until a
     *   proxy is released or a later grow succeeds.
     * - Covered by: TC-POOL-8.4.1.1-008.
     */
    bool may_bind(const ProxyList& list) const noexcept;

    /**
     * @brief Grows the pool if `list` needs it, so that the next bind() to `list` succeeds.
     *
     * For a caller that must know before it commits to a match; may_bind()
     * answers without growing, and so cannot rule out a heap refusal.
     *
     * @param[in] list The endpoint's list.
     * @return `true` when bind(list) would now succeed without the heap;
     *   `false` at the list's cap or the pool's budget, or when the heap
     *   refuses a block.
     *
     * Verification:
     * - Correct means: after `true`, bind() on the same list, with no other
     *   call between, returns a proxy; the list is unchanged.
     * - Covered by: TC-PART-8.5.3-031.
     */
    bool make_room(const ProxyList& list) noexcept;

    /**
     * @brief Takes a free proxy and appends it to `list`.
     *
     * Appending keeps the list in bind order, so an endpoint serves its
     * readers or writers in the order they matched. Finding the tail walks
     * the list, which the duplicate check of matched_reader_add() or
     * matched_writer_add() has just walked too.
     *
     * @param[in,out] list The endpoint's list; its count is incremented.
     * @return The bound proxy's index, or kNoProxy when may_bind() is
     *   false or the heap refuses a block; the list is then unchanged. The
     *   caller initializes the proxy.
     *
     * Verification:
     * - Correct means: a list below its floor always binds; above it, a list
     *   binds while free > reserved, else after the pool grows by one block,
     *   which it does only below its budget; no list exceeds its cap; and
     *   free >= reserved holds afterwards.
     * - Covered by: TC-POOL-8.4.1.1-001, TC-POOL-8.4.1.1-002, TC-POOL-8.4.1.1-004,
     *   TC-POOL-8.4.1.1-006, TC-POOL-8.4.1.1-007.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_add), §8.4.7.4 (matched_writer_add)
     */
    ProxyIndex bind(ProxyList& list) noexcept;

    /**
     * @brief Unlinks a proxy from `list` and returns it to the free list.
     *
     * The caller clears the proxy first. Below the list's floor the freed
     * proxy is promised to that floor again, so the endpoint can always
     * rebind it.
     *
     * @param[in,out] list  The endpoint's list.
     * @param[in]     index A proxy bound to `list`.
     * @return `false`, with nothing changed, when `index` is not on `list`.
     *
     * Verification:
     * - Correct means: the proxy is free, the list's other proxies keep their
     *   order, and free >= reserved holds afterwards.
     * - Covered by: TC-POOL-8.4.1.1-002, TC-POOL-8.4.1.1-005.
     *
     * References:
     * - OMG DDSI-RTPS 2.5 §8.4.1.4 (matched_reader_remove), §8.4.7.4 (matched_writer_remove)
     */
    bool release(ProxyList& list, ProxyIndex index) noexcept;

    /// @brief The proxy after `index` on its list, or kNoProxy.
    ProxyIndex next(ProxyIndex index) const noexcept { return link(index); }

    /// @brief Proxies in the pool's allocated blocks.
    uint16_t capacity() const noexcept { return capacity_; }

    /// @brief Most proxies the pool may hold once every block is allocated.
    uint16_t budget() const noexcept {
#if RTPS_PROXY_POOLS_GROW
        return budget_;
#else
        return capacity_;
#endif
    }

    /// @brief Proxies bound to no list.
    uint16_t free_count() const noexcept { return free_count_; }

    /// @brief Free proxies promised to floors not yet used.
    uint16_t reserved() const noexcept { return reserved_; }

protected:
    /// Allocates the next block of a pool's storage and points its entries
    /// of the block tables at it; false when the heap refuses.
    using GrowFn = bool (*)(ProxyPool& pool, uint16_t block) noexcept;

    /**
     * @brief Creates a pool with every proxy of its static block free and nothing reserved.
     *
     * @param[in] first_links The static block's links, owned by the derived
     *   storage, which outlives the pool.
     * @param[in] link_blocks The links of each block, entry 0 the static
     *   block's; null where RTPS_PROXY_POOLS_GROW is off.
     * @param[in] per_block   Proxies in a block, 1 to 65,534; a power of two
     *   when `max_proxies` exceeds it.
     * @param[in] max_proxies Most proxies, a whole number of blocks.
     * @param[in] grow_fn     Adds a block; null when `max_proxies` equals `per_block`.
     */
    ProxyPool(ProxyIndex* first_links, ProxyIndex* const* link_blocks, uint16_t per_block,
              uint16_t max_proxies, GrowFn grow_fn) noexcept;

    ~ProxyPool() noexcept = default;

#if RTPS_PROXY_POOLS_GROW
    /// @brief Bits of a proxy index that name its slot in a block.
    uint8_t shift() const noexcept { return shift_; }

    /// @brief Bits of a proxy index that name its slot: all of them in a one-block pool.
    ProxyIndex mask() const noexcept { return mask_; }

    /// @brief Proxies in a block.
    uint16_t block_size() const noexcept { return block_; }
#endif

private:
    /// @brief The link of proxy `index`.
    ProxyIndex& link(ProxyIndex index) const noexcept {
#if RTPS_PROXY_POOLS_GROW
        return link_blocks_[index >> shift_][index & mask_];
#else
        return links_[index];
#endif
    }

    /// @brief Adds a block of free proxies; false at the budget or when the heap refuses.
    bool grow() noexcept;

    /// @brief Pushes proxies [first, first + count) onto the free list, in index order.
    void chain_free(ProxyIndex first, uint16_t count) noexcept;

    /// @brief True when a proxy may be bound to `list` from the free proxies already allocated.
    bool fits(const ProxyList& list) const noexcept;

#if RTPS_PROXY_POOLS_GROW
    ProxyIndex* const* link_blocks_;
    GrowFn grow_;
    uint16_t block_;
    uint16_t budget_;
    ProxyIndex mask_;
    uint8_t shift_;
    bool heap_refused_ = false;  ///< grow() failed and no proxy was released since.
#else
    ProxyIndex* links_;
#endif
    uint16_t capacity_;
    ProxyIndex free_head_ = kNoProxy;
    uint16_t free_count_;
    uint16_t reserved_ = 0u;
};

/**
 * @brief A ProxyPool with typed access to its proxies.
 *
 * Endpoints hold one of these: StatefulWriter a TypedProxyPool<ReaderProxy>,
 * StatefulReader a TypedProxyPool<WriterProxy>.
 *
 * @tparam Proxy ReaderProxy or WriterProxy.
 */
template <class Proxy>
class TypedProxyPool : public ProxyPool {
public:
    /// @brief The proxy at `index`, an index bind() returned.
    Proxy& operator[](ProxyIndex index) noexcept {
#if RTPS_PROXY_POOLS_GROW
        return proxy_blocks_[index >> shift()][index & mask()];
#else
        return proxies_[index];
#endif
    }

    const Proxy& operator[](ProxyIndex index) const noexcept {
#if RTPS_PROXY_POOLS_GROW
        return proxy_blocks_[index >> shift()][index & mask()];
#else
        return proxies_[index];
#endif
    }

    /// @brief The index of `proxy`, which belongs to this pool.
    ProxyIndex index_of(const Proxy& proxy) const noexcept {
#if !RTPS_PROXY_POOLS_GROW
        return static_cast<ProxyIndex>(&proxy - proxies_);
#else
        size_t b = 0u;
        while ((&proxy < proxy_blocks_[b]) || (&proxy >= proxy_blocks_[b] + block_size())) {
            ++b;
        }

        return static_cast<ProxyIndex>((b << shift())
                                       + static_cast<size_t>(&proxy - proxy_blocks_[b]));
#endif
    }

    /// @brief Iterates the proxies of one list, in bind order.
    template <class P>
    class Iterator {
    public:
        using Pool = std::conditional_t<std::is_const_v<P>, const TypedProxyPool, TypedProxyPool>;

        Iterator(Pool* pool, ProxyIndex index) noexcept : pool_(pool), index_(index) {}

        P& operator*() const noexcept { return (*pool_)[index_]; }

        Iterator& operator++() noexcept {
            index_ = pool_->next(index_);
            return *this;
        }

        bool operator!=(const Iterator& other) const noexcept { return index_ != other.index_; }

    private:
        Pool* pool_;
        ProxyIndex index_;
    };

    /// @brief The proxies bound to one list, for a range-for.
    template <class P>
    struct Range {
        typename Iterator<P>::Pool* pool;
        ProxyIndex head;

        Iterator<P> begin() const noexcept { return {pool, head}; }

        Iterator<P> end() const noexcept { return {pool, kNoProxy}; }
    };

    /**
     * @brief The proxies bound to `list`, in bind order.
     *
     * Releasing a proxy relinks it into the free list, so a loop must not
     * advance past a proxy it has released; the endpoints release only
     * outside these loops.
     */
    Range<Proxy> bound(const ProxyList& list) noexcept { return {this, list.head}; }

    Range<const Proxy> bound(const ProxyList& list) const noexcept { return {this, list.head}; }

protected:
    /**
     * @brief Creates a pool over storage owned by the derived class.
     *
     * @param[in] first        The static block's proxies, all unmatched.
     * @param[in] first_links  The static block's links.
     * @param[in] proxy_blocks The proxies of each block, entry 0 the static
     *   block's; null where RTPS_PROXY_POOLS_GROW is off.
     * @param[in] link_blocks, per_block, max_proxies, grow_fn As ProxyPool().
     */
    TypedProxyPool(Proxy* first, ProxyIndex* first_links, Proxy* const* proxy_blocks,
                   ProxyIndex* const* link_blocks, uint16_t per_block, uint16_t max_proxies,
                   GrowFn grow_fn) noexcept
        : ProxyPool(first_links, link_blocks, per_block, max_proxies, grow_fn),
#if RTPS_PROXY_POOLS_GROW
          proxy_blocks_(proxy_blocks) {
        (void)first;
    }
#else
          proxies_(first) {
        (void)proxy_blocks;
    }
#endif

    ~TypedProxyPool() noexcept = default;

private:
#if RTPS_PROXY_POOLS_GROW
    Proxy* const* proxy_blocks_;
#else
    Proxy* proxies_;
#endif
};

namespace detail {
/// @brief The blocks of a ProxyPoolStorage, as a base class so they are
/// built before the pool that links them.
template <class Proxy, uint16_t kBlock, uint16_t kBudget>
struct ProxyPoolBlocks {
    static constexpr uint16_t kMaxBlocks = kBudget / kBlock;

    Proxy proxies[kBlock];
    ProxyIndex links[kBlock];
#if RTPS_PROXY_POOLS_GROW
    Proxy* proxy_blocks[kMaxBlocks] = {proxies};
    ProxyIndex* link_blocks[kMaxBlocks] = {links};
#else
    static constexpr Proxy* const* proxy_blocks = nullptr;
    static constexpr ProxyIndex* const* link_blocks = nullptr;
#endif

    ProxyPoolBlocks() noexcept = default;
    ProxyPoolBlocks(const ProxyPoolBlocks&) = delete;
    ProxyPoolBlocks& operator=(const ProxyPoolBlocks&) = delete;

#if RTPS_PROXY_POOLS_GROW

    ~ProxyPoolBlocks() noexcept {
        for (uint16_t b = 1u; b < kMaxBlocks && proxy_blocks[b] != nullptr; ++b) {
            for (uint16_t i = 0u; i < kBlock; ++i) {
                proxy_blocks[b][i].~Proxy();
            }

            std::free(proxy_blocks[b]);
        }
    }

    /// @brief Allocates block `b` as one heap allocation, its kBlock proxies
    /// then their links; false when the heap refuses.
    bool add(uint16_t b) noexcept {
        static_assert(alignof(ProxyIndex) <= alignof(Proxy), "links follow the proxies unpadded");
        void* raw = std::malloc((sizeof(Proxy) + sizeof(ProxyIndex)) * kBlock);
        if (raw == nullptr) {
            return false;
        }

        Proxy* grown = static_cast<Proxy*>(raw);
        for (uint16_t i = 0u; i < kBlock; ++i) {
            new (&grown[i]) Proxy{};
        }

        proxy_blocks[b] = grown;
        link_blocks[b] = reinterpret_cast<ProxyIndex*>(grown + kBlock);
        return true;
    }
#endif
};
}  // namespace detail

/**
 * @brief A TypedProxyPool that owns its blocks of proxies.
 *
 * A participant holds one for its user writers' ReaderProxies and one for
 * its user readers' WriterProxies; StatefulWriterStorage and
 * BoundedStatefulReader each hold a private one-block pool for an endpoint
 * whose capacity is its own, such as an SEDP builtin endpoint.
 *
 * @tparam Proxy   ReaderProxy or WriterProxy.
 * @tparam kBlock  Proxies in the static block, 1 to 65,534; a power of two
 *   when the pool grows.
 * @tparam kBudget Most proxies, a whole number of blocks; the default, one
 *   block, never allocates.
 *
 * Example:
 * @code{.cpp}
 * rosette::rtps::ProxyPoolStorage<rosette::rtps::ReaderProxy, 16> pool;
 * pool.reserve(4);                       // one floor for each of 4 writers
 * rosette::rtps::ProxyList list{rosette::rtps::kNoProxy, 0, 1, 8};
 * const rosette::rtps::ProxyIndex i = pool.bind(list);
 * if (i != rosette::rtps::kNoProxy) {
 *     pool[i].init(reader_guid, locators, 1, false, first_sn, true);
 *     // ... later, on unmatch:
 *     pool[i].clear();
 *     pool.release(list, i);
 * }
 * @endcode
 * Full program: tests/spec/src/test_proxy_pool_admission.cpp
 */
template <class Proxy, uint16_t kBlock, uint16_t kBudget = kBlock>
class ProxyPoolStorage : private detail::ProxyPoolBlocks<Proxy, kBlock, kBudget>,
                         public TypedProxyPool<Proxy> {
    using Blocks = detail::ProxyPoolBlocks<Proxy, kBlock, kBudget>;
    static constexpr bool kGrows = kBudget > kBlock;

    static_assert(kBlock >= 1u && kBudget >= kBlock && kBudget < kNoProxy,
                  "a pool holds 1 to 65,534 proxies, at least its static block");
    static_assert(!kGrows || ((kBlock & (kBlock - 1u)) == 0u && kBudget % kBlock == 0u),
                  "a pool that grows has a power-of-two block and a whole number of blocks");
    static_assert(!kGrows || RTPS_PROXY_POOLS_GROW,
                  "a pool smaller than its budget needs RTPS_PROXY_POOLS_GROW");

public:
    ProxyPoolStorage() noexcept
        : TypedProxyPool<Proxy>(this->proxies, this->links, this->proxy_blocks, this->link_blocks,
                                kBlock, kBudget, grow_fn()) {}

private:
    static constexpr typename TypedProxyPool<Proxy>::GrowFn grow_fn() noexcept {
#if RTPS_PROXY_POOLS_GROW
        return kGrows ? &grow_block : nullptr;
#else
        return nullptr;
#endif
    }

#if RTPS_PROXY_POOLS_GROW
    static bool grow_block(ProxyPool& pool, uint16_t block) noexcept {
        return static_cast<ProxyPoolStorage&>(pool).add(block);
    }
#endif
};

}  // namespace rosette::rtps

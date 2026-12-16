// spsc_ring.hpp
//
// A bounded, lock-free, single-producer / single-consumer queue.
//
// Exactly one thread may call try_push() and exactly one (other) thread may
// call try_pop(). Under that rule no locks are needed: each side owns one
// index and only reads the other side's index.
//
//   head_ : next slot the consumer will read   (written only by the consumer)
//   tail_ : next slot the producer will write  (written only by the producer)
//
// Memory ordering:
//   * The producer writes the element, then publishes tail_ with `release`.
//   * The consumer reads tail_ with `acquire`, so it is guaranteed to see the
//     element the producer wrote before publishing.
//   * The same pairing in the other direction (head_) tells the producer a
//     slot is free again.
//
// head_ and tail_ live on separate cache lines so the two threads do not
// keep stealing the same line from each other ("false sharing").
//
// Storage is a fixed std::array: nothing is allocated after construction.

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>

namespace tb::core {

// 64 bytes is the cache-line size on every x86-64 CPU we care about,
// including the NUC's Celeron J3455.
inline constexpr std::size_t kCacheLine = 64;

template <typename T, std::size_t Capacity>
class SpscRing {
    static_assert(Capacity >= 2, "Capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1)) == 0,
                  "Capacity must be a power of two so index wrap is a cheap mask");
    static_assert(std::is_trivially_copyable_v<T>,
                  "Elements are copied by value; keep them plain data");

public:
    // Producer side. Returns false (and drops nothing) if the ring is full.
    bool try_push(const T& value) noexcept {
        const std::uint64_t tail = tail_.load(std::memory_order_relaxed);
        const std::uint64_t head = head_.load(std::memory_order_acquire);
        if (tail - head == Capacity) {
            return false;  // full
        }
        slots_[tail & kMask] = value;
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    // Consumer side. Returns std::nullopt if the ring is empty.
    std::optional<T> try_pop() noexcept {
        const std::uint64_t head = head_.load(std::memory_order_relaxed);
        const std::uint64_t tail = tail_.load(std::memory_order_acquire);
        if (head == tail) {
            return std::nullopt;  // empty
        }
        T value = slots_[head & kMask];
        head_.store(head + 1, std::memory_order_release);
        return value;
    }

    // Approximate when called while the other thread is active.
    std::size_t size() const noexcept {
        return static_cast<std::size_t>(tail_.load(std::memory_order_acquire) -
                                        head_.load(std::memory_order_acquire));
    }

    static constexpr std::size_t capacity() noexcept { return Capacity; }

private:
    static constexpr std::uint64_t kMask = Capacity - 1;

    // 64-bit counters never wrap in practice (centuries at 1 GHz), so
    // "full" is simply tail - head == Capacity.
    alignas(kCacheLine) std::atomic<std::uint64_t> head_{0};
    alignas(kCacheLine) std::atomic<std::uint64_t> tail_{0};
    alignas(kCacheLine) std::array<T, Capacity> slots_{};
};

}  // namespace tb::core

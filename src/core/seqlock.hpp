// seqlock.hpp
//
// A sequence lock: one writer, any number of readers, readers never block
// the writer.
//
// The writer bumps a sequence counter to an odd number, writes the data, then
// bumps it to the next even number. A reader copies the data and checks that
// the counter was the same even number before and after the copy; if not, the
// writer was mid-update and the reader simply tries again.
//
// Used for state snapshots that several threads want to look at, such as the
// robot's BaseState written once per control tick and read by teleop, the
// logger and (later) the planner.
//
// Implementation note: the data is stored as an array of relaxed atomic
// 64-bit words rather than a plain T. A textbook seqlock over a plain T is a
// data race in the C++ memory model (the reader may read while the writer
// writes, even though the result is thrown away). Word-sized atomics make the
// racing reads well-defined and keep ThreadSanitizer quiet, and on x86-64 a
// relaxed 64-bit atomic load or store is an ordinary mov instruction.

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace tb::core {

template <typename T>
class SeqLock {
    static_assert(std::is_trivially_copyable_v<T>,
                  "SeqLock values are copied bytewise; keep them plain data");

public:
    // Writer side. Only one thread may call store().
    void store(const T& value) noexcept {
        std::array<std::uint64_t, kWords> words{};
        std::memcpy(words.data(), &value, sizeof(T));

        const std::uint32_t seq = sequence_.load(std::memory_order_relaxed);
        sequence_.store(seq + 1, std::memory_order_relaxed);  // odd: writing
        std::atomic_thread_fence(std::memory_order_release);

        for (std::size_t i = 0; i < kWords; ++i) {
            data_[i].store(words[i], std::memory_order_relaxed);
        }

        sequence_.store(seq + 2, std::memory_order_release);  // even: done
    }

    // Reader side. Any thread may call load(). Spins only while a store() is
    // in progress, which takes a few nanoseconds.
    T load() const noexcept {
        std::array<std::uint64_t, kWords> words{};
        std::uint32_t before = 0;
        std::uint32_t after = 0;
        do {
            before = sequence_.load(std::memory_order_acquire);
            for (std::size_t i = 0; i < kWords; ++i) {
                words[i] = data_[i].load(std::memory_order_relaxed);
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            after = sequence_.load(std::memory_order_relaxed);
        } while ((before & 1U) != 0 || before != after);

        T value;
        std::memcpy(static_cast<void*>(&value), words.data(), sizeof(T));
        return value;
    }

private:
    static constexpr std::size_t kWords = (sizeof(T) + 7) / 8;

    std::atomic<std::uint32_t> sequence_{0};
    std::array<std::atomic<std::uint64_t>, kWords> data_{};
};

}  // namespace tb::core

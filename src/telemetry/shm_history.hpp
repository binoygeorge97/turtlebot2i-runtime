// shm_history.hpp
//
// A topic in shared memory that keeps the last N values instead of only the
// newest one (shm_topic.hpp). It exists for readers that must not miss any:
// the drive recorder wants every control tick, and a reader of a
// newest-value topic loses one whenever two are published close together
// (two packets from the base arriving in one read) or it looks a moment late.
//
//   writer process                              reader process
//   ShmHistoryWriter<T, 1024> w;                ShmHistoryReader<T, 1024> r;
//   w.open("/tb_base_log");                     r.open("/tb_base_log");
//   w.push(value);        // every tick         lost = r.read_new([&](const T& v) { ... });
//
// How it works: a ring of N slots and one counter, `writes`, the number of
// values ever pushed. Value number i lives in slot i % N. The writer fills
// the slot first and then raises the counter, so a reader never sees a
// half-written value among those the counter says exist. A reader remembers
// the number of the next value it wants and copies everything up to the
// counter. It only loses values if it stays away for N pushes (20 seconds at
// 50 Hz with N = 1024); read_new() then says how many.
//
// Like ShmWriter::write(), push() never blocks, never allocates and makes no
// system call: one copy and one counter store. Safe on the control thread.
//
// C++17 and POSIX only, same as shm_topic.hpp.

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "telemetry/shm_topic.hpp"

namespace tb::telemetry {

inline constexpr std::uint32_t kShmHistoryMagic = 0x48534254;  // "TBSH"

// ---- Writer: exactly one per topic -------------------------------------------

template <typename T, std::size_t N>
class ShmHistoryWriter {
    static_assert(std::is_trivially_copyable<T>::value, "topics carry plain data only");
    static_assert(N >= 2 && (N & (N - 1)) == 0, "N must be a power of two");

public:
    ShmHistoryWriter() = default;
    ShmHistoryWriter(const ShmHistoryWriter&) = delete;
    ShmHistoryWriter& operator=(const ShmHistoryWriter&) = delete;
    ~ShmHistoryWriter() { close(); }

    // Creates the topic or takes over an existing one. False if shared
    // memory is not available or another running program already writes
    // this topic; push() then does nothing.
    bool open(const char* name) noexcept {
        close();
        void* memory = detail::map_topic(name, sizeof(T) * N, &lock_fd_);
        if (memory == nullptr) return false;
        header_ = static_cast<ShmHeader*>(memory);
        slots_ = static_cast<char*>(memory) + detail::kValueOffset;
        const bool fresh = header_->magic != kShmHistoryMagic || header_->version != T::kVersion ||
                           header_->value_size != sizeof(T) * N;
        if (fresh) {
            header_->magic = 0;   // readers stay away while it is set up
            std::memset(slots_, 0, sizeof(T) * N);
            header_->sequence.store(0, std::memory_order_relaxed);
            header_->writes.store(0, std::memory_order_relaxed);
            header_->version = T::kVersion;
            header_->value_size = sizeof(T) * N;
            header_->magic = kShmHistoryMagic;
        } else {
            // A restarted writer carries on counting where the last one
            // stopped, so readers that are attached keep their place. Touch
            // every page now, so no push page-faults later.
            volatile const char* p = slots_;
            for (std::size_t i = 0; i < sizeof(T) * N; i += 4096) (void)p[i];
        }
        return true;
    }

    bool is_open() const noexcept { return header_ != nullptr; }

    void push(const T& value) noexcept {
        if (header_ == nullptr) return;
        const std::uint64_t count = header_->writes.load(std::memory_order_relaxed);
        std::memcpy(slots_ + (count & (N - 1)) * sizeof(T), &value, sizeof(T));
        header_->writes.store(count + 1, std::memory_order_release);
    }

    void close() noexcept {
        if (header_ != nullptr) ::munmap(header_, detail::kValueOffset + sizeof(T) * N);
        if (lock_fd_ >= 0) ::close(lock_fd_);
        header_ = nullptr;
        slots_ = nullptr;
        lock_fd_ = -1;
    }

private:
    ShmHeader* header_ = nullptr;
    char* slots_ = nullptr;
    int lock_fd_ = -1;
};

// ---- Reader: as many as you like, each with its own place ---------------------

template <typename T, std::size_t N>
class ShmHistoryReader {
    static_assert(std::is_trivially_copyable<T>::value, "topics carry plain data only");
    static_assert(N >= 2 && (N & (N - 1)) == 0, "N must be a power of two");

public:
    ShmHistoryReader() = default;
    ShmHistoryReader(const ShmHistoryReader&) = delete;
    ShmHistoryReader& operator=(const ShmHistoryReader&) = delete;
    ~ShmHistoryReader() { close(); }

    // False while the topic does not exist or has a different layout. On
    // success the reader's place is "now": read_new() returns only values
    // pushed after this call.
    bool open(const char* name) noexcept {
        close();
        void* memory = detail::map_topic(name, sizeof(T) * N, nullptr);
        if (memory == nullptr) return false;
        header_ = static_cast<const ShmHeader*>(memory);
        slots_ = static_cast<const char*>(memory) + detail::kValueOffset;
        if (header_->magic != kShmHistoryMagic || header_->version != T::kVersion ||
            header_->value_size != sizeof(T) * N) {
            close();
            return false;
        }
        next_ = header_->writes.load(std::memory_order_acquire);
        return true;
    }

    bool is_open() const noexcept { return header_ != nullptr; }

    // Calls take(const T&) for every value pushed since the last call,
    // oldest first. Returns how many were lost because the reader stayed
    // away for more than N - 1 pushes (0 in normal use).
    template <typename Take>
    std::uint64_t read_new(Take&& take) {
        if (header_ == nullptr) return 0;
        std::uint64_t lost = 0;
        std::uint64_t count = header_->writes.load(std::memory_order_acquire);
        if (count < next_) next_ = 0;   // the topic was set up afresh
        T value;
        while (next_ < count) {
            // Value `count` is being written into the slot of value
            // `count - N` right now, so only the N - 1 newest are safe.
            if (count - next_ >= N) {
                const std::uint64_t oldest_safe = count - N + 1;
                lost += oldest_safe - next_;
                next_ = oldest_safe;
            }
            std::memcpy(static_cast<void*>(&value), slots_ + (next_ & (N - 1)) * sizeof(T), sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);
            count = header_->writes.load(std::memory_order_acquire);
            if (count - next_ >= N) continue;   // overwritten while we copied: skip ahead
            take(static_cast<const T&>(value));
            ++next_;
        }
        return lost;
    }

    void close() noexcept {
        if (header_ != nullptr) {
            ::munmap(const_cast<ShmHeader*>(header_), detail::kValueOffset + sizeof(T) * N);
        }
        header_ = nullptr;
        slots_ = nullptr;
        next_ = 0;
    }

private:
    const ShmHeader* header_ = nullptr;
    const char* slots_ = nullptr;
    std::uint64_t next_ = 0;
};

}  // namespace tb::telemetry

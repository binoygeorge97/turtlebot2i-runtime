// shm_topic.hpp
//
// A "topic" in shared memory: one process writes the newest value of a plain
// struct, any number of other processes read it. This is how the viewer
// bridge (and later the logger and Python tools) look at the robot without
// being part of the control program.
//
//   writer process                         reader process
//   ShmWriter<T> w; w.open("/tb_base");    ShmReader<T> r; r.open("/tb_base");
//   w.write([&](T& t) { ...fill t... });   T copy; if (r.load(copy)) ...
//
// The value lives in a POSIX shared memory object (a file under /dev/shm), so
// nothing is sent or copied between the processes: the writer fills the block
// in place and a reader copies it out when it wants to look.
//
// Rules that keep the writer safe to call from the control thread:
//   * write() never blocks, never allocates and makes no system call. It is
//     a sequence-lock: bump a counter to odd, fill the block, bump it to even.
//   * A reader cannot slow the writer down or corrupt anything: readers map
//     the memory read-only. If a reader copies while the writer is mid-write
//     it notices (the counter changed) and copies again.
//   * If no writer exists, or the writer died, readers just see no new data.
//
// The object is never deleted: a restarted writer reuses it, so readers that
// are already attached keep working.
//
// This header is C++17 and needs only POSIX, because the Astra watcher (built
// outside CMake against the vendor SDK) includes it too.

#pragma once

#include <fcntl.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace tb::telemetry {

inline constexpr std::uint32_t kShmMagic = 0x4D534254;  // "TBSM"

// Sits at the start of every topic's memory, in front of the value.
struct ShmHeader {
    std::uint32_t magic;                  // kShmMagic once the writer has set it up
    std::uint32_t version;                // the value type's kVersion
    std::uint64_t value_size;             // sizeof(T), a second check that both sides agree
    std::atomic<std::uint32_t> sequence;  // odd while a write is in progress
    std::uint32_t reserved;
    std::atomic<std::uint64_t> writes;    // completed writes; 0 = nothing published yet
};
static_assert(sizeof(ShmHeader) == 32, "header layout is shared between processes");
static_assert(std::atomic<std::uint32_t>::is_always_lock_free &&
              std::atomic<std::uint64_t>::is_always_lock_free,
              "atomics must be plain memory to work across processes");

namespace detail {

inline constexpr std::size_t kValueOffset = 64;  // value starts on its own cache line

// Maps `name` and returns the address, or nullptr. A writer creates and
// sizes the object, and keeps the file descriptor (returned in `writer_fd`)
// to hold a lock that says "this topic has a writer".
inline void* map_topic(const char* name, std::size_t value_size, int* writer_fd) noexcept {
    const bool create = writer_fd != nullptr;
    const std::size_t total = kValueOffset + value_size;
    const int fd = create ? ::shm_open(name, O_RDWR | O_CREAT, 0644) : ::shm_open(name, O_RDONLY, 0);
    if (fd < 0) return nullptr;
    // Two writers would scribble over each other. The lock is advisory, is
    // not inherited by readers, and vanishes by itself if the writer dies.
    if (create && ::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        ::close(fd);
        return nullptr;
    }
    struct stat info {};
    if (::fstat(fd, &info) != 0) {
        ::close(fd);
        return nullptr;
    }
    if (create && static_cast<std::size_t>(info.st_size) != total) {
        if (::ftruncate(fd, static_cast<off_t>(total)) != 0) {
            ::close(fd);
            return nullptr;
        }
    } else if (!create && static_cast<std::size_t>(info.st_size) != total) {
        ::close(fd);  // not set up yet, or built from a different version of the struct
        return nullptr;
    }
    void* memory = ::mmap(nullptr, total, create ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
    if (memory == MAP_FAILED || !create) ::close(fd);
    if (memory == MAP_FAILED) return nullptr;
    if (create) *writer_fd = fd;
    return memory;
}

}  // namespace detail

// ---- Writer: exactly one per topic -------------------------------------------

template <typename T>
class ShmWriter {
    static_assert(std::is_trivially_copyable<T>::value, "topics carry plain data only");

public:
    ShmWriter() = default;
    ShmWriter(const ShmWriter&) = delete;
    ShmWriter& operator=(const ShmWriter&) = delete;
    ~ShmWriter() { close(); }

    // Creates the topic (or takes over an existing one). `name` looks like
    // "/tb_base". Returns false if shared memory is not available or another
    // running program is already writing this topic; every other call is
    // then a harmless no-op.
    bool open(const char* name) noexcept {
        close();
        void* memory = detail::map_topic(name, sizeof(T), &lock_fd_);
        if (memory == nullptr) return false;
        header_ = static_cast<ShmHeader*>(memory);
        value_ = reinterpret_cast<T*>(static_cast<char*>(memory) + detail::kValueOffset);
        const bool fresh = header_->magic != kShmMagic || header_->version != T::kVersion ||
                           header_->value_size != sizeof(T);
        // Odd count: readers wait while we set up. This also repairs a count
        // left odd by a writer that crashed in the middle of a write.
        const std::uint32_t sequence = header_->sequence.load(std::memory_order_relaxed) | 1U;
        header_->sequence.store(sequence, std::memory_order_release);
        if (fresh) {
            std::memset(static_cast<void*>(value_), 0, sizeof(T));
            header_->writes.store(0, std::memory_order_relaxed);
        } else {  // touch every page now, so the first real write does not page-fault
            volatile const char* p = reinterpret_cast<const char*>(value_);
            for (std::size_t i = 0; i < sizeof(T); i += 4096) (void)p[i];
        }
        header_->magic = kShmMagic;
        header_->version = T::kVersion;
        header_->value_size = sizeof(T);
        header_->sequence.store(sequence + 1, std::memory_order_release);
        return true;
    }

    bool is_open() const noexcept { return header_ != nullptr; }

    // Publishes a new value. `fill` receives a reference to the shared block
    // and writes straight into it, so a camera frame is copied exactly once.
    template <typename Fill>
    void write(Fill&& fill) noexcept {
        if (header_ == nullptr) return;
        const std::uint32_t sequence = header_->sequence.load(std::memory_order_relaxed);
        header_->sequence.store(sequence + 1, std::memory_order_relaxed);  // odd: writing
        std::atomic_thread_fence(std::memory_order_seq_cst);
        fill(*value_);
        header_->sequence.store(sequence + 2, std::memory_order_release);  // even: done
        header_->writes.fetch_add(1, std::memory_order_release);
    }

    void store(const T& value) noexcept {
        write([&value](T& shared) { std::memcpy(static_cast<void*>(&shared), &value, sizeof(T)); });
    }

    void close() noexcept {
        if (header_ != nullptr) ::munmap(header_, detail::kValueOffset + sizeof(T));
        if (lock_fd_ >= 0) ::close(lock_fd_);   // also releases the writer lock
        header_ = nullptr;
        value_ = nullptr;
        lock_fd_ = -1;
    }

private:
    ShmHeader* header_ = nullptr;
    T* value_ = nullptr;
    int lock_fd_ = -1;
};

// ---- Reader: as many as you like ----------------------------------------------

template <typename T>
class ShmReader {
    static_assert(std::is_trivially_copyable<T>::value, "topics carry plain data only");

public:
    ShmReader() = default;
    ShmReader(const ShmReader&) = delete;
    ShmReader& operator=(const ShmReader&) = delete;
    ~ShmReader() { close(); }

    // False while the topic does not exist yet (its writer has never run) or
    // was written by a program built with a different layout. Call again later.
    bool open(const char* name) noexcept {
        close();
        void* memory = detail::map_topic(name, sizeof(T), nullptr);
        if (memory == nullptr) return false;
        header_ = static_cast<const ShmHeader*>(memory);
        value_ = reinterpret_cast<const T*>(static_cast<const char*>(memory) + detail::kValueOffset);
        if (header_->magic != kShmMagic || header_->version != T::kVersion ||
            header_->value_size != sizeof(T)) {
            close();
            return false;
        }
        return true;
    }

    bool is_open() const noexcept { return header_ != nullptr; }

    // How many values have been published. Compare with the last number you
    // saw to find out cheaply whether there is anything new.
    std::uint64_t writes() const noexcept {
        return header_ == nullptr ? 0 : header_->writes.load(std::memory_order_acquire);
    }

    // Copies the newest value into `out`. Returns false if nothing has been
    // published yet, or if the writer seems to be stuck mid-write (it
    // crashed); `out` is then left in an unspecified state.
    bool load(T& out) const noexcept {
        if (header_ == nullptr || writes() == 0) return false;
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const std::uint32_t before = header_->sequence.load(std::memory_order_acquire);
            if ((before & 1U) == 0) {
                std::memcpy(static_cast<void*>(&out), value_, sizeof(T));
                std::atomic_thread_fence(std::memory_order_acquire);
                if (header_->sequence.load(std::memory_order_relaxed) == before) return true;
            }
            ::sched_yield();
        }
        return false;
    }

    void close() noexcept {
        if (header_ != nullptr) {
            ::munmap(const_cast<ShmHeader*>(header_), detail::kValueOffset + sizeof(T));
        }
        header_ = nullptr;
        value_ = nullptr;
    }

private:
    static constexpr int kMaxAttempts = 200;

    const ShmHeader* header_ = nullptr;
    const T* value_ = nullptr;
};

}  // namespace tb::telemetry

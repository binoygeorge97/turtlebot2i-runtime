// realtime.cpp — see realtime.hpp for what each function is for.

#include "core/realtime.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace tb::core {

namespace {
std::string errno_text(const char* what, int err) {
    return std::string(what) + ": " + std::strerror(err);
}
}  // namespace

Status lock_memory() {
    // MCL_CURRENT: lock what is mapped now. MCL_FUTURE: also lock anything
    // mapped later (thread stacks, buffers allocated during start-up).
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        return Status::failure(errno_text("mlockall", errno));
    }
    return Status::success();
}

Status pin_to_core(int core) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    const int err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (err != 0) {
        return Status::failure(errno_text("pthread_setaffinity_np", err));
    }
    return Status::success();
}

Status set_fifo_priority(int priority) {
    sched_param param{};
    param.sched_priority = priority;
    const int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (err != 0) {
        return Status::failure(errno_text("pthread_setschedparam(SCHED_FIFO)", err));
    }
    return Status::success();
}

void prefault_stack(std::size_t bytes) {
    // Writing to a volatile buffer forces the kernel to map every stack page
    // now. With mlockall(MCL_FUTURE) active, those pages then stay resident.
    // Capped to keep well inside the default 8 MB thread stack.
    constexpr std::size_t kMax = 1024 * 1024;
    [[maybe_unused]] volatile unsigned char buffer[kMax];
    const std::size_t n = bytes < kMax ? bytes : kMax;
    for (std::size_t i = 0; i < n; i += 4096) {
        buffer[i] = 0;
    }
}

bool make_current_thread_realtime(const char* thread_name, int core, int priority) {
    pthread_setname_np(pthread_self(), thread_name);  // shows up in top/htop

    bool all_ok = true;
    if (const Status s = pin_to_core(core); !s.ok) {
        std::fprintf(stderr, "[%s] could not pin to core %d (%s)\n",
                     thread_name, core, s.message.c_str());
        all_ok = false;
    }
    if (const Status s = set_fifo_priority(priority); !s.ok) {
        std::fprintf(stderr, "[%s] running without SCHED_FIFO (%s)\n",
                     thread_name, s.message.c_str());
        all_ok = false;
    }
    prefault_stack();
    if (all_ok) {
        std::fprintf(stderr, "[%s] core %d, SCHED_FIFO %d\n", thread_name, core, priority);
    }
    return all_ok;
}

}  // namespace tb::core

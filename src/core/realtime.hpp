// realtime.hpp
//
// Small helpers that turn an ordinary Linux thread into a real-time one:
//
//   lock_memory()        keep every page of the process in RAM (no page faults
//                        later because something was swapped out or never
//                        touched)
//   pin_to_core()        run this thread on exactly one CPU core
//   set_fifo_priority()  schedule this thread with SCHED_FIFO at a priority
//   prefault_stack()     touch the stack now so the first deep call later does
//                        not page-fault
//
// Every function returns a Status instead of throwing, so the caller decides
// whether a failure is fatal. On a development laptop without root you will
// typically get "permission denied" for FIFO priority; the runtime then
// continues as a normal thread and says so.

#pragma once

#include <cstddef>
#include <string>
#include <utility>

namespace tb::core {

struct Status {
    bool ok = true;
    std::string message;  // empty when ok

    static Status success() { return {}; }
    static Status failure(std::string why) { return {false, std::move(why)}; }
};

Status lock_memory();
Status pin_to_core(int core);
Status set_fifo_priority(int priority);  // 1 (lowest) .. 99 (highest)
void prefault_stack(std::size_t bytes = 256 * 1024);

// Convenience: pin, raise priority and prefault in one call, printing what
// worked and what did not. Returns true only if everything succeeded.
bool make_current_thread_realtime(const char* thread_name, int core, int priority);

}  // namespace tb::core

// clock.hpp
//
// One clock for the whole runtime: CLOCK_MONOTONIC in nanoseconds.
//
// Why not std::chrono::steady_clock? It is the same clock on Linux, but a
// plain int64_t is easier to store in fixed-size structs, log as raw bytes,
// and subtract without unit conversions sprinkled through the code.

#pragma once

#include <cstdint>
#include <ctime>

namespace tb::core {

using TimeNs = std::int64_t;

inline constexpr TimeNs kNsPerUs = 1'000;
inline constexpr TimeNs kNsPerMs = 1'000'000;
inline constexpr TimeNs kNsPerSec = 1'000'000'000;

// Current monotonic time. Never jumps backwards, unaffected by NTP or the
// wall clock being changed.
inline TimeNs now_ns() noexcept {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<TimeNs>(ts.tv_sec) * kNsPerSec + ts.tv_nsec;
}

inline constexpr double ns_to_ms(TimeNs ns) noexcept {
    return static_cast<double>(ns) / static_cast<double>(kNsPerMs);
}

}  // namespace tb::core

// latency_histogram.hpp
//
// A fixed-size latency histogram that is safe to update from a real-time
// thread: record() is a handful of integer operations, no allocation, no
// locks, no floating point.
//
// Buckets are 10 microseconds wide and cover 0 to 50 ms; anything slower
// lands in a final overflow bucket (and is still counted in max()).
// That covers both tick latency (tens of us) and the 20 ms packet period.
//
// Not thread-safe: one histogram per thread. Read it after the thread stops,
// or copy it out through a SeqLock if you need live numbers.

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "core/clock.hpp"

namespace tb::core {

class LatencyHistogram {
public:
    static constexpr TimeNs kBucketWidthNs = 10 * kNsPerUs;
    static constexpr std::size_t kBuckets = 5000;  // 5000 x 10 us = 50 ms

    void record(TimeNs latency_ns) noexcept {
        if (latency_ns < 0) {
            latency_ns = 0;
        }
        const auto index = static_cast<std::size_t>(latency_ns / kBucketWidthNs);
        ++buckets_[std::min(index, kBuckets)];  // index kBuckets = overflow
        ++count_;
        max_ns_ = std::max(max_ns_, latency_ns);
    }

    std::uint64_t count() const noexcept { return count_; }
    TimeNs max() const noexcept { return max_ns_; }

    // Upper edge of the bucket holding the p-th percentile (p in 0..100).
    // Reported as an upper bound, so the true value is never larger.
    TimeNs percentile(double p) const noexcept {
        if (count_ == 0) {
            return 0;
        }
        const auto target = static_cast<std::uint64_t>(
            std::max(1.0, (p / 100.0) * static_cast<double>(count_)));
        std::uint64_t seen = 0;
        for (std::size_t i = 0; i <= kBuckets; ++i) {
            seen += buckets_[i];
            if (seen >= target) {
                return i == kBuckets ? max_ns_
                                     : static_cast<TimeNs>(i + 1) * kBucketWidthNs;
            }
        }
        return max_ns_;
    }

    void print(const char* name) const {
        std::printf("%-28s n=%-8llu p50<=%7.3f ms  p99<=%7.3f ms  max=%7.3f ms\n",
                    name, static_cast<unsigned long long>(count_),
                    ns_to_ms(percentile(50)), ns_to_ms(percentile(99)),
                    ns_to_ms(max_ns_));
    }

private:
    std::array<std::uint64_t, kBuckets + 1> buckets_{};
    std::uint64_t count_ = 0;
    TimeNs max_ns_ = 0;
};

}  // namespace tb::core

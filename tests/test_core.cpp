// test_core.cpp — lock-free primitives and the latency histogram.

#include <thread>

#include "core/latency_histogram.hpp"
#include "core/mailbox.hpp"
#include "core/seqlock.hpp"
#include "core/spsc_ring.hpp"
#include "test_framework.hpp"

using namespace tb::core;

// ---- SpscRing ---------------------------------------------------------------

TEST(ring_push_pop_in_order) {
    SpscRing<int, 4> ring;
    CHECK(!ring.try_pop().has_value());
    CHECK(ring.try_push(1));
    CHECK(ring.try_push(2));
    CHECK_EQ(ring.try_pop().value(), 1);
    CHECK_EQ(ring.try_pop().value(), 2);
    CHECK(!ring.try_pop().has_value());
}

TEST(ring_refuses_when_full) {
    SpscRing<int, 4> ring;
    for (int i = 0; i < 4; ++i) CHECK(ring.try_push(i));
    CHECK(!ring.try_push(99));  // full: refused, nothing overwritten
    CHECK_EQ(ring.try_pop().value(), 0);
    CHECK(ring.try_push(4));    // one slot free again
}

TEST(ring_two_threads_deliver_everything_in_order) {
    SpscRing<std::uint32_t, 1024> ring;
    constexpr std::uint32_t kCount = 200'000;
    std::thread producer([&] {
        for (std::uint32_t i = 0; i < kCount;) {
            if (ring.try_push(i)) ++i;
        }
    });
    std::uint32_t expected = 0;
    bool in_order = true;
    while (expected < kCount) {
        if (auto v = ring.try_pop()) {
            in_order = in_order && (*v == expected);
            ++expected;
        }
    }
    producer.join();
    CHECK(in_order);
}

// ---- Mailbox ----------------------------------------------------------------

TEST(mailbox_reader_gets_newest_value) {
    Mailbox<int> box;
    int out = -1;
    CHECK(!box.read_latest(out));  // nothing published yet
    box.publish(1);
    box.publish(2);
    box.publish(3);
    CHECK(box.read_latest(out));
    CHECK_EQ(out, 3);              // 1 and 2 were skipped, by design
    CHECK(!box.read_latest(out));  // nothing new...
    CHECK_EQ(out, 3);              // ...but the last value is still returned
}

TEST(mailbox_two_threads_never_go_backwards) {
    Mailbox<std::uint64_t> box;
    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (std::uint64_t i = 1; i <= 200'000; ++i) box.publish(i);
        done = true;
    });
    std::uint64_t last = 0;
    bool monotonic = true;
    while (!done) {
        std::uint64_t v = 0;
        box.read_latest(v);
        monotonic = monotonic && v >= last;
        last = v;
    }
    writer.join();
    std::uint64_t final_value = 0;
    box.read_latest(final_value);
    CHECK(monotonic);
    CHECK_EQ(final_value, 200'000u);
}

// ---- SeqLock ----------------------------------------------------------------

struct Pair {
    std::uint64_t a;
    std::uint64_t b;  // writer always keeps b == a * 2
};

TEST(seqlock_reader_never_sees_a_torn_value) {
    SeqLock<Pair> lock;
    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (std::uint64_t i = 0; i < 200'000; ++i) lock.store({i, i * 2});
        done = true;
    });
    bool consistent = true;
    while (!done) {
        const Pair p = lock.load();
        consistent = consistent && (p.b == p.a * 2);
    }
    writer.join();
    CHECK(consistent);
}

// ---- LatencyHistogram -------------------------------------------------------

TEST(histogram_percentiles_are_upper_bounds) {
    LatencyHistogram h;
    for (int i = 0; i < 99; ++i) h.record(15 * kNsPerUs);  // bucket 10-20 us
    h.record(3 * kNsPerMs);                                // one slow tick
    CHECK_EQ(h.count(), 100u);
    CHECK_EQ(h.percentile(50), 20 * kNsPerUs);
    CHECK_EQ(h.max(), 3 * kNsPerMs);
    CHECK(h.percentile(100) >= 3 * kNsPerMs);
}

TEST(histogram_overflow_bucket_reports_max) {
    LatencyHistogram h;
    h.record(80 * kNsPerMs);  // beyond the 50 ms range
    CHECK_EQ(h.percentile(99), 80 * kNsPerMs);
}

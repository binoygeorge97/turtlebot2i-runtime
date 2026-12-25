// Tests for src/telemetry/shm_history.hpp: the shared-memory topic that
// keeps the last N values, so a reader can see every one.

#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "control/messages.hpp"
#include "telemetry/base_publisher.hpp"
#include "telemetry/shm_history.hpp"
#include "telemetry/topics.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::telemetry;

namespace {

struct Item {
    static constexpr std::uint32_t kVersion = 3;
    std::uint64_t number = 0;
    std::uint64_t copy = 0;       // always equal to number: a torn read would show
    std::uint64_t filler[14] = {};
};

struct ScratchName {
    std::string name;
    explicit ScratchName(const char* tag) {
        name = "/tbhist_" + std::to_string(::getpid()) + "_" + tag;
        ::shm_unlink(name.c_str());
    }
    ~ScratchName() { ::shm_unlink(name.c_str()); }
    const char* c_str() const { return name.c_str(); }
};

Item item(std::uint64_t n) {
    Item i;
    i.number = n;
    i.copy = n;
    return i;
}

}  // namespace

TEST(history_reader_gets_every_value_in_order) {
    ScratchName topic("order");
    ShmHistoryWriter<Item, 8> writer;
    ShmHistoryReader<Item, 8> reader;
    CHECK(!reader.open(topic.c_str()));   // nothing there yet
    CHECK(writer.open(topic.c_str()));
    writer.push(item(1));                 // before the reader attached: not for it
    CHECK(reader.open(topic.c_str()));

    std::vector<std::uint64_t> seen;
    const auto take = [&](const Item& i) { seen.push_back(i.number); };
    CHECK_EQ(reader.read_new(take), 0u);
    CHECK(seen.empty());

    // Two values pushed back to back, the case a newest-value topic loses.
    writer.push(item(2));
    writer.push(item(3));
    CHECK_EQ(reader.read_new(take), 0u);
    CHECK_EQ(seen.size(), 2u);
    CHECK_EQ(seen[0], 2u);
    CHECK_EQ(seen[1], 3u);
    CHECK_EQ(reader.read_new(take), 0u);  // nothing twice
    CHECK_EQ(seen.size(), 2u);
}

TEST(history_reader_reports_what_it_lost_when_it_stayed_away) {
    ScratchName topic("lost");
    ShmHistoryWriter<Item, 8> writer;
    ShmHistoryReader<Item, 8> reader;
    CHECK(writer.open(topic.c_str()));
    CHECK(reader.open(topic.c_str()));
    for (std::uint64_t n = 1; n <= 20; ++n) writer.push(item(n));

    std::vector<std::uint64_t> seen;
    const std::uint64_t lost = reader.read_new([&](const Item& i) { seen.push_back(i.number); });
    // Only the newest N - 1 are safe to read; the rest are counted as lost.
    CHECK_EQ(seen.size(), 7u);
    CHECK_EQ(lost, 13u);
    CHECK_EQ(seen.front(), 14u);
    CHECK_EQ(seen.back(), 20u);
}

TEST(history_survives_a_writer_restart_and_refuses_a_second_writer) {
    ScratchName topic("restart");
    ShmHistoryReader<Item, 8> reader;
    std::vector<std::uint64_t> seen;
    const auto take = [&](const Item& i) { seen.push_back(i.number); };
    {
        ShmHistoryWriter<Item, 8> writer;
        CHECK(writer.open(topic.c_str()));
        ShmHistoryWriter<Item, 8> second;
        CHECK(!second.open(topic.c_str()));   // one writer at a time
        second.push(item(99));                // and a failed open makes push harmless
        CHECK(reader.open(topic.c_str()));
        writer.push(item(1));
    }
    ShmHistoryWriter<Item, 8> again;          // the drive program was restarted
    CHECK(again.open(topic.c_str()));
    again.push(item(2));
    CHECK_EQ(reader.read_new(take), 0u);      // the attached reader keeps its place
    CHECK_EQ(seen.size(), 2u);
    CHECK_EQ(seen[0], 1u);
    CHECK_EQ(seen[1], 2u);

    ShmHistoryReader<Item, 16> other_size;
    CHECK(!other_size.open(topic.c_str()));   // built with a different N: refuse
}

TEST(history_reader_keeps_up_with_a_fast_writer) {
    ScratchName topic("fast");
    ShmHistoryWriter<Item, 1024> writer;
    ShmHistoryReader<Item, 1024> reader;
    CHECK(writer.open(topic.c_str()));
    CHECK(reader.open(topic.c_str()));

    constexpr std::uint64_t kCount = 300'000;
    std::atomic<bool> done{false};
    std::thread producer([&] {
        for (std::uint64_t n = 1; n <= kCount; ++n) {
            writer.push(item(n));
            if (n % 64 == 0) std::this_thread::yield();
        }
        done = true;
    });

    std::uint64_t received = 0, lost = 0, previous = 0;
    bool torn = false, out_of_order = false;
    const auto take = [&](const Item& i) {
        if (i.number != i.copy) torn = true;
        if (i.number <= previous) out_of_order = true;
        previous = i.number;
        ++received;
    };
    while (!done) lost += reader.read_new(take);
    lost += reader.read_new(take);
    producer.join();

    CHECK(!torn);
    CHECK(!out_of_order);
    CHECK_EQ(received + lost, kCount);   // every value either arrived or was counted
    CHECK_EQ(previous, kCount);
}

TEST(base_publisher_keeps_every_tick_in_the_history) {
    const std::string prefix = "tbhist" + std::to_string(::getpid());
    const TopicName newest(prefix.c_str(), "base");
    const TopicName log(prefix.c_str(), "base_log");
    ::shm_unlink(newest.c_str());
    ::shm_unlink(log.c_str());
    {
        BasePublisher publisher;
        CHECK(publisher.open(prefix.c_str()));
        ShmHistoryReader<BaseSample, kBaseHistory> history;
        ShmReader<BaseSample> latest;
        CHECK(history.open(log.c_str()));
        CHECK(latest.open(newest.c_str()));

        control::BaseState state;
        for (std::uint64_t tick = 1; tick <= 3; ++tick) {   // three ticks with no pause between
            state.tick = tick;
            state.stamp_ns = static_cast<std::int64_t>(tick) * 20'000'000;
            state.v_out_m_s = 0.1 * static_cast<double>(tick);
            publisher.publish(state);
        }
        std::vector<BaseSample> seen;
        CHECK_EQ(history.read_new([&](const BaseSample& s) { seen.push_back(s); }), 0u);
        CHECK_EQ(seen.size(), 3u);
        CHECK_EQ(seen[0].tick, 1u);
        CHECK_NEAR(seen[1].v_target_m_s, 0.2, 1e-12);
        CHECK_EQ(seen[2].tick, 3u);

        BaseSample newest_sample;
        CHECK(latest.load(newest_sample));   // the viewer's topic still has the newest
        CHECK_EQ(newest_sample.tick, 3u);
    }
    ::shm_unlink(newest.c_str());
    ::shm_unlink(log.c_str());
}

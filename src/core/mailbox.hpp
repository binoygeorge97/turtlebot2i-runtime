// mailbox.hpp
//
// A "latest value" mailbox: one writer, one reader, the reader always gets
// the newest complete value and the writer never waits.
//
// This is the classic triple buffer. There are three slots:
//
//   write slot  : owned by the writer, being filled
//   middle slot : the most recently published value, owned by nobody
//   read slot   : owned by the reader, being read
//
// publish() fills the write slot, then atomically swaps it with the middle
// slot. read_latest() atomically swaps the read slot with the middle slot if
// the middle holds something new. Neither side ever touches the slot the
// other side owns, so no locks are needed and neither side can block.
//
// Use this when only the newest value matters and old ones can be skipped:
// the operator's latest motion command, the newest camera frame index, the
// newest detection results.

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace tb::core {

template <typename T>
class Mailbox {
    static_assert(std::is_trivially_copyable_v<T>,
                  "Mailbox values are copied by value; keep them plain data");

public:
    // Writer side.
    void publish(const T& value) noexcept {
        slots_[write_index_] = value;
        // Hand our freshly written slot to the middle, mark it fresh, and take
        // whatever slot was in the middle as our next write slot.
        const std::uint8_t previous_middle =
            middle_.exchange(static_cast<std::uint8_t>(write_index_ | kFreshBit),
                             std::memory_order_acq_rel);
        write_index_ = previous_middle & kIndexMask;
    }

    // Reader side. Copies the newest value into `out` and returns true if a
    // new value arrived since the last call. If nothing new arrived, `out`
    // receives the previous value again and the function returns false.
    bool read_latest(T& out) noexcept {
        if ((middle_.load(std::memory_order_relaxed) & kFreshBit) != 0) {
            const std::uint8_t previous_middle =
                middle_.exchange(read_index_, std::memory_order_acq_rel);
            read_index_ = previous_middle & kIndexMask;
            out = slots_[read_index_];
            return true;
        }
        out = slots_[read_index_];
        return false;
    }

private:
    static constexpr std::uint8_t kIndexMask = 0b011;
    static constexpr std::uint8_t kFreshBit = 0b100;

    std::array<T, 3> slots_{};
    std::uint8_t write_index_ = 0;             // writer-owned
    std::atomic<std::uint8_t> middle_{1};      // shared: index plus fresh bit
    std::uint8_t read_index_ = 2;              // reader-owned
};

}  // namespace tb::core

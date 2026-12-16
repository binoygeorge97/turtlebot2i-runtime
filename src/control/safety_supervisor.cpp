// safety_supervisor.cpp — see safety_supervisor.hpp.

#include "control/safety_supervisor.hpp"

#include <cstdio>

namespace tb::control {

void SafetySupervisor::update(const kobuki::BasicSensorData& s) noexcept {
    std::uint16_t now = kFaultNone;
    if (s.bumper != 0) now |= kFaultBumper;
    if (s.cliff != 0) now |= kFaultCliff;
    if (s.wheel_drop != 0) now |= kFaultWheelDrop;
    if (s.over_current != 0) now |= kFaultOverCurrent;

    // The overrun fault has no sensor; keep it active while it is latched.
    active_ = static_cast<std::uint16_t>(now | (active_ & kFaultControlOverrun));
    latched_ |= now;
}

void SafetySupervisor::report_tick_timing(bool overran) noexcept {
    consecutive_overruns_ = overran ? consecutive_overruns_ + 1 : 0;
    if (consecutive_overruns_ >= kOverrunsToLatch) {
        latched_ |= kFaultControlOverrun;
    }
    // Once the loop is back on time, the cause is gone (the latch stays).
    if (!overran) {
        active_ &= static_cast<std::uint16_t>(~kFaultControlOverrun);
    } else if (consecutive_overruns_ >= kOverrunsToLatch) {
        active_ |= kFaultControlOverrun;
    }
}

bool SafetySupervisor::clear_latched() noexcept {
    if (active_ != kFaultNone) {
        return false;  // e.g. bumper still pressed
    }
    latched_ = kFaultNone;
    consecutive_overruns_ = 0;
    return true;
}

const char* describe_faults(std::uint16_t faults, char* buffer, std::size_t size) {
    if (size == 0) {
        return buffer;
    }
    if (faults == kFaultNone) {
        std::snprintf(buffer, size, "none");
        return buffer;
    }
    std::snprintf(buffer, size, "%s%s%s%s%s",
                  (faults & kFaultBumper) ? "BUMPER " : "",
                  (faults & kFaultCliff) ? "CLIFF " : "",
                  (faults & kFaultWheelDrop) ? "WHEEL_DROP " : "",
                  (faults & kFaultOverCurrent) ? "OVER_CURRENT " : "",
                  (faults & kFaultControlOverrun) ? "OVERRUN " : "");
    return buffer;
}

}  // namespace tb::control

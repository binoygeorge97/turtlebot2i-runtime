// safety_supervisor.hpp
//
// Decides, every control tick, whether the base is allowed to move.
//
// Rules (phase 1):
//   * Bumper pressed, cliff seen, wheel lifted, motor over-current:
//       stop on this very tick and LATCH the fault.
//   * A latched fault stays latched after the cause goes away. The robot only
//     moves again after an explicit clear_latched() from the operator, and the
//     clear is refused while any cause is still present.
//   * Repeated control-loop overruns latch too: if the loop cannot keep time,
//     it should not be driving.
//   * So do a stalled wheel and a runaway wheel, reported by the speed
//     correction (see speed_corrector.hpp).
//
// Deliberately simple and pure: it looks only at the data passed in, owns no
// threads or clocks, and is fully unit tested.

#pragma once

#include <cstdint>

#include "control/messages.hpp"
#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

class SafetySupervisor {
public:
    // How many overruns in a row latch kFaultControlOverrun.
    static constexpr int kOverrunsToLatch = 3;

    // Feed the sensor block from the latest packet.
    void update(const kobuki::BasicSensorData& sensors) noexcept;

    // Tell the supervisor whether the last tick finished on time.
    void report_tick_timing(bool overran) noexcept;

    // Tell the supervisor what the speed correction sees: a wheel that will
    // not turn, or one running away. Either latches like a sensor fault.
    void report_drive(bool wheel_stalled, bool overspeed) noexcept;

    // True when no fault is latched.
    bool motion_allowed() const noexcept { return latched_ == kFaultNone; }

    // Operator request to resume. Succeeds only if nothing is active right
    // now; returns whether the latch was cleared.
    bool clear_latched() noexcept;

    std::uint16_t active() const noexcept { return active_; }
    std::uint16_t latched() const noexcept { return latched_; }

private:
    std::uint16_t active_ = kFaultNone;
    std::uint16_t latched_ = kFaultNone;
    int consecutive_overruns_ = 0;
};

}  // namespace tb::control

// base_controller.hpp
//
// The decision made once per Kobuki packet (every 20 ms):
//
//   1. Feed the sensors to the SafetySupervisor.
//   2. If a fault is latched           -> command zero immediately.
//   3. Else if the operator's command
//      is older than kStaleAfter       -> ramp towards zero.
//   4. Else                             -> ramp towards the requested velocity.
//   5. Correct for the wheels running slower than commanded, using the
//      encoders (DriveCorrector). A wheel that will not turn, or runs away,
//      latches a fault like a bumper does.
//   6. Convert (v, w) to the Kobuki's speed + radius form.
//
// "Ramp" means acceleration limits: the commanded speed changes by at most
// max_accel * dt per tick, which protects the gearbox and keeps the robot
// from tipping. Safety stops skip the ramp on purpose.
//
// This class does no I/O and reads no clock: time is passed in. That makes
// the whole control decision deterministic and replayable in tests.

#pragma once

#include "control/drive_corrector.hpp"
#include "control/messages.hpp"
#include "control/safety_supervisor.hpp"
#include "core/clock.hpp"
#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

struct BaseLimits {
    double max_v_m_s = 0.5;          // Kobuki tops out near 0.7 m/s
    double max_w_rad_s = 2.0;
    double max_accel_m_s2 = 1.0;
    double max_alpha_rad_s2 = 4.0;
    core::TimeNs stale_after_ns = 100 * core::kNsPerMs;

    // Use the encoders to make the wheels reach the requested speed. The
    // command sent to a wheel may then be larger than the requested speed
    // (by a bounded amount, see speed_corrector.hpp) but never larger than
    // max_wheel_command_m_s.
    bool speed_correction = true;
    double max_wheel_command_m_s = 0.7;
};

class BaseController {
public:
    explicit BaseController(BaseLimits limits = {}) : limits_(limits) {}

    // One control tick. `latest` is the newest operator command known (its
    // stamp_ns says how old it is). Returns the full state for this tick,
    // including the wire command to send.
    BaseState tick(const kobuki::Feedback& feedback,
                   const MotionCommand& latest,
                   core::TimeNs now_ns) noexcept;

    SafetySupervisor& safety() noexcept { return safety_; }
    const BaseLimits& limits() const noexcept { return limits_; }
    const DriveCorrector& drive() const noexcept { return drive_; }

private:
    BaseLimits limits_;
    SafetySupervisor safety_;
    DriveCorrector drive_;

    double v_ = 0.0;               // last commanded velocity (after limits)
    double w_ = 0.0;
    core::TimeNs last_tick_ns_ = 0;
    std::uint64_t tick_count_ = 0;
    kobuki::BasicSensorData last_sensors_{};
    kobuki::Inertial last_inertial_{};
};

}  // namespace tb::control

// drive_corrector.hpp
//
// Everything needed to make the base do what it is told, in one object:
//
//   observe()  every packet: wheel speeds from the encoders, heading from
//              the raw gyro (offset learned whenever the robot is at rest)
//   correct()  turns the wanted body velocity into the velocity to command,
//              with one SpeedCorrector per wheel
//
// Used by the runtime's BaseController and by the kobuki_wheel_test tool, so
// both drive with exactly the same code. Pure: no I/O, no clock.

#pragma once

#include "control/odometry.hpp"
#include "control/speed_corrector.hpp"
#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

struct DriveCommand {
    double v_m_s = 0.0;    // what to put on the wire, as body velocity
    double w_rad_s = 0.0;
    bool closed_loop = false;  // false: no usable measurement, passed through
};

class DriveCorrector {
public:
    explicit DriveCorrector(SpeedCorrectorConfig config = {}) : left_(config), right_(config) {}

    // Feed every feedback packet that has the basic sensor block.
    // `commanding_zero` must be true only while zero velocity is being sent.
    void observe(const kobuki::Feedback& feedback, bool commanding_zero) noexcept;

    // Call once per observe(). `wheel_limit_m_s` caps the size of each
    // wheel's command. Returns zero if a wheel is stalled or overspeeding;
    // the fault stays set until reset().
    DriveCommand correct(double v_target_m_s, double w_target_rad_s,
                         double wheel_limit_m_s) noexcept;

    bool stalled() const noexcept { return left_.stalled() || right_.stalled(); }
    bool overspeed() const noexcept { return left_.overspeed() || right_.overspeed(); }

    // Forget the correction and the faults. Odometry and heading carry on.
    void reset() noexcept;

    const WheelOdometry& wheels() const noexcept { return wheels_; }
    const GyroHeading& gyro() const noexcept { return gyro_; }
    GyroHeading& gyro() noexcept { return gyro_; }

private:
    WheelOdometry wheels_;
    GyroHeading gyro_;
    SpeedCorrector left_;
    SpeedCorrector right_;
    bool fresh_ = false;  // an observe() has happened since the last correct()
};

}  // namespace tb::control

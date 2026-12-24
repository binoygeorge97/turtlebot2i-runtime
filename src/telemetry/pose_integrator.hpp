// pose_integrator.hpp
//
// Dead reckoning: turns "how far have the wheels rolled" and "which way are
// we facing" into a position on the floor.
//
// Each tick the robot has moved a small distance d while turning by a small
// angle. We place that step along the heading half-way through the turn:
//
//   x += d * cos(heading + turn/2)
//   y += d * sin(heading + turn/2)
//
// The heading comes from the gyro once its offset has been measured
// (BaseState::gyro_calibrated). Until then, and on a base that sends no raw
// gyro data, it comes from the difference between the two wheel speeds,
// which is worse (wheels slip when turning) but far better than nothing.
//
// Pure: no clock, no I/O. Errors add up over distance; nothing here corrects
// them. That is a later job for scan matching against the map.

#pragma once

#include <cmath>
#include <cstdint>

namespace tb::telemetry {

class PoseIntegrator {
public:
    struct Input {
        std::int64_t stamp_ns = 0;      // when the tick ran
        double distance_m = 0.0;        // mean wheel travel, running total
        bool gyro_calibrated = false;
        double gyro_heading_deg = 0.0;  // running total, + is left
        double w_encoders_rad_s = 0.0;  // turn rate from the wheel encoders
    };

    void update(const Input& in) noexcept {
        if (!have_last_) {
            have_last_ = true;
            last_ = in;
            return;
        }
        const double dt = static_cast<double>(in.stamp_ns - last_.stamp_ns) * 1e-9;
        double step = in.distance_m - last_.distance_m;
        double turn = 0.0;
        if (in.gyro_calibrated && last_.gyro_calibrated) {
            turn = (in.gyro_heading_deg - last_.gyro_heading_deg) * kRadPerDeg;
        } else if (dt > 0.0 && dt < kMaxGapS) {
            turn = in.w_encoders_rad_s * dt;
        }
        // A jump no robot can make means the source restarted: do not follow it.
        if (std::abs(step) > kMaxStepM) step = 0.0;
        if (std::abs(turn) > kMaxTurnRad) turn = 0.0;

        const double mid = heading_ + 0.5 * turn;
        x_ += step * std::cos(mid);
        y_ += step * std::sin(mid);
        heading_ += turn;
        last_ = in;
    }

    double x_m() const noexcept { return x_; }
    double y_m() const noexcept { return y_; }
    double heading_rad() const noexcept { return heading_; }  // unwrapped

    void reset() noexcept { *this = PoseIntegrator{}; }

    static constexpr double kMaxGapS = 0.5;
    static constexpr double kMaxStepM = 0.10;    // per tick; the Kobuki's top speed gives 0.014
    static constexpr double kMaxTurnRad = 0.5;   // per tick; its top turn rate gives 0.06

private:
    static constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;

    bool have_last_ = false;
    Input last_{};
    double x_ = 0.0;
    double y_ = 0.0;
    double heading_ = 0.0;
};

}  // namespace tb::telemetry

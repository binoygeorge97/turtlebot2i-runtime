// odometry.hpp
//
// What the robot is actually doing, worked out from its own sensors:
//
//   WheelOdometry  encoder ticks -> wheel speeds and distance
//   GyroHeading    raw gyro      -> heading, with the gyro's offset removed
//
// Both are pure: they look only at the data passed in and use the base's own
// timestamp for dt, so replaying the same packets gives the same answer.
//
// Why they exist. Measured on this robot on 2026-12-23/24:
//   * Asked for 100 mm/s, the base ran at 55-75 mm/s. Its own speed loop
//     settles short of the target, so we need the true speed to correct it.
//   * Standing still, the base's heading drifted 0.11-0.28 deg/s, because it
//     integrates a gyro whose zero offset it does not remove. The offset
//     changes between power-ups, so it has to be measured at each start.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

// ---- Wheel speeds from the encoders ------------------------------------------

class WheelOdometry {
public:
    // Feed the sensor block of every packet.
    void update(const kobuki::BasicSensorData& sensors) noexcept;

    // False until two packets a sensible time apart have been seen, and again
    // after a gap in the stream. Speeds are zero while invalid.
    bool valid() const noexcept { return valid_; }

    double left_m_s() const noexcept { return left_; }
    double right_m_s() const noexcept { return right_; }
    double v_m_s() const noexcept { return 0.5 * (left_ + right_); }
    double w_rad_s() const noexcept { return (right_ - left_) / kobuki::kWheelBaseM; }

    // Seconds covered by the last update (0 when it was not usable).
    double dt_s() const noexcept { return dt_s_; }

    // Distance each wheel has rolled since construction or reset(), unfiltered.
    double left_distance_m() const noexcept { return left_distance_; }
    double right_distance_m() const noexcept { return right_distance_; }
    double distance_m() const noexcept { return 0.5 * (left_distance_ + right_distance_); }

    // True when neither encoder moved in the last update.
    bool stationary() const noexcept { return valid_ && stationary_; }

    void reset() noexcept { *this = WheelOdometry{}; }

    // At 70 mm/s a wheel gives about 16 ticks per packet, so one packet's
    // speed is only good to about 6%. A light low-pass (time constant about
    // 60 ms at 50 Hz) smooths that without adding much lag.
    static constexpr double kFilterAlpha = 0.3;
    // A gap longer than this means packets were lost: start again.
    static constexpr int kMaxGapMs = 200;

private:
    bool have_last_ = false;
    bool valid_ = false;
    bool stationary_ = false;
    std::uint16_t last_stamp_ms_ = 0;
    std::uint16_t last_left_ = 0;
    std::uint16_t last_right_ = 0;
    double left_ = 0.0;
    double right_ = 0.0;
    double dt_s_ = 0.0;
    double left_distance_ = 0.0;
    double right_distance_ = 0.0;
};

// ---- Heading from the raw gyro -------------------------------------------------

class GyroHeading {
public:
    // Feed every packet. `at_rest` must be true only when we are commanding
    // zero AND the wheels are not turning; the offset is learned only then.
    // `dt_s` is the time this packet covers (WheelOdometry::dt_s()).
    void update(const kobuki::Feedback& feedback, double dt_s, bool at_rest) noexcept;

    // True once an offset has been measured. Heading is held at 0 until then.
    bool calibrated() const noexcept { return calibrated_; }

    // False when the packet stream carries no raw gyro block (seen on this
    // robot until the Kobuki was power-cycled).
    bool gyro_present() const noexcept { return gyro_present_; }

    double bias_deg_s() const noexcept { return bias_; }
    double rate_deg_s() const noexcept { return rate_; }     // offset removed
    double heading_deg() const noexcept { return heading_; } // unwrapped, + is left

    void reset_heading() noexcept { heading_ = 0.0; }

    // Offset learning works on windows of this many samples (about 0.5 s).
    static constexpr std::size_t kWindow = 50;
    // A window is used only if every sample is within this of the window's
    // mean. Sensor noise at rest is about +-0.3 deg/s; someone turning the
    // robot by hand is several deg/s, and must not be learned as offset.
    static constexpr double kMaxSpreadDegS = 1.0;
    // The first 1 / kBlend windows are averaged equally; after that each
    // new one is blended in with this weight.
    static constexpr double kBlend = 0.2;

private:
    bool calibrated_ = false;
    bool gyro_present_ = false;
    double bias_ = 0.0;
    double rate_ = 0.0;
    double heading_ = 0.0;

    std::array<double, kWindow> window_{};
    std::size_t window_count_ = 0;
    int windows_used_ = 0;
};

}  // namespace tb::control

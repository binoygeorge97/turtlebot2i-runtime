// speed_corrector.hpp
//
// Makes one wheel actually reach the speed we ask for.
//
// Measured on this robot: the wheel runs about 25-45 mm/s slower than the
// command (100 asked -> 55-75 real, 50 asked -> about 22 real). We close a
// second, slower loop around the base's own one:
//
//   command = target + kp * error + integral(ki * error)       error = target - measured
//
// With no error the command equals the target, so if this class is switched
// off or has no measurement, the robot behaves exactly as before.
//
// It can only ever ask for a bounded amount more than the target, and it
// reports two faults instead of pushing harder:
//
//   stalled    we are asking for speed and the wheel is not turning: jammed
//              wheel, robot against a wall, or an encoder that stopped
//              counting. All look the same from here and all mean stop.
//   overspeed  the wheel is going much faster than it was recently asked to.
//
// One instance per wheel. Pure: no I/O, no clock.

#pragma once

namespace tb::control {

struct SpeedCorrectorConfig {
    double kp = 0.5;
    double ki = 6.0;                 // per second
    // How long a wheel takes to follow a change of command (time constant,
    // base plus our speed filter). The error is measured against the target
    // delayed by this much.
    double response_s = 0.15;

    // Below this target the wheel is left uncorrected (plain pass-through).
    double min_target_m_s = 0.02;

    // The command never exceeds max(boost_ratio * |target|, |target| + boost_floor)
    // in size, never exceeds the caller's limit, and never has the opposite
    // sign to the target.
    double max_boost_ratio = 2.0;
    double boost_floor_m_s = 0.05;

    // Stall: measured below stall_ratio * target for stall_time in a row.
    double stall_ratio = 0.25;
    double stall_time_s = 0.6;

    // Overspeed: measured above overspeed_ratio * R + overspeed_margin for
    // overspeed_time in a row, where R is the largest target of the recent
    // past. R falls at overspeed_decay, so a wheel that is still coasting
    // down after the target dropped is not called a runaway.
    double overspeed_ratio = 1.5;
    double overspeed_margin_m_s = 0.03;
    double overspeed_time_s = 0.5;
    double overspeed_decay_m_s2 = 0.5;
};

class SpeedCorrector {
public:
    explicit SpeedCorrector(SpeedCorrectorConfig config = {}) : config_(config) {}

    // One step. `limit_m_s` is the largest command size the caller allows
    // (its hard speed cap); the result always respects it. With
    // `measurement_valid` false the result is simply the target, clamped.
    double update(double target_m_s, double measured_m_s, bool measurement_valid,
                  double dt_s, double limit_m_s) noexcept;

    bool stalled() const noexcept { return stalled_; }
    bool overspeed() const noexcept { return overspeed_; }
    double integral_m_s() const noexcept { return integral_; }

    // Forget the integral and both faults.
    void reset() noexcept;

private:
    SpeedCorrectorConfig config_;
    double integral_ = 0.0;
    double expected_ = 0.0;  // the target, delayed like the wheel is
    double recent_peak_ = 0.0;
    double stall_timer_ = 0.0;
    double overspeed_timer_ = 0.0;
    bool stalled_ = false;
    bool overspeed_ = false;
};

}  // namespace tb::control

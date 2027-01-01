// base_model.hpp
//
// A pretend Kobuki that misbehaves the way the real one does, for tests and
// for the fake_kobuki simulator. Pure: step it with a command and a time
// step, read back the packets it would send. No I/O, no clock.
//
// What it copies from the real robot (measured 2026-12-23/24):
//   * A wheel runs slower than commanded by a roughly fixed amount: about
//     30 mm/s with the wheels in the air, up to 46 mm/s on the floor. The
//     shortfall shrinks slowly while the wheel keeps running (about 10% per
//     second). Below the shortfall the wheel does not turn at all.
//   * Speed changes take roughly 0.1-0.2 s.
//   * Turning answers later than that. Fitted to six floor runs
//     (2026-12-26/27), the turn rate the wheels give follows the turn rate
//     the drive program asked for like a 0.18 s lag after 0.08 s in which
//     nothing happens: about a quarter of a second late in all, with the
//     drive program's own wheel corrections in the loop. floor_turn_lag()
//     below sets response_s and command_delay_s so that the same fit on this
//     model, driven by the same program, also comes out a quarter of a second
//     late, and so that MPC without knowledge of the lag overshoots its swing
//     limit here as it did on the floor (15.3 and 8.4 degrees here, 15.5 and
//     8.3 there). It is off by default, so older tests see the robot they
//     were written for.
//   * The raw gyro has a constant offset that the base does not remove, so
//     the base's own heading drifts while standing still.
//   * On the floor the two wheels are not twins. Driving "straight" by the
//     encoders crept 0.4-1.2 degrees left per 20 cm, and a turn the encoders
//     called 10 degrees was about 9 by the gyro. Three switches copy that:
//     one wheel can be slower to get going (left_shortfall_extra_m_s), one
//     can cover more ground per encoder tick (right_ground_scale), and a
//     turn can lose part of its rotation to tyre scrub (turn_scrub). All
//     three are off by default.
//
// It is a stand-in, not a fitted model. It is good for checking that the
// control code does the right thing; the real robot has the last word.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "drivers/kobuki/protocol.hpp"

namespace tb::sim {

struct BaseModelConfig {
    bool ideal = false;                // wheels do exactly what is commanded
    double shortfall_m_s = 0.030;      // how much slower than commanded
    double shortfall_decay_per_s = 0.11;
    double response_s = 0.08;          // time constant of a speed change
    double command_delay_s = 0.0;      // a command starts to act this long after it arrives
    bool has_gyro = true;              // send the raw gyro block
    double gyro_bias_deg_s = -0.27;
    double gyro_noise_deg_s = 0.15;    // peak, uniform

    // Differences between the wheels and between encoders and the floor.
    double left_shortfall_extra_m_s = 0.0;  // left wheel's shortfall is this much larger
    double right_ground_scale = 1.0;        // ground covered per encoder tick, right wheel
    double turn_scrub = 0.0;                // share of a turn the tyres lose (0.1 = 10%)
};

// The turning lag measured on the floor: see the note at the top. These are
// not the fitted 0.18 s and 0.08 s themselves, because the drive program's
// wheel corrections add their own delay on top of the model's.
inline void floor_turn_lag(BaseModelConfig& c) noexcept {
    c.response_s = 0.26;
    c.command_delay_s = 0.04;
}

class WheelModel {
public:
    // Advance by dt with the given commanded speed. Returns the new speed.
    double step(double command, double dt, const BaseModelConfig& c, bool jammed,
                double extra_shortfall = 0.0) noexcept {
        const double shortfall = c.shortfall_m_s + extra_shortfall;
        double target = 0.0;
        if (std::abs(command) < 1e-6) {
            made_up_ = 0.0;
        } else {
            const double direction = command > 0.0 ? 1.0 : -1.0;
            const double error = std::abs(command) - speed_ * direction;
            made_up_ = std::clamp(made_up_ + c.shortfall_decay_per_s * error * dt, 0.0, shortfall);
            target = direction * std::max(0.0, std::abs(command) - shortfall + made_up_);
        }
        if (c.ideal) {
            speed_ = command;
        } else {
            speed_ += (target - speed_) * std::min(1.0, dt / c.response_s);
        }
        if (jammed) speed_ = 0.0;
        return speed_;
    }
    double speed() const noexcept { return speed_; }

private:
    double speed_ = 0.0;
    double made_up_ = 0.0;  // part of the shortfall the base has recovered
};

// Inverse of kobuki::to_base_control: what each wheel is being asked to do.
inline void wheel_commands(const kobuki::BaseControl& cmd, double& left, double& right) noexcept {
    const double speed = cmd.speed_mm_s / 1000.0;
    const double half_base = kobuki::kWheelBaseM / 2.0;
    double v = 0.0;
    double w = 0.0;
    if (cmd.radius_mm == 0) {                                // straight
        v = speed;
    } else if (cmd.radius_mm == 1 || cmd.radius_mm == -1) {  // spin in place
        w = (cmd.radius_mm > 0 ? 1.0 : -1.0) * speed / half_base;
    } else {                                                 // arc; speed is the outer wheel
        const double r = cmd.radius_mm / 1000.0;
        w = speed / (r > 0 ? r + half_base : r - half_base);
        v = w * r;
    }
    left = v - w * half_base;
    right = v + w * half_base;
}

class BaseModel {
public:
    explicit BaseModel(BaseModelConfig config = {}) : config_(config) {}

    void command(const kobuki::BaseControl& cmd) noexcept { command_ = cmd; }

    // Things that can go wrong, switchable at any time.
    void jam_left_wheel(bool on) noexcept { jam_left_ = on; }
    void freeze_encoders(bool on) noexcept { freeze_encoders_ = on; }
    void set_bumper(std::uint8_t bits) noexcept { bumper_ = bits; }
    void set_cliff(std::uint8_t bits) noexcept { cliff_ = bits; }
    void set_wheel_drop(std::uint8_t bits) noexcept { wheel_drop_ = bits; }

    // Advance the robot by dt seconds.
    void step(double dt) noexcept {
        // The command acted on is the one that arrived command_delay_s ago.
        pending_[newest_] = command_;
        const auto wait = static_cast<std::size_t>(
            std::clamp(std::lround(config_.command_delay_s / dt), 0L,
                       static_cast<long>(kPending - 1)));
        const kobuki::BaseControl acting = pending_[(newest_ + kPending - wait) % kPending];
        newest_ = (newest_ + 1) % kPending;
        double left_cmd = 0.0;
        double right_cmd = 0.0;
        wheel_commands(acting, left_cmd, right_cmd);
        const double left =
            left_.step(left_cmd, dt, config_, jam_left_, config_.left_shortfall_extra_m_s);
        const double right = right_.step(right_cmd, dt, config_, false);

        // What the encoders count is wheel rotation ...
        left_m_ += left * dt;
        right_m_ += right * dt;
        if (!freeze_encoders_) {
            left_ticks_ += left * dt / kobuki::kMetersPerTick;
            right_ticks_ += right * dt / kobuki::kMetersPerTick;
        }
        // ... what the robot does on the floor can differ a little.
        const double left_ground = left;
        const double right_ground = right * config_.right_ground_scale;
        const double v = 0.5 * (left_ground + right_ground);
        w_rad_s_ = (right_ground - left_ground) / kobuki::kWheelBaseM * (1.0 - config_.turn_scrub);
        x_m_ += v * std::cos(heading_rad_) * dt;
        y_m_ += v * std::sin(heading_rad_) * dt;
        heading_rad_ += w_rad_s_ * dt;
        // The base's own heading integrates the gyro, offset and all.
        constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
        base_heading_rad_ += (w_rad_s_ + config_.gyro_bias_deg_s * kRadPerDeg) * dt;
        time_s_ += dt;
        ++frame_;
    }

    // The packet the base would send now.
    kobuki::Feedback feedback() noexcept {
        constexpr double kDegPerRad = 180.0 / 3.14159265358979323846;
        kobuki::Feedback fb;
        fb.has_basic = true;
        fb.basic.timestamp_ms = static_cast<std::uint16_t>(std::llround(time_s_ * 1000.0) & 0xFFFF);
        fb.basic.bumper = bumper_;
        fb.basic.cliff = cliff_;
        fb.basic.wheel_drop = wheel_drop_;
        fb.basic.left_encoder =
            static_cast<std::uint16_t>(static_cast<long long>(std::floor(left_ticks_)) & 0xFFFF);
        fb.basic.right_encoder =
            static_cast<std::uint16_t>(static_cast<long long>(std::floor(right_ticks_)) & 0xFFFF);
        fb.basic.battery_decivolts = 160;

        fb.has_inertial = true;
        const double base_deg = std::remainder(base_heading_rad_ * kDegPerRad, 360.0);
        fb.inertial.angle_centideg = static_cast<std::int16_t>(base_deg * 100.0);
        fb.inertial.angle_rate_centideg =
            static_cast<std::int16_t>(w_rad_s_ * kDegPerRad * 100.0);

        if (config_.has_gyro) {
            fb.has_raw_gyro = true;
            fb.raw_gyro.frame_id = static_cast<std::uint8_t>(frame_ & 0xFF);
            fb.raw_gyro.sample_count = 2;
            for (std::size_t k = 0; k < 2; ++k) {
                const double z = w_rad_s_ * kDegPerRad + config_.gyro_bias_deg_s +
                                 config_.gyro_noise_deg_s * noise();
                fb.raw_gyro.samples[k].z = static_cast<std::int16_t>(
                    std::lround(z / kobuki::kGyroDegPerSecPerDigit));
            }
        }
        return fb;
    }

    // The truth, for checking the estimates against.
    double time_s() const noexcept { return time_s_; }
    double left_speed_m_s() const noexcept { return left_.speed(); }
    double right_speed_m_s() const noexcept { return right_.speed(); }
    double left_travel_m() const noexcept { return left_m_; }
    double right_travel_m() const noexcept { return right_m_; }
    double heading_deg() const noexcept { return heading_rad_ * 180.0 / 3.14159265358979323846; }
    double x_m() const noexcept { return x_m_; }  // forward at start
    double y_m() const noexcept { return y_m_; }  // left at start

private:
    // Same numbers every run: a small linear congruential generator, -1..1.
    double noise() noexcept {
        rng_ = rng_ * 1664525U + 1013904223U;
        return static_cast<double>(rng_ >> 8) / 8388608.0 - 1.0;
    }

    static constexpr std::size_t kPending = 64;

    BaseModelConfig config_;
    kobuki::BaseControl command_{};
    std::array<kobuki::BaseControl, kPending> pending_{};  // the last commands, a ring
    std::size_t newest_ = 0;
    WheelModel left_;
    WheelModel right_;
    bool jam_left_ = false;
    bool freeze_encoders_ = false;
    std::uint8_t bumper_ = 0;
    std::uint8_t cliff_ = 0;
    std::uint8_t wheel_drop_ = 0;
    double left_m_ = 0.0;
    double right_m_ = 0.0;
    double left_ticks_ = 0.0;
    double right_ticks_ = 0.0;
    double w_rad_s_ = 0.0;
    double heading_rad_ = 0.0;
    double x_m_ = 0.0;
    double y_m_ = 0.0;
    double base_heading_rad_ = 0.0;
    double time_s_ = 0.0;
    std::uint32_t frame_ = 0;
    std::uint32_t rng_ = 12345;
};

}  // namespace tb::sim

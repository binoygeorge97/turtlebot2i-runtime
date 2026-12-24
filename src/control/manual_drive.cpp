// manual_drive.cpp — see manual_drive.hpp.

#include "control/manual_drive.hpp"

#include <algorithm>
#include <cmath>

#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

namespace {

constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
constexpr double kHalfBase = kobuki::kWheelBaseM / 2.0;

// One wheel's next speed on the way from `current` to `target`: at most
// `up` per second away from zero, at most `down` per second towards it.
// A change of direction goes through zero. On the way up, speeds below
// `creep` are skipped if the target lies at or beyond it.
double step_toward(double current, double target, double up, double down, double creep, double dt) {
    if (current == target) return current;
    const bool same_side = (current > 0.0) == (target > 0.0) && target != 0.0;
    if (current != 0.0 && (!same_side || std::abs(target) < std::abs(current))) {
        // Slowing down, to the target if it lies on this side of zero, else to zero.
        const double floor = same_side ? target : 0.0;
        const double next = current - std::copysign(down * dt, current);
        const bool passed = (current > floor) ? next <= floor : next >= floor;
        return passed ? floor : next;
    }
    double next = current + std::copysign(up * dt, target - current);
    if (std::abs(target) >= creep && std::abs(next) < creep) next = std::copysign(creep, target);
    const bool passed = (target > current) ? next >= target : next <= target;
    return passed ? target : next;
}

}  // namespace

ManualDrive::Request ManualDrive::request(double v, double w) noexcept {
    if (!std::isfinite(v) || !std::isfinite(w)) return Request::BadNumber;
    if (v < 0.0) return Request::NoReverse;

    const double limit = std::max(config_.wheel_limit_m_s, 0.0);
    const double fastest_wheel = std::max(std::abs(v - w * kHalfBase), std::abs(v + w * kHalfBase));
    bool limited = false;
    if (fastest_wheel > limit && fastest_wheel > 0.0) {
        const double scale = limit / fastest_wheel;
        v *= scale;
        w *= scale;
        limited = true;
    }
    requested_v_ = v;
    requested_w_ = w;
    age_ = 0.0;
    if (!active_ && (v != 0.0 || w != 0.0)) {
        active_ = true;
        end_.reset();
        left_ = right_ = 0.0;
        elapsed_ = 0.0;
        have_heading_ = false;
        rate_deg_s_ = 0.0;
        straight_time_ = 0.0;
        holding_ = false;
        turned_ = false;
        first_update_ = true;
        rest_time_ = 0.0;
        zero_time_ = 0.0;
    }
    return limited ? Request::Limited : Request::Accepted;
}

void ManualDrive::end(std::optional<ManualEnd> how) noexcept {
    active_ = false;
    end_ = how;
    requested_v_ = requested_w_ = 0.0;
    left_ = right_ = 0.0;
    holding_ = false;
    straight_time_ = 0.0;
}

void ManualDrive::stop() noexcept { end(std::nullopt); }

std::optional<ManualEnd> ManualDrive::take_end() noexcept {
    std::optional<ManualEnd> out = end_;
    end_.reset();
    return out;
}

ManualOutput ManualDrive::update(const ManualInput& in) noexcept {
    if (!active_) return {};
    const double dt = std::max(in.dt_s, 0.0);
    elapsed_ += dt;

    // Started while still rolling (a stop, then a key at once): treat it
    // like the end of a turn and let things die down before holding.
    if (first_update_ && !in.stationary) turned_ = true;
    first_update_ = false;

    const double turned = have_heading_ ? in.heading_deg - last_heading_ : 0.0;
    last_heading_ = in.heading_deg;
    have_heading_ = true;
    if (dt > 0.0) rate_deg_s_ += 0.5 * (turned / dt - rate_deg_s_);

    // The asking has stopped while the robot is being told to move: zero now.
    age_ += dt;
    const bool asking = requested_v_ != 0.0 || requested_w_ != 0.0;
    if (asking && age_ > config_.request_timeout_s) {
        end(ManualEnd::TimedOut);
        return {};
    }

    left_ = step_toward(left_, requested_v_ - requested_w_ * kHalfBase, config_.accel_m_s2,
                        config_.decel_m_s2, config_.creep_m_s, dt);
    right_ = step_toward(right_, requested_v_ + requested_w_ * kHalfBase, config_.accel_m_s2,
                         config_.decel_m_s2, config_.creep_m_s, dt);

    ManualOutput out;
    out.v_label_m_s = 0.5 * (left_ + right_);
    out.w_label_rad_s = (right_ - left_) / kobuki::kWheelBaseM;
    out.v_m_s = out.v_label_m_s;
    out.w_rad_s = out.w_label_rad_s;

    // ---- Zero asked for and the wheels at zero: wait for rest, then finish ----
    if (!asking && left_ == 0.0 && right_ == 0.0) {
        holding_ = false;
        straight_time_ = 0.0;
        zero_time_ += dt;
        rest_time_ = in.stationary ? rest_time_ + dt : 0.0;
        if (rest_time_ >= config_.rest_s || zero_time_ >= config_.rest_give_up_s) {
            end(ManualEnd::Finished);
        }
        return {};
    }
    zero_time_ = 0.0;
    rest_time_ = 0.0;

    // ---- Heading hold on a straight ----
    const bool straight = in.heading_ok && requested_w_ == 0.0 && requested_v_ > 0.0 &&
                          left_ == right_ && left_ > 0.0;
    if (!straight) {
        holding_ = false;
        straight_time_ = 0.0;
        if (requested_w_ != 0.0 || left_ != right_) turned_ = true;
        return out;
    }
    straight_time_ += dt;
    if (!holding_) {
        // Straight off from rest: hold the heading the robot stood at, so
        // that a wheel that is slower to start is corrected too. After a
        // turn: wait until the turning has died down, or it would pull back.
        const bool turn_has_died =
            straight_time_ >= config_.hold_delay_s && std::abs(rate_deg_s_) <= config_.hold_rate_deg_s;
        if (!turned_ || turn_has_died || straight_time_ >= config_.hold_give_up_s) {
            holding_ = true;
            hold_heading_ = in.heading_deg;
            turned_ = false;
        }
    }
    if (holding_) {
        const double w_limit = config_.heading_authority * out.v_label_m_s / kHalfBase;
        out.w_rad_s = std::clamp(config_.heading_kp * (hold_heading_ - in.heading_deg) * kRadPerDeg,
                                 -w_limit, w_limit);
    }
    return out;
}

}  // namespace tb::control

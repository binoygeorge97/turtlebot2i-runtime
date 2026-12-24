// speed_corrector.cpp — see speed_corrector.hpp.

#include "control/speed_corrector.hpp"

#include <algorithm>
#include <cmath>

namespace tb::control {

void SpeedCorrector::reset() noexcept {
    integral_ = 0.0;
    expected_ = 0.0;
    recent_peak_ = 0.0;
    stall_timer_ = 0.0;
    overspeed_timer_ = 0.0;
    stalled_ = false;
    overspeed_ = false;
}

double SpeedCorrector::update(double target, double measured, bool valid, double dt,
                              double limit) noexcept {
    const double size = std::abs(target);
    const double direction = (target >= 0.0) ? 1.0 : -1.0;
    limit = std::max(limit, 0.0);
    const double open_loop = direction * std::min(size, limit);

    // No trustworthy measurement: plain open loop, keep nothing.
    if (!valid || dt <= 0.0) {
        integral_ = 0.0;
        stall_timer_ = 0.0;
        overspeed_timer_ = 0.0;
        recent_peak_ = std::max(recent_peak_, size);
        expected_ = target;
        return (stalled_ || overspeed_) ? 0.0 : open_loop;
    }

    // ---- Overspeed: watched always, also at zero target ----
    recent_peak_ = std::max(size, recent_peak_ - config_.overspeed_decay_m_s2 * dt);
    if (std::abs(measured) >
        config_.overspeed_ratio * recent_peak_ + config_.overspeed_margin_m_s) {
        overspeed_timer_ += dt;
        if (overspeed_timer_ >= config_.overspeed_time_s) overspeed_ = true;
    } else {
        overspeed_timer_ = 0.0;
    }

    // Work in the direction of travel, so the same code serves reverse.
    // The error is taken against where the wheel should be by now, not the
    // raw target: a wheel needs a moment to follow a change, and treating
    // that lag as an error would wind up the integral and overshoot.
    expected_ += (target - expected_) * std::min(1.0, dt / config_.response_s);
    const double along = measured * direction;
    const double error = expected_ * direction - along;
    const bool correcting = size >= config_.min_target_m_s;

    // ---- Stall ----
    if (correcting && along < config_.stall_ratio * size) {
        stall_timer_ += dt;
        if (stall_timer_ >= config_.stall_time_s) stalled_ = true;
    } else {
        stall_timer_ = 0.0;
    }

    if (stalled_ || overspeed_) {
        integral_ = 0.0;
        return 0.0;  // the caller latches the fault; never push through one
    }
    if (!correcting) {
        integral_ = 0.0;  // nothing left over for the next move
        return open_loop;
    }

    // ---- The correction ----
    const double ceiling = std::min(
        limit, std::max(config_.max_boost_ratio * size, size + config_.boost_floor_m_s));
    const double step = config_.ki * error * dt;
    const double unclamped = size + config_.kp * error + integral_ + step;
    const double command = std::clamp(unclamped, 0.0, ceiling);

    // Anti-windup: stop integrating while the command is pinned against a
    // limit in the direction the error is pushing.
    const bool pinned_high = unclamped > ceiling && error > 0.0;
    const bool pinned_low = unclamped < 0.0 && error < 0.0;
    if (!pinned_high && !pinned_low) {
        integral_ += step;
    }
    // The integral only has to cover the base's shortfall, which is small.
    // Keeping it small limits the overshoot after a sudden change of target.
    integral_ = std::clamp(integral_, -config_.boost_floor_m_s, config_.boost_floor_m_s);
    return direction * command;
}

}  // namespace tb::control

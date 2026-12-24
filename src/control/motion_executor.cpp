// motion_executor.cpp — see motion_executor.hpp.

#include "control/motion_executor.hpp"

#include <algorithm>
#include <cmath>

#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

namespace {

constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
constexpr double kHalfBase = kobuki::kWheelBaseM / 2.0;

// Time a move of this length should take, with room to spare.
double time_allowed(double wheel_travel_m, const MotionConfig& c) {
    return wheel_travel_m / c.creep_m_s + 2.0 * c.cruise_m_s / c.accel_m_s2 + 3.0;
}

}  // namespace

void MotionExecutor::choose_source() noexcept {
    const HeadingSource wanted = (config_.prefer_gyro && last_.gyro_ok) ? HeadingSource::Gyro
                                                                       : HeadingSource::Encoders;
    if (wanted == source_) return;
    // Same error, new frame.
    const double error = setpoint_ - last_heading_;
    source_ = wanted;
    last_heading_ = heading_of(last_);
    setpoint_ = last_heading_ + error;
    rate_deg_s_ = 0.0;
}

bool MotionExecutor::carry_or_reanchor() noexcept {
    if (std::abs(setpoint_ - last_heading_) <= config_.carry_limit_deg && !reanchor_at_rest_) {
        return false;
    }
    setpoint_ = last_heading_;
    reanchor_at_rest_ = false;
    return true;
}

void MotionExecutor::begin(MoveKind kind, double requested, bool reanchored) noexcept {
    kind_ = kind;
    phase_ = MovePhase::Running;
    forced_end_.reset();
    requested_ = requested;
    start_distance_ = last_.distance_m;
    start_heading_ = last_heading_;
    start_encoder_heading_ = last_.encoder_heading_deg;
    plan_ = 0.0;
    elapsed_ = 0.0;
    touch_ups_ = 0;
    cut_speed_ = 0.0;
    reanchored_ = reanchored;
}

MotionExecutor::Start MotionExecutor::start_forward(double metres) noexcept {
    if (!have_input_) return Start::NotReady;
    if (!(metres > 0.0) || metres > config_.max_ahead_m) return Start::BadAmount;

    if (phase_ == MovePhase::Running && kind_ == MoveKind::Forward && touch_ups_ == 0) {
        // Keep rolling: move the finish line, but never further ahead than
        // the limit from where the robot is now.
        const double new_target =
            std::min(target_distance_ + metres, last_.distance_m + config_.max_ahead_m);
        const double added = new_target - target_distance_;
        if (added <= 0.0) return Start::BadAmount;
        target_distance_ = new_target;
        requested_ += added;
        time_limit_ += time_allowed(added, config_);
        return Start::Extended;
    }
    if (phase_ != MovePhase::Idle) return Start::Busy;

    choose_source();
    const bool reanchored = carry_or_reanchor();
    begin(MoveKind::Forward, metres, reanchored);
    target_distance_ = start_distance_ + metres;
    time_limit_ = time_allowed(metres, config_);
    return Start::Started;
}

MotionExecutor::Start MotionExecutor::start_turn(double degrees) noexcept {
    if (!have_input_) return Start::NotReady;
    if (!(std::abs(degrees) > 0.0) || !std::isfinite(degrees)) return Start::BadAmount;
    if (phase_ != MovePhase::Idle) return Start::Busy;

    choose_source();
    const bool reanchored = carry_or_reanchor();
    begin(MoveKind::Turn, degrees, reanchored);
    setpoint_ += degrees;
    direction_ = (setpoint_ - last_heading_ >= 0.0) ? 1.0 : -1.0;
    time_limit_ = time_allowed(std::abs(degrees) * kRadPerDeg * kHalfBase, config_);
    return Start::Started;
}

void MotionExecutor::abort() noexcept {
    if (phase_ == MovePhase::Idle) return;
    // A turn cut short leaves the setpoint somewhere the robot will never
    // reach; start from where it comes to rest. A straight keeps its heading.
    if (kind_ == MoveKind::Turn) reanchor_at_rest_ = true;
    finish(MoveEnd::Aborted);
}

double MotionExecutor::to_go() const noexcept {
    if (phase_ == MovePhase::Idle) return 0.0;
    if (kind_ == MoveKind::Forward) return target_distance_ - last_.distance_m;
    return setpoint_ - last_heading_;
}

double MotionExecutor::planned_speed(double remaining_m, double dt_s) noexcept {
    const double braking = std::sqrt(2.0 * config_.accel_m_s2 * std::max(remaining_m, 0.0));
    plan_ = std::min({config_.cruise_m_s, plan_ + config_.accel_m_s2 * dt_s, braking});
    plan_ = std::max(plan_, std::min(config_.creep_m_s, config_.cruise_m_s));
    return plan_;
}

void MotionExecutor::settle(std::optional<MoveEnd> forced) noexcept {
    phase_ = MovePhase::Settling;
    forced_end_ = forced;
    plan_ = 0.0;
    rest_time_ = 0.0;
    settle_time_ = 0.0;
}

void MotionExecutor::finish(MoveEnd end) noexcept {
    MoveReport r;
    r.kind = kind_;
    r.end = end;
    r.requested = requested_;
    r.achieved = (kind_ == MoveKind::Forward) ? last_.distance_m - start_distance_
                                              : last_heading_ - start_heading_;
    r.heading_error_deg = setpoint_ - last_heading_;
    r.encoder_turn_deg = last_.encoder_heading_deg - start_encoder_heading_;
    r.seconds = elapsed_;
    r.touch_ups = touch_ups_;
    r.source = source_;
    r.reanchored = reanchored_;
    report_ = r;
    phase_ = MovePhase::Idle;
    kind_ = MoveKind::None;
    plan_ = 0.0;
    forced_end_.reset();
}

// The robot has come to rest after a move: learn, then touch up or finish.
void MotionExecutor::at_rest() noexcept {
    if (forced_end_) {
        if (kind_ == MoveKind::Turn) reanchor_at_rest_ = true;
        finish(*forced_end_);
        return;
    }
    const bool can_touch_up = touch_ups_ < config_.max_touch_ups;

    if (kind_ == MoveKind::Forward) {
        const double shortfall = target_distance_ - last_.distance_m;  // + = stopped early
        if (touch_ups_ == 0 && cut_speed_ > 0.5 * config_.creep_m_s) {
            lag_forward_ = std::clamp(
                lag_forward_ - config_.stop_lag_learn * shortfall / cut_speed_, 0.0,
                config_.stop_lag_max_s);
        }
        // Only ever forwards: an overshoot is learned from, not driven back.
        if (shortfall > config_.distance_tolerance_m && can_touch_up) {
            ++touch_ups_;
            time_limit_ += 3.0;
            phase_ = MovePhase::Running;
            return;
        }
        finish(MoveEnd::Reached);
        return;
    }

    const double error = setpoint_ - last_heading_;
    const double overshoot = -error * direction_;  // + = went past the target
    if (touch_ups_ == 0 && cut_speed_ > 2.0) {
        lag_turn_ = std::clamp(lag_turn_ + config_.stop_lag_learn * overshoot / cut_speed_, 0.0,
                               config_.stop_lag_max_s);
    }
    if (std::abs(error) > config_.angle_tolerance_deg && can_touch_up) {
        ++touch_ups_;
        time_limit_ += 3.0;
        direction_ = (error >= 0.0) ? 1.0 : -1.0;
        phase_ = MovePhase::Running;
        return;
    }
    finish(MoveEnd::Reached);
}

MotionOutput MotionExecutor::update(const MotionInput& in) noexcept {
    const bool first = !have_input_;
    last_ = in;
    have_input_ = true;

    // If the gyro drops out during a move, carry on by the encoders.
    if (source_ == HeadingSource::Gyro && !in.gyro_ok) {
        const double error = setpoint_ - last_heading_;
        const double progress = last_heading_ - start_heading_;
        source_ = HeadingSource::Encoders;
        last_heading_ = in.encoder_heading_deg;
        setpoint_ = last_heading_ + error;
        start_heading_ = last_heading_ - progress;
    }

    const double heading = heading_of(in);
    const double turned = first ? 0.0 : heading - last_heading_;
    if (first) setpoint_ = heading;
    if (in.dt_s > 0.0) rate_deg_s_ += 0.5 * (turned / in.dt_s - rate_deg_s_);
    last_heading_ = heading;

    if (phase_ == MovePhase::Idle) {
        if (in.stationary) {
            // Standing still, the robot is not turning: whatever the heading
            // does now is sensor drift, and must not become an error that the
            // next move "corrects".
            setpoint_ += turned;
            if (reanchor_at_rest_) {
                setpoint_ = heading;
                reanchor_at_rest_ = false;
            }
        }
        return {};
    }

    elapsed_ += in.dt_s;

    if (phase_ == MovePhase::Settling) {
        settle_time_ += in.dt_s;
        rest_time_ = in.stationary ? rest_time_ + in.dt_s : 0.0;
        if (rest_time_ >= config_.settle_s || settle_time_ >= config_.settle_give_up_s) {
            at_rest();
        }
        return {};
    }

    // ---- Running ----
    if (elapsed_ > time_limit_) {
        settle(MoveEnd::TimedOut);
        return {};
    }

    if (kind_ == MoveKind::Forward) {
        const double remaining = target_distance_ - in.distance_m;
        if (remaining <= std::max(in.v_m_s, 0.0) * lag_forward_) {
            cut_speed_ = std::max(in.v_m_s, 0.0);
            settle(std::nullopt);
            return {};
        }
        const double v = planned_speed(remaining, in.dt_s);
        const double w_limit = config_.heading_authority * v / kHalfBase;
        const double w = std::clamp(config_.heading_kp * (setpoint_ - heading) * kRadPerDeg,
                                    -w_limit, w_limit);
        return {.v_m_s = v, .w_rad_s = w};
    }

    // Turn
    const double encoder_turn = std::abs(in.encoder_heading_deg - start_encoder_heading_);
    if (encoder_turn >
        config_.turn_overrun_ratio * std::abs(requested_) + config_.turn_overrun_margin_deg) {
        settle(MoveEnd::Overran);
        return {};
    }
    const double left = (setpoint_ - heading) * direction_;  // degrees still to turn
    const double rate = std::max(rate_deg_s_ * direction_, 0.0);
    if (left <= rate * lag_turn_) {
        cut_speed_ = rate;
        settle(std::nullopt);
        return {};
    }
    const double wheel_speed = planned_speed(left * kRadPerDeg * kHalfBase, in.dt_s);
    return {.v_m_s = 0.0, .w_rad_s = direction_ * wheel_speed / kHalfBase};
}

std::optional<MoveReport> MotionExecutor::take_report() noexcept {
    std::optional<MoveReport> out = report_;
    report_.reset();
    return out;
}

}  // namespace tb::control

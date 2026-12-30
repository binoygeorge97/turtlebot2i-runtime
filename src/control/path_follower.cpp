#include "control/path_follower.hpp"

#include <algorithm>
#include <cmath>

#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadPerDeg = kPi / 180.0;
constexpr double kDegPerRad = 180.0 / kPi;

double wrap(double angle) noexcept { return std::remainder(angle, 2.0 * kPi); }

}  // namespace

// ---- The gain ----------------------------------------------------------------------

LqrGain path_lqr_closed_form(double v, double curvature, const LqrWeights& w) noexcept {
    LqrGain g;
    if (!(v > 0.0) || !(w.r > 0.0) || !(w.q_y > 0.0) || w.q_th < 0.0) return g;
    // The continuous Riccati equation for A = [0 v; -c 0], B = [0; 1], written
    // out, gives two equations that can be solved one after the other.
    const double c = v * curvature * curvature;
    g.k_y = -c + std::sqrt(c * c + w.q_y / w.r);
    g.k_th = std::sqrt(w.q_th / w.r + 2.0 * v * g.k_y);
    g.converged = true;
    return g;
}

LqrGain solve_path_lqr(double v, double curvature, double dt, const LqrWeights& w,
                       LqrCostToGo* cost_to_go) noexcept {
    LqrGain g;
    if (!(v > 0.0) || !(dt > 0.0) || !(w.r > 0.0) || !(w.q_y > 0.0) || w.q_th < 0.0) return g;

    // Sample the model over one step: Ad = exp(A dt), Bd = integral of exp(A t) B.
    // A*A = -(v c) I, so the series folds into two numbers. Three terms are
    // exact to well beyond what matters at dt = 20 ms.
    const double c = v * curvature * curvature;
    const double aa = -v * c;
    const double f1 = 1.0 + aa * dt * dt / 2.0;
    const double f2 = dt + aa * dt * dt * dt / 6.0;
    const double a11 = f1, a12 = v * f2, a21 = -c * f2, a22 = f1;
    const double b1 = v * dt * dt / 2.0, b2 = f2;

    // The cost of one step is the cost rate times dt.
    const double q1 = w.q_y * dt, q2 = w.q_th * dt, r = w.r * dt;

    // P <- Q + A'P(A - BK),  K = (R + B'PB)^-1 B'PA,  until P stops changing.
    double p11 = q1, p12 = 0.0, p22 = q2;
    constexpr int kMaxIterations = 20000;
    for (int i = 0; i < kMaxIterations; ++i) {
        const double m1 = b1 * p11 + b2 * p12;   // B'P
        const double m2 = b1 * p12 + b2 * p22;
        const double s = r + m1 * b1 + m2 * b2;
        const double k1 = (m1 * a11 + m2 * a21) / s;
        const double k2 = (m1 * a12 + m2 * a22) / s;
        const double c11 = a11 - b1 * k1, c12 = a12 - b1 * k2;   // A - BK
        const double c21 = a21 - b2 * k1, c22 = a22 - b2 * k2;
        const double t11 = p11 * c11 + p12 * c21, t12 = p11 * c12 + p12 * c22;
        const double t21 = p12 * c11 + p22 * c21, t22 = p12 * c12 + p22 * c22;
        const double n11 = q1 + a11 * t11 + a21 * t21;
        const double n12 = 0.5 * ((a11 * t12 + a21 * t22) + (a12 * t11 + a22 * t21));
        const double n22 = q2 + a12 * t12 + a22 * t22;
        const double change =
            std::max({std::abs(n11 - p11), std::abs(n12 - p12), std::abs(n22 - p22)});
        const double scale = std::max({n11, n22, 1e-300});
        p11 = n11;
        p12 = n12;
        p22 = n22;
        g.k_y = k1;
        g.k_th = k2;
        g.iterations = i + 1;
        if (change <= 1e-10 * scale) {
            g.converged = true;
            break;
        }
    }
    if (cost_to_go != nullptr) *cost_to_go = {.p11 = p11, .p12 = p12, .p22 = p22};
    return g;
}

// ---- The follower ------------------------------------------------------------------

PathFollower::PathFollower(PathConfig config) noexcept : config_(config), mpc_(config.mpc) {
    const double spread = config_.wheel_max_m_s - config_.wheel_min_m_s;
    if (config_.wheel_min_m_s > 0.0 && spread > 0.0) {
        speed_ = 0.5 * (config_.wheel_max_m_s + config_.wheel_min_m_s);
        w_limit_ = spread / kobuki::kWheelBaseM;
        set_weights();
    }
}

// Bryson's rule: each weight is 1 / (what counts as large)^2.
void PathFollower::set_weights() noexcept {
    const double th = config_.heading_tolerance_deg * kRadPerDeg;
    weights_.q_y = 1.0 / (config_.y_tolerance_m * config_.y_tolerance_m);
    weights_.q_th = 1.0 / (th * th);
    weights_.r = 1.0 / (w_limit_ * w_limit_);
    gain_for_ = kMaxSegments;
}

bool PathFollower::set_tolerances(double y_tolerance_m, double heading_tolerance_deg) noexcept {
    if (phase_ != Phase::Idle || !(w_limit_ > 0.0)) return false;
    if (!(y_tolerance_m > 0.0) || !(heading_tolerance_deg > 0.0)) return false;
    if (!std::isfinite(y_tolerance_m) || !std::isfinite(heading_tolerance_deg)) return false;
    config_.y_tolerance_m = y_tolerance_m;
    config_.heading_tolerance_deg = heading_tolerance_deg;
    set_weights();
    return true;
}

bool PathFollower::set_controller(PathController controller) noexcept {
    if (phase_ != Phase::Idle) return false;
    config_.controller = controller;
    return true;
}

bool PathFollower::set_max_swing_deg(double degrees) noexcept {
    if (phase_ != Phase::Idle) return false;
    return mpc_.set_max_swing_deg(degrees);
}

bool PathFollower::set_policy(const PathPolicy& policy) noexcept {
    if (phase_ != Phase::Idle || !policy.loaded()) return false;
    policy_ = policy;
    return true;
}

const char* describe(PolicyFit fit) noexcept {
    switch (fit) {
        case PolicyFit::Ok: return "fits";
        case PolicyFit::None: return "no network is loaded";
        case PolicyFit::Speed: return "the network was trained for another speed";
        case PolicyFit::TurnLimit: return "the network was trained for another turn rate limit";
        case PolicyFit::Weights: return "the network was trained with other weights";
        case PolicyFit::Horizon: return "the network was trained on another look-ahead than MPC plans with here";
        case PolicyFit::Swing: return "the swing limit is outside what the network was trained on";
    }
    return "?";
}

PolicyFit PathFollower::policy_fit() const noexcept {
    return policy_fit(policy_, mpc_.config().max_swing_deg);
}

PolicyFit PathFollower::policy_fit(const PathPolicy& policy, double swing) const noexcept {
    if (!policy.loaded()) return PolicyFit::None;
    const PolicyTraining& t = policy.training();
    // The file holds six or more digits of each; anything nearer than a part
    // in a thousand is the same setting.
    const auto same = [](double a, double b) { return std::abs(a - b) <= 1.0e-3 * std::abs(b); };
    if (!same(t.speed_m_s, speed_)) return PolicyFit::Speed;
    if (!same(t.turn_limit_rad_s, w_limit_)) return PolicyFit::TurnLimit;
    if (!same(t.y_tolerance_m, config_.y_tolerance_m) ||
        !same(t.heading_tolerance_deg, config_.heading_tolerance_deg)) {
        return PolicyFit::Weights;
    }
    // The network is given the path's bends over MPC's look-ahead, whichever
    // teacher it had.
    if (t.horizon != mpc_.horizon() || !same(t.step_s, mpc_.config().step_s)) {
        return PolicyFit::Horizon;
    }
    if (t.teacher != PolicyTeacher::Lqr) {
        if (!(swing >= t.min_swing_deg - 1.0e-9) || swing > t.max_swing_deg + 1.0e-9) {
            return PolicyFit::Swing;
        }
    }
    return PolicyFit::Ok;
}

bool PathFollower::set_turn_lag_s(double seconds) noexcept {
    if (phase_ != Phase::Idle) return false;
    if (!std::isfinite(seconds) || seconds < 0.0 || seconds > kMaxTurnLagS) return false;
    config_.turn_lag_s = seconds;
    return true;
}

LqrGain PathFollower::gain_for(double curvature_per_m) const noexcept {
    return solve_path_lqr(speed_, curvature_per_m, config_.step_s, weights_);
}

double PathFollower::smallest_radius_m() const noexcept {
    return w_limit_ > 0.0 ? speed_ / (config_.arc_share * w_limit_) : 0.0;
}

double PathFollower::heading_error_deg() const noexcept { return e_th_ * kDegPerRad; }

PathFollower::Add PathFollower::add_line(double length_m, double offset_m) noexcept {
    return add(length_m, 0.0, offset_m);
}

PathFollower::Add PathFollower::add_arc(double radius_m, double degrees) noexcept {
    if (!std::isfinite(radius_m) || !std::isfinite(degrees)) return Add::BadAmount;
    if (!(w_limit_ > 0.0) || radius_m < smallest_radius_m() || radius_m > 100.0) return Add::BadAmount;
    if (degrees == 0.0 || std::abs(degrees) > config_.max_arc_deg) return Add::BadAmount;
    const double length = radius_m * std::abs(degrees) * kRadPerDeg;
    return add(length, (degrees > 0.0 ? 1.0 : -1.0) / radius_m, 0.0);
}

PathFollower::Add PathFollower::add(double length, double curvature, double offset) noexcept {
    if (!have_input_) return Add::NotReady;
    if (!(w_limit_ > 0.0)) return Add::BadAmount;
    if (!std::isfinite(length) || !std::isfinite(offset) || !(length > 0.0)) return Add::BadAmount;
    if (phase_ == Phase::Settling) return Add::Ending;

    if (phase_ == Phase::Idle) {
        if (std::abs(offset) > config_.max_offset_m) return Add::BadAmount;
        if (length > config_.max_length_m) return Add::TooLong;
        if (config_.controller == PathController::Network && policy_fit() != PolicyFit::Ok) {
            return Add::NoPolicy;
        }
        segments_[0] = {.x0 = 0.0, .y0 = offset, .th0 = 0.0, .length = length,
                        .curvature = curvature, .s0 = 0.0};
        count_ = 1;
        added_ = 1;
        current_ = 0;
        gain_for_ = kMaxSegments;
        total_length_ = length;
        start_heading_deg_ = last_.heading_deg;
        x_ = y_ = th_ = 0.0;
        along_ = 0.0;
        e_y_ = -offset;
        e_th_ = 0.0;
        largest_e_y_ = 0.0;
        largest_e_th_ = 0.0;
        turn_rate_ = 0.0;
        past_dt_.fill(0.0);
        limited_ = false;
        mpc_.reset();
        mpc_iterations_ = 0;
        mpc_fell_back_ = false;
        mpc_plans_ = mpc_fallbacks_ = mpc_most_iterations_ = 0;
        policy_fell_back_ = false;
        policy_steps_ = policy_fallbacks_ = 0;
        steering_.valid = false;
        elapsed_ = 0.0;
        rest_time_ = settle_time_ = 0.0;
        forced_end_.reset();
        report_.reset();
        time_limit_ = 3.0 * total_length_ / speed_ + 10.0;
        phase_ = Phase::Running;
        return Add::Started;
    }

    // Running: join the new piece to the end of the last one.
    if (offset != 0.0) return Add::BadAmount;
    if (total_length_ - along_ + length > config_.max_length_m) return Add::TooLong;
    if (count_ == kMaxSegments && current_ > 0) {
        // Make room by forgetting the pieces already driven.
        const bool keep_gain = gain_for_ == current_;
        for (std::size_t i = current_; i < count_; ++i) segments_[i - current_] = segments_[i];
        count_ -= current_;
        current_ = 0;
        gain_for_ = keep_gain ? 0 : kMaxSegments;
    }
    if (count_ == kMaxSegments) return Add::Full;

    const Segment& last = segments_[count_ - 1];
    Segment next;
    next.length = length;
    next.curvature = curvature;
    next.s0 = last.s0 + last.length;
    if (last.curvature == 0.0) {
        next.th0 = last.th0;
        next.x0 = last.x0 + last.length * std::cos(last.th0);
        next.y0 = last.y0 + last.length * std::sin(last.th0);
    } else {
        next.th0 = last.th0 + last.curvature * last.length;
        next.x0 = last.x0 + (std::sin(next.th0) - std::sin(last.th0)) / last.curvature;
        next.y0 = last.y0 - (std::cos(next.th0) - std::cos(last.th0)) / last.curvature;
    }
    segments_[count_++] = next;
    ++added_;
    total_length_ += length;
    time_limit_ = elapsed_ + 3.0 * (total_length_ - along_) / speed_ + 10.0;
    return Add::Extended;
}

// Where the robot is relative to the path: which segment, how far along,
// how far to the side, and how far off its direction.
void PathFollower::project() noexcept {
    for (;;) {
        const Segment& s = segments_[current_];
        double local = 0.0;      // path length from the segment's start
        double heading = s.th0;  // the path's direction there
        if (s.curvature == 0.0) {
            const double dx = x_ - s.x0;
            const double dy = y_ - s.y0;
            local = dx * std::cos(s.th0) + dy * std::sin(s.th0);
            e_y_ = -dx * std::sin(s.th0) + dy * std::cos(s.th0);
        } else {
            // The arc's centre is one radius to the left (or right) of its start.
            const double side = s.curvature > 0.0 ? 1.0 : -1.0;
            const double radius = 1.0 / std::abs(s.curvature);
            const double cx = s.x0 - side * radius * std::sin(s.th0);
            const double cy = s.y0 + side * radius * std::cos(s.th0);
            const double dx = x_ - cx;
            const double dy = y_ - cy;
            const double from_centre = std::hypot(dx, dy);
            // Angle travelled round the centre. Measured from the middle of
            // the arc, so it stays unambiguous a quarter turn before the
            // start and after the end.
            const double half = 0.5 * s.length / radius;
            const double start_angle = s.th0 - side * kPi / 2.0;
            const double angle =
                side * wrap(std::atan2(dy, dx) - start_angle - side * half) + half;
            local = angle * radius;
            e_y_ = side * (radius - from_centre);
            heading = s.th0 + s.curvature * local;
        }
        if (local > s.length && current_ + 1 < count_) {
            ++current_;
            continue;
        }
        along_ = s.s0 + local;
        e_th_ = wrap(th_ - heading);
        return;
    }
}

// The path's curvature that far along it. Past the end it is the last piece's.
double PathFollower::curvature_at(double along_m) const noexcept {
    std::size_t i = current_;
    while (i + 1 < count_ && along_m > segments_[i].s0 + segments_[i].length) ++i;
    return segments_[i].curvature;
}

// How far the path's own direction turns between two places along it (rad).
double PathFollower::path_turn_rad(double from_m, double to_m) const noexcept {
    double turn = 0.0;
    for (std::size_t i = current_; i < count_; ++i) {
        const Segment& s = segments_[i];
        const bool last = i + 1 == count_;   // past the end the last piece goes on
        const double a = std::max(from_m, s.s0);
        const double b = last ? to_m : std::min(to_m, s.s0 + s.length);
        if (b > a) turn += s.curvature * (b - a);
    }
    return turn;
}

void PathFollower::finish(PathEnd end) noexcept {
    PathReport r;
    r.end = end;
    r.length_m = total_length_;
    r.along_m = along_;
    r.cross_track_m = e_y_;
    r.heading_error_deg = e_th_ * kDegPerRad;
    r.largest_cross_track_m = largest_e_y_;
    r.x_m = x_;
    r.y_m = y_;
    r.turned_deg = th_ * kDegPerRad;
    r.seconds = elapsed_;
    r.segments = added_;
    r.controller = config_.controller;
    r.largest_swing_deg = largest_e_th_ * kDegPerRad;
    r.mpc_plans = mpc_plans_;
    r.mpc_fallbacks = mpc_fallbacks_;
    r.mpc_most_iterations = mpc_most_iterations_;
    r.policy_teacher = policy_.training().teacher;
    r.policy_steps = policy_steps_;
    r.policy_fallbacks = policy_fallbacks_;
    report_ = r;
    phase_ = Phase::Idle;
    forced_end_.reset();
    limited_ = false;
}

void PathFollower::abort() noexcept {
    if (phase_ != Phase::Idle) finish(PathEnd::Aborted);
}

std::optional<PathReport> PathFollower::take_report() noexcept {
    const auto r = report_;
    report_.reset();
    return r;
}

PathOutput PathFollower::update(const PathInput& input) noexcept {
    const double step = have_input_ ? input.distance_m - last_.distance_m : 0.0;
    last_ = input;
    have_input_ = true;
    if (phase_ == Phase::Idle) return {};

    // Where the robot is now: the distance just rolled, along the mean of the
    // heading before and after.
    const double th = (input.heading_deg - start_heading_deg_) * kRadPerDeg;
    const double mid = 0.5 * (th_ + th);
    x_ += step * std::cos(mid);
    y_ += step * std::sin(mid);
    const double dt = std::clamp(input.dt_s, 0.0, 0.1);
    // How fast the robot is turning: the heading's change over the last few
    // packets. One packet alone is mostly gyro noise.
    if (dt > 1.0e-3) {
        for (std::size_t i = kRatePackets - 1; i > 0; --i) {
            past_th_[i] = past_th_[i - 1];
            past_dt_[i] = past_dt_[i - 1];
        }
        past_th_[0] = th_;
        past_dt_[0] = dt;
        double span = 0.0;
        std::size_t oldest = 0;
        for (std::size_t i = 0; i < kRatePackets && past_dt_[i] > 0.0; ++i) {
            span += past_dt_[i];
            oldest = i;
        }
        turn_rate_ = (th - past_th_[oldest]) / span;
    }
    th_ = th;
    elapsed_ += dt;
    project();

    if (phase_ == Phase::Settling) {
        settle_time_ += dt;
        rest_time_ = input.stationary ? rest_time_ + dt : 0.0;
        if (rest_time_ >= config_.rest_s || settle_time_ >= config_.rest_give_up_s) {
            finish(forced_end_.value_or(PathEnd::Reached));
        }
        return {};
    }

    largest_e_y_ = std::max(largest_e_y_, std::abs(e_y_));
    largest_e_th_ = std::max(largest_e_th_, std::abs(e_th_));
    const auto settle = [&](std::optional<PathEnd> forced) {
        forced_end_ = forced;
        phase_ = Phase::Settling;
        rest_time_ = settle_time_ = 0.0;
        limited_ = false;
        return PathOutput{};
    };
    if (std::abs(e_y_) > config_.lost_m || std::abs(e_th_) > config_.lost_deg * kRadPerDeg) {
        return settle(PathEnd::Lost);
    }
    if (elapsed_ > time_limit_) return settle(PathEnd::TimedOut);
    // Zero is sent a little early: the wheels roll on for a moment.
    if (total_length_ - along_ <= speed_ * config_.stop_lag_s) return settle(std::nullopt);

    mpc_iterations_ = 0;
    mpc_fell_back_ = false;
    policy_fell_back_ = false;
    const Segment& s = segments_[current_];

    // What the controller is given. MPC, and a network that copies MPC, get
    // the errors the robot will have once the turning already under way has
    // played out (see "The turning lag" in the header). lag = 0 leaves every
    // number here as it was, and LQR and its copies never use it.
    const bool network = config_.controller == PathController::Network;
    const bool plans = config_.controller == PathController::Mpc ||
                       (network && policy_.training().teacher == PolicyTeacher::Mpc);
    const double lag = plans ? config_.turn_lag_s : 0.0;
    const double e_th_rate = turn_rate_ - speed_ * s.curvature;
    const double e_y = e_y_ + lag * speed_ * e_th_;
    const double e_th = e_th_ + lag * e_th_rate;
    // The path's curvature where the robot will be in the middle of each of
    // the steps MPC plans.
    const int steps = mpc_.horizon();
    const double stride = speed_ * mpc_.config().step_s;
    steering_.valid = true;
    steering_.e_y_m = e_y;
    steering_.e_th_rad = e_th;
    steering_.curvature_here = s.curvature;
    steering_.steps = steps;
    for (int k = 0; k < steps; ++k) steering_.curvature[k] = curvature_at(along_ + (k + 0.5) * stride);
    const double* curvature = steering_.curvature.data();

    if (network) {
        // One pass through the network. It answers with a share of the turn
        // rate limit, and is trusted only inside what it was trained on.
        // A copy of LQR was always shown the same swing limit; the others
        // are given the one asked for. A network trained through a model of
        // the robot may also take how fast the heading error is changing.
        const double swing = policy_.training().teacher == PolicyTeacher::Lqr
                                 ? PathPolicy::kSwingScaleDeg
                                 : mpc_.config().max_swing_deg;
        if (policy_.in_range(e_y, e_th, s.curvature, curvature, steps) && std::isfinite(e_th_rate)) {
            const double share = policy_.evaluate(
                PathPolicy::make_input(e_y, e_th, s.curvature, curvature, steps, swing),
                policy_.turn_rate_input(e_th_rate));
            if (std::isfinite(share)) {
                ++policy_steps_;
                limited_ = std::abs(share) >= 1.0;
                return {.v_m_s = speed_, .w_rad_s = std::clamp(share, -1.0, 1.0) * w_limit_};
            }
        }
        // Outside what it has seen: this packet is steered by the LQR law below.
        policy_fell_back_ = true;
        ++policy_fallbacks_;
    } else if (config_.controller == PathController::Mpc) {
        const MpcResult plan = mpc_.solve(e_y, e_th, speed_, w_limit_, weights_, curvature);
        mpc_iterations_ = plan.iterations;
        mpc_most_iterations_ = std::max(mpc_most_iterations_, plan.iterations);
        if (plan.converged) {
            ++mpc_plans_;
            limited_ = plan.at_limit;
            return {.v_m_s = speed_, .w_rad_s = std::clamp(plan.w_rad_s, -w_limit_, w_limit_)};
        }
        // No plan in time: this packet is steered by the LQR law below.
        mpc_fell_back_ = true;
        ++mpc_fallbacks_;
    }

    if (gain_for_ != current_) {
        gain_ = solve_path_lqr(speed_, s.curvature, config_.step_s, weights_);
        gain_for_ = current_;
    }

    // The LQR law, with the sideways error clipped so that the heading it
    // asks for far from the path is max_approach_deg, not more.
    const double w = path_lqr_turn_rate(gain_, e_y_, e_th_, speed_, s.curvature,
                                        config_.max_approach_deg * kRadPerDeg);
    limited_ = std::abs(w) > w_limit_;
    return {.v_m_s = speed_, .w_rad_s = std::clamp(w, -w_limit_, w_limit_)};
}

}  // namespace tb::control

// base_controller.cpp — see base_controller.hpp.

#include "control/base_controller.hpp"

#include <algorithm>

#include "drivers/kobuki/packet_builder.hpp"

namespace tb::control {

namespace {

// Move `current` towards `target` by at most `max_step`.
double step_towards(double current, double target, double max_step) {
    return current + std::clamp(target - current, -max_step, max_step);
}

}  // namespace

BaseState BaseController::tick(const kobuki::Feedback& feedback,
                               const MotionCommand& latest,
                               core::TimeNs now_ns) noexcept {
    // ---- 1. Sensors and safety ----------------------------------------
    if (feedback.has_basic) {
        last_sensors_ = feedback.basic;
        safety_.update(feedback.basic);
        // v_ and w_ still hold what the previous tick asked for.
        drive_.observe(feedback, v_ == 0.0 && w_ == 0.0);
    }
    if (feedback.has_inertial) {
        last_inertial_ = feedback.inertial;
    }

    // Time since the previous tick, used for the acceleration ramp. Clamped
    // so a long pause (start-up, a dropped packet) cannot cause a big jump.
    constexpr core::TimeNs kNominalDt = 20 * core::kNsPerMs;
    core::TimeNs dt_ns = (last_tick_ns_ == 0) ? kNominalDt : now_ns - last_tick_ns_;
    dt_ns = std::clamp<core::TimeNs>(dt_ns, 0, 2 * kNominalDt);
    last_tick_ns_ = now_ns;
    const double dt_s = static_cast<double>(dt_ns) / core::kNsPerSec;

    // ---- 2-4. Choose the target velocity ------------------------------
    const bool never_commanded = (latest.stamp_ns == 0);
    const bool stale =
        never_commanded || (now_ns - latest.stamp_ns) > limits_.stale_after_ns;

    if (!safety_.motion_allowed()) {
        // Safety stop: no ramp, zero right now.
        v_ = 0.0;
        w_ = 0.0;
    } else {
        double target_v = 0.0;
        double target_w = 0.0;
        if (!stale) {
            target_v = std::clamp(latest.v_m_s, -limits_.max_v_m_s, limits_.max_v_m_s);
            target_w = std::clamp(latest.w_rad_s, -limits_.max_w_rad_s, limits_.max_w_rad_s);
        }
        v_ = step_towards(v_, target_v, limits_.max_accel_m_s2 * dt_s);
        w_ = step_towards(w_, target_w, limits_.max_alpha_rad_s2 * dt_s);
    }

    // ---- 5. Speed correction ------------------------------------------
    DriveCommand wire{.v_m_s = v_, .w_rad_s = w_};
    if (!safety_.motion_allowed()) {
        drive_.reset();  // start clean after the operator clears the fault
        safety_.report_drive(false, false);
    } else if (limits_.speed_correction) {
        wire = drive_.correct(v_, w_, limits_.max_wheel_command_m_s);
        safety_.report_drive(drive_.stalled(), drive_.overspeed());
        if (!safety_.motion_allowed()) {
            v_ = 0.0;
            w_ = 0.0;
            wire = {};
        }
    }

    // ---- 6. Build the output state ------------------------------------
    BaseState state;
    state.stamp_ns = now_ns;
    state.tick = ++tick_count_;
    state.sensors = last_sensors_;
    state.inertial = last_inertial_;
    state.faults_active = safety_.active();
    state.faults_latched = safety_.latched();
    state.command_stale = stale && !never_commanded;
    state.v_out_m_s = v_;
    state.w_out_rad_s = w_;
    state.v_wire_m_s = wire.v_m_s;
    state.w_wire_rad_s = wire.w_rad_s;
    state.wire_command = kobuki::to_base_control(wire.v_m_s, wire.w_rad_s);
    state.speed_feedback_ok = wire.closed_loop;
    state.v_measured_m_s = drive_.wheels().v_m_s();
    state.w_measured_rad_s = drive_.wheels().w_rad_s();
    state.distance_m = drive_.wheels().distance_m();
    state.gyro_calibrated = drive_.gyro().calibrated();
    state.gyro_bias_deg_s = drive_.gyro().bias_deg_s();
    state.heading_deg = drive_.gyro().heading_deg();
    return state;
}

}  // namespace tb::control

// test_control.cpp — safety latching and the base control tick.

#include "control/base_controller.hpp"
#include "control/safety_supervisor.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr core::TimeNs kTick = 20 * core::kNsPerMs;

kobuki::Feedback clear_feedback() {
    kobuki::Feedback fb;
    fb.has_basic = true;
    return fb;
}

kobuki::Feedback bumped_feedback() {
    kobuki::Feedback fb = clear_feedback();
    fb.basic.bumper = kobuki::bumper::kCenter;
    return fb;
}

}  // namespace

// ---- SafetySupervisor -------------------------------------------------------

TEST(safety_latches_bumper_until_cleared) {
    SafetySupervisor s;
    CHECK(s.motion_allowed());

    kobuki::BasicSensorData sensors;
    sensors.bumper = kobuki::bumper::kLeft;
    s.update(sensors);
    CHECK(!s.motion_allowed());
    CHECK(!s.clear_latched());  // still pressed: clear refused

    sensors.bumper = 0;
    s.update(sensors);
    CHECK(!s.motion_allowed()); // released, but still latched
    CHECK(s.clear_latched());
    CHECK(s.motion_allowed());
}

TEST(safety_latches_cliff_wheel_drop_and_over_current) {
    for (int which = 0; which < 3; ++which) {
        SafetySupervisor s;
        kobuki::BasicSensorData sensors;
        if (which == 0) sensors.cliff = kobuki::cliff::kCenter;
        if (which == 1) sensors.wheel_drop = kobuki::wheel_drop::kRight;
        if (which == 2) sensors.over_current = kobuki::over_current::kLeft;
        s.update(sensors);
        CHECK(!s.motion_allowed());
    }
}

TEST(safety_latches_after_three_overruns_in_a_row) {
    SafetySupervisor s;
    s.report_tick_timing(true);
    s.report_tick_timing(true);
    s.report_tick_timing(false);  // streak broken
    s.report_tick_timing(true);
    s.report_tick_timing(true);
    CHECK(s.motion_allowed());
    s.report_tick_timing(true);   // third in a row
    CHECK(!s.motion_allowed());
    s.report_tick_timing(false);  // back on time...
    CHECK(s.clear_latched());     // ...so the operator may clear
}

// ---- BaseController ---------------------------------------------------------

TEST(controller_ramps_up_to_requested_speed) {
    BaseController c({.max_v_m_s = 0.5, .max_accel_m_s2 = 1.0});
    core::TimeNs t = 1 * core::kNsPerSec;
    const MotionCommand cmd{.v_m_s = 0.3, .w_rad_s = 0.0, .stamp_ns = t};

    // 1 m/s^2 for 20 ms = +0.02 m/s per tick
    BaseState s = c.tick(clear_feedback(), cmd, t);
    CHECK_NEAR(s.v_out_m_s, 0.02, 1e-9);

    for (int i = 0; i < 30; ++i) {
        t += kTick;
        s = c.tick(clear_feedback(), {.v_m_s = 0.3, .w_rad_s = 0.0, .stamp_ns = t}, t);
    }
    CHECK_NEAR(s.v_out_m_s, 0.3, 1e-9);
    CHECK_EQ(s.wire_command.speed_mm_s, 300);
}

TEST(controller_clamps_to_speed_limit) {
    BaseController c({.max_v_m_s = 0.2, .max_accel_m_s2 = 100.0});
    const core::TimeNs t = core::kNsPerSec;
    const BaseState s = c.tick(clear_feedback(), {.v_m_s = 5.0, .stamp_ns = t}, t);
    CHECK_NEAR(s.v_out_m_s, 0.2, 1e-9);
}

TEST(controller_stops_instantly_on_bumper) {
    BaseController c({.max_accel_m_s2 = 100.0});
    core::TimeNs t = core::kNsPerSec;
    BaseState s = c.tick(clear_feedback(), {.v_m_s = 0.4, .stamp_ns = t}, t);
    CHECK(s.v_out_m_s > 0.3);

    t += kTick;
    s = c.tick(bumped_feedback(), {.v_m_s = 0.4, .stamp_ns = t}, t);
    CHECK_EQ(s.v_out_m_s, 0.0);  // no ramp on a safety stop
    CHECK_EQ(s.wire_command.speed_mm_s, 0);
    CHECK(s.faults_latched & kFaultBumper);

    // Bumper released, operator still asking to move: stays stopped.
    t += kTick;
    s = c.tick(clear_feedback(), {.v_m_s = 0.4, .stamp_ns = t}, t);
    CHECK_EQ(s.v_out_m_s, 0.0);

    // Operator clears: motion resumes.
    CHECK(c.safety().clear_latched());
    t += kTick;
    s = c.tick(clear_feedback(), {.v_m_s = 0.4, .stamp_ns = t}, t);
    CHECK(s.v_out_m_s > 0.0);
}

TEST(controller_ramps_down_when_command_goes_stale) {
    BaseController c({.max_accel_m_s2 = 1.0, .stale_after_ns = 100 * core::kNsPerMs});
    core::TimeNs t = core::kNsPerSec;
    BaseState s{};
    for (int i = 0; i < 20; ++i, t += kTick) {
        s = c.tick(clear_feedback(), {.v_m_s = 0.2, .stamp_ns = t}, t);
    }
    CHECK_NEAR(s.v_out_m_s, 0.2, 1e-9);

    // The operator goes silent: same old command, time moves on.
    const MotionCommand old{.v_m_s = 0.2, .stamp_ns = t - kTick};
    for (int i = 0; i < 5; ++i, t += kTick) {
        s = c.tick(clear_feedback(), old, t);  // still fresh (< 100 ms)
    }
    CHECK_NEAR(s.v_out_m_s, 0.2, 1e-9);
    s = c.tick(clear_feedback(), old, t);       // now stale
    CHECK(s.command_stale);
    CHECK(s.v_out_m_s < 0.2);                   // ramping down, not a jolt
    for (int i = 0; i < 20; ++i) {
        t += kTick;
        s = c.tick(clear_feedback(), old, t);
    }
    CHECK_EQ(s.v_out_m_s, 0.0);
}

TEST(controller_never_moves_without_a_command) {
    BaseController c;
    const BaseState s = c.tick(clear_feedback(), MotionCommand{}, core::kNsPerSec);
    CHECK_EQ(s.v_out_m_s, 0.0);
    CHECK_EQ(s.w_out_rad_s, 0.0);
}

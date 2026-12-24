// test_drive.cpp — wheel speed measurement, gyro heading and speed correction,
// run against the simulated base in src/sim/base_model.hpp.

#include <algorithm>
#include <cmath>
#include <cstring>

#include "control/base_controller.hpp"
#include "control/drive_corrector.hpp"
#include "control/odometry.hpp"
#include "control/speed_corrector.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "sim/base_model.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kDt = 0.02;
constexpr core::TimeNs kTick = 20 * core::kNsPerMs;

// The robot and the correction wired together the way the tools do it.
struct Rig {
    sim::BaseModel robot;
    DriveCorrector drive;
    kobuki::BaseControl wire{};
    int peak_wire_mm_s = 0;

    explicit Rig(sim::BaseModelConfig config = {}) : robot(config) {}

    // One 20 ms cycle asking for (v, w), each wheel's command capped at limit.
    void tick(double v, double w, double limit, bool corrected = true) {
        robot.step(kDt);
        const kobuki::Feedback fb = robot.feedback();
        drive.observe(fb, wire.speed_mm_s == 0);
        DriveCommand out{.v_m_s = v, .w_rad_s = w};
        if (corrected) out = drive.correct(v, w, limit);
        wire = kobuki::to_base_control(out.v_m_s, out.w_rad_s);
        peak_wire_mm_s = std::max(peak_wire_mm_s, std::abs(static_cast<int>(wire.speed_mm_s)));
        robot.command(wire);
    }
    void run(double seconds, double v, double w, double limit, bool corrected = true) {
        const int n = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < n; ++i) tick(v, w, limit, corrected);
    }
};

kobuki::BasicSensorData sensors_at(int ms, int left, int right) {
    kobuki::BasicSensorData s;
    s.timestamp_ms = static_cast<std::uint16_t>(ms & 0xFFFF);
    s.left_encoder = static_cast<std::uint16_t>(left & 0xFFFF);
    s.right_encoder = static_cast<std::uint16_t>(right & 0xFFFF);
    return s;
}

}  // namespace

// ---- WheelOdometry ----------------------------------------------------------

TEST(odometry_measures_wheel_speed_from_ticks) {
    WheelOdometry odo;
    CHECK(!odo.valid());
    for (int i = 0; i <= 50; ++i) odo.update(sensors_at(i * 20, i * 16, i * 8));
    CHECK(odo.valid());
    // 16 ticks per 20 ms
    CHECK_NEAR(odo.left_m_s(), 16 * kobuki::kMetersPerTick / 0.02, 1e-6);
    CHECK_NEAR(odo.right_m_s(), 8 * kobuki::kMetersPerTick / 0.02, 1e-6);
    CHECK_NEAR(odo.left_distance_m(), 800 * kobuki::kMetersPerTick, 1e-9);
    CHECK(odo.w_rad_s() < 0.0);  // left wheel faster: turning right
}

TEST(odometry_survives_encoder_and_clock_wrap) {
    WheelOdometry odo;
    for (int i = 0; i <= 20; ++i) {
        odo.update(sensors_at(65400 + i * 20, 65500 + i * 10, 100 - i * 10));
    }
    CHECK(odo.valid());
    CHECK_NEAR(odo.left_m_s(), 10 * kobuki::kMetersPerTick / 0.02, 1e-6);
    CHECK_NEAR(odo.right_m_s(), -10 * kobuki::kMetersPerTick / 0.02, 1e-6);
}

TEST(odometry_is_invalid_across_a_gap_or_a_repeated_packet) {
    WheelOdometry odo;
    odo.update(sensors_at(0, 0, 0));
    odo.update(sensors_at(20, 16, 16));
    CHECK(odo.valid());
    odo.update(sensors_at(20, 16, 16));  // same packet again
    CHECK(!odo.valid());
    odo.update(sensors_at(40, 32, 32));
    CHECK(odo.valid());
    odo.update(sensors_at(540, 400, 400));  // half a second missing
    CHECK(!odo.valid());
    CHECK_EQ(odo.left_m_s(), 0.0);
}

// ---- GyroHeading ------------------------------------------------------------

TEST(gyro_offset_is_learned_at_rest_and_heading_stays_put) {
    Rig rig({.gyro_bias_deg_s = -0.27});
    rig.run(1.5, 0.0, 0.0, 0.1);
    CHECK(rig.drive.gyro().calibrated());
    CHECK_NEAR(rig.drive.gyro().bias_deg_s(), -0.27, 0.05);

    rig.run(20.0, 0.0, 0.0, 0.1);
    // The base's own heading has drifted by about 0.27 * 21.5 = 5.8 degrees...
    const double base_heading = rig.robot.feedback().inertial.angle_centideg / 100.0;
    CHECK(base_heading < -5.0);
    // ...ours has not.
    CHECK(std::abs(rig.drive.gyro().heading_deg()) < 0.3);
}

TEST(gyro_offset_is_not_learned_while_the_robot_is_being_turned) {
    GyroHeading gyro;
    kobuki::Feedback fb;
    fb.has_basic = true;
    fb.has_raw_gyro = true;
    fb.raw_gyro.sample_count = 2;
    for (int i = 0; i < 200; ++i) {
        // Someone turning the robot by hand: the rate swings by several deg/s.
        const double rate = 4.0 * std::sin(i * 0.2);
        const auto digits =
            static_cast<std::int16_t>(std::lround(rate / kobuki::kGyroDegPerSecPerDigit));
        fb.raw_gyro.samples[0].z = digits;
        fb.raw_gyro.samples[1].z = digits;
        gyro.update(fb, kDt, true);
    }
    CHECK(!gyro.calibrated());
    CHECK_EQ(gyro.heading_deg(), 0.0);
}

TEST(gyro_reports_missing_raw_gyro_block) {
    Rig rig({.has_gyro = false});
    rig.run(2.0, 0.0, 0.0, 0.1);
    CHECK(!rig.drive.gyro().gyro_present());
    CHECK(!rig.drive.gyro().calibrated());
}

TEST(gyro_heading_follows_a_spin) {
    Rig rig;
    rig.run(1.5, 0.0, 0.0, 0.1);  // learn the offset
    rig.run(4.0, 0.0, 0.5, 0.1);  // spin left: wheels at -/+ 0.0575 m/s
    rig.run(1.0, 0.0, 0.0, 0.1);
    CHECK(rig.robot.heading_deg() > 90.0);
    CHECK_NEAR(rig.drive.gyro().heading_deg(), rig.robot.heading_deg(), 1.0);
}

// ---- SpeedCorrector ---------------------------------------------------------

TEST(corrector_passes_the_target_through_without_a_measurement) {
    SpeedCorrector c;
    CHECK_EQ(c.update(0.08, 0.0, false, kDt, 0.10), 0.08);
    CHECK_EQ(c.update(-0.08, 0.0, false, kDt, 0.10), -0.08);
    CHECK_EQ(c.update(0.50, 0.0, false, kDt, 0.10), 0.10);  // still capped
    CHECK_EQ(c.update(0.0, 0.0, true, kDt, 0.10), 0.0);
    CHECK(!c.stalled());
}

TEST(corrector_output_is_bounded_and_never_reverses) {
    SpeedCorrector c;
    // Wheel stuck at a third of the target: the command climbs, but only to
    // the smaller of the caller's limit and target + boost.
    double peak = 0.0;
    for (int i = 0; i < 500; ++i) peak = std::max(peak, c.update(0.06, 0.02, true, kDt, 0.10));
    CHECK(peak <= 0.10 + 1e-12);
    CHECK(peak > 0.09);
    SpeedCorrector d;
    for (int i = 0; i < 500; ++i) peak = std::max(peak, d.update(0.06, 0.02, true, kDt, 1.0));
    CHECK(peak <= 0.12 + 1e-12);  // 2 x target
    // Wheel running far too fast: the command falls to zero, never negative.
    SpeedCorrector e;
    double lowest = 1.0;
    for (int i = 0; i < 20; ++i) lowest = std::min(lowest, e.update(0.06, 0.20, true, kDt, 1.0));
    CHECK(lowest >= 0.0);
}

TEST(corrector_flags_a_wheel_that_does_not_turn) {
    SpeedCorrector c;
    double out = 0.0;
    int ticks = 0;
    while (!c.stalled() && ticks < 200) {
        out = c.update(0.05, 0.0, true, kDt, 0.10);
        ++ticks;
    }
    CHECK(c.stalled());
    CHECK(ticks * kDt <= 0.7);  // within 0.6 s plus a tick or two
    CHECK_EQ(out, 0.0);
    CHECK_EQ(c.update(0.05, 0.0, true, kDt, 0.10), 0.0);   // stays stopped
    CHECK_EQ(c.update(0.05, 0.0, false, kDt, 0.10), 0.0);  // also without a measurement
    c.reset();
    CHECK(c.update(0.05, 0.05, true, kDt, 0.10) > 0.0);
}

TEST(corrector_flags_a_runaway_wheel) {
    SpeedCorrector c;
    for (int i = 0; i < 40 && !c.overspeed(); ++i) c.update(0.05, 0.20, true, kDt, 0.10);
    CHECK(c.overspeed());
    SpeedCorrector d;  // also with a zero target
    for (int i = 0; i < 40 && !d.overspeed(); ++i) d.update(0.0, 0.10, true, kDt, 0.10);
    CHECK(d.overspeed());
}

// ---- DriveCorrector on the simulated robot ----------------------------------

TEST(uncorrected_robot_runs_slow_like_the_real_one) {
    Rig rig;
    rig.run(4.0, 0.10, 0.0, 0.10, false);
    // Real robot, wheels up: 0.10 asked for 4 s gave about 0.25-0.29 m.
    CHECK(rig.robot.left_travel_m() > 0.24);
    CHECK(rig.robot.left_travel_m() < 0.31);
}

TEST(corrected_robot_reaches_the_requested_speed) {
    for (double shortfall : {0.030, 0.046}) {  // wheels in the air, on the floor
        Rig rig({.shortfall_m_s = shortfall});
        rig.run(1.5, 0.0, 0.0, 0.10);
        rig.run(1.0, 0.05, 0.0, 0.10);
        CHECK_NEAR(rig.robot.left_speed_m_s(), 0.05, 0.002);
        CHECK_NEAR(rig.robot.right_speed_m_s(), 0.05, 0.002);
        const double before = rig.robot.left_travel_m();
        rig.run(3.0, 0.05, 0.0, 0.10);
        CHECK_NEAR(rig.robot.left_travel_m() - before, 0.15, 0.003);
        CHECK(rig.peak_wire_mm_s <= 100);
        CHECK(!rig.drive.stalled());
        CHECK(!rig.drive.overspeed());
    }
}

TEST(corrected_robot_does_not_overshoot_much) {
    Rig rig;
    rig.run(1.0, 0.0, 0.0, 0.7);
    double peak = 0.0;
    for (int i = 0; i < 200; ++i) {
        rig.tick(0.20, 0.0, 0.7);
        peak = std::max(peak, rig.robot.left_speed_m_s());
    }
    // A sudden jump of target is the worst case (about 15% over); the
    // controller never does this, it ramps (checked further down).
    CHECK(peak < 0.20 * 1.20);
    CHECK_NEAR(rig.robot.left_speed_m_s(), 0.20, 0.004);
}

TEST(corrected_reverse_and_spin_reach_speed_too) {
    Rig back;
    back.run(3.0, -0.06, 0.0, 0.10);
    CHECK_NEAR(back.robot.left_speed_m_s(), -0.06, 0.002);

    Rig spin;
    spin.run(3.0, 0.0, 0.5, 0.10);  // wheels at -/+ 0.0575
    CHECK_NEAR(spin.robot.left_speed_m_s(), -0.0575, 0.003);
    CHECK_NEAR(spin.robot.right_speed_m_s(), 0.0575, 0.003);
    CHECK(spin.wire.radius_mm == 1);  // still sent as a spin
}

TEST(jammed_wheel_stops_the_robot) {
    Rig rig;
    rig.run(2.0, 0.05, 0.0, 0.10);
    rig.robot.jam_left_wheel(true);
    const double right_before = rig.robot.right_travel_m();
    rig.run(1.0, 0.05, 0.0, 0.10);
    CHECK(rig.drive.stalled());
    CHECK_EQ(rig.wire.speed_mm_s, 0);
    CHECK(rig.peak_wire_mm_s <= 100);
    // The free wheel went on for the 0.6 s it takes to be sure, no further.
    CHECK(rig.robot.right_travel_m() - right_before < 0.05);
    rig.run(1.0, 0.05, 0.0, 0.10);  // stays stopped until reset
    CHECK_EQ(rig.wire.speed_mm_s, 0);
    CHECK_NEAR(rig.robot.right_speed_m_s(), 0.0, 1e-6);
}

TEST(encoders_that_stop_counting_stop_the_robot) {
    Rig rig;
    rig.run(2.0, 0.05, 0.0, 0.10);
    rig.robot.freeze_encoders(true);
    const double before = rig.robot.left_travel_m();
    double fastest = 0.0;
    for (int i = 0; i < 100; ++i) {
        rig.tick(0.05, 0.0, 0.10);
        fastest = std::max(fastest, rig.robot.left_speed_m_s());
    }
    CHECK(rig.drive.stalled());
    CHECK_EQ(rig.wire.speed_mm_s, 0);
    CHECK(rig.peak_wire_mm_s <= 100);    // the cap held while it was blind
    CHECK(fastest <= 0.10);              // so the true speed stayed under it
    CHECK(rig.robot.left_travel_m() - before < 0.08);
    CHECK_NEAR(rig.robot.left_speed_m_s(), 0.0, 1e-3);
}

TEST(robot_that_cannot_move_at_start_is_stopped) {
    Rig rig;
    rig.robot.jam_left_wheel(true);
    rig.run(1.5, 0.05, 0.0, 0.10);
    CHECK(rig.drive.stalled());
    CHECK_EQ(rig.wire.speed_mm_s, 0);
}

// ---- BaseController with the correction -------------------------------------

namespace {

// The runtime's controller driving the simulated robot.
struct ControllerRig {
    sim::BaseModel robot;
    BaseController controller;
    core::TimeNs now = core::kNsPerSec;
    BaseState state{};
    int peak_wire_mm_s = 0;

    explicit ControllerRig(BaseLimits limits = {}, sim::BaseModelConfig config = {})
        : robot(config), controller(limits) {}

    double fastest_m_s = 0.0;  // true wheel speed, either direction

    void run(double seconds, double v, double w) {
        const int n = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < n; ++i) {
            robot.step(kDt);
            fastest_m_s = std::max({fastest_m_s, std::abs(robot.left_speed_m_s()),
                                    std::abs(robot.right_speed_m_s())});
            now += kTick;
            state = controller.tick(robot.feedback(), {.v_m_s = v, .w_rad_s = w, .stamp_ns = now},
                                    now);
            peak_wire_mm_s = std::max(
                peak_wire_mm_s, std::abs(static_cast<int>(state.wire_command.speed_mm_s)));
            robot.command(state.wire_command);
        }
    }
};

}  // namespace

TEST(controller_makes_the_robot_really_go_at_the_requested_speed) {
    ControllerRig on;
    on.run(3.0, 0.20, 0.0);
    CHECK(on.state.speed_feedback_ok);
    CHECK_NEAR(on.robot.left_speed_m_s(), 0.20, 0.004);
    CHECK(on.fastest_m_s < 0.20 * 1.05);  // ramped up, so hardly any overshoot
    CHECK_NEAR(on.state.v_measured_m_s, 0.20, 0.006);
    CHECK_NEAR(on.state.v_out_m_s, 0.20, 1e-9);  // the request itself is unchanged
    CHECK(on.state.v_wire_m_s > 0.21);           // the wire carries the extra
    CHECK_EQ(on.state.faults_latched, 0);

    ControllerRig off({.speed_correction = false});
    off.run(3.0, 0.20, 0.0);
    CHECK(off.robot.left_speed_m_s() < 0.185);
    CHECK_EQ(off.state.wire_command.speed_mm_s, 200);
}

TEST(controller_wire_command_respects_the_wheel_cap) {
    // A robot that falls far short: the command saturates at the cap.
    ControllerRig rig({.max_v_m_s = 0.10, .max_wheel_command_m_s = 0.12},
                      {.shortfall_m_s = 0.08, .shortfall_decay_per_s = 0.0});
    rig.run(3.0, 0.10, 0.0);
    CHECK(rig.peak_wire_mm_s <= 120);
    CHECK(rig.peak_wire_mm_s >= 118);
    CHECK_EQ(rig.state.faults_latched, 0);  // slow, but turning: not a stall
}

TEST(controller_latches_a_stall_and_resumes_only_after_a_clear) {
    ControllerRig rig;
    rig.run(2.0, 0.10, 0.0);
    rig.robot.jam_left_wheel(true);
    rig.run(1.0, 0.10, 0.0);
    CHECK(rig.state.faults_latched & kFaultWheelStall);
    CHECK_EQ(rig.state.wire_command.speed_mm_s, 0);
    CHECK_EQ(rig.state.v_out_m_s, 0.0);

    rig.robot.jam_left_wheel(false);
    rig.run(1.0, 0.10, 0.0);  // freed, but nobody cleared the fault
    CHECK_EQ(rig.state.wire_command.speed_mm_s, 0);
    CHECK_EQ(rig.state.faults_active, 0);

    CHECK(rig.controller.safety().clear_latched());
    rig.run(2.0, 0.10, 0.0);
    CHECK_EQ(rig.state.faults_latched, 0);
    CHECK_NEAR(rig.robot.left_speed_m_s(), 0.10, 0.003);

    char text[96];
    describe_faults(kFaultWheelStall | kFaultOverspeed, text, sizeof(text));
    CHECK(std::strstr(text, "WHEEL_STALL") != nullptr);
    CHECK(std::strstr(text, "OVERSPEED") != nullptr);
}

TEST(controller_stops_and_ramps_do_not_look_like_a_runaway) {
    // Bumper at full speed: the wheels take a moment to stop. That must end
    // as a bumper fault only.
    ControllerRig rig;
    rig.run(3.0, 0.5, 0.0);
    rig.robot.set_bumper(kobuki::bumper::kCenter);
    rig.run(0.1, 0.5, 0.0);
    CHECK_EQ(rig.state.wire_command.speed_mm_s, 0);
    rig.robot.set_bumper(0);
    rig.run(2.0, 0.5, 0.0);
    CHECK_EQ(rig.state.faults_latched, kFaultBumper);
    CHECK(rig.controller.safety().clear_latched());

    // Full speed, then the operator lets go: ramp down, no fault.
    rig.run(3.0, 0.5, 0.0);
    rig.run(2.0, 0.0, 0.0);
    CHECK_EQ(rig.state.faults_latched, 0);
    CHECK_NEAR(rig.robot.left_speed_m_s(), 0.0, 1e-3);

    // Forward to reverse at full speed.
    rig.run(2.0, 0.5, 0.0);
    rig.run(3.0, -0.5, 0.0);
    CHECK_EQ(rig.state.faults_latched, 0);
    CHECK_NEAR(rig.robot.left_speed_m_s(), -0.5, 0.01);
}

TEST(controller_reports_heading_with_the_gyro_offset_removed) {
    ControllerRig rig;
    rig.run(2.0, 0.0, 0.0);
    CHECK(rig.state.gyro_calibrated);
    CHECK_NEAR(rig.state.gyro_bias_deg_s, -0.27, 0.05);
    rig.run(3.0, 0.0, 1.0);
    rig.run(1.0, 0.0, 0.0);
    CHECK_NEAR(rig.state.heading_deg, rig.robot.heading_deg(), 1.5);
    CHECK(rig.robot.heading_deg() > 150.0);
}

// ---- Wire format ------------------------------------------------------------

TEST(spin_with_a_trace_of_forward_speed_is_still_sent_as_a_spin) {
    kobuki::BaseControl c = kobuki::to_base_control(0.0002, 0.8);
    CHECK_EQ(c.radius_mm, 1);
    CHECK_EQ(c.speed_mm_s, 92);  // 0.8 rad/s x 0.115 m
    c = kobuki::to_base_control(-0.0005, 0.8);
    CHECK_EQ(c.radius_mm, 1);
    CHECK_EQ(c.speed_mm_s, 92);
    c = kobuki::to_base_control(0.0005, -0.8);
    CHECK_EQ(c.radius_mm, -1);
    CHECK_EQ(c.speed_mm_s, 92);
}

TEST(builder_and_decoder_agree_on_raw_gyro) {
    kobuki::RawGyro gyro;
    gyro.frame_id = 7;
    gyro.sample_count = 3;
    gyro.samples[0] = {.x = 1, .y = -2, .z = -31};
    gyro.samples[2] = {.x = 0, .y = 0, .z = 1234};
    kobuki::PacketBuilder p;
    p.add_basic_sensor_data({});
    p.add_raw_gyro(gyro);
    kobuki::FrameParser parser;
    bool got = false;
    for (std::uint8_t b : p.finish()) got = parser.push(b) || got;
    CHECK(got);
    const kobuki::Feedback fb = kobuki::decode_feedback(parser.payload());
    CHECK(fb.has_raw_gyro);
    CHECK_EQ(fb.raw_gyro.frame_id, 7);
    CHECK_EQ(fb.raw_gyro.sample_count, 3);
    CHECK_EQ(fb.raw_gyro.samples[0].z, -31);
    CHECK_EQ(fb.raw_gyro.samples[2].z, 1234);
    CHECK_EQ(fb.bad_size_subpayloads, 0);
}

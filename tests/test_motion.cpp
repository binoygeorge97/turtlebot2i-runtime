// test_motion.cpp — bounded moves (MotionExecutor) against the simulated base,
// set up to misbehave the way the real robot did on the floor.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "control/drive_corrector.hpp"
#include "control/motion_executor.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "sim/base_model.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kDt = 0.02;
constexpr double kWheelCap = 0.10;  // the drive program's cap
constexpr double kDegPerRad = 180.0 / 3.14159265358979323846;

// The floor, as measured: big shortfall, the right wheel covers 2% more
// ground than its encoder says, the left wheel is slower to get going, and
// a turn loses a tenth of its rotation.
sim::BaseModelConfig floor_robot() {
    sim::BaseModelConfig c;
    c.shortfall_m_s = 0.046;
    c.right_ground_scale = 1.02;
    c.left_shortfall_extra_m_s = 0.004;
    c.turn_scrub = 0.10;
    return c;
}

// Robot, speed correction and move planning wired the way kobuki_drive does it.
struct Rig {
    sim::BaseModel robot;
    DriveCorrector drive;
    MotionExecutor motion;
    kobuki::BaseControl wire{};
    double min_speed_seen = 1.0;   // lowest forward speed while a move was running
    bool track_min = false;
    bool fake_dead_gyro = false;   // gyro "calibrated" but its heading never changes
    const kobuki::BaseControl* pushed_by_hand = nullptr;  // wheels made to roll regardless

    explicit Rig(sim::BaseModelConfig robot_config = floor_robot(), MotionConfig motion_config = {})
        : robot(robot_config), motion(motion_config) {}

    void tick() {
        robot.step(kDt);
        const kobuki::Feedback fb = robot.feedback();
        drive.observe(fb, wire.speed_mm_s == 0);
        MotionInput in;
        in.dt_s = drive.wheels().dt_s();
        in.distance_m = drive.wheels().distance_m();
        in.v_m_s = drive.wheels().v_m_s();
        in.encoder_heading_deg = (drive.wheels().right_distance_m() -
                                  drive.wheels().left_distance_m()) /
                                 kobuki::kWheelBaseM * kDegPerRad;
        in.gyro_heading_deg = fake_dead_gyro ? 0.0 : drive.gyro().heading_deg();
        in.gyro_ok = drive.gyro().calibrated() && drive.gyro().gyro_present();
        in.stationary = drive.wheels().stationary();
        const MotionOutput want = motion.update(in);
        const DriveCommand out = drive.correct(want.v_m_s, want.w_rad_s, kWheelCap);
        wire = kobuki::to_base_control(out.v_m_s, out.w_rad_s);
        robot.command(pushed_by_hand ? *pushed_by_hand : wire);
        if (track_min && motion.phase() == MovePhase::Running) {
            min_speed_seen = std::min(min_speed_seen, robot.left_speed_m_s());
        }
    }
    void rest(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tick();
    }
    // Run until the move ends (or 30 s pass) and return its report.
    MoveReport finish() {
        for (int i = 0; i < 1500; ++i) {
            tick();
            if (auto r = motion.take_report()) return *r;
        }
        MoveReport never;
        never.end = MoveEnd::TimedOut;
        never.seconds = -1.0;
        return never;
    }
    MoveReport forward(double m) {
        CHECK(motion.start_forward(m) == MotionExecutor::Start::Started);
        return finish();
    }
    MoveReport turn(double deg) {
        CHECK(motion.start_turn(deg) == MotionExecutor::Start::Started);
        return finish();
    }
};

}  // namespace

// ---- The faults, before the fix --------------------------------------------

TEST(sim_floor_robot_creeps_left_when_driven_straight_by_the_encoders) {
    // No heading hold: just ask for straight, corrected per wheel.
    sim::BaseModel robot(floor_robot());
    DriveCorrector drive;
    kobuki::BaseControl wire{};
    for (int i = 0; i < 300; ++i) {
        robot.step(kDt);
        drive.observe(robot.feedback(), wire.speed_mm_s == 0);
        const double v = (i >= 75 && i < 275) ? 0.05 : 0.0;  // 4 s = 20 cm
        const DriveCommand out = drive.correct(v, 0.0, kWheelCap);
        wire = kobuki::to_base_control(out.v_m_s, out.w_rad_s);
        robot.command(wire);
    }
    CHECK(robot.heading_deg() > 0.4);   // the floor drive saw 0.4 to 1.2
    CHECK(robot.heading_deg() < 1.5);
}

// ---- Straights ---------------------------------------------------------------

TEST(forward_holds_heading_and_distance) {
    Rig rig;
    rig.rest(1.5);
    const MoveReport r = rig.forward(0.20);
    CHECK(r.end == MoveEnd::Reached);
    CHECK(r.source == HeadingSource::Gyro);
    CHECK_NEAR(r.achieved, 0.20, 0.005);
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 0.25);
    CHECK_NEAR(rig.robot.y_m(), 0.0, 0.003);
}

TEST(nine_steps_do_not_pile_up_heading_error) {
    Rig rig;
    rig.rest(1.5);
    for (int i = 0; i < 9; ++i) {
        const MoveReport r = rig.forward(0.20);
        CHECK(r.end == MoveEnd::Reached);
        rig.rest(0.5);
    }
    // The same nine steps crept about 6 degrees on the floor. What is left
    // here is the gyro's own slow drift (its offset is only known to about
    // 0.01 deg/s), which no amount of control can see.
    CHECK_NEAR(rig.motion.heading_error_deg(), 0.0, 0.2);
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 0.7);
    CHECK_NEAR(rig.robot.x_m(), 1.80, 0.03);
    CHECK_NEAR(rig.robot.y_m(), 0.0, 0.02);
}

TEST(forward_without_gyro_falls_back_to_the_encoders) {
    sim::BaseModelConfig c = floor_robot();
    c.has_gyro = false;
    Rig rig(c);
    rig.rest(1.5);
    const MoveReport r = rig.forward(0.20);
    CHECK(r.end == MoveEnd::Reached);
    CHECK(r.source == HeadingSource::Encoders);
    CHECK_NEAR(r.achieved, 0.20, 0.005);
    CHECK_NEAR(r.encoder_turn_deg, 0.0, 0.3);  // straight by the encoders, as before
}

TEST(forward_can_be_extended_without_stopping) {
    Rig rig;
    rig.rest(1.5);
    CHECK(rig.motion.start_forward(0.10) == MotionExecutor::Start::Started);
    for (int i = 0; i < 75; ++i) rig.tick();  // 1.5 s in, about 6 cm done
    rig.track_min = true;
    CHECK(rig.motion.start_forward(0.10) == MotionExecutor::Start::Extended);
    for (int i = 0; i < 60; ++i) rig.tick();  // through where the first 10 cm ended
    CHECK(rig.min_speed_seen > 0.04);         // never slowed down for it
    rig.track_min = false;
    const MoveReport r = rig.finish();
    CHECK(r.end == MoveEnd::Reached);
    CHECK_NEAR(r.requested, 0.20, 1e-9);
    CHECK_NEAR(r.achieved, 0.20, 0.005);
}

TEST(forward_never_has_more_than_the_limit_ahead) {
    Rig rig;
    rig.rest(1.5);
    CHECK(rig.motion.start_forward(0.31) == MotionExecutor::Start::BadAmount);
    CHECK(rig.motion.start_forward(0.30) == MotionExecutor::Start::Started);
    rig.tick();
    CHECK(rig.motion.start_forward(0.30) == MotionExecutor::Start::BadAmount);  // nothing to add
    for (int i = 0; i < 150; ++i) rig.tick();
    CHECK(rig.motion.start_forward(0.30) == MotionExecutor::Start::Extended);
    CHECK(rig.motion.to_go() <= 0.30 + 1e-9);
    CHECK(rig.motion.start_turn(10.0) == MotionExecutor::Start::Busy);
    rig.motion.abort();
}

// ---- Turns -------------------------------------------------------------------

TEST(turns_of_every_size_end_within_a_degree) {
    for (const double angle : {2.0, 4.0, 6.0, 8.0, 10.0, 20.0, 30.0, -3.0, -10.0, -30.0, 90.0}) {
        Rig rig;
        rig.rest(1.5);
        const MoveReport r = rig.turn(angle);
        CHECK(r.end == MoveEnd::Reached);
        CHECK(r.source == HeadingSource::Gyro);
        if (std::abs(rig.robot.heading_deg() - angle) > 1.0) {
            std::printf("    turn %+.0f ended at %+.2f\n", angle, rig.robot.heading_deg());
        }
        CHECK_NEAR(rig.robot.heading_deg(), angle, 1.0);
    }
}

TEST(what_a_turn_leaves_over_the_next_move_takes_out) {
    Rig rig;
    rig.rest(1.5);
    double asked = 0.0;
    // The floor drive's kind of path: small turns either way between steps.
    for (const double angle : {10.0, -10.0, -6.0, 12.0, -8.0, 5.0, 7.0, -15.0}) {
        rig.turn(angle);
        asked += angle;
        rig.rest(0.3);
        rig.forward(0.20);
        rig.rest(0.3);
    }
    CHECK_NEAR(rig.motion.heading_error_deg(), 0.0, 0.2);  // by the gyro
    CHECK_NEAR(rig.robot.heading_deg(), asked, 0.8);       // in truth, gyro drift included
}

TEST(turn_without_gyro_uses_the_encoders) {
    sim::BaseModelConfig c = floor_robot();
    c.has_gyro = false;
    Rig rig(c);
    rig.rest(1.5);
    const MoveReport r = rig.turn(20.0);
    CHECK(r.end == MoveEnd::Reached);
    CHECK(r.source == HeadingSource::Encoders);
    CHECK_NEAR(r.encoder_turn_deg, 20.0, 1.0);
    // The encoders cannot see the scrub, so the robot really turned less.
    CHECK_NEAR(rig.robot.heading_deg(), 18.0, 1.0);
}

TEST(turn_with_a_dead_gyro_is_ended_by_the_encoders) {
    Rig rig;
    rig.rest(1.5);
    rig.fake_dead_gyro = true;
    rig.rest(0.1);
    const MoveReport r = rig.turn(10.0);
    CHECK(r.end == MoveEnd::Overran);
    CHECK(std::abs(rig.robot.heading_deg()) < 25.0);  // 1.5 x 10 + 5, less the scrub, plus coasting
}

TEST(aborted_turn_starts_again_from_where_the_robot_points) {
    Rig rig;
    rig.rest(1.5);
    CHECK(rig.motion.start_turn(30.0) == MotionExecutor::Start::Started);
    for (int i = 0; i < 40; ++i) rig.tick();
    rig.motion.abort();
    const auto r = rig.motion.take_report();
    CHECK(r.has_value() && r->end == MoveEnd::Aborted);
    rig.rest(1.0);
    const double here = rig.robot.heading_deg();
    CHECK(here > 3.0 && here < 27.0);
    CHECK_NEAR(rig.motion.heading_error_deg(), 0.0, 0.05);
    rig.forward(0.10);
    CHECK_NEAR(rig.robot.heading_deg(), here, 0.3);  // did not swing round to finish the turn
}

TEST(robot_turned_by_hand_is_not_swung_back) {
    Rig rig;
    rig.rest(1.5);
    // Someone turns the robot 20 degrees while it is idle: the wheels roll.
    const kobuki::BaseControl spin = kobuki::to_base_control(0.0, 1.0);
    rig.pushed_by_hand = &spin;
    rig.rest(0.8);
    rig.pushed_by_hand = nullptr;
    rig.rest(1.0);
    const double here = rig.robot.heading_deg();
    CHECK(std::abs(here) > 5.0);
    const MoveReport r = rig.forward(0.10);
    CHECK(r.reanchored);
    CHECK_NEAR(rig.robot.heading_deg(), here, 0.3);
}

TEST(gyro_drift_at_rest_does_not_become_a_heading_error) {
    Rig rig;
    rig.rest(1.5);
    // Feed a heading that wanders while the wheels are still.
    MotionExecutor motion;
    MotionInput in;
    in.dt_s = kDt;
    in.gyro_ok = true;
    in.stationary = true;
    for (int i = 0; i < 3000; ++i) {  // a minute at 0.05 deg/s
        in.gyro_heading_deg = 0.05 * kDt * i;
        (void)motion.update(in);
    }
    CHECK_NEAR(motion.heading_error_deg(), 0.0, 1e-9);
}

TEST(move_that_cannot_progress_times_out) {
    Rig rig;
    rig.rest(1.5);
    rig.robot.freeze_encoders(true);  // distance never grows
    const MoveReport r = rig.forward(0.05);
    CHECK(r.end == MoveEnd::TimedOut);
    CHECK(r.seconds > 0.0 && r.seconds < 12.0);
}

TEST(moves_are_refused_before_the_first_packet_and_for_bad_amounts) {
    MotionExecutor motion;
    CHECK(motion.start_forward(0.1) == MotionExecutor::Start::NotReady);
    (void)motion.update({});
    CHECK(motion.start_forward(0.0) == MotionExecutor::Start::BadAmount);
    CHECK(motion.start_forward(-0.1) == MotionExecutor::Start::BadAmount);
    CHECK(motion.start_turn(0.0) == MotionExecutor::Start::BadAmount);
    CHECK(motion.start_turn(std::nan("")) == MotionExecutor::Start::BadAmount);
}

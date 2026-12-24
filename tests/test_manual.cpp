// test_manual.cpp — steering by hand (ManualDrive): first the rules by
// themselves, then against the simulated base set up like the real floor.

#include <algorithm>
#include <cmath>

#include "control/drive_corrector.hpp"
#include "control/manual_drive.hpp"
#include "control/motion_executor.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "sim/base_model.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kDt = 0.02;
constexpr double kWheelCap = 0.10;  // the drive program's cap
constexpr double kHalfBase = kobuki::kWheelBaseM / 2.0;
constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;

ManualInput moving(double heading_deg = 0.0) {
    ManualInput in;
    in.dt_s = kDt;
    in.heading_deg = heading_deg;
    in.heading_ok = true;
    in.stationary = false;
    return in;
}

// Keeps asking for the same thing for `seconds`, like a held key does.
ManualOutput hold(ManualDrive& manual, double v, double w, double seconds, ManualInput in = moving()) {
    ManualOutput out;
    for (int i = 0; i < static_cast<int>(seconds / kDt + 0.5); ++i) {
        (void)manual.request(v, w);
        out = manual.update(in);
    }
    return out;
}

double left_of(const ManualOutput& o) { return o.v_label_m_s - o.w_label_rad_s * kHalfBase; }
double right_of(const ManualOutput& o) { return o.v_label_m_s + o.w_label_rad_s * kHalfBase; }

}  // namespace

// ---- The rules ------------------------------------------------------------------

TEST(manual_is_idle_until_asked_to_move) {
    ManualDrive manual;
    CHECK(!manual.active());
    CHECK(manual.request(0.0, 0.0) == ManualDrive::Request::Accepted);
    CHECK(!manual.active());   // zero starts nothing
    const ManualOutput out = manual.update(moving());
    CHECK_EQ(out.v_m_s, 0.0);
    CHECK_EQ(out.w_rad_s, 0.0);
    CHECK(manual.request(0.05, 0.0) == ManualDrive::Request::Accepted);
    CHECK(manual.active());
}

TEST(manual_speeds_up_gradually_and_slows_down_faster) {
    ManualConfig c;
    ManualDrive manual(c);
    (void)manual.request(0.05, 0.0);
    ManualOutput out = manual.update(moving());
    CHECK_NEAR(out.v_label_m_s, c.creep_m_s, 1e-9);          // starts at the creep speed, not full
    out = hold(manual, 0.05, 0.0, 0.12);
    CHECK(out.v_label_m_s > 0.03 && out.v_label_m_s < 0.045);  // on its way
    out = hold(manual, 0.05, 0.0, 0.5);
    CHECK_NEAR(out.v_label_m_s, 0.05, 1e-9);                 // there, and no further
    out = hold(manual, 0.05, 0.0, 1.0);
    CHECK_NEAR(out.v_label_m_s, 0.05, 1e-9);

    // The key is let go: down to zero in 0.2 s, never below.
    out = hold(manual, 0.0, 0.0, 0.1);
    CHECK(out.v_label_m_s > 0.0 && out.v_label_m_s < 0.05);
    out = hold(manual, 0.0, 0.0, 0.14);
    CHECK_EQ(out.v_label_m_s, 0.0);
}

TEST(manual_never_drives_backwards) {
    ManualDrive manual;
    CHECK(manual.request(-0.01, 0.0) == ManualDrive::Request::NoReverse);
    CHECK(!manual.active());
    // A refused request leaves the one before it alone.
    (void)hold(manual, 0.05, 0.0, 1.0);
    CHECK(manual.request(-0.05, 0.0) == ManualDrive::Request::NoReverse);
    CHECK_NEAR(manual.requested_v_m_s(), 0.05, 1e-12);
    CHECK(manual.request(std::nan(""), 0.0) == ManualDrive::Request::BadNumber);
    CHECK(manual.request(0.05, std::nan("")) == ManualDrive::Request::BadNumber);
    // Forward speed never goes below zero on the way down either.
    for (int i = 0; i < 60; ++i) {
        (void)manual.request(0.0, 0.0);
        CHECK(manual.update(moving()).v_label_m_s >= 0.0);
    }
}

TEST(manual_keeps_every_wheel_within_the_limit_and_the_curve_its_shape) {
    ManualConfig c;
    c.wheel_limit_m_s = 0.05;
    ManualDrive manual(c);
    // Far too fast and turning: both scaled by the same factor.
    CHECK(manual.request(0.20, 1.0) == ManualDrive::Request::Limited);
    CHECK_NEAR(manual.requested_v_m_s() / manual.requested_w_rad_s(), 0.20, 1e-9);
    CHECK_NEAR(manual.requested_v_m_s() + manual.requested_w_rad_s() * kHalfBase, 0.05, 1e-9);

    // Whatever is asked, however long, no wheel exceeds the limit.
    const double asks[][2] = {{0.05, 0.0}, {0.05, 0.5}, {0.0, 3.0}, {1.0, -2.0}, {0.03, -0.4}, {0.0, -9.0}};
    for (const auto& ask : asks) {
        for (int i = 0; i < 100; ++i) {
            (void)manual.request(ask[0], ask[1]);
            const ManualOutput out = manual.update(moving());
            CHECK(std::abs(left_of(out)) <= 0.05 + 1e-9);
            CHECK(std::abs(right_of(out)) <= 0.05 + 1e-9);
            // With the heading correction on top it still fits under the drive program's cap.
            CHECK(std::abs(out.v_m_s) + std::abs(out.w_rad_s) * kHalfBase <= kWheelCap);
        }
    }
}

TEST(manual_stops_at_once_when_the_requests_stop_coming) {
    ManualConfig c;
    ManualDrive manual(c);
    (void)hold(manual, 0.05, 0.2, 1.0);
    CHECK(manual.active());
    // Nobody asks any more. For up to the time limit it carries on...
    ManualOutput out;
    int steps = 0;
    while (manual.active() && steps < 100) {
        out = manual.update(moving());
        ++steps;
    }
    // ...and then it is zero, in one step, not ramped.
    CHECK(steps * kDt > c.request_timeout_s - 1e-9);
    CHECK(steps * kDt <= c.request_timeout_s + 2 * kDt);
    CHECK_EQ(out.v_m_s, 0.0);
    CHECK_EQ(out.w_rad_s, 0.0);
    CHECK(manual.take_end() == ManualEnd::TimedOut);
    CHECK(!manual.take_end().has_value());   // handed out once
    CHECK_EQ(manual.update(moving()).v_m_s, 0.0);
}

TEST(manual_a_zero_request_does_not_time_out_but_finishes_at_rest) {
    ManualConfig c;
    ManualDrive manual(c);
    (void)hold(manual, 0.05, 0.0, 1.0);
    (void)manual.request(0.0, 0.0);   // key let go, then silence
    ManualInput in = moving();
    for (int i = 0; i < 15; ++i) (void)manual.update(in);   // ramping down: 0.3 s
    CHECK(manual.active());
    CHECK(!manual.take_end().has_value());
    in.stationary = true;   // the wheels have stopped
    for (int i = 0; i < 20 && manual.active(); ++i) (void)manual.update(in);
    CHECK(!manual.active());
    CHECK(manual.take_end() == ManualEnd::Finished);
}

TEST(manual_stop_is_immediate_and_leaves_nothing_behind) {
    ManualDrive manual;
    (void)hold(manual, 0.05, 0.3, 1.0);
    manual.stop();
    CHECK(!manual.active());
    CHECK(!manual.take_end().has_value());
    CHECK_EQ(manual.update(moving()).v_m_s, 0.0);
    CHECK(!manual.going_forward());
    // The next session starts from standstill, not from the old speed.
    (void)manual.request(0.05, 0.0);
    CHECK(manual.update(moving()).v_label_m_s <= ManualConfig{}.creep_m_s + 1e-9);
}

TEST(manual_changes_direction_of_turn_through_zero) {
    ManualDrive manual;
    (void)hold(manual, 0.0, 0.3, 1.0);
    double previous = manual.update(moving()).w_label_rad_s;
    CHECK(previous > 0.25);
    bool only_ever_towards_the_new_side = true;
    bool was_zero_on_the_way = false;
    for (int i = 0; i < 60; ++i) {
        (void)manual.request(0.0, -0.3);
        const double w = manual.update(moving()).w_label_rad_s;
        if (w > previous + 1e-12) only_ever_towards_the_new_side = false;
        if (w == 0.0) was_zero_on_the_way = true;
        previous = w;
    }
    CHECK(only_ever_towards_the_new_side);
    CHECK(was_zero_on_the_way);   // slowed to a stop first, then started the other way
    CHECK_NEAR(previous, -0.3, 1e-9);
}

TEST(manual_holds_heading_on_a_straight_only_after_the_turn_has_died) {
    ManualConfig c;
    ManualDrive manual(c);
    // Turning left while driving: no hold, the label is the output.
    double heading = 0.0;
    ManualOutput out;
    for (int i = 0; i < 100; ++i) {
        (void)manual.request(0.03, 0.2);
        heading += 0.2 / kRadPerDeg * kDt;   // the body follows the command
        out = manual.update(moving(heading));
        CHECK_EQ(out.w_rad_s, out.w_label_rad_s);
    }
    CHECK(!manual.holding_heading());

    // The turn key is let go. The body coasts on round a little while the
    // wheels even out; nothing is held yet, so nothing pulls it back.
    for (int i = 0; i < 12; ++i) {
        (void)manual.request(0.05, 0.0);
        heading += 3.0 * kDt;
        out = manual.update(moving(heading));
        CHECK(!manual.holding_heading());
    }
    // Now it runs straight. The heading is taken where the robot points NOW.
    for (int i = 0; i < 40; ++i) {
        (void)manual.request(0.05, 0.0);
        out = manual.update(moving(heading));
    }
    CHECK(manual.holding_heading());
    CHECK_NEAR(manual.heading_error_deg(), 0.0, 1e-9);
    CHECK_NEAR(out.w_rad_s, 0.0, 1e-9);

    // The robot creeps left by a degree: steered back right, and the label stays zero.
    out = hold(manual, 0.05, 0.0, 0.1, moving(heading + 1.0));
    CHECK(out.w_rad_s < 0.0);
    CHECK_NEAR(out.w_rad_s, -c.heading_kp * 1.0 * kRadPerDeg, 1e-9);
    CHECK_EQ(out.w_label_rad_s, 0.0);
    CHECK_NEAR(out.v_label_m_s, 0.05, 1e-9);

    // A big error cannot take more than its share of the forward speed.
    out = hold(manual, 0.05, 0.0, 0.1, moving(heading + 40.0));
    CHECK_NEAR(std::abs(out.w_rad_s) * kHalfBase, c.heading_authority * 0.05, 1e-9);

    // Asking for a turn drops the hold at once.
    (void)manual.request(0.05, -0.1);
    out = manual.update(moving(heading + 1.0));
    CHECK(!manual.holding_heading());
    CHECK_EQ(out.w_rad_s, out.w_label_rad_s);
}

TEST(manual_setting_off_straight_from_rest_holds_the_heading_it_stood_at) {
    ManualDrive manual;
    ManualInput in = moving(12.0);
    in.stationary = true;
    (void)manual.request(0.05, 0.0);
    (void)manual.update(in);
    CHECK(manual.holding_heading());
    // The left wheel is slower to start and the robot swings half a degree
    // left in the first moments: that is an error to take out, not the new heading.
    const ManualOutput out = hold(manual, 0.05, 0.0, 0.2, moving(12.5));
    CHECK_NEAR(manual.heading_error_deg(), -0.5, 1e-9);
    CHECK(out.w_rad_s < 0.0);
    CHECK_EQ(out.w_label_rad_s, 0.0);
}

TEST(manual_a_short_tap_still_moves_the_wheels) {
    // A wheel of this base does not turn below about 0.02 m/s. A tap of a
    // tenth of a second must get past that, or it does nothing at all.
    ManualDrive manual;
    const ManualOutput out = hold(manual, 0.0, 0.35, 0.1);
    CHECK(right_of(out) >= ManualConfig{}.creep_m_s - 1e-9);
    CHECK(left_of(out) <= -ManualConfig{}.creep_m_s + 1e-9);
    // But a wheel that is only asked for a crawl is not pushed up to it.
    ManualDrive gentle;
    const ManualOutput slow = hold(gentle, 0.01, 0.0, 1.0);
    CHECK_NEAR(slow.v_label_m_s, 0.01, 1e-9);
}

TEST(manual_does_not_hold_heading_without_a_gyro) {
    ManualDrive manual;
    ManualInput in = moving(0.0);
    in.heading_ok = false;
    (void)hold(manual, 0.05, 0.0, 2.0, in);
    in.heading_deg = 5.0;
    const ManualOutput out = hold(manual, 0.05, 0.0, 0.1, in);
    CHECK(!manual.holding_heading());
    CHECK_EQ(out.w_rad_s, 0.0);
}

// ---- Against the simulated floor robot --------------------------------------------

namespace {

sim::BaseModelConfig floor_robot() {
    sim::BaseModelConfig c;
    c.shortfall_m_s = 0.046;
    c.right_ground_scale = 1.02;
    c.left_shortfall_extra_m_s = 0.004;
    c.turn_scrub = 0.10;
    return c;
}

// Robot, speed correction and hand steering wired the way kobuki_drive does it.
struct HandRig {
    sim::BaseModel robot{floor_robot()};
    DriveCorrector drive;
    ManualDrive manual;
    kobuki::BaseControl wire{};
    ManualOutput out{};
    double fastest_wire_mm_s = 0.0;
    double label_distance_m = 0.0;   // what the labels add up to

    explicit HandRig(ManualConfig config = {}) : manual(config) {}

    // One packet. `ask` = a request arrives with it (a key is held).
    void tick(bool ask, double v = 0.0, double w = 0.0) {
        robot.step(kDt);
        const kobuki::Feedback fb = robot.feedback();
        drive.observe(fb, wire.speed_mm_s == 0);
        if (ask) {
            const bool starting = !manual.active();
            (void)manual.request(v, w);
            if (starting && manual.active()) drive.reset();
        }
        ManualInput in;
        in.dt_s = drive.wheels().dt_s();
        in.heading_deg = drive.gyro().heading_deg();
        in.heading_ok = drive.gyro().calibrated() && drive.gyro().gyro_present();
        in.stationary = drive.wheels().stationary();
        out = manual.update(in);
        label_distance_m += out.v_label_m_s * kDt;
        const DriveCommand command = manual.active() ? drive.correct(out.v_m_s, out.w_rad_s, kWheelCap)
                                                     : DriveCommand{};
        wire = manual.active() ? kobuki::to_base_control(command.v_m_s, command.w_rad_s)
                               : kobuki::BaseControl{};
        fastest_wire_mm_s = std::max(fastest_wire_mm_s, std::abs(static_cast<double>(wire.speed_mm_s)));
        robot.command(wire);
    }
    void rest(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tick(false);
    }
    void hold_keys(double v, double w, double seconds) {
        for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tick(true, v, w);
    }
    // Keys let go; run until the session has finished.
    void let_go() {
        for (int i = 0; i < 200 && manual.active(); ++i) tick(true, 0.0, 0.0);
    }
};

}  // namespace

TEST(sim_hand_steered_straight_goes_straight_and_as_far_as_the_labels_say) {
    HandRig rig;
    rig.rest(1.5);   // the gyro offset is measured at rest
    rig.hold_keys(0.05, 0.0, 10.0);
    rig.let_go();
    CHECK(!rig.manual.active());
    CHECK(rig.manual.take_end() == ManualEnd::Finished);
    // Half a metre: without the hold this robot would be about 2.5 degrees
    // and 1 cm off to the left by now.
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 0.3);
    CHECK_NEAR(rig.robot.y_m(), 0.0, 0.004);
    CHECK(rig.robot.x_m() > 0.45 && rig.robot.x_m() < 0.52);
    // The recorded command, added up, is the distance really driven (within 5%).
    CHECK_NEAR(rig.label_distance_m, rig.robot.x_m(), 0.05 * rig.robot.x_m());
    CHECK(rig.fastest_wire_mm_s <= kWheelCap * 1000.0);
}

TEST(sim_hand_steered_robot_stops_within_centimetres_when_the_keys_go_silent) {
    HandRig rig;
    rig.rest(1.5);
    rig.hold_keys(0.05, 0.0, 3.0);
    const double at_silence = rig.robot.x_m();
    // No goodbye: the requests simply stop.
    for (int i = 0; i < 100; ++i) rig.tick(false);
    CHECK(!rig.manual.active());
    CHECK(rig.manual.take_end() == ManualEnd::TimedOut);
    // 0.3 s at 5 cm/s is 1.5 cm, plus the coast.
    CHECK(rig.robot.x_m() - at_silence < 0.03);
    const double after = rig.robot.x_m();
    for (int i = 0; i < 50; ++i) rig.tick(false);
    CHECK_NEAR(rig.robot.x_m(), after, 1e-4);   // and it stays there
}

TEST(sim_hand_steered_turn_on_the_spot_turns_and_stays_put) {
    HandRig rig;
    rig.rest(1.5);
    rig.hold_keys(0.0, 20.0 * kRadPerDeg, 4.0);
    rig.let_go();
    // 20 deg/s for 4 s less the ramps and a tenth lost to scrub: 60 to 80 degrees.
    CHECK(rig.robot.heading_deg() > 60.0 && rig.robot.heading_deg() < 80.0);
    CHECK(std::hypot(rig.robot.x_m(), rig.robot.y_m()) < 0.01);
}

TEST(sim_hand_steered_curve_bends_the_way_it_was_asked) {
    HandRig rig;
    rig.rest(1.5);
    // Forward with right: outer (left) wheel 0.05, inner 0.025.
    rig.hold_keys(0.0375, -0.109, 6.0);
    rig.let_go();
    CHECK(rig.robot.heading_deg() < -25.0);
    CHECK(rig.robot.x_m() > 0.15);
    CHECK(rig.robot.y_m() < -0.02);
}

TEST(sim_moves_start_from_where_hand_steering_left_the_robot) {
    // After a person has turned the robot, a "forward" move must go where
    // the robot now points, not steer back to the heading from before.
    HandRig rig;
    MotionExecutor motion;
    constexpr double kDegPerRad = 1.0 / kRadPerDeg;
    const auto feed_motion = [&]() {
        MotionInput in;
        in.dt_s = rig.drive.wheels().dt_s();
        in.distance_m = rig.drive.wheels().distance_m();
        in.v_m_s = rig.drive.wheels().v_m_s();
        in.encoder_heading_deg = (rig.drive.wheels().right_distance_m() -
                                  rig.drive.wheels().left_distance_m()) /
                                 kobuki::kWheelBaseM * kDegPerRad;
        in.gyro_heading_deg = rig.drive.gyro().heading_deg();
        in.gyro_ok = rig.drive.gyro().calibrated() && rig.drive.gyro().gyro_present();
        in.stationary = rig.drive.wheels().stationary();
        return motion.update(in);
    };
    for (int i = 0; i < 75; ++i) { rig.tick(false); (void)feed_motion(); }
    // A small turn by hand: 2 degrees or so, less than the executor's own
    // "someone moved the robot" limit, so only reanchor() can tell it.
    for (int i = 0; i < 12; ++i) { rig.tick(true, 0.0, 20.0 * kRadPerDeg); (void)feed_motion(); }
    for (int i = 0; i < 200 && rig.manual.active(); ++i) { rig.tick(true, 0.0, 0.0); (void)feed_motion(); }
    const double turned = rig.robot.heading_deg();
    CHECK(turned > 0.8 && turned < 3.0);
    motion.reanchor();
    for (int i = 0; i < 10; ++i) { rig.tick(false); (void)feed_motion(); }
    CHECK_NEAR(motion.heading_error_deg(), 0.0, 0.05);

    CHECK(motion.start_forward(0.20) == MotionExecutor::Start::Started);
    bool done = false;
    for (int i = 0; i < 1000 && !done; ++i) {
        rig.robot.step(kDt);
        rig.drive.observe(rig.robot.feedback(), rig.wire.speed_mm_s == 0);
        const MotionOutput want = feed_motion();
        const DriveCommand command = rig.drive.correct(want.v_m_s, want.w_rad_s, kWheelCap);
        rig.wire = kobuki::to_base_control(command.v_m_s, command.w_rad_s);
        rig.robot.command(rig.wire);
        if (const auto report = motion.take_report()) {
            done = true;
            CHECK(report->end == MoveEnd::Reached);
            CHECK(!report->reanchored);   // already done at rest
        }
    }
    CHECK(done);
    CHECK_NEAR(rig.robot.heading_deg(), turned, 0.3);   // kept the new heading
}

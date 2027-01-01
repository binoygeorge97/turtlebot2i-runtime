// test_path.cpp — following a path with LQR (PathFollower): the gain first,
// then the rules, then against the simulated base set up like the real floor.

#include <algorithm>
#include <cmath>

#include "control/drive_corrector.hpp"
#include "control/path_follower.hpp"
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
constexpr double kDegPerRad = 1.0 / kRadPerDeg;

// A robot that does exactly what it is told: only the geometry is tested.
struct IdealRig {
    PathFollower path;
    double x = 0.0, y = 0.0, th = 0.0, distance = 0.0;
    PathOutput out{};
    double largest_w = 0.0;
    double slowest_wheel = 1.0, fastest_wheel = 0.0;

    explicit IdealRig(PathConfig config = {}) : path(config) { tick(); }

    void tick() {
        x += out.v_m_s * std::cos(th) * kDt;
        y += out.v_m_s * std::sin(th) * kDt;
        th += out.w_rad_s * kDt;
        distance += out.v_m_s * kDt;
        PathInput in;
        in.dt_s = kDt;
        in.distance_m = distance;
        in.heading_deg = th * kDegPerRad;
        in.stationary = out.v_m_s == 0.0;
        out = path.update(in);
        if (out.v_m_s > 0.0) {
            largest_w = std::max(largest_w, std::abs(out.w_rad_s));
            slowest_wheel = std::min(slowest_wheel, out.v_m_s - std::abs(out.w_rad_s) * kHalfBase);
            fastest_wheel = std::max(fastest_wheel, out.v_m_s + std::abs(out.w_rad_s) * kHalfBase);
        }
    }
    // Runs until the path has ended; returns its report.
    PathReport run(double limit_s = 200.0) {
        for (int i = 0; i < static_cast<int>(limit_s / kDt) && path.active(); ++i) tick();
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

}  // namespace

// ---- The gain ---------------------------------------------------------------------

TEST(lqr_iteration_agrees_with_the_closed_form_on_a_line) {
    const LqrWeights w{.q_y = 400.0, .q_th = 8.2, .r = 84.6};
    for (double v : {0.0375, 0.05, 0.10, 0.20}) {
        const LqrGain closed = path_lqr_closed_form(v, 0.0, w);
        const LqrGain iterated = solve_path_lqr(v, 0.0, kDt, w);
        CHECK(iterated.converged);
        // Sampling at 20 ms moves the gains by a per cent or so, no more.
        CHECK_NEAR(iterated.k_y, closed.k_y, 0.02 * closed.k_y);
        CHECK_NEAR(iterated.k_th, closed.k_th, 0.02 * closed.k_th);
    }
    // On a line: k_y = sqrt(q_y / r), whatever the speed.
    CHECK_NEAR(path_lqr_closed_form(0.05, 0.0, w).k_y, std::sqrt(400.0 / 84.6), 1e-12);
    // With no weight on heading the sideways error is damped at 0.707: k_th^2 = 2 v k_y.
    const LqrGain bare = path_lqr_closed_form(0.05, 0.0, {.q_y = 400.0, .q_th = 0.0, .r = 84.6});
    CHECK_NEAR(bare.k_th * bare.k_th, 2.0 * 0.05 * bare.k_y, 1e-12);
}

TEST(lqr_iteration_agrees_with_the_closed_form_on_an_arc) {
    const LqrWeights w{.q_y = 400.0, .q_th = 8.2, .r = 84.6};
    for (double curvature : {1.0, -1.0, 2.5}) {
        const LqrGain closed = path_lqr_closed_form(0.05, curvature, w);
        const LqrGain iterated = solve_path_lqr(0.05, curvature, kDt, w);
        CHECK(iterated.converged);
        CHECK_NEAR(iterated.k_y, closed.k_y, 0.02 * closed.k_y);
        CHECK_NEAR(iterated.k_th, closed.k_th, 0.02 * closed.k_th);
    }
}

TEST(lqr_has_no_answer_standing_still) {
    // At v = 0 turning does nothing for the sideways error: not controllable.
    const LqrWeights w{.q_y = 400.0, .q_th = 8.2, .r = 84.6};
    CHECK(!solve_path_lqr(0.0, 0.0, kDt, w).converged);
    CHECK(!path_lqr_closed_form(0.0, 0.0, w).converged);
}

TEST(lqr_gains_grow_with_the_weight_on_the_error_and_shrink_with_the_weight_on_turning) {
    const LqrGain base = solve_path_lqr(0.05, 0.0, kDt, {.q_y = 400.0, .q_th = 8.2, .r = 84.6});
    const LqrGain keen = solve_path_lqr(0.05, 0.0, kDt, {.q_y = 1600.0, .q_th = 8.2, .r = 84.6});
    const LqrGain lazy = solve_path_lqr(0.05, 0.0, kDt, {.q_y = 400.0, .q_th = 8.2, .r = 400.0});
    CHECK(keen.k_y > base.k_y && keen.k_th > base.k_th);
    CHECK(lazy.k_y < base.k_y && lazy.k_th < base.k_th);
}

// ---- The rules --------------------------------------------------------------------

TEST(path_is_idle_until_given_a_path_and_refuses_what_it_does_not_drive) {
    PathFollower fresh;
    CHECK(fresh.add_line(1.0) == PathFollower::Add::NotReady);   // no packet seen yet

    IdealRig rig;
    CHECK(!rig.path.active());
    CHECK_EQ(rig.out.v_m_s, 0.0);
    CHECK(rig.path.add_line(0.0) == PathFollower::Add::BadAmount);
    CHECK(rig.path.add_line(-1.0) == PathFollower::Add::BadAmount);
    CHECK(rig.path.add_line(std::nan("")) == PathFollower::Add::BadAmount);
    CHECK(rig.path.add_line(5.0) == PathFollower::Add::TooLong);
    CHECK(rig.path.add_line(1.0, 0.5) == PathFollower::Add::BadAmount);    // starts too far aside
    CHECK(rig.path.add_arc(0.2, 45.0) == PathFollower::Add::BadAmount);    // tighter than it can turn
    CHECK(rig.path.add_arc(1.0, 0.0) == PathFollower::Add::BadAmount);
    CHECK(rig.path.add_arc(1.0, 270.0) == PathFollower::Add::BadAmount);
    CHECK(!rig.path.active());
    CHECK(rig.path.add_line(1.0) == PathFollower::Add::Started);
    CHECK(rig.path.active());
    // A second piece joins the end, but not with an offset, and not past the limit.
    CHECK(rig.path.add_line(0.5, 0.05) == PathFollower::Add::BadAmount);
    CHECK(rig.path.add_line(0.5) == PathFollower::Add::Extended);
    CHECK(rig.path.add_line(1.0) == PathFollower::Add::TooLong);
    CHECK_NEAR(rig.path.length_m(), 1.5, 1e-12);
}

TEST(path_keeps_both_wheels_between_the_slowest_and_fastest_allowed) {
    PathConfig c;
    IdealRig rig(c);
    CHECK_NEAR(rig.path.speed_m_s(), 0.0375, 1e-12);
    CHECK(rig.path.add_line(1.5, 0.15) == PathFollower::Add::Started);   // far off: it will saturate
    (void)rig.run();
    CHECK(rig.slowest_wheel >= c.wheel_min_m_s - 1e-9);
    CHECK(rig.fastest_wheel <= c.wheel_max_m_s + 1e-9);
    CHECK_NEAR(rig.largest_w, rig.path.turn_rate_limit_rad_s(), 1e-9);   // and it did use all of it
}

TEST(path_on_the_line_already_drives_straight_and_stops_at_the_end) {
    IdealRig rig;
    CHECK(rig.path.add_line(0.60) == PathFollower::Add::Started);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_NEAR(rig.x, 0.60, 0.005);
    CHECK_NEAR(rig.y, 0.0, 1e-9);
    CHECK_EQ(rig.largest_w, 0.0);
    CHECK_NEAR(r.along_m, rig.x, 1e-9);
}

TEST(path_moves_over_onto_a_line_beside_it_without_overshooting_much) {
    IdealRig rig;
    CHECK(rig.path.add_line(1.5, 0.10) == PathFollower::Add::Started);   // 10 cm to the left
    double furthest_past = 0.0;
    double x_within_1cm = -1.0;
    while (rig.path.active()) {
        rig.tick();
        furthest_past = std::max(furthest_past, rig.y - 0.10);
        if (x_within_1cm < 0.0 && std::abs(rig.y - 0.10) < 0.01) x_within_1cm = rig.x;
        CHECK(std::abs(rig.th) < 41.0 * kRadPerDeg);   // never steeper than the approach limit
    }
    const PathReport r = rig.path.take_report().value_or(PathReport{});
    CHECK(r.end == PathEnd::Reached);
    CHECK_NEAR(rig.y, 0.10, 0.003);
    CHECK_NEAR(rig.th, 0.0, 0.5 * kRadPerDeg);
    CHECK(furthest_past < 0.01);
    CHECK(x_within_1cm > 0.0 && x_within_1cm < 0.80);   // on the line well before its end
    CHECK_NEAR(r.largest_cross_track_m, 0.10, 1e-6);
    CHECK_NEAR(r.cross_track_m, rig.y - 0.10, 1e-4);
}

TEST(path_small_errors_decay_the_way_the_linear_model_says) {
    // 1 cm to the side is well inside the limits: nothing clips, so the
    // sideways error must follow e'' + k_th e' + v k_y e = 0.
    IdealRig rig;
    CHECK(rig.path.add_line(1.5, 0.01) == PathFollower::Add::Started);
    rig.tick();
    const LqrGain k = rig.path.gain();
    const double v = rig.path.speed_m_s();
    double e = -0.01, de = 0.0;
    double worst = 0.0;
    for (int i = 0; i < 1500; ++i) {
        rig.tick();
        const double dde = -k.k_th * de - v * k.k_y * e;
        de += dde * kDt;
        e += de * kDt;
        worst = std::max(worst, std::abs(rig.path.cross_track_m() - e));
        CHECK(!rig.path.turn_rate_limited());
    }
    CHECK(worst < 0.0005);
    CHECK(std::abs(rig.path.cross_track_m()) < 0.0005);   // 30 s on: gone
}

TEST(path_follows_an_arc_and_a_line_after_it) {
    IdealRig rig;
    CHECK(rig.path.add_arc(1.0, 45.0) == PathFollower::Add::Started);
    CHECK(rig.path.add_line(0.30) == PathFollower::Add::Extended);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_EQ(r.segments, 2);
    // Where a 45 degree arc of radius 1 m and 30 cm more end up.
    const double a = 45.0 * kRadPerDeg;
    const double ex = std::sin(a) + 0.30 * std::cos(a);
    const double ey = 1.0 - std::cos(a) + 0.30 * std::sin(a);
    CHECK_NEAR(rig.x, ex, 0.006);
    CHECK_NEAR(rig.y, ey, 0.006);
    CHECK_NEAR(rig.th, a, 0.5 * kRadPerDeg);
    CHECK(r.largest_cross_track_m < 0.002);
}

TEST(path_follows_an_arc_to_the_right_from_beside_it) {
    IdealRig rig;
    CHECK(rig.path.add_line(0.2, 0.05) == PathFollower::Add::Started);
    CHECK(rig.path.add_arc(0.8, -90.0) == PathFollower::Add::Extended);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_NEAR(rig.x, 0.2 + 0.8, 0.01);
    CHECK_NEAR(rig.y, 0.05 - 0.8, 0.01);
    CHECK_NEAR(rig.th, -90.0 * kRadPerDeg, 1.0 * kRadPerDeg);
}

TEST(path_gives_up_when_the_robot_is_nowhere_near_it) {
    IdealRig rig;
    CHECK(rig.path.add_line(1.0) == PathFollower::Add::Started);
    for (int i = 0; i < 50; ++i) rig.tick();
    rig.y += 0.5;   // carried off: the wheels did not see it, but say they had
    rig.th += 1.6;  // ... and the gyro did
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Lost);
    CHECK_EQ(rig.out.v_m_s, 0.0);
}

TEST(path_abort_is_immediate_and_reports) {
    IdealRig rig;
    CHECK(rig.path.add_line(1.0) == PathFollower::Add::Started);
    for (int i = 0; i < 100; ++i) rig.tick();
    rig.path.abort();
    CHECK(!rig.path.active());
    const auto r = rig.path.take_report();
    CHECK(r.has_value() && r->end == PathEnd::Aborted);
    CHECK(r.has_value() && r->along_m > 0.05 && r->along_m < 0.10);
    rig.tick();
    CHECK_EQ(rig.out.v_m_s, 0.0);
    // And a new path starts from where the robot is now.
    CHECK(rig.path.add_line(0.3) == PathFollower::Add::Started);
    CHECK_NEAR(rig.path.to_go_m(), 0.3, 1e-9);
}

TEST(path_weights_can_be_changed_between_paths_but_not_during_one) {
    IdealRig rig;
    const LqrGain usual = rig.path.gain_for(0.0);
    CHECK(!rig.path.set_tolerances(0.0, 20.0));
    CHECK(!rig.path.set_tolerances(0.05, -1.0));
    CHECK(!rig.path.set_tolerances(std::nan(""), 20.0));
    CHECK(rig.path.set_tolerances(0.02, 20.0));           // sideways error matters more
    const LqrGain keen = rig.path.gain_for(0.0);
    CHECK(keen.k_y > 2.0 * usual.k_y);
    CHECK(rig.path.add_line(1.0, 0.01) == PathFollower::Add::Started);
    rig.tick();
    CHECK_NEAR(rig.path.gain().k_y, keen.k_y, 1e-12);     // the path uses them
    CHECK(!rig.path.set_tolerances(0.10, 20.0));          // not while following
    CHECK_NEAR(rig.path.y_tolerance_m(), 0.02, 1e-12);
    (void)rig.run();
    CHECK(rig.path.set_tolerances(0.10, 20.0));
    CHECK(rig.path.gain_for(0.0).k_y < usual.k_y);
}

TEST(path_keener_weights_reach_the_line_sooner_and_swing_further) {
    double reached_at[3] = {};
    double swing[3] = {};
    const double tolerances[3] = {0.10, 0.05, 0.02};
    for (int k = 0; k < 3; ++k) {
        IdealRig rig;
        CHECK(rig.path.set_tolerances(tolerances[k], 20.0));
        CHECK(rig.path.add_line(2.0, 0.10) == PathFollower::Add::Started);
        while (rig.path.active()) {
            rig.tick();
            if (std::abs(rig.y - 0.10) >= 0.01) reached_at[k] = rig.x;
            swing[k] = std::max(swing[k], std::abs(rig.th) * kDegPerRad);
            CHECK(rig.fastest_wheel <= 0.05 + 1e-9 && rig.slowest_wheel >= 0.025 - 1e-9);
        }
        CHECK_NEAR(rig.y, 0.10, 0.003);
    }
    CHECK(reached_at[0] > reached_at[1] + 0.10 && reached_at[1] > reached_at[2] + 0.05);
    CHECK(swing[0] < swing[1] - 2.0 && swing[1] < swing[2] - 2.0);
    CHECK(swing[2] < 41.0);
}

// ---- Against the simulated floor robot ---------------------------------------------

namespace {

sim::BaseModelConfig floor_robot() {
    sim::BaseModelConfig c;
    c.shortfall_m_s = 0.046;
    c.right_ground_scale = 1.02;
    c.left_shortfall_extra_m_s = 0.004;
    c.turn_scrub = 0.10;
    return c;
}

// Robot, speed correction and path following wired the way kobuki_drive does it.
struct FloorRig {
    sim::BaseModel robot{floor_robot()};
    DriveCorrector drive;
    PathFollower path;
    kobuki::BaseControl wire{};
    PathOutput out{};
    double fastest_wire_mm_s = 0.0;

    explicit FloorRig(PathConfig config = {}) : path(config) {}

    void tick() {
        robot.step(kDt);
        const kobuki::Feedback fb = robot.feedback();
        drive.observe(fb, wire.speed_mm_s == 0);
        PathInput in;
        in.dt_s = drive.wheels().dt_s();
        in.distance_m = drive.wheels().distance_m();
        in.heading_deg = drive.gyro().heading_deg();
        in.stationary = drive.wheels().stationary();
        out = path.update(in);
        const bool driving = path.active();
        const DriveCommand command = driving ? drive.correct(out.v_m_s, out.w_rad_s, kWheelCap)
                                             : DriveCommand{};
        wire = driving ? kobuki::to_base_control(command.v_m_s, command.w_rad_s)
                       : kobuki::BaseControl{};
        fastest_wire_mm_s = std::max(fastest_wire_mm_s, std::abs(static_cast<double>(wire.speed_mm_s)));
        robot.command(wire);
    }
    void rest(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tick();
    }
    PathReport run(double limit_s = 200.0) {
        drive.reset();
        for (int i = 0; i < static_cast<int>(limit_s / kDt) && path.active(); ++i) {
            tick();
            CHECK(!drive.stalled());
            CHECK(!drive.overspeed());
        }
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

}  // namespace

TEST(sim_floor_robot_moves_over_onto_a_line_10cm_beside_it) {
    FloorRig rig;
    rig.rest(1.5);   // the gyro offset is measured at rest
    const double x0 = rig.robot.x_m(), y0 = rig.robot.y_m();
    CHECK(rig.path.add_line(1.2, 0.10) == PathFollower::Add::Started);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    // The truth, not the robot's own estimate.
    CHECK_NEAR(rig.robot.y_m() - y0, 0.10, 0.015);
    CHECK_NEAR(rig.robot.x_m() - x0, 1.2, 0.03);
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 1.5);
    CHECK(std::abs(r.cross_track_m) < 0.005);
    CHECK(rig.fastest_wire_mm_s <= kWheelCap * 1000.0 + 0.5);
}

TEST(sim_floor_robot_holds_a_line_that_plain_wheel_counting_would_leave) {
    // The right wheel covers 2% more ground than its encoder says, so equal
    // wheel speeds curve to the left. The path follower sees it in the gyro.
    FloorRig rig;
    rig.rest(1.5);
    const double y0 = rig.robot.y_m();
    CHECK(rig.path.add_line(1.5) == PathFollower::Add::Started);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_NEAR(rig.robot.y_m() - y0, 0.0, 0.01);
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 1.0);
    CHECK(r.largest_cross_track_m < 0.01);
}

TEST(sim_floor_robot_follows_a_gentle_curve) {
    FloorRig rig;
    rig.rest(1.5);
    CHECK(rig.path.add_line(0.3) == PathFollower::Add::Started);
    CHECK(rig.path.add_arc(1.0, 45.0) == PathFollower::Add::Extended);
    CHECK(rig.path.add_line(0.3) == PathFollower::Add::Extended);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    const double a = 45.0 * kRadPerDeg;
    CHECK_NEAR(rig.robot.x_m(), 0.3 + std::sin(a) + 0.3 * std::cos(a), 0.03);
    CHECK_NEAR(rig.robot.y_m(), 1.0 - std::cos(a) + 0.3 * std::sin(a), 0.03);
    CHECK_NEAR(rig.robot.heading_deg(), 45.0, 1.5);
    CHECK(r.largest_cross_track_m < 0.02);
}

// test_mpc.cpp — following a path with MPC (PathMpc, and PathFollower with
// PathController::Mpc): the plan first, then the follower steered by it,
// then against the simulated base set up like the real floor.

#include <algorithm>
#include <cmath>
#include <vector>

#include "control/drive_corrector.hpp"
#include "control/path_follower.hpp"
#include "control/path_mpc.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "sim/base_model.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kDt = 0.02;
constexpr double kWheelCap = 0.10;
constexpr double kHalfBase = kobuki::kWheelBaseM / 2.0;
constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
constexpr double kDegPerRad = 1.0 / kRadPerDeg;

// The follower's own numbers: 0.0375 m/s, 6.2 deg/s.
constexpr double kSpeed = 0.0375;
constexpr double kTurnLimit = 0.025 / kobuki::kWheelBaseM;

LqrWeights weights(double y_tolerance_m, double heading_tolerance_deg = 20.0) {
    const double th = heading_tolerance_deg * kRadPerDeg;
    return {.q_y = 1.0 / (y_tolerance_m * y_tolerance_m),
            .q_th = 1.0 / (th * th),
            .r = 1.0 / (kTurnLimit * kTurnLimit)};
}

std::vector<double> straight(const PathMpc& mpc) {
    return std::vector<double>(static_cast<std::size_t>(mpc.horizon()), 0.0);
}

PathConfig with_mpc(double max_swing_deg = 40.0) {
    PathConfig c;
    c.controller = PathController::Mpc;
    c.mpc.max_swing_deg = max_swing_deg;
    return c;
}

// A robot that does exactly what it is told: only the geometry is tested.
// With turn_lag_s it still does, but its turn rate follows what it is told
// with that lag.
struct IdealRig {
    PathFollower path;
    double turn_lag_s = 0.0;
    double w = 0.0;   // the turn rate it has
    double x = 0.0, y = 0.0, th = 0.0, distance = 0.0;
    PathOutput out{};
    double largest_w = 0.0;
    double slowest_wheel = 1.0, fastest_wheel = 0.0;

    explicit IdealRig(PathConfig config) : path(config) { tick(); }

    void tick() {
        x += out.v_m_s * std::cos(th) * kDt;
        y += out.v_m_s * std::sin(th) * kDt;
        w = turn_lag_s > 0.0 ? w + (out.w_rad_s - w) * (1.0 - std::exp(-kDt / turn_lag_s))
                             : out.w_rad_s;
        th += w * kDt;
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
    PathReport run(double limit_s = 200.0) {
        for (int i = 0; i < static_cast<int>(limit_s / kDt) && path.active(); ++i) tick();
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

}  // namespace

// ---- The plan ---------------------------------------------------------------------

TEST(mpc_with_no_limit_in_the_way_gives_the_lqr_turn_rate) {
    // Small errors: nothing in the plan touches a limit. The horizon ends in
    // LQR's own cost of the rest, so the first turn rate must be LQR's, for
    // the gain worked out at the plan's step length.
    for (double y_tolerance : {0.10, 0.05, 0.02}) {
        for (double curvature : {0.0, 1.0, -1.5}) {
            PathMpc mpc;
            const LqrWeights w = weights(y_tolerance);
            const std::vector<double> path(static_cast<std::size_t>(mpc.horizon()), curvature);
            const LqrGain gain = solve_path_lqr(kSpeed, curvature, mpc.config().step_s, w);
            CHECK(gain.converged);
            const double e_y = 0.002, e_th = -0.4 * kRadPerDeg;
            const MpcResult plan = mpc.solve(e_y, e_th, kSpeed, kTurnLimit, w, path.data());
            CHECK(plan.converged);
            CHECK(!plan.at_limit);
            const double lqr = kSpeed * curvature - gain.k_y * e_y - gain.k_th * e_th;
            CHECK_NEAR(plan.w_rad_s, lqr, 2e-4 * kTurnLimit);
        }
    }
}

TEST(mpc_on_the_path_already_plans_to_stay_on_it) {
    PathMpc mpc;
    const std::vector<double> path = straight(mpc);
    const MpcResult plan = mpc.solve(0.0, 0.0, kSpeed, kTurnLimit, weights(0.05), path.data());
    CHECK(plan.converged);
    CHECK_NEAR(plan.w_rad_s, 0.0, 1e-4 * kTurnLimit);
    for (int k = 0; k <= mpc.horizon(); ++k) CHECK_NEAR(mpc.planned_e_y(k), 0.0, 1e-6);
}

TEST(mpc_never_plans_more_turn_rate_than_there_is) {
    // 20 cm off with keen weights: LQR would ask for several times the limit.
    PathMpc mpc;
    const LqrWeights w = weights(0.02);
    const std::vector<double> path = straight(mpc);
    const LqrGain gain = solve_path_lqr(kSpeed, 0.0, mpc.config().step_s, w);
    CHECK(gain.k_y * 0.20 > 3.0 * kTurnLimit);
    const MpcResult plan = mpc.solve(0.20, 0.0, kSpeed, kTurnLimit, w, path.data());
    CHECK(plan.converged);
    CHECK(plan.at_limit);
    CHECK_NEAR(plan.w_rad_s, -kTurnLimit, 1e-9);   // towards the path, flat out
    for (int k = 0; k < mpc.horizon(); ++k) CHECK(std::abs(mpc.planned_w(k)) <= kTurnLimit + 1e-12);
    // And the plan does what it is for: the sideways error shrinks.
    CHECK(mpc.planned_e_y(mpc.horizon()) < 0.17);
}

TEST(mpc_keeps_the_planned_heading_inside_the_swing_limit) {
    MpcConfig config;
    config.max_swing_deg = 15.0;
    PathMpc mpc(config);
    const std::vector<double> path = straight(mpc);
    const MpcResult plan = mpc.solve(0.20, 0.0, kSpeed, kTurnLimit, weights(0.02), path.data());
    CHECK(plan.converged);
    double swing = 0.0;
    for (int k = 0; k <= mpc.horizon(); ++k) swing = std::max(swing, std::abs(mpc.planned_e_th(k)));
    CHECK(swing <= 15.0 * kRadPerDeg * 1.002);
    CHECK(swing >= 15.0 * kRadPerDeg * 0.99);   // it uses all of what it is allowed

    // Without the limit the same plan swings further.
    PathMpc loose;
    (void)loose.solve(0.20, 0.0, kSpeed, kTurnLimit, weights(0.02), path.data());
    double loose_swing = 0.0;
    for (int k = 0; k <= loose.horizon(); ++k) {
        loose_swing = std::max(loose_swing, std::abs(loose.planned_e_th(k)));
    }
    CHECK(loose_swing > 25.0 * kRadPerDeg);
}

TEST(mpc_has_an_answer_when_the_robot_already_points_further_off_than_the_swing_limit) {
    // 35 degrees off with a limit of 15: no plan can be inside the limit at
    // once. It turns back flat out, and is inside from then on.
    MpcConfig config;
    config.max_swing_deg = 15.0;
    PathMpc mpc(config);
    const std::vector<double> path = straight(mpc);
    const MpcResult plan =
        mpc.solve(0.0, 35.0 * kRadPerDeg, kSpeed, kTurnLimit, weights(0.05), path.data());
    CHECK(plan.converged);
    CHECK_NEAR(plan.w_rad_s, -kTurnLimit, 1e-6 * kTurnLimit);
    const double back_inside_s = (35.0 - 15.0) * kRadPerDeg / kTurnLimit;
    for (int k = 1; k <= mpc.horizon(); ++k) {
        CHECK(mpc.planned_e_th(k) < mpc.planned_e_th(k - 1) + 1e-9 || mpc.planned_e_th(k) < 15.01 * kRadPerDeg);
        if (k * mpc.config().step_s > back_inside_s + 0.2) {
            CHECK(std::abs(mpc.planned_e_th(k)) <= 15.0 * kRadPerDeg * 1.002);
        }
    }
}

TEST(mpc_plans_the_turn_where_the_path_turns) {
    // Straight for the first half of the horizon, then an arc to the left.
    PathMpc mpc;
    std::vector<double> path = straight(mpc);
    const int half = mpc.horizon() / 2;
    for (int k = half; k < mpc.horizon(); ++k) path[static_cast<std::size_t>(k)] = 1.0;
    const MpcResult plan = mpc.solve(0.0, 0.0, kSpeed, kTurnLimit, weights(0.05), path.data());
    CHECK(plan.converged);
    CHECK_NEAR(plan.w_rad_s, 0.0, 1e-3 * kTurnLimit);
    for (int k = 0; k < mpc.horizon(); ++k) {
        CHECK_NEAR(mpc.planned_w(k), k < half ? 0.0 : kSpeed * 1.0, 1e-3 * kTurnLimit);
    }
    // On the arc's inner side there is less turn rate to spare than on a
    // line: from 10 cm outside a left arc the plan is at the limit to the
    // left, and that limit is the wheels', not "the limit minus the arc".
    const std::vector<double> arc(static_cast<std::size_t>(mpc.horizon()), 1.0);
    const MpcResult outside = mpc.solve(-0.10, 0.0, kSpeed, kTurnLimit, weights(0.02), arc.data());
    CHECK(outside.converged && outside.at_limit);
    CHECK_NEAR(outside.w_rad_s, kTurnLimit, 1e-9);
}

TEST(mpc_solver_finishes_in_a_few_iterations_wherever_the_robot_is) {
    // Every weight setting the drive program accepts, every swing limit,
    // lines and the tightest arcs, errors up to where the follower gives up.
    int most = 0;
    int plans = 0;
    for (double y_tolerance : {0.5, 0.05, 0.005}) {
        for (double heading_tolerance : {2.0, 20.0, 90.0}) {
            for (double swing : {1.0, 15.0, 40.0, 80.0}) {
                for (double curvature : {0.0, 1.0, -1.7}) {
                    MpcConfig config;
                    config.max_swing_deg = swing;
                    PathMpc mpc(config);
                    const LqrWeights w = weights(y_tolerance, heading_tolerance);
                    const std::vector<double> path(static_cast<std::size_t>(mpc.horizon()), curvature);
                    for (double e_y = -0.4; e_y <= 0.4001; e_y += 0.1) {
                        for (double e_th = -80.0; e_th <= 80.01; e_th += 20.0) {
                            mpc.reset();
                            const MpcResult plan = mpc.solve(e_y, e_th * kRadPerDeg, kSpeed,
                                                             kTurnLimit, w, path.data());
                            CHECK(plan.converged);
                            CHECK(std::abs(plan.w_rad_s) <= kTurnLimit);
                            most = std::max(most, plan.iterations);
                            ++plans;
                        }
                    }
                }
            }
        }
    }
    CHECK(plans > 8000);
    CHECK(most <= 30);
}

TEST(mpc_refuses_what_it_cannot_plan_with) {
    PathMpc mpc;
    const std::vector<double> path = straight(mpc);
    CHECK(!mpc.solve(0.01, 0.0, 0.0, kTurnLimit, weights(0.05), path.data()).converged);   // standing still
    CHECK(!mpc.solve(0.01, 0.0, kSpeed, 0.0, weights(0.05), path.data()).converged);       // no turn rate
    CHECK(!mpc.solve(std::nan(""), 0.0, kSpeed, kTurnLimit, weights(0.05), path.data()).converged);
    CHECK(!mpc.set_max_swing_deg(0.0));
    CHECK(!mpc.set_max_swing_deg(120.0));
    CHECK(!mpc.set_max_swing_deg(std::nan("")));
    CHECK(mpc.set_max_swing_deg(10.0));
    CHECK_NEAR(mpc.config().max_swing_deg, 10.0, 1e-12);
    CHECK(mpc.solve(0.01, 0.0, kSpeed, kTurnLimit, weights(0.05), path.data()).converged);
}

// ---- The follower, steered by MPC --------------------------------------------------

TEST(path_mpc_is_chosen_between_paths_and_not_during_one) {
    IdealRig rig{PathConfig{}};
    CHECK(rig.path.controller() == PathController::Lqr);
    CHECK(rig.path.set_controller(PathController::Mpc));
    CHECK(!rig.path.set_max_swing_deg(0.5));
    CHECK(rig.path.set_max_swing_deg(15.0));
    CHECK(rig.path.add_line(0.5, 0.02) == PathFollower::Add::Started);
    CHECK(!rig.path.set_controller(PathController::Lqr));
    CHECK(!rig.path.set_max_swing_deg(30.0));
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK(r.controller == PathController::Mpc);
    CHECK(r.mpc_plans > 500 && r.mpc_fallbacks == 0);
    CHECK(rig.path.set_controller(PathController::Lqr));
    CHECK(rig.path.add_line(0.2) == PathFollower::Add::Started);
    const PathReport second = rig.run();
    CHECK(second.controller == PathController::Lqr && second.mpc_plans == 0);
}

TEST(path_mpc_moves_over_onto_a_line_beside_it_inside_the_wheel_limits) {
    PathConfig c = with_mpc();
    IdealRig rig(c);
    CHECK(rig.path.add_line(1.5, 0.10) == PathFollower::Add::Started);
    double furthest_past = 0.0;
    double x_within_1cm = -1.0;
    while (rig.path.active()) {
        rig.tick();
        furthest_past = std::max(furthest_past, rig.y - 0.10);
        if (x_within_1cm < 0.0 && std::abs(rig.y - 0.10) < 0.01) x_within_1cm = rig.x;
    }
    const PathReport r = rig.path.take_report().value_or(PathReport{});
    CHECK(r.end == PathEnd::Reached);
    CHECK_NEAR(rig.y, 0.10, 0.003);
    CHECK_NEAR(rig.th, 0.0, 0.5 * kRadPerDeg);
    CHECK(furthest_past < 0.01);
    CHECK(x_within_1cm > 0.0 && x_within_1cm < 0.80);
    CHECK(rig.slowest_wheel >= c.wheel_min_m_s - 1e-9);
    CHECK(rig.fastest_wheel <= c.wheel_max_m_s + 1e-9);
    CHECK(r.mpc_fallbacks == 0);
    CHECK(r.mpc_most_iterations <= 30);
}

TEST(path_mpc_and_lqr_drive_alike_while_no_limit_is_in_the_way) {
    // 1 cm to the side: neither controller comes near a limit, so the two
    // must take the same path, to within what the plan's coarser step costs.
    IdealRig lqr{PathConfig{}};
    IdealRig mpc{with_mpc()};
    CHECK(lqr.path.add_line(1.0, 0.01) == PathFollower::Add::Started);
    CHECK(mpc.path.add_line(1.0, 0.01) == PathFollower::Add::Started);
    double apart = 0.0;
    for (int i = 0; i < 1200; ++i) {
        lqr.tick();
        mpc.tick();
        apart = std::max(apart, std::abs(lqr.y - mpc.y));
    }
    CHECK(apart < 0.0003);
}

TEST(path_mpc_holds_the_swing_limit_that_lqr_with_the_same_weights_goes_past) {
    PathConfig keen = with_mpc(15.0);
    keen.y_tolerance_m = 0.02;
    PathConfig keen_lqr;
    keen_lqr.y_tolerance_m = 0.02;
    IdealRig mpc(keen);
    IdealRig lqr(keen_lqr);
    CHECK(mpc.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
    CHECK(lqr.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
    const PathReport by_mpc = mpc.run();
    const PathReport by_lqr = lqr.run();
    CHECK(by_mpc.end == PathEnd::Reached && by_lqr.end == PathEnd::Reached);
    CHECK(by_lqr.largest_swing_deg > 22.0);
    CHECK(by_mpc.largest_swing_deg < 15.2);
    CHECK(by_mpc.largest_swing_deg > 14.5);
    CHECK_NEAR(mpc.y, -0.10, 0.003);
    CHECK(by_mpc.mpc_fallbacks == 0);
}

TEST(path_mpc_follows_a_line_an_arc_and_a_line) {
    IdealRig rig{with_mpc()};
    CHECK(rig.path.add_line(0.2, 0.05) == PathFollower::Add::Started);
    CHECK(rig.path.add_arc(0.8, -90.0) == PathFollower::Add::Extended);
    CHECK(rig.path.add_line(0.2) == PathFollower::Add::Extended);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_EQ(r.segments, 3);
    CHECK_NEAR(rig.x, 0.2 + 0.8, 0.01);
    CHECK_NEAR(rig.y, 0.05 - 0.8 - 0.2, 0.01);
    CHECK_NEAR(rig.th, -90.0 * kRadPerDeg, 1.0 * kRadPerDeg);
    CHECK(r.mpc_fallbacks == 0);
}

TEST(path_mpc_without_time_to_plan_is_steered_by_lqr_and_says_so) {
    // A solver allowed two iterations never finishes a plan. Every packet
    // must then be steered by the LQR law, and the path still followed.
    PathConfig c = with_mpc();
    c.mpc.max_iterations = 2;
    IdealRig starved(c);
    IdealRig lqr{PathConfig{}};
    CHECK(starved.path.add_line(1.0, 0.05) == PathFollower::Add::Started);
    CHECK(lqr.path.add_line(1.0, 0.05) == PathFollower::Add::Started);
    for (int i = 0; i < 200; ++i) {
        starved.tick();
        lqr.tick();
        CHECK(starved.path.mpc_fell_back());
        CHECK_NEAR(starved.out.w_rad_s, lqr.out.w_rad_s, 1e-12);
    }
    const PathReport r = starved.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK_EQ(r.mpc_plans, 0);
    CHECK(r.mpc_fallbacks > 1000);
    CHECK_NEAR(starved.y, 0.05, 0.003);
}

TEST(path_mpc_gives_up_when_the_robot_is_nowhere_near_the_path_like_lqr) {
    IdealRig rig{with_mpc()};
    CHECK(rig.path.add_line(1.0) == PathFollower::Add::Started);
    for (int i = 0; i < 50; ++i) rig.tick();
    rig.y += 0.5;
    rig.th += 1.6;
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Lost);
    CHECK_EQ(rig.out.v_m_s, 0.0);
}

// ---- The turning lag ---------------------------------------------------------------

TEST(path_mpc_turning_lag_is_set_between_paths_and_is_none_unless_asked_for) {
    IdealRig rig(with_mpc(15.0));
    CHECK(rig.path.turn_lag_s() == 0.0);
    CHECK(!rig.path.set_turn_lag_s(-0.1));
    CHECK(!rig.path.set_turn_lag_s(0.7));
    CHECK(!rig.path.set_turn_lag_s(std::nan("")));
    CHECK(rig.path.turn_lag_s() == 0.0);
    CHECK(rig.path.set_turn_lag_s(0.26));
    CHECK(rig.path.turn_lag_s() == 0.26);
    CHECK(rig.path.add_line(0.3, 0.02) == PathFollower::Add::Started);
    CHECK(!rig.path.set_turn_lag_s(0.0));
    CHECK(rig.run().end == PathEnd::Reached);
    CHECK(rig.path.set_turn_lag_s(0.0));
}

TEST(path_mpc_goes_past_its_swing_limit_on_a_robot_that_turns_late_unless_the_plan_knows) {
    // The same robot twice: its turn rate follows what is asked 0.26 s late.
    // One plan does not know, the other does.
    PathConfig keen = with_mpc(15.0);
    keen.y_tolerance_m = 0.02;
    PathConfig told = keen;
    told.turn_lag_s = 0.26;
    IdealRig unaware(keen);
    IdealRig aware(told);
    unaware.turn_lag_s = aware.turn_lag_s = 0.26;
    CHECK(unaware.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
    CHECK(aware.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
    const PathReport late = unaware.run();
    const PathReport in_time = aware.run();
    CHECK(late.end == PathEnd::Reached && in_time.end == PathEnd::Reached);
    CHECK(late.largest_swing_deg > 15.3);
    CHECK(in_time.largest_swing_deg < 15.02);
    CHECK(in_time.largest_swing_deg > 14.8);   // and it still uses the swing it has
    CHECK_NEAR(aware.y, -0.10, 0.003);
    CHECK(in_time.mpc_fallbacks == 0);
    CHECK(aware.largest_w <= kTurnLimit + 1e-12);
    // Knowing costs next to nothing on the way: the two take the same time.
    CHECK_NEAR(in_time.seconds, late.seconds, 0.5);
}

TEST(path_mpc_told_of_a_lag_the_robot_does_not_have_still_follows_the_path) {
    // The number is a measurement and can be wrong. Twice the truth, and a
    // lag where there is none, must both still drive well.
    for (const double robot_lag : {0.0, 0.13}) {
        PathConfig told = with_mpc(15.0);
        told.y_tolerance_m = 0.02;
        told.turn_lag_s = 0.26;
        IdealRig rig(told);
        rig.turn_lag_s = robot_lag;
        CHECK(rig.path.add_line(0.2, 0.08) == PathFollower::Add::Started);
        CHECK(rig.path.add_arc(0.6, 90.0) == PathFollower::Add::Extended);
        CHECK(rig.path.add_line(0.2) == PathFollower::Add::Extended);
        const PathReport r = rig.run();
        CHECK(r.end == PathEnd::Reached);
        // Where the arc begins the plan is a fifth of a degree generous, lag
        // or no lag: it places the bend to the nearest planned step.
        CHECK(r.largest_swing_deg < 15.25);
        CHECK(std::abs(r.cross_track_m) < 0.003);
        CHECK(r.mpc_fallbacks == 0);
        CHECK(rig.largest_w <= kTurnLimit + 1e-12);
    }
}

TEST(path_lqr_does_not_use_the_turning_lag) {
    PathConfig plain;
    PathConfig told;
    told.turn_lag_s = 0.26;
    IdealRig a(plain);
    IdealRig b(told);
    CHECK(a.path.add_line(1.0, 0.05) == PathFollower::Add::Started);
    CHECK(b.path.add_line(1.0, 0.05) == PathFollower::Add::Started);
    for (int i = 0; i < 2000 && a.path.active(); ++i) {
        a.tick();
        b.tick();
        CHECK(a.out.w_rad_s == b.out.w_rad_s);
    }
    CHECK(!b.path.active());
}

// ---- Against the simulated floor robot ---------------------------------------------

namespace {

struct FloorRig {
    sim::BaseModel robot;
    DriveCorrector drive;
    PathFollower path;
    kobuki::BaseControl wire{};
    PathOutput out{};
    double fastest_wire_mm_s = 0.0;
    double largest_true_swing_deg = 0.0;

    // late = its turning answers a quarter of a second late, as measured.
    explicit FloorRig(PathConfig config, bool late = false)
        : robot(floor_robot(late)), path(config) {}

    static sim::BaseModelConfig floor_robot(bool late) {
        sim::BaseModelConfig c;
        if (late) sim::floor_turn_lag(c);
        c.shortfall_m_s = 0.046;
        c.right_ground_scale = 1.02;
        c.left_shortfall_extra_m_s = 0.004;
        c.turn_scrub = 0.10;
        return c;
    }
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
            largest_true_swing_deg = std::max(largest_true_swing_deg, std::abs(robot.heading_deg()));
            CHECK(!drive.stalled());
            CHECK(!drive.overspeed());
        }
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

}  // namespace

TEST(sim_floor_robot_moves_over_onto_a_line_10cm_beside_it_by_mpc_within_its_swing_limit) {
    FloorRig rig(with_mpc(12.0));
    rig.rest(1.5);
    const double x0 = rig.robot.x_m(), y0 = rig.robot.y_m();
    CHECK(rig.path.add_line(1.5, 0.10) == PathFollower::Add::Started);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    // The truth, not the robot's own estimate.
    CHECK_NEAR(rig.robot.y_m() - y0, 0.10, 0.015);
    CHECK_NEAR(rig.robot.x_m() - x0, 1.5, 0.03);
    CHECK_NEAR(rig.robot.heading_deg(), 0.0, 1.5);
    CHECK(std::abs(r.cross_track_m) < 0.005);
    // The wheels lag and the gyro is noisy, so the limit is held to a few
    // tenths of a degree, not exactly.
    CHECK(r.largest_swing_deg < 12.5);
    CHECK(rig.largest_true_swing_deg < 13.0);
    CHECK(rig.fastest_wire_mm_s <= kWheelCap * 1000.0 + 0.5);
    CHECK(r.mpc_fallbacks == 0);
}

TEST(sim_floor_robot_follows_a_gentle_curve_by_mpc) {
    FloorRig rig(with_mpc());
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
    CHECK(r.mpc_fallbacks == 0);
}

TEST(sim_floor_robot_that_turns_late_holds_its_swing_limit_when_the_plan_knows_the_lag) {
    // The floor runs of 2026-12-27, in simulation: keen weights, a 2 m line
    // 10 cm to the right, the swing held to 15 and to 8 degrees. On the floor
    // the nose reached 15.5 and 8.3.
    for (const double swing : {15.0, 8.0}) {
        PathConfig as_driven = with_mpc(swing);
        as_driven.y_tolerance_m = 0.02;
        PathConfig told = as_driven;
        told.turn_lag_s = 0.26;
        FloorRig before(as_driven, true);
        FloorRig after(told, true);
        before.rest(1.5);
        after.rest(1.5);
        const double y0 = after.robot.y_m();
        CHECK(before.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
        CHECK(after.path.add_line(2.0, -0.10) == PathFollower::Add::Started);
        const PathReport b = before.run();
        const PathReport a = after.run();
        CHECK(b.end == PathEnd::Reached && a.end == PathEnd::Reached);
        CHECK(b.largest_swing_deg > swing + 0.2);
        CHECK(a.largest_swing_deg < swing + 0.1);
        CHECK(a.largest_swing_deg > swing - 0.3);
        CHECK_NEAR(after.robot.y_m() - y0, -0.10, 0.015);
        CHECK(std::abs(a.cross_track_m) < 0.005);
        CHECK(after.fastest_wire_mm_s <= kWheelCap * 1000.0 + 0.5);
        CHECK(a.mpc_fallbacks == 0);
        CHECK_NEAR(a.seconds, b.seconds, 1.0);
    }
}

TEST(sim_floor_robot_that_turns_late_follows_a_curve_by_mpc_that_knows_the_lag) {
    PathConfig told = with_mpc();
    told.turn_lag_s = 0.26;
    FloorRig rig(told, true);
    rig.rest(1.5);
    CHECK(rig.path.add_line(0.3) == PathFollower::Add::Started);
    CHECK(rig.path.add_arc(1.0, -45.0) == PathFollower::Add::Extended);
    CHECK(rig.path.add_line(0.3) == PathFollower::Add::Extended);
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    const double a = 45.0 * kRadPerDeg;
    CHECK_NEAR(rig.robot.x_m(), 0.3 + std::sin(a) + 0.3 * std::cos(a), 0.03);
    CHECK_NEAR(rig.robot.y_m(), -(1.0 - std::cos(a) + 0.3 * std::sin(a)), 0.03);
    CHECK_NEAR(rig.robot.heading_deg(), -45.0, 1.5);
    CHECK(r.largest_cross_track_m < 0.005);
    CHECK(r.mpc_fallbacks == 0);
}

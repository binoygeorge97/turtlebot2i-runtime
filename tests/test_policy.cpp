// test_policy.cpp — a neural network steering along a path in place of LQR or
// MPC (PathPolicy, and PathFollower with PathController::Network): the file
// and the arithmetic first, then the follower with a network written by hand,
// then the two trained networks in models/ against the controllers they copy.

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "control/drive_corrector.hpp"
#include "control/path_follower.hpp"
#include "control/path_policy.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "sim/base_model.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kDt = 0.02;
constexpr double kWheelCap = 0.10;
constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
constexpr double kDegPerRad = 1.0 / kRadPerDeg;
constexpr double kSpeed = 0.0375;
constexpr double kTurnLimit = 0.025 / kobuki::kWheelBaseM;

// The head of a policy file for the follower's own numbers.
std::string head(const char* teacher = "lqr", double y_tolerance = 0.05) {
    char text[512];
    std::snprintf(text, sizeof text,
                  "tb_path_policy 1\nteacher %s\nspeed_m_s 0.0375\nturn_limit_rad_s %.9g\n"
                  "y_tolerance_m %.9g\nheading_tolerance_deg 20\nhorizon 30\nstep_s 0.2\n"
                  "max_e_y_m 0.3\nmax_e_th_deg 60\nmax_curvature_per_m 1.75\nswing_deg 5 40\n",
                  teacher, kTurnLimit, y_tolerance);
    return text;
}

std::string zeros(int count) {
    std::string s;
    for (int i = 0; i < count; ++i) s += "0 ";
    return s;
}

// A network written by hand that is a plain proportional law,
//   share = -(a * input0 + b * input1),
// made of two relu units, one for each sign: relu(z) - relu(-z) = z.
std::string by_hand(double a, double b, const char* teacher = "lqr", double y_tolerance = 0.05) {
    char rows[512];
    std::snprintf(rows, sizeof rows,
                  "layers 2\nlayer 11 2 relu\n%.9g %.9g %s\n%.9g %.9g %s\n0 0\n"
                  "layer 2 1 linear\n-1 1\n0\nend\n",
                  a, b, zeros(9).c_str(), -a, -b, zeros(9).c_str());
    return head(teacher, y_tolerance) + rows;
}

PathConfig with_network() {
    PathConfig c;
    c.controller = PathController::Network;
    return c;
}

// A robot that does exactly what it is told.
struct IdealRig {
    PathFollower path;
    double x = 0.0, y = 0.0, th = 0.0, distance = 0.0;
    PathOutput out{};
    double largest_w = 0.0;

    explicit IdealRig(PathConfig config) : path(config) { tick(); }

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
        if (out.v_m_s > 0.0) largest_w = std::max(largest_w, std::abs(out.w_rad_s));
    }
    PathReport run(double limit_s = 200.0) {
        for (int i = 0; i < static_cast<int>(limit_s / kDt) && path.active(); ++i) tick();
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

}  // namespace

// ---- The file and the arithmetic ------------------------------------------------------

TEST(policy_input_is_the_errors_and_the_bends_ahead_each_scaled) {
    std::vector<double> curvature(30, 0.0);
    for (int k = 5; k < 30; ++k) curvature[static_cast<std::size_t>(k)] = 1.0;   // an arc from the second second on
    curvature[7] = 0.0;
    const PathPolicy::Input x =
        PathPolicy::make_input(0.10, -0.5, 0.4, curvature.data(), 30, 20.0);
    CHECK_NEAR(x[0], 2.0, 1e-6);       // 0.10 m / 0.05 m
    CHECK_NEAR(x[1], -2.0, 1e-6);      // -0.5 rad / 0.25 rad
    CHECK_NEAR(x[2], 0.2, 1e-6);       // here: 0.4 per m * 0.5 m
    CHECK_NEAR(x[3], 0.0, 1e-6);       // in MPC's first step
    CHECK_NEAR(x[4], 0.0, 1e-6);       // first second: straight
    CHECK_NEAR(x[5], 0.8 * 0.5, 1e-6); // second second: four fifths of it an arc
    CHECK_NEAR(x[9], 0.5, 1e-6);       // sixth second
    CHECK_NEAR(x[10], 0.5, 1e-6);      // swing 20 of 40 degrees
}

TEST(policy_file_is_read_and_the_network_gives_what_the_arithmetic_says) {
    PathPolicy policy;
    CHECK(!policy.loaded());
    std::string why;
    CHECK(policy.parse(by_hand(0.5, 0.25), &why));
    CHECK(policy.loaded());
    CHECK_EQ(policy.layers(), 2);
    CHECK_EQ(policy.width(0), 2);
    CHECK_EQ(policy.parameters(), 11 * 2 + 2 + 2 + 1);
    CHECK(policy.training().teacher == PolicyTeacher::Lqr);
    CHECK_NEAR(policy.training().turn_limit_rad_s, kTurnLimit, 1e-9);
    PathPolicy::Input x{};
    x[0] = 2.0F;
    x[1] = -1.0F;
    CHECK_NEAR(policy.evaluate(x), -(0.5 * 2.0 - 0.25), 1e-6);
    x[0] = -3.0F;   // the other relu unit carries it
    CHECK_NEAR(policy.evaluate(x), -(0.5 * -3.0 - 0.25), 1e-6);
}

TEST(policy_file_that_is_wrong_is_refused_and_leaves_the_network_as_it_was) {
    PathPolicy policy;
    CHECK(policy.parse(by_hand(0.5, 0.25)));
    PathPolicy::Input x{};
    x[0] = 1.0F;
    const double before = policy.evaluate(x);
    const std::string good = by_hand(9.0, 9.0);
    std::string why;

    const auto refused = [&](std::string text) {
        why.clear();
        const bool ok = policy.parse(text, &why);
        CHECK(!ok);
        CHECK(!why.empty());
        CHECK_EQ(policy.evaluate(x), before);
    };
    refused("");
    refused("something else entirely");
    refused("tb_path_policy 2" + good.substr(16));                  // a version not read here
    refused(good.substr(0, good.size() - 12));                      // cut short
    refused(good.substr(0, good.size() - 4) + "0.5\nend\n");        // one number too many
    std::string text = good;
    text.replace(text.find("-1 1"), 4, "nan 1");                    // a weight that is not a number
    refused(text);
    text = good;
    text.replace(text.find("-1 1"), 4, "1e999 1");                  // nor is this one
    refused(text);
    text = good;
    text.replace(text.find("layer 2 1 linear"), 16, "layer 2 1 relu  ");   // the answer could never be negative
    refused(text);
    text = good;
    text.replace(text.find("layer 2 1 linear"), 16, "layer 3 1 linear");   // layers that do not join
    refused(text);
    text = good;
    text.replace(text.find("teacher lqr"), 11, "teacher pid");
    refused(text);
    refused(head() + "layers 1\nlayer 11 65 relu\n");               // wider than is held
    refused(head() + "layers 9\n");                                 // deeper than is held
    refused(head() + "layers 1\nlayer 11 2 linear\n" + zeros(24) + "\nend\n");   // two answers

    CHECK(!policy.load_file("/nonexistent/path_policy.txt", &why));
    CHECK_EQ(policy.evaluate(x), before);
}

TEST(policy_knows_what_it_was_trained_on) {
    PathPolicy policy;
    const std::vector<double> straight(30, 0.0);
    CHECK(!policy.in_range(0.0, 0.0, 0.0, straight.data(), 30));   // nothing loaded
    CHECK(policy.parse(by_hand(0.5, 0.25)));
    CHECK(policy.in_range(0.29, -59.0 * kRadPerDeg, 0.0, straight.data(), 30));
    CHECK(!policy.in_range(0.31, 0.0, 0.0, straight.data(), 30));
    CHECK(!policy.in_range(0.0, 61.0 * kRadPerDeg, 0.0, straight.data(), 30));
    CHECK(!policy.in_range(0.0, 0.0, 2.0, straight.data(), 30));
    std::vector<double> bend = straight;
    bend[29] = -2.0;
    CHECK(!policy.in_range(0.0, 0.0, 0.0, bend.data(), 30));
    CHECK(!policy.in_range(std::nan(""), 0.0, 0.0, straight.data(), 30));
    CHECK(!policy.in_range(0.0, std::nan(""), 0.0, straight.data(), 30));
}

// ---- The follower steered by a network --------------------------------------------------

TEST(path_network_is_refused_until_one_that_fits_is_loaded) {
    PathFollower path(with_network());
    (void)path.update({.dt_s = kDt});
    CHECK(path.policy_fit() == PolicyFit::None);
    CHECK(path.add_line(1.0) == PathFollower::Add::NoPolicy);
    CHECK(!path.active());
    PathPolicy empty;
    CHECK(!path.set_policy(empty));

    PathPolicy policy;
    CHECK(policy.parse(by_hand(0.5, 0.25, "lqr", 0.02)));   // trained with keener weights
    CHECK(path.set_policy(policy));
    CHECK(path.policy_fit() == PolicyFit::Weights);
    CHECK(path.add_line(1.0) == PathFollower::Add::NoPolicy);
    CHECK(path.set_tolerances(0.02, 20.0));
    CHECK(path.policy_fit() == PolicyFit::Ok);
    CHECK(path.add_line(1.0) == PathFollower::Add::Started);
    // Not changed while a path is being followed.
    CHECK(!path.set_policy(policy));
    path.abort();

    // A copy of MPC also has to have seen the swing limit that is asked for.
    CHECK(policy.parse(by_hand(0.5, 0.25, "mpc", 0.02)));
    CHECK(path.set_policy(policy));
    CHECK(path.policy_fit() == PolicyFit::Ok);          // 40 degrees unless said
    CHECK(path.set_max_swing_deg(60.0));
    CHECK(path.policy_fit() == PolicyFit::Swing);
    CHECK(path.policy_fit(policy, 15.0) == PolicyFit::Ok);
    CHECK(path.add_line(1.0) == PathFollower::Add::NoPolicy);
    CHECK(path.set_max_swing_deg(15.0));
    CHECK(path.add_line(1.0) == PathFollower::Add::Started);
    CHECK(std::string(describe(PolicyFit::Swing)).find("swing") != std::string::npos);

    // LQR and MPC need no network.
    PathFollower lqr{PathConfig{}};
    (void)lqr.update({.dt_s = kDt});
    CHECK(lqr.add_line(1.0) == PathFollower::Add::Started);
}

TEST(path_network_steers_and_its_turn_rate_is_clipped_like_any_other) {
    // By hand: turn rate / limit = -(4 * e_y / 0.05 + 2 * e_th / 0.25). From
    // 10 cm off that asks for 8 times the turn rate there is.
    PathPolicy policy;
    CHECK(policy.parse(by_hand(4.0, 2.0)));
    IdealRig rig(with_network());
    CHECK(rig.path.set_policy(policy));
    CHECK(rig.path.add_line(1.5, 0.10) == PathFollower::Add::Started);
    rig.tick();
    CHECK_NEAR(rig.out.w_rad_s, kTurnLimit, 1e-12);    // towards the line, and no more than there is
    CHECK(rig.path.turn_rate_limited());
    const PathReport r = rig.run();
    CHECK(r.end == PathEnd::Reached);
    CHECK(r.controller == PathController::Network);
    CHECK(r.policy_teacher == PolicyTeacher::Lqr);
    CHECK(r.policy_steps > 1500);
    CHECK_EQ(r.policy_fallbacks, 0);
    CHECK(rig.largest_w <= kTurnLimit + 1e-12);
    CHECK_NEAR(rig.y, 0.10, 0.003);
    CHECK_NEAR(rig.th, 0.0, 0.5 * kRadPerDeg);
}

TEST(path_network_outside_what_it_was_trained_on_is_steered_by_lqr_and_says_so) {
    // A network that always answers "flat out to the left" would drive the
    // robot off the path. But it claims to have been trained only within
    // 5 mm of the path, so from 10 cm off LQR steers until the robot is that
    // close.
    std::string text = by_hand(0.0, 0.0);
    text.replace(text.find("max_e_y_m 0.3"), 13, "max_e_y_m 0.005");
    text.replace(text.rfind("\n0\nend"), 6, "\n5\nend");   // the last bias: always +5
    PathPolicy policy;
    CHECK(policy.parse(text));
    PathConfig c = with_network();
    IdealRig rig(c);
    IdealRig lqr{PathConfig{}};
    CHECK(rig.path.set_policy(policy));
    CHECK(rig.path.add_line(1.5, 0.10) == PathFollower::Add::Started);
    CHECK(lqr.path.add_line(1.5, 0.10) == PathFollower::Add::Started);
    for (int i = 0; i < 200; ++i) {
        rig.tick();
        lqr.tick();
        CHECK(rig.path.policy_fell_back());
        CHECK_EQ(rig.out.w_rad_s, lqr.out.w_rad_s);   // the LQR law itself
    }
    const PathReport r = rig.run();
    CHECK(r.policy_fallbacks >= 200);
    CHECK(r.policy_steps > 0);   // close to the path the network did steer
    // Its bad advice inside 5 mm is undone by LQR outside it: the robot
    // stays by the line instead of leaving.
    CHECK(std::abs(r.cross_track_m) < 0.02);
}

TEST(path_network_answer_that_is_not_a_number_is_never_sent) {
    // Weights that overflow to infinity, and infinity minus infinity.
    PathPolicy policy;
    CHECK(policy.parse(by_hand(3.0e38, 3.0e38)));
    IdealRig rig(with_network());
    CHECK(rig.path.set_policy(policy));
    CHECK(rig.path.add_line(0.5, 0.10) == PathFollower::Add::Started);
    for (int i = 0; i < 500 && rig.path.active(); ++i) {
        rig.tick();
        CHECK(std::isfinite(rig.out.w_rad_s));
        CHECK(std::abs(rig.out.w_rad_s) <= kTurnLimit + 1e-12);
    }
}

// ---- The trained networks (models/) against the controllers they copy --------------------

namespace {

std::unique_ptr<PathPolicy> trained(const char* name) {
    auto policy = std::make_unique<PathPolicy>();
    std::string why;
    const std::string file = std::string(TB_MODELS_DIR) + "/" + name;
    const bool ok = policy->load_file(file.c_str(), &why);
    if (!ok) std::printf("    %s: %s\n", file.c_str(), why.c_str());
    CHECK(ok);
    return policy;
}

// The settings the networks in models/ were trained for: keen weights.
PathConfig keen(PathController controller, double swing_deg = 40.0) {
    PathConfig c;
    c.y_tolerance_m = 0.02;
    c.controller = controller;
    c.mpc.max_swing_deg = swing_deg;
    return c;
}

LqrWeights keen_weights() {
    const double th = 20.0 * kRadPerDeg;
    return {.q_y = 1.0 / (0.02 * 0.02), .q_th = 1.0 / (th * th), .r = 1.0 / (kTurnLimit * kTurnLimit)};
}

// Robot, speed correction and path following wired the way kobuki_drive does
// it, on the simulated base set up like the real floor. late = its turning
// answers a quarter of a second late, as measured.
struct FloorRig {
    sim::BaseModel robot;
    DriveCorrector drive;
    PathFollower path;
    kobuki::BaseControl wire{};
    PathOutput out{};
    double within_1cm_after_m = 0.0;

    explicit FloorRig(PathConfig config, bool late = false) : robot(floor_robot(late)), path(config) {}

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
        robot.command(wire);
    }
    void rest(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) tick();
    }
    PathReport run(double limit_s = 200.0) {
        drive.reset();
        for (int i = 0; i < static_cast<int>(limit_s / kDt) && path.active(); ++i) {
            tick();
            if (!path.settling() && std::abs(path.cross_track_m()) >= 0.010) {
                within_1cm_after_m = path.along_m();
            }
            CHECK(!drive.stalled());
            CHECK(!drive.overspeed());
        }
        const auto report = path.take_report();
        CHECK(report.has_value());
        return report.value_or(PathReport{});
    }
};

// Teacher and network on the same line, 2 m long and 10 cm to the right.
struct Pair {
    PathReport teacher, network;
    double teacher_within_m = 0.0, network_within_m = 0.0;
};

Pair same_line(PathController teacher, const PathPolicy& policy, double swing_deg, bool late,
               double lag_s = 0.0) {
    Pair result;
    PathConfig c = keen(teacher, swing_deg);
    c.turn_lag_s = lag_s;
    const auto by_teacher = std::make_unique<FloorRig>(c, late);
    c.controller = PathController::Network;
    const auto by_network = std::make_unique<FloorRig>(c, late);
    CHECK(by_network->path.set_policy(policy));
    for (FloorRig* rig : {by_teacher.get(), by_network.get()}) {
        rig->rest(1.5);
        CHECK(rig->path.add_line(2.0, -0.10) == PathFollower::Add::Started);
    }
    result.teacher = by_teacher->run();
    result.network = by_network->run();
    result.teacher_within_m = by_teacher->within_1cm_after_m;
    result.network_within_m = by_network->within_1cm_after_m;
    return result;
}

}  // namespace

TEST(trained_networks_load_and_fit_the_settings_they_were_trained_for) {
    const auto lqr = trained("path_policy_lqr.txt");
    const auto mpc = trained("path_policy_mpc.txt");
    CHECK(lqr->training().teacher == PolicyTeacher::Lqr);
    CHECK(mpc->training().teacher == PolicyTeacher::Mpc);
    PathFollower path(keen(PathController::Network));
    CHECK(path.policy_fit(*lqr, 40.0) == PolicyFit::Ok);
    for (const double swing : {5.0, 8.0, 15.0, 40.0}) {
        CHECK(path.policy_fit(*mpc, swing) == PolicyFit::Ok);
    }
    CHECK(path.policy_fit(*mpc, 3.0) == PolicyFit::Swing);
    // The weights the drive program starts with are not the ones they were
    // trained for: it has to be told 'lqr 0.02 20' first.
    PathFollower usual{PathConfig{}};
    CHECK(usual.policy_fit(*lqr, 40.0) == PolicyFit::Weights);
}

TEST(trained_copy_of_lqr_gives_lqrs_turn_rate_wherever_the_robot_is) {
    const auto policy = trained("path_policy_lqr.txt");
    const PathFollower follower(keen(PathController::Lqr));
    const LqrGain gain = follower.gain_for(0.0);
    const std::vector<double> straight(30, 0.0);
    std::mt19937 random(4);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    double sum_sq = 0.0, worst = 0.0;
    constexpr int kPlaces = 20000;
    for (int i = 0; i < kPlaces; ++i) {
        const double e_y = 0.30 * unit(random) * std::abs(unit(random));
        const double e_th = 60.0 * kRadPerDeg * unit(random) * std::abs(unit(random));
        const double lqr = std::clamp(
            path_lqr_turn_rate(gain, e_y, e_th, kSpeed, 0.0, 40.0 * kRadPerDeg) / kTurnLimit, -1.0, 1.0);
        const double network = std::clamp(
            policy->evaluate(PathPolicy::make_input(e_y, e_th, 0.0, straight.data(), 30, 40.0)),
            -1.0, 1.0);
        const double error = std::abs(network - lqr);
        sum_sq += error * error;
        worst = std::max(worst, error);
    }
    // As a share of the turn rate limit (6.2 deg/s).
    CHECK(std::sqrt(sum_sq / kPlaces) < 0.01);
    CHECK(worst < 0.15);
    // On the path, pointing along it: nothing to do.
    CHECK(std::abs(policy->evaluate(PathPolicy::make_input(0.0, 0.0, 0.0, straight.data(), 30, 40.0))) < 0.01);
}

TEST(trained_copy_of_mpc_gives_mpcs_turn_rate_wherever_the_robot_is) {
    const auto policy = trained("path_policy_mpc.txt");
    const auto mpc = std::make_unique<PathMpc>();
    const std::vector<double> straight(30, 0.0);
    std::mt19937 random(5);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    double sum_sq = 0.0, worst = 0.0;
    int places = 0;
    for (const double swing : {8.0, 15.0, 25.0, 40.0}) {
        CHECK(mpc->set_max_swing_deg(swing));
        for (int i = 0; i < 2500; ++i) {
            const double e_y = 0.30 * unit(random) * std::abs(unit(random));
            const double e_th = 60.0 * kRadPerDeg * unit(random) * std::abs(unit(random));
            const MpcResult plan =
                mpc->solve(e_y, e_th, kSpeed, kTurnLimit, keen_weights(), straight.data());
            if (!plan.converged) continue;
            const double network = std::clamp(
                policy->evaluate(PathPolicy::make_input(e_y, e_th, 0.0, straight.data(), 30, swing)),
                -1.0, 1.0);
            const double error = std::abs(network - plan.w_rad_s / kTurnLimit);
            sum_sq += error * error;
            worst = std::max(worst, error);
            ++places;
        }
    }
    CHECK(places > 9900);
    CHECK(std::sqrt(sum_sq / places) < 0.015);
    CHECK(worst < 0.25);
    CHECK(std::abs(policy->evaluate(PathPolicy::make_input(0.0, 0.0, 0.0, straight.data(), 30, 15.0))) < 0.01);
}

TEST(sim_floor_robot_steered_by_the_copy_of_lqr_drives_like_lqr) {
    const auto policy = trained("path_policy_lqr.txt");
    const Pair p = same_line(PathController::Lqr, *policy, 40.0, false);
    CHECK(p.teacher.end == PathEnd::Reached && p.network.end == PathEnd::Reached);
    CHECK_EQ(p.network.policy_fallbacks, 0);
    CHECK(p.network.policy_steps > 2000);
    CHECK(p.teacher.largest_swing_deg > 22.0);   // keen LQR swings wide, and so must its copy
    CHECK_NEAR(p.network.largest_swing_deg, p.teacher.largest_swing_deg, 0.5);
    CHECK_NEAR(p.network_within_m, p.teacher_within_m, 0.01);
    CHECK(p.teacher_within_m > 0.25 && p.teacher_within_m < 0.40);
    CHECK(std::abs(p.network.cross_track_m) < 0.003);
    CHECK(std::abs(p.network.heading_error_deg) < 0.5);
}

TEST(sim_floor_robot_steered_by_the_copy_of_mpc_holds_mpcs_swing_limit) {
    const auto policy = trained("path_policy_mpc.txt");
    for (const double swing : {8.0, 15.0, 40.0}) {
        const Pair p = same_line(PathController::Mpc, *policy, swing, false);
        CHECK(p.teacher.end == PathEnd::Reached && p.network.end == PathEnd::Reached);
        CHECK_EQ(p.network.policy_fallbacks, 0);
        CHECK(p.network.policy_teacher == PolicyTeacher::Mpc);
        CHECK_NEAR(p.network.largest_swing_deg, p.teacher.largest_swing_deg, 0.5);
        if (swing < 20.0) CHECK(p.network.largest_swing_deg < swing + 0.7);
        CHECK_NEAR(p.network_within_m, p.teacher_within_m, 0.015);
        CHECK(std::abs(p.network.cross_track_m) < 0.003);
        CHECK(std::abs(p.network.heading_error_deg) < 0.5);
    }
}

TEST(sim_floor_robot_that_turns_late_is_steered_by_the_copy_of_mpc_as_by_mpc_with_the_lag_known) {
    // The network is given what MPC is given, so telling it of the turning
    // lag works the same way: it holds the swing limit to the number.
    const auto policy = trained("path_policy_mpc.txt");
    const Pair p = same_line(PathController::Mpc, *policy, 15.0, true, 0.26);
    CHECK(p.teacher.end == PathEnd::Reached && p.network.end == PathEnd::Reached);
    CHECK_EQ(p.network.policy_fallbacks, 0);
    CHECK(p.teacher.largest_swing_deg < 15.2);
    CHECK(p.network.largest_swing_deg < 15.4);
    CHECK_NEAR(p.network_within_m, p.teacher_within_m, 0.015);
}

TEST(sim_floor_robot_follows_a_gentle_curve_by_either_network) {
    for (const char* name : {"path_policy_lqr.txt", "path_policy_mpc.txt"}) {
        const auto policy = trained(name);
        const auto rig = std::make_unique<FloorRig>(keen(PathController::Network));
        CHECK(rig->path.set_policy(*policy));
        rig->rest(1.5);
        CHECK(rig->path.add_line(0.3) == PathFollower::Add::Started);
        CHECK(rig->path.add_arc(1.0, 45.0) == PathFollower::Add::Extended);
        CHECK(rig->path.add_line(0.3) == PathFollower::Add::Extended);
        const PathReport r = rig->run();
        CHECK(r.end == PathEnd::Reached);
        const double a = 45.0 * kRadPerDeg;
        // The truth, not the robot's own estimate.
        CHECK_NEAR(rig->robot.x_m(), 0.3 + std::sin(a) + 0.3 * std::cos(a), 0.03);
        CHECK_NEAR(rig->robot.y_m(), 1.0 - std::cos(a) + 0.3 * std::sin(a), 0.03);
        CHECK_NEAR(rig->robot.heading_deg(), 45.0, 1.5);
        CHECK(r.largest_cross_track_m < 0.02);
        CHECK_EQ(r.policy_fallbacks, 0);
    }
}

// ---- A network trained through a model of the robot ("teacher dpc") ---------------------

namespace {

// By hand, with the twelfth input: share = a * input0 + b * input1 + c * input10
// + d * input11, as relu(z) - relu(-z).
std::string by_hand_12(double a, double b, double c, double d, const char* teacher = "dpc") {
    char rows[640];
    std::snprintf(rows, sizeof rows,
                  "layers 2\nlayer 12 2 relu\n%.9g %.9g %s %.9g %.9g\n%.9g %.9g %s %.9g %.9g\n0 0\n"
                  "layer 2 1 linear\n1 -1\n0\nend\n",
                  a, b, zeros(8).c_str(), c, d, -a, -b, zeros(8).c_str(), -c, -d);
    return head(teacher) + rows;
}

}  // namespace

TEST(policy_trained_through_a_model_may_take_how_fast_the_heading_error_changes) {
    PathPolicy policy;
    std::string why;
    CHECK(policy.parse(by_hand_12(0.0, 0.0, 0.0, 0.5), &why));
    CHECK(policy.training().teacher == PolicyTeacher::Dpc);
    CHECK(policy.uses_turn_rate());
    CHECK_EQ(policy.parameters(), 12 * 2 + 2 + 2 + 1);
    // The twelfth input: the rate over 0.1 rad/s, clipped at twice the turn
    // rate there is.
    CHECK_NEAR(policy.turn_rate_input(0.05), 0.5, 1e-6);
    CHECK_NEAR(policy.turn_rate_input(-0.05), -0.5, 1e-6);
    CHECK_NEAR(policy.turn_rate_input(9.0), 2.0 * kTurnLimit / 0.1, 1e-6);
    CHECK_NEAR(policy.turn_rate_input(-9.0), -2.0 * kTurnLimit / 0.1, 1e-6);
    const PathPolicy::Input x{};
    CHECK_NEAR(policy.evaluate(x, policy.turn_rate_input(0.05)), 0.25, 1e-6);
    CHECK_NEAR(policy.evaluate(x), 0.0, 1e-6);

    // With 11 inputs it is the same kind of network as the copies, and
    // ignores the twelfth.
    CHECK(policy.parse(by_hand(0.5, 0.25, "dpc")));
    CHECK(policy.training().teacher == PolicyTeacher::Dpc);
    CHECK(!policy.uses_turn_rate());
    PathPolicy::Input y{};
    y[0] = 2.0F;
    CHECK_NEAR(policy.evaluate(y, 123.0F), -1.0, 1e-6);

    // The copies were never shown a twelfth input: a file that says so is wrong.
    const double before = policy.evaluate(y);
    CHECK(!policy.parse(by_hand_12(0.0, 0.0, 0.0, 0.5, "mpc"), &why));
    CHECK(!policy.parse(by_hand_12(0.0, 0.0, 0.0, 0.5, "lqr"), &why));
    CHECK(!why.empty());
    CHECK_EQ(policy.evaluate(y), before);
    // And 13 is not a network of any kind.
    CHECK(!policy.parse(head("dpc") + "layers 1\nlayer 13 1 linear\n" + zeros(14) + "\nend\n"));
}

TEST(path_network_trained_through_a_model_is_given_the_swing_limit_and_the_heading_errors_rate) {
    // A network that answers with the swing limit it is given (as a share of
    // 40 degrees) shows what the follower hands it.
    PathPolicy policy;
    CHECK(policy.parse(by_hand_12(0.0, 0.0, 1.0, 0.0)));
    PathConfig config = with_network();
    config.mpc.max_swing_deg = 10.0;
    {
        IdealRig rig(config);
        CHECK(rig.path.set_policy(policy));
        CHECK(rig.path.policy_fit() == PolicyFit::Ok);
        CHECK(rig.path.add_line(1.0) == PathFollower::Add::Started);
        rig.tick();
        CHECK_NEAR(rig.out.w_rad_s, 0.25 * kTurnLimit, 1e-9);   // 10 of 40 degrees
        // Like a copy of MPC, it steers only with a swing limit it was trained on.
        rig.path.abort();
        CHECK(rig.path.set_max_swing_deg(60.0));
        CHECK(rig.path.policy_fit() == PolicyFit::Swing);
        CHECK(rig.path.add_line(1.0) == PathFollower::Add::NoPolicy);
    }
    // A network that answers with the rate alone: share = 0.5 * rate / 0.1.
    // Started while the robot is turning at a steady 0.04 rad/s on a straight
    // path, it is handed 0.04 once three packets are behind it, and half of
    // that as the share: 0.2, which is 0.2 * the turn limit as a turn rate.
    // The follower's own turn rate is not fed back here; the robot is turned
    // by hand.
    CHECK(policy.parse(by_hand_12(0.0, 0.0, 0.0, 0.5)));
    PathFollower path(with_network());
    CHECK(path.set_policy(policy));
    double heading = 0.0, distance = 0.0;
    (void)path.update({.dt_s = kDt, .distance_m = distance, .heading_deg = heading});
    CHECK(path.add_line(1.0) == PathFollower::Add::Started);
    PathOutput out{};
    for (int i = 0; i < 5; ++i) {
        heading += 0.04 * kDt * kDegPerRad;
        distance += kSpeed * kDt;
        out = path.update({.dt_s = kDt, .distance_m = distance, .heading_deg = heading});
    }
    CHECK_NEAR(out.w_rad_s, 0.2 * kTurnLimit, 1e-6);
    // On an arc the path's own turning is taken off: turning exactly as the
    // arc does, the heading error is not changing and the network is handed 0.
    PathFollower arc(with_network());
    CHECK(arc.set_policy(policy));
    heading = 0.0;
    distance = 0.0;
    (void)arc.update({.dt_s = kDt, .distance_m = distance, .heading_deg = heading});
    CHECK(arc.add_arc(1.0, 45.0) == PathFollower::Add::Started);
    for (int i = 0; i < 5; ++i) {
        heading += kSpeed * 1.0 * kDt * kDegPerRad;
        distance += kSpeed * kDt;
        out = arc.update({.dt_s = kDt, .distance_m = distance, .heading_deg = heading});
    }
    CHECK_NEAR(out.w_rad_s, 0.0, 1e-6);
}

// ---- The networks trained through a model of the robot ----------------------------------
//
//   models/path_policy_dpc.txt                 the copies' eleven inputs
//   models/dpc_turn_rate/path_policy_dpc.txt   those and the heading error's rate
//
// They copy nothing, so there is no teacher to agree with. What is checked is
// what they are for: on the simulated floor robot, which is not a model either
// was trained through, each reaches the line, keeps the swing limit it is
// given, and is not far behind MPC.

constexpr const char* kDpcFiles[] = {"path_policy_dpc.txt", "dpc_turn_rate/path_policy_dpc.txt"};

TEST(trained_dpc_networks_load_and_fit_the_settings_they_were_trained_for) {
    for (const char* file : kDpcFiles) {
        const auto dpc = trained(file);
        CHECK(dpc->training().teacher == PolicyTeacher::Dpc);
        CHECK(dpc->uses_turn_rate() == (file == kDpcFiles[1]));
        PathFollower path(keen(PathController::Network));
        for (const double swing : {5.0, 8.0, 15.0, 40.0}) {
            CHECK(path.policy_fit(*dpc, swing) == PolicyFit::Ok);
        }
        CHECK(path.policy_fit(*dpc, 3.0) == PolicyFit::Swing);
        PathFollower usual{PathConfig{}};
        CHECK(usual.policy_fit(*dpc, 15.0) == PolicyFit::Weights);
    }
}

TEST(sim_floor_robot_is_steered_by_the_dpc_networks_within_the_swing_limit_and_about_as_well_as_by_mpc) {
    for (const char* file : kDpcFiles)
    for (const bool late : {false, true}) {
        const auto policy = trained(file);
        for (const double swing : {8.0, 15.0, 40.0}) {
            // MPC is told of the lag where there is one; the network is told nothing.
            const Pair p = same_line(PathController::Mpc, *policy, swing, late, late ? 0.26 : 0.0);
            CHECK(p.teacher.end == PathEnd::Reached && p.network.end == PathEnd::Reached);
            CHECK(p.network.policy_teacher == PolicyTeacher::Dpc);
            CHECK_EQ(p.network.policy_fallbacks, 0);
            if (swing < 20.0) CHECK(p.network.largest_swing_deg < swing + 0.5);
            CHECK(p.network.largest_swing_deg < p.teacher.largest_swing_deg + 2.0);
            CHECK(p.network_within_m < p.teacher_within_m * 1.10 + 0.01);
            CHECK(std::abs(p.network.cross_track_m) < 0.003);
            CHECK(std::abs(p.network.heading_error_deg) < 0.5);
        }
    }
}

TEST(sim_floor_robot_follows_a_gentle_curve_by_the_dpc_network) {
    for (const bool late : {false, true}) {
        const auto policy = trained("path_policy_dpc.txt");
        const auto rig = std::make_unique<FloorRig>(keen(PathController::Network), late);
        CHECK(rig->path.set_policy(*policy));
        rig->rest(1.5);
        CHECK(rig->path.add_line(0.3) == PathFollower::Add::Started);
        CHECK(rig->path.add_arc(1.0, 45.0) == PathFollower::Add::Extended);
        CHECK(rig->path.add_line(0.3) == PathFollower::Add::Extended);
        const PathReport r = rig->run();
        CHECK(r.end == PathEnd::Reached);
        const double a = 45.0 * kRadPerDeg;
        CHECK_NEAR(rig->robot.x_m(), 0.3 + std::sin(a) + 0.3 * std::cos(a), 0.03);
        CHECK_NEAR(rig->robot.y_m(), 1.0 - std::cos(a) + 0.3 * std::sin(a), 0.03);
        CHECK_NEAR(rig->robot.heading_deg(), 45.0, 1.5);
        CHECK(r.largest_cross_track_m < 0.02);
        CHECK_EQ(r.policy_fallbacks, 0);
    }
}

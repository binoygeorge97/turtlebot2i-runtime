// path_policy_data — asks the teacher, for training a network that steers
// along a path in its place (control/path_policy.hpp).
//
// Never talks to the robot: there is no port in this program. Everything is
// worked out from the controllers' own code, so what the network learns is
// what kobuki_drive would have done.
//
// Three things it does:
//
//   path_policy_data --teacher mpc --out FILE [--samples N]
//       N places the robot could be in (sideways error, heading error, the
//       path's bends ahead, swing limit), drawn at random over the whole
//       range the network is to be trusted in, each with the turn rate the
//       teacher gives there.
//
//   path_policy_data --teacher mpc --out FILE --rollouts N --policy POLICY
//       Drives N random paths on a simple simulated robot with the network
//       POLICY steering, and writes down what the teacher would have done at
//       each place the network took the robot to. A network trained only on
//       the teacher's own drives never sees the places its own small errors
//       lead to; adding these and training again is the cure ("DAgger",
//       dataset aggregation). --teacher-drives SHARE lets the teacher steer
//       that share of the drives instead.
//
//   path_policy_data --teacher mpc --check POLICY
//       How well POLICY copies: its error against the teacher at fresh random
//       places, and the same paths driven by teacher and by network side by
//       side on the simple simulated robot.
//
// FILE is rows of 12 little-endian 32-bit floats: the network's 11 inputs
// (already scaled, see path_policy.hpp) and the teacher's turn rate as a
// share of the turn rate limit, -1 to 1. FILE.meta is the head of a policy
// file: what the data was made for. python/train_path_policy.py reads both.
//
// Other options: --y-tol M --heading-tol DEG (the weights; default 0.02 20,
// the "keen" setting driven on the robot), --seed N, --threads N.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "control/path_follower.hpp"
#include "control/path_lqr.hpp"
#include "control/path_mpc.hpp"
#include "control/path_policy.hpp"

using namespace tb;
using namespace tb::control;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadPerDeg = kPi / 180.0;
constexpr double kDegPerRad = 180.0 / kPi;
constexpr double kDt = 0.02;

// The range the network is trained on, and trusted in afterwards.
constexpr double kMaxEyM = 0.30;
constexpr double kMaxEthDeg = 60.0;
constexpr double kMinSwingDeg = 5.0;
constexpr double kMaxSwingDeg = 40.0;

constexpr int kRow = PathPolicy::kInputs + 1;

struct Setup {
    PolicyTeacher teacher = PolicyTeacher::Mpc;
    PathConfig config;          // as kobuki_drive sets it up
    double speed = 0.0;
    double w_limit = 0.0;
    LqrWeights weights{};
    double max_curvature = 0.0;   // the tightest arc the follower accepts
    int steps = 0;                // MPC's horizon
    double stride = 0.0;          // path length per planned step
};

Setup make_setup(PolicyTeacher teacher, double y_tol, double heading_tol) {
    Setup s;
    s.teacher = teacher;
    s.config.y_tolerance_m = y_tol;
    s.config.heading_tolerance_deg = heading_tol;
    const PathFollower follower(s.config);
    s.speed = follower.speed_m_s();
    s.w_limit = follower.turn_rate_limit_rad_s();
    // Bryson's rule, as PathFollower::set_weights has it.
    const double th = heading_tol * kRadPerDeg;
    s.weights = {.q_y = 1.0 / (y_tol * y_tol), .q_th = 1.0 / (th * th),
                 .r = 1.0 / (s.w_limit * s.w_limit)};
    s.max_curvature = 1.0 / follower.smallest_radius_m();
    s.steps = follower.mpc().horizon();
    s.stride = s.speed * follower.mpc().config().step_s;
    return s;
}

// The controller that is copied. One per thread: MPC keeps its matrices.
class Teacher {
public:
    explicit Teacher(const Setup& setup) : setup_(setup), mpc_(setup.config.mpc) {}

    // The turn rate the teacher sends from here, as a share of the turn rate
    // limit. False if it has no answer (MPC's solver did not finish).
    bool answer(double e_y, double e_th, double curvature_here, const double* curvature,
                double swing_deg, double& share) {
        if (setup_.teacher == PolicyTeacher::Lqr) {
            if (!(curvature_here == gain_curvature_)) {
                gain_ = solve_path_lqr(setup_.speed, curvature_here, setup_.config.step_s,
                                       setup_.weights);
                gain_curvature_ = curvature_here;
            }
            if (!gain_.converged) return false;
            const double w = path_lqr_turn_rate(gain_, e_y, e_th, setup_.speed, curvature_here,
                                                setup_.config.max_approach_deg * kRadPerDeg);
            share = std::clamp(w / setup_.w_limit, -1.0, 1.0);
            return true;
        }
        if (swing_deg != swing_) {
            if (!mpc_.set_max_swing_deg(swing_deg)) return false;
            swing_ = swing_deg;
        }
        const MpcResult plan =
            mpc_.solve(e_y, e_th, setup_.speed, setup_.w_limit, setup_.weights, curvature);
        if (!plan.converged) return false;
        share = std::clamp(plan.w_rad_s / setup_.w_limit, -1.0, 1.0);
        return true;
    }

private:
    Setup setup_;
    PathMpc mpc_;
    double swing_ = -1.0;
    LqrGain gain_{};
    double gain_curvature_ = std::nan("");
};

// Random numbers that are the same on every computer for the same seed.
class Random {
public:
    explicit Random(std::uint64_t seed) : engine_(seed) {}
    double unit() { return static_cast<double>(engine_() >> 11) * (1.0 / 9007199254740992.0); }
    double between(double a, double b) { return a + (b - a) * unit(); }
    double log_between(double a, double b) { return a * std::exp(std::log(b / a) * unit()); }
    bool chance(double p) { return unit() < p; }
    double sign() { return chance(0.5) ? 1.0 : -1.0; }
    // Roughly a bell curve of width 1: the sum of four uniform numbers.
    double bell() { return (unit() + unit() + unit() + unit() - 2.0) * 1.7320508; }

private:
    std::mt19937_64 engine_;
};

// One place the robot could be in.
struct Place {
    double e_y = 0.0;
    double e_th = 0.0;
    double curvature_here = 0.0;
    std::array<double, PathMpc::kMaxHorizon> curvature{};
    double swing_deg = PathPolicy::kSwingScaleDeg;
};

double random_curvature(Random& r, const Setup& s) {
    if (r.chance(0.5)) return 0.0;                    // a line
    return r.sign() * r.between(0.02, 1.0) * s.max_curvature;   // an arc, down to the tightest
}

Place random_place(Random& r, const Setup& s) {
    Place p;
    // The errors: at every size from millimetres and tenths of a degree up
    // to the whole range, because close to the path is where the robot
    // spends its time and where a small error in the turn rate shows.
    p.e_y = r.log_between(0.002, kMaxEyM) * r.between(-1.0, 1.0);
    p.e_th = r.log_between(0.2, kMaxEthDeg) * kRadPerDeg * r.between(-1.0, 1.0);
    // The path ahead: straight, one arc, or a few pieces joined inside what
    // MPC looks at.
    const double reach = s.steps * s.stride;
    const double kind = r.unit();
    double joints[2] = {2.0 * reach, 2.0 * reach};
    double pieces[3] = {0.0, 0.0, 0.0};
    if (kind < 0.40) {
        // straight
    } else if (kind < 0.55) {
        pieces[0] = r.sign() * r.between(0.02, 1.0) * s.max_curvature;
    } else {
        for (double& piece : pieces) piece = random_curvature(r, s);
        joints[0] = r.between(0.0, reach);
        if (r.chance(0.3)) joints[1] = r.between(joints[0], reach);
    }
    const auto at = [&](double along) {
        return along < joints[0] ? pieces[0] : along < joints[1] ? pieces[1] : pieces[2];
    };
    p.curvature_here = at(0.0);
    for (int k = 0; k < s.steps; ++k) p.curvature[k] = at((k + 0.5) * s.stride);
    if (s.teacher == PolicyTeacher::Mpc) p.swing_deg = r.between(kMinSwingDeg, kMaxSwingDeg);
    return p;
}

void append_row(std::vector<float>& rows, const Setup& s, const Place& p, double share) {
    const PathPolicy::Input x = PathPolicy::make_input(p.e_y, p.e_th, p.curvature_here,
                                                       p.curvature.data(), s.steps, p.swing_deg);
    rows.insert(rows.end(), x.begin(), x.end());
    rows.push_back(static_cast<float>(share));
}

// ---- Random places ---------------------------------------------------------------

std::vector<float> sample_places(const Setup& s, long samples, std::uint64_t seed, int threads,
                                 long& unanswered) {
    std::vector<std::vector<float>> parts(threads);
    std::vector<long> skipped(threads, 0);
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) {
        pool.emplace_back([&, t] {
            const auto teacher = std::make_unique<Teacher>(s);
            Random r(seed * 1000003ULL + static_cast<std::uint64_t>(t));
            const long mine = samples / threads + (t < samples % threads ? 1 : 0);
            parts[t].reserve(static_cast<std::size_t>(mine) * kRow);
            for (long i = 0; i < mine; ++i) {
                const Place p = random_place(r, s);
                double share = 0.0;
                if (teacher->answer(p.e_y, p.e_th, p.curvature_here, p.curvature.data(),
                                    p.swing_deg, share)) {
                    append_row(parts[t], s, p, share);
                } else {
                    ++skipped[t];
                }
            }
        });
    }
    for (auto& th : pool) th.join();
    std::vector<float> rows;
    unanswered = 0;
    for (int t = 0; t < threads; ++t) {
        rows.insert(rows.end(), parts[t].begin(), parts[t].end());
        unanswered += skipped[t];
    }
    return rows;
}

// ---- A simple simulated robot ------------------------------------------------------
//
// It does what it is told, except that its turn rate can follow the command
// late, the way the real one does (0.08 s of nothing, then a 0.18 s lag).
// That is all that is needed here: the teacher's answer depends only on
// where the robot is, not on how it got there. The full simulated base
// (sim/base_model.hpp, with the wheel speed correction in the loop) is what
// the tests and path_sim.sh drive.

struct Drive {
    double largest_swing_deg = 0.0;
    double within_1cm_after_m = -1.0;   // path length after which it stays within 1 cm
    double within_1cm_after_s = -1.0;
    double past_line_mm = 0.0;          // furthest on the other side of the path from the start
    double largest_cross_track_mm = 0.0;
    double seconds_at_limit = 0.0;
    PathReport report{};
};

struct Rig {
    PathFollower path;
    bool late = false;
    static constexpr int kDelaySteps = 4;
    std::array<double, kDelaySteps> queue{};
    double w = 0.0;
    double th = 0.0;
    double distance = 0.0;
    PathOutput out{};

    explicit Rig(const PathConfig& config) : path(config) { sense(); }

    void sense() {
        PathInput in;
        in.dt_s = kDt;
        in.distance_m = distance;
        in.heading_deg = th * kDegPerRad;
        in.stationary = out.v_m_s == 0.0;
        out = path.update(in);
    }
    // Moves the robot for one packet with the turn rate `w_command`, then
    // lets the follower see where it is.
    void move(double w_command) {
        double asked = w_command;
        if (late) {
            asked = queue[0];
            for (int i = 0; i + 1 < kDelaySteps; ++i) queue[i] = queue[i + 1];
            queue[kDelaySteps - 1] = w_command;
            w += (asked - w) * (1.0 - std::exp(-kDt / 0.18));
        } else {
            w = asked;
        }
        th += w * kDt;
        distance += out.v_m_s * kDt;
        sense();
    }
};

struct PathPiece {
    bool arc = false;
    double first = 0.0;    // length, or radius
    double second = 0.0;   // offset, or degrees
};

bool start_path(Rig& rig, const std::vector<PathPiece>& pieces) {
    for (const PathPiece& piece : pieces) {
        const auto added = piece.arc ? rig.path.add_arc(piece.first, piece.second)
                                     : rig.path.add_line(piece.first, piece.second);
        if (added != PathFollower::Add::Started && added != PathFollower::Add::Extended) return false;
    }
    return true;
}

// Drives one path to its end and measures it.
Drive drive(const PathConfig& config, const std::vector<PathPiece>& pieces, bool late,
            const PathPolicy* policy = nullptr) {
    Drive d;
    const auto holder = std::make_unique<Rig>(config);
    Rig& rig = *holder;
    rig.late = late;
    if (policy != nullptr) (void)rig.path.set_policy(*policy);
    if (!start_path(rig, pieces)) {
        d.report.end = PathEnd::Aborted;
        return d;
    }
    rig.sense();
    const double start_e_y = rig.path.cross_track_m();
    double t = 0.0;
    double last_outside_m = 0.0, last_outside_s = 0.0;
    bool ever_outside = false;
    while (rig.path.active() && t < 400.0) {
        if (!rig.path.settling()) {
            const double e_y = rig.path.cross_track_m();
            d.largest_swing_deg = std::max(d.largest_swing_deg, std::abs(rig.path.heading_error_deg()));
            d.largest_cross_track_mm = std::max(d.largest_cross_track_mm, std::abs(e_y) * 1000.0);
            if (std::abs(e_y) >= 0.010) {
                ever_outside = true;
                last_outside_m = rig.path.along_m();
                last_outside_s = t;
            }
            if (std::abs(start_e_y) > 0.001 && (e_y > 0.0) != (start_e_y > 0.0)) {
                d.past_line_mm = std::max(d.past_line_mm, std::abs(e_y) * 1000.0);
            }
            if (rig.path.turn_rate_limited()) d.seconds_at_limit += kDt;
        }
        rig.move(rig.out.w_rad_s);
        t += kDt;
    }
    if (ever_outside) {
        d.within_1cm_after_m = last_outside_m;
        d.within_1cm_after_s = last_outside_s;
    }
    d.report = rig.path.take_report().value_or(PathReport{});
    return d;
}

// ---- Drives with the network steering (DAgger) -------------------------------------

std::vector<float> drive_and_ask(const Setup& s, const PathPolicy& policy, long rollouts,
                                 double teacher_share, std::uint64_t seed, int threads,
                                 long& unanswered) {
    std::vector<std::vector<float>> parts(threads);
    std::vector<long> skipped(threads, 0);
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) {
        pool.emplace_back([&, t] {
            const auto teacher = std::make_unique<Teacher>(s);
            Random r(seed * 7919ULL + 17ULL + static_cast<std::uint64_t>(t));
            const long mine = rollouts / threads + (t < rollouts % threads ? 1 : 0);
            for (long i = 0; i < mine; ++i) {
                PathConfig config = s.config;
                config.controller = PathController::Network;
                const double swing = s.teacher == PolicyTeacher::Mpc
                                         ? r.between(kMinSwingDeg, kMaxSwingDeg)
                                         : PathPolicy::kSwingScaleDeg;
                if (s.teacher == PolicyTeacher::Mpc) config.mpc.max_swing_deg = swing;
                const auto rig = std::make_unique<Rig>(config);
                rig->late = r.chance(0.5);
                (void)rig->path.set_policy(policy);

                // A random path: one to three pieces, beginning up to 20 cm
                // to one side.
                std::vector<PathPiece> pieces;
                const int count = 1 + static_cast<int>(r.unit() * 3.0);
                double left = 1.9;
                for (int n = 0; n < count && left > 0.15; ++n) {
                    PathPiece piece;
                    if (r.chance(0.6)) {
                        piece.first = r.between(0.10, std::min(1.2, left));
                        piece.second = n == 0 ? r.between(-0.20, 0.20) : 0.0;
                        left -= piece.first;
                    } else {
                        piece.arc = true;
                        piece.first = r.log_between(1.0 / s.max_curvature * 1.001, 4.0);
                        const double most = std::min(120.0, left / piece.first * kDegPerRad);
                        piece.second = r.sign() * r.between(0.2 * most, most);
                        left -= piece.first * std::abs(piece.second) * kRadPerDeg;
                    }
                    pieces.push_back(piece);
                }
                if (!start_path(*rig, pieces)) continue;
                // Now and then the robot is knocked off its heading, so that
                // getting back is in the data as well.
                rig->th += r.bell() * 4.0 * kRadPerDeg;
                rig->sense();

                const bool teacher_steers = r.chance(teacher_share);
                int step = static_cast<int>(r.unit() * 3.0);
                for (double time = 0.0; rig->path.active() && time < 300.0; time += kDt) {
                    double w = rig->out.w_rad_s;
                    const SteeringInput& in = rig->path.steering_input();
                    if (!rig->path.settling() && in.valid) {
                        const bool keep = ++step % 3 == 0;   // neighbouring packets are nearly alike
                        if (keep || teacher_steers) {
                            double share = 0.0;
                            const bool answered = teacher->answer(
                                in.e_y_m, in.e_th_rad, in.curvature_here, in.curvature.data(),
                                swing, share);
                            if (answered && teacher_steers) w = share * s.w_limit;
                            if (keep && std::abs(in.e_y_m) <= kMaxEyM &&
                                std::abs(in.e_th_rad) <= kMaxEthDeg * kRadPerDeg) {
                                if (answered) {
                                    Place p;
                                    p.e_y = in.e_y_m;
                                    p.e_th = in.e_th_rad;
                                    p.curvature_here = in.curvature_here;
                                    p.curvature = in.curvature;
                                    p.swing_deg = swing;
                                    append_row(parts[t], s, p, share);
                                } else {
                                    ++skipped[t];
                                }
                            }
                        }
                        if (r.chance(1.0 / 500.0)) rig->th += r.bell() * 3.0 * kRadPerDeg;
                    }
                    rig->move(w);
                }
            }
        });
    }
    for (auto& th : pool) th.join();
    std::vector<float> rows;
    unanswered = 0;
    for (int t = 0; t < threads; ++t) {
        rows.insert(rows.end(), parts[t].begin(), parts[t].end());
        unanswered += skipped[t];
    }
    return rows;
}

// ---- Files ---------------------------------------------------------------------------

bool write_rows(const std::string& file, const std::vector<float>& rows) {
    std::FILE* f = std::fopen(file.c_str(), "wb");
    if (f == nullptr) return false;
    const std::size_t wrote = std::fwrite(rows.data(), sizeof(float), rows.size(), f);
    return std::fclose(f) == 0 && wrote == rows.size();
}

bool write_meta(const std::string& file, const Setup& s) {
    std::FILE* f = std::fopen(file.c_str(), "w");
    if (f == nullptr) return false;
    std::fprintf(f,
                 "tb_path_policy 1\n"
                 "teacher %s\n"
                 "speed_m_s %.9g\n"
                 "turn_limit_rad_s %.9g\n"
                 "y_tolerance_m %.9g\n"
                 "heading_tolerance_deg %.9g\n"
                 "horizon %d\n"
                 "step_s %.9g\n"
                 "max_e_y_m %.9g\n"
                 "max_e_th_deg %.9g\n"
                 "max_curvature_per_m %.9g\n"
                 "swing_deg %.9g %.9g\n",
                 s.teacher == PolicyTeacher::Mpc ? "mpc" : "lqr", s.speed, s.w_limit,
                 s.config.y_tolerance_m, s.config.heading_tolerance_deg, s.steps,
                 s.config.mpc.step_s, kMaxEyM, kMaxEthDeg, s.max_curvature * 1.005,
                 kMinSwingDeg, kMaxSwingDeg);
    return std::fclose(f) == 0;
}

// ---- How well a network copies -----------------------------------------------------

void print_drive(const char* who, const Drive& d) {
    const char* end = d.report.end == PathEnd::Reached ? "" : "  DID NOT REACH THE END";
    std::printf("    %-8s swing %5.1f deg, ", who, d.largest_swing_deg);
    if (d.within_1cm_after_m >= 0.0) {
        std::printf("within 1 cm after %5.1f cm (%4.1f s), past the line by %4.1f mm, ",
                    d.within_1cm_after_m * 100.0, d.within_1cm_after_s, d.past_line_mm);
    } else {
        std::printf("never more than %.1f mm from the path, ", d.largest_cross_track_mm);
    }
    std::printf("at the turn limit %4.1f s, ended %+5.1f mm and %+5.2f deg off", d.seconds_at_limit,
                d.report.cross_track_m * 1000.0, d.report.heading_error_deg);
    if (d.report.controller == PathController::Network) {
        std::printf(", %d packets by the network, %d by LQR", d.report.policy_steps,
                    d.report.policy_fallbacks);
    }
    std::printf("%s\n", end);
}

int check(const Setup& s, const PathPolicy& policy, long samples, std::uint64_t seed) {
    const PolicyTraining& t = policy.training();
    if (t.teacher == PolicyTeacher::Dpc) {
        // It copies nothing, so there is no teacher to measure it against.
        std::fprintf(stderr, "this network was trained through a model of the robot, not as a copy: "
                             "python/dpc/compare.py measures it\n");
        return 1;
    }
    std::printf("network: copy of %s, %d layers (", t.teacher == PolicyTeacher::Mpc ? "MPC" : "LQR",
                policy.layers());
    for (int l = 0; l < policy.layers(); ++l) std::printf("%s%d", l ? ", " : "", policy.width(l));
    std::printf(" wide), %d numbers in all\n", policy.parameters());
    if (t.teacher != s.teacher) {
        std::fprintf(stderr, "the policy file is a copy of the other teacher than --teacher\n");
        return 1;
    }
    {
        PathFollower fit(s.config);
        (void)fit.set_policy(policy);
        if (fit.policy_fit() != PolicyFit::Ok) {
            std::fprintf(stderr, "this network does not fit these settings: %s\n",
                         describe(fit.policy_fit()));
            return 1;
        }
    }

    // 1. Against the teacher at random places it was not trained on.
    const auto teacher = std::make_unique<Teacher>(s);
    Random r(seed * 1000003ULL + 999983ULL);
    std::vector<double> errors;
    errors.reserve(static_cast<std::size_t>(samples));
    double sum_sq = 0.0, sum_abs = 0.0;
    long wrong_side = 0;
    for (long i = 0; i < samples; ++i) {
        const Place p = random_place(r, s);
        double share = 0.0;
        if (!teacher->answer(p.e_y, p.e_th, p.curvature_here, p.curvature.data(), p.swing_deg, share)) {
            continue;
        }
        const double mine = std::clamp(
            policy.evaluate(PathPolicy::make_input(p.e_y, p.e_th, p.curvature_here,
                                                   p.curvature.data(), s.steps, p.swing_deg)),
            -1.0, 1.0);
        const double e = std::abs(mine - share);
        errors.push_back(e);
        sum_sq += e * e;
        sum_abs += e;
        if (std::abs(share) > 0.2 && mine * share < 0.0) ++wrong_side;
    }
    std::sort(errors.begin(), errors.end());
    const auto n = errors.size();
    const auto pick = [&](double share) { return errors[std::min(n - 1, static_cast<std::size_t>(share * static_cast<double>(n)))]; };
    std::printf("against the teacher at %zu random places (error as a share of the turn rate limit, "
                "which is %.1f deg/s):\n", n, s.w_limit * kDegPerRad);
    std::printf("  typical (rms) %.4f, mean %.4f, half under %.4f, 99 in 100 under %.4f, "
                "999 in 1000 under %.4f, worst %.4f\n",
                std::sqrt(sum_sq / static_cast<double>(n)), sum_abs / static_cast<double>(n),
                pick(0.5), pick(0.99), pick(0.999), errors.back());
    std::printf("  turning the other way than the teacher where the teacher turns in earnest: %ld places\n",
                wrong_side);

    // 2. The same paths driven by teacher and by network.
    struct Case {
        const char* name;
        std::vector<PathPiece> pieces;
        double swing;
    };
    const std::vector<PathPiece> line = {{false, 2.0, -0.10}};
    const std::vector<PathPiece> far = {{false, 2.0, 0.20}};
    const std::vector<PathPiece> curve = {{false, 0.3, 0.0}, {true, 1.0, -45.0}, {false, 0.3, 0.0}};
    const std::vector<PathPiece> s_bend = {{false, 0.2, 0.05}, {true, 0.7, 40.0}, {true, 0.7, -40.0}, {false, 0.3, 0.0}};
    std::vector<Case> cases;
    if (s.teacher == PolicyTeacher::Mpc) {
        cases = {{"2 m line 10 cm to the right, swing up to 40", line, 40.0},
                 {"the same, swing up to 15", line, 15.0},
                 {"the same, swing up to 8", line, 8.0},
                 {"2 m line 20 cm to the left, swing up to 25", far, 25.0},
                 {"30 cm, 45 degree arc of 1 m radius to the right, 30 cm", curve, 40.0},
                 {"an S: 20 cm (5 cm to the left), 40 degrees left then right at 0.7 m radius, 30 cm, swing up to 15", s_bend, 15.0}};
    } else {
        cases = {{"2 m line 10 cm to the right", line, 40.0},
                 {"2 m line 20 cm to the left", far, 40.0},
                 {"30 cm, 45 degree arc of 1 m radius to the right, 30 cm", curve, 40.0},
                 {"an S: 20 cm (5 cm to the left), 40 degrees left then right at 0.7 m radius, 30 cm", s_bend, 40.0}};
    }
    for (const bool late : {false, true}) {
        std::printf("driven on the simple simulated robot%s:\n",
                    late ? ", its turning a quarter of a second late as on the floor" : "");
        for (const Case& c : cases) {
            std::printf("  %s\n", c.name);
            PathConfig config = s.config;
            config.mpc.max_swing_deg = c.swing;
            config.controller = s.teacher == PolicyTeacher::Mpc ? PathController::Mpc
                                                                : PathController::Lqr;
            print_drive(s.teacher == PolicyTeacher::Mpc ? "MPC" : "LQR", drive(config, c.pieces, late));
            config.controller = PathController::Network;
            const Drive d = drive(config, c.pieces, late, &policy);
            print_drive("network", d);
        }
    }
    return 0;
}

int usage() {
    std::fprintf(stderr,
                 "usage: path_policy_data --teacher lqr|mpc --out FILE [--samples N]\n"
                 "       path_policy_data --teacher lqr|mpc --out FILE --rollouts N --policy POLICY "
                 "[--teacher-drives SHARE]\n"
                 "       path_policy_data --teacher lqr|mpc --check POLICY [--samples N]\n"
                 "       [--y-tol M] [--heading-tol DEG] [--seed N] [--threads N]\n");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    std::string teacher_name, out, policy_file, check_file;
    long samples = 0, rollouts = 0;
    double y_tol = 0.02, heading_tol = 20.0, teacher_share = 0.0;
    std::uint64_t seed = 1;
    int threads = 4;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool more = i + 1 < argc;
        if (arg == "--teacher" && more) teacher_name = argv[++i];
        else if (arg == "--out" && more) out = argv[++i];
        else if (arg == "--policy" && more) policy_file = argv[++i];
        else if (arg == "--check" && more) check_file = argv[++i];
        else if (arg == "--samples" && more) samples = std::atol(argv[++i]);
        else if (arg == "--rollouts" && more) rollouts = std::atol(argv[++i]);
        else if (arg == "--teacher-drives" && more) teacher_share = std::atof(argv[++i]);
        else if (arg == "--y-tol" && more) y_tol = std::atof(argv[++i]);
        else if (arg == "--heading-tol" && more) heading_tol = std::atof(argv[++i]);
        else if (arg == "--seed" && more) seed = std::strtoull(argv[++i], nullptr, 10);
        else if (arg == "--threads" && more) threads = std::atoi(argv[++i]);
        else return usage();
    }
    if (teacher_name != "lqr" && teacher_name != "mpc") return usage();
    if (!(y_tol >= 0.005) || y_tol > 0.5 || !(heading_tol >= 2.0) || heading_tol > 90.0) {
        std::fprintf(stderr, "--y-tol must be in [0.005, 0.5] m and --heading-tol in [2, 90] degrees\n");
        return 2;
    }
    threads = std::clamp(threads, 1, 64);
    const Setup setup = make_setup(teacher_name == "mpc" ? PolicyTeacher::Mpc : PolicyTeacher::Lqr,
                                   y_tol, heading_tol);

    PathPolicy policy;
    const std::string& to_load = check_file.empty() ? policy_file : check_file;
    if (!to_load.empty()) {
        std::string why;
        if (!policy.load_file(to_load.c_str(), &why)) {
            std::fprintf(stderr, "%s: %s\n", to_load.c_str(), why.c_str());
            return 1;
        }
    }
    if (!check_file.empty()) return check(setup, policy, samples > 0 ? samples : 200000, seed);

    if (out.empty() || (samples <= 0 && rollouts <= 0)) return usage();
    std::vector<float> rows;
    long unanswered = 0;
    if (rollouts > 0) {
        if (!policy.loaded()) {
            std::fprintf(stderr, "--rollouts needs --policy: the network that steers\n");
            return 2;
        }
        PathFollower fit(setup.config);
        (void)fit.set_policy(policy);
        if (fit.policy_fit() != PolicyFit::Ok || policy.training().teacher != setup.teacher) {
            std::fprintf(stderr, "this network does not fit these settings: %s\n",
                         policy.training().teacher != setup.teacher ? "it copies the other teacher"
                                                                    : describe(fit.policy_fit()));
            return 1;
        }
        rows = drive_and_ask(setup, policy, rollouts, std::clamp(teacher_share, 0.0, 1.0), seed,
                             threads, unanswered);
    } else {
        rows = sample_places(setup, samples, seed, threads, unanswered);
    }
    if (!write_rows(out, rows) || !write_meta(out + ".meta", setup)) {
        std::fprintf(stderr, "cannot write %s\n", out.c_str());
        return 1;
    }
    std::printf("%zu rows (%d inputs and the teacher's answer) to %s; the teacher had no answer at %ld places\n",
                rows.size() / kRow, PathPolicy::kInputs, out.c_str(), unanswered);
    return 0;
}

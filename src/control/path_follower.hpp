// path_follower.hpp
//
// Follows a path made of straight lines and arcs with an LQR controller.
//
// MotionExecutor drives "forward 20 cm" and holds a heading. It never asks
// where the robot is sideways: pushed 5 cm to one side, it carries on along a
// parallel line. This class closes that loop. It keeps a position estimate
// (wheel distance along the gyro heading), measures how far the robot is from
// the path, and steers back onto it.
//
// The model. A robot with two driven wheels cannot move sideways, so standing
// still it cannot correct a sideways error at all: the linear model at rest
// is uncontrollable and LQR has no answer there. Moving along the path at
// speed v it can. With
//
//   e_y   sideways distance from the path, + is left of it          (m)
//   e_th  heading minus the path's direction, + is turned left      (rad)
//   u     turn rate on top of what the path's own curve needs       (rad/s)
//
// and the path's curvature k (0 on a line, 1/radius on an arc), small errors
// obey
//
//   d(e_y)/dt  = v * e_th
//   d(e_th)/dt = -v * k^2 * e_y + u
//
// which is linear: x' = A x + B u with x = [e_y, e_th], A = [0 v; -v k^2 0],
// B = [0; 1]. The operating point is "on the path, moving at v", not a place.
// LQR picks the gains K = [k_y, k_th] of u = -k_y e_y - k_th e_th that make
//
//   sum of ( q_y e_y^2 + q_th e_th^2 + r u^2 )
//
// as small as possible. The weights are set the usual way (Bryson's rule):
// q = 1 / (error we call large)^2, r = 1 / (turn rate we have)^2. The gains
// are found by iterating the discrete Riccati equation at the packet rate,
// once per path segment. On a line the continuous answer has a closed form,
//
//   k_y = sqrt(q_y / r)        k_th = sqrt(q_th / r + 2 v k_y)
//
// which the tests check the iteration against. Sideways error then behaves
// like a damped spring: e_y'' + k_th e_y' + v k_y e_y = 0.
//
// What LQR does not know, and what is done about it:
//   * The wheels have limits. Each wheel is kept between wheel_min (below
//     which this base's wheels do not turn reliably) and wheel_max. The
//     forward speed sits in the middle, and the turn rate is clipped to what
//     is left. The r weight is taken from that turn rate.
//   * The model is only good for small errors. The sideways error that goes
//     into the law is clipped, so that far from the path the robot heads for
//     it at max_approach_deg at most instead of turning broadside. Further
//     off than lost_m or lost_deg, it gives up and says so.
//   * It corrects only what it can measure. The position estimate drifts with
//     the wheels and the gyro, and nothing here looks at the room.
//
// A second controller can steer in LQR's place: model predictive control
// (control/path_mpc.hpp). It has the same model, the same weights and the
// same cost, but plans a few seconds ahead with the turn rate limit, a limit
// on how far the nose may swing off the path, and the path's coming bends
// written into the plan. Everything else in this class (the position
// estimate, the wheel limits, giving up when lost, coming to rest at the
// end) is the same for both, so the two can be compared on the same path.
//
// The turning lag. The plan above takes a turn rate as had the moment it is
// asked for. On the floor it is not: the turn rate follows what was asked
// about a quarter of a second late (fitted to six floor runs, 2026-12-26/27:
// a 0.18 s lag after 0.08 s in which nothing happens). A plan that does not
// know this turns back a quarter of a second late, and on the floor the nose
// went half a degree past its swing limit (15.5 degrees for 15, 8.3 for 8).
//
// turn_lag_s tells the plan. With it, MPC plans from where the robot will be
// once the turning already under way has played out, instead of from where it
// is now:
//
//     heading error  + turn_lag_s * (how fast it is turning now)
//                    - how far the path itself turns in that time
//     sideways error + speed * turn_lag_s * heading error
//
// and it looks up the path's bends that much further ahead. For a robot whose
// turn rate follows the command with a plain lag this is the same control
// problem exactly, so the plan and its solver are not changed at all: with
// "heading" read as "heading once the present turning has died away", the
// lagging robot obeys the model without a lag. The swing limit then holds
// for the heading the robot is going to reach, which is what keeps the real
// heading inside it. How fast it is turning is measured (the change of the
// gyro heading over the last packet), not guessed from what was sent.
//
// 0 (the default) is the plan as it was first driven on the robot. LQR does
// not use the number.
//
// A third controller is a small neural network trained to give the turn rate
// LQR or MPC would give (control/path_policy.hpp). It takes MPC's place in
// update() and is given what MPC is given. A network steers only if it was
// trained for this robot's speed and turn rate, the weights in use and (for
// a copy of MPC) the swing limit asked for: policy_fit() says, and a path is
// refused otherwise. A packet where the robot is outside what the network
// was trained on, or where its answer is not a number, is steered by the LQR
// law and counted.
//
// The network need not be a copy. One trained by driving a model of the
// robot ("teacher dpc": python/dpc, docs/dpc.md) takes the same place, under
// the same checks. It is given the errors as they are, never with the
// turning lag's look-ahead: the model it was trained through turns late, so
// allowing for that is part of what it learned. It can be given how fast the
// heading error is changing instead (control/path_policy.hpp).
//
// The output goes through DriveCorrector like any other velocity request.
// Pure: no I/O, no clock. Stops for safety are not decided here; whoever
// owns the port calls abort().

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "control/path_lqr.hpp"
#include "control/path_mpc.hpp"
#include "control/path_policy.hpp"

namespace tb::control {

// ---- The follower ----------------------------------------------------------------

enum class PathController : std::uint8_t {
    Lqr,   // turn rate = -k_y * sideways - k_th * heading, clipped
    Mpc,   // the first turn rate of a plan over the next seconds
    Network,   // a neural network trained to answer like one of the two above
};

// Whether the network that was loaded may steer with the settings as they are.
enum class PolicyFit : std::uint8_t {
    Ok,
    None,        // no network has been loaded
    Speed,       // trained for another speed
    TurnLimit,   // trained for another turn rate limit
    Weights,     // trained with other weights (y_tolerance, heading_tolerance)
    Horizon,     // (copy of MPC) trained on another look-ahead than MPC's here
    Swing,       // (not a copy of LQR) the swing limit is outside what it was trained on
};
const char* describe(PolicyFit fit) noexcept;

// What the controller was given on the last update() of a running path: for
// logs, and for asking a teacher what it would have answered there.
struct SteeringInput {
    bool valid = false;
    double e_y_m = 0.0;            // as the controller got them: with the turning
    double e_th_rad = 0.0;         //   lag's look-ahead, if that is in use
    double curvature_here = 0.0;   // of the piece of path the robot is on
    int steps = 0;                 // entries of `curvature`: MPC's horizon
    std::array<double, PathMpc::kMaxHorizon> curvature{};   // where it will be, step by step
};

struct PathConfig {
    // Each wheel stays in this range while following. The forward speed is
    // the middle of it; the turn rate uses the rest.
    double wheel_max_m_s = 0.05;
    double wheel_min_m_s = 0.025;

    // Bryson's rule: the errors that count as large.
    double y_tolerance_m = 0.05;
    double heading_tolerance_deg = 20.0;

    double max_approach_deg = 40.0;   // far from the path, head for it at most this steeply
    double lost_m = 0.40;             // further off than this: give up
    double lost_deg = 80.0;

    double step_s = 0.02;             // the packet period the gains are computed for
    double stop_lag_s = 0.10;         // the wheels roll on this long after zero is sent
    double rest_s = 0.30;             // wheels still for this long = at rest
    double rest_give_up_s = 2.0;

    double max_length_m = 2.0;        // of everything still ahead
    double max_offset_m = 0.20;       // how far beside the robot a path may start
    // An arc may use at most this share of the turn rate, so that there is
    // some left to correct with.
    double arc_share = 0.6;
    double max_arc_deg = 180.0;

    PathController controller = PathController::Lqr;
    MpcConfig mpc{};
    // How late the robot's turning is, for MPC's plan. 0 = not at all, the
    // plan as first driven. See "The turning lag" above.
    double turn_lag_s = 0.0;
};

struct PathInput {
    double dt_s = 0.0;          // time this packet covers
    double distance_m = 0.0;    // mean wheel travel, never reset
    double heading_deg = 0.0;   // gyro (or encoder) heading, never reset
    bool stationary = false;    // neither encoder moved in this packet
};

struct PathOutput {
    double v_m_s = 0.0;
    double w_rad_s = 0.0;
};

enum class PathEnd : std::uint8_t {
    Reached,   // came to rest at the end of the path
    Lost,      // too far from the path for the model to mean anything
    TimedOut,  // took far longer than it should
    Aborted,   // abort() was called
};

struct PathReport {
    PathEnd end = PathEnd::Reached;
    double length_m = 0.0;            // of the whole path
    double along_m = 0.0;             // how far along it the robot ended
    double cross_track_m = 0.0;       // sideways error at the end, + is left
    double heading_error_deg = 0.0;   // at the end
    double largest_cross_track_m = 0.0;  // biggest sideways error on the way (size)
    double x_m = 0.0;                 // where the robot thinks it ended, in the
    double y_m = 0.0;                 // frame it started in (x ahead, y left)
    double turned_deg = 0.0;
    double seconds = 0.0;
    int segments = 0;
    PathController controller = PathController::Lqr;
    double largest_swing_deg = 0.0;   // biggest heading error on the way (size)
    // Only with MPC:
    int mpc_plans = 0;             // packets steered by a plan
    int mpc_fallbacks = 0;         // packets where the solver did not finish; LQR steered
    int mpc_most_iterations = 0;   // the most any plan took
    // Only with a network:
    PolicyTeacher policy_teacher = PolicyTeacher::Lqr;   // what it is a copy of
    int policy_steps = 0;          // packets steered by the network
    int policy_fallbacks = 0;      // packets outside what it was trained on; LQR steered
};

class PathFollower {
public:
    explicit PathFollower(PathConfig config = {}) noexcept;

    enum class Add : std::uint8_t {
        Started,    // a new path begins here
        Extended,   // added to the end of the running path
        NotReady,   // needs one update() first
        BadAmount,  // not a length, radius, angle or offset this class drives
        TooLong,    // more than max_length_m would be ahead
        Full,       // no room for another segment
        Ending,     // the running path is already coming to rest
        NoPolicy,   // a network is to steer, and policy_fit() is not Ok
    };

    // A straight piece. The first one may start `offset_m` to the left of the
    // robot (negative: right), parallel to where it points. While a path is
    // running, a piece is added to its end and offset_m must be 0.
    Add add_line(double length_m, double offset_m = 0.0) noexcept;
    // An arc of the given radius, turning by `degrees` (+ is left).
    Add add_arc(double radius_m, double degrees) noexcept;

    // Change what LQR counts as a large error (see PathConfig). Smaller is
    // keener. Only between paths; false while one is being followed, or for
    // values that are not positive numbers.
    bool set_tolerances(double y_tolerance_m, double heading_tolerance_deg) noexcept;
    double y_tolerance_m() const noexcept { return config_.y_tolerance_m; }
    double heading_tolerance_deg() const noexcept { return config_.heading_tolerance_deg; }
    // The gains these give on a path of the given curvature.
    LqrGain gain_for(double curvature_per_m) const noexcept;

    // Which controller steers, and how far MPC lets the nose swing off the
    // path's direction (1 to 80 degrees). Only between paths, like the above.
    bool set_controller(PathController controller) noexcept;
    bool set_max_swing_deg(double degrees) noexcept;
    // How late the robot's turning is, for MPC's plan (0 to kMaxTurnLagS;
    // 0 = the plan takes a turn rate as had at once). Only between paths.
    static constexpr double kMaxTurnLagS = 0.6;
    bool set_turn_lag_s(double seconds) noexcept;
    double turn_lag_s() const noexcept { return config_.turn_lag_s; }
    // The network that steers when the controller is Network. Copied in. Only
    // between paths; false while one is being followed or if it is not loaded.
    bool set_policy(const PathPolicy& policy) noexcept;
    const PathPolicy& policy() const noexcept { return policy_; }
    // Whether the network held here may steer with the settings as they
    // are; and whether another one could, with that swing limit.
    PolicyFit policy_fit() const noexcept;
    PolicyFit policy_fit(const PathPolicy& policy, double max_swing_deg) const noexcept;
    bool policy_fell_back() const noexcept { return policy_fell_back_; }
    const SteeringInput& steering_input() const noexcept { return steering_; }
    PathController controller() const noexcept { return config_.controller; }
    double max_swing_deg() const noexcept { return mpc_.config().max_swing_deg; }
    // The plan MPC made in the last update(), and what making it took.
    const PathMpc& mpc() const noexcept { return mpc_; }
    int mpc_iterations() const noexcept { return mpc_iterations_; }
    bool mpc_fell_back() const noexcept { return mpc_fell_back_; }

    // Stop planning now. The caller is expected to be sending zero already.
    void abort() noexcept;

    // Once per packet, whether a path is running or not.
    PathOutput update(const PathInput& input) noexcept;

    // The report of a path that has ended, handed out once.
    std::optional<PathReport> take_report() noexcept;

    bool active() const noexcept { return phase_ != Phase::Idle; }
    bool settling() const noexcept { return phase_ == Phase::Settling; }

    // For status lines and logs.
    double cross_track_m() const noexcept { return e_y_; }
    double heading_error_deg() const noexcept;
    double along_m() const noexcept { return along_; }
    double to_go_m() const noexcept { return active() ? total_length_ - along_ : 0.0; }
    double length_m() const noexcept { return total_length_; }
    double x_m() const noexcept { return x_; }
    double y_m() const noexcept { return y_; }
    LqrGain gain() const noexcept { return gain_; }
    bool turn_rate_limited() const noexcept { return limited_; }

    // What the limits come to.
    double speed_m_s() const noexcept { return speed_; }
    double turn_rate_limit_rad_s() const noexcept { return w_limit_; }
    double smallest_radius_m() const noexcept;

    static constexpr std::size_t kMaxSegments = 8;

private:
    enum class Phase : std::uint8_t { Idle, Running, Settling };

    struct Segment {
        double x0 = 0.0;       // start, in the path frame
        double y0 = 0.0;
        double th0 = 0.0;      // direction at the start, rad
        double length = 0.0;   // m
        double curvature = 0.0;  // 1/m, + bends left
        double s0 = 0.0;       // path length before this segment
    };

    Add add(double length_m, double curvature, double offset_m) noexcept;
    void project() noexcept;
    double curvature_at(double along_m) const noexcept;
    double path_turn_rad(double from_m, double to_m) const noexcept;
    void finish(PathEnd end) noexcept;
    void set_weights() noexcept;

    PathConfig config_;
    double speed_ = 0.0;
    double w_limit_ = 0.0;
    LqrWeights weights_{};

    Phase phase_ = Phase::Idle;
    PathInput last_{};
    bool have_input_ = false;
    std::optional<PathEnd> forced_end_;
    std::optional<PathReport> report_;

    std::array<Segment, kMaxSegments> segments_{};
    std::size_t count_ = 0;
    int added_ = 0;                         // pieces given to this path so far
    std::size_t current_ = 0;
    std::size_t gain_for_ = kMaxSegments;   // segment the gain was computed for
    double total_length_ = 0.0;

    // The robot in the path frame: where it stood and pointed when the path began.
    double start_heading_deg_ = 0.0;
    double x_ = 0.0;
    double y_ = 0.0;
    double th_ = 0.0;          // rad

    double along_ = 0.0;       // path length behind the robot
    double e_y_ = 0.0;
    double e_th_ = 0.0;        // rad
    double largest_e_y_ = 0.0;
    double largest_e_th_ = 0.0;
    // How fast the heading is changing (rad/s), from its change over the last
    // kRatePackets packets, newest first.
    static constexpr std::size_t kRatePackets = 3;
    double turn_rate_ = 0.0;
    std::array<double, kRatePackets> past_th_{};
    std::array<double, kRatePackets> past_dt_{};   // 0 = not filled yet
    LqrGain gain_{};
    bool limited_ = false;

    PathMpc mpc_;
    int mpc_iterations_ = 0;
    bool mpc_fell_back_ = false;
    int mpc_plans_ = 0;
    int mpc_fallbacks_ = 0;
    int mpc_most_iterations_ = 0;

    PathPolicy policy_;
    bool policy_fell_back_ = false;
    int policy_steps_ = 0;
    int policy_fallbacks_ = 0;
    SteeringInput steering_{};

    double elapsed_ = 0.0;
    double time_limit_ = 0.0;
    double rest_time_ = 0.0;
    double settle_time_ = 0.0;
};

}  // namespace tb::control

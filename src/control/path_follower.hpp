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
// The output goes through DriveCorrector like any other velocity request.
// Pure: no I/O, no clock. Stops for safety are not decided here; whoever
// owns the port calls abort().

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace tb::control {

// ---- The LQR gain for the model above --------------------------------------------

struct LqrWeights {
    double q_y = 0.0;    // per m^2
    double q_th = 0.0;   // per rad^2
    double r = 1.0;      // per (rad/s)^2
};

struct LqrGain {
    double k_y = 0.0;    // (rad/s) per m
    double k_th = 0.0;   // (rad/s) per rad
    int iterations = 0;
    bool converged = false;
};

// Discrete-time LQR for one control step of dt_s: the model is sampled, and
// the Riccati equation iterated until it stops changing.
LqrGain solve_path_lqr(double v_m_s, double curvature_per_m, double dt_s,
                       const LqrWeights& weights) noexcept;

// The continuous-time answer, in closed form. Used to check the iteration.
LqrGain path_lqr_closed_form(double v_m_s, double curvature_per_m,
                             const LqrWeights& weights) noexcept;

// ---- The follower ----------------------------------------------------------------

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
    LqrGain gain_{};
    bool limited_ = false;

    double elapsed_ = 0.0;
    double time_limit_ = 0.0;
    double rest_time_ = 0.0;
    double settle_time_ = 0.0;
};

}  // namespace tb::control

// motion_executor.hpp
//
// Turns "go forward 20 cm" and "turn left 10 degrees" into the body velocity
// to ask for on every packet, and knows when the move is finished.
//
// Why it exists. The first floor drive (2026-12-24) was a string of separate
// timed moves, and showed three faults:
//   * each 20 cm step crept 0.4-1.2 degrees to the left, about 6 degrees over
//     the whole drive;
//   * a turn asked for as 10 degrees came out at about 9;
//   * a turn smaller than about 8 degrees did nothing, because the speed
//     ramp for so short a move never got above the speed at which the wheels
//     start to turn.
//
// What it does about them:
//   * It keeps ONE heading setpoint for as long as the program runs. A turn
//     adds its angle to the setpoint; a straight holds the setpoint. So what
//     one move leaves over, the next one takes out, and errors do not pile up.
//   * Heading comes from the gyro (control/odometry.hpp), not from the
//     encoders, so wheel differences and tyre scrub are seen and corrected.
//     With no gyro it falls back to the encoders and behaves as before.
//   * Speed is planned from what is left to do, not from the clock: full
//     speed, then slower as the target nears, never below a creep speed that
//     the wheels can really hold. A move of any size therefore moves.
//   * The wheels keep rolling for a moment after zero is commanded. It stops
//     that much early, and learns how much from each finished move.
//   * After a turn has come to rest, an error above the tolerance gets up to
//     two small touch-up moves.
//
// The output goes through DriveCorrector like any other velocity request.
// Pure: no I/O, no clock. Stops for safety are not decided here; whoever
// owns the port calls abort().

#pragma once

#include <cstdint>
#include <optional>

namespace tb::control {

struct MotionConfig {
    double cruise_m_s = 0.05;    // wheel speed, straight and turning
    double accel_m_s2 = 0.10;    // speed-up, and the planned slow-down
    double creep_m_s = 0.025;    // never plan slower than this while moving
                                 // (must stay above SpeedCorrector's min target)

    // Heading hold on straights: turn rate = kp * heading error, and it may
    // change a wheel's speed by at most `heading_authority` of the forward speed.
    double heading_kp = 2.0;            // (rad/s) per rad
    double heading_authority = 0.5;

    // First guess of how long the wheels keep rolling after zero is sent.
    double stop_lag_s = 0.10;
    double stop_lag_max_s = 0.40;
    double stop_lag_learn = 0.5;        // share of each move's error taken up

    double distance_tolerance_m = 0.005;  // short by more than this: touch up
    double angle_tolerance_deg = 0.7;
    int max_touch_ups = 2;

    double settle_s = 0.30;       // wheels still for this long = at rest
    double settle_give_up_s = 2.0;

    // A heading error larger than this at the start of a move is not ours to
    // correct (someone moved the robot): start from where it points now.
    double carry_limit_deg = 3.0;

    // A turn ends as failed if the encoders say it went this far past the
    // request: |turned| > ratio * |asked| + margin. Catches a dead gyro.
    double turn_overrun_ratio = 1.5;
    double turn_overrun_margin_deg = 5.0;

    // A forward move never has more than this left to go (extensions included).
    double max_ahead_m = 0.30;

    // Use the gyro when it is calibrated. Off for a robot propped up with
    // its wheels in the air, where the body does not turn.
    bool prefer_gyro = true;
};

// What the robot is doing right now, fed in on every packet.
struct MotionInput {
    double dt_s = 0.0;                  // time this packet covers
    double distance_m = 0.0;            // mean wheel travel, never reset
    double v_m_s = 0.0;                 // forward speed from the encoders
    double encoder_heading_deg = 0.0;   // (right - left) / wheel base, never reset
    double gyro_heading_deg = 0.0;      // never reset
    bool gyro_ok = false;               // gyro present and its offset measured
    bool stationary = false;            // neither encoder moved in this packet
};

struct MotionOutput {
    double v_m_s = 0.0;
    double w_rad_s = 0.0;
};

// Manual and Path are not moves of this class: they are the drive program
// saying that a person is steering (control/manual_drive.hpp) or that a path
// is being followed (control/path_follower.hpp). They are listed here so that
// one number says what the robot is doing, in status lines and recordings.
enum class MoveKind : std::uint8_t { None, Forward, Turn, Manual, Path };
enum class MovePhase : std::uint8_t { Idle, Running, Settling };
enum class MoveEnd : std::uint8_t {
    Reached,   // came to rest at the target
    TimedOut,  // took far longer than it should
    Overran,   // the encoders say a turn went well past what was asked
    Aborted,   // abort() was called
};
enum class HeadingSource : std::uint8_t { Encoders, Gyro };

struct MoveReport {
    MoveKind kind = MoveKind::None;
    MoveEnd end = MoveEnd::Reached;
    double requested = 0.0;          // metres, or degrees (+ is left)
    double achieved = 0.0;           // metres by the encoders, degrees by `source`
    double heading_error_deg = 0.0;  // setpoint minus heading at the end
    double encoder_turn_deg = 0.0;   // what the encoders say the body turned
    double seconds = 0.0;            // from the first command to rest
    int touch_ups = 0;
    HeadingSource source = HeadingSource::Encoders;
    bool reanchored = false;         // the setpoint was reset at the start
};

class MotionExecutor {
public:
    explicit MotionExecutor(MotionConfig config = {}) noexcept
        : config_(config), lag_forward_(config.stop_lag_s), lag_turn_(config.stop_lag_s) {}

    enum class Start { Started, Extended, Busy, NotReady, BadAmount };

    // Start a move. Forward while a forward move is still running adds to it
    // instead (the robot does not stop in between). Anything else while busy
    // is refused. Needs one update() first.
    Start start_forward(double metres) noexcept;
    Start start_turn(double degrees) noexcept;

    // Stop planning now. The caller is expected to be sending zero already.
    void abort() noexcept;

    // The robot has been driven by something else (steered by hand): the
    // heading setpoint no longer means anything. Take it from where the
    // robot points when it is next at rest, or when the next move starts.
    void reanchor() noexcept { reanchor_at_rest_ = true; }

    // Once per packet, whether a move is running or not.
    MotionOutput update(const MotionInput& input) noexcept;

    // The report of a move that has ended, handed out once.
    std::optional<MoveReport> take_report() noexcept;

    bool busy() const noexcept { return phase_ != MovePhase::Idle; }
    MoveKind kind() const noexcept { return kind_; }
    MovePhase phase() const noexcept { return phase_; }
    HeadingSource source() const noexcept { return source_; }

    // For status lines.
    double heading_deg() const noexcept { return last_heading_; }
    double setpoint_deg() const noexcept { return setpoint_; }
    double heading_error_deg() const noexcept { return setpoint_ - last_heading_; }
    double to_go() const noexcept;  // metres or degrees left in the running move, else 0
    double stop_lag_forward_s() const noexcept { return lag_forward_; }
    double stop_lag_turn_s() const noexcept { return lag_turn_; }

private:
    double heading_of(const MotionInput& in) const noexcept {
        return source_ == HeadingSource::Gyro ? in.gyro_heading_deg : in.encoder_heading_deg;
    }
    void choose_source() noexcept;
    bool carry_or_reanchor() noexcept;
    void begin(MoveKind kind, double requested, bool reanchored) noexcept;
    void settle(std::optional<MoveEnd> forced) noexcept;
    void at_rest() noexcept;
    void finish(MoveEnd end) noexcept;
    double planned_speed(double remaining_m, double dt_s) noexcept;

    MotionConfig config_;
    MotionInput last_{};
    bool have_input_ = false;

    HeadingSource source_ = HeadingSource::Encoders;
    double setpoint_ = 0.0;       // degrees, in the frame of source_
    double last_heading_ = 0.0;
    double rate_deg_s_ = 0.0;     // filtered
    bool reanchor_at_rest_ = false;

    MoveKind kind_ = MoveKind::None;
    MovePhase phase_ = MovePhase::Idle;
    std::optional<MoveEnd> forced_end_;
    std::optional<MoveReport> report_;

    double requested_ = 0.0;
    double start_distance_ = 0.0;
    double target_distance_ = 0.0;
    double start_heading_ = 0.0;
    double start_encoder_heading_ = 0.0;
    double direction_ = 1.0;      // turn: +1 left, -1 right (of the current leg)
    double plan_ = 0.0;           // wheel speed being asked for
    double elapsed_ = 0.0;
    double time_limit_ = 0.0;
    double rest_time_ = 0.0;
    double settle_time_ = 0.0;
    double cut_speed_ = 0.0;      // speed (m/s or deg/s) when zero was commanded
    int touch_ups_ = 0;
    bool reanchored_ = false;

    double lag_forward_;
    double lag_turn_;
};

}  // namespace tb::control

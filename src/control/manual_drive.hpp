// manual_drive.hpp
//
// Steering by hand: turns a stream of "go this fast, turn this fast" requests
// from a person into the body velocity to ask for on every packet.
//
// MotionExecutor carries out moves that end by themselves ("forward 20 cm").
// This is the other way to drive: the robot does what is asked for as long
// as it keeps being asked, and stops when the asking stops. It exists so a
// person can steer with the keyboard while the camera and the commands are
// recorded for training.
//
// What it does:
//   * A request is good for a short time only (request_timeout_s). The
//     sender repeats it while a key is held. If the repeats stop (keys let
//     go without a goodbye, browser closed, Wi-Fi gone) the output is zero
//     at once.
//   * Forward only. Nothing on the robot looks backwards.
//   * Each wheel stays within wheel_limit_m_s. A request that needs more is
//     scaled down as a whole, so the curve it describes keeps its shape.
//   * Each wheel's speed changes at a limited rate, so the output is smooth
//     even though keys are on or off. That smooth value is what gets
//     recorded as the person's command (the training label). A wheel
//     starting from rest begins at the creep speed, the slowest it can
//     really hold, as the moves do: otherwise a short tap on a key would be
//     over before the wheels had begun to turn.
//   * Driving straight (no turn asked for), it holds the heading with the
//     gyro, like MotionExecutor does on a straight. Without that the robot
//     creeps to one side by a few degrees per metre. The heading to hold is
//     taken only after the turning has died down, and the correction is kept
//     apart from the label.
//
// Stops for safety are not decided here; whoever owns the port calls stop().
// Pure: no I/O, no clock.

#pragma once

#include <cstdint>
#include <optional>

namespace tb::control {

struct ManualConfig {
    double wheel_limit_m_s = 0.05;    // each wheel, either direction
    double accel_m_s2 = 0.10;         // how fast a wheel may speed up
    double decel_m_s2 = 0.25;         // ... and slow down
    // A wheel asked to run at this speed or more starts here, not at zero.
    // Same value and reason as MotionConfig::creep_m_s.
    double creep_m_s = 0.025;
    double request_timeout_s = 0.30;  // a request older than this is dropped

    // Heading hold while driving straight. Same meaning and values as
    // MotionConfig::heading_kp and heading_authority.
    double heading_kp = 2.0;            // (rad/s) per rad
    double heading_authority = 0.5;
    // Setting off straight from rest, the heading to hold is the one the
    // robot stood at. After a turn it is taken once no turn has been asked
    // for this long and the body has nearly stopped turning (the wheels
    // coast for a moment), or after hold_give_up_s whatever the turn rate.
    double hold_delay_s = 0.30;
    double hold_rate_deg_s = 1.0;
    double hold_give_up_s = 1.0;

    // With zero asked for: wheels still for this long = finished.
    double rest_s = 0.30;
    double rest_give_up_s = 2.0;
};

struct ManualInput {
    double dt_s = 0.0;          // time this packet covers
    double heading_deg = 0.0;   // gyro heading, never reset
    bool heading_ok = false;    // gyro present and its offset measured
    bool stationary = false;    // neither encoder moved in this packet
};

struct ManualOutput {
    // What to hand to DriveCorrector this packet.
    double v_m_s = 0.0;
    double w_rad_s = 0.0;
    // The person's command after limits and ramps, without the heading
    // correction. This is the label for training.
    double v_label_m_s = 0.0;
    double w_label_rad_s = 0.0;
};

enum class ManualEnd : std::uint8_t {
    Finished,  // zero was asked for and the robot came to rest
    TimedOut,  // the requests stopped coming while it was moving
};

class ManualDrive {
public:
    explicit ManualDrive(ManualConfig config = {}) noexcept : config_(config) {}

    enum class Request : std::uint8_t {
        Accepted,
        Limited,     // accepted, but scaled down to the wheel limit
        NoReverse,   // refused: backwards was asked for
        BadNumber,   // refused: not a number
    };

    // A new request: forward speed and turn rate (+ is left). Replaces the
    // one before. A refused request changes nothing, so the one before it
    // runs out by itself.
    Request request(double v_m_s, double w_rad_s) noexcept;

    // Zero at once, and forget the request. For safety stops.
    void stop() noexcept;

    // Once per packet while active(). Returns zero when not active.
    ManualOutput update(const ManualInput& input) noexcept;

    // How a session ended by itself, handed out once. stop() gives none.
    std::optional<ManualEnd> take_end() noexcept;

    // True from the first non-zero request until the session has ended.
    bool active() const noexcept { return active_; }
    // Forward motion is being asked for or is still being ramped down.
    bool going_forward() const noexcept { return requested_v_ > 0.0 || left_ + right_ > 0.0; }
    bool holding_heading() const noexcept { return holding_; }
    double heading_error_deg() const noexcept { return holding_ ? hold_heading_ - last_heading_ : 0.0; }
    double requested_v_m_s() const noexcept { return requested_v_; }
    double requested_w_rad_s() const noexcept { return requested_w_; }
    double seconds() const noexcept { return elapsed_; }

private:
    void end(std::optional<ManualEnd> how) noexcept;

    ManualConfig config_;
    bool active_ = false;
    std::optional<ManualEnd> end_;

    double requested_v_ = 0.0;
    double requested_w_ = 0.0;
    double age_ = 0.0;          // of the request
    double left_ = 0.0;         // ramped wheel speeds
    double right_ = 0.0;
    double elapsed_ = 0.0;

    bool have_heading_ = false;
    double last_heading_ = 0.0;
    double rate_deg_s_ = 0.0;   // filtered
    double straight_time_ = 0.0;
    bool turned_ = false;       // a turn was asked for since the heading was last taken
    bool first_update_ = false;
    bool holding_ = false;
    double hold_heading_ = 0.0;

    double rest_time_ = 0.0;
    double zero_time_ = 0.0;
};

}  // namespace tb::control

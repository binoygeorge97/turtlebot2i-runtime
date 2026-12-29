// topics.hpp
//
// The data the robot publishes in shared memory for other processes to look
// at (see shm_topic.hpp). One struct per topic:
//
//   /tb_base     BaseSample    drive program, once per control tick (50 Hz)
//   /tb_base_log BaseSample    the same samples, the last kBaseHistory of them
//                              kept (shm_history.hpp), for the drive recorder
//   /tb_depth    DepthFrame    Astra watcher, every depth frame (30 Hz)
//   /tb_colour   ColourFrame   Astra watcher, every colour frame (30 Hz)
//
// All of them are plain data with a fixed layout. If a layout changes, bump
// that struct's kVersion: readers built against the old layout then refuse to
// attach instead of misreading the data.
//
// C++17 and no project includes, so the Astra watcher can use it.

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace tb::telemetry {

// ---- /tb_base ------------------------------------------------------------------

struct BaseSample {
    static constexpr std::uint32_t kVersion = 2;

    std::int64_t stamp_ns = 0;   // CLOCK_MONOTONIC when the control tick ran
    std::uint64_t tick = 0;      // control ticks since the drive program started

    // Where the robot is, by dead reckoning from the encoders and the gyro.
    // The frame is fixed to the floor where the drive program started:
    // x forward, y left, heading counter-clockwise from x. It drifts.
    double x_m = 0.0;
    double y_m = 0.0;
    double heading_rad = 0.0;

    double v_measured_m_s = 0.0;    // from the encoders
    double w_measured_rad_s = 0.0;
    double v_target_m_s = 0.0;      // what the control tick wanted. Steered by hand
    double w_target_rad_s = 0.0;    // (move_kind 3): the person's command after limits
                                    // and ramps, without the heading correction
    double distance_m = 0.0;        // mean wheel travel since start
    double gyro_bias_deg_s = 0.0;

    std::uint16_t faults_active = 0;   // control::FaultBits
    std::uint16_t faults_latched = 0;
    std::uint8_t link_ok = 0;          // base is sending packets
    std::uint8_t gyro_calibrated = 0;
    std::uint8_t speed_feedback_ok = 0;
    std::uint8_t command_stale = 0;

    std::uint8_t bumper = 0;           // kobuki::bumper bits
    std::uint8_t cliff = 0;            // kobuki::cliff bits
    std::uint8_t wheel_drop = 0;       // kobuki::wheel_drop bits
    std::uint8_t charger = 0;          // kobuki::charger value
    std::uint8_t battery_decivolts = 0;
    std::uint8_t buttons = 0;
    std::uint8_t over_current = 0;

    // What the drive program is doing (control::DriveStatus). Only meaningful
    // when has_drive is set; a program that just publishes BaseState leaves
    // all of this zero.
    std::uint8_t has_drive = 0;
    std::uint8_t move_kind = 0;        // 0 none, 1 forward, 2 turn, 3 steered by hand
    std::uint8_t move_phase = 0;       // 0 idle, 1 running, 2 settling
    std::uint8_t heading_from_gyro = 0;
    std::uint8_t locked = 0;           // stop file present, or not released
    std::uint8_t faulted = 0;          // stopped by a safety check, waiting for a clear
    std::uint8_t watcher_used = 0;     // forward moves depend on the obstacle watcher
    std::uint8_t watcher_fresh = 0;    // heard from it within 300 ms
    std::uint8_t watcher_clear = 0;
    std::uint8_t watcher_has_sides = 0;
    std::uint8_t simulated = 0;        // 1 = a pretend base (a simulator), not the real robot.
                                       // Was a spare byte, so the layout is unchanged
    std::uint16_t nearest_mm = 0;      // as the drive program last heard them; 0 = nothing seen
    std::uint16_t left_mm = 0;
    std::uint16_t right_mm = 0;
    std::uint32_t move_id = 0;         // counts accepted moves
    double heading_setpoint_rad = 0.0; // where the robot should point, same frame as heading_rad
    double heading_error_deg = 0.0;    // setpoint minus heading
    double to_go = 0.0;                // metres (forward) or degrees (turn) left
    double motion_used_s = 0.0;        // of motion_budget_s
    double motion_budget_s = 0.0;
};

// How many samples /tb_base_log keeps: 20 seconds at 50 Hz, 180 kB.
inline constexpr std::size_t kBaseHistory = 1024;

// ---- /tb_depth and /tb_colour ----------------------------------------------------

inline constexpr int kCameraWidth = 640;
inline constexpr int kCameraHeight = 480;

struct DepthFrame {
    static constexpr std::uint32_t kVersion = 1;

    std::int64_t stamp_ns = 0;   // CLOCK_MONOTONIC when the frame was published
    std::uint32_t frame = 0;     // counts up by one per published frame
    std::uint16_t width = 0;
    std::uint16_t height = 0;
    float focal_px = 0.0F;       // pinhole focal length; the optical centre is the image centre

    // The floor as the watcher measured it at start-up, in camera coordinates
    // (x right, y up, z forward, metres):  y = a*z + b*x + c.
    // It tells a reader the camera's height, tilt and roll.
    std::uint8_t floor_valid = 0;
    std::uint8_t watcher_valid = 0;    // the three fields below are filled in
    std::uint8_t watcher_clear = 0;    // the strip ahead is clear
    std::uint8_t watcher_reason = 0;   // why not (the watcher's reason codes)
    float floor_a = 0.0F;
    float floor_b = 0.0F;
    float floor_c = 0.0F;
    std::uint16_t nearest_mm = 0;      // nearest thing in the strip ahead, 0 = none
    std::uint16_t left_mm = 0;         // room to the left / right of the strip, 0 = unknown
    std::uint16_t right_mm = 0;
    std::uint16_t reserved = 0;

    std::uint16_t mm[kCameraWidth * kCameraHeight];   // row-major, 0 = no reading
};

struct ColourFrame {
    static constexpr std::uint32_t kVersion = 1;

    std::int64_t stamp_ns = 0;
    std::uint32_t frame = 0;
    std::uint16_t width = 0;
    std::uint16_t height = 0;
    std::uint8_t rgb[kCameraWidth * kCameraHeight * 3];   // row-major, R G B
};

// ---- Names -------------------------------------------------------------------------

// Topic names are "/<prefix>_<topic>". The robot uses the prefix "tb"; tests
// and simulators can pick another so they never collide with the real thing.
struct TopicName {
    char text[64];
    TopicName(const char* prefix, const char* topic) {
        std::snprintf(text, sizeof(text), "/%s_%s", prefix, topic);
    }
    const char* c_str() const { return text; }
};

}  // namespace tb::telemetry

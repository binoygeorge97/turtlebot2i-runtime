// base_publisher.hpp
//
// What the drive program calls, once per control tick, to let other processes
// see the robot:
//
//   tb::telemetry::BasePublisher telemetry;
//   telemetry.open();                 // once, before the control loop starts
//   ...
//   telemetry.publish(base_state);              // every tick
//   telemetry.publish(base_state, drive_status);   // or this, with what it is doing
//
// publish() is safe on the real-time thread: it works out the robot's
// position (PoseIntegrator) and copies the sample (about 200 bytes) into
// shared memory twice: once as "the newest" for the viewer (/tb_base), once
// into a short history for the recorder (/tb_base_log), which must see every
// tick. No system call, no lock, no allocation. If open() failed it does
// nothing.

#pragma once

#include <climits>
#include <cstdlib>
#include <cstring>

#include "control/drive_status.hpp"
#include "control/messages.hpp"
#include "telemetry/pose_integrator.hpp"
#include "telemetry/shm_history.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"

namespace tb::telemetry {

// True if `port_path` is a pseudo terminal: what a pretend base such as
// fake_kobuki gives the drive program in place of the real robot's serial
// port. The drive program uses this to mark what it publishes as simulated,
// so that nobody watching mistakes a simulation for the robot.
inline bool is_pseudo_terminal(const char* port_path) noexcept {
    if (port_path == nullptr || port_path[0] == '\0') return false;
    char resolved[PATH_MAX];
    const char* path = ::realpath(port_path, resolved) != nullptr ? resolved : port_path;
    return std::strncmp(path, "/dev/pts/", 9) == 0;
}

// The part with no I/O, so tests can check it.
inline BaseSample to_sample(const control::BaseState& state, const PoseIntegrator& pose) noexcept {
    BaseSample s;
    s.stamp_ns = state.stamp_ns;
    s.tick = state.tick;
    s.x_m = pose.x_m();
    s.y_m = pose.y_m();
    s.heading_rad = pose.heading_rad();
    s.v_measured_m_s = state.v_measured_m_s;
    s.w_measured_rad_s = state.w_measured_rad_s;
    s.v_target_m_s = state.v_out_m_s;
    s.w_target_rad_s = state.w_out_rad_s;
    s.distance_m = state.distance_m;
    s.gyro_bias_deg_s = state.gyro_bias_deg_s;
    s.faults_active = state.faults_active;
    s.faults_latched = state.faults_latched;
    s.link_ok = state.link_ok ? 1 : 0;
    s.gyro_calibrated = state.gyro_calibrated ? 1 : 0;
    s.speed_feedback_ok = state.speed_feedback_ok ? 1 : 0;
    s.command_stale = state.command_stale ? 1 : 0;
    s.bumper = state.sensors.bumper;
    s.cliff = state.sensors.cliff;
    s.wheel_drop = state.sensors.wheel_drop;
    s.charger = state.sensors.charger;
    s.battery_decivolts = state.sensors.battery_decivolts;
    s.buttons = state.sensors.buttons;
    s.over_current = state.sensors.over_current;
    return s;
}

// Adds what the drive program is doing.
inline void add_drive_status(BaseSample& s, const control::DriveStatus& status) noexcept {
    constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
    s.has_drive = 1;
    s.move_kind = static_cast<std::uint8_t>(status.kind);
    s.move_phase = static_cast<std::uint8_t>(status.phase);
    s.heading_from_gyro = status.heading_source == control::HeadingSource::Gyro ? 1 : 0;
    s.locked = status.locked ? 1 : 0;
    s.faulted = status.faulted ? 1 : 0;
    s.watcher_used = status.watcher_used ? 1 : 0;
    s.watcher_fresh = status.watcher_fresh ? 1 : 0;
    s.watcher_clear = status.watcher_clear ? 1 : 0;
    s.watcher_has_sides = status.watcher_has_sides ? 1 : 0;
    s.nearest_mm = status.nearest_mm;
    s.left_mm = status.left_mm;
    s.right_mm = status.right_mm;
    s.move_id = status.move_id;
    // "Where it should point" is "where it points" plus the error. Written
    // this way it lands in the pose's own frame whichever sensor the drive
    // program is steering by.
    s.heading_setpoint_rad = s.heading_rad + status.heading_error_deg * kRadPerDeg;
    s.heading_error_deg = status.heading_error_deg;
    s.to_go = status.to_go;
    s.motion_used_s = status.motion_used_s;
    s.motion_budget_s = status.motion_budget_s;
}

class BasePublisher {
public:
    bool open(const char* prefix = "tb") noexcept {
        const bool newest_ok = writer_.open(TopicName(prefix, "base").c_str());
        const bool history_ok = history_.open(TopicName(prefix, "base_log").c_str());
        return newest_ok && history_ok;
    }

    // Call once, before publishing, if the base is a pretend one.
    void set_simulated(bool simulated) noexcept { simulated_ = simulated; }

    void publish(const control::BaseState& state) noexcept {
        advance(state);
        BaseSample sample = to_sample(state, pose_);
        sample.simulated = simulated_ ? 1 : 0;
        writer_.store(sample);
        history_.push(sample);
    }

    void publish(const control::BaseState& state, const control::DriveStatus& status) noexcept {
        advance(state);
        BaseSample sample = to_sample(state, pose_);
        add_drive_status(sample, status);
        sample.simulated = simulated_ ? 1 : 0;
        writer_.store(sample);
        history_.push(sample);
    }

    const PoseIntegrator& pose() const noexcept { return pose_; }

private:
    void advance(const control::BaseState& state) noexcept {
        PoseIntegrator::Input in;
        in.stamp_ns = state.stamp_ns;
        in.distance_m = state.distance_m;
        in.gyro_calibrated = state.gyro_calibrated;
        in.gyro_heading_deg = state.heading_deg;
        in.w_encoders_rad_s = state.w_measured_rad_s;
        pose_.update(in);
    }

    ShmWriter<BaseSample> writer_;
    ShmHistoryWriter<BaseSample, kBaseHistory> history_;
    PoseIntegrator pose_;
    bool simulated_ = false;
};

}  // namespace tb::telemetry

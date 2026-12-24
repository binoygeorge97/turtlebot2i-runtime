// base_publisher.hpp
//
// What the drive program calls, once per control tick, to let other processes
// see the robot:
//
//   tb::telemetry::BasePublisher telemetry;
//   telemetry.open();                 // once, before the control loop starts
//   ...
//   telemetry.publish(base_state);    // every tick
//
// publish() is safe on the real-time thread: it works out the robot's
// position (PoseIntegrator) and copies about 100 bytes into shared memory.
// No system call, no lock, no allocation. If open() failed it does nothing.

#pragma once

#include "control/messages.hpp"
#include "telemetry/pose_integrator.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"

namespace tb::telemetry {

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

class BasePublisher {
public:
    bool open(const char* prefix = "tb") noexcept {
        return writer_.open(TopicName(prefix, "base").c_str());
    }

    void publish(const control::BaseState& state) noexcept {
        PoseIntegrator::Input in;
        in.stamp_ns = state.stamp_ns;
        in.distance_m = state.distance_m;
        in.gyro_calibrated = state.gyro_calibrated;
        in.gyro_heading_deg = state.heading_deg;
        in.w_encoders_rad_s = state.w_measured_rad_s;
        pose_.update(in);
        writer_.store(to_sample(state, pose_));
    }

    const PoseIntegrator& pose() const noexcept { return pose_; }

private:
    ShmWriter<BaseSample> writer_;
    PoseIntegrator pose_;
};

}  // namespace tb::telemetry

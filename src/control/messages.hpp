// messages.hpp
//
// The plain-data structs that threads hand each other through mailboxes and
// seqlocks. Keeping them in one file makes the data flow easy to see:
//
//   teleop / planner --MotionCommand--> control thread
//   control thread   --BaseState-----> anyone who wants to look
//
// All of them are trivially copyable on purpose: they are copied by value
// through lock-free buffers, never shared by pointer.

#pragma once

#include <cstddef>
#include <cstdint>

#include "core/clock.hpp"
#include "drivers/kobuki/protocol.hpp"

namespace tb::control {

// What someone *wants* the base to do. The control thread decides what it
// actually does (limits, safety, stale-command handling).
struct MotionCommand {
    double v_m_s = 0.0;        // forward speed, + is forward
    double w_rad_s = 0.0;      // turn rate, + is counter-clockwise (left)
    core::TimeNs stamp_ns = 0; // when the command was issued; 0 = never
};

// Fault flags. A fault is "active" while its cause is present and "latched"
// until an operator clears it.
enum FaultBits : std::uint16_t {
    kFaultNone = 0,
    kFaultBumper = 1U << 0,
    kFaultCliff = 1U << 1,
    kFaultWheelDrop = 1U << 2,
    kFaultOverCurrent = 1U << 3,
    kFaultControlOverrun = 1U << 4,
    kFaultWheelStall = 1U << 5,   // asked for speed, a wheel (or its encoder) is not turning
    kFaultOverspeed = 1U << 6,    // a wheel is going much faster than asked
};

// Human-readable list like "BUMPER CLIFF", for status lines and logs.
// Writes into `buffer` and returns it.
const char* describe_faults(std::uint16_t faults, char* buffer, std::size_t size);

// A snapshot of the base after each control tick.
struct BaseState {
    core::TimeNs stamp_ns = 0;          // when this tick ran
    std::uint64_t tick = 0;             // control ticks since start
    bool link_ok = true;                // false if the base stopped talking

    kobuki::BasicSensorData sensors{};  // raw sensor block from the base
    kobuki::Inertial inertial{};

    std::uint16_t faults_active = 0;    // FaultBits present right now
    std::uint16_t faults_latched = 0;   // FaultBits waiting for a clear

    bool command_stale = false;         // operator command too old, ramping to 0
    double v_out_m_s = 0.0;             // the velocity we want this tick (after limits)
    double w_out_rad_s = 0.0;
    double v_wire_m_s = 0.0;            // what we send to get it (speed correction added)
    double w_wire_rad_s = 0.0;
    kobuki::BaseControl wire_command{}; // ...and the bytes it became

    bool speed_feedback_ok = false;     // encoders usable, correction is closed loop
    double v_measured_m_s = 0.0;        // from the encoders
    double w_measured_rad_s = 0.0;
    double distance_m = 0.0;            // mean wheel travel since start

    bool gyro_calibrated = false;       // gyro offset has been measured at rest
    double gyro_bias_deg_s = 0.0;
    double heading_deg = 0.0;           // our own heading, offset removed, + is left
};

}  // namespace tb::control

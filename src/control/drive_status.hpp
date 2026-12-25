// drive_status.hpp
//
// What the long-running drive program (tools/kobuki_drive.cpp) knows beyond
// control::BaseState, filled once per packet. Plain data, for status lines
// and for anything that wants to show what the robot is doing.

#pragma once

#include <cstdint>

#include "control/motion_executor.hpp"

namespace tb::control {

struct DriveStatus {
    std::uint32_t move_id = 0;            // counts accepted moves; 0 = none yet
    MoveKind kind = MoveKind::None;       // the move in progress, or Manual: steered by hand
    MovePhase phase = MovePhase::Idle;
    HeadingSource heading_source = HeadingSource::Encoders;
    double heading_setpoint_deg = 0.0;    // where the robot should point (frame of heading_source)
    double heading_error_deg = 0.0;       // setpoint minus heading
    double to_go = 0.0;                   // metres (forward) or degrees (turn) left

    bool locked = false;                  // stop file present or not released
    bool faulted = false;                 // a move was stopped by a safety check; needs a clear
    double motion_used_s = 0.0;           // of the motion budget
    double motion_budget_s = 0.0;

    bool watcher_used = false;            // forward moves depend on an obstacle watcher
    bool watcher_fresh = false;           // heard from within 300 ms
    bool watcher_clear = false;
    bool watcher_has_sides = false;
    std::uint16_t nearest_mm = 0;         // 0 = nothing seen
    std::uint16_t left_mm = 0;
    std::uint16_t right_mm = 0;
};

}  // namespace tb::control

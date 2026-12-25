// keyboard_teleop.hpp
//
// Drive the robot from the terminal. Runs on the main thread at normal
// priority; it only ever talks to the control thread through SharedState.
//
//   w / s     faster forward / backward  (0.05 m/s steps)
//   a / d     turn left / right          (0.2 rad/s steps)
//   space     stop
//   c         clear latched safety faults (only works once the cause is gone)
//   q         quit
//
// The command is re-published every 50 ms even when no key is pressed. That
// doubles as a dead-man switch: if this thread hangs, the control thread sees
// the command go stale after 100 ms and ramps the robot to a stop.

#pragma once

#include "app/shared_state.hpp"

namespace tb::app {

// Returns when the user presses 'q' or shared.shutdown is set.
void run_keyboard_teleop(SharedState& shared);

}  // namespace tb::app

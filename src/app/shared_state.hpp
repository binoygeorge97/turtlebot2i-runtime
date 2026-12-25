// shared_state.hpp
//
// Everything the runtime's threads share, in one place. If it is not in this
// struct, threads do not share it.
//
//   commands       teleop thread  -> control thread   (latest value wins)
//   base_state     control thread -> everyone          (snapshot per tick)
//   clear_faults   teleop thread  -> control thread   (operator pressed 'c')
//   shutdown       anyone         -> everyone          (Ctrl-C or 'q')

#pragma once

#include <atomic>

#include "control/messages.hpp"
#include "core/mailbox.hpp"
#include "core/seqlock.hpp"

namespace tb::app {

struct SharedState {
    core::Mailbox<control::MotionCommand> commands;
    core::SeqLock<control::BaseState> base_state;
    std::atomic<bool> clear_faults{false};
    std::atomic<bool> shutdown{false};
};

}  // namespace tb::app

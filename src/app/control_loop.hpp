// control_loop.hpp
//
// The real-time control thread. It is driven by the Kobuki itself: every
// feedback packet (50 Hz) triggers exactly one control tick and one command
// write. There is no separate timer to drift against the base's clock.
//
//   wait for bytes --> parse --> BaseController::tick --> write command
//        ^                                                      |
//        +-------------------- record latency <-----------------+
//
// If no packet arrives for kLinkTimeout, the loop marks the link as lost and
// keeps sending zero-velocity commands until packets come back.

#pragma once

#include <stop_token>

#include "app/shared_state.hpp"
#include "control/base_controller.hpp"
#include "core/latency_histogram.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/serial_port.hpp"

namespace tb::app {

struct ControlLoopConfig {
    bool realtime = true;   // pin + SCHED_FIFO (needs root or CAP_SYS_NICE)
    int core = 1;           // CPU core for the control thread
    int priority = 80;      // SCHED_FIFO priority
    core::TimeNs link_timeout_ns = 60 * core::kNsPerMs;  // 3 missed packets
    core::TimeNs overrun_ns = 5 * core::kNsPerMs;        // tick budget
};

class ControlLoop {
public:
    ControlLoop(kobuki::SerialPort& port, SharedState& shared,
                ControlLoopConfig config, control::BaseLimits limits);

    // Thread entry point. Returns when `stop` is requested or the port fails.
    void run(std::stop_token stop);

    // Read these after run() has returned.
    const core::LatencyHistogram& tick_latency() const { return tick_latency_; }
    const core::LatencyHistogram& packet_period() const { return packet_period_; }
    const kobuki::FrameParser& parser() const { return parser_; }

private:
    void on_packet(core::TimeNs received_ns);
    void send(const kobuki::BaseControl& cmd);

    kobuki::SerialPort& port_;
    SharedState& shared_;
    ControlLoopConfig config_;
    control::BaseController controller_;
    kobuki::FrameParser parser_;

    control::MotionCommand latest_command_{};
    core::TimeNs last_packet_ns_ = 0;
    bool link_ok_ = false;

    core::LatencyHistogram tick_latency_;   // packet received -> command written
    core::LatencyHistogram packet_period_;  // time between packets (~20 ms)
};

}  // namespace tb::app

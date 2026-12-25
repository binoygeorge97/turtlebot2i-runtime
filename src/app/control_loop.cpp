// control_loop.cpp — see control_loop.hpp.

#include "app/control_loop.hpp"

#include <array>
#include <cstdio>

#include "core/realtime.hpp"
#include "drivers/kobuki/packet_builder.hpp"

namespace tb::app {

ControlLoop::ControlLoop(kobuki::SerialPort& port, SharedState& shared,
                         ControlLoopConfig config, control::BaseLimits limits)
    : port_(port), shared_(shared), config_(config), controller_(limits) {}

void ControlLoop::run(std::stop_token stop) {
    if (config_.realtime) {
        core::make_current_thread_realtime("tb-control", config_.core, config_.priority);
    }

    // Short poll timeout: often enough to notice a stop request or a silent
    // base, long enough not to spin.
    constexpr int kPollTimeoutMs = 10;
    std::array<std::uint8_t, 256> rx{};
    last_packet_ns_ = core::now_ns();

    while (!stop.stop_requested() && !shared_.shutdown.load(std::memory_order_relaxed)) {
        const long n = port_.read_some(rx, kPollTimeoutMs);
        const core::TimeNs received_ns = core::now_ns();

        if (n < 0) {
            std::fprintf(stderr, "[tb-control] serial port error, stopping\n");
            shared_.shutdown.store(true);
            break;
        }

        // Feed every byte to the parser; each complete packet is one tick.
        for (long i = 0; i < n; ++i) {
            if (parser_.push(rx[static_cast<std::size_t>(i)])) {
                on_packet(received_ns);
            }
        }

        // Link watchdog: the base has gone quiet.
        if (received_ns - last_packet_ns_ > config_.link_timeout_ns) {
            if (link_ok_) {
                std::fprintf(stderr, "\n[tb-control] no packets from the base, link lost\n");
            }
            link_ok_ = false;
            send({});  // zero velocity, in case the base is still listening

            control::BaseState state = shared_.base_state.load();
            state.link_ok = false;
            shared_.base_state.store(state);
            last_packet_ns_ = received_ns;  // re-arm: one zero command per timeout
        }
    }

    send({});  // always leave the base stopped
}

void ControlLoop::on_packet(core::TimeNs received_ns) {
    const kobuki::Feedback feedback = kobuki::decode_feedback(parser_.payload());
    if (!feedback.has_basic) {
        return;  // only sensor packets drive the control tick
    }

    if (last_packet_ns_ != 0 && link_ok_) {
        packet_period_.record(received_ns - last_packet_ns_);
    }
    last_packet_ns_ = received_ns;
    link_ok_ = true;

    // Operator asked to clear latched faults?
    if (shared_.clear_faults.exchange(false, std::memory_order_acq_rel)) {
        controller_.safety().clear_latched();
    }

    // Newest operator command (keeps the previous one if nothing new).
    shared_.commands.read_latest(latest_command_);

    control::BaseState state = controller_.tick(feedback, latest_command_, received_ns);
    state.link_ok = true;
    send(state.wire_command);

    const core::TimeNs done_ns = core::now_ns();
    const core::TimeNs latency = done_ns - received_ns;
    tick_latency_.record(latency);
    controller_.safety().report_tick_timing(latency > config_.overrun_ns);

    shared_.base_state.store(state);
}

void ControlLoop::send(const kobuki::BaseControl& cmd) {
    kobuki::PacketBuilder packet;
    packet.add_base_control(cmd);
    if (const core::Status s = port_.write_all(packet.finish()); !s.ok) {
        std::fprintf(stderr, "[tb-control] %s\n", s.message.c_str());
    }
}

}  // namespace tb::app

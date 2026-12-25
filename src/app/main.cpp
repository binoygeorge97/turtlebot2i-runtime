// main.cpp
//
// Entry point for the phase 1 runtime: Kobuki base + keyboard teleop.
//
//   turtlebot_runtime [--port /dev/ttyUSB0] [--no-realtime] [--core N]
//
// Start-up order matters for a real-time program:
//   1. Lock memory, so nothing is paged out later.
//   2. Open devices.
//   3. Start the control thread (it pins itself and raises its priority).
//   4. Run teleop on the main thread until 'q' or Ctrl-C.
//   5. Stop the control thread (it sends a final zero command) and print
//      the latency histograms.

#include <csignal>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "app/control_loop.hpp"
#include "app/keyboard_teleop.hpp"
#include "app/shared_state.hpp"
#include "core/realtime.hpp"
#include "drivers/kobuki/serial_port.hpp"

namespace {

// Ctrl-C sets this; the teleop loop sees it and returns.
tb::app::SharedState* g_shared = nullptr;

void on_signal(int) {
    if (g_shared != nullptr) {
        g_shared->shutdown.store(true);
    }
}

struct Options {
    std::string port = "/dev/ttyUSB0";
    bool realtime = true;
    int core = 1;
};

Options parse_args(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) {
            opt.port = argv[++i];
        } else if (arg == "--no-realtime") {
            opt.realtime = false;
        } else if (arg == "--core" && i + 1 < argc) {
            opt.core = std::stoi(argv[++i]);
        } else {
            std::fprintf(stderr,
                         "usage: %s [--port PATH] [--no-realtime] [--core N]\n", argv[0]);
            std::exit(2);
        }
    }
    return opt;
}

}  // namespace

int main(int argc, char** argv) {
    const Options opt = parse_args(argc, argv);

    // 1. Memory
    if (opt.realtime) {
        if (const auto s = tb::core::lock_memory(); !s.ok) {
            std::fprintf(stderr, "warning: %s (continuing without locked memory)\n",
                         s.message.c_str());
        }
    }

    // 2. Devices
    tb::kobuki::SerialPort port;
    if (const auto s = port.open(opt.port); !s.ok) {
        std::fprintf(stderr, "error: %s\n", s.message.c_str());
        return 1;
    }
    std::fprintf(stderr, "opened Kobuki on %s\n", opt.port.c_str());

    tb::app::SharedState shared;
    g_shared = &shared;
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    // 3. Control thread
    tb::app::ControlLoopConfig config;
    config.realtime = opt.realtime;
    config.core = opt.core;
    tb::app::ControlLoop loop(port, shared, config, tb::control::BaseLimits{});
    std::jthread control_thread([&loop](std::stop_token st) { loop.run(st); });

    // 4. Teleop until quit
    tb::app::run_keyboard_teleop(shared);

    // 5. Shut down and report
    control_thread.request_stop();
    control_thread.join();

    std::printf("\n--- control loop report ---\n");
    std::printf("packets ok: %llu, checksum errors: %llu\n",
                static_cast<unsigned long long>(loop.parser().frames_ok()),
                static_cast<unsigned long long>(loop.parser().checksum_errors()));
    loop.packet_period().print("packet period");
    loop.tick_latency().print("packet -> command latency");
    return 0;
}

// fake_kobuki.cpp
//
// A pretend Kobuki base on a pseudo terminal, so the whole runtime can be
// run and tested on a laptop with no robot attached.
//
//   terminal 1:  ./fake_kobuki --bump-at 5
//                -> prints "fake Kobuki on /dev/pts/7"
//   terminal 2:  ./turtlebot_runtime --port /dev/pts/7 --no-realtime
//
// Every 20 ms it sends a feedback packet (basic sensor data + inertial), just
// like the real base. It reads Base Control commands back, turns them into
// wheel motion, and advances the encoders and heading accordingly.
//
// Options:
//   --bump-at SEC   press the centre bumper for one second at time SEC
//   --cliff-at SEC  report a cliff for one second at time SEC
//   --quiet         do not print received commands

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "core/clock.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "drivers/kobuki/protocol.hpp"

namespace {

using namespace tb;

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

// Inverse of kobuki::to_base_control: speed + radius back to (v, w).
void to_body_velocity(const kobuki::BaseControl& cmd, double& v, double& w) {
    const double speed = cmd.speed_mm_s / 1000.0;
    const double half_base = kobuki::kWheelBaseM / 2.0;
    if (cmd.radius_mm == 0) {                 // straight
        v = speed;
        w = 0.0;
    } else if (cmd.radius_mm == 1 || cmd.radius_mm == -1) {  // spin in place
        v = 0.0;
        w = (cmd.radius_mm > 0 ? 1.0 : -1.0) * speed / half_base;
    } else {                                  // arc; speed is the outer wheel
        const double r = cmd.radius_mm / 1000.0;
        w = speed / (r > 0 ? r + half_base : r - half_base);
        v = w * r;
    }
}

bool in_window(double t, double start) { return start >= 0 && t >= start && t < start + 1.0; }

}  // namespace

int main(int argc, char** argv) {
    double bump_at = -1.0;
    double cliff_at = -1.0;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bump-at" && i + 1 < argc) bump_at = std::atof(argv[++i]);
        else if (arg == "--cliff-at" && i + 1 < argc) cliff_at = std::atof(argv[++i]);
        else if (arg == "--quiet") quiet = true;
        else {
            std::fprintf(stderr, "usage: %s [--bump-at SEC] [--cliff-at SEC] [--quiet]\n", argv[0]);
            return 2;
        }
    }

    // Create the pseudo terminal pair. We keep the "master" end; the runtime
    // opens the "slave" path as if it were /dev/ttyUSB0.
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
        std::perror("posix_openpt");
        return 1;
    }
    termios tty{};
    tcgetattr(master, &tty);
    cfmakeraw(&tty);
    tcsetattr(master, TCSANOW, &tty);

    std::printf("fake Kobuki on %s\n", ptsname(master));
    std::fflush(stdout);
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    // Simulated robot state
    double left_ticks = 0.0;
    double right_ticks = 0.0;
    double heading_rad = 0.0;
    double v = 0.0;
    double w = 0.0;
    kobuki::FrameParser parser;

    const core::TimeNs start = core::now_ns();
    core::TimeNs next_send = start;
    constexpr core::TimeNs kPeriod = 20 * core::kNsPerMs;
    std::uint64_t cycle = 0;

    while (!g_stop) {
        // ---- Read any commands that arrived (wait until next send time) ----
        const core::TimeNs now = core::now_ns();
        const int wait_ms = static_cast<int>(std::max<core::TimeNs>(0, next_send - now) / core::kNsPerMs);
        pollfd pfd{master, POLLIN, 0};
        if (::poll(&pfd, 1, wait_ms) > 0 && (pfd.revents & POLLIN)) {
            std::uint8_t buf[256];
            const ssize_t n = ::read(master, buf, sizeof(buf));
            for (ssize_t i = 0; i < n; ++i) {
                if (!parser.push(buf[i])) continue;
                const auto payload = parser.payload();
                // Expect [id=1][size=4][speed lo hi][radius lo hi]
                if (payload.size() >= 6 && payload[0] == 1 && payload[1] == 4) {
                    kobuki::BaseControl cmd;
                    cmd.speed_mm_s = static_cast<std::int16_t>(payload[2] | (payload[3] << 8));
                    cmd.radius_mm = static_cast<std::int16_t>(payload[4] | (payload[5] << 8));
                    to_body_velocity(cmd, v, w);
                    if (!quiet && (cmd.speed_mm_s != 0 || cycle % 50 == 0)) {
                        std::printf("cmd speed=%5d mm/s radius=%6d mm\n", cmd.speed_mm_s, cmd.radius_mm);
                    }
                }
            }
        }
        if (core::now_ns() < next_send) {
            continue;
        }
        next_send += kPeriod;
        ++cycle;

        // ---- Advance the simulated robot by one period ----
        const double dt = static_cast<double>(kPeriod) / core::kNsPerSec;
        const double half_base = kobuki::kWheelBaseM / 2.0;
        left_ticks += (v - w * half_base) * dt / kobuki::kMetersPerTick;
        right_ticks += (v + w * half_base) * dt / kobuki::kMetersPerTick;
        heading_rad += w * dt;

        const double t = static_cast<double>(core::now_ns() - start) / core::kNsPerSec;

        kobuki::BasicSensorData basic;
        basic.timestamp_ms = static_cast<std::uint16_t>((core::now_ns() - start) / core::kNsPerMs);
        basic.bumper = in_window(t, bump_at) ? kobuki::bumper::kCenter : 0;
        basic.cliff = in_window(t, cliff_at) ? kobuki::cliff::kCenter : 0;
        basic.left_encoder = static_cast<std::uint16_t>(static_cast<long long>(left_ticks) & 0xFFFF);
        basic.right_encoder = static_cast<std::uint16_t>(static_cast<long long>(right_ticks) & 0xFFFF);
        basic.battery_decivolts = 160;

        kobuki::Inertial inertial;
        const double heading_deg = std::remainder(heading_rad * 180.0 / M_PI, 360.0);
        inertial.angle_centideg = static_cast<std::int16_t>(heading_deg * 100.0);
        inertial.angle_rate_centideg = static_cast<std::int16_t>(w * 180.0 / M_PI * 100.0);

        kobuki::PacketBuilder packet;
        packet.add_basic_sensor_data(basic);
        packet.add_inertial(inertial);
        const auto bytes = packet.finish();
        if (::write(master, bytes.data(), bytes.size()) < 0) {
            // Nobody has the port open yet; that is fine, keep ticking.
        }
    }
    ::close(master);
    return 0;
}

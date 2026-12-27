// fake_kobuki.cpp
//
// A pretend Kobuki base on a pseudo terminal, so the whole runtime can be
// run and tested on a laptop with no robot attached.
//
//   terminal 1:  ./fake_kobuki --bump-at 5
//                -> prints "fake Kobuki on /dev/pts/7"
//   terminal 2:  ./turtlebot_runtime --port /dev/pts/7 --no-realtime
//
// Every 20 ms it sends a feedback packet (basic sensor data, inertial, raw
// gyro), just like the real base. It reads Base Control commands back and
// moves a simulated robot (src/sim/base_model.hpp) that, like the real one,
// runs slower than commanded and has a gyro with an offset.
//
// Options:
//   --ideal                 wheels do exactly what is commanded
//   --shortfall M_PER_S     how much slower than commanded (default 0.030;
//                           the real robot on the floor is nearer 0.046)
//   --gyro-bias DEG_PER_S   raw gyro offset (default -0.27)
//   --no-gyro               leave the raw gyro block out of the stream
//   --left-lag M_PER_S      left wheel's shortfall is this much larger
//   --right-scale X         right wheel covers X times the ground its encoder
//                           counts (1.02 creeps left about 1 degree per 20 cm)
//   --turn-scrub X          a turn loses this share of its rotation (0.1 = a
//                           10 degree turn by the encoders is really 9)
//   --floor-lag             turning answers a quarter of a second late, as
//                           measured on the floor (sim/base_model.hpp)
//   --bump-at SEC           press the centre bumper for one second at SEC
//   --cliff-at SEC          report a cliff for one second at SEC
//   --jam-at SEC            left wheel stops turning from SEC onwards
//   --freeze-encoders-at SEC  both encoders stop counting from SEC onwards
//   --wheels-up             report both wheel-drop sensors triggered
//   --quiet                 do not print received commands
//
// kill -USR1 makes it print where the simulated robot really is right now.
//
// When it exits it prints how far each simulated wheel really went.

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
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
#include "sim/base_model.hpp"

namespace {

using namespace tb;

volatile std::sig_atomic_t g_stop = 0;
volatile std::sig_atomic_t g_report = 0;
void on_signal(int) { g_stop = 1; }
void on_report(int) { g_report = 1; }

bool in_window(double t, double start) { return start >= 0 && t >= start && t < start + 1.0; }

}  // namespace

int main(int argc, char** argv) {
    sim::BaseModelConfig config;
    double bump_at = -1.0;
    double cliff_at = -1.0;
    double jam_at = -1.0;
    double freeze_at = -1.0;
    bool wheels_up = false;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bump-at" && i + 1 < argc) bump_at = std::atof(argv[++i]);
        else if (arg == "--cliff-at" && i + 1 < argc) cliff_at = std::atof(argv[++i]);
        else if (arg == "--jam-at" && i + 1 < argc) jam_at = std::atof(argv[++i]);
        else if (arg == "--freeze-encoders-at" && i + 1 < argc) freeze_at = std::atof(argv[++i]);
        else if (arg == "--shortfall" && i + 1 < argc) config.shortfall_m_s = std::atof(argv[++i]);
        else if (arg == "--gyro-bias" && i + 1 < argc) config.gyro_bias_deg_s = std::atof(argv[++i]);
        else if (arg == "--no-gyro") config.has_gyro = false;
        else if (arg == "--left-lag" && i + 1 < argc) config.left_shortfall_extra_m_s = std::atof(argv[++i]);
        else if (arg == "--right-scale" && i + 1 < argc) config.right_ground_scale = std::atof(argv[++i]);
        else if (arg == "--turn-scrub" && i + 1 < argc) config.turn_scrub = std::atof(argv[++i]);
        else if (arg == "--floor-lag") sim::floor_turn_lag(config);
        else if (arg == "--ideal") config.ideal = true;
        else if (arg == "--wheels-up") wheels_up = true;
        else if (arg == "--quiet") quiet = true;
        else {
            std::fprintf(stderr,
                         "usage: %s [--ideal] [--shortfall M_PER_S] [--gyro-bias DEG_PER_S] "
                         "[--no-gyro] [--left-lag M_PER_S] [--right-scale X] [--turn-scrub X] [--floor-lag] [--bump-at SEC] [--cliff-at SEC] [--jam-at SEC] "
                         "[--freeze-encoders-at SEC] [--wheels-up] [--quiet]\n",
                         argv[0]);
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
    std::signal(SIGUSR1, on_report);

    sim::BaseModel robot(config);
    kobuki::FrameParser parser;
    int peak_command_mm_s = 0;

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
                    robot.command(cmd);
                    peak_command_mm_s = std::max(peak_command_mm_s, std::abs(cmd.speed_mm_s));
                    if (!quiet && (cmd.speed_mm_s != 0 || cycle % 50 == 0)) {
                        std::printf("cmd speed=%5d mm/s radius=%6d mm\n", cmd.speed_mm_s, cmd.radius_mm);
                    }
                }
            }
        }
        if (g_report) {
            g_report = 0;
            std::printf("truth: %.3f m ahead, %+.3f m to the left, heading %+.2f deg\n",
                        robot.x_m(), robot.y_m(), robot.heading_deg());
            std::fflush(stdout);
        }
        if (core::now_ns() < next_send) {
            continue;
        }
        next_send += kPeriod;
        ++cycle;

        // ---- Advance the simulated robot by one period ----
        const double t = robot.time_s();
        robot.set_bumper(in_window(t, bump_at) ? kobuki::bumper::kCenter : std::uint8_t{0});
        robot.set_cliff(in_window(t, cliff_at) ? kobuki::cliff::kCenter : std::uint8_t{0});
        constexpr std::uint8_t kBothWheels =
            kobuki::wheel_drop::kLeft | kobuki::wheel_drop::kRight;
        robot.set_wheel_drop(wheels_up ? kBothWheels : std::uint8_t{0});
        robot.jam_left_wheel(jam_at >= 0 && t >= jam_at);
        robot.freeze_encoders(freeze_at >= 0 && t >= freeze_at);
        robot.step(static_cast<double>(kPeriod) / core::kNsPerSec);

        const kobuki::Feedback fb = robot.feedback();
        kobuki::PacketBuilder packet;
        packet.add_basic_sensor_data(fb.basic);
        packet.add_inertial(fb.inertial);
        if (fb.has_raw_gyro) packet.add_raw_gyro(fb.raw_gyro);
        const auto bytes = packet.finish();
        if (::write(master, bytes.data(), bytes.size()) < 0) {
            // Nobody has the port open yet; that is fine, keep ticking.
        }
    }
    std::printf("\nsimulated robot really went: left %.3f m, right %.3f m, turned %+.2f deg; "
                "peak command %d mm/s; ended %.3f m ahead, %+.3f m to the left\n",
                robot.left_travel_m(), robot.right_travel_m(), robot.heading_deg(),
                peak_command_mm_s, robot.x_m(), robot.y_m());
    ::close(master);
    return 0;
}

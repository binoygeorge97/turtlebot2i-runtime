// kobuki_wheel_test.cpp
//
// The first program allowed to move the base: one short, slow wheel run with
// the robot propped up so the wheels spin in the air. Still the tool for a
// single timed run and for measuring the wheels; for driving, use
// kobuki_drive, which stays connected and holds its heading.
//
//   kobuki_wheel_test --port /dev/ttyUSB0 --wheels-off-floor | --on-floor
//                     [--speed 0.05] [--seconds 2] [--spin] [--reverse]
//                     [--closed-loop] [--distance M | --angle DEG]
//                     [--clear-port N] [--stop-file PATH] [--log FILE]
//
// --distance M and --angle DEG (with --spin) end the move once the encoders
// say that far has been covered, if that comes before the time is up. They
// can only shorten a run.
//
// --clear-port N makes a forward move depend on an obstacle watcher: another
// program that looks at a depth camera and sends a small UDP message to
// 127.0.0.1:N for every frame, saying whether the way ahead is clear. The
// move does not start without a fresh "clear", and stops as soon as one says
// "not clear" or none has arrived for 300 ms. Reverse is refused with this
// option, because nothing looks backwards. Spins do not use it.
//
// --stop-file PATH is a brake for a person: if that file exists the tool
// refuses to start, and it stops if the file appears during a move.
//
// --closed-loop uses the encoders to make the wheels really run at --speed
// (control/drive_corrector.hpp, the same code the runtime uses). The command
// on the wire may then be higher than --speed, but the cap below still
// applies to it. A wheel that will not turn, or whose encoder stops
// counting, ends the run. It listens for 1.5 s first so the gyro's offset
// can be measured, and reports heading with that offset removed.
//
// --log FILE writes one CSV row per feedback packet during the run: what
// was commanded and what the encoders and PWM said. Rows are kept in a
// fixed buffer and written after the wheels have stopped.
//
// What it does, in order:
//   1. Listens for 0.5 s without sending anything, and refuses to continue
//      if the base is silent, a bumper is pressed or a motor is over current.
//   2. Ramps up over 0.5 s, holds, ramps down over 0.5 s. One command per
//      feedback packet (50 Hz).
//   3. Sends zero velocity and prints how far each wheel turned.
//
// Limits that cannot be changed from the command line:
//   speed    at most 0.10 m/s at the wheel   (kMaxSpeed)
//   duration at most 5 s of motion           (kMaxSeconds)
//
// It stops (zero velocity, then exit) on any of:
//   * Ctrl-C, SIGTERM, or the terminal / SSH session going away
//   * a bumper press  -- so tapping the bumper is the manual stop
//   * motor over-current reported by the base
//   * no packet from the base for 100 ms
//   * with --closed-loop: a stalled wheel, a silent encoder, or a runaway wheel
//   * with --clear-port: an obstacle ahead, or the watcher going quiet
//   * with --stop-file: the file appearing
//   * the time limit
// A small guard process is started before the first motion command. If this
// program dies for any reason, even kill -9 or a crash, the guard notices
// and sends the stop itself.
//
// --port has no default and exactly one of --wheels-off-floor / --on-floor is
// required, so it cannot be started by a stray command. The base's own
// sensors must agree with the flag:
//
//   --wheels-off-floor  both wheel-drop sensors must be triggered
//   --on-floor          no wheel-drop, no cliff, charger unplugged; lifting
//                       the robot or reaching an edge stops the run

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "control/clearance_message.hpp"
#include "control/drive_corrector.hpp"
#include "core/clock.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "drivers/kobuki/protocol.hpp"
#include "drivers/kobuki/serial_port.hpp"

namespace {

using namespace tb;

constexpr double kMaxSpeed = 0.10;    // m/s at the wheel
constexpr double kMaxSeconds = 5.0;   // of motion, ramps included
constexpr double kRampSeconds = 0.5;
constexpr core::TimeNs kListenNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kListenClosedLoopNs = 1500 * core::kNsPerMs;  // gyro offset
constexpr core::TimeNs kLinkTimeoutNs = 100 * core::kNsPerMs;
constexpr core::TimeNs kSettleNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kClearanceTimeoutNs = 300 * core::kNsPerMs;

// What the obstacle watcher sends is in control/clearance_message.hpp. Only
// the part about the strip ahead is used here.
using control::ClearanceMessage;
using control::kClearanceMagic;

// Listens for ClearanceMessages. Knows only what the latest one said and
// when it arrived.
class ClearanceListener {
public:
    bool open(int port) {
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        if (fd_ < 0) return false;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<std::uint16_t>(port));
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        return ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
    }
    void poll(core::TimeNs now) {
        for (;;) {
            ClearanceMessage m{};
            const ssize_t n = ::recv(fd_, &m, sizeof(m), 0);
            if (n < 0) break;
            // With or without the side readings.
            if (n != static_cast<ssize_t>(control::kClearanceSize) &&
                n != static_cast<ssize_t>(control::kClearanceSizeWithoutSides)) {
                continue;
            }
            if (m.magic != kClearanceMagic) continue;
            last_ = m;
            last_ns_ = now;
            have_ = true;
        }
    }
    bool fresh(core::TimeNs now) const { return have_ && now - last_ns_ <= kClearanceTimeoutNs; }
    bool clear(core::TimeNs now) const { return fresh(now) && last_.clear == 1; }
    const ClearanceMessage& last() const { return last_; }

private:
    int fd_ = -1;
    bool have_ = false;
    core::TimeNs last_ns_ = 0;
    ClearanceMessage last_{};
};

bool file_exists(const std::string& path) { return !path.empty() && ::access(path.c_str(), F_OK) == 0; }

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

void send(kobuki::SerialPort& port, const kobuki::BaseControl& cmd) {
    kobuki::PacketBuilder packet;
    packet.add_base_control(cmd);
    (void)port.write_all(packet.finish());
}

void send_stop(kobuki::SerialPort& port) {
    for (int i = 0; i < 5; ++i) {
        send(port, {});
        ::usleep(20'000);
    }
}

// Starts the guard: a child process that shares the serial port and waits on
// a pipe. The parent never writes to the pipe, so the child's read() returns
// only when the parent has exited, however that happened. Returns false if
// the guard could not be started.
bool start_stop_guard(kobuki::SerialPort& port) {
    int fds[2];
    if (::pipe(fds) != 0) return false;
    const pid_t pid = ::fork();
    if (pid < 0) return false;
    if (pid == 0) {
        ::close(fds[1]);
        ::setsid();  // leave the terminal's session: a hang-up must not kill us
        for (int sig : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGPIPE}) std::signal(sig, SIG_IGN);
        char byte;
        while (::read(fds[0], &byte, 1) > 0) {
        }
        send_stop(port);
        ::_exit(0);
    }
    ::close(fds[0]);  // keep fds[1] open for as long as we live
    return true;
}

// Encoders are 16-bit counters that wrap; the signed difference is right as
// long as a wheel moves less than 32768 ticks between two readings.
int tick_delta(std::uint16_t now, std::uint16_t before) {
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(now - before));
}

// Speed profile: 0 -> 1 over the ramp, 1 while holding, 1 -> 0 at the end.
double profile(double t, double total) {
    if (t < 0.0 || t >= total) return 0.0;
    return std::min({1.0, t / kRampSeconds, (total - t) / kRampSeconds});
}

// One row of the optional per-packet log.
struct LogRow {
    double t_s;                 // host time since motion started
    std::uint16_t base_ms;      // the base's own timestamp
    std::int16_t cmd_speed_mm_s;
    std::int16_t cmd_radius_mm;
    std::uint16_t left_encoder;
    std::uint16_t right_encoder;
    std::int8_t left_pwm;
    std::int8_t right_pwm;
    float target_mm_s;          // wheel speed wanted (--speed along the profile)
    float left_mm_s;            // measured from the encoders
    float right_mm_s;
    float heading_deg;          // own heading since motion started
};
// Listen-free part of a run is at most 5 s + 0.5 s settle = 275 packets.
constexpr std::size_t kMaxLogRows = 512;

[[noreturn]] void usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s --port PATH (--wheels-off-floor | --on-floor) [--speed M_PER_S] "
                 "[--seconds N] [--spin] [--reverse] [--closed-loop] [--distance M | --angle DEG] "
                 "[--clear-port N] [--stop-file PATH] [--log FILE]\n"
                 "  speed is capped at %.2f m/s, seconds at %.0f\n",
                 argv0, kMaxSpeed, kMaxSeconds);
    std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
    std::string port_path;
    std::string log_path;
    bool wheels_up = false;
    bool on_floor = false;
    bool spin = false;
    bool reverse = false;
    bool closed_loop = false;
    double distance = 0.0;   // 0 = not given
    double angle_deg = 0.0;  // 0 = not given
    int clear_port = 0;      // 0 = not given
    std::string stop_file;
    double speed = 0.05;
    double seconds = 2.0;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port_path = argv[++i];
        else if (arg == "--wheels-off-floor") wheels_up = true;
        else if (arg == "--on-floor") on_floor = true;
        else if (arg == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
        else if (arg == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (arg == "--spin") spin = true;
        else if (arg == "--reverse") reverse = true;
        else if (arg == "--closed-loop") closed_loop = true;
        else if (arg == "--distance" && i + 1 < argc) distance = std::atof(argv[++i]);
        else if (arg == "--angle" && i + 1 < argc) angle_deg = std::atof(argv[++i]);
        else if (arg == "--clear-port" && i + 1 < argc) clear_port = std::atoi(argv[++i]);
        else if (arg == "--stop-file" && i + 1 < argc) stop_file = argv[++i];
        else if (arg == "--log" && i + 1 < argc) log_path = argv[++i];
        else usage(argv[0]);
    }
    if (port_path.empty()) usage(argv[0]);
    if (wheels_up == on_floor) {
        std::fprintf(stderr,
                     "refusing to move: say where the robot is with exactly one of "
                     "--wheels-off-floor (propped up) or --on-floor\n");
        return 2;
    }
    if (!(speed > 0.0) || speed > kMaxSpeed) {
        std::fprintf(stderr, "refusing: --speed must be in (0, %.2f] m/s\n", kMaxSpeed);
        return 2;
    }
    if (!(seconds >= 2.0 * kRampSeconds) || seconds > kMaxSeconds) {
        std::fprintf(stderr, "refusing: --seconds must be in [%.1f, %.0f]\n",
                     2.0 * kRampSeconds, kMaxSeconds);
        return 2;
    }

    if (distance < 0.0 || angle_deg < 0.0 || (distance > 0.0 && spin) ||
        (angle_deg > 0.0 && !spin)) {
        std::fprintf(stderr, "refusing: --distance is for straight moves and --angle for --spin; "
                             "both must be positive (use --reverse for the other direction)\n");
        return 2;
    }
    if (clear_port != 0 && (clear_port < 1024 || clear_port > 65535)) {
        std::fprintf(stderr, "refusing: --clear-port must be in 1024..65535\n");
        return 2;
    }
    if (clear_port != 0 && reverse && !spin) {
        std::fprintf(stderr, "refusing: no reversing with --clear-port, nothing looks backwards\n");
        return 2;
    }
    if (file_exists(stop_file)) {
        std::fprintf(stderr, "refusing to move: the stop file %s exists\n", stop_file.c_str());
        return 2;
    }
    // The obstacle watcher matters only when driving forwards.
    const bool needs_clearance = clear_port != 0 && !spin;
    ClearanceListener clearance;
    if (needs_clearance && !clearance.open(clear_port)) {
        std::perror("refusing to move: cannot listen for the obstacle watcher");
        return 1;
    }

    // Any way the session can end sets g_stop; a failed write to a closed
    // terminal must not kill us before the stop command goes out.
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::signal(SIGHUP, on_signal);
    std::signal(SIGQUIT, on_signal);
    std::signal(SIGPIPE, on_signal);

    kobuki::SerialPort port;
    if (const auto s = port.open(port_path); !s.ok) {
        std::fprintf(stderr, "error: %s\n", s.message.c_str());
        return 1;
    }

    // Wheel speeds for the run. Spin turns the wheels in opposite directions.
    const double sign = reverse ? -1.0 : 1.0;
    const double v_peak = spin ? 0.0 : sign * speed;
    const double w_peak = spin ? sign * speed / (kobuki::kWheelBaseM / 2.0) : 0.0;

    kobuki::FrameParser parser;
    std::array<std::uint8_t, 256> rx{};
    kobuki::Feedback first{};
    kobuki::Feedback last{};
    bool have_first = false;
    int max_pwm = 0;
    int max_current_10ma = 0;
    const char* stop_reason = "finished";
    static std::array<LogRow, kMaxLogRows> log_rows;
    std::size_t log_count = 0;
    core::TimeNs move_start = 0;
    kobuki::BaseControl last_cmd{};
    control::DriveCorrector drive;
    double target_now = 0.0;
    int max_wire_mm_s = 0;
    const core::TimeNs listen_ns = closed_loop ? kListenClosedLoopNs : kListenNs;

    constexpr std::uint8_t both_wheels = kobuki::wheel_drop::kLeft | kobuki::wheel_drop::kRight;
    enum class Phase { Listen, Move, Settle, Done };
    Phase phase = Phase::Listen;
    const core::TimeNs start = core::now_ns();
    core::TimeNs phase_start = start;
    core::TimeNs last_packet = start;
    // How long this move runs. Starts as --seconds; reaching --distance or
    // --angle can shorten it, nothing can lengthen it.
    double run_seconds = seconds;
    bool target_reached = false;
    const double half_base = kobuki::kWheelBaseM / 2.0;

    std::printf("listening for %.1f s before moving...\n",
                static_cast<double>(listen_ns) / core::kNsPerSec);
    std::fflush(stdout);

    while (phase != Phase::Done) {
        const long n = port.read_some(rx, 20);
        const core::TimeNs now = core::now_ns();
        if (needs_clearance) clearance.poll(now);

        bool packet = false;
        for (long i = 0; i < n; ++i) {
            if (!parser.push(rx[static_cast<std::size_t>(i)])) continue;
            const kobuki::Feedback fb = kobuki::decode_feedback(parser.payload());
            if (!fb.has_basic) continue;
            if (!have_first) {
                first = fb;
                have_first = true;
            }
            last = fb;
            last_packet = now;
            packet = true;
            // Wheel speeds and heading are tracked in every mode; only
            // --closed-loop acts on them.
            drive.observe(fb, last_cmd.speed_mm_s == 0);
        }

        // ---- Reasons to stop, checked every pass ----
        const char* abort_reason = nullptr;
        if (n < 0) abort_reason = "serial port error";
        else if (g_stop) abort_reason = "stop signal";
        else if (now - last_packet > kLinkTimeoutNs) abort_reason = "no packets from the base";
        else if (have_first && last.basic.bumper != 0) abort_reason = "bumper pressed";
        else if (have_first && last.basic.over_current != 0) abort_reason = "motor over-current";
        // The base's sensors must keep agreeing with where we were told it is.
        else if (have_first && wheels_up && last.basic.wheel_drop != both_wheels)
            abort_reason = "a wheel is touching down (wheel-drop sensor released)";
        else if (have_first && on_floor && last.basic.wheel_drop != 0)
            abort_reason = "a wheel has dropped (robot lifted or over an edge)";
        else if (have_first && on_floor && last.basic.cliff != 0)
            abort_reason = "cliff sensor triggered";
        else if (have_first && on_floor && last.basic.charger != kobuki::charger::kDischarging)
            abort_reason = "charger is plugged in";
        else if (file_exists(stop_file)) abort_reason = "stop file present (someone pressed stop)";
        else if (needs_clearance && phase == Phase::Move && !clearance.fresh(now))
            abort_reason = "obstacle watcher went quiet";
        else if (needs_clearance && phase == Phase::Move && !clearance.clear(now))
            abort_reason = "obstacle ahead";
        else if (drive.stalled())
            abort_reason = "a wheel is not turning (stalled, or its encoder stopped counting)";
        else if (drive.overspeed()) abort_reason = "a wheel is running faster than asked";
        // Belt and braces: never run past the limits whatever the phase logic does.
        else if (now - start >
                 listen_ns + static_cast<core::TimeNs>(kMaxSeconds * core::kNsPerSec) + kSettleNs)
            abort_reason = "hard time limit";
        if (abort_reason != nullptr) {
            stop_reason = abort_reason;
            break;
        }

        // Log what the base reported in this packet next to the command that
        // was in force when it was produced (the one sent a packet earlier).
        if (packet && phase != Phase::Listen && log_count < log_rows.size()) {
            log_rows[log_count++] = {static_cast<double>(now - move_start) / core::kNsPerSec,
                                     last.basic.timestamp_ms,
                                     last_cmd.speed_mm_s,
                                     last_cmd.radius_mm,
                                     last.basic.left_encoder,
                                     last.basic.right_encoder,
                                     last.basic.left_pwm,
                                     last.basic.right_pwm,
                                     static_cast<float>(target_now * 1000.0),
                                     static_cast<float>(drive.wheels().left_m_s() * 1000.0),
                                     static_cast<float>(drive.wheels().right_m_s() * 1000.0),
                                     static_cast<float>(drive.gyro().heading_deg())};
        }

        switch (phase) {
            case Phase::Listen:
                if (now - phase_start >= listen_ns) {
                    std::printf("base is talking: %.1f V, wheel drop L=%d R=%d, cliff=%d%d%d\n",
                                last.basic.battery_decivolts / 10.0,
                                (last.basic.wheel_drop & kobuki::wheel_drop::kLeft) ? 1 : 0,
                                (last.basic.wheel_drop & kobuki::wheel_drop::kRight) ? 1 : 0,
                                (last.basic.cliff & kobuki::cliff::kLeft) ? 1 : 0,
                                (last.basic.cliff & kobuki::cliff::kCenter) ? 1 : 0,
                                (last.basic.cliff & kobuki::cliff::kRight) ? 1 : 0);
                    if (drive.gyro().calibrated()) {
                        std::printf("gyro offset at rest: %+.3f deg/s (removed from our heading)\n",
                                    drive.gyro().bias_deg_s());
                    } else {
                        std::printf("gyro offset not measured (%s); own heading unavailable\n",
                                    drive.gyro().gyro_present() ? "robot was not still"
                                                                : "no raw gyro in the stream");
                    }
                    std::printf("moving: %s at %.3f m/s for %.1f s%s (tap the bumper to stop)\n",
                                spin ? "spin" : (reverse ? "reverse" : "forward"), speed, seconds,
                                closed_loop ? ", speed corrected from the encoders" : "");
                    std::fflush(stdout);
                    if (needs_clearance && !clearance.clear(now)) {
                        if (clearance.fresh(now)) {
                            std::printf("not moving: the obstacle watcher says not clear "
                                        "(reason %d, nearest %d mm)\n",
                                        clearance.last().reason, clearance.last().nearest_mm);
                        } else {
                            std::printf("not moving: nothing heard from the obstacle watcher\n");
                        }
                        stop_reason = "way ahead not confirmed clear";
                        phase = Phase::Done;
                        break;
                    }
                    if (!start_stop_guard(port)) {
                        stop_reason = "could not start the stop guard";
                        phase = Phase::Done;
                        break;
                    }
                    first = last;  // measure wheel travel from here
                    drive.gyro().reset_heading();
                    phase = Phase::Move;
                    phase_start = now;
                    move_start = now;
                }
                break;

            case Phase::Move:
                // Far enough? Then start the ramp down now. The ramp itself
                // covers speed * ramp / 2, so begin that much early.
                if (!target_reached && (distance > 0.0 || angle_deg > 0.0)) {
                    const double left_m =
                        tick_delta(last.basic.left_encoder, first.basic.left_encoder) *
                        kobuki::kMetersPerTick;
                    const double right_m =
                        tick_delta(last.basic.right_encoder, first.basic.right_encoder) *
                        kobuki::kMetersPerTick;
                    const double coast_m = speed * kRampSeconds / 2.0;
                    const double done_m = spin ? std::abs(right_m - left_m) / 2.0
                                               : std::abs(left_m + right_m) / 2.0;
                    const double want_m =
                        spin ? angle_deg * 3.14159265358979323846 / 180.0 * half_base : distance;
                    if (done_m >= want_m - coast_m) {
                        target_reached = true;
                        run_seconds = std::min(
                            run_seconds,
                            static_cast<double>(now - phase_start) / core::kNsPerSec + kRampSeconds);
                    }
                }
                if (now - phase_start >= static_cast<core::TimeNs>(run_seconds * core::kNsPerSec)) {
                    send(port, {});
                    last_cmd = {};
                    target_now = 0.0;
                    phase = Phase::Settle;
                    phase_start = now;
                } else if (packet) {
                    const double k = profile(
                        static_cast<double>(now - phase_start) / core::kNsPerSec, run_seconds);
                    double v_send = v_peak * k;
                    double w_send = w_peak * k;
                    target_now = speed * k;
                    if (closed_loop) {
                        // Each wheel's command is capped at kMaxSpeed here,
                        // and again on the wire value below.
                        const control::DriveCommand out = drive.correct(v_send, w_send, kMaxSpeed);
                        v_send = out.v_m_s;
                        w_send = out.w_rad_s;
                    }
                    kobuki::BaseControl cmd = kobuki::to_base_control(v_send, w_send);
                    // Last line of defence on the value that goes on the wire.
                    const auto cap = static_cast<std::int16_t>(std::lround(kMaxSpeed * 1000.0));
                    cmd.speed_mm_s = std::clamp<std::int16_t>(
                        cmd.speed_mm_s, static_cast<std::int16_t>(-cap), cap);
                    send(port, cmd);
                    last_cmd = cmd;
                    max_wire_mm_s = std::max(max_wire_mm_s, std::abs(static_cast<int>(cmd.speed_mm_s)));
                    max_pwm = std::max({max_pwm, std::abs(last.basic.left_pwm),
                                        std::abs(last.basic.right_pwm)});
                    if (last.has_current) {
                        max_current_10ma = std::max({max_current_10ma,
                                                     static_cast<int>(last.current.left_10ma),
                                                     static_cast<int>(last.current.right_10ma)});
                    }
                }
                break;

            case Phase::Settle:  // keep commanding zero while the wheels coast
                if (packet) send(port, {});
                if (now - phase_start >= kSettleNs) phase = Phase::Done;
                break;

            case Phase::Done:
                break;
        }
    }

    send_stop(port);  // always, whatever ended the loop

    const int left = tick_delta(last.basic.left_encoder, first.basic.left_encoder);
    const int right = tick_delta(last.basic.right_encoder, first.basic.right_encoder);
    // Area under the speed profile: full speed for (seconds - one ramp).
    const double expected_m = speed * (seconds - kRampSeconds);
    std::printf("\n--- wheel test: %s ---\n", stop_reason);
    std::printf("left wheel:  %+6d ticks = %+.3f m\n", left, left * kobuki::kMetersPerTick);
    std::printf("right wheel: %+6d ticks = %+.3f m\n", right, right * kobuki::kMetersPerTick);
    if (first.has_inertial && last.has_inertial) {
        const auto turned = static_cast<std::int16_t>(last.inertial.angle_centideg -
                                                      first.inertial.angle_centideg);
        std::printf("gyro heading change: %+.2f deg (includes gyro drift)\n", turned / 100.0);
    }
    if (drive.gyro().calibrated()) {
        std::printf("own heading change:  %+.2f deg (gyro offset %+.3f deg/s removed)\n",
                    drive.gyro().heading_deg(), drive.gyro().bias_deg_s());
    }
    std::printf("encoder heading change: %+.2f deg\n",
                (right - left) * kobuki::kMetersPerTick / kobuki::kWheelBaseM * 180.0 /
                    3.14159265358979323846);
    if (distance > 0.0) {
        std::printf("asked for %.3f m%s\n", distance,
                    target_reached ? "" : " (time ran out first)");
    } else if (angle_deg > 0.0) {
        std::printf("asked for %.1f deg%s\n", angle_deg,
                    target_reached ? "" : " (time ran out first)");
    } else {
        std::printf("%s %.3f m per wheel for a full run%s\n",
                    closed_loop ? "target" : "expected about", expected_m,
                    spin ? " (opposite signs for a spin)" : "");
    }
    std::printf("highest speed sent on the wire: %d mm/s (cap %.0f)\n", max_wire_mm_s,
                kMaxSpeed * 1000.0);
    std::printf("peak PWM %d, peak motor current %d mA, packets ok %llu, checksum errors %llu\n",
                max_pwm, max_current_10ma * 10,
                static_cast<unsigned long long>(parser.frames_ok()),
                static_cast<unsigned long long>(parser.checksum_errors()));
    if (!log_path.empty()) {
        if (std::FILE* f = std::fopen(log_path.c_str(), "w")) {
            std::fprintf(f, "t_s,base_ms,cmd_speed_mm_s,cmd_radius_mm,left_encoder,"
                            "right_encoder,left_pwm,right_pwm,target_mm_s,left_mm_s,"
                            "right_mm_s,heading_deg\n");
            for (std::size_t i = 0; i < log_count; ++i) {
                const LogRow& r = log_rows[i];
                std::fprintf(f, "%.4f,%u,%d,%d,%u,%u,%d,%d,%.1f,%.1f,%.1f,%.2f\n", r.t_s,
                             r.base_ms, r.cmd_speed_mm_s, r.cmd_radius_mm, r.left_encoder,
                             r.right_encoder, r.left_pwm, r.right_pwm,
                             static_cast<double>(r.target_mm_s), static_cast<double>(r.left_mm_s),
                             static_cast<double>(r.right_mm_s),
                             static_cast<double>(r.heading_deg));
            }
            std::fclose(f);
            std::printf("wrote %zu rows to %s\n", log_count, log_path.c_str());
        } else {
            std::perror(log_path.c_str());
        }
    }
    std::fflush(stdout);
    return std::string(stop_reason) == "finished" ? 0 : 1;
}

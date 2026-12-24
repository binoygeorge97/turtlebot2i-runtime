// kobuki_drive.cpp
//
// The long-running drive program: opens the base once, keeps the connection
// open, and carries out short moves as they are asked for.
//
//   kobuki_drive --port /dev/ttyUSB0 (--wheels-off-floor | --on-floor)
//                (--clear-port N | --no-watcher)
//                [--cmd-port 47801] [--side-min 0.30]
//                [--stop-file PATH] [--armed-file PATH]
//                [--budget-s 60] [--speed 0.05] [--log FILE]
//
// It replaces running kobuki_wheel_test once per step. That opened and
// closed the serial port for every move (the base chirps each time) and had
// to stand still for 1.5 s before each one to measure the gyro. Here the
// gyro offset is kept up to date whenever the robot is at rest, so a move
// starts at once, and the heading is remembered from one move to the next
// (control/motion_executor.hpp).
//
// Moves are asked for with small text messages over UDP on 127.0.0.1
// (--cmd-port); tools/kobuki_drive_cmd.cpp sends them and prints the answer:
//
//   fwd METRES     forward, up to 0.30 m. While a forward move is running it
//                  adds to it instead, so the robot does not stop in between.
//   turn DEGREES   on the spot, + is left, up to 90 degrees either way
//   stop           end the current move now
//   status         one line about everything
//   clear          allow moves again after a safety stop (the operator's call)
//   quit           stop and exit
//
// One more move can wait in line behind the running one.
//
// Limits that cannot be changed from the command line:
//   speed     at most 0.10 m/s at the wheel, on the wire too  (kMaxSpeed)
//   one move  at most 0.30 m or 90 degrees
//   budget    --budget-s seconds of motion per start of this program, at most 600
//
// No move starts, and a running move stops (zero velocity at once), on:
//   * a bumper press  -- so tapping the bumper is still the manual stop
//   * motor over-current reported by the base
//   * no packet from the base for 100 ms
//   * --on-floor: a wheel dropping, a cliff, or the charger plugged in
//   * --wheels-off-floor: a wheel touching down
//   * a stalled wheel, a silent encoder or a runaway wheel
//   * the stop file existing (--stop-file); seeing it also removes the
//     armed file, so the robot stays locked until someone releases it
//   * the armed file missing (--armed-file): locked
//   * a move taking far too long, or a turn the encoders say went too far
// Any of these DURING a move also latches: nothing moves again until a
// "clear" arrives and the cause is gone.
//
// Forward moves also need the obstacle watcher (--clear-port, see
// control/clearance_message.hpp): a fresh "clear" to start, and they stop on
// "not clear", on silence for 300 ms, or when the watcher reports something
// nearer than --side-min to the centreline on either side. Those stops do
// not latch. --no-watcher says, on purpose, that nothing is looking.
// There is no reverse: nothing looks backwards.
//
// Ctrl-C, SIGTERM or the session going away stop the robot and exit. A small
// guard process is started before the first motion command; if this program
// dies for any reason, even kill -9, the guard sends the stop itself.
//
// --log FILE appends one CSV row per packet while a move is running.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "control/clearance_message.hpp"
#include "control/drive_corrector.hpp"
#include "control/drive_status.hpp"
#include "control/messages.hpp"
#include "control/motion_executor.hpp"
#include "core/clock.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "drivers/kobuki/protocol.hpp"
#include "drivers/kobuki/serial_port.hpp"
#include "telemetry/base_publisher.hpp"

namespace {

using namespace tb;

constexpr double kMaxSpeed = 0.10;      // m/s at the wheel
constexpr double kMinSpeed = 0.03;
constexpr double kMaxStepM = 0.30;
constexpr double kMaxTurnDeg = 90.0;
constexpr double kMaxBudgetS = 600.0;
constexpr core::TimeNs kListenNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kLinkTimeoutNs = 100 * core::kNsPerMs;
constexpr core::TimeNs kSettleNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kClearanceTimeoutNs = 300 * core::kNsPerMs;
constexpr double kDegPerRad = 180.0 / 3.14159265358979323846;

// ---- The obstacle watcher's latest word --------------------------------------

class ClearanceListener {
public:
    bool open(int port) {
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) return false;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<std::uint16_t>(port));
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        return ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
    }
    void poll(core::TimeNs now) {
        if (fd_ < 0) return;
        for (;;) {
            control::ClearanceMessage m{};
            const ssize_t n = ::recv(fd_, &m, sizeof(m), 0);
            if (n < 0) break;
            const auto size = static_cast<std::size_t>(n);
            if (size != control::kClearanceSize && size != control::kClearanceSizeWithoutSides) {
                continue;
            }
            if (m.magic != control::kClearanceMagic) continue;
            has_sides_ = (size == control::kClearanceSize);
            if (!has_sides_) m.left_mm = m.right_mm = 0;
            last_ = m;
            last_ns_ = now;
            have_ = true;
        }
    }
    bool fresh(core::TimeNs now) const { return have_ && now - last_ns_ <= kClearanceTimeoutNs; }
    bool clear(core::TimeNs now) const { return fresh(now) && last_.clear == 1; }
    bool has_sides() const { return has_sides_; }
    const control::ClearanceMessage& last() const { return last_; }

private:
    int fd_ = -1;
    bool have_ = false;
    bool has_sides_ = false;
    core::TimeNs last_ns_ = 0;
    control::ClearanceMessage last_{};
};

bool file_exists(const std::string& path) {
    return !path.empty() && ::access(path.c_str(), F_OK) == 0;
}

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

// The guard: a child process that shares the serial port and waits on a
// pipe. The parent never writes to the pipe, so the child's read() returns
// only when the parent has exited, however that happened.
bool start_stop_guard(kobuki::SerialPort& port) {
    int fds[2];
    if (::pipe(fds) != 0) return false;
    const pid_t pid = ::fork();
    if (pid < 0) return false;
    if (pid == 0) {
        ::close(fds[1]);
        ::setsid();  // leave the terminal's session: a hang-up must not kill us
        for (int sig : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGPIPE}) std::signal(sig, SIG_IGN);
        // Keep only the serial port and the pipe (the sockets must be free
        // for the next start of the drive program).
        for (int fd = 3; fd < 256; ++fd) {
            if (fd != fds[0] && fd != port.fd()) ::close(fd);
        }
        char byte;
        while (::read(fds[0], &byte, 1) > 0) {
        }
        send_stop(port);
        ::_exit(0);
    }
    ::close(fds[0]);  // keep fds[1] open for as long as we live
    return true;
}

// ---- Commands ------------------------------------------------------------------

struct Request {
    control::MoveKind kind = control::MoveKind::None;
    double amount = 0.0;
    sockaddr_in from{};
};

class CommandSocket {
public:
    bool open(int port) {
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) return false;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<std::uint16_t>(port));
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        return ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
    }
    // One waiting message, as text. False when there is none.
    bool receive(std::string& text, sockaddr_in& from) {
        char buffer[128];
        socklen_t len = sizeof(from);
        const ssize_t n = ::recvfrom(fd_, buffer, sizeof(buffer) - 1, 0,
                                     reinterpret_cast<sockaddr*>(&from), &len);
        if (n < 0) return false;
        text.assign(buffer, static_cast<std::size_t>(n));
        while (!text.empty() && (text.back() == '\n' || text.back() == '\r' || text.back() == ' ')) {
            text.pop_back();
        }
        return true;
    }
    void reply(const sockaddr_in& to, const std::string& text) const {
        (void)::sendto(fd_, text.data(), text.size(), 0, reinterpret_cast<const sockaddr*>(&to),
                       sizeof(to));
    }

private:
    int fd_ = -1;
};

const char* kind_name(control::MoveKind k) {
    return k == control::MoveKind::Forward ? "fwd" : k == control::MoveKind::Turn ? "turn" : "none";
}
const char* source_name(control::HeadingSource s) {
    return s == control::HeadingSource::Gyro ? "gyro" : "encoders";
}

std::string format(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char* fmt, ...) {
    char buffer[512];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    return buffer;
}

// One row of the optional log.
struct LogRow {
    double t_s;
    std::uint32_t move_id;
    char kind;  // 'f' or 't'
    std::uint16_t base_ms;
    std::int16_t cmd_speed_mm_s;
    std::int16_t cmd_radius_mm;
    std::uint16_t left_encoder;
    std::uint16_t right_encoder;
    std::int8_t left_pwm;
    std::int8_t right_pwm;
    float v_target_mm_s;
    float w_target_deg_s;
    float left_mm_s;
    float right_mm_s;
    float gyro_heading_deg;
    float encoder_heading_deg;
    float heading_error_deg;
    std::uint16_t nearest_mm;
    std::uint16_t left_room_mm;
    std::uint16_t right_room_mm;
};
constexpr std::size_t kMaxLogRows = 4096;  // 80 s; written out whenever a move ends

[[noreturn]] void usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s --port PATH (--wheels-off-floor | --on-floor) "
                 "(--clear-port N | --no-watcher) [--cmd-port N] [--side-min M] "
                 "[--stop-file PATH] [--armed-file PATH] [--budget-s S] [--speed M_PER_S] "
                 "[--log FILE]\n"
                 "  speed is capped at %.2f m/s, the budget at %.0f s\n",
                 argv0, kMaxSpeed, kMaxBudgetS);
    std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
    std::string port_path;
    std::string log_path;
    std::string stop_file;
    std::string armed_file;
    bool wheels_up = false;
    bool on_floor = false;
    bool no_watcher = false;
    int clear_port = 0;
    int cmd_port = 47801;
    double side_min = 0.30;
    double budget_s = 60.0;
    double speed = 0.05;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port_path = argv[++i];
        else if (arg == "--wheels-off-floor") wheels_up = true;
        else if (arg == "--on-floor") on_floor = true;
        else if (arg == "--no-watcher") no_watcher = true;
        else if (arg == "--clear-port" && i + 1 < argc) clear_port = std::atoi(argv[++i]);
        else if (arg == "--cmd-port" && i + 1 < argc) cmd_port = std::atoi(argv[++i]);
        else if (arg == "--side-min" && i + 1 < argc) side_min = std::atof(argv[++i]);
        else if (arg == "--stop-file" && i + 1 < argc) stop_file = argv[++i];
        else if (arg == "--armed-file" && i + 1 < argc) armed_file = argv[++i];
        else if (arg == "--budget-s" && i + 1 < argc) budget_s = std::atof(argv[++i]);
        else if (arg == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
        else if (arg == "--log" && i + 1 < argc) log_path = argv[++i];
        else usage(argv[0]);
    }
    if (port_path.empty()) usage(argv[0]);
    if (wheels_up == on_floor) {
        std::fprintf(stderr, "refusing to start: say where the robot is with exactly one of "
                             "--wheels-off-floor (propped up) or --on-floor\n");
        return 2;
    }
    if ((clear_port != 0) == no_watcher) {
        std::fprintf(stderr, "refusing to start: give exactly one of --clear-port N (forward "
                             "moves obey an obstacle watcher) or --no-watcher\n");
        return 2;
    }
    auto port_ok = [](int p) { return p >= 1024 && p <= 65535; };
    if ((clear_port != 0 && !port_ok(clear_port)) || !port_ok(cmd_port) || clear_port == cmd_port) {
        std::fprintf(stderr, "refusing: ports must be different and in 1024..65535\n");
        return 2;
    }
    if (!(speed >= kMinSpeed) || speed > kMaxSpeed) {
        std::fprintf(stderr, "refusing: --speed must be in [%.2f, %.2f] m/s\n", kMinSpeed, kMaxSpeed);
        return 2;
    }
    if (!(budget_s > 0.0) || budget_s > kMaxBudgetS) {
        std::fprintf(stderr, "refusing: --budget-s must be in (0, %.0f]\n", kMaxBudgetS);
        return 2;
    }
    if (side_min < 0.0 || side_min > 1.0) {
        std::fprintf(stderr, "refusing: --side-min must be in [0, 1] m (0 = do not use the sides)\n");
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    const bool needs_clearance = clear_port != 0;
    ClearanceListener clearance;
    if (needs_clearance && !clearance.open(clear_port)) {
        std::perror("cannot listen for the obstacle watcher");
        return 1;
    }
    CommandSocket commands;
    if (!commands.open(cmd_port)) {
        std::perror("cannot listen for commands (is another kobuki_drive running?)");
        return 1;
    }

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

    control::MotionConfig motion_config;
    motion_config.cruise_m_s = speed;
    motion_config.creep_m_s = std::min(motion_config.creep_m_s, speed);
    motion_config.max_ahead_m = kMaxStepM;
    motion_config.prefer_gyro = on_floor;  // propped up, the body does not turn
    control::MotionExecutor motion(motion_config);
    control::DriveCorrector drive;

    kobuki::FrameParser parser;
    std::array<std::uint8_t, 256> rx{};
    kobuki::Feedback last{};
    bool have_first = false;
    bool ready = false;
    kobuki::BaseControl last_cmd{};
    control::MotionOutput want{};
    const core::TimeNs start = core::now_ns();
    core::TimeNs last_packet = start;
    core::TimeNs zero_until = 0;  // keep sending zero until then

    std::uint32_t move_id = 0;
    control::MoveKind active_kind = control::MoveKind::None;
    std::vector<sockaddr_in> waiters;     // who gets told how the running move ended
    bool have_pending = false;
    Request pending{};
    std::string fault;                    // latched; empty = none
    std::uint16_t fault_bits = 0;         // FaultBits active when it latched
    double motion_used_s = 0.0;
    int max_wire_mm_s = 0;
    std::uint64_t tick_count = 0;
    int moves_done = 0;
    int exit_code = 0;

    std::vector<LogRow> log_rows;
    if (!log_path.empty()) log_rows.reserve(kMaxLogRows);
    bool log_header_needed = !log_path.empty() && !file_exists(log_path);

    constexpr std::uint8_t both_wheels = kobuki::wheel_drop::kLeft | kobuki::wheel_drop::kRight;

    // Anything that forbids motion right now. nullptr = nothing.
    auto block_reason = [&](core::TimeNs now) -> const char* {
        if (now - last_packet > kLinkTimeoutNs) return "no packets from the base";
        if (last.basic.bumper != 0) return "bumper pressed";
        if (last.basic.over_current != 0) return "motor over-current";
        if (wheels_up && last.basic.wheel_drop != both_wheels)
            return "a wheel is touching down (wheel-drop sensor released)";
        if (on_floor && last.basic.wheel_drop != 0)
            return "a wheel has dropped (robot lifted or over an edge)";
        if (on_floor && last.basic.cliff != 0) return "cliff sensor triggered";
        if (on_floor && last.basic.charger != kobuki::charger::kDischarging)
            return "charger is plugged in";
        if (file_exists(stop_file)) return "stop file present (someone pressed stop)";
        if (!armed_file.empty() && !file_exists(armed_file)) return "locked (not released)";
        return nullptr;
    };

    auto active_fault_bits = [&]() -> std::uint16_t {
        return static_cast<std::uint16_t>(
            (last.basic.bumper ? control::kFaultBumper : 0) |
            (last.basic.cliff ? control::kFaultCliff : 0) |
            (last.basic.wheel_drop ? control::kFaultWheelDrop : 0) |
            (last.basic.over_current ? control::kFaultOverCurrent : 0) |
            (drive.stalled() ? control::kFaultWheelStall : 0) |
            (drive.overspeed() ? control::kFaultOverspeed : 0));
    };

    // Why a forward move may not run because of what the watcher says.
    auto watcher_reason = [&](core::TimeNs now) -> std::string {
        if (!needs_clearance) return {};
        if (!clearance.fresh(now)) return "nothing heard from the obstacle watcher";
        const control::ClearanceMessage& m = clearance.last();
        if (m.clear != 1) {
            namespace why = control::clearance_reason;
            switch (m.reason) {
                case why::kObstacleAhead:
                    return format("obstacle ahead (nearest %d mm)", m.nearest_mm);
                case why::kFloorHidden:
                    return "the watcher's view of the floor is blocked close up";
                case why::kImageEmpty:
                    return "the watcher's depth image is empty";
                case why::kNoFrames:
                    return "the watcher is getting no depth frames";
                case why::kCalibrating:
                    return "the watcher is still finding the floor";
                case why::kExiting:
                    return "the watcher is exiting";
                case why::kCameraMoved:
                    return "the watcher has lost the floor (camera moved?) and is looking for it";
                default:
                    return format("the watcher says not clear (reason %d, nearest %d mm)", m.reason,
                                  m.nearest_mm);
            }
        }
        const auto limit = static_cast<int>(std::lround(side_min * 1000.0));
        if (limit > 0 && m.left_mm != 0 && m.left_mm < limit) {
            return format("too close on the left (%d mm from the centreline)", m.left_mm);
        }
        if (limit > 0 && m.right_mm != 0 && m.right_mm < limit) {
            return format("too close on the right (%d mm from the centreline)", m.right_mm);
        }
        return {};
    };

    auto tell_waiters = [&](const std::string& text) {
        for (const sockaddr_in& w : waiters) commands.reply(w, text);
        waiters.clear();
    };

    auto write_log = [&]() {
        if (log_path.empty() || log_rows.empty()) return;
        if (std::FILE* f = std::fopen(log_path.c_str(), "a")) {
            if (log_header_needed) {
                std::fprintf(f, "t_s,move,kind,base_ms,cmd_speed_mm_s,cmd_radius_mm,left_encoder,"
                                "right_encoder,left_pwm,right_pwm,v_target_mm_s,w_target_deg_s,"
                                "left_mm_s,right_mm_s,gyro_heading_deg,encoder_heading_deg,"
                                "heading_error_deg,nearest_mm,left_room_mm,right_room_mm\n");
                log_header_needed = false;
            }
            for (const LogRow& r : log_rows) {
                std::fprintf(f, "%.3f,%u,%c,%u,%d,%d,%u,%u,%d,%d,%.1f,%.2f,%.1f,%.1f,%.2f,%.2f,%.2f,%u,%u,%u\n",
                             r.t_s, r.move_id, r.kind, r.base_ms, r.cmd_speed_mm_s, r.cmd_radius_mm,
                             r.left_encoder, r.right_encoder, r.left_pwm, r.right_pwm,
                             static_cast<double>(r.v_target_mm_s),
                             static_cast<double>(r.w_target_deg_s),
                             static_cast<double>(r.left_mm_s), static_cast<double>(r.right_mm_s),
                             static_cast<double>(r.gyro_heading_deg),
                             static_cast<double>(r.encoder_heading_deg),
                             static_cast<double>(r.heading_error_deg), r.nearest_mm, r.left_room_mm,
                             r.right_room_mm);
            }
            std::fclose(f);
        }
        log_rows.clear();
    };

    // End the running move now. `latch` keeps the robot from moving again
    // until a clear.
    auto stop_move = [&](const std::string& why, bool latch, core::TimeNs now) {
        const control::MoveKind kind = active_kind;
        motion.abort();
        const auto report = motion.take_report();
        send(port, {});
        last_cmd = {};
        want = {};
        zero_until = now + kSettleNs;
        if (latch && fault.empty()) {
            fault = why;
            fault_bits = active_fault_bits();
        }
        const std::string text = format(
            "stopped %u %s got=%.3f reason=%s%s", move_id, kind_name(kind),
            report ? report->achieved : 0.0, why.c_str(),
            latch ? " -- locked until cleared" : "");
        std::printf("%s\n", text.c_str());
        tell_waiters(text);
        if (have_pending) {
            commands.reply(pending.from, "refused the move before it was stopped: " + why);
            have_pending = false;
        }
        active_kind = control::MoveKind::None;
    };

    // Try to start (or extend, or line up) a move. Returns the answer for
    // whoever asked.
    auto try_start = [&](const Request& request, core::TimeNs now, bool from_queue) -> std::string {
        const bool forward = request.kind == control::MoveKind::Forward;
        if (!fault.empty()) return "refused locked after a safety stop (" + fault + "); needs a clear";
        if (const char* block = block_reason(now)) return std::string("refused ") + block;
        if (motion_used_s >= budget_s) {
            return format("refused the %.0f s motion budget is used up", budget_s);
        }
        if (forward) {
            if (!(request.amount > 0.0) || request.amount > kMaxStepM + 1e-9) {
                return format("refused forward is more than 0 and at most %.2f m", kMaxStepM);
            }
            if (const std::string why = watcher_reason(now); !why.empty()) return "refused " + why;
        } else if (!(std::abs(request.amount) > 0.0) || std::abs(request.amount) > kMaxTurnDeg) {
            return format("refused a turn is at most %.0f degrees either way, and not 0", kMaxTurnDeg);
        }

        const bool was_busy = motion.busy();
        const auto result = forward ? motion.start_forward(request.amount)
                                    : motion.start_turn(request.amount);
        switch (result) {
            case control::MotionExecutor::Start::Started:
                if (!was_busy) drive.reset();
                ++move_id;
                active_kind = request.kind;
                waiters.assign(1, request.from);
                std::printf("move %u: %s %.3f\n", move_id, kind_name(request.kind), request.amount);
                return format("accepted %u", move_id);
            case control::MotionExecutor::Start::Extended:
                if (waiters.size() < 8) waiters.push_back(request.from);
                std::printf("move %u: extended by up to %.3f, %.3f to go\n", move_id,
                            request.amount, motion.to_go());
                return format("accepted %u extended to_go=%.3f", move_id, motion.to_go());
            case control::MotionExecutor::Start::Busy:
                if (from_queue || have_pending) return "refused busy (one move is already waiting)";
                pending = request;
                have_pending = true;
                return "queued";
            case control::MotionExecutor::Start::NotReady:
                return "refused not ready yet";
            case control::MotionExecutor::Start::BadAmount:
                break;
        }
        return forward ? format("refused there is already %.2f m to go, the most allowed", kMaxStepM)
                       : std::string("refused bad amount");
    };

    control::BaseState state{};
    control::DriveStatus status{};

    // Lets other processes (the live viewer's bridge) watch: each packet's
    // state is copied into shared memory. If that cannot be set up, or
    // another program already publishes there, driving carries on without it.
    telemetry::BasePublisher telemetry;
    if (!telemetry.open()) std::printf("note: not publishing telemetry (shared memory /tb_base is not available)\n");

    std::printf("listening to the base for %.1f s...\n",
                static_cast<double>(kListenNs) / core::kNsPerSec);

    while (!g_stop) {
        const long n = port.read_some(rx, 20);
        const core::TimeNs now = core::now_ns();
        clearance.poll(now);
        if (n < 0) {
            std::printf("serial port error: exiting\n");
            exit_code = 1;
            break;
        }

        int packets = 0;
        for (long i = 0; i < n; ++i) {
            if (!parser.push(rx[static_cast<std::size_t>(i)])) continue;
            const kobuki::Feedback fb = kobuki::decode_feedback(parser.payload());
            if (!fb.has_basic) continue;
            last = fb;
            have_first = true;
            last_packet = now;
            ++packets;
            drive.observe(fb, last_cmd.speed_mm_s == 0);
        }

        // ---- Start-up: hear the base before anything else ----
        if (!ready) {
            if (now - start < kListenNs) continue;
            if (!have_first) {
                std::printf("the base is silent: exiting\n");
                exit_code = 1;
                break;
            }
            if (!start_stop_guard(port)) {
                std::printf("could not start the stop guard: exiting\n");
                exit_code = 1;
                break;
            }
            std::printf("base is talking: %.1f V, wheel drop L=%d R=%d, cliff=%d%d%d, raw gyro %s\n",
                        last.basic.battery_decivolts / 10.0,
                        (last.basic.wheel_drop & kobuki::wheel_drop::kLeft) ? 1 : 0,
                        (last.basic.wheel_drop & kobuki::wheel_drop::kRight) ? 1 : 0,
                        (last.basic.cliff & kobuki::cliff::kLeft) ? 1 : 0,
                        (last.basic.cliff & kobuki::cliff::kCenter) ? 1 : 0,
                        (last.basic.cliff & kobuki::cliff::kRight) ? 1 : 0,
                        last.has_raw_gyro ? "present" : "ABSENT (heading from the encoders)");
            std::printf("ready on port %d: %s, %s, speed %.3f m/s, budget %.0f s\n", cmd_port,
                        on_floor ? "on the floor" : "wheels off the floor",
                        needs_clearance ? "forward moves obey the obstacle watcher"
                                        : "NO obstacle watcher",
                        speed, budget_s);
            ready = true;
        }

        // A press of stop also locks: the armed marker goes.
        if (!armed_file.empty() && file_exists(stop_file)) ::unlink(armed_file.c_str());

        // ---- Reasons to stop a running move ----
        if (motion.busy()) {
            if (const char* block = block_reason(now)) {
                stop_move(block, true, now);
            } else if (drive.stalled()) {
                stop_move("a wheel is not turning (stalled, or its encoder stopped counting)", true, now);
            } else if (drive.overspeed()) {
                stop_move("a wheel is running faster than asked", true, now);
            } else if (motion.kind() == control::MoveKind::Forward &&
                       !watcher_reason(now).empty()) {
                stop_move(watcher_reason(now), false, now);
            } else if (motion_used_s >= budget_s) {
                stop_move(format("the %.0f s motion budget is used up", budget_s), false, now);
            }
        }

        // ---- Commands ----
        std::string text;
        sockaddr_in from{};
        bool quit = false;
        while (commands.receive(text, from)) {
            char word[16] = {};
            double amount = 0.0;
            const int fields = std::sscanf(text.c_str(), "%15s %lf", word, &amount);
            const std::string w = word;
            if ((w == "fwd" || w == "turn") && fields == 2 && std::isfinite(amount)) {
                Request request;
                request.kind = (w == "fwd") ? control::MoveKind::Forward : control::MoveKind::Turn;
                request.amount = amount;
                request.from = from;
                commands.reply(from, try_start(request, now, false));
            } else if (w == "stop" && fields == 1) {
                if (motion.busy()) stop_move("stop asked for", false, now);
                commands.reply(from, "ok stopped");
            } else if (w == "clear" && fields == 1) {
                if (const char* block = block_reason(now)) {
                    commands.reply(from, std::string("refused still present: ") + block);
                } else {
                    if (!fault.empty()) std::printf("cleared: %s\n", fault.c_str());
                    fault.clear();
                    fault_bits = 0;
                    commands.reply(from, "ok cleared");
                }
            } else if (w == "status" && fields == 1) {
                const char* block = block_reason(now);
                const control::ClearanceMessage& m = clearance.last();
                commands.reply(
                    from,
                    format("status state=%s to_go=%.3f fault=[%s] blocked=[%s] heading_by=%s "
                           "heading_error=%+.2f gyro_offset=%+.3f battery=%.1fV used=%.1f/%.0fs "
                           "moves=%d watcher=%s nearest=%dmm left=%dmm right=%dmm sides=%s",
                           motion.busy() ? kind_name(motion.kind()) : "idle", motion.to_go(),
                           fault.c_str(), block ? block : "", source_name(motion.source()),
                           motion.heading_error_deg(), drive.gyro().bias_deg_s(),
                           last.basic.battery_decivolts / 10.0, motion_used_s, budget_s, moves_done,
                           !needs_clearance ? "off"
                                            : !clearance.fresh(now) ? "silent"
                                                                    : m.clear ? "clear" : "blocked",
                           m.nearest_mm, m.left_mm, m.right_mm,
                           clearance.has_sides() ? "yes" : "no"));
            } else if (w == "quit" && fields == 1) {
                commands.reply(from, "ok quitting");
                quit = true;
            } else {
                commands.reply(from, "refused unknown command (fwd M, turn DEG, stop, status, clear, quit)");
            }
        }
        if (quit) break;

        // ---- One control step per packet (the newest, if several arrived) ----
        if (packets > 0) {
            ++tick_count;

            const control::WheelOdometry& wheels = drive.wheels();
            control::MotionInput in;
            in.dt_s = wheels.dt_s();
            in.distance_m = wheels.distance_m();
            in.v_m_s = wheels.v_m_s();
            in.encoder_heading_deg = (wheels.right_distance_m() - wheels.left_distance_m()) /
                                     kobuki::kWheelBaseM * kDegPerRad;
            in.gyro_heading_deg = drive.gyro().heading_deg();
            in.gyro_ok = drive.gyro().calibrated() && drive.gyro().gyro_present();
            in.stationary = wheels.stationary();
            want = motion.update(in);

            if (const auto report = motion.take_report()) {
                const bool reached = report->end == control::MoveEnd::Reached;
                const std::string text2 = format(
                    "%s %u %s asked=%.3f got=%.3f heading_error=%+.2f encoders_turned=%+.2f "
                    "by=%s time=%.1f touch_ups=%d%s used=%.1f/%.0fs",
                    reached ? "done" : "stopped", move_id, kind_name(report->kind),
                    report->requested, report->achieved, report->heading_error_deg,
                    report->encoder_turn_deg, source_name(report->source), report->seconds,
                    report->touch_ups, report->reanchored ? " heading_restarted" : "",
                    motion_used_s, budget_s);
                if (reached) {
                    ++moves_done;
                    std::printf("%s\n", text2.c_str());
                    tell_waiters(text2);
                    active_kind = control::MoveKind::None;
                    zero_until = now + kSettleNs / 2;
                } else {
                    // Took far too long, or the encoders and the gyro disagree
                    // about a turn: something is wrong, do not carry on.
                    const char* why = report->end == control::MoveEnd::Overran
                                          ? "the encoders say the turn went too far (gyro not responding?)"
                                          : "the move took far too long";
                    if (fault.empty()) {
                        fault = why;
                        fault_bits = active_fault_bits();
                    }
                    const std::string failed = text2 + " reason=" + why + " -- locked until cleared";
                    std::printf("%s\n", failed.c_str());
                    tell_waiters(failed);
                    if (have_pending) {
                        commands.reply(pending.from, std::string("refused the move before it failed: ") + why);
                        have_pending = false;
                    }
                    active_kind = control::MoveKind::None;
                    zero_until = now + kSettleNs;
                }
                write_log();
            }
            if (!motion.busy() && have_pending) {
                have_pending = false;
                const std::string answer = try_start(pending, now, true);
                // "accepted" was not sent when it was queued; the final
                // answer goes to whoever asked either way.
                if (answer.rfind("accepted", 0) != 0) commands.reply(pending.from, answer);
                // The planner gives its first output on the next packet.
            }

            kobuki::BaseControl cmd{};
            control::DriveCommand wire{};
            const bool sending = motion.busy() || now < zero_until;
            if (motion.busy()) {
                // Each wheel's command is capped at kMaxSpeed here, and again
                // on the wire value below.
                wire = drive.correct(want.v_m_s, want.w_rad_s, kMaxSpeed);
                cmd = kobuki::to_base_control(wire.v_m_s, wire.w_rad_s);
                const auto cap = static_cast<std::int16_t>(std::lround(kMaxSpeed * 1000.0));
                cmd.speed_mm_s =
                    std::clamp<std::int16_t>(cmd.speed_mm_s, static_cast<std::int16_t>(-cap), cap);
            }
            if (sending) {
                send(port, cmd);
                if (cmd.speed_mm_s != 0) motion_used_s += std::clamp(in.dt_s, 0.0, 0.1);
                max_wire_mm_s = std::max(max_wire_mm_s, std::abs(static_cast<int>(cmd.speed_mm_s)));
            }
            last_cmd = cmd;

            // ---- What happened in this step, for anyone who wants to look ----
            state.stamp_ns = now;
            state.tick = tick_count;
            state.link_ok = true;
            state.sensors = last.basic;
            if (last.has_inertial) state.inertial = last.inertial;
            state.faults_active = active_fault_bits();
            // What was active when the latch was set; DriveStatus::faulted is
            // the flag to go by (not every reason has a bit).
            state.faults_latched = fault.empty() ? std::uint16_t{0} : fault_bits;
            state.command_stale = false;
            state.v_out_m_s = want.v_m_s;
            state.w_out_rad_s = want.w_rad_s;
            state.v_wire_m_s = wire.v_m_s;
            state.w_wire_rad_s = wire.w_rad_s;
            state.wire_command = cmd;
            state.speed_feedback_ok = wheels.valid();
            state.v_measured_m_s = wheels.v_m_s();
            state.w_measured_rad_s = wheels.w_rad_s();
            state.distance_m = wheels.distance_m();
            state.gyro_calibrated = drive.gyro().calibrated();
            state.gyro_bias_deg_s = drive.gyro().bias_deg_s();
            state.heading_deg = drive.gyro().heading_deg();

            const control::ClearanceMessage& m = clearance.last();
            status.move_id = move_id;
            status.kind = motion.kind();
            status.phase = motion.phase();
            status.heading_source = motion.source();
            status.heading_setpoint_deg = motion.setpoint_deg();
            status.heading_error_deg = motion.heading_error_deg();
            status.to_go = motion.to_go();
            status.locked = file_exists(stop_file) || (!armed_file.empty() && !file_exists(armed_file));
            status.faulted = !fault.empty();
            status.motion_used_s = motion_used_s;
            status.motion_budget_s = budget_s;
            status.watcher_used = needs_clearance;
            status.watcher_fresh = clearance.fresh(now);
            status.watcher_clear = clearance.clear(now);
            status.watcher_has_sides = clearance.has_sides();
            status.nearest_mm = m.nearest_mm;
            status.left_mm = m.left_mm;
            status.right_mm = m.right_mm;

            // TELEMETRY HOOK: `state` (control::BaseState) and `status`
            // (control::DriveStatus) are complete for this packet here.
            // distance_m and heading_deg are never reset while the program runs.
            // A copy into shared memory: no system call, no lock, no waiting.
            telemetry.publish(state, status);

            if (sending && !log_path.empty() && log_rows.size() < kMaxLogRows) {
                log_rows.push_back(
                    {static_cast<double>(now - start) / core::kNsPerSec, move_id,
                     active_kind == control::MoveKind::Turn ? 't' : 'f', last.basic.timestamp_ms,
                     cmd.speed_mm_s, cmd.radius_mm, last.basic.left_encoder,
                     last.basic.right_encoder, last.basic.left_pwm, last.basic.right_pwm,
                     static_cast<float>(want.v_m_s * 1000.0),
                     static_cast<float>(want.w_rad_s * kDegPerRad),
                     static_cast<float>(wheels.left_m_s() * 1000.0),
                     static_cast<float>(wheels.right_m_s() * 1000.0),
                     static_cast<float>(in.gyro_heading_deg),
                     static_cast<float>(in.encoder_heading_deg),
                     static_cast<float>(motion.heading_error_deg()), m.nearest_mm, m.left_mm,
                     m.right_mm});
            }
        }
        if (!motion.busy() && now >= zero_until) write_log();
    }

    send_stop(port);  // always, whatever ended the loop
    if (motion.busy()) {
        tell_waiters(format("stopped %u %s reason=the drive program is exiting", move_id,
                            kind_name(active_kind)));
    }
    write_log();
    std::printf("exiting: %d moves done, %.1f of %.0f s of motion used, highest speed sent "
                "%d mm/s (cap %.0f), packets ok %llu, checksum errors %llu\n",
                moves_done, motion_used_s, budget_s, max_wire_mm_s, kMaxSpeed * 1000.0,
                static_cast<unsigned long long>(parser.frames_ok()),
                static_cast<unsigned long long>(parser.checksum_errors()));
    return exit_code;
}

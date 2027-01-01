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
//   vel V W        steer by hand: forward V m/s and turn W degrees/s (+ is
//                  left) until told otherwise. Good for 300 ms only, so it
//                  has to be repeated (tools/teleop_server.cpp does, while a
//                  key is held). "vel 0 0" slows to a stop. See below.
//   line METRES [OFFSET]   follow a straight line with LQR (see below)
//   arc RADIUS DEGREES     follow an arc with LQR, + is to the left
//   lqr [Y_TOL HEADING_TOL]   what LQR counts as a large error from now on, in
//                  metres and degrees (as --lqr-y-tol, --lqr-heading-tol); alone
//                  it says what they are, and the gains they give on a line
//   follow [lqr | mpc [SWING_DEG [LAG_S]]]   which controller steers the paths
//                  from now on (as --follow, --mpc-swing, --mpc-lag); alone it
//                  says which. See below
//   follow nn lqr | follow nn mpc [SWING_DEG [LAG_S]]   a neural network trained
//                  to answer like that controller steers instead (needs
//                  --policy-dir). See below
//   follow nn dpc [SWING_DEG]   a neural network trained by driving a model of
//                  the robot steers (needs --policy-dir). See below
//   stop           end the current move now
//   status         one line about everything
//   clear          allow moves again after a safety stop (the operator's call)
//   quit           stop and exit
//
// One more move can wait in line behind the running one.
//
// Steering by hand (control/manual_drive.hpp) is a second way to drive beside
// the moves. One at a time: "vel" is refused while a move runs or waits, and
// moves are refused while a person steers. Every stop listed below applies to
// it unchanged. On top of that:
//   * it stops at once when no "vel" has arrived for 300 ms;
//   * any forward speed needs the obstacle watcher's "clear", like a forward
//     move. Turning on the spot does not, like a turn;
//   * there is no reverse;
//   * each wheel stays within --speed, and changes speed gradually.
// What is published and recorded as the commanded speed while steering by
// hand is the person's command after those limits, not the small heading
// correction added on straights. --log has both.
//
// Following a path (control/path_follower.hpp) is a third way to drive. "line"
// lays a straight line ahead of the robot, parallel to where it points and
// OFFSET metres to its left (negative: right, default 0, at most 0.20), and
// the robot steers onto it and along it: sideways error and heading error
// in, turn rate out, with gains from LQR. "line" or "arc" sent while a path
// is being followed adds a piece to its end. One at a time with the other
// two ways to drive. Every stop listed below applies unchanged, and it needs
// the obstacle watcher's "clear" throughout, like a forward move. One thing
// differs: when the watcher says "not clear" or goes silent, the robot stops
// at once as always, but the path is kept for up to 10 s, and followed again
// from where the robot stands when the watcher says "clear". A path is long,
// and the watcher loses the lab's dark carpet for a second now and then;
// LQR does not mind where it starts from. It drives
// slower than a move (each wheel between the creep speed and --speed, so
// 0.0375 m/s by default), but further in one go: up to 2 m may lie ahead.
// It also stops, and locks, when the robot is more than 0.40 m or 80 degrees
// off the path. --lqr-y-tol and --lqr-heading-tol set what LQR counts as a
// large error (0.05 m, 20 degrees): smaller is keener.
//
// Two controllers can steer along a path. LQR is the one described above.
// MPC (control/path_mpc.hpp, "follow mpc") has the same model, the same
// weights and the same cost, but plans the next 6 s again on every packet
// with the limits written into the plan: the turn rate there is, and how far
// the nose may swing off the path's direction (SWING_DEG, 1 to 80, 40 unless
// said). It also sees the path's bends coming. Nothing else changes: the
// same wheel limits, the same stops, the same waiting for the watcher. If
// the plan is not ready in time for a packet, LQR steers that packet, and
// the path's summary counts how often that happened.
//
// LAG_S (0 to 0.6, 0 unless said) tells MPC's plan how late the robot's
// turning is. With 0 the plan takes a turn rate as had the moment it is asked
// for, which is how MPC was first driven on the robot; the nose then went
// half a degree past SWING_DEG on the floor. 0.26 is what six floor runs
// measured. See "The turning lag" in control/path_follower.hpp.
//
// A neural network can steer in place of either ("follow nn lqr", "follow nn
// mpc"): control/path_policy.hpp. It was trained to give the turn rate that
// controller gives, and takes only its place in working out the turn rate:
// the wheel limits, every stop, the watcher and giving up when lost are the
// same code as before. --policy-dir DIR names the folder with
// path_policy_lqr.txt, path_policy_mpc.txt and path_policy_dpc.txt (models/ in
// the repository); they are read once at the start, and "follow nn" is
// refused for one that is not there.
// A network steers only with the speed, turn rate limit, weights and swing
// limit it was trained for, and "follow nn" says so if they differ. A packet
// where the robot is outside what the network was trained on is steered by
// LQR, and the path's summary counts those (fallbacks=).
//
// "follow nn dpc" is a network that copies nothing: it was trained by
// driving a model of the robot fitted to its own logs, priced with MPC's cost
// and limits (python/dpc, docs/dpc.md). It is path_policy_dpc.txt in the same
// folder, takes the same place under the same checks, and holds SWING_DEG
// like "follow nn mpc". It takes no LAG_S: the model it was trained through
// turns late, so the lag is part of what it learned.
//
// Limits that cannot be changed from the command line:
//   speed     at most 0.10 m/s at the wheel, on the wire too  (kMaxSpeed)
//   one move  at most 0.30 m or 90 degrees
//   one path  at most 2 m ahead at any time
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
// --log FILE appends one CSV row per packet while the robot is being driven.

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
#include <memory>
#include <string>
#include <vector>

#include "control/clearance_message.hpp"
#include "control/drive_corrector.hpp"
#include "control/drive_status.hpp"
#include "control/manual_drive.hpp"
#include "control/messages.hpp"
#include "control/motion_executor.hpp"
#include "control/path_follower.hpp"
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
constexpr double kMaxPathM = 2.0;        // of a path, still ahead
constexpr double kMaxBudgetS = 600.0;
constexpr core::TimeNs kListenNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kLinkTimeoutNs = 100 * core::kNsPerMs;
constexpr core::TimeNs kSettleNs = 500 * core::kNsPerMs;
constexpr core::TimeNs kClearanceTimeoutNs = 300 * core::kNsPerMs;
constexpr core::TimeNs kPathWaitNs = 10 * core::kNsPerSec;  // a path waits this long for the watcher
constexpr double kManualTimeoutS = 0.30;   // a "vel" request is good for this long
constexpr double kMaxTurnRateDegS = 90.0;  // more than any wheel limit allows; catches nonsense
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
    switch (k) {
        case control::MoveKind::Forward: return "fwd";
        case control::MoveKind::Turn: return "turn";
        case control::MoveKind::Manual: return "manual";
        case control::MoveKind::Path: return "path";
        case control::MoveKind::None: break;
    }
    return "none";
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
    char kind;  // 'f' forward, 't' turn, 'm' steered by hand, 'p' following a path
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
    float v_asked_mm_s;    // steered by hand: the person's command; else the same as the target
    float w_asked_deg_s;
    float cross_track_mm;  // following a path: sideways error (+ is left of it), else 0
    float along_mm;        // ... and how far along the path
    // For learning how the robot moves from these logs:
    float x_mm;            // where the robot thinks it is, in the frame it stood in when
    float y_mm;            //   this program started (x ahead, y left); wheels and gyro
    float gyro_rate_deg_s; // turn rate by the gyro, offset removed
    std::uint8_t battery_dv;      // battery, tenths of a volt
    std::uint8_t left_10ma;       // motor currents, 10 mA units (0 if not streamed)
    std::uint8_t right_10ma;
    std::uint16_t fault_bits;     // FaultBits active in this packet (bumper, cliff, ...)
    char state;            // 'r' driving, 'w' stopped and waiting for the watcher, 'z' sending zero
    char follower;         // following a path: 'l' LQR, 'm' MPC, 'n' a network; else '-'
    std::int16_t plan_iterations;  // MPC: solver iterations in this packet, negative if it
                                   //   did not finish and LQR steered
    std::uint16_t step_us;         // following a path: what working out the turn rate took
};
constexpr char kLogHeader[] =
    "t_s,move,kind,base_ms,cmd_speed_mm_s,cmd_radius_mm,left_encoder,"
    "right_encoder,left_pwm,right_pwm,v_target_mm_s,w_target_deg_s,"
    "left_mm_s,right_mm_s,gyro_heading_deg,encoder_heading_deg,"
    "heading_error_deg,nearest_mm,left_room_mm,right_room_mm,"
    "v_asked_mm_s,w_asked_deg_s,cross_track_mm,along_mm,"
    "x_mm,y_mm,gyro_rate_deg_s,battery_dv,left_10ma,right_10ma,"
    "fault_bits,state,follower,plan_iterations,step_us\n";
// Rows are kept in memory and written out whenever the robot comes to rest,
// so the file is never touched in the middle of a drive. A move is short; a
// person steering can use the whole motion budget in one go.
constexpr std::size_t kLogRowsPerSecond = 50;
constexpr std::size_t kLogRowsSpare = 1024;

[[noreturn]] void usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s --port PATH (--wheels-off-floor | --on-floor) "
                 "(--clear-port N | --no-watcher) [--cmd-port N] [--side-min M] "
                 "[--stop-file PATH] [--armed-file PATH] [--budget-s S] [--speed M_PER_S] "
                 "[--lqr-y-tol M] [--lqr-heading-tol DEG] [--follow lqr|mpc] [--mpc-swing DEG] [--mpc-lag S] "
                 "[--policy-dir DIR] [--log FILE]\n"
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
    double lqr_y_tol = 0.05;
    double lqr_heading_tol = 20.0;
    std::string follow = "lqr";
    double mpc_swing = 40.0;
    double mpc_lag = 0.0;
    std::string policy_dir;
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
        else if (arg == "--lqr-y-tol" && i + 1 < argc) lqr_y_tol = std::atof(argv[++i]);
        else if (arg == "--lqr-heading-tol" && i + 1 < argc) lqr_heading_tol = std::atof(argv[++i]);
        else if (arg == "--follow" && i + 1 < argc) follow = argv[++i];
        else if (arg == "--mpc-swing" && i + 1 < argc) mpc_swing = std::atof(argv[++i]);
        else if (arg == "--mpc-lag" && i + 1 < argc) mpc_lag = std::atof(argv[++i]);
        else if (arg == "--policy-dir" && i + 1 < argc) policy_dir = argv[++i];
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
    if (!(lqr_y_tol >= 0.005) || lqr_y_tol > 0.5 || !(lqr_heading_tol >= 2.0) ||
        lqr_heading_tol > 90.0) {
        std::fprintf(stderr, "refusing: --lqr-y-tol must be in [0.005, 0.5] m and "
                             "--lqr-heading-tol in [2, 90] degrees\n");
        return 2;
    }
    if ((follow != "lqr" && follow != "mpc") || !(mpc_swing >= 1.0) || mpc_swing > 80.0 ||
        !(mpc_lag >= 0.0) || mpc_lag > control::PathFollower::kMaxTurnLagS) {
        std::fprintf(stderr, "refusing: --follow is lqr or mpc, --mpc-swing is in [1, 80] degrees, "
                             "--mpc-lag in [0, %.1f] s\n", control::PathFollower::kMaxTurnLagS);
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

    // Steering by hand: same wheel speed limit and speed-up as the moves.
    control::ManualConfig manual_config;
    manual_config.wheel_limit_m_s = speed;
    manual_config.accel_m_s2 = motion_config.accel_m_s2;
    manual_config.creep_m_s = motion_config.creep_m_s;
    manual_config.request_timeout_s = kManualTimeoutS;
    manual_config.heading_kp = motion_config.heading_kp;
    manual_config.heading_authority = motion_config.heading_authority;
    control::ManualDrive manual(manual_config);
    control::ManualOutput manual_out{};
    sockaddr_in manual_from{};            // who is steering: told when it is stopped
    double manual_start_distance = 0.0;
    double manual_start_heading = 0.0;
    // After "stop", a key that is still held down must not start the robot
    // again 50 ms later: nothing but zero is accepted until a zero has come,
    // or the requests have stopped for a while (nobody is holding a key).
    bool stop_holds = false;
    core::TimeNs last_motion_request = 0;

    // Following a path with LQR: each wheel between the creep speed and the
    // moves' speed, so there is turn rate to steer with in both directions.
    control::PathConfig path_config;
    path_config.wheel_max_m_s = speed;
    path_config.wheel_min_m_s = motion_config.creep_m_s;
    path_config.y_tolerance_m = lqr_y_tol;
    path_config.heading_tolerance_deg = lqr_heading_tol;
    path_config.max_length_m = kMaxPathM;
    path_config.controller = follow == "mpc" ? control::PathController::Mpc
                                             : control::PathController::Lqr;
    path_config.mpc.max_swing_deg = mpc_swing;
    path_config.turn_lag_s = mpc_lag;
    control::PathFollower path(path_config);
    // The networks that can steer in LQR's or MPC's place: read now, never
    // while driving. One that is missing or wrong only means that "follow nn"
    // for it is refused.
    const auto policy_lqr = std::make_unique<control::PathPolicy>();
    const auto policy_mpc = std::make_unique<control::PathPolicy>();
    const auto policy_dpc = std::make_unique<control::PathPolicy>();
    // The name a network goes by: in "follow nn NAME", in its file's name and
    // after "nn-" in logs.
    const auto teacher_name = [](control::PolicyTeacher teacher) -> const char* {
        switch (teacher) {
            case control::PolicyTeacher::Lqr: return "lqr";
            case control::PolicyTeacher::Mpc: return "mpc";
            case control::PolicyTeacher::Dpc: return "dpc";
        }
        return "?";
    };
    if (!policy_dir.empty()) {
        for (const control::PolicyTeacher teacher :
             {control::PolicyTeacher::Lqr, control::PolicyTeacher::Mpc, control::PolicyTeacher::Dpc}) {
            const bool dpc = teacher == control::PolicyTeacher::Dpc;
            control::PathPolicy& policy = dpc ? *policy_dpc
                                          : teacher == control::PolicyTeacher::Mpc ? *policy_mpc
                                                                                   : *policy_lqr;
            const std::string file = policy_dir + "/path_policy_" + teacher_name(teacher) + ".txt";
            std::string why;
            if (!policy.load_file(file.c_str(), &why)) {
                std::printf("network: %s not loaded: %s\n", file.c_str(), why.c_str());
            } else if (policy.training().teacher != teacher) {
                std::printf("network: %s not used: it is not the network its name says (%s)\n",
                            file.c_str(), teacher_name(policy.training().teacher));
                policy = control::PathPolicy{};
            } else {
                const control::PolicyTraining& t = policy.training();
                std::printf("network: %s%s from %s, %d numbers, trained for y_tol=%.3f "
                            "heading_tol=%.1f at %.4f m/s%s%s\n",
                            dpc ? "trained through a model of the robot (dpc)" : "copy of ",
                            dpc ? "" : teacher_name(teacher), file.c_str(), policy.parameters(),
                            t.y_tolerance_m, t.heading_tolerance_deg, t.speed_m_s,
                            teacher != control::PolicyTeacher::Lqr
                                ? format(", swing %.0f to %.0f deg", t.min_swing_deg,
                                         t.max_swing_deg).c_str() : "",
                            policy.uses_turn_rate() ? ", given the measured turn rate" : "");
            }
        }
    }
    // What steers, in words: lqr, mpc, nn-lqr, nn-mpc or nn-dpc.
    const auto network_name = [](control::PolicyTeacher teacher) -> const char* {
        switch (teacher) {
            case control::PolicyTeacher::Lqr: return "nn-lqr";
            case control::PolicyTeacher::Mpc: return "nn-mpc";
            case control::PolicyTeacher::Dpc: return "nn-dpc";
        }
        return "?";
    };
    const auto follower_name = [&path, &network_name]() -> const char* {
        switch (path.controller()) {
            case control::PathController::Lqr: return "lqr";
            case control::PathController::Mpc: return "mpc";
            case control::PathController::Network: return network_name(path.policy().training().teacher);
        }
        return "?";
    };
    int path_step_us = 0;                 // what the last path.update() took
    int path_step_max_us = 0;             // ... and the most on this path
    double path_step_sum_us = 0.0;
    int path_steps = 0;
    // Where the robot thinks it is since this program started, for the log.
    double odo_x = 0.0, odo_y = 0.0, odo_heading_deg = 0.0, odo_distance = 0.0;
    bool odo_started = false;
    bool path_waiting = false;            // stopped for the watcher, path kept
    core::TimeNs path_waiting_since = 0;
    int path_waits = 0;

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
    const std::size_t max_log_rows =
        static_cast<std::size_t>(budget_s) * kLogRowsPerSecond + kLogRowsSpare;
    if (!log_path.empty()) log_rows.reserve(max_log_rows);
    // A log left by an older build has other columns: it is moved aside, not
    // added to.
    if (!log_path.empty() && file_exists(log_path)) {
        char first[sizeof(kLogHeader) + 8] = {};
        if (std::FILE* f = std::fopen(log_path.c_str(), "r")) {
            if (std::fgets(first, sizeof(first), f) == nullptr) first[0] = '\0';
            std::fclose(f);
        }
        if (std::string(first) != kLogHeader) {
            const std::string aside = log_path + ".older-columns";
            if (std::rename(log_path.c_str(), aside.c_str()) == 0) {
                std::printf("the log had other columns: moved to %s\n", aside.c_str());
            }
        }
    }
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
                std::fputs(kLogHeader, f);
                log_header_needed = false;
            }
            for (const LogRow& r : log_rows) {
                std::fprintf(f, "%.3f,%u,%c,%u,%d,%d,%u,%u,%d,%d,%.1f,%.2f,%.1f,%.1f,%.2f,%.2f,%.2f,%u,%u,%u,"
                                "%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%u,%u,%u,%u,%c,%c,%d,%u\n",
                             r.t_s, r.move_id, r.kind, r.base_ms, r.cmd_speed_mm_s, r.cmd_radius_mm,
                             r.left_encoder, r.right_encoder, r.left_pwm, r.right_pwm,
                             static_cast<double>(r.v_target_mm_s),
                             static_cast<double>(r.w_target_deg_s),
                             static_cast<double>(r.left_mm_s), static_cast<double>(r.right_mm_s),
                             static_cast<double>(r.gyro_heading_deg),
                             static_cast<double>(r.encoder_heading_deg),
                             static_cast<double>(r.heading_error_deg), r.nearest_mm, r.left_room_mm,
                             r.right_room_mm, static_cast<double>(r.v_asked_mm_s),
                             static_cast<double>(r.w_asked_deg_s),
                             static_cast<double>(r.cross_track_mm),
                             static_cast<double>(r.along_mm), static_cast<double>(r.x_mm),
                             static_cast<double>(r.y_mm), static_cast<double>(r.gyro_rate_deg_s),
                             r.battery_dv, r.left_10ma, r.right_10ma, r.fault_bits, r.state,
                             r.follower, r.plan_iterations, r.step_us);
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
        if (manual.active()) return "refused busy (the robot is being steered by hand)";
        if (path.active()) return "refused busy (the robot is following a path)";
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

    // ---- Steering by hand ----

    auto manual_summary = [&]() {
        return format("%.1f s, %.3f m, turned %+.1f deg", manual.seconds(),
                      drive.wheels().distance_m() - manual_start_distance,
                      drive.gyro().heading_deg() - manual_start_heading);
    };

    // After any end of hand steering: the moves' heading setpoint is stale.
    auto manual_ended = [&](core::TimeNs now, core::TimeNs settle_ns) {
        manual_out = {};
        want = {};
        zero_until = now + settle_ns;
        active_kind = control::MoveKind::None;
        motion.reanchor();
    };

    // Stop hand steering now. `latch` keeps the robot from moving again
    // until a clear.
    auto stop_manual = [&](const std::string& why, bool latch, core::TimeNs now) {
        manual.stop();
        const std::string summary = manual_summary();
        send(port, {});
        last_cmd = {};
        if (latch && fault.empty()) {
            fault = why;
            fault_bits = active_fault_bits();
        }
        const std::string text = format("stopped %u manual %s reason=%s%s", move_id, summary.c_str(),
                                        why.c_str(), latch ? " -- locked until cleared" : "");
        std::printf("%s\n", text.c_str());
        commands.reply(manual_from, text);
        manual_ended(now, kSettleNs);
    };

    // A "vel" request. Returns the answer for whoever asked.
    auto try_manual = [&](double v, double w_deg_s, const sockaddr_in& from,
                          core::TimeNs now) -> std::string {
        const bool zero = v == 0.0 && w_deg_s == 0.0;
        if (zero) {
            // Always allowed: it can only slow the robot down.
            if (manual.active()) (void)manual.request(0.0, 0.0);
            stop_holds = false;
            return "ok vel 0.000 +0.0";
        }
        const bool key_still_held =
            now - last_motion_request <= static_cast<core::TimeNs>(kManualTimeoutS * core::kNsPerSec);
        last_motion_request = now;
        if (stop_holds && key_still_held) {
            return "refused stop was asked for: let go of the keys, then press again";
        }
        stop_holds = false;
        // A refusal while a person is steering must not leave the request
        // before it running: the answer says "not moving", so make it so.
        const auto refuse = [&](const std::string& why, bool latch) {
            if (manual.active()) stop_manual(why, latch, now);
            return "refused " + why;
        };
        if (v < 0.0) return refuse("there is no reverse: nothing looks backwards", false);
        if (std::abs(w_deg_s) > kMaxTurnRateDegS || v > 2.0 * kMaxSpeed) {
            return refuse("that is not a speed this robot drives at", false);
        }
        if (motion.busy() || have_pending) return "refused busy (a move is running or waiting)";
        if (path.active()) return "refused busy (the robot is following a path)";
        if (!fault.empty()) return "refused locked after a safety stop (" + fault + "); needs a clear";
        if (const char* block = block_reason(now)) return refuse(block, true);
        if (motion_used_s >= budget_s) {
            return refuse(format("the %.0f s motion budget is used up", budget_s), false);
        }
        if (v > 0.0) {
            if (const std::string why = watcher_reason(now); !why.empty()) return refuse(why, false);
        }
        if (!ready || tick_count == 0) return "refused not ready yet";

        const bool was_active = manual.active();
        const auto result = manual.request(v, w_deg_s / kDegPerRad);
        if (result == control::ManualDrive::Request::BadNumber ||
            result == control::ManualDrive::Request::NoReverse) {
            return refuse("bad speed", false);
        }
        manual_from = from;
        if (!was_active) {
            drive.reset();
            ++move_id;
            active_kind = control::MoveKind::Manual;
            manual_start_distance = drive.wheels().distance_m();
            manual_start_heading = drive.gyro().heading_deg();
            std::printf("move %u: steered by hand\n", move_id);
        }
        return format("ok vel %.3f %+.1f%s", manual.requested_v_m_s(),
                      manual.requested_w_rad_s() * kDegPerRad,
                      result == control::ManualDrive::Request::Limited ? " limited" : "");
    };

    // ---- Following a path ----

    auto path_summary = [&](const control::PathReport& r) {
        const bool mpc = r.controller == control::PathController::Mpc;
        const bool network = r.controller == control::PathController::Network;
        const bool nn_mpc = network && r.policy_teacher == control::PolicyTeacher::Mpc;
        return format("length=%.3f along=%.3f cross_track=%+.4f heading_error=%+.2f "
                      "largest_cross_track=%.4f at=(%.3f,%+.3f) turned=%+.1f time=%.1f pieces=%d "
                      "by=%s largest_swing=%.1f step_us=%.0f/%d",
                      r.length_m, r.along_m, r.cross_track_m, r.heading_error_deg,
                      r.largest_cross_track_m, r.x_m, r.y_m, r.turned_deg, r.seconds, r.segments,
                      mpc ? "mpc" : network ? network_name(r.policy_teacher) : "lqr",
                      r.largest_swing_deg,
                      path_steps > 0 ? path_step_sum_us / path_steps : 0.0, path_step_max_us) +
               (network ? format(" network_steps=%d fallbacks=%d", r.policy_steps,
                                 r.policy_fallbacks) +
                              (nn_mpc ? format(" lag=%.2f", path.turn_lag_s()) : std::string())
                        : std::string()) +
               (mpc ? format(" plans=%d fallbacks=%d most_iterations=%d lag=%.2f", r.mpc_plans,
                             r.mpc_fallbacks, r.mpc_most_iterations, path.turn_lag_s())
                    : std::string()) +
               (path_waits > 0 ? format(" waited_for_watcher=%d", path_waits) : std::string());
    };

    // After any end of path following: the moves' heading setpoint is stale.
    auto path_ended = [&](core::TimeNs now, core::TimeNs settle_ns) {
        path_waiting = false;
        want = {};
        zero_until = now + settle_ns;
        active_kind = control::MoveKind::None;
        motion.reanchor();
    };

    // Stop following now. `latch` keeps the robot from moving again until a clear.
    auto stop_path = [&](const std::string& why, bool latch, core::TimeNs now) {
        path.abort();
        const auto report = path.take_report();
        send(port, {});
        last_cmd = {};
        if (latch && fault.empty()) {
            fault = why;
            fault_bits = active_fault_bits();
        }
        const std::string text =
            format("stopped %u path %s reason=%s%s", move_id,
                   report ? path_summary(*report).c_str() : "", why.c_str(),
                   latch ? " -- locked until cleared" : "");
        std::printf("%s\n", text.c_str());
        tell_waiters(text);
        path_ended(now, kSettleNs);
    };

    // A "line" or "arc" request. Returns the answer for whoever asked.
    auto try_path = [&](bool arc, double first, double second, const sockaddr_in& from,
                        core::TimeNs now) -> std::string {
        if (manual.active()) return "refused busy (the robot is being steered by hand)";
        if (motion.busy() || have_pending) return "refused busy (a move is running or waiting)";
        if (!fault.empty()) return "refused locked after a safety stop (" + fault + "); needs a clear";
        if (const char* block = block_reason(now)) return std::string("refused ") + block;
        if (motion_used_s >= budget_s) {
            return format("refused the %.0f s motion budget is used up", budget_s);
        }
        if (const std::string why = watcher_reason(now); !why.empty()) return "refused " + why;
        if (!ready || tick_count == 0) return "refused not ready yet";

        const auto result = arc ? path.add_arc(first, second) : path.add_line(first, second);
        switch (result) {
            case control::PathFollower::Add::Started:
                drive.reset();
                ++move_id;
                path_waits = 0;
                path_step_max_us = 0;
                path_step_sum_us = 0.0;
                path_steps = 0;
                active_kind = control::MoveKind::Path;
                waiters.assign(1, from);
                std::printf("move %u: path, %s %.3f %+.3f, at %.4f m/s, turn rate up to %.1f deg/s, "
                            "y_tol=%.3f heading_tol=%.1f, steered by %s\n",
                            move_id, arc ? "arc" : "line", first, second, path.speed_m_s(),
                            path.turn_rate_limit_rad_s() * kDegPerRad, path.y_tolerance_m(),
                            path.heading_tolerance_deg(),
                            path.controller() == control::PathController::Mpc
                                ? format("mpc (swing up to %.1f deg, plans %.1f s ahead, "
                                         "turning lag %.2f s)",
                                         path.max_swing_deg(),
                                         path.mpc().horizon() * path.mpc().config().step_s,
                                         path.turn_lag_s()).c_str()
                            : path.controller() == control::PathController::Network
                                ? (path.policy().training().teacher == control::PolicyTeacher::Mpc
                                       ? format("a network that copies mpc (swing up to %.1f deg, "
                                                "turning lag %.2f s)",
                                                path.max_swing_deg(), path.turn_lag_s())
                                   : path.policy().training().teacher == control::PolicyTeacher::Dpc
                                       ? format("a network trained through a model of the robot, "
                                                "dpc (swing up to %.1f deg)", path.max_swing_deg())
                                       : std::string("a network that copies lqr")).c_str()
                                : "lqr");
                return format("accepted %u", move_id);
            case control::PathFollower::Add::Extended:
                if (waiters.size() < 8) waiters.push_back(from);
                std::printf("move %u: path extended, %s %.3f %+.3f, %.3f to go\n", move_id,
                            arc ? "arc" : "line", first, second, path.to_go_m());
                return format("accepted %u extended to_go=%.3f", move_id, path.to_go_m());
            case control::PathFollower::Add::NotReady:
                return "refused not ready yet";
            case control::PathFollower::Add::TooLong:
                return format("refused a path has at most %.1f m ahead of the robot", kMaxPathM);
            case control::PathFollower::Add::Full:
                return "refused the path has as many pieces as it can hold";
            case control::PathFollower::Add::Ending:
                return "refused the path is already coming to rest";
            case control::PathFollower::Add::NoPolicy:
                return format("refused %s (it was trained for 'lqr %.3f %.0f'%s)",
                              control::describe(path.policy_fit()),
                              path.policy().training().y_tolerance_m,
                              path.policy().training().heading_tolerance_deg,
                              path.policy().training().teacher != control::PolicyTeacher::Lqr
                                  ? format(" and a swing limit of %.0f to %.0f degrees",
                                           path.policy().training().min_swing_deg,
                                           path.policy().training().max_swing_deg).c_str()
                                  : "");
            case control::PathFollower::Add::BadAmount:
                break;
        }
        return arc ? format("refused an arc has a radius of at least %.2f m and turns by at "
                            "most %.0f degrees either way, and not 0",
                            path.smallest_radius_m(), path_config.max_arc_deg)
                   : format("refused a line is longer than 0, and starts at most %.2f m to "
                            "either side (and only the first piece of a path may)",
                            path_config.max_offset_m);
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
        } else if (manual.active()) {
            if (const char* block = block_reason(now)) {
                stop_manual(block, true, now);
            } else if (drive.stalled()) {
                stop_manual("a wheel is not turning (stalled, or its encoder stopped counting)", true, now);
            } else if (drive.overspeed()) {
                stop_manual("a wheel is running faster than asked", true, now);
            } else if (manual.going_forward() && !watcher_reason(now).empty()) {
                stop_manual(watcher_reason(now), false, now);
            } else if (motion_used_s >= budget_s) {
                stop_manual(format("the %.0f s motion budget is used up", budget_s), false, now);
            }
        } else if (path.active()) {
            if (const char* block = block_reason(now)) {
                stop_path(block, true, now);
            } else if (drive.stalled()) {
                stop_path("a wheel is not turning (stalled, or its encoder stopped counting)", true, now);
            } else if (drive.overspeed()) {
                stop_path("a wheel is running faster than asked", true, now);
            } else if (motion_used_s >= budget_s) {
                stop_path(format("the %.0f s motion budget is used up", budget_s), false, now);
            } else if (const std::string why = watcher_reason(now); !why.empty()) {
                // Zero at once, as for a move. The path is kept for a while.
                if (!path_waiting) {
                    path_waiting = true;
                    path_waiting_since = now;
                    ++path_waits;
                    send(port, {});
                    last_cmd = {};
                    want = {};
                    std::printf("move %u: path waiting, %.3f m to go: %s\n", move_id,
                                path.to_go_m(), why.c_str());
                } else if (now - path_waiting_since > kPathWaitNs) {
                    stop_path(why + format(" (waited %.0f s for it to clear)",
                                           static_cast<double>(kPathWaitNs) / core::kNsPerSec),
                              false, now);
                }
            } else if (path_waiting) {
                path_waiting = false;
                drive.reset();
                std::printf("move %u: path carries on after %.1f s, %.3f m to go\n", move_id,
                            static_cast<double>(now - path_waiting_since) / core::kNsPerSec,
                            path.to_go_m());
            }
        }

        // ---- Commands ----
        std::string text;
        sockaddr_in from{};
        bool quit = false;
        while (commands.receive(text, from)) {
            char word[16] = {};
            double amount = 0.0;
            double second = 0.0;
            const int fields = std::sscanf(text.c_str(), "%15s %lf %lf", word, &amount, &second);
            const std::string w = word;
            if (w == "vel" && fields == 3 && std::isfinite(amount) && std::isfinite(second)) {
                commands.reply(from, try_manual(amount, second, from, now));
            } else if ((w == "fwd" || w == "turn") && fields == 2 && std::isfinite(amount)) {
                Request request;
                request.kind = (w == "fwd") ? control::MoveKind::Forward : control::MoveKind::Turn;
                request.amount = amount;
                request.from = from;
                commands.reply(from, try_start(request, now, false));
            } else if (w == "line" && (fields == 2 || fields == 3) && std::isfinite(amount) &&
                       std::isfinite(second)) {
                commands.reply(from, try_path(false, amount, second, from, now));
            } else if (w == "arc" && fields == 3 && std::isfinite(amount) && std::isfinite(second)) {
                commands.reply(from, try_path(true, amount, second, from, now));
            } else if (w == "lqr" && (fields == 1 || fields == 3) && std::isfinite(amount) &&
                       std::isfinite(second)) {
                // Moves nothing: it only changes how the next path is steered.
                std::string said = "ok";
                if (fields == 3) {
                    if (path.active()) {
                        said = "refused busy (the robot is following a path)";
                    } else if (!(amount >= 0.005) || amount > 0.5 || !(second >= 2.0) || second > 90.0 ||
                               !path.set_tolerances(amount, second)) {
                        said = "refused the first is in [0.005, 0.5] m and the second in [2, 90] degrees";
                    }
                }
                if (said == "ok") {
                    const control::LqrGain g = path.gain_for(0.0);
                    said = format("ok lqr y_tol=%.3f heading_tol=%.1f gains on a line: k_y=%.2f (rad/s)/m "
                                  "k_th=%.2f (rad/s)/rad, speed %.4f m/s, turn rate up to %.1f deg/s",
                                  path.y_tolerance_m(), path.heading_tolerance_deg(), g.k_y, g.k_th,
                                  path.speed_m_s(), path.turn_rate_limit_rad_s() * kDegPerRad);
                    if (fields == 3) std::printf("%s\n", said.c_str());
                }
                commands.reply(from, said);
            } else if (w == "follow") {
                // Moves nothing: it only changes what steers the next path.
                char which[16] = {};
                char copied[16] = {};
                double swing = 0.0;
                double lag = 0.0;
                int given = std::sscanf(text.c_str(), "%*s %15s %lf %lf", which, &swing, &lag);
                const std::string name = which;
                std::string said = "ok";
                if (name == "nn") {
                    // "follow nn lqr", "follow nn mpc [SWING_DEG [LAG_S]]" or
                    // "follow nn dpc [SWING_DEG]": the network that copies that
                    // controller, or the one trained through a model of the
                    // robot. Nothing is changed unless all of it can be.
                    given = std::sscanf(text.c_str(), "%*s %*s %15s %lf %lf", copied, &swing, &lag);
                    const std::string teacher = copied;
                    const bool mpc = teacher == "mpc";
                    const bool dpc = teacher == "dpc";
                    const control::PathPolicy& policy = dpc ? *policy_dpc : mpc ? *policy_mpc : *policy_lqr;
                    const double new_swing = given >= 2 ? swing : path.max_swing_deg();
                    if (path.active()) {
                        said = "refused busy (the robot is following a path)";
                    } else if ((!mpc && !dpc && teacher != "lqr") || (given >= 2 && !mpc && !dpc) ||
                               (given >= 2 && (!(swing >= 1.0) || swing > 80.0)) ||
                               (given == 3 &&
                                (dpc || !(lag >= 0.0) || lag > control::PathFollower::kMaxTurnLagS))) {
                        said = "refused it is 'follow nn lqr', 'follow nn mpc [SWING_DEG [LAG_S]]' or "
                               "'follow nn dpc [SWING_DEG]', the swing in [1, 80] degrees, the lag in "
                               "[0, 0.6] s";
                    } else if (!policy.loaded()) {
                        said = format("refused no network %s is loaded (kobuki_drive "
                                      "--policy-dir DIR, with path_policy_%s.txt in DIR)",
                                      dpc ? "trained through a model of the robot"
                                          : ("that copies " + teacher).c_str(),
                                      teacher.c_str());
                    } else if (const control::PolicyFit fit = path.policy_fit(policy, new_swing);
                               fit != control::PolicyFit::Ok) {
                        const control::PolicyTraining& t = policy.training();
                        said = format("refused %s: it was trained for 'lqr %.3f %.0f'%s, at %.4f m/s "
                                      "with a turn rate up to %.1f deg/s",
                                      control::describe(fit), t.y_tolerance_m, t.heading_tolerance_deg,
                                      mpc || dpc ? format(" and a swing limit of %.0f to %.0f degrees",
                                                          t.min_swing_deg, t.max_swing_deg).c_str() : "",
                                      t.speed_m_s, t.turn_limit_rad_s * kDegPerRad);
                    } else {
                        if (given >= 2) (void)path.set_max_swing_deg(swing);
                        if (given == 3) (void)path.set_turn_lag_s(lag);
                        (void)path.set_policy(policy);
                        (void)path.set_controller(control::PathController::Network);
                    }
                } else if (given >= 1) {
                    const bool mpc = name == "mpc";
                    if (path.active()) {
                        said = "refused busy (the robot is following a path)";
                    } else if ((!mpc && name != "lqr") || (given >= 2 && !mpc) ||
                               (given >= 2 && (!(swing >= 1.0) || swing > 80.0)) ||
                               (given == 3 &&
                                (!(lag >= 0.0) || lag > control::PathFollower::kMaxTurnLagS))) {
                        said = "refused it is 'follow lqr', 'follow mpc [SWING_DEG [LAG_S]]', 'follow nn lqr', "
                               "'follow nn mpc [SWING_DEG [LAG_S]]' or 'follow nn dpc [SWING_DEG]', the "
                               "swing in [1, 80] degrees, the lag in [0, 0.6] s";
                    } else {
                        if (given >= 2) (void)path.set_max_swing_deg(swing);
                        if (given == 3) (void)path.set_turn_lag_s(lag);
                        (void)path.set_controller(mpc ? control::PathController::Mpc
                                                      : control::PathController::Lqr);
                    }
                }
                if (said == "ok") {
                    const control::MpcConfig& c = path.mpc().config();
                    said = path.controller() == control::PathController::Mpc
                               ? format("ok follow=mpc swing=%.1f lag=%.2f plans %d steps of %.2f s (%.1f s ahead), "
                                        "y_tol=%.3f heading_tol=%.1f, turn rate up to %.1f deg/s",
                                        path.max_swing_deg(), path.turn_lag_s(),
                                        path.mpc().horizon(), c.step_s,
                                        path.mpc().horizon() * c.step_s, path.y_tolerance_m(),
                                        path.heading_tolerance_deg(),
                                        path.turn_rate_limit_rad_s() * kDegPerRad)
                           : path.controller() == control::PathController::Network
                               ? (path.policy().training().teacher == control::PolicyTeacher::Dpc
                                      ? format("ok follow=nn-dpc a network of %d numbers trained through "
                                               "a model of the robot, swing=%.1f",
                                               path.policy().parameters(), path.max_swing_deg())
                                      : format("ok follow=%s a network of %d numbers trained to answer "
                                               "like %s",
                                               follower_name(), path.policy().parameters(),
                                               follower_name() + 3)) +
                                     (path.policy().training().teacher == control::PolicyTeacher::Mpc
                                          ? format(", swing=%.1f lag=%.2f", path.max_swing_deg(),
                                                   path.turn_lag_s())
                                          : std::string()) +
                                     format(", y_tol=%.3f heading_tol=%.1f, turn rate up to %.1f deg/s",
                                            path.y_tolerance_m(), path.heading_tolerance_deg(),
                                            path.turn_rate_limit_rad_s() * kDegPerRad) +
                                     (path.policy_fit() == control::PolicyFit::Ok
                                          ? std::string()
                                          : format(" -- BUT a path will be refused: %s",
                                                   control::describe(path.policy_fit())))
                               : format("ok follow=lqr y_tol=%.3f heading_tol=%.1f", path.y_tolerance_m(),
                                        path.heading_tolerance_deg());
                    if (given >= 1) std::printf("%s\n", said.c_str());
                }
                commands.reply(from, said);
            } else if (w == "stop" && fields == 1) {
                if (motion.busy()) stop_move("stop asked for", false, now);
                if (manual.active()) stop_manual("stop asked for", false, now);
                if (path.active()) stop_path("stop asked for", false, now);
                stop_holds = true;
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
                           "moves=%d watcher=%s nearest=%dmm left=%dmm right=%dmm sides=%s "
                           "cross_track=%+.4f path_heading_error=%+.2f follow=%s",
                           manual.active() ? "manual"
                               : path.active() ? (path_waiting ? "path-waiting" : "path")
                               : motion.busy() ? kind_name(motion.kind()) : "idle",
                           path.active() ? path.to_go_m() : motion.to_go(),
                           fault.c_str(), block ? block : "", source_name(motion.source()),
                           motion.heading_error_deg(), drive.gyro().bias_deg_s(),
                           last.basic.battery_decivolts / 10.0, motion_used_s, budget_s, moves_done,
                           !needs_clearance ? "off"
                                            : !clearance.fresh(now) ? "silent"
                                                                    : m.clear ? "clear" : "blocked",
                           m.nearest_mm, m.left_mm, m.right_mm,
                           clearance.has_sides() ? "yes" : "no",
                           path.active() ? path.cross_track_m() : 0.0,
                           path.active() ? path.heading_error_deg() : 0.0,
                           follower_name()));
            } else if (w == "quit" && fields == 1) {
                commands.reply(from, "ok quitting");
                quit = true;
            } else {
                commands.reply(from, "refused unknown command (fwd M, turn DEG, vel M_PER_S DEG_PER_S, "
                                     "line M [OFFSET_M], arc RADIUS_M DEG, lqr [Y_TOL_M HEADING_TOL_DEG], "
                                     "follow [lqr | mpc [SWING_DEG [LAG_S]] | nn lqr | nn mpc [SWING_DEG [LAG_S]] | nn dpc [SWING_DEG]], "
                                     "stop, status, clear, quit)");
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

            // Where the robot thinks it is: the distance just rolled, along
            // the mean of the heading before and after.
            {
                const double heading = (in.gyro_ok && on_floor) ? in.gyro_heading_deg
                                                                : in.encoder_heading_deg;
                if (odo_started) {
                    const double mid = 0.5 * (odo_heading_deg + heading) / kDegPerRad;
                    odo_x += (in.distance_m - odo_distance) * std::cos(mid);
                    odo_y += (in.distance_m - odo_distance) * std::sin(mid);
                }
                odo_heading_deg = heading;
                odo_distance = in.distance_m;
                odo_started = true;
            }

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
            // ---- Steering by hand ----
            if (manual.active()) {
                control::ManualInput hand;
                hand.dt_s = in.dt_s;
                hand.heading_deg = in.gyro_heading_deg;
                hand.heading_ok = in.gyro_ok && on_floor;  // propped up, the body does not turn
                hand.stationary = in.stationary;
                manual_out = manual.update(hand);
                want = {.v_m_s = manual_out.v_m_s, .w_rad_s = manual_out.w_rad_s};
                if (const auto ended = manual.take_end()) {
                    const std::string summary = manual_summary();
                    if (*ended == control::ManualEnd::TimedOut) {
                        // Keys let go without a word, the page closed, the
                        // network gone: all look like this. Zero goes out
                        // just below, on this same packet.
                        const std::string text3 = format(
                            "stopped %u manual %s reason=no steering command for %.0f ms", move_id,
                            summary.c_str(), kManualTimeoutS * 1000.0);
                        std::printf("%s\n", text3.c_str());
                        commands.reply(manual_from, text3);
                        manual_ended(now, kSettleNs);
                    } else {
                        ++moves_done;
                        std::printf("done %u manual %s used=%.1f/%.0fs\n", move_id, summary.c_str(),
                                    motion_used_s, budget_s);
                        manual_ended(now, kSettleNs / 2);
                    }
                    write_log();
                }
            }

            // ---- Following a path ----
            if (path.active()) {
                control::PathInput along;
                along.dt_s = in.dt_s;
                along.distance_m = in.distance_m;
                // Propped up, the body does not turn: the encoders stand in.
                along.heading_deg = (in.gyro_ok && on_floor) ? in.gyro_heading_deg
                                                             : in.encoder_heading_deg;
                along.stationary = in.stationary;
                const core::TimeNs before = core::now_ns();
                const control::PathOutput steer = path.update(along);
                path_step_us = static_cast<int>(
                    std::min<core::TimeNs>((core::now_ns() - before) / 1000, 60000));
                path_step_max_us = std::max(path_step_max_us, path_step_us);
                path_step_sum_us += path_step_us;
                ++path_steps;
                want = {.v_m_s = steer.v_m_s, .w_rad_s = steer.w_rad_s};
                if (path_waiting) want = {};   // stopped for the watcher; still knows where it is
                if (const auto report = path.take_report()) {
                    const std::string summary = path_summary(*report);
                    if (report->end == control::PathEnd::Reached) {
                        ++moves_done;
                        const std::string text4 = format("done %u path %s used=%.1f/%.0fs", move_id,
                                                         summary.c_str(), motion_used_s, budget_s);
                        std::printf("%s\n", text4.c_str());
                        tell_waiters(text4);
                        path_ended(now, kSettleNs / 2);
                    } else {
                        // Far off the path, or far too long on it: something
                        // is wrong, do not carry on.
                        const char* why = report->end == control::PathEnd::Lost
                                              ? "the robot is too far from the path"
                                              : "the path took far too long";
                        if (fault.empty()) {
                            fault = why;
                            fault_bits = active_fault_bits();
                        }
                        const std::string text4 =
                            format("stopped %u path %s reason=%s -- locked until cleared", move_id,
                                   summary.c_str(), why);
                        std::printf("%s\n", text4.c_str());
                        tell_waiters(text4);
                        path_ended(now, kSettleNs);
                    }
                    write_log();
                }
            } else {
                // Keeps the follower's idea of where the wheels are up to date.
                (void)path.update({.dt_s = in.dt_s, .distance_m = in.distance_m,
                                   .heading_deg = (in.gyro_ok && on_floor) ? in.gyro_heading_deg
                                                                           : in.encoder_heading_deg,
                                   .stationary = in.stationary});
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
            const bool driving = motion.busy() || manual.active() || path.active();
            const bool sending = driving || now < zero_until;
            if (driving) {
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
            // Steered by hand, the published command is the person's own
            // (after limits and ramps), not the heading correction: this
            // is what a recording uses as the label.
            const double v_asked = manual.active() ? manual_out.v_label_m_s : want.v_m_s;
            const double w_asked = manual.active() ? manual_out.w_label_rad_s : want.w_rad_s;
            state.v_out_m_s = v_asked;
            state.w_out_rad_s = w_asked;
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
            if (manual.active()) {
                status.kind = control::MoveKind::Manual;
                status.phase = control::MovePhase::Running;
                status.heading_error_deg = manual.heading_error_deg();  // 0 unless holding a straight
                status.heading_setpoint_deg = drive.gyro().heading_deg() + status.heading_error_deg;
            }
            if (path.active()) {
                status.kind = control::MoveKind::Path;
                status.phase = path.settling() ? control::MovePhase::Settling
                                               : control::MovePhase::Running;
                status.heading_error_deg = -path.heading_error_deg();  // setpoint minus heading
                status.heading_setpoint_deg = drive.gyro().heading_deg() + status.heading_error_deg;
                status.to_go = path.to_go_m();
            }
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

            if (sending && !log_path.empty() && log_rows.size() < max_log_rows) {
                log_rows.push_back(
                    {static_cast<double>(now - start) / core::kNsPerSec, move_id,
                     active_kind == control::MoveKind::Turn ? 't'
                         : active_kind == control::MoveKind::Manual ? 'm'
                         : active_kind == control::MoveKind::Path ? 'p' : 'f',
                     last.basic.timestamp_ms,
                     cmd.speed_mm_s, cmd.radius_mm, last.basic.left_encoder,
                     last.basic.right_encoder, last.basic.left_pwm, last.basic.right_pwm,
                     static_cast<float>(want.v_m_s * 1000.0),
                     static_cast<float>(want.w_rad_s * kDegPerRad),
                     static_cast<float>(wheels.left_m_s() * 1000.0),
                     static_cast<float>(wheels.right_m_s() * 1000.0),
                     static_cast<float>(in.gyro_heading_deg),
                     static_cast<float>(in.encoder_heading_deg),
                     static_cast<float>(manual.active() ? manual.heading_error_deg()
                                        : path.active() ? -path.heading_error_deg()
                                                        : motion.heading_error_deg()),
                     m.nearest_mm, m.left_mm, m.right_mm, static_cast<float>(v_asked * 1000.0),
                     static_cast<float>(w_asked * kDegPerRad),
                     static_cast<float>(path.active() ? path.cross_track_m() * 1000.0 : 0.0),
                     static_cast<float>(path.active() ? path.along_m() * 1000.0 : 0.0),
                     static_cast<float>(odo_x * 1000.0), static_cast<float>(odo_y * 1000.0),
                     static_cast<float>(drive.gyro().rate_deg_s()), last.basic.battery_decivolts,
                     last.has_current ? last.current.left_10ma : std::uint8_t{0},
                     last.has_current ? last.current.right_10ma : std::uint8_t{0},
                     active_fault_bits(),
                     !driving ? 'z' : (path.active() && path_waiting) ? 'w' : 'r',
                     !path.active() ? '-'
                         : path.controller() == control::PathController::Mpc ? 'm'
                         : path.controller() == control::PathController::Network ? 'n' : 'l',
                     static_cast<std::int16_t>(!path.active() ? 0
                                                   : path.policy_fell_back() ? -1
                                                   : path.mpc_fell_back() ? -path.mpc_iterations()
                                                                          : path.mpc_iterations()),
                     static_cast<std::uint16_t>(path.active() ? path_step_us : 0)});
            }
        }
        if (!motion.busy() && !manual.active() && !path.active() && now >= zero_until) write_log();
    }

    send_stop(port);  // always, whatever ended the loop
    if (manual.active()) {
        commands.reply(manual_from, format("stopped %u manual reason=the drive program is exiting", move_id));
    }
    if (motion.busy() || path.active()) {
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

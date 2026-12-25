// keyboard_teleop.cpp — see keyboard_teleop.hpp.

#include "app/keyboard_teleop.hpp"

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>

#include "core/clock.hpp"

namespace tb::app {

namespace {

// Puts the terminal in "one key at a time, no echo" mode and restores it on
// scope exit, even if we leave early.
class RawTerminal {
public:
    RawTerminal() {
        active_ = isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &saved_) == 0;
        if (active_) {
            termios raw = saved_;
            raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        }
    }
    ~RawTerminal() {
        if (active_) {
            tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
        }
    }
    RawTerminal(const RawTerminal&) = delete;
    RawTerminal& operator=(const RawTerminal&) = delete;

private:
    termios saved_{};
    bool active_ = false;
};

// Waits up to `timeout_ms` for a key. Returns the key, or 0 if none.
char poll_key(int timeout_ms) {
    pollfd pfd{STDIN_FILENO, POLLIN, 0};
    if (::poll(&pfd, 1, timeout_ms) > 0 && (pfd.revents & POLLIN)) {
        char c = 0;
        if (::read(STDIN_FILENO, &c, 1) == 1) {
            return c;
        }
    }
    return 0;
}

void print_status(const control::BaseState& s, double v_req, double w_req) {
    char latched[96];
    control::describe_faults(s.faults_latched, latched, sizeof(latched));
    std::printf("\rreq v=%+.2f w=%+.2f | out v=%+.2f w=%+.2f | batt %4.1f V | "
                "heading %+7.2f deg | link %s | faults: %-24s",
                v_req, w_req, s.v_out_m_s, s.w_out_rad_s,
                s.sensors.battery_decivolts / 10.0,
                s.inertial.angle_centideg / 100.0,
                s.link_ok ? "ok  " : "LOST", latched);
    std::fflush(stdout);
}

}  // namespace

void run_keyboard_teleop(SharedState& shared) {
    RawTerminal terminal;
    std::printf("w/s: speed  a/d: turn  space: stop  c: clear faults  q: quit\n");

    double v = 0.0;
    double w = 0.0;
    core::TimeNs last_print = 0;

    while (!shared.shutdown.load(std::memory_order_relaxed)) {
        switch (poll_key(50)) {
            case 'w': v += 0.05; break;
            case 's': v -= 0.05; break;
            case 'a': w += 0.2; break;
            case 'd': w -= 0.2; break;
            case ' ': v = 0.0; w = 0.0; break;
            case 'c': shared.clear_faults.store(true); break;
            case 'q': shared.shutdown.store(true); break;
            default: break;
        }
        v = std::clamp(v, -0.5, 0.5);
        w = std::clamp(w, -2.0, 2.0);

        const core::TimeNs now = core::now_ns();
        shared.commands.publish({.v_m_s = v, .w_rad_s = w, .stamp_ns = now});

        if (now - last_print > 200 * core::kNsPerMs) {
            print_status(shared.base_state.load(), v, w);
            last_print = now;
        }
    }
    std::printf("\n");
}

}  // namespace tb::app

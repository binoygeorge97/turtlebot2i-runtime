// teleop_server.cpp
//
// Lets a person steer the robot from a keyboard, through a web page on the
// laptop. Run it on the NUC next to the drive program:
//
//   keys held in the page ──WebSocket──▶ teleop_server ──"vel V W" over UDP──▶ kobuki_drive
//   (teleop/teleop.js)                   (this program)   on 127.0.0.1         (decides)
//
// This program cannot move the robot by itself. It only passes on what the
// page asks for, 20 times a second, to kobuki_drive, which keeps every one
// of its own stops: bumper, cliff, lifted wheel, stalled wheel, the obstacle
// watcher for any forward motion, the stop file, the lock, the motion budget,
// and "no request for 300 ms" (keys let go, page closed, network gone).
//
// It is a different program from the viewer bridge on purpose. The viewer
// stays something that can only watch; this is the one door through which
// the robot can be driven, so it is the one that is guarded:
//
//   * By default it listens on 127.0.0.1 only. The laptop reaches it through
//     an SSH tunnel, so only someone who can log in to the robot can drive.
//     --lan opens it to the whole network instead.
//   * Either way the page must present a key. A random one is made at every
//     start and printed; without it nothing is passed on.
//   * A WebSocket opened by a page from anywhere else is refused, so another
//     web site open in the same browser cannot drive.
//   * One driver at a time. A second person with the key can watch the
//     status, stop and lock, but not steer until the first has gone.
//
// The page can make the robot safer but not less safe: it can stop and lock,
// and it cannot release, clear a safety stop, raise a limit or reverse.
//
//   teleop_server [--port 8090] [--www teleop] [--lan] [--key KEY]
//                 [--cmd-port 47801] [--stop-file PATH] [--viewer-port 8080]
//                 [--speed 0.05] [--spin-speed 0.04] [--arc-inner 0.5] [--prefix tb]
//
// --speed       forward speed at full throttle, m/s. kobuki_drive scales
//               down anything above its own --speed, whatever is given here.
// --spin-speed  wheel speed when turning on the spot, m/s
// --arc-inner   forward and turn together: the inner wheel's share of --speed
// --stop-file   the same path kobuki_drive was given; lets the page lock the robot
// --viewer-port where the viewer bridge serves the camera picture (0 = no picture)

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "core/clock.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"
#include "telemetry/web_server.hpp"
#include "teleop/teleop_protocol.hpp"

using namespace tb;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_stop(int) { g_stop = 1; }

constexpr double kDegPerRad = 180.0 / 3.14159265358979323846;
constexpr core::TimeNs kDriverSilenceNs = 300 * core::kNsPerMs;   // same as kobuki_drive's limit
constexpr core::TimeNs kStatusEveryNs = 100 * core::kNsPerMs;     // to the page
constexpr core::TimeNs kAskEveryNs = 500 * core::kNsPerMs;        // "status" to the drive program
constexpr core::TimeNs kAnswerTimeoutNs = 1500 * core::kNsPerMs;
constexpr int kWrongKeysAllowed = 5;                              // per 10 s, from everyone together
constexpr core::TimeNs kHelloWithinNs = 5 * core::kNsPerSec;      // a page that gives no key is dropped

struct Options {
    int port = 8090;
    std::string www = "teleop";
    bool lan = false;
    std::string key;
    int cmd_port = 47801;
    std::string stop_file;
    int viewer_port = 8080;
    std::string prefix = "tb";
    teleop::KeyMix mix;
};

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (arg == "--lan") o.lan = true;
        else if (arg == "--port" && (v = value())) o.port = std::atoi(v);
        else if (arg == "--www" && (v = value())) o.www = v;
        else if (arg == "--key" && (v = value())) o.key = v;
        else if (arg == "--cmd-port" && (v = value())) o.cmd_port = std::atoi(v);
        else if (arg == "--stop-file" && (v = value())) o.stop_file = v;
        else if (arg == "--viewer-port" && (v = value())) o.viewer_port = std::atoi(v);
        else if (arg == "--prefix" && (v = value())) o.prefix = v;
        else if (arg == "--speed" && (v = value())) o.mix.forward_m_s = std::atof(v);
        else if (arg == "--spin-speed" && (v = value())) o.mix.spin_wheel_m_s = std::atof(v);
        else if (arg == "--arc-inner" && (v = value())) o.mix.arc_inner_ratio = std::atof(v);
        else return false;
    }
    const auto port_ok = [](int p) { return p >= 1024 && p <= 65535; };
    const auto speed_ok = [](double s) { return s >= 0.02 && s <= 0.10; };
    return port_ok(o.port) && port_ok(o.cmd_port) && (o.viewer_port == 0 || port_ok(o.viewer_port)) &&
           speed_ok(o.mix.forward_m_s) && speed_ok(o.mix.spin_wheel_m_s) &&
           o.mix.arc_inner_ratio >= 0.0 && o.mix.arc_inner_ratio <= 1.0;
}

std::string format(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char* fmt, ...) {
    char buffer[1024];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    return buffer;
}

// Twelve characters that nobody can guess.
std::string random_key() {
    unsigned char bytes[6] = {};
    const int fd = ::open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    const bool ok = fd >= 0 && ::read(fd, bytes, sizeof(bytes)) == static_cast<ssize_t>(sizeof(bytes));
    if (fd >= 0) ::close(fd);
    if (!ok) return {};
    std::string key;
    for (const unsigned char b : bytes) key += format("%02x", b);
    return key;
}

bool key_is_usable(const std::string& key) {
    return key.size() >= 8 && key.size() <= 64 &&
           std::all_of(key.begin(), key.end(), [](char c) {
               return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
           });
}

// This machine's addresses on the network, for the line that says what to open.
std::vector<std::string> network_addresses() {
    std::vector<std::string> out;
    ifaddrs* list = nullptr;
    if (::getifaddrs(&list) != 0) return out;
    for (const ifaddrs* a = list; a != nullptr; a = a->ifa_next) {
        if (a->ifa_addr == nullptr || a->ifa_addr->sa_family != AF_INET) continue;
        if ((a->ifa_flags & IFF_LOOPBACK) != 0 || (a->ifa_flags & IFF_UP) == 0) continue;
        char text[INET_ADDRSTRLEN] = {};
        const auto* in = reinterpret_cast<const sockaddr_in*>(a->ifa_addr);
        if (::inet_ntop(AF_INET, &in->sin_addr, text, sizeof(text)) != nullptr) out.emplace_back(text);
    }
    ::freeifaddrs(list);
    return out;
}

// The line to kobuki_drive: small text requests out, its answers back.
class DriveLink {
public:
    bool open(int port) {
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) return false;
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(static_cast<std::uint16_t>(port));
        to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        return ::connect(fd_, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0;
    }
    void say(const std::string& text) const { (void)::send(fd_, text.data(), text.size(), 0); }
    // One waiting answer. False when there is none.
    bool hear(std::string& text) const {
        char buffer[700];
        const ssize_t n = ::recv(fd_, buffer, sizeof(buffer), 0);
        if (n < 0) return false;   // nothing waiting, or nobody is listening on that port
        text.assign(buffer, static_cast<std::size_t>(n));
        return true;
    }

private:
    int fd_ = -1;
};

// The text between "name=[" and "]" in kobuki_drive's status line.
std::string bracketed(const std::string& line, const char* name) {
    const std::string start = std::string(name) + "=[";
    const std::size_t from = line.find(start);
    if (from == std::string::npos) return {};
    const std::size_t to = line.find(']', from);
    if (to == std::string::npos) return {};
    return line.substr(from + start.size(), to - from - start.size());
}

struct Visitor {
    int id = 0;
    bool has_key = false;
    core::TimeNs since = 0;
};

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: %s [--port 8090] [--www teleop] [--lan] [--key KEY] [--cmd-port 47801]\n"
                     "          [--stop-file PATH] [--viewer-port 8080] [--speed 0.05]\n"
                     "          [--spin-speed 0.04] [--arc-inner 0.5] [--prefix tb]\n"
                     "  speeds are 0.02 to 0.10 m/s; ports are 1024 to 65535\n",
                     argv[0]);
        return 2;
    }
    if (options.key.empty()) options.key = random_key();
    if (!key_is_usable(options.key)) {
        std::fprintf(stderr, "refusing to start: the key must be 8 to 64 letters and digits "
                             "(leave --key out to have one made)\n");
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    std::signal(SIGHUP, on_stop);
    std::signal(SIGPIPE, SIG_IGN);

    DriveLink drive;
    if (!drive.open(options.cmd_port)) {
        std::perror("cannot open a socket to the drive program");
        return 1;
    }

    telemetry::WebServer server;
    server.require_same_origin(true);
    if (!server.start(options.port, options.www, !options.lan)) {
        std::fprintf(stderr, "error: %s\n", server.error().c_str());
        return 1;
    }

    std::printf("teleop server on port %d, passing requests to the drive program on port %d\n",
                server.port(), options.cmd_port);
    std::printf("full keys mean: forward %.3f m/s, on-the-spot turn %.0f deg/s, forward with turn "
                "%.3f m/s and %.1f deg/s\n",
                options.mix.forward_m_s,
                teleop::mix(0.0, 1.0, options.mix).w_rad_s * kDegPerRad,
                teleop::mix(1.0, 1.0, options.mix).v_m_s,
                teleop::mix(1.0, 1.0, options.mix).w_rad_s * kDegPerRad);
    if (options.lan) {
        std::printf("OPEN TO THE NETWORK (--lan): anyone on it who has the key below can drive.\n");
        std::vector<std::string> addresses = network_addresses();
        if (addresses.empty()) addresses.emplace_back("<this machine's address>");
        for (const std::string& a : addresses) {
            std::printf("open on the laptop:  http://%s:%d/#%s\n", a.c_str(), server.port(),
                        options.key.c_str());
        }
    } else {
        std::printf("listening on this machine only. On the laptop, in a terminal that stays open:\n");
        if (options.viewer_port != 0) {
            std::printf("  ssh -L %d:localhost:%d -L %d:localhost:%d <user>@<robot>\n", server.port(),
                        server.port(), options.viewer_port, options.viewer_port);
        } else {
            std::printf("  ssh -L %d:localhost:%d <user>@<robot>\n", server.port(), server.port());
        }
        std::printf("then open:  http://localhost:%d/#%s\n", server.port(), options.key.c_str());
    }
    if (options.stop_file.empty()) {
        std::printf("note: no --stop-file given, so the page can stop the robot but not lock it\n");
    }

    telemetry::ShmReader<telemetry::BaseSample> base_reader;
    const telemetry::TopicName base_topic(options.prefix.c_str(), "base");
    telemetry::BaseSample base{};
    bool base_seen = false;

    std::vector<Visitor> visitors;
    int driver_id = 0;                    // 0 = nobody is steering
    teleop::LatenessFilter lateness;
    teleop::Velocity asked{};             // what was last passed on
    core::TimeNs last_drive_ns = 0;       // when the driver's last usable message came
    bool driver_silent_handled = true;

    std::string answer;                   // the drive program's last answer to a request
    std::string notice;                   // its last "refused" or "stopped"
    core::TimeNs notice_ns = 0;
    std::string fault_text;               // from its status line
    std::string blocked_text;
    std::string state_text;
    core::TimeNs last_heard_ns = 0;
    core::TimeNs last_ask_ns = 0;
    core::TimeNs last_status_ns = 0;
    std::vector<core::TimeNs> wrong_keys;

    const auto find = [&](int id) -> Visitor* {
        for (Visitor& v : visitors) {
            if (v.id == id) return &v;
        }
        return nullptr;
    };
    const auto tell = [&](int id, const std::string& json) {
        (void)server.send(id, telemetry::WebServer::Kind::Text, json.data(), json.size(), false);
    };
    const auto zero = [&]() {
        drive.say("vel 0 0");
        asked = {};
    };
    const auto lock_robot = [&]() -> bool {
        if (options.stop_file.empty()) return false;
        const int fd = ::open(options.stop_file.c_str(), O_CREAT | O_WRONLY | O_CLOEXEC, 0644);
        if (fd < 0) return false;
        ::close(fd);
        return true;
    };

    server.on_viewer([&](int id) { visitors.push_back({id, false, core::now_ns()}); });

    server.on_closed([&](int id) {
        visitors.erase(std::remove_if(visitors.begin(), visitors.end(),
                                      [&](const Visitor& v) { return v.id == id; }),
                       visitors.end());
        if (id == driver_id) {
            // The driver has gone: say stop now, do not wait for the time limit.
            zero();
            driver_id = 0;
            driver_silent_handled = true;
            std::printf("the driver has disconnected: zero sent\n");
            // Whoever has been watching longest may steer next. Their page
            // still has driving switched off, so nothing moves by this.
            for (const Visitor& v : visitors) {
                if (!v.has_key) continue;
                driver_id = v.id;
                lateness.reset();
                std::printf("a page that was watching may now drive\n");
                break;
            }
        }
    });

    server.on_text([&](int id, std::string_view text) {
        Visitor* visitor = find(id);
        if (visitor == nullptr) return;
        const core::TimeNs now = core::now_ns();
        const teleop::PageMessage message = teleop::parse_page_message(text);

        if (message.kind == teleop::PageMessage::Kind::Hello) {
            wrong_keys.erase(std::remove_if(wrong_keys.begin(), wrong_keys.end(),
                                            [&](core::TimeNs t) { return now - t > 10 * core::kNsPerSec; }),
                             wrong_keys.end());
            const bool too_many = static_cast<int>(wrong_keys.size()) >= kWrongKeysAllowed;
            if (too_many || !teleop::same_key(message.key, options.key)) {
                if (!too_many) wrong_keys.push_back(now);
                tell(id, R"({"type":"refused","why":"wrong key"})");
                std::printf("a page gave a wrong key\n");
                server.close_viewer(id);
                return;
            }
            visitor->has_key = true;
            if (driver_id == 0) {
                driver_id = id;
                lateness.reset();
                asked = {};
                driver_silent_handled = true;
                std::printf("a driver has connected\n");
            }
            tell(id, format("{\"type\":\"welcome\",\"driver\":%s,\"viewer_port\":%d,\"can_lock\":%s,"
                            "\"forward_m_s\":%.3f,\"spin_deg_s\":%.1f,\"arc_m_s\":%.3f,\"arc_deg_s\":%.1f,"
                            "\"timeout_ms\":%.0f}",
                            driver_id == id ? "true" : "false", options.viewer_port,
                            options.stop_file.empty() ? "false" : "true", options.mix.forward_m_s,
                            teleop::mix(0.0, 1.0, options.mix).w_rad_s * kDegPerRad,
                            teleop::mix(1.0, 1.0, options.mix).v_m_s,
                            teleop::mix(1.0, 1.0, options.mix).w_rad_s * kDegPerRad,
                            core::ns_to_ms(kDriverSilenceNs)));
            return;
        }
        if (!visitor->has_key) {   // nothing else is listened to without the key
            server.close_viewer(id);
            return;
        }

        switch (message.kind) {
            case teleop::PageMessage::Kind::Stop:
                zero();
                drive.say("stop");
                std::printf("stop asked for from a page\n");
                break;
            case teleop::PageMessage::Kind::Lock:
                zero();
                drive.say("stop");
                std::printf("lock asked for from a page: %s\n",
                            lock_robot() ? "stop file created" : "NO STOP FILE (stopped only)");
                break;
            case teleop::PageMessage::Kind::Drive: {
                if (id != driver_id) break;   // only the driver steers
                if (!lateness.fresh(message.sequence, message.page_ms, core::ns_to_ms(now))) break;
                const teleop::Velocity want = teleop::mix(message.throttle, message.steer, options.mix);
                drive.say(format("vel %.4f %.3f", want.v_m_s, want.w_rad_s * kDegPerRad));
                asked = want;
                last_drive_ns = now;
                driver_silent_handled = (want.v_m_s == 0.0 && want.w_rad_s == 0.0);
                break;
            }
            default:
                break;   // not something we know: ignored
        }
    });

    while (!g_stop) {
        server.poll(10);
        const core::TimeNs now = core::now_ns();

        // The driver was asking for motion and has gone quiet (page frozen,
        // Wi-Fi gone, not closed yet): say stop once. kobuki_drive stops by
        // itself at the same moment; this makes sure of it.
        if (driver_id != 0 && !driver_silent_handled && now - last_drive_ns > kDriverSilenceNs) {
            zero();
            driver_silent_handled = true;
            std::printf("the driver went quiet for %.0f ms: zero sent\n",
                        core::ns_to_ms(kDriverSilenceNs));
        }

        // A connection that never gave the key does not get to sit there.
        int overdue = 0;
        for (const Visitor& v : visitors) {
            if (!v.has_key && now - v.since > kHelloWithinNs) overdue = v.id;
        }
        if (overdue != 0) server.close_viewer(overdue);   // one a round is plenty

        // ---- What the drive program says ----
        std::string heard;
        while (drive.hear(heard)) {
            last_heard_ns = now;
            if (heard.rfind("status ", 0) == 0) {
                fault_text = bracketed(heard, "fault");
                blocked_text = bracketed(heard, "blocked");
                const std::size_t at = heard.find("state=");
                state_text = at == std::string::npos
                                 ? std::string()
                                 : heard.substr(at + 6, heard.find(' ', at) - at - 6);
                continue;
            }
            answer = heard;
            if (heard.rfind("refused", 0) == 0 || heard.rfind("stopped", 0) == 0) {
                if (heard != notice) std::printf("drive program: %s\n", heard.c_str());
                notice = heard;
                notice_ns = now;
            }
        }
        if (now - last_ask_ns >= kAskEveryNs) {
            last_ask_ns = now;
            drive.say("status");
        }

        // ---- What the page is told ----
        if (now - last_status_ns >= kStatusEveryNs && !visitors.empty()) {
            last_status_ns = now;
            if (!base_reader.is_open()) (void)base_reader.open(base_topic.c_str());
            if (base_reader.is_open() && base_reader.load(base)) base_seen = true;
            const bool base_alive = base_seen && now - base.stamp_ns < 500 * core::kNsPerMs;
            const bool answering = last_heard_ns != 0 && now - last_heard_ns < kAnswerTimeoutNs;
            const std::string common = format(
                "\"driving\":%s,\"seq\":%u,\"late_ms\":%.0f,\"dropped\":%llu,"
                "\"asked\":{\"v\":%.4f,\"w_deg_s\":%.2f},"
                "\"drive\":{\"answering\":%s,\"state\":\"%s\",\"fault\":\"%s\",\"blocked\":\"%s\","
                "\"notice\":\"%s\",\"notice_age_s\":%.1f},"
                "\"base\":{\"alive\":%s,\"v_target\":%.4f,\"w_target_deg_s\":%.2f,\"v_measured\":%.4f,"
                "\"w_measured_deg_s\":%.2f,\"kind\":%d,\"locked\":%s,\"faulted\":%s,\"bumper\":%d,"
                "\"cliff\":%d,\"wheel_drop\":%d,\"battery_v\":%.1f,\"watcher_used\":%s,"
                "\"watcher_fresh\":%s,\"watcher_clear\":%s,\"nearest_mm\":%d,\"left_mm\":%d,"
                "\"right_mm\":%d,\"used_s\":%.1f,\"budget_s\":%.0f}}",
                driver_id != 0 ? "true" : "false", lateness.last_sequence(), lateness.last_late_ms(),
                static_cast<unsigned long long>(lateness.dropped()), asked.v_m_s,
                asked.w_rad_s * kDegPerRad, answering ? "true" : "false",
                teleop::json_escape(state_text).c_str(), teleop::json_escape(fault_text).c_str(),
                teleop::json_escape(blocked_text).c_str(), teleop::json_escape(notice).c_str(),
                notice_ns == 0 ? 999.0 : core::ns_to_ms(now - notice_ns) / 1000.0,
                base_alive ? "true" : "false", base.v_target_m_s, base.w_target_rad_s * kDegPerRad,
                base.v_measured_m_s, base.w_measured_rad_s * kDegPerRad, base.move_kind,
                base.locked ? "true" : "false", base.faulted ? "true" : "false", base.bumper,
                base.cliff, base.wheel_drop, base.battery_decivolts / 10.0,
                base.watcher_used ? "true" : "false", base.watcher_fresh ? "true" : "false",
                base.watcher_clear ? "true" : "false", base.nearest_mm, base.left_mm, base.right_mm,
                base.motion_used_s, base.motion_budget_s);
            for (const Visitor& v : visitors) {
                if (!v.has_key) continue;
                tell(v.id, format("{\"type\":\"status\",\"driver\":%s,", v.id == driver_id ? "true" : "false") +
                               common);
            }
        }
    }

    zero();   // whatever ended the loop
    std::printf("teleop server stopped: zero sent\n");
    return 0;
}

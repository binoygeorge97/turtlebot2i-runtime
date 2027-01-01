// telemetry_sim.cpp
//
// A stand-in for the whole robot, for trying the viewer with no robot and no
// camera. It publishes the same three shared-memory topics the real programs
// do, through the same publisher classes:
//
//   /tb_base     a robot driving a loop around a made-up room at 50 Hz
//   /tb_depth    what an Astra at the robot's camera position would measure
//   /tb_colour   a simple drawing of the same view
//
//   ./build/telemetry_sim &
//   ./build/viewer_bridge --www viewer
//   then open http://localhost:8080
//
// The room is a handful of walls and boxes, each a vertical rectangle seen
// from above as a line. The camera picture is made by following one ray per
// pixel until it meets the floor, a wall or the ceiling. The depth image gets
// the Astra's faults on purpose: nothing nearer than 0.6 m, noise that grows
// with distance, random holes, and no floor readings far away.
//
//   telemetry_sim [--prefix tb] [--camera-fps 15] [--speed 0.25] [--drift 0.0]
//                 [--seconds N]
//
// --drift adds a heading error (fraction of every turn, e.g. 0.01) to show
// what dead-reckoning drift does to the map.

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "control/drive_status.hpp"
#include "control/messages.hpp"
#include "core/clock.hpp"
#include "telemetry/base_publisher.hpp"
#include "telemetry/camera_publisher.hpp"

using namespace tb;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_stop(int) { g_stop = 1; }

constexpr double kPi = 3.14159265358979323846;

// ---- The room ----------------------------------------------------------------------

struct Wall {
    double ax, ay, bx, by;   // seen from above, metres
    double top;              // height, from the floor up
    std::uint8_t r, g, b;
};

std::vector<Wall> build_room() {
    std::vector<Wall> walls;
    const auto box = [&](double x0, double y0, double x1, double y1, double top, int r, int g, int b) {
        const auto add = [&](double ax, double ay, double bx, double by, double shade) {
            walls.push_back({ax, ay, bx, by, top, static_cast<std::uint8_t>(r * shade),
                             static_cast<std::uint8_t>(g * shade), static_cast<std::uint8_t>(b * shade)});
        };
        add(x0, y0, x1, y0, 1.0);
        add(x1, y0, x1, y1, 0.8);
        add(x1, y1, x0, y1, 0.9);
        add(x0, y1, x0, y0, 0.7);
    };
    box(-1.5, -2.5, 6.0, 3.0, 2.6, 214, 208, 196);     // the room itself, 7.5 m x 5.5 m
    walls.push_back({2.2, 3.0, 2.2, 0.9, 2.6, 150, 160, 172});   // a partition with a gap below it
    box(3.6, -0.3, 4.3, 0.5, 0.75, 70, 110, 170);      // a desk-sized block
    box(0.9, -1.9, 1.4, -1.4, 0.45, 190, 120, 60);     // cardboard boxes
    box(4.9, 1.7, 5.4, 2.3, 0.50, 170, 70, 70);
    box(-0.9, 1.6, -0.4, 2.2, 0.60, 90, 150, 100);
    box(2.6, -2.5, 3.4, -2.1, 0.90, 120, 120, 130);    // a cabinet against the wall
    return walls;
}

// The loop the robot drives, as points to head for in turn.
constexpr double kRoute[][2] = {{1.2, 0.0}, {2.9, -0.9}, {4.9, -1.3}, {5.2, 0.9},
                                {3.3, 1.9}, {3.0, 0.4},  {1.2, 0.9},  {0.3, 2.2},
                                {-0.9, 0.6}, {-0.7, -1.4}, {0.3, -0.6}};
constexpr int kRoutePoints = sizeof(kRoute) / sizeof(kRoute[0]);

// ---- The camera ----------------------------------------------------------------------

constexpr int kRenderW = telemetry::kCameraWidth / 2;    // rendered at half size, then doubled
constexpr int kRenderH = telemetry::kCameraHeight / 2;
constexpr double kFocalPx = 570.3;                       // at 640x480
constexpr double kLensHeight = 0.33;
constexpr double kLensTiltUp = 9.0 * kPi / 180.0;
constexpr double kCeiling = 2.6;

struct Rng {
    std::uint32_t state = 2463534242U;
    double unit() {   // 0..1
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) / 16777216.0;
    }
    double gauss() { return (unit() + unit() + unit() + unit() - 2.0) * 1.7320508; }
};

struct Render {
    std::vector<std::uint16_t> depth = std::vector<std::uint16_t>(telemetry::kCameraWidth * telemetry::kCameraHeight);
    std::vector<std::uint8_t> rgb = std::vector<std::uint8_t>(telemetry::kCameraWidth * telemetry::kCameraHeight * 3);
    int nearest_ahead_mm = 0;   // nearest obstacle in the 0.5 m wide strip ahead
};

void render(const std::vector<Wall>& walls, double x, double y, double heading, Rng& rng, Render& out) {
    const double ch = std::cos(heading), sh = std::sin(heading);
    const double ct = std::cos(kLensTiltUp), st = std::sin(kLensTiltUp);
    // Camera axes in the world (x forward, y left, z up).
    const double fwd[3] = {ch * ct, sh * ct, st};
    const double right[3] = {sh, -ch, 0.0};
    const double up[3] = {-ch * st, -sh * st, ct};
    const double focal = kFocalPx / 2.0;
    double nearest_ahead = 1e9;

    for (int v = 0; v < kRenderH; ++v) {
        for (int u = 0; u < kRenderW; ++u) {
            const double rx = (u - (kRenderW / 2.0 - 0.5)) / focal;
            const double ry = ((kRenderH / 2.0 - 0.5) - v) / focal;
            const double dx = fwd[0] + rx * right[0] + ry * up[0];
            const double dy = fwd[1] + rx * right[1] + ry * up[1];
            const double dz = fwd[2] + rx * right[2] + ry * up[2];

            // Nearest thing along the ray. `t` is also the depth the camera
            // reports, because the ray advances exactly 1 along the lens axis per unit t.
            double best = 1e9;
            int kind = 0;   // 0 nothing, 1 floor, 2 ceiling, 3 wall
            const Wall* hit_wall = nullptr;
            double hit_along = 0.0;
            if (dz < -1e-9) {
                best = -kLensHeight / dz;
                kind = 1;
            } else if (dz > 1e-9) {
                best = (kCeiling - kLensHeight) / dz;
                kind = 2;
            }
            for (const Wall& w : walls) {
                const double ex = w.bx - w.ax, ey = w.by - w.ay;
                const double denominator = dx * ey - dy * ex;
                if (std::abs(denominator) < 1e-12) continue;
                const double t = ((w.ax - x) * ey - (w.ay - y) * ex) / denominator;
                if (t <= 0.02 || t >= best) continue;
                const double s = ((w.ax - x) * dy - (w.ay - y) * dx) / denominator;
                if (s < 0.0 || s > 1.0) continue;
                const double z = kLensHeight + t * dz;
                if (z < 0.0 || z > w.top) continue;
                best = t;
                kind = 3;
                hit_wall = &w;
                hit_along = s * std::hypot(ex, ey);
            }

            // Colour
            double r = 30, g = 30, b = 34;
            const double px = x + best * dx, py = y + best * dy, pz = kLensHeight + best * dz;
            if (kind == 1) {
                const bool dark = (static_cast<int>(std::floor(px * 2.0)) + static_cast<int>(std::floor(py * 2.0))) & 1;
                r = dark ? 92 : 108;
                g = dark ? 98 : 114;
                b = dark ? 90 : 104;
            } else if (kind == 2) {
                const double lx = std::fmod(std::abs(px) + 0.4, 1.8), ly = std::fmod(std::abs(py) + 0.3, 1.5);
                const bool lamp = lx < 0.9 && ly < 0.35;
                r = g = b = lamp ? 250 : 205;
            } else if (kind == 3) {
                const bool stripe = std::fmod(hit_along, 0.5) < 0.03 || std::fmod(pz, 0.9) < 0.03;
                const double shade = stripe ? 0.82 : 1.0;
                r = hit_wall->r * shade;
                g = hit_wall->g * shade;
                b = hit_wall->b * shade;
            }
            const double fog = std::clamp(1.15 - best * 0.06, 0.55, 1.0);
            const std::uint8_t pixel[3] = {static_cast<std::uint8_t>(std::min(255.0, r * fog)),
                                           static_cast<std::uint8_t>(std::min(255.0, g * fog)),
                                           static_cast<std::uint8_t>(std::min(255.0, b * fog))};

            // Depth, with the Astra's shortcomings
            double depth_m = best;
            bool valid = kind != 0 && depth_m >= 0.6 && depth_m <= 8.0;
            if (kind == 1 && depth_m > 3.6 + 0.6 * rng.unit()) valid = false;   // grazing floor
            if (rng.unit() < 0.02) valid = false;
            if (valid) depth_m += rng.gauss() * 0.0012 * depth_m * depth_m;
            const auto mm = static_cast<std::uint16_t>(valid ? std::lround(depth_m * 1000.0) : 0);

            if (kind == 3) {   // for the watcher's "nearest ahead"
                const double lateral = best * rx;
                if (std::abs(lateral) < 0.25 && pz > 0.05 && pz < 0.6) nearest_ahead = std::min(nearest_ahead, best);
            }

            for (int dv = 0; dv < 2; ++dv) {
                const std::size_t at = static_cast<std::size_t>(v * 2 + dv) * telemetry::kCameraWidth + u * 2;
                out.depth[at] = out.depth[at + 1] = mm;
                std::memcpy(&out.rgb[at * 3], pixel, 3);
                std::memcpy(&out.rgb[at * 3 + 3], pixel, 3);
            }
        }
    }
    out.nearest_ahead_mm = nearest_ahead < 1e8 ? static_cast<int>(nearest_ahead * 1000.0) : 0;
}

double wrap(double angle) { return std::remainder(angle, 2.0 * kPi); }

}  // namespace

int main(int argc, char** argv) {
    std::string prefix = "tb";
    double camera_fps = 15.0;
    double speed = 0.25;
    double drift = 0.0;
    double run_seconds = 0.0;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--prefix" && i + 1 < argc) prefix = argv[++i];
        else if (arg == "--camera-fps" && i + 1 < argc) camera_fps = std::atof(argv[++i]);
        else if (arg == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
        else if (arg == "--drift" && i + 1 < argc) drift = std::atof(argv[++i]);
        else if (arg == "--seconds" && i + 1 < argc) run_seconds = std::atof(argv[++i]);
        else {
            std::fprintf(stderr, "usage: %s [--prefix tb] [--camera-fps 15] [--speed 0.25] "
                                 "[--drift 0.0] [--seconds N]\n", argv[0]);
            return 2;
        }
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);

    telemetry::BasePublisher base;
    base.set_simulated(true);
    telemetry::CameraPublisher camera;
    if (!base.open(prefix.c_str()) || !camera.open(prefix.c_str())) {
        std::fprintf(stderr, "could not take the /%s_* shared-memory topics. Is the real drive program,\n"
                             "the Astra watcher or another simulator already publishing them?\n", prefix.c_str());
        return 1;
    }
    // The floor exactly as the watcher's floor fit would report it for this lens.
    camera.set_floor(-std::tan(kLensTiltUp), 0.0, -kLensHeight / std::cos(kLensTiltUp));
    std::printf("simulated robot publishing /%s_base, /%s_depth, /%s_colour\n", prefix.c_str(),
                prefix.c_str(), prefix.c_str());

    const std::vector<Wall> walls = build_room();
    Render picture;
    Rng rng;

    // The truth, which only the simulator knows.
    double x = 0.0, y = 0.0, heading = 0.0;
    double v = 0.0, w = 0.0;
    double distance = 0.0, turned = 0.0;
    int target = 0;
    std::uint64_t tick = 0;

    constexpr double kDt = 0.02;
    const core::TimeNs start = core::now_ns();
    core::TimeNs next_tick = start;
    core::TimeNs next_frame = start;

    while (!g_stop) {
        const core::TimeNs now = core::now_ns();
        if (run_seconds > 0.0 && now - start > static_cast<core::TimeNs>(run_seconds * 1e9)) break;
        if (now < next_tick) {
            usleep(static_cast<useconds_t>(std::min<core::TimeNs>(next_tick - now, 5 * core::kNsPerMs) / 1000));
            continue;
        }
        next_tick += static_cast<core::TimeNs>(kDt * 1e9);
        if (now - next_tick > core::kNsPerSec) next_tick = now;   // we were suspended: do not catch up

        // ---- Drive towards the next point of the route ----
        const double to_x = kRoute[target][0] - x, to_y = kRoute[target][1] - y;
        if (std::hypot(to_x, to_y) < 0.15) target = (target + 1) % kRoutePoints;
        const double error = wrap(std::atan2(to_y, to_x) - heading);
        const double w_wanted = std::clamp(1.8 * error, -0.9, 0.9);
        const double v_wanted = std::abs(error) > 0.5 ? 0.0 : speed * (1.0 - std::abs(error));
        v += std::clamp(v_wanted - v, -0.5 * kDt, 0.5 * kDt);
        w += std::clamp(w_wanted - w, -3.0 * kDt, 3.0 * kDt);
        x += v * kDt * std::cos(heading + 0.5 * w * kDt);
        y += v * kDt * std::sin(heading + 0.5 * w * kDt);
        heading += w * kDt;
        distance += v * kDt;
        turned += w * kDt * (1.0 + drift);   // what the gyro believes

        // ---- What the drive program would publish ----
        control::BaseState state;
        state.stamp_ns = now;
        state.tick = ++tick;
        state.link_ok = true;
        state.sensors.battery_decivolts = static_cast<std::uint8_t>(158 - std::min<std::uint64_t>(tick / 6000, 20));
        state.sensors.charger = kobuki::charger::kDischarging;
        state.v_out_m_s = v_wanted;
        state.w_out_rad_s = w_wanted;
        state.v_measured_m_s = v;
        state.w_measured_rad_s = w;
        state.speed_feedback_ok = true;
        state.distance_m = distance;
        state.gyro_calibrated = true;
        state.gyro_bias_deg_s = -0.27;
        state.heading_deg = turned * 180.0 / kPi;

        control::DriveStatus status;
        const bool turning = std::abs(error) > 0.5;
        status.move_id = static_cast<std::uint32_t>(target + 1);
        status.kind = turning ? control::MoveKind::Turn : control::MoveKind::Forward;
        status.phase = control::MovePhase::Running;
        status.heading_source = control::HeadingSource::Gyro;
        status.heading_error_deg = error * 180.0 / kPi;
        status.heading_setpoint_deg = state.heading_deg + status.heading_error_deg;
        status.to_go = turning ? status.heading_error_deg : std::hypot(to_x, to_y);
        status.motion_used_s = static_cast<double>(tick) * kDt;
        status.motion_budget_s = 600.0;
        status.watcher_used = true;
        status.watcher_fresh = true;
        status.watcher_clear = picture.nearest_ahead_mm == 0 || picture.nearest_ahead_mm > 800;
        status.nearest_mm = static_cast<std::uint16_t>(std::min(picture.nearest_ahead_mm, 65535));
        base.publish(state, status);

        // ---- What the Astra watcher would publish ----
        if (now >= next_frame) {
            next_frame += static_cast<core::TimeNs>(1e9 / camera_fps);
            if (now - next_frame > core::kNsPerSec) next_frame = now;
            render(walls, x, y, heading, rng, picture);
            const bool clear = picture.nearest_ahead_mm == 0 || picture.nearest_ahead_mm > 800;
            camera.set_watcher(clear, clear ? 0 : 1, picture.nearest_ahead_mm);
            camera.publish_depth(picture.depth.data(), telemetry::kCameraWidth, telemetry::kCameraHeight, kFocalPx);
            camera.publish_colour(picture.rgb.data(), telemetry::kCameraWidth, telemetry::kCameraHeight);
        }
    }
    return 0;
}

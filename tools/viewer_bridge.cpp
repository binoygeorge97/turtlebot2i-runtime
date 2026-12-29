// viewer_bridge.cpp
//
// The robot's side of the live viewer. Run it on the NUC next to the drive
// program and the Astra watcher; then open http://<robot>:8080 in a browser
// on the laptop.
//
//   drive program ──/tb_base──┐
//                             ├─▶ viewer_bridge ──WebSocket──▶ browser on the laptop
//   Astra watcher ─/tb_depth──┤    builds the map,             draws everything
//                 /tb_colour──┘    compresses the picture
//
// It only ever *reads* the robot's shared memory and it accepts no commands
// from the network, so it cannot make the robot move. It runs at low priority
// and can be started, stopped or crash at any time without the drive program
// or the obstacle watcher noticing.
//
// What it does:
//   * 20 times a second: sends the robot's pose, speeds, battery and faults.
//   * 10 times a second: turns the newest depth frame into a scan and adds it
//     to the global map (src/mapping). Sends the changed part of the map
//     twice a second.
//   * While a viewer is connected: sends the colour picture as JPEG and a
//     small depth image for the 3D point cloud.
//
//   viewer_bridge [--port 8080] [--www viewer] [--prefix tb]
//                 [--camera-fps 10] [--depth-fps 5] [--jpeg-quality 70]
//                 [--lens-forward 0.0] [--lens-left 0.0]
//                 [--no-map] [--save-map FILE.pgm] [--cpu N]

#include <sched.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "control/messages.hpp"
#include "core/clock.hpp"
#include "mapping/depth_scan.hpp"
#include "mapping/occupancy_grid.hpp"
#include "telemetry/jpeg_encoder.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"
#include "telemetry/viewer_protocol.hpp"
#include "telemetry/web_server.hpp"

using namespace tb;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_stop(int) { g_stop = 1; }

struct Options {
    int port = 8080;
    std::string www = "viewer";
    std::string prefix = "tb";
    double camera_fps = 10.0;
    double depth_fps = 5.0;
    int jpeg_quality = 70;
    double lens_forward_m = 0.0;
    double lens_left_m = 0.0;
    bool map = true;
    std::string save_map;
    int cpu = -1;
};

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (arg == "--no-map") o.map = false;
        else if (arg == "--port" && (v = value())) o.port = std::atoi(v);
        else if (arg == "--www" && (v = value())) o.www = v;
        else if (arg == "--prefix" && (v = value())) o.prefix = v;
        else if (arg == "--camera-fps" && (v = value())) o.camera_fps = std::atof(v);
        else if (arg == "--depth-fps" && (v = value())) o.depth_fps = std::atof(v);
        else if (arg == "--jpeg-quality" && (v = value())) o.jpeg_quality = std::atoi(v);
        else if (arg == "--lens-forward" && (v = value())) o.lens_forward_m = std::atof(v);
        else if (arg == "--lens-left" && (v = value())) o.lens_left_m = std::atof(v);
        else if (arg == "--save-map" && (v = value())) o.save_map = v;
        else if (arg == "--cpu" && (v = value())) o.cpu = std::atoi(v);
        else return false;
    }
    return o.port > 0 && o.port < 65536 && o.camera_fps > 0.0 && o.depth_fps > 0.0;
}

// ---- Pose bookkeeping -----------------------------------------------------------

// The drive program's position starts from zero every time it starts. The
// map must not jump when that happens, so the bridge keeps its own "map
// frame": a fixed shift and turn applied to whatever the drive program
// reports. When the reported position jumps (a restart), the shift is
// re-chosen so that the robot stays where the map last had it.
class MapFrame {
public:
    mapping::Pose2 apply(const telemetry::BaseSample& s) noexcept {
        const bool restarted = have_last_ && (s.tick < last_tick_ ||
                                              std::hypot(s.x_m - last_odom_.x_m, s.y_m - last_odom_.y_m) > 0.5);
        if (restarted) {
            // Solve  map_pose == shift ∘ new_odom  for the shift.
            turn_ = last_map_.heading_rad - s.heading_rad;
            const double c = std::cos(turn_), sn = std::sin(turn_);
            shift_x_ = last_map_.x_m - (c * s.x_m - sn * s.y_m);
            shift_y_ = last_map_.y_m - (sn * s.x_m + c * s.y_m);
            ++restarts_;
        }
        const double c = std::cos(turn_), sn = std::sin(turn_);
        mapping::Pose2 pose;
        pose.x_m = shift_x_ + c * s.x_m - sn * s.y_m;
        pose.y_m = shift_y_ + sn * s.x_m + c * s.y_m;
        pose.heading_rad = s.heading_rad + turn_;
        have_last_ = true;
        last_tick_ = s.tick;
        last_odom_ = {s.x_m, s.y_m, s.heading_rad};
        last_map_ = pose;
        return pose;
    }
    int restarts() const noexcept { return restarts_; }

private:
    bool have_last_ = false;
    std::uint64_t last_tick_ = 0;
    mapping::Pose2 last_odom_{};
    mapping::Pose2 last_map_{};
    double turn_ = 0.0, shift_x_ = 0.0, shift_y_ = 0.0;
    int restarts_ = 0;
};

// The last couple of seconds of poses, so a camera frame can be placed where
// the robot was when the frame was taken rather than where it is now.
class PoseHistory {
public:
    void push(core::TimeNs stamp_ns, const mapping::Pose2& pose) noexcept {
        entries_[next_ % entries_.size()] = {stamp_ns, pose};
        ++next_;
    }
    bool empty() const noexcept { return next_ == 0; }

    mapping::Pose2 at(core::TimeNs stamp_ns) const noexcept {
        const std::size_t count = std::min(next_, entries_.size());
        const Entry* before = nullptr;
        const Entry* after = nullptr;
        for (std::size_t k = 0; k < count; ++k) {
            const Entry& e = entries_[k];
            if (e.stamp_ns <= stamp_ns && (before == nullptr || e.stamp_ns > before->stamp_ns)) before = &e;
            if (e.stamp_ns >= stamp_ns && (after == nullptr || e.stamp_ns < after->stamp_ns)) after = &e;
        }
        if (before == nullptr && after == nullptr) return {};
        if (before == nullptr) return after->pose;
        if (after == nullptr || after->stamp_ns == before->stamp_ns) return before->pose;
        const double t = static_cast<double>(stamp_ns - before->stamp_ns) /
                         static_cast<double>(after->stamp_ns - before->stamp_ns);
        mapping::Pose2 pose;
        pose.x_m = before->pose.x_m + t * (after->pose.x_m - before->pose.x_m);
        pose.y_m = before->pose.y_m + t * (after->pose.y_m - before->pose.y_m);
        pose.heading_rad = before->pose.heading_rad + t * (after->pose.heading_rad - before->pose.heading_rad);
        return pose;
    }

private:
    struct Entry {
        core::TimeNs stamp_ns = 0;
        mapping::Pose2 pose{};
    };
    std::array<Entry, 128> entries_{};
    std::size_t next_ = 0;
};

// ---- Small helpers ----------------------------------------------------------------

double seconds(core::TimeNs ns) { return static_cast<double>(ns) * 1e-9; }

const char* charger_text(std::uint8_t charger) {
    switch (charger) {
        case kobuki::charger::kDischarging: return "on battery";
        case kobuki::charger::kDockingCharged: return "docked, full";
        case kobuki::charger::kDockingCharging: return "docked, charging";
        case kobuki::charger::kAdapterCharged: return "adapter, full";
        case kobuki::charger::kAdapterCharging: return "adapter, charging";
        default: return "unknown";
    }
}

double cpu_seconds_used() {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
           static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) * 1e-6;
}

// The map as a picture: white free, black occupied, grey unknown.
void save_map_pgm(const mapping::OccupancyGrid& grid, const std::string& path) {
    const std::string tmp = path + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (f == nullptr) {
        std::printf("could not write %s\n", path.c_str());
        return;
    }
    const int n = mapping::OccupancyGrid::kSize;
    std::fprintf(f, "P5\n# 0.05 m per cell, robot start at the centre, x to the right, y up\n%d %d\n255\n", n, n);
    std::vector<std::uint8_t> row(static_cast<std::size_t>(n));
    for (int y = n - 1; y >= 0; --y) {   // pictures have row 0 at the top
        for (int x = 0; x < n; ++x) {
            row[static_cast<std::size_t>(x)] = static_cast<std::uint8_t>(127 - grid.at(x, y) * 127 / 100);
        }
        std::fwrite(row.data(), 1, row.size(), f);
    }
    std::fclose(f);
    std::rename(tmp.c_str(), path.c_str());
    std::printf("map saved to %s\n", path.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: %s [--port 8080] [--www DIR] [--prefix tb] [--camera-fps 10]\n"
                     "          [--depth-fps 5] [--jpeg-quality 70] [--lens-forward M] [--lens-left M]\n"
                     "          [--no-map] [--save-map FILE.pgm] [--cpu N]\n", argv[0]);
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    std::signal(SIGPIPE, SIG_IGN);

    // Stay out of the robot's way: lowest ordinary priority, and optionally
    // one fixed core (use one the control thread is not on).
    if (nice(10) == -1) { /* not important */ }
    if (options.cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(options.cpu, &set);
        if (sched_setaffinity(0, sizeof(set), &set) != 0) std::printf("could not pin to cpu %d\n", options.cpu);
    }

    telemetry::WebServer server;
    if (!server.start(options.port, options.www)) {
        std::fprintf(stderr, "%s\n", server.error().c_str());
        return 1;
    }
    if (std::FILE* f = std::fopen((options.www + "/index.html").c_str(), "rb")) {
        std::fclose(f);
    } else {
        std::printf("warning: %s/index.html not found; pass --www with the repo's viewer folder\n",
                    options.www.c_str());
    }
    std::printf("viewer bridge: open http://<this computer>:%d in a browser\n", options.port);

    const telemetry::TopicName base_name(options.prefix.c_str(), "base");
    const telemetry::TopicName depth_name(options.prefix.c_str(), "depth");
    const telemetry::TopicName colour_name(options.prefix.c_str(), "colour");
    telemetry::ShmReader<telemetry::BaseSample> base_reader;
    telemetry::ShmReader<telemetry::DepthFrame> depth_reader;
    telemetry::ShmReader<telemetry::ColourFrame> colour_reader;

    // Everything large is allocated once, here.
    auto depth = std::make_unique<telemetry::DepthFrame>();
    auto colour = std::make_unique<telemetry::ColourFrame>();
    auto grid = std::make_unique<mapping::OccupancyGrid>();
    auto scanner = std::make_unique<mapping::DepthToScan>();
    auto scan = std::make_unique<mapping::Scan>();
    telemetry::JpegEncoder jpeg(options.jpeg_quality);
    std::vector<std::uint8_t> jpeg_bytes;
    telemetry::MessageWriter message;
    std::vector<float> path;   // x, y, x, y, ... in the map frame
    path.reserve(2 * 100'000);
    std::vector<std::uint16_t> small_depth;
    std::string json;
    json.reserve(2048);

    telemetry::BaseSample base{};
    bool base_seen = false;
    std::uint64_t base_writes = 0, depth_writes = 0, colour_writes = 0;
    MapFrame map_frame;
    PoseHistory history;
    mapping::Pose2 pose{};
    mapping::CameraGeometry camera;
    camera.forward_m = options.lens_forward_m;
    camera.left_m = options.lens_left_m;
    bool floor_known = false;
    bool depth_seen = false, colour_seen = false;

    std::uint32_t camera_sequence = 0, depth_sequence = 0, map_sequence = 0, path_sequence = 0;
    std::size_t path_sent = 0;   // floats already sent to viewers
    int map_restarts_seen = 0;

    const core::TimeNs start = core::now_ns();
    core::TimeNs next_open = 0, next_state = 0, next_map_scan = 0, next_depth_send = 0;
    core::TimeNs next_camera = 0, next_map_send = 0, next_report = start + 5 * core::kNsPerSec;
    double cpu_at_report = cpu_seconds_used();
    std::uint64_t bytes_at_report = 0;
    double cpu_percent = 0.0, kbytes_per_s = 0.0;
    std::uint64_t scans_integrated = 0;

    const auto send_map_block = [&](const mapping::CellRect& rect, int viewer_id) {
        if (rect.empty()) return;
        using Grid = mapping::OccupancyGrid;
        message.begin(telemetry::MessageKind::Map, map_sequence++, seconds(core::now_ns()));
        message.put(static_cast<float>(Grid::kResolutionM));
        message.put(static_cast<float>(Grid::kOriginM));
        message.put(static_cast<float>(Grid::kOriginM));
        message.put(static_cast<std::uint16_t>(Grid::kSize));
        message.put(static_cast<std::uint16_t>(Grid::kSize));
        message.put(static_cast<std::uint16_t>(rect.x0));
        message.put(static_cast<std::uint16_t>(rect.y0));
        message.put(static_cast<std::uint16_t>(rect.width()));
        message.put(static_cast<std::uint16_t>(rect.height()));
        for (int y = rect.y0; y <= rect.y1; ++y) {
            message.put_bytes(grid->data() + static_cast<std::size_t>(y) * Grid::kSize + rect.x0,
                              static_cast<std::size_t>(rect.width()));
        }
        if (viewer_id < 0) {
            server.broadcast(telemetry::WebServer::Kind::Binary, message.data(), message.size(), false);
        } else {
            server.send(viewer_id, telemetry::WebServer::Kind::Binary, message.data(), message.size(), false);
        }
    };
    const auto send_path = [&](std::size_t first_float, int viewer_id) {
        message.begin(telemetry::MessageKind::Path, path_sequence++, seconds(core::now_ns()));
        message.put(static_cast<std::uint32_t>(first_float / 2));
        message.put(static_cast<std::uint32_t>((path.size() - first_float) / 2));
        message.put_bytes(path.data() + first_float, (path.size() - first_float) * sizeof(float));
        if (viewer_id < 0) {
            server.broadcast(telemetry::WebServer::Kind::Binary, message.data(), message.size(), false);
        } else {
            server.send(viewer_id, telemetry::WebServer::Kind::Binary, message.data(), message.size(), false);
        }
    };

    // "hello" tells a viewer to forget the map and path it has: the whole of
    // both follows. Sent to a viewer that has just connected, and to all of
    // them (viewer_id -1) when the bridge itself starts the map again.
    const auto send_hello = [&](int viewer_id) {
        char hello[256];
        const int n = std::snprintf(hello, sizeof(hello),
                                    "{\"type\":\"hello\",\"protocol\":%d,\"mapping\":%s,"
                                    "\"wheel_base_m\":%.3f,\"wheel_radius_m\":%.3f}",
                                    telemetry::kProtocolVersion, options.map ? "true" : "false",
                                    kobuki::kWheelBaseM, kobuki::kWheelRadiusM);
        if (viewer_id < 0) {
            server.broadcast(telemetry::WebServer::Kind::Text, hello, static_cast<std::size_t>(n), false);
        } else {
            server.send(viewer_id, telemetry::WebServer::Kind::Text, hello, static_cast<std::size_t>(n), false);
        }
    };

    // A viewer that has just connected gets everything it missed.
    server.on_viewer([&](int viewer_id) {
        send_hello(viewer_id);
        send_map_block(grid->known(), viewer_id);
        send_path(0, viewer_id);
        next_camera = 0;   // and a picture straight away
        next_depth_send = 0;
    });

    while (!g_stop) {
        server.poll(5);
        const core::TimeNs now = core::now_ns();

        // ---- Attach to whatever topics exist (their writers may start later) ----
        if (now >= next_open) {
            next_open = now + core::kNsPerSec;
            if (!base_reader.is_open() && base_reader.open(base_name.c_str())) std::printf("attached to %s\n", base_name.c_str());
            if (!depth_reader.is_open() && depth_reader.open(depth_name.c_str())) std::printf("attached to %s\n", depth_name.c_str());
            if (!colour_reader.is_open() && colour_reader.open(colour_name.c_str())) std::printf("attached to %s\n", colour_name.c_str());
        }

        // ---- Base: follow the pose ----
        if (base_reader.writes() != base_writes) {
            telemetry::BaseSample sample;
            const std::uint64_t writes = base_reader.writes();
            if (base_reader.load(sample)) {
                base_writes = writes;
                // A pretend base and the real one do not share a floor. When
                // the data changes from one to the other, the map and path
                // drawn so far belong to the wrong world: start again.
                if (base_seen && (sample.simulated != 0) != (base.simulated != 0)) {
                    grid->clear();
                    path.clear();
                    path_sent = 0;
                    map_frame = MapFrame{};
                    map_restarts_seen = 0;
                    history = PoseHistory{};
                    scans_integrated = 0;
                    send_hello(-1);
                    std::printf("the base is now %s: map and path started again\n",
                                sample.simulated ? "a simulated one" : "the real robot");
                }
                base = sample;
                base_seen = true;
                pose = map_frame.apply(base);
                history.push(base.stamp_ns, pose);
                if (map_frame.restarts() != map_restarts_seen) {
                    map_restarts_seen = map_frame.restarts();
                    std::printf("drive program restarted; keeping the robot where the map had it\n");
                }
                // Remember the path: a point every 3 cm.
                const std::size_t n = path.size();
                if (n < path.capacity() - 2 &&
                    (n == 0 || std::hypot(pose.x_m - path[n - 2], pose.y_m - path[n - 1]) >= 0.03)) {
                    path.push_back(static_cast<float>(pose.x_m));
                    path.push_back(static_cast<float>(pose.y_m));
                }
            }
        }
        const bool base_alive = base_seen && now - base.stamp_ns < core::kNsPerSec;

        // ---- Depth: map, and a small copy for the viewer's point cloud ----
        const bool want_scan = options.map && now >= next_map_scan;
        const bool want_depth_send = server.viewers() > 0 && now >= next_depth_send;
        if ((want_scan || want_depth_send) && depth_reader.writes() != depth_writes) {
            const std::uint64_t writes = depth_reader.writes();
            if (depth_reader.load(*depth) && depth->width == telemetry::kCameraWidth &&
                depth->height == telemetry::kCameraHeight) {
                depth_writes = writes;
                depth_seen = true;
                camera.focal_px = depth->focal_px > 1.0F ? depth->focal_px : 570.3;
                floor_known = depth->floor_valid != 0;
                if (floor_known) {
                    camera.floor_a = depth->floor_a;
                    camera.floor_b = depth->floor_b;
                    camera.floor_c = depth->floor_c;
                }
                const mapping::Pose2 frame_pose = history.empty() ? pose : history.at(depth->stamp_ns);

                // Map only when we know where the camera is (floor found) and
                // where the robot is (drive program alive).
                if (want_scan) next_map_scan = now + core::kNsPerSec / 10;
                if (want_scan && floor_known && base_alive) {
                    scanner->convert(depth->mm, camera, *scan);
                    grid->mark_free_disc(frame_pose.x_m, frame_pose.y_m, 0.18);
                    grid->integrate(frame_pose, *scan);
                    ++scans_integrated;
                }
                if (want_depth_send) {
                    next_depth_send = now + static_cast<core::TimeNs>(1e9 / options.depth_fps);
                    // Quarter size each way: the nearest reading of each 4x4 block.
                    constexpr int kShrink = 4;
                    const int w = telemetry::kCameraWidth / kShrink;
                    const int h = telemetry::kCameraHeight / kShrink;
                    small_depth.resize(static_cast<std::size_t>(w) * h);
                    for (int y = 0; y < h; ++y) {
                        for (int x = 0; x < w; ++x) {
                            std::uint16_t nearest = 0;
                            for (int dy = 0; dy < kShrink; dy += 2) {
                                const std::uint16_t* row = depth->mm + (y * kShrink + dy) * telemetry::kCameraWidth + x * kShrink;
                                for (int dx = 0; dx < kShrink; dx += 2) {
                                    const std::uint16_t mm = row[dx];
                                    if (mm != 0 && (nearest == 0 || mm < nearest)) nearest = mm;
                                }
                            }
                            small_depth[static_cast<std::size_t>(y) * w + x] = nearest;
                        }
                    }
                    message.begin(telemetry::MessageKind::Depth, depth_sequence++, seconds(depth->stamp_ns));
                    message.put(static_cast<std::uint16_t>(w));
                    message.put(static_cast<std::uint16_t>(h));
                    message.put(static_cast<float>(camera.focal_px / kShrink));
                    message.put(static_cast<float>(camera.floor_a));
                    message.put(static_cast<float>(camera.floor_b));
                    message.put(static_cast<float>(camera.floor_c));
                    message.put(static_cast<float>(camera.forward_m));
                    message.put(static_cast<float>(camera.left_m));
                    message.put(static_cast<float>(frame_pose.x_m));
                    message.put(static_cast<float>(frame_pose.y_m));
                    message.put(static_cast<float>(frame_pose.heading_rad));
                    message.put_bytes(small_depth.data(), small_depth.size() * sizeof(std::uint16_t));
                    server.broadcast(telemetry::WebServer::Kind::Binary, message.data(), message.size(), true);
                }
            }
        }

        // ---- Colour picture: only while somebody is watching ----
        if (server.viewers() > 0 && now >= next_camera && colour_reader.writes() != colour_writes) {
            const std::uint64_t writes = colour_reader.writes();
            if (colour_reader.load(*colour) && colour->width > 0 && colour->height > 0) {
                colour_writes = writes;
                colour_seen = true;
                next_camera = now + static_cast<core::TimeNs>(1e9 / options.camera_fps);
                jpeg.encode(colour->rgb, colour->width, colour->height, jpeg_bytes);
                message.begin(telemetry::MessageKind::Camera, camera_sequence++, seconds(colour->stamp_ns));
                message.put(colour->width);
                message.put(colour->height);
                message.put(std::uint32_t{0});
                message.put_bytes(jpeg_bytes.data(), jpeg_bytes.size());
                server.broadcast(telemetry::WebServer::Kind::Binary, message.data(), message.size(), true);
            }
        }

        // ---- Map and path updates, twice a second ----
        if (now >= next_map_send) {
            next_map_send = now + core::kNsPerSec / 2;
            const mapping::CellRect changed = grid->take_changed();
            if (server.viewers() > 0) {
                send_map_block(changed, -1);
                if (path.size() > path_sent) send_path(path_sent, -1);
            }
            path_sent = path.size();
        }

        // ---- State, 20 times a second ----
        if (now >= next_state && server.viewers() > 0) {
            next_state = now + core::kNsPerSec / 20;
            char faults[128];
            control::describe_faults(base.faults_latched, faults, sizeof(faults));
            const bool depth_alive = depth_seen && now - depth->stamp_ns < core::kNsPerSec;
            const bool colour_alive = colour_seen && now - colour->stamp_ns < 2 * core::kNsPerSec;
            // Where the drive program wants to point, moved into the map's frame
            // the same way the pose is.
            const double setpoint = base.heading_setpoint_rad + (pose.heading_rad - base.heading_rad);
            char text[2048];
            const int n = std::snprintf(
                text, sizeof(text),
                "{\"type\":\"state\",\"t\":%.3f,"
                "\"base\":{\"seen\":%s,\"alive\":%s,\"simulated\":%s,\"age_ms\":%.0f,\"x\":%.4f,\"y\":%.4f,\"heading\":%.5f,"
                "\"v\":%.4f,\"w\":%.4f,\"v_target\":%.4f,\"w_target\":%.4f,\"distance\":%.3f,"
                "\"battery_v\":%.1f,\"charger\":\"%s\",\"bumper\":%d,\"cliff\":%d,\"wheel_drop\":%d,"
                "\"faults_active\":%d,\"faults_latched\":%d,\"fault_text\":\"%s\",\"link_ok\":%s,"
                "\"gyro_calibrated\":%s,\"gyro_bias_deg_s\":%.3f,\"command_stale\":%s,\"tick\":%llu},"
                "\"drive\":{\"valid\":%s,\"move_id\":%u,\"kind\":%d,\"phase\":%d,\"heading_from_gyro\":%s,"
                "\"heading_setpoint\":%.5f,\"heading_error_deg\":%.2f,\"to_go\":%.4f,\"locked\":%s,"
                "\"faulted\":%s,\"motion_used_s\":%.1f,\"motion_budget_s\":%.1f,\"watcher_used\":%s,"
                "\"watcher_fresh\":%s,\"watcher_clear\":%s,\"watcher_has_sides\":%s,"
                "\"nearest_mm\":%d,\"left_mm\":%d,\"right_mm\":%d},"
                "\"camera\":{\"depth_alive\":%s,\"colour_alive\":%s,\"floor_known\":%s,\"height_m\":%.3f,"
                "\"tilt_up_deg\":%.2f,\"watcher\":{\"valid\":%s,\"clear\":%s,\"reason\":%d,"
                "\"nearest_mm\":%d,\"left_mm\":%d,\"right_mm\":%d}},"
                "\"bridge\":{\"viewers\":%d,\"cpu_percent\":%.1f,\"kbytes_per_s\":%.0f,\"mapping\":%s,"
                "\"scans\":%llu,\"skipped\":%llu,\"uptime_s\":%.0f}}",
                seconds(now),
                base_seen ? "true" : "false", base_alive ? "true" : "false",
                base.simulated ? "true" : "false",
                base_seen ? core::ns_to_ms(now - base.stamp_ns) : 0.0,
                pose.x_m, pose.y_m, pose.heading_rad,
                base.v_measured_m_s, base.w_measured_rad_s, base.v_target_m_s, base.w_target_rad_s,
                base.distance_m, base.battery_decivolts / 10.0, charger_text(base.charger),
                base.bumper, base.cliff, base.wheel_drop, base.faults_active, base.faults_latched,
                faults, base.link_ok ? "true" : "false", base.gyro_calibrated ? "true" : "false",
                base.gyro_bias_deg_s, base.command_stale ? "true" : "false",
                static_cast<unsigned long long>(base.tick),
                base.has_drive ? "true" : "false", base.move_id, base.move_kind, base.move_phase,
                base.heading_from_gyro ? "true" : "false", setpoint, base.heading_error_deg, base.to_go,
                base.locked ? "true" : "false", base.faulted ? "true" : "false", base.motion_used_s,
                base.motion_budget_s, base.watcher_used ? "true" : "false",
                base.watcher_fresh ? "true" : "false", base.watcher_clear ? "true" : "false",
                base.watcher_has_sides ? "true" : "false", base.nearest_mm, base.left_mm, base.right_mm,
                depth_alive ? "true" : "false", colour_alive ? "true" : "false",
                floor_known ? "true" : "false", floor_known ? camera.height_m() : 0.0,
                floor_known ? camera.tilt_up_rad() * 180.0 / 3.14159265358979323846 : 0.0,
                depth->watcher_valid ? "true" : "false", depth->watcher_clear ? "true" : "false",
                depth->watcher_reason, depth->nearest_mm, depth->left_mm, depth->right_mm,
                server.viewers(), cpu_percent, kbytes_per_s, options.map ? "true" : "false",
                static_cast<unsigned long long>(scans_integrated),
                static_cast<unsigned long long>(server.messages_skipped()), seconds(now - start));
            if (n > 0 && n < static_cast<int>(sizeof(text))) {
                server.broadcast(telemetry::WebServer::Kind::Text, text, static_cast<std::size_t>(n), true);
            }
        }

        // ---- Every 5 s: what this program itself costs ----
        if (now >= next_report) {
            next_report = now + 5 * core::kNsPerSec;
            const double cpu = cpu_seconds_used();
            cpu_percent = (cpu - cpu_at_report) / 5.0 * 100.0;
            kbytes_per_s = static_cast<double>(server.bytes_sent() - bytes_at_report) / 5.0 / 1000.0;
            cpu_at_report = cpu;
            bytes_at_report = server.bytes_sent();
            std::printf("viewers %d  cpu %.1f%% of one core  sending %.0f kB/s  base %s  depth %s  colour %s  scans %llu\n",
                        server.viewers(), cpu_percent, kbytes_per_s, base_alive ? "live" : "quiet",
                        depth_reader.is_open() ? "attached" : "absent",
                        colour_reader.is_open() ? "attached" : "absent",
                        static_cast<unsigned long long>(scans_integrated));
        }
    }

    if (!options.save_map.empty()) save_map_pgm(*grid, options.save_map);
    return 0;
}

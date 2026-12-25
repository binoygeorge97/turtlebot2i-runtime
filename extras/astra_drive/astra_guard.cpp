// astra_guard.cpp
//
// Obstacle watcher for the Orbbec Astra. Lives next to the vendor SDK in
// ~/orbbec-openni, NOT in turtlebot2i-runtime: the runtime only ever sees the
// small UDP message this program sends.
//
// What it does:
//   1. Start-up (robot standing still): finds the floor in the depth image
//      and from it the camera's height and tilt. Refuses to run if what it
//      finds is not where the floor has to be for this camera's mounting
//      (--camera-height, --camera-tilt-down), or if something fills the view.
//   2. Every depth frame (30 Hz): looks at the strip of space the robot would
//      drive through (its width, from the floor up to its height) and sends
//      one message to 127.0.0.1:PORT saying whether that strip is clear, and
//      how much room there is on each side of it (the sideways distance from
//      the robot's centreline to the nearest thing left and right of the
//      strip, up to --side-range ahead). What to do about a tight side is the
//      drive program's decision (kobuki_drive --side-min), not ours.
//   3. On SIGUSR1: saves the latest colour and depth frames to the output
//      directory, for a person (or Claude) to look at.
//   4. Every frame: copies the depth and colour frames, the floor it found
//      and its verdict into shared memory (telemetry/camera_publisher.hpp),
//      where the live viewer's bridge reads them. Nothing waits on a reader.
//
// "Not clear" is sent when any of these holds:
//   reason 1  something in the strip nearer than the stop distance
//   reason 2  the floor that was visible at start-up has mostly disappeared
//             (something very close is blocking the view; the camera cannot
//             measure anything nearer than about 0.6 m)
//   reason 3  almost the whole depth image is empty
//   reason 4  no depth frame arrived for 200 ms
//   reason 5  still finding the floor at start-up
//   reason 7  the watched floor no longer reads as it did when the floor was
//             found. Twice a second the distance to each watched floor pixel
//             is compared with what it was then; if they have shifted
//             together by more than 12% (about 3 degrees of tilt, or 4 cm of
//             height), with hardly any still reading as before, the camera
//             has moved, or the floor was never the floor. (A box or a wall
//             shifts only the pixels it covers; that is reason 1 or 2.)
//             From then on it looks for the floor again on every frame, and
//             carries on by itself once it finds a surface where the floor
//             has to be, or once the old floor reads as before. Until then it
//             stays not clear. It never takes a platform or a drop of more
//             than 5 cm for the floor.
// If this program dies, the messages stop, and the receiver treats silence
// as "not clear".
//
//   astra_guard [--port 47800] [--out DIR] [--half-width 0.25]
//               [--stop-distance 0.80] [--max-height 0.60]
//               [--side-width 0.75] [--side-range 1.20]
//               [--camera-height 0.34] [--camera-tilt-down 6.5] [--propped]
//               [--no-colour] [--blind-rule floor-share|dark-stretch]
//
// --camera-height and --camera-tilt-down say where the floor has to be, as
// measured with the robot on the floor; a fit within 5 cm and 4 degrees of
// them is accepted. --propped is for the robot standing on a prop with its
// wheels in the air: the floor may then be 0.25 to 0.60 m below the camera.
// --no-colour leaves the colour stream off (snapshots are then depth only).
//
// --blind-rule chooses how reason 2 is decided. floor-share (the default, and
// the rule the robot has run so far): more than half of the watched floor
// without a reading. dark-stretch: a stretch along the image's lower edge
// that has had no reading at all for a second, which is what a thing too
// close to measure does and the lab's dark carpet does not; with it the
// image also counts as empty below 40% with a reading instead of 10%. See
// BlindRule in depth_clearance.hpp for the measurements behind it.
//
// Every 30 s it prints how much processor time it used, split into this
// file's own loop and the camera library's threads.
//
// All the decisions (floor fit and its checks, strip and side readings,
// camera-moved, finding the floor again) are in the runtime,
// src/perception/depth_clearance.hpp, where they are tested on drawn scenes.
// This file is the part that needs the camera.

#include <OpenNI.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "control/clearance_message.hpp"
#include "perception/depth_clearance.hpp"
#include "telemetry/camera_publisher.hpp"

using namespace openni;
using tb::control::ClearanceMessage;
namespace perception = tb::perception;

namespace {

constexpr int kW = perception::kDepthWidth;
constexpr int kH = perception::kDepthHeight;

volatile std::sig_atomic_t g_stop = 0;
volatile std::sig_atomic_t g_snapshot = 0;
void on_stop(int) { g_stop = 1; }
void on_snapshot(int) { g_snapshot = 1; }

void write_file_atomically(const std::string& path, const char* header, const std::uint8_t* data,
                           std::size_t size) {
    const std::string tmp = path + ".tmp";
    if (std::FILE* f = std::fopen(tmp.c_str(), "wb")) {
        std::fputs(header, f);
        std::fwrite(data, 1, size, f);
        std::fclose(f);
        std::rename(tmp.c_str(), path.c_str());
    }
}

}  // namespace

int main(int argc, char** argv) {
    int port = 47800;
    std::string out_dir = ".";
    double half_width = 0.25;
    double stop_distance = 0.80;
    double max_height = 0.60;
    double side_width = 0.75;
    double side_range = 1.20;
    double camera_height = 0.34;
    double camera_tilt_down = 6.5;
    bool propped = false;
    bool want_colour = true;
    std::string blind_rule = "floor-share";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (arg == "--out" && i + 1 < argc) out_dir = argv[++i];
        else if (arg == "--half-width" && i + 1 < argc) half_width = std::atof(argv[++i]);
        else if (arg == "--stop-distance" && i + 1 < argc) stop_distance = std::atof(argv[++i]);
        else if (arg == "--max-height" && i + 1 < argc) max_height = std::atof(argv[++i]);
        else if (arg == "--side-width" && i + 1 < argc) side_width = std::atof(argv[++i]);
        else if (arg == "--side-range" && i + 1 < argc) side_range = std::atof(argv[++i]);
        else if (arg == "--camera-height" && i + 1 < argc) camera_height = std::atof(argv[++i]);
        else if (arg == "--camera-tilt-down" && i + 1 < argc) camera_tilt_down = std::atof(argv[++i]);
        else if (arg == "--propped") propped = true;
        else if (arg == "--no-colour") want_colour = false;
        else if (arg == "--blind-rule" && i + 1 < argc) blind_rule = argv[++i];
        else {
            std::fprintf(stderr, "usage: %s [--port N] [--out DIR] [--half-width M] "
                                 "[--stop-distance M] [--max-height M] [--side-width M] "
                                 "[--side-range M] [--camera-height M] "
                                 "[--camera-tilt-down DEG] [--propped] [--no-colour] "
                                 "[--blind-rule floor-share|dark-stretch]\n", argv[0]);
            return 2;
        }
    }
    if (blind_rule != "floor-share" && blind_rule != "dark-stretch") {
        std::fprintf(stderr, "--blind-rule is floor-share or dark-stretch\n");
        return 2;
    }
    perception::WatcherConfig config;
    config.zones.half_width_m = half_width;
    config.zones.max_height_m = max_height;
    config.zones.side_width_m = side_width;
    config.zones.side_range_m = side_range;
    config.stop_distance_m = stop_distance;
    config.blind_rule = blind_rule == "dark-stretch" ? perception::BlindRule::DarkStretch
                                                     : perception::BlindRule::FloorShare;
    config.limits = propped ? perception::FloorLimits::propped(camera_height, camera_tilt_down)
                            : perception::FloorLimits::mounted(camera_height, camera_tilt_down);
    perception::ClearanceWatcher watcher(config);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    std::signal(SIGUSR1, on_snapshot);

    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(static_cast<std::uint16_t>(port));
    dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    std::uint32_t sequence = 0;
    auto send_status = [&](bool clear, int reason, int nearest_mm, int left_mm = 0,
                           int right_mm = 0) {
        ClearanceMessage m;
        m.sequence = sequence++;
        m.clear = static_cast<std::uint8_t>(clear ? 1 : 0);
        m.reason = static_cast<std::uint8_t>(reason);
        m.nearest_mm = static_cast<std::uint16_t>(std::clamp(nearest_mm, 0, 65535));
        m.left_mm = static_cast<std::uint16_t>(std::clamp(left_mm, 0, 65535));
        m.right_mm = static_cast<std::uint16_t>(std::clamp(right_mm, 0, 65535));
        (void)::sendto(sock, &m, sizeof(m), 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
    };

    // For the live viewer. The watcher works the same without it.
    tb::telemetry::CameraPublisher telemetry;
    if (!telemetry.open()) std::printf("note: no telemetry for the live viewer (shared memory not available)\n");

    if (OpenNI::initialize() != STATUS_OK) {
        std::printf("initialize failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    Device device;
    if (device.open(ANY_DEVICE) != STATUS_OK) {
        std::printf("open failed: %s\n", OpenNI::getExtendedError());
        OpenNI::shutdown();
        return 1;
    }
    VideoStream depth_stream;
    VideoStream colour_stream;
    VideoMode mode;
    mode.setResolution(kW, kH);
    mode.setFps(30);
    mode.setPixelFormat(PIXEL_FORMAT_DEPTH_1_MM);
    if (depth_stream.create(device, SENSOR_DEPTH) != STATUS_OK ||
        depth_stream.setVideoMode(mode) != STATUS_OK) {
        std::printf("depth setup failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    depth_stream.setMirroringEnabled(false);  // image left = robot's left
    if (depth_stream.start() != STATUS_OK) {
        std::printf("depth start failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    bool have_colour = false;
    mode.setPixelFormat(PIXEL_FORMAT_RGB888);
    if (want_colour && colour_stream.create(device, SENSOR_COLOR) == STATUS_OK &&
        colour_stream.setVideoMode(mode) == STATUS_OK) {
        colour_stream.setMirroringEnabled(false);
        have_colour = colour_stream.start() == STATUS_OK;
    }
    std::printf("depth streaming; colour %s\n",
                have_colour ? "streaming" : want_colour ? "NOT available" : "not asked for");

    std::vector<std::uint16_t> depth(kW * kH);
    std::vector<std::uint8_t> colour;

    using clock = std::chrono::steady_clock;
    auto last_report = clock::now();
    auto last_no_floor_note = clock::now() - std::chrono::seconds(60);
    int clear_frames = 0, total_frames = 0;
    perception::WatcherOutput last;  // the latest decision, for snapshots

    // Says what a calibration measured against what it may be.
    auto print_fit_against_limits = [&]() {
        const perception::Plane& fit = watcher.last_fit();
        const perception::FloorLimits& l = watcher.limits();
        if (watcher.have_last_fit()) {
            std::printf("  the surface found is %.3f m below the camera, tilted %.1f deg down, "
                        "roll %.1f deg\n",
                        fit.camera_height_m(), -fit.tilt_up_deg(), fit.roll_deg());
        }
        std::printf("  the floor has to be %.2f to %.2f m below the camera, tilted %.1f to %.1f "
                    "deg down%s\n",
                    l.height_min_m, l.height_max_m, l.tilt_down_min_deg, l.tilt_down_max_deg,
                    propped ? " (--propped)" : "");
    };
    auto print_floor = [&](const char* what) {
        const perception::Plane& floor = watcher.floor();
        std::printf("%s: camera %.3f m above it, tilted up %.1f deg, roll %.1f deg; "
                    "%zu floor pixels ahead are watched\n",
                    what, floor.camera_height_m(), floor.tilt_up_deg(), floor.roll_deg(),
                    watcher.watched_pixels());
        // TELEMETRY HOOK (floor): watcher.floor() (a, b, c) is new here, at
        // start-up and again each time the floor is found again.
        telemetry.set_floor(floor.a, floor.b, floor.c);
    };

    // Processor time: this thread's (the loop below) and the whole program's
    // (which adds the camera library's threads).
    auto cpu_seconds = [](clockid_t which) {
        timespec t{};
        ::clock_gettime(which, &t);
        return static_cast<double>(t.tv_sec) + 1e-9 * static_cast<double>(t.tv_nsec);
    };
    auto load_from = clock::now();
    double load_own = cpu_seconds(CLOCK_THREAD_CPUTIME_ID);
    double load_all = cpu_seconds(CLOCK_PROCESS_CPUTIME_ID);
    int load_frames = 0;

    VideoStream* streams[2] = {&depth_stream, &colour_stream};
    const int stream_count = have_colour ? 2 : 1;
    auto last_depth_time = clock::now();
    int exit_code = 0;

    while (!g_stop) {
        int ready = -1;
        const Status st = OpenNI::waitForAnyStream(streams, stream_count, &ready, 100);
        const auto now = clock::now();
        if (std::chrono::duration<double>(now - last_depth_time).count() > 0.2) {
            send_status(false, 4, 0);  // depth has gone quiet
        }
        if (const double wall = std::chrono::duration<double>(now - load_from).count();
            wall >= 30.0) {
            const double own = cpu_seconds(CLOCK_THREAD_CPUTIME_ID);
            const double all = cpu_seconds(CLOCK_PROCESS_CPUTIME_ID);
            std::printf("processor: %.0f%% of one core over the last %.0f s (%.1f depth frames a "
                        "second): %.0f%% in this program's own loop, %.0f%% in the camera "
                        "library's threads\n",
                        100.0 * (all - load_all) / wall, wall, load_frames / wall,
                        100.0 * (own - load_own) / wall,
                        100.0 * ((all - load_all) - (own - load_own)) / wall);
            load_from = now;
            load_own = own;
            load_all = all;
            load_frames = 0;
        }
        if (st != STATUS_OK) continue;

        VideoFrameRef frame;
        if (ready == 1) {
            if (colour_stream.readFrame(&frame) == STATUS_OK) {
                const auto* d = static_cast<const std::uint8_t*>(frame.getData());
                colour.assign(d, d + frame.getDataSize());
                // TELEMETRY HOOK (colour): `colour` holds the new 640x480 RGB frame.
                if (colour.size() == static_cast<std::size_t>(kW) * kH * 3) telemetry.publish_colour(colour.data(), kW, kH);
            }
            continue;
        }
        if (depth_stream.readFrame(&frame) != STATUS_OK) continue;
        if (frame.getWidth() != kW || frame.getHeight() != kH) {
            std::printf("unexpected depth frame size %dx%d\n", frame.getWidth(), frame.getHeight());
            exit_code = 1;
            break;
        }
        std::memcpy(depth.data(), frame.getData(), depth.size() * 2);
        // TELEMETRY HOOK (depth): `depth` holds the new 640x480 frame, in mm.
        telemetry.publish_depth(depth.data(), kW, kH, perception::kDepthFocalPx);
        last_depth_time = now;
        ++load_frames;

        if (g_snapshot) {
            g_snapshot = 0;
            // Depth as 16-bit big-endian PGM, colour as PPM.
            std::vector<std::uint8_t> be(depth.size() * 2);
            for (std::size_t i = 0; i < depth.size(); ++i) {
                be[2 * i] = static_cast<std::uint8_t>(depth[i] >> 8);
                be[2 * i + 1] = static_cast<std::uint8_t>(depth[i] & 0xFF);
            }
            write_file_atomically(out_dir + "/guard_depth.pgm", "P5\n640 480\n65535\n", be.data(), be.size());
            if (!colour.empty()) {
                write_file_atomically(out_dir + "/guard_colour.ppm", "P6\n640 480\n255\n",
                                      colour.data(), colour.size());
            }
            char text[240];
            std::snprintf(text, sizeof(text),
                          "clear=%d reason=%d nearest_mm=%d left_mm=%d right_mm=%d "
                          "floor_blank_pct=%.0f\n",
                          last.clear ? 1 : 0, last.reason, last.seen.nearest_mm, last.seen.left_mm,
                          last.seen.right_mm, 100.0 * last.blank_share);
            write_file_atomically(out_dir + "/guard_status.txt", text, nullptr, 0);
            std::printf("snapshot written\n");
        }

        // ---- The decision for this frame ----
        const perception::WatcherOutput out = watcher.add_frame(depth.data());
        last = out;
        // TELEMETRY HOOK (decision): `out` is what is sent for this frame.
        telemetry.set_watcher(out.clear, out.reason, out.seen.nearest_mm, out.seen.left_mm, out.seen.right_mm);
        send_status(out.clear, out.reason, out.seen.nearest_mm, out.seen.left_mm, out.seen.right_mm);

        switch (out.event) {
            case perception::WatcherEvent::None:
                break;
            case perception::WatcherEvent::FloorFound:
                print_floor("floor found");
                std::printf("watching a strip %.2f m wide, floor+%.2f to %.2f m, stop distance "
                            "%.2f m; sides out to %.2f m from the centreline, up to %.2f m ahead\n",
                            2 * half_width, perception::kFloorBandM, max_height, stop_distance,
                            side_width, side_range);
                std::printf("blind rule: %s\n", blind_rule.c_str());
                break;
            case perception::WatcherEvent::CannotStart:
                std::printf("CANNOT START: %s\n", watcher.problem().c_str());
                print_fit_against_limits();
                std::printf("  Keep the robot and the area in front of it still and clear. If the "
                            "camera was re-mounted, give --camera-height and --camera-tilt-down; "
                            "if the robot is on a prop, --propped.\n");
                exit_code = 3;
                break;
            case perception::WatcherEvent::CameraMoved:
                std::printf("CAMERA MOVED: the watched floor now reads %+.0f%% %s than when the "
                            "floor was found. Not clear until the floor is found again.\n",
                            100.0 * out.floor_shift, out.floor_shift > 0 ? "farther" : "nearer");
                break;
            case perception::WatcherEvent::FloorFoundAgain:
                print_floor("FLOOR FOUND AGAIN");
                break;
            case perception::WatcherEvent::FloorBack:
                std::printf("FLOOR BACK: the watched floor reads as before again\n");
                break;
            case perception::WatcherEvent::StillNoFloor:
                // Tried again and failed: say why, but not 1.5 times a second.
                if (std::chrono::duration<double>(now - last_no_floor_note).count() >= 5.0) {
                    std::printf("still no floor: %s\n", watcher.problem().c_str());
                    print_fit_against_limits();
                    last_no_floor_note = now;
                }
                break;
        }
        if (exit_code != 0) break;
        if (out.reason == perception::reason::kCalibrating) continue;  // nothing to report yet

        ++total_frames;
        if (out.clear) ++clear_frames;
        if (std::chrono::duration<double>(now - last_report).count() >= 1.0) {
            const int r = out.reason;
            std::printf("%s  nearest in strip %s%d mm  room left %s%d mm, right %s%d mm  "
                        "watched floor blank %2.0f%%  depth valid %2.0f%%  "
                        "(%d of %d frames clear)  floor shift %+.0f%%  dark stretch %.0f%% of "
                        "the limit\n",
                        r == 0 ? "CLEAR  " : r == 1 ? "BLOCKED" : r == 2 ? "BLIND  " : r == 7 ? "MOVED  " : "EMPTY  ",
                        out.seen.nearest_mm == 0 ? "none " : "", out.seen.nearest_mm,
                        out.seen.left_mm == 0 ? "open " : "", out.seen.left_mm,
                        out.seen.right_mm == 0 ? "open " : "", out.seen.right_mm,
                        100.0 * out.blank_share, 100.0 * out.seen.valid / std::max(out.seen.total, 1),
                        clear_frames, total_frames, 100.0 * out.floor_shift,
                        100.0 * out.dark_stretch);
            last_report = now;
            clear_frames = total_frames = 0;
        }
    }

    send_status(false, 6, 0);  // 6 = watcher exiting
    depth_stream.stop();
    depth_stream.destroy();
    if (have_colour) {
        colour_stream.stop();
        colour_stream.destroy();
    }
    device.close();
    OpenNI::shutdown();
    return exit_code;
}

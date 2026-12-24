// astra_guard.cpp
//
// Obstacle watcher for the Orbbec Astra. Lives next to the vendor SDK in
// ~/orbbec-openni, NOT in turtlebot2i-runtime: the runtime only ever sees the
// small UDP message this program sends.
//
// What it does:
//   1. Start-up (robot standing still): finds the floor in the depth image
//      and from it the camera's height and tilt. Refuses to run if it cannot.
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
//   reason 7  the camera is no longer where it was at start-up. Twice a
//             second the distance to each watched floor pixel is compared
//             with what it was at start-up; if they have shifted together by
//             more than 12% (about 1 degree of tilt, or 2 cm of height) the
//             camera has moved. Restart the watcher with the robot still.
// If this program dies, the messages stop, and the receiver treats silence
// as "not clear".
//
//   astra_guard [--port 47800] [--out DIR] [--half-width 0.25]
//               [--stop-distance 0.80] [--max-height 0.60]
//               [--side-width 0.75] [--side-range 1.20]
//
// The arithmetic on the depth image (floor fit, strip and side readings) is
// in the runtime, src/perception/depth_clearance.hpp, where it is tested on
// drawn scenes. This file is the part that needs the camera.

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
#include <string>
#include <vector>

#include "control/clearance_message.hpp"
#include "perception/depth_clearance.hpp"
#include "telemetry/camera_publisher.hpp"

using namespace openni;
using tb::control::ClearanceMessage;
using tb::perception::Plane;
using tb::perception::fit_floor;

namespace {

constexpr int kW = tb::perception::kDepthWidth;
constexpr int kH = tb::perception::kDepthHeight;
constexpr int kStep = tb::perception::kDepthStep;
constexpr double kFocalPx = tb::perception::kDepthFocalPx;
constexpr double kFloorBandM = tb::perception::kFloorBandM;
constexpr int kWarmupFrames = 20;
constexpr int kCalibrationFrames = 20;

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
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (arg == "--out" && i + 1 < argc) out_dir = argv[++i];
        else if (arg == "--half-width" && i + 1 < argc) half_width = std::atof(argv[++i]);
        else if (arg == "--stop-distance" && i + 1 < argc) stop_distance = std::atof(argv[++i]);
        else if (arg == "--max-height" && i + 1 < argc) max_height = std::atof(argv[++i]);
        else if (arg == "--side-width" && i + 1 < argc) side_width = std::atof(argv[++i]);
        else if (arg == "--side-range" && i + 1 < argc) side_range = std::atof(argv[++i]);
        else {
            std::fprintf(stderr, "usage: %s [--port N] [--out DIR] [--half-width M] "
                                 "[--stop-distance M] [--max-height M] [--side-width M] "
                                 "[--side-range M]\n", argv[0]);
            return 2;
        }
    }
    tb::perception::ClearanceZones zones;
    zones.half_width_m = half_width;
    zones.max_height_m = max_height;
    zones.side_width_m = side_width;
    zones.side_range_m = side_range;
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

    // Shares every frame with other processes through shared memory (the
    // live viewer's bridge reads it). If that cannot be set up, or another
    // program already publishes there, watching carries on without it.
    tb::telemetry::CameraPublisher telemetry;
    if (!telemetry.open()) std::printf("note: not sharing frames (shared memory /tb_depth, /tb_colour is not available)\n");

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
    if (colour_stream.create(device, SENSOR_COLOR) == STATUS_OK &&
        colour_stream.setVideoMode(mode) == STATUS_OK) {
        colour_stream.setMirroringEnabled(false);
        have_colour = colour_stream.start() == STATUS_OK;
    }
    std::printf("depth streaming; colour %s\n", have_colour ? "streaming" : "NOT available");

    std::vector<std::uint16_t> depth(kW * kH);
    std::vector<std::uint8_t> colour;
    bool depth_seen = false;

    // Calibration state
    int frames = 0;
    int fits = 0;
    Plane sum;
    Plane floor;
    bool calibrated = false;
    std::vector<std::uint16_t> floor_hits((kW / kStep) * (kH / kStep), 0);
    std::vector<int> patch;  // indices into depth[] of pixels that showed floor in the strip
    std::vector<double> patch_mm;                       // their distance at start-up
    std::vector<double> floor_mm_sum(floor_hits.size(), 0.0);
    double fit_height_min = 1e9, fit_height_max = -1e9;
    std::vector<double> ratios;

    using clock = std::chrono::steady_clock;
    auto last_report = clock::now();
    int clear_frames = 0, total_frames = 0, last_nearest = 0, last_reason = 0;
    int last_left = 0, last_right = 0;
    int moved_checks = 0;       // floor checks in a row that disagreed with start-up
    bool camera_moved = false;  // latched
    double height_now = 0.0, tilt_now = 0.0, floor_shift = 0.0;
    double last_blank = 0.0;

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
        if (st != STATUS_OK) continue;

        VideoFrameRef frame;
        if (ready == 1) {
            if (colour_stream.readFrame(&frame) == STATUS_OK) {
                const auto* d = static_cast<const std::uint8_t*>(frame.getData());
                colour.assign(d, d + frame.getDataSize());
                // TELEMETRY HOOK (colour): `colour` holds the new 640x480 RGB frame.
                if (frame.getDataSize() == kW * kH * 3) telemetry.publish_colour(colour.data(), kW, kH);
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
        // It carries the floor and the previous frame's verdict along with it.
        telemetry.publish_depth(depth.data(), kW, kH, kFocalPx);
        depth_seen = true;
        last_depth_time = now;
        ++frames;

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
                          last_reason == 0 ? 1 : 0, last_reason, last_nearest, last_left, last_right,
                          100.0 * last_blank);
            write_file_atomically(out_dir + "/guard_status.txt", text, nullptr, 0);
            std::printf("snapshot written\n");
        }

        // ---- Start-up: find the floor ----
        if (!calibrated) {
            send_status(false, 5, 0);  // 5 = still calibrating
            telemetry.set_watcher(false, 5, 0);
            if (frames <= kWarmupFrames) continue;
            Plane p;
            int used = 0;
            double residual = 0.0;
            if (fit_floor(depth.data(), p, used, residual) && residual < 0.02) {
                sum.a += p.a; sum.b += p.b; sum.c += p.c;
                ++fits;
                fit_height_min = std::min(fit_height_min, -p.c / p.norm());
                fit_height_max = std::max(fit_height_max, -p.c / p.norm());
                for (int v = 0; v < kH; v += kStep) {
                    for (int u = 0; u < kW; u += kStep) {
                        const std::uint16_t mm = depth[v * kW + u];
                        if (mm == 0) continue;
                        const double z = mm / 1000.0;
                        const double x = (u - (kW / 2 - 0.5)) * z / kFocalPx;
                        const double y = ((kH / 2 - 0.5) - v) * z / kFocalPx;
                        if (std::abs(x) <= half_width && z <= 2.5 &&
                            std::abs(p.height_of(x, y, z)) <= kFloorBandM) {
                            ++floor_hits[(v / kStep) * (kW / kStep) + u / kStep];
                            floor_mm_sum[(v / kStep) * (kW / kStep) + u / kStep] += mm;
                        }
                    }
                }
            }
            if (frames < kWarmupFrames + kCalibrationFrames) continue;
            if (fits < kCalibrationFrames / 2) {
                std::printf("CANNOT START: no steady floor found in the depth image "
                            "(%d good fits of %d frames)\n", fits, kCalibrationFrames);
                exit_code = 3;
                break;
            }
            floor.a = sum.a / fits; floor.b = sum.b / fits; floor.c = sum.c / fits;
            const double height = -floor.c / floor.norm();
            for (int v = 0; v < kH; v += kStep) {
                for (int u = 0; u < kW; u += kStep) {
                    const std::size_t cell = (v / kStep) * (kW / kStep) + u / kStep;
                    if (floor_hits[cell] * 10 >= fits * 6) {
                        patch.push_back(v * kW + u);
                        patch_mm.push_back(floor_mm_sum[cell] / floor_hits[cell]);
                    }
                }
            }
            std::printf("floor found: camera %.3f m above it, tilted up %.1f deg, roll %.1f deg; "
                        "%zu floor pixels ahead are watched\n",
                        height, std::atan(-floor.a) * 180.0 / M_PI, std::atan(floor.b) * 180.0 / M_PI,
                        patch.size());
            if (fit_height_max - fit_height_min > 0.05) {
                std::printf("CANNOT START: the view was changing during start-up (camera height "
                            "measured between %.3f and %.3f m). Keep the robot and the area "
                            "in front of it still.\n", fit_height_min, fit_height_max);
                exit_code = 3;
                break;
            }
            height_now = height;
            tilt_now = std::atan(-floor.a) * 180.0 / M_PI;
            if (height < 0.05 || height > 0.80 || patch.size() < 150) {
                std::printf("CANNOT START: that does not look like a usable view of the floor\n");
                exit_code = 3;
                break;
            }
            std::printf("watching a strip %.2f m wide, floor+%.2f to %.2f m, stop distance %.2f m; "
                        "sides out to %.2f m from the centreline, up to %.2f m ahead\n",
                        2 * half_width, kFloorBandM, max_height, stop_distance, side_width,
                        side_range);
            // TELEMETRY HOOK (floor): `floor` (a, b, c) is final from here on.
            telemetry.set_floor(floor.a, floor.b, floor.c);
            calibrated = true;
            continue;
        }

        // ---- Every frame: is the strip ahead clear? ----
        const tb::perception::FrameClearance seen =
            tb::perception::analyse_frame(depth.data(), floor, zones);
        const int valid = seen.valid;
        const int total = seen.total;
        const int nearest_mm = seen.nearest_mm;
        int blank = 0;
        for (int index : patch) if (depth[index] == 0) ++blank;
        const double blank_share = static_cast<double>(blank) / static_cast<double>(patch.size());

        // ---- Twice a second: is the camera still where it was? ----
        if (frames % 15 == 0) {
            ratios.clear();
            for (std::size_t k = 0; k < patch.size(); ++k) {
                const std::uint16_t mm = depth[patch[k]];
                if (mm != 0) ratios.push_back(mm / patch_mm[k]);
            }
            if (ratios.size() * 10 >= patch.size() * 4) {  // enough floor in sight to judge
                std::nth_element(ratios.begin(), ratios.begin() + ratios.size() / 2, ratios.end());
                floor_shift = ratios[ratios.size() / 2] - 1.0;
                const bool differs = std::abs(floor_shift) > 0.12;
                moved_checks = differs ? std::min(moved_checks + 1, 2) : std::max(moved_checks - 1, 0);
                if (moved_checks == 2 && !camera_moved) {
                    camera_moved = true;
                    std::printf("CAMERA MOVED: the watched floor now reads %+.0f%% %s than at "
                                "start-up. Restart the watcher.\n", 100.0 * floor_shift,
                                floor_shift > 0 ? "farther" : "nearer");
                } else if (moved_checks == 0) {
                    camera_moved = false;
                }
            }
            // Too little floor in sight: the checks below cover that.
        }

        int reason = 0;
        if (valid * 10 < total) reason = 3;
        else if (nearest_mm != 0 && nearest_mm < stop_distance * 1000.0) reason = 1;
        else if (blank_share > 0.5) reason = 2;
        else if (camera_moved) reason = 7;
        send_status(reason == 0, reason, nearest_mm, seen.left_mm, seen.right_mm);
        telemetry.set_watcher(reason == 0, reason, nearest_mm, seen.left_mm, seen.right_mm);

        ++total_frames;
        if (reason == 0) ++clear_frames;
        last_nearest = nearest_mm;
        last_left = seen.left_mm;
        last_right = seen.right_mm;
        last_reason = reason;
        last_blank = blank_share;
        if (std::chrono::duration<double>(now - last_report).count() >= 1.0) {
            std::printf("%s  nearest in strip %s%d mm  room left %s%d mm, right %s%d mm  "
                        "watched floor blank %2.0f%%  depth valid %2.0f%%  "
                        "(%d of %d frames clear)  floor shift %+.0f%%\n",
                        reason == 0 ? "CLEAR  " : reason == 1 ? "BLOCKED" : reason == 2 ? "BLIND  " : reason == 7 ? "MOVED  " : "EMPTY  ",
                        nearest_mm == 0 ? "none " : "", nearest_mm,
                        seen.left_mm == 0 ? "open " : "", seen.left_mm,
                        seen.right_mm == 0 ? "open " : "", seen.right_mm, 100.0 * blank_share,
                        100.0 * valid / total, clear_frames, total_frames, 100.0 * floor_shift);
            last_report = now;
            clear_frames = total_frames = 0;
        }
    }

    send_status(false, 6, 0);  // 6 = watcher exiting
    (void)depth_seen;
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

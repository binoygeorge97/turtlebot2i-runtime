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
//      one message to 127.0.0.1:PORT saying whether that strip is clear.
//   3. On SIGUSR1: saves the latest colour and depth frames to the output
//      directory, for a person (or Claude) to look at.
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

using namespace openni;

namespace {

// Must match ClearanceMessage in turtlebot2i-runtime/tools/kobuki_wheel_test.cpp.
struct ClearanceMessage {
    std::uint32_t magic;
    std::uint32_t sequence;
    std::uint8_t clear;
    std::uint8_t reason;
    std::uint16_t nearest_mm;
};
constexpr std::uint32_t kClearanceMagic = 0x47444254;  // "TBDG"

constexpr int kW = 640;
constexpr int kH = 480;
constexpr int kStep = 2;                 // look at every 2nd pixel each way
constexpr double kFocalPx = 570.3;       // Astra depth, 640x480
constexpr double kFloorBandM = 0.05;     // within this of the floor counts as floor
constexpr double kBinM = 0.05;           // obstacle distances are binned this finely
constexpr int kBins = 80;                // out to 4 m
constexpr int kMinCluster = 12;          // pixels in one bin before it counts
constexpr int kWarmupFrames = 20;
constexpr int kCalibrationFrames = 20;

volatile std::sig_atomic_t g_stop = 0;
volatile std::sig_atomic_t g_snapshot = 0;
void on_stop(int) { g_stop = 1; }
void on_snapshot(int) { g_snapshot = 1; }

struct Plane {  // floor: y = a z + b x + c in camera coordinates (x right, y up, z forward), metres
    double a = 0, b = 0, c = 0;
    double norm() const { return std::sqrt(1.0 + a * a + b * b); }
    double height_of(double x, double y, double z) const { return (y - (a * z + b * x + c)) / norm(); }
};

// Least-squares floor fit on the lower part of one depth frame.
bool fit_floor(const std::uint16_t* depth, Plane& out, int& points_used, double& residual_m) {
    struct P { double x, y, z; };
    std::vector<P> pts;
    for (int v = kH - 110; v < kH; v += kStep) {
        for (int u = 0; u < kW; u += kStep) {
            const std::uint16_t mm = depth[v * kW + u];
            if (mm == 0 || mm > 2500) continue;
            const double z = mm / 1000.0;
            pts.push_back({(u - (kW / 2 - 0.5)) * z / kFocalPx, ((kH / 2 - 0.5) - v) * z / kFocalPx, z});
        }
    }
    Plane p;
    for (int pass = 0; pass < 4; ++pass) {
        if (pts.size() < 600) return false;
        double s[3][4] = {};
        for (const P& q : pts) {
            const double r[3] = {q.z, q.x, 1.0};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) s[i][j] += r[i] * r[j];
                s[i][3] += r[i] * q.y;
            }
        }
        for (int i = 0; i < 3; ++i) {
            int best = i;
            for (int k = i + 1; k < 3; ++k) if (std::abs(s[k][i]) > std::abs(s[best][i])) best = k;
            for (int j = 0; j < 4; ++j) std::swap(s[i][j], s[best][j]);
            if (std::abs(s[i][i]) < 1e-9) return false;
            for (int k = 0; k < 3; ++k) {
                if (k == i) continue;
                const double f = s[k][i] / s[i][i];
                for (int j = 0; j < 4; ++j) s[k][j] -= f * s[i][j];
            }
        }
        p.a = s[0][3] / s[0][0];
        p.b = s[1][3] / s[1][1];
        p.c = s[2][3] / s[2][2];
        if (pass < 3) {  // drop what is not floor and fit again
            std::vector<P> keep;
            for (const P& q : pts) if (std::abs(p.height_of(q.x, q.y, q.z)) < 0.03) keep.push_back(q);
            pts.swap(keep);
        }
    }
    std::vector<double> res;
    for (const P& q : pts) res.push_back(std::abs(p.height_of(q.x, q.y, q.z)));
    std::sort(res.begin(), res.end());
    out = p;
    points_used = static_cast<int>(pts.size());
    residual_m = res[res.size() / 2];
    return true;
}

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
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (arg == "--out" && i + 1 < argc) out_dir = argv[++i];
        else if (arg == "--half-width" && i + 1 < argc) half_width = std::atof(argv[++i]);
        else if (arg == "--stop-distance" && i + 1 < argc) stop_distance = std::atof(argv[++i]);
        else if (arg == "--max-height" && i + 1 < argc) max_height = std::atof(argv[++i]);
        else {
            std::fprintf(stderr, "usage: %s [--port N] [--out DIR] [--half-width M] "
                                 "[--stop-distance M] [--max-height M]\n", argv[0]);
            return 2;
        }
    }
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
    auto send_status = [&](bool clear, int reason, int nearest_mm) {
        ClearanceMessage m{kClearanceMagic, sequence++, static_cast<std::uint8_t>(clear ? 1 : 0),
                           static_cast<std::uint8_t>(reason),
                           static_cast<std::uint16_t>(std::clamp(nearest_mm, 0, 65535))};
        (void)::sendto(sock, &m, sizeof(m), 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
    };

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
            char text[200];
            std::snprintf(text, sizeof(text), "clear=%d reason=%d nearest_mm=%d floor_blank_pct=%.0f\n",
                          last_reason == 0 ? 1 : 0, last_reason, last_nearest, 100.0 * last_blank);
            write_file_atomically(out_dir + "/guard_status.txt", text, nullptr, 0);
            std::printf("snapshot written\n");
        }

        // ---- Start-up: find the floor ----
        if (!calibrated) {
            send_status(false, 5, 0);  // 5 = still calibrating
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
            std::printf("watching a strip %.2f m wide, floor+%.2f to %.2f m, stop distance %.2f m\n",
                        2 * half_width, kFloorBandM, max_height, stop_distance);
            calibrated = true;
            continue;
        }

        // ---- Every frame: is the strip ahead clear? ----
        int bins[kBins] = {};
        int valid = 0, total = 0;
        for (int v = 0; v < kH; v += kStep) {
            for (int u = 0; u < kW; u += kStep) {
                ++total;
                const std::uint16_t mm = depth[v * kW + u];
                if (mm == 0) continue;
                ++valid;
                const double z = mm / 1000.0;
                const double x = (u - (kW / 2 - 0.5)) * z / kFocalPx;
                if (std::abs(x) > half_width) continue;
                const double y = ((kH / 2 - 0.5) - v) * z / kFocalPx;
                const double h = floor.height_of(x, y, z);
                if (h > kFloorBandM && h < max_height) {
                    const int bin = static_cast<int>(z / kBinM);
                    if (bin < kBins) ++bins[bin];
                }
            }
        }
        int nearest_mm = 0;
        for (int k = 0; k < kBins; ++k) {
            if (bins[k] >= kMinCluster) {
                nearest_mm = static_cast<int>(k * kBinM * 1000.0);
                break;
            }
        }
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
        send_status(reason == 0, reason, nearest_mm);

        ++total_frames;
        if (reason == 0) ++clear_frames;
        last_nearest = nearest_mm;
        last_reason = reason;
        last_blank = blank_share;
        if (std::chrono::duration<double>(now - last_report).count() >= 1.0) {
            std::printf("%s  nearest in strip %s%d mm  watched floor blank %2.0f%%  depth valid %2.0f%%  "
                        "(%d of %d frames clear)  floor shift %+.0f%%\n",
                        reason == 0 ? "CLEAR  " : reason == 1 ? "BLOCKED" : reason == 2 ? "BLIND  " : reason == 7 ? "MOVED  " : "EMPTY  ",
                        nearest_mm == 0 ? "none " : "", nearest_mm, 100.0 * blank_share,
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

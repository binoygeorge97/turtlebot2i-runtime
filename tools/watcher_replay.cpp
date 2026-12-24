// watcher_replay: run the obstacle watcher's decision (perception::
// ClearanceWatcher, the same code the Astra watcher runs) over recorded depth
// frames, with each blind rule, and say what each would have decided. No
// camera, no robot.
//
//   watcher_replay [options] RECORDING ...
//
// A RECORDING is a folder written by the drive recorder (depth.u16 with
// meta.json, and frames.csv for what the watcher said at the time), or a
// 640x480 16-bit PGM snapshot from the watcher, which is shown --still times.
// Recordings are replayed one after the other through the same watcher, as
// if the camera had seen them in that order, so start with one that shows
// the empty floor: the watcher has to find the floor before it decides
// anything.
//
//   --fps N               frame rate of the recordings (10). The watcher's
//                         frame counts (one second of memory, checks twice a
//                         second, calibration) are scaled from 30 to this.
//   --camera-height M     the mounting, as for the watcher (0.34)
//   --camera-tilt-down D  (4.4)
//   --add-object W,H,D[,X[,FRAME]]
//                         in the LAST recording, from frame FRAME (30) on,
//                         blank the outline of a thing W wide and H tall
//                         standing on the floor D metres from the lens and X
//                         metres right of the centre line: what the camera
//                         returns for a thing too close to measure.
//   --still N             frames to show a PGM snapshot for (30)
//   --csv FILE            one row per frame with both rules' answers
//
// Half-size recordings (320x240, every second pixel) hold exactly the pixels
// the watcher looks at, so nothing is lost by replaying them.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "perception/depth_clearance.hpp"

namespace {

using namespace tb;
using perception::kDepthHeight;
using perception::kDepthWidth;

struct Recording {
    std::string name;
    std::vector<std::vector<std::uint16_t>> frames;  // each 640x480
    std::vector<int> live_clear;                     // per frame, or empty
};

std::string read_text(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

// The number after "key": that follows `after` in a JSON text.
int json_int(const std::string& text, const std::string& after, const std::string& key) {
    const std::size_t from = text.find(after);
    if (from == std::string::npos) return 0;
    const std::size_t at = text.find("\"" + key + "\":", from);
    if (at == std::string::npos) return 0;
    return std::atoi(text.c_str() + at + key.size() + 3);
}

std::vector<std::uint16_t> full_size(const std::uint16_t* data, int width, int height) {
    std::vector<std::uint16_t> frame(static_cast<std::size_t>(kDepthWidth) * kDepthHeight, 0);
    const int step = kDepthWidth / width;
    for (int v = 0; v < kDepthHeight; ++v) {
        for (int u = 0; u < kDepthWidth; ++u) {
            frame[static_cast<std::size_t>(v) * kDepthWidth + u] =
                data[static_cast<std::size_t>(v / step) * width + u / step];
        }
    }
    (void)height;
    return frame;
}

bool load_folder(const std::string& dir, Recording& rec) {
    const std::string meta = read_text(dir + "/meta.json");
    const int width = json_int(meta, "\"depth\"", "width");
    const int height = json_int(meta, "\"depth\"", "height");
    if (!((width == 640 && height == 480) || (width == 320 && height == 240))) {
        std::fprintf(stderr, "%s: meta.json does not name a 640x480 or 320x240 depth image\n",
                     dir.c_str());
        return false;
    }
    const std::string raw = read_text(dir + "/depth.u16");
    const std::size_t frame_bytes = static_cast<std::size_t>(width) * height * 2;
    const std::size_t count = raw.size() / frame_bytes;
    std::vector<std::uint16_t> one(static_cast<std::size_t>(width) * height);
    for (std::size_t i = 0; i < count; ++i) {
        std::memcpy(one.data(), raw.data() + i * frame_bytes, frame_bytes);  // little-endian
        rec.frames.push_back(full_size(one.data(), width, height));
    }
    // frames.csv: the column watcher_clear, for the rows that have a depth image.
    std::ifstream csv(dir + "/frames.csv");
    std::string line;
    if (std::getline(csv, line)) {
        std::vector<std::string> names;
        std::stringstream header(line);
        for (std::string cell; std::getline(header, cell, ',');) names.push_back(cell);
        const auto column = [&](const char* name) {
            return static_cast<int>(std::find(names.begin(), names.end(), name) - names.begin());
        };
        const int clear_at = column("watcher_clear");
        const int index_at = column("depth_index");
        rec.live_clear.assign(count, -1);
        while (std::getline(csv, line)) {
            std::vector<std::string> cells;
            std::stringstream row(line);
            for (std::string cell; std::getline(row, cell, ',');) cells.push_back(cell);
            if (clear_at >= static_cast<int>(cells.size()) ||
                index_at >= static_cast<int>(cells.size())) {
                continue;
            }
            const long index = std::atol(cells[index_at].c_str());
            if (index >= 0 && index < static_cast<long>(count)) {
                rec.live_clear[index] = std::atoi(cells[clear_at].c_str());
            }
        }
    }
    return count > 0;
}

bool load_pgm(const std::string& path, int still, Recording& rec) {
    const std::string raw = read_text(path);
    const char* header = "P5\n640 480\n65535\n";
    const std::size_t start = std::strlen(header);
    const std::size_t pixels = static_cast<std::size_t>(kDepthWidth) * kDepthHeight;
    if (raw.compare(0, start, header) != 0 || raw.size() < start + pixels * 2) {
        std::fprintf(stderr, "%s: not a 640x480 16-bit PGM\n", path.c_str());
        return false;
    }
    std::vector<std::uint16_t> frame(pixels);
    for (std::size_t i = 0; i < pixels; ++i) {  // big-endian
        frame[i] = static_cast<std::uint16_t>(
            (static_cast<std::uint8_t>(raw[start + 2 * i]) << 8) |
            static_cast<std::uint8_t>(raw[start + 2 * i + 1]));
    }
    rec.frames.assign(static_cast<std::size_t>(still), frame);
    return true;
}

struct Object {
    bool given = false;
    double width = 0, height = 0, distance = 0, right = 0;
    int from_frame = 30;
};

// Blank what a thing standing on the floor hides, from its top edge down to
// the bottom of the image.
void hide_behind(std::vector<std::uint16_t>& frame, const Object& o, double camera_height,
                 double tilt_down_rad) {
    const double up = camera_height - o.height;  // the lens above the thing's top
    const double depth = o.distance * std::cos(tilt_down_rad) + up * std::sin(tilt_down_rad);
    const double below = up * std::cos(tilt_down_rad) - o.distance * std::sin(tilt_down_rad);
    if (depth <= 0.0) return;
    const double f = perception::kDepthFocalPx;
    const int top = std::max(0, static_cast<int>(std::ceil((kDepthHeight / 2 - 0.5) + f * below / depth)));
    const int left = std::max(
        0, static_cast<int>(std::ceil((kDepthWidth / 2 - 0.5) + f * (o.right - o.width / 2) / depth)));
    const int right = std::min(
        kDepthWidth - 1,
        static_cast<int>(std::floor((kDepthWidth / 2 - 0.5) + f * (o.right + o.width / 2) / depth)));
    for (int v = top; v < kDepthHeight; ++v) {
        for (int u = left; u <= right; ++u) frame[static_cast<std::size_t>(v) * kDepthWidth + u] = 0;
    }
}

const char* reason_name(int reason) {
    switch (reason) {
        case perception::reason::kClear: return "clear";
        case perception::reason::kObstacleAhead: return "obstacle";
        case perception::reason::kFloorHidden: return "blind";
        case perception::reason::kImageEmpty: return "empty";
        case perception::reason::kCalibrating: return "finding-floor";
        case perception::reason::kCameraMoved: return "floor-lost";
        default: return "other";
    }
}

const char* event_name(perception::WatcherEvent e) {
    using E = perception::WatcherEvent;
    switch (e) {
        case E::FloorFound: return "floor found";
        case E::CannotStart: return "CANNOT START";
        case E::CameraMoved: return "floor lost (camera moved?)";
        case E::FloorFoundAgain: return "floor found again";
        case E::FloorBack: return "floor back";
        case E::StillNoFloor: return "still no floor";
        case E::None: break;
    }
    return "";
}

struct Tally {
    int frames = 0, clear = 0;
    int by_reason[8] = {};
    double worst_dark_while_clear = 0.0;
    double blank_min = 1.0, blank_max = 0.0;
    int agree_with_live = 0, live_frames = 0;
    int nearest_min = 0;
    int still_no_floor = 0;
};

}  // namespace

int main(int argc, char** argv) {
    int fps = 10;
    int still = 30;
    double camera_height = 0.34;
    double camera_tilt_down = 4.4;
    Object object;
    std::string csv_path;
    std::vector<std::string> paths;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--fps" && i + 1 < argc) fps = std::atoi(argv[++i]);
        else if (arg == "--still" && i + 1 < argc) still = std::atoi(argv[++i]);
        else if (arg == "--camera-height" && i + 1 < argc) camera_height = std::atof(argv[++i]);
        else if (arg == "--camera-tilt-down" && i + 1 < argc) camera_tilt_down = std::atof(argv[++i]);
        else if (arg == "--csv" && i + 1 < argc) csv_path = argv[++i];
        else if (arg == "--add-object" && i + 1 < argc) {
            double x = 0.0;
            int from = 30;
            const int got = std::sscanf(argv[++i], "%lf,%lf,%lf,%lf,%d", &object.width,
                                        &object.height, &object.distance, &x, &from);
            if (got < 3) {
                std::fprintf(stderr, "--add-object wants W,H,D[,X[,FRAME]] in metres\n");
                return 2;
            }
            object.given = true;
            object.right = got >= 4 ? x : 0.0;
            object.from_frame = got >= 5 ? from : 30;
        } else if (!arg.empty() && arg[0] == '-') {
            std::fprintf(stderr,
                         "usage: %s [--fps N] [--camera-height M] [--camera-tilt-down DEG] "
                         "[--add-object W,H,D[,X[,FRAME]]] [--still N] [--csv FILE] RECORDING ...\n",
                         argv[0]);
            return 2;
        } else {
            paths.push_back(arg);
        }
    }
    if (paths.empty() || fps < 1 || fps > 60 || still < 1) {
        std::fprintf(stderr, "give at least one recording; --fps 1 to 60\n");
        return 2;
    }

    perception::WatcherConfig config;
    config.limits = perception::FloorLimits::mounted(camera_height, camera_tilt_down);
    config.limits.frames = std::max(7, 20 * fps / 30);
    config.warmup_frames = 20 * fps / 30;
    config.check_every_frames = std::max(1, fps / 2);
    config.seen_window_frames = fps;
    perception::WatcherConfig dark_config = config;
    config.blind_rule = perception::BlindRule::FloorShare;
    dark_config.blind_rule = perception::BlindRule::DarkStretch;
    perception::ClearanceWatcher share_watcher(config);
    perception::ClearanceWatcher dark_watcher(dark_config);

    std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
    if (csv != nullptr) {
        std::fputs("recording,frame,live_clear,share_clear,share_reason,blank_share,nearest_mm,"
                   "dark_clear,dark_reason,dark_stretch,dark_columns,dark_range_m,valid_share\n",
                   csv);
    }

    for (std::size_t r = 0; r < paths.size(); ++r) {
        Recording rec;
        rec.name = paths[r];
        while (rec.name.size() > 1 && rec.name.back() == '/') rec.name.pop_back();
        const bool is_pgm = rec.name.size() > 4 && rec.name.substr(rec.name.size() - 4) == ".pgm";
        if (!(is_pgm ? load_pgm(rec.name, still, rec) : load_folder(rec.name, rec))) {
            std::fprintf(stderr, "%s: could not be read\n", rec.name.c_str());
            return 1;
        }
        const std::size_t slash = rec.name.find_last_of('/');
        const std::string label = slash == std::string::npos ? rec.name : rec.name.substr(slash + 1);
        const bool with_object = object.given && r + 1 == paths.size();

        Tally share, dark;
        int live_clear = 0, live_frames = 0;
        std::printf("%s: %zu frames%s\n", label.c_str(), rec.frames.size(),
                    with_object ? ", with an object added" : "");
        for (std::size_t i = 0; i < rec.frames.size(); ++i) {
            std::vector<std::uint16_t>& frame = rec.frames[i];
            if (with_object && static_cast<int>(i) >= object.from_frame && share_watcher.watching()) {
                const perception::Plane& floor = share_watcher.floor();
                hide_behind(frame, object, floor.camera_height_m(),
                            -floor.tilt_up_deg() * 3.14159265358979323846 / 180.0);
            }
            const perception::WatcherOutput a = share_watcher.add_frame(frame.data());
            const perception::WatcherOutput b = dark_watcher.add_frame(frame.data());
            const int live = i < rec.live_clear.size() ? rec.live_clear[i] : -1;
            if (live >= 0) {
                ++live_frames;
                live_clear += live;
            }
            for (int which = 0; which < 2; ++which) {
                const perception::WatcherOutput& out = which == 0 ? a : b;
                Tally& t = which == 0 ? share : dark;
                // "Still no floor" comes every calibration while the floor is lost: once is enough.
                const bool repeat = out.event == perception::WatcherEvent::StillNoFloor &&
                                    t.still_no_floor++ > 0;
                if (out.event != perception::WatcherEvent::None && !repeat) {
                    const perception::ClearanceWatcher& w = which == 0 ? share_watcher : dark_watcher;
                    std::printf("  frame %4zu  %-13s %s", i, which == 0 ? "[floor-share]" : "[dark-stretch]",
                                event_name(out.event));
                    if (out.event == perception::WatcherEvent::FloorFound ||
                        out.event == perception::WatcherEvent::FloorFoundAgain) {
                        std::printf(": camera %.3f m up, %.1f deg down, %zu pixels watched",
                                    w.floor().camera_height_m(), -w.floor().tilt_up_deg(),
                                    w.watched_pixels());
                    } else if (out.event == perception::WatcherEvent::CannotStart ||
                               out.event == perception::WatcherEvent::StillNoFloor) {
                        std::printf(": %s", w.problem().c_str());
                    }
                    std::printf("\n");
                }
                if (out.reason == perception::reason::kCalibrating) continue;
                ++t.frames;
                t.clear += out.clear ? 1 : 0;
                ++t.by_reason[std::clamp(out.reason, 0, 7)];
                t.blank_min = std::min(t.blank_min, out.blank_share);
                t.blank_max = std::max(t.blank_max, out.blank_share);
                if (out.clear) t.worst_dark_while_clear = std::max(t.worst_dark_while_clear, out.dark_stretch);
                if (out.seen.nearest_mm != 0 &&
                    (t.nearest_min == 0 || out.seen.nearest_mm < t.nearest_min)) {
                    t.nearest_min = out.seen.nearest_mm;
                }
                if (live >= 0) {
                    ++t.live_frames;
                    t.agree_with_live += (out.clear ? 1 : 0) == live ? 1 : 0;
                }
            }
            if (csv != nullptr) {
                std::fprintf(csv, "%s,%zu,%d,%d,%s,%.3f,%d,%d,%s,%.3f,%d,%.1f,%.3f\n", label.c_str(), i,
                             live, a.clear ? 1 : 0, reason_name(a.reason), a.blank_share,
                             a.seen.nearest_mm, b.clear ? 1 : 0, reason_name(b.reason),
                             b.dark_stretch, b.dark_columns, b.dark_range_m,
                             static_cast<double>(b.seen.valid) / std::max(b.seen.total, 1));
            }
        }
        if (live_frames > 0) {
            std::printf("  on the robot at the time:  clear %3d of %3d frames\n", live_clear, live_frames);
        }
        for (int which = 0; which < 2; ++which) {
            const Tally& t = which == 0 ? share : dark;
            std::printf("  %-26s clear %3d of %3d frames", which == 0 ? "floor-share rule (current):" : "dark-stretch rule (new):",
                        t.clear, t.frames);
            if (t.frames == 0) {
                std::printf(" (no floor yet)\n");
                continue;
            }
            std::printf("; not clear:");
            bool any = false;
            for (int reason = 1; reason < 8; ++reason) {
                if (t.by_reason[reason] > 0) {
                    std::printf(" %s %d", reason_name(reason), t.by_reason[reason]);
                    any = true;
                }
            }
            if (!any) std::printf(" never");
            if (which == 0) {
                std::printf("; watched floor blank %.0f to %.0f%%", 100 * t.blank_min, 100 * t.blank_max);
                if (t.live_frames > 0) {
                    std::printf("; same answer as the robot in %d of %d", t.agree_with_live, t.live_frames);
                }
            } else {
                std::printf("; widest dark stretch while clear %.0f%% of the limit",
                            100 * t.worst_dark_while_clear);
            }
            if (t.nearest_min != 0) std::printf("; nearest thing %d mm", t.nearest_min);
            if (t.still_no_floor > 1) {
                std::printf("; looked for the floor again %d times without finding it", t.still_no_floor);
            }
            std::printf("\n");
        }
    }
    if (csv != nullptr) std::fclose(csv);
    return 0;
}

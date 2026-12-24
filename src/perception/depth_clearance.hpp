// depth_clearance.hpp
//
// What a forward-looking depth image says about the room in front of the
// robot. Pure arithmetic on a 640x480 depth frame in millimetres: no camera
// SDK, no I/O, so it is tested with drawn scenes (tests/test_clearance.cpp).
// The program that owns the camera (extras/astra_drive/astra_guard.cpp for
// the Astra) calls it for every frame.
//
//   fit_floor()       finds the floor plane in a frame, and from it the
//                     camera's height and tilt.
//   floor_problem()   says why a fitted plane cannot be the floor seen from
//                     where the camera is mounted (nullptr = it can be).
//   analyse_frame()   for one frame, given that plane:
//                       * the nearest thing in the strip the robot would
//                         drive through (its own width, floor up to its
//                         height);
//                       * how much room there is on each side of that strip.
//   ClearanceWatcher  the whole decision, frame by frame: find the floor at
//                     start-up, then clear / not clear with a reason, notice
//                     when the camera or the scene it was calibrated on has
//                     changed, and find the floor again by itself.
//
// Why the floor fit is checked. On the robot on 2026-12-24, propped up with a
// bag in view, the fit settled on a surface 5.6 cm "below" the camera and the
// watcher started with that as its floor. Everything else is measured from
// the floor plane, so a wrong one makes the obstacle stop meaningless. When
// the bag was taken away the watcher reported MOVED and stayed there until
// it was restarted. Now a fit must look like the floor seen from the
// camera's mounting (FloorLimits), most of the lower image must agree with
// it, and after MOVED the watcher keeps looking for such a floor and carries
// on by itself when it has one. Until then it says not clear.
//
// The side reading was added after the first floor drive (2026-12-24), where
// the watcher only knew about the 50 cm strip straight ahead and the sides
// had to be measured by hand from a saved picture before every step.
//
// What the sides can and cannot see: the Astra's depth image is about 58
// degrees wide and blind nearer than 0.6 m. A point 30 cm to the side is in
// view from about 0.55 m ahead, one 50 cm to the side from about 0.9 m.
// Nothing directly beside the robot is ever in view.
//
// Camera coordinates: x to the robot's right, y up, z forward, metres. The
// image is not mirrored, so the left of the image is the robot's left.
//
// Header-only and plain C++17 on purpose, so the watcher can build against
// it with nothing but an include path.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace tb::perception {

inline constexpr int kDepthWidth = 640;
inline constexpr int kDepthHeight = 480;
inline constexpr int kDepthStep = 2;            // every 2nd pixel each way is looked at
inline constexpr double kDepthFocalPx = 570.3;  // Astra depth at 640x480
inline constexpr double kFloorBandM = 0.05;     // within this of the floor counts as floor
inline constexpr double kBinM = 0.05;           // distances ahead are binned this finely
inline constexpr double kSideBinM = 0.025;      // ... and distances to the side this finely
inline constexpr int kAheadBins = 80;           // out to 4 m
inline constexpr int kMinCluster = 12;          // pixels in one bin before it counts

// Pixel -> camera coordinates, for a depth of z metres.
inline double pixel_x(int u, double z) noexcept {
    return (u - (kDepthWidth / 2 - 0.5)) * z / kDepthFocalPx;
}
inline double pixel_y(int v, double z) noexcept {
    return ((kDepthHeight / 2 - 0.5) - v) * z / kDepthFocalPx;
}

// The floor: y = a z + b x + c in camera coordinates.
struct Plane {
    double a = 0, b = 0, c = 0;
    double norm() const noexcept { return std::sqrt(1.0 + a * a + b * b); }
    // Height of a point above the floor (negative = below).
    double height_of(double x, double y, double z) const noexcept {
        return (y - (a * z + b * x + c)) / norm();
    }
    double camera_height_m() const noexcept { return -c / norm(); }
    double tilt_up_deg() const noexcept { return std::atan(-a) * 180.0 / 3.14159265358979323846; }
    double roll_deg() const noexcept { return std::atan(b) * 180.0 / 3.14159265358979323846; }
};

// Least-squares floor fit on the lower part of one depth frame. False if
// there is too little floor in view.
// `points_seen`, if given, gets the number of points the fit started from, so
// the caller can tell how much of the lower image the plane explains.
// The first image row of the floor fit: the row where the floor lies about
// 1 m ahead for a camera mounted at this height and tilt, so the fit looks
// at near floor whatever the tilt. Never fewer than the lowest 110 rows,
// which is exactly what the mounting of 0.34 m and 6.5 degrees gives.
inline int floor_fit_first_row(double camera_height_m, double tilt_down_deg) noexcept {
    constexpr double kFitRangeM = 1.0;
    const double tilt = tilt_down_deg * 3.14159265358979323846 / 180.0;
    // A floor point at depth z is seen at image row v, where
    // camera height = z * ((v - cy) / f * cos(tilt) + sin(tilt)).
    const double ry = (camera_height_m / kFitRangeM - std::sin(tilt)) / std::cos(tilt);
    const int row = static_cast<int>(std::lround((kDepthHeight / 2 - 0.5) + ry * kDepthFocalPx));
    return std::clamp(row - row % kDepthStep, 0, kDepthHeight - 110);
}

inline bool fit_floor(const std::uint16_t* depth, Plane& out, int& points_used,
                      double& residual_m, int* points_seen = nullptr,
                      int first_row = kDepthHeight - 110) {
    struct P {
        double x, y, z;
    };
    std::vector<P> pts;
    for (int v = first_row; v < kDepthHeight; v += kDepthStep) {
        for (int u = 0; u < kDepthWidth; u += kDepthStep) {
            const std::uint16_t mm = depth[v * kDepthWidth + u];
            if (mm == 0 || mm > 2500) continue;
            const double z = mm / 1000.0;
            pts.push_back({pixel_x(u, z), pixel_y(v, z), z});
        }
    }
    if (points_seen != nullptr) *points_seen = static_cast<int>(pts.size());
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
            for (int k = i + 1; k < 3; ++k) {
                if (std::abs(s[k][i]) > std::abs(s[best][i])) best = k;
            }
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
            for (const P& q : pts) {
                if (std::abs(p.height_of(q.x, q.y, q.z)) < 0.03) keep.push_back(q);
            }
            pts.swap(keep);
        }
    }
    std::vector<double> res;
    res.reserve(pts.size());
    for (const P& q : pts) res.push_back(std::abs(p.height_of(q.x, q.y, q.z)));
    std::sort(res.begin(), res.end());
    out = p;
    points_used = static_cast<int>(pts.size());
    residual_m = res[res.size() / 2];
    return true;
}

// Where to look.
struct ClearanceZones {
    double half_width_m = 0.25;   // half the strip the robot drives through
    double max_height_m = 0.60;   // things above this pass over the robot
    // Beside the strip, each side is watched out to side_width_m from the
    // centreline, for things up to side_range_m ahead.
    double side_width_m = 0.75;
    double side_range_m = 1.20;
};

struct FrameClearance {
    int total = 0;       // pixels looked at
    int valid = 0;       // ... that had a depth reading
    int nearest_mm = 0;  // nearest thing in the strip ahead, 0 = none
    // Sideways distance from the centreline to the nearest thing beside the
    // strip, 0 = nothing in the watched band on that side.
    int left_mm = 0;
    int right_mm = 0;
};

inline FrameClearance analyse_frame(const std::uint16_t* depth, const Plane& floor,
                                    const ClearanceZones& zones) {
    constexpr int kMaxSideBins = 64;
    const int side_bins = std::clamp(
        static_cast<int>(std::ceil((zones.side_width_m - zones.half_width_m) / kSideBinM)), 0,
        kMaxSideBins);
    int ahead[kAheadBins] = {};
    int left[kMaxSideBins] = {};
    int right[kMaxSideBins] = {};

    FrameClearance out;
    for (int v = 0; v < kDepthHeight; v += kDepthStep) {
        for (int u = 0; u < kDepthWidth; u += kDepthStep) {
            ++out.total;
            const std::uint16_t mm = depth[v * kDepthWidth + u];
            if (mm == 0) continue;
            ++out.valid;
            const double z = mm / 1000.0;
            const double x = pixel_x(u, z);
            const double beside = std::abs(x) - zones.half_width_m;  // > 0: outside the strip
            if (beside > 0.0 && (z > zones.side_range_m || side_bins == 0)) continue;
            const double h = floor.height_of(x, pixel_y(v, z), z);
            if (h <= kFloorBandM || h >= zones.max_height_m) continue;
            if (beside <= 0.0) {
                const int bin = static_cast<int>(z / kBinM);
                if (bin < kAheadBins) ++ahead[bin];
            } else {
                const int bin = static_cast<int>(beside / kSideBinM);
                if (bin < side_bins) ++(x < 0.0 ? left : right)[bin];
            }
        }
    }
    for (int k = 0; k < kAheadBins; ++k) {
        if (ahead[k] >= kMinCluster) {
            out.nearest_mm = static_cast<int>(k * kBinM * 1000.0);
            break;
        }
    }
    // The near edge of the first occupied bin: never further than the truth.
    auto nearest_side = [&](const int* bins) {
        for (int k = 0; k < side_bins; ++k) {
            if (bins[k] >= kMinCluster) {
                return static_cast<int>(std::lround((zones.half_width_m + k * kSideBinM) * 1000.0));
            }
        }
        return 0;
    };
    out.left_mm = nearest_side(left);
    out.right_mm = nearest_side(right);
    return out;
}

// ---- Is that plane the floor? -----------------------------------------------

// What the floor must look like from where the camera sits on the robot.
//
// The camera is fixed to the robot, so with the wheels on the floor the floor
// is always in the same place in the camera's view. Measured on 2026-12-24:
// 0.33 m (tape) to 0.34 m (fit) high, tilted 6.5 degrees down. The defaults
// are that mounting with a small margin, on purpose: from depth alone, "the
// camera was moved" and "the ground ahead is at another level" look the
// same. Only a surface where the floor has to be is taken for the floor, so
// a platform or a drop of more than 5 cm can never be adopted as the new
// floor after a change of view. (5 cm is also the floor band: anything lower
// than that is not an obstacle to begin with.) The margin is a little wider
// than what sets off the camera-moved check (about 4 cm or 3 degrees), so a
// small knock is noticed and then taken up by a new fit.
//
// If the camera is re-mounted or re-tilted, these numbers must follow
// (astra_guard --camera-height / --camera-tilt-down). propped() is for the
// robot standing on a prop with its wheels in the air, where it cannot drive
// into anything and the floor is further away by the height of the prop.
struct FloorLimits {
    double height_min_m = 0.29;   // 0.34 m +- 5 cm
    double height_max_m = 0.39;
    double tilt_down_min_deg = 2.5;   // 6.5 degrees +- 4
    double tilt_down_max_deg = 10.5;
    double roll_max_deg = 5.0;
    double residual_max_m = 0.02;
    // Share of the lower image's points that must lie on the plane. A bag or
    // a box filling the view leaves a plane that few points agree with.
    double min_inlier_share = 0.5;
    // Over the frames of one calibration the camera height may differ by this.
    double height_spread_max_m = 0.05;
    int frames = 20;        // frames per calibration
    int min_patch = 150;    // watched floor pixels needed in the strip
    // The mounting itself. It decides which image rows the floor is fitted
    // from (floor_fit_first_row).
    double nominal_height_m = 0.34;
    double nominal_tilt_down_deg = 6.5;

    // The mounting given by its height and tilt, each with a margin.
    static FloorLimits mounted(double height_m, double tilt_down_deg, double height_margin_m = 0.05,
                               double tilt_margin_deg = 4.0) noexcept {
        FloorLimits l;
        l.height_min_m = height_m - height_margin_m;
        l.height_max_m = height_m + height_margin_m;
        l.tilt_down_min_deg = tilt_down_deg - tilt_margin_deg;
        l.tilt_down_max_deg = tilt_down_deg + tilt_margin_deg;
        l.nominal_height_m = height_m;
        l.nominal_tilt_down_deg = tilt_down_deg;
        return l;
    }
    // Wheels in the air on a prop up to about 25 cm high, which may also
    // lean the robot: for the mounting of 0.34 m and 6.5 degrees, 0.25 to
    // 0.60 m and 2 to 20 degrees.
    static FloorLimits propped(double height_m = 0.34, double tilt_down_deg = 6.5) noexcept {
        FloorLimits l;
        l.height_min_m = height_m - 0.09;
        l.height_max_m = height_m + 0.26;
        l.tilt_down_min_deg = tilt_down_deg - 4.5;
        l.tilt_down_max_deg = tilt_down_deg + 13.5;
        l.nominal_height_m = height_m;
        l.nominal_tilt_down_deg = tilt_down_deg;
        return l;
    }
};

// nullptr if the plane can be the floor; otherwise what is wrong with it.
inline const char* floor_problem(const Plane& p, const FloorLimits& limits) noexcept {
    const double height = p.camera_height_m();
    const double tilt_down = -p.tilt_up_deg();
    if (height < limits.height_min_m) return "the surface found is nearer to the camera than the floor can be";
    if (height > limits.height_max_m) return "the surface found is further from the camera than the floor can be";
    if (tilt_down < limits.tilt_down_min_deg) return "the surface found is tilted less than the floor can be";
    if (tilt_down > limits.tilt_down_max_deg) return "the surface found is tilted more than the floor can be";
    if (std::abs(p.roll_deg()) > limits.roll_max_deg) return "the surface found is tilted sideways";
    return nullptr;
}

// ---- The watcher's decision, frame by frame ----------------------------------

// How the watcher decides that it cannot see the floor in front of the robot.
//
// FloorShare is the first rule: blind when more than half of the floor pixels
// that had a reading at calibration have none in this frame. On the lab's
// carpet (2026-12-24) that stops the robot with nothing there: the dark parts
// of the carpet return no depth, 45 to 85% of the floor ahead is without a
// reading, which parts changes from second to second and from place to
// place, and a third of it never reads at all.
//
// DarkStretch asks instead for what a thing too close to measure does and
// the carpet, in those recordings, never did: it stands on the floor, so it
// blanks the image from the bottom edge upwards, across its whole width,
// without a single reading, for as long as it is there. The carpet's holes
// are ragged: within a second some pixel of nearly every column reads.
// Measured on 13 recordings of that carpet (two drives, still views with
// and without things in front), at 10 frames a second: the widest stretch of
// columns with no reading for a second, from the bottom edge up to where the
// floor is 0.8 / 0.85 / 0.9 / 1.0 / 1.1 / 1.2 / 1.3 m ahead, was
// 128 / 115 / 99 / 80 / 56 / 35 / 10 columns of 320 with nothing in front.
// The limits are 200 / 180 / 150 / 120 / 90 / 60 / 30. At 30 cm from the
// lens one column is about 1 mm, so that is a thing 3 cm wide if it is tall
// enough to hide the floor out to 1.3 m (26 cm tall at 30 cm), 13 cm wide if
// it hides the floor out to 1.0 m (24 cm tall), or 20 cm wide if it only
// hides the floor out to 0.85 m (22 cm tall).
//
// What neither rule sees: a thing nearer than about 0.4 m and lower than
// about 20 cm is below the image altogether.
enum class BlindRule { FloorShare, DarkStretch };

struct DarkStretchTier {
    double floor_range_m;  // the stretch is dark from the bottom edge up to the floor this far ahead
    int columns;           // and at least this many columns wide (of kDepthWidth / kDepthStep)
};

struct WatcherConfig {
    ClearanceZones zones;
    FloorLimits limits;
    double stop_distance_m = 0.80;
    int warmup_frames = 20;          // frames skipped while the camera settles
    // The camera has moved when, on two checks in a row, the watched floor
    // reads this much nearer or farther than at calibration (median, as a
    // share) ...
    double moved_shift = 0.12;
    // ... and hardly any of it still reads as it did. A camera that moved
    // shifts every floor pixel; a box or a wall in the strip shifts only the
    // pixels it covers and leaves the rest where they were, and that is an
    // obstacle, not a move.
    double unchanged_band = 0.06;        // "reads as it did": within this share
    double unchanged_share_max = 0.25;   // moved only if fewer than this are unchanged
    int check_every_frames = 15;     // twice a second at 30 Hz
    // That check needs this share of the watched floor pixels to have a
    // reading. On a floor that returns little (dark carpet) there are few.
    double moved_min_seen_share = 0.15;

    // ---- When is the view blocked close up (reason 2), or empty (reason 3)? ----
    BlindRule blind_rule = BlindRule::FloorShare;
    // FloorShare: this share of the watched floor pixels without a reading.
    double blank_share_max = 0.5;
    // The image is empty when less than this share of it has a reading.
    double empty_valid_share = 0.10;             // with FloorShare
    double dark_stretch_empty_valid_share = 0.40;  // with DarkStretch
    // DarkStretch: a pixel is dark when it has had no reading for this many
    // frames (one second at 30 Hz) ...
    int seen_window_frames = 30;
    // ... and the view is blocked when, somewhere along the image's lower
    // edge, this many adjacent columns (of the 320 looked at) are dark all
    // the way up from the bottom edge to where the floor is this far ahead.
    // The taller the dark stretch, the narrower it may be. A stretch that
    // touches the left or right edge of the image counts double, because
    // what causes it may reach beyond the view.
    std::array<DarkStretchTier, 7> dark_tiers = {
        {{0.8, 200}, {0.85, 180}, {0.9, 150}, {1.0, 120}, {1.1, 90}, {1.2, 60}, {1.3, 30}}};
};

// Reason codes, as sent in ClearanceMessage::reason. 0 = clear.
namespace reason {
inline constexpr int kClear = 0;
inline constexpr int kObstacleAhead = 1;
inline constexpr int kFloorHidden = 2;
inline constexpr int kImageEmpty = 3;
inline constexpr int kCalibrating = 5;
inline constexpr int kCameraMoved = 7;
}  // namespace reason

enum class WatcherEvent {
    None,
    FloorFound,       // start-up calibration succeeded: watching begins
    CannotStart,      // start-up calibration failed: see problem(); nothing more will happen
    CameraMoved,      // the watched floor no longer reads as it did: not clear from now on
    FloorFoundAgain,  // a new floor was found after CameraMoved: watching resumes
    FloorBack,        // the watched floor reads as before again: watching resumes
    StillNoFloor,     // an attempt to find the floor again failed: see problem()
};

struct WatcherOutput {
    bool clear = false;
    int reason = reason::kCalibrating;
    FrameClearance seen;        // valid once calibrated
    double blank_share = 0.0;   // share of the watched floor pixels with no reading
    double floor_shift = 0.0;   // watched floor now / at calibration, minus 1
    // DarkStretch: the widest dark stretch as a share of what blocks the view
    // (1.0 or more = blocked), its width in columns and how far ahead the
    // floor is that it reaches up to.
    double dark_stretch = 0.0;
    int dark_columns = 0;
    double dark_range_m = 0.0;
    WatcherEvent event = WatcherEvent::None;
};

class ClearanceWatcher {
    // The pixels looked at: every kDepthStep-th each way.
    static constexpr int kCols = kDepthWidth / kDepthStep;
    static constexpr int kRows = kDepthHeight / kDepthStep;

public:
    explicit ClearanceWatcher(WatcherConfig config = {})
        : config_(config),
          age_(static_cast<std::size_t>(kCols) * kRows, 255),
          dark_top_(kCols, 0),
          hits_(static_cast<std::size_t>(kCols) * kRows, 0),
          mm_sum_(static_cast<std::size_t>(kCols) * kRows, 0.0) {
        tier_row_.fill(-1);
    }

    // Feed every depth frame (640x480, millimetres, 0 = no reading).
    WatcherOutput add_frame(const std::uint16_t* depth) {
        WatcherOutput out;
        ++frames_;
        note_readings(depth);
        if (state_ == State::Failed) return out;

        if (state_ == State::Starting) {
            if (frames_ <= config_.warmup_frames) return out;
            switch (calibrate(depth)) {
                case Calibration::NeedMore:
                    break;
                case Calibration::Done:
                    state_ = State::Watching;
                    out.event = WatcherEvent::FloorFound;
                    break;
                case Calibration::Failed:
                    state_ = State::Failed;
                    out.event = WatcherEvent::CannotStart;
                    break;
            }
            return out;
        }

        out.seen = analyse_frame(depth, floor_, config_.zones);
        int blank = 0;
        for (int index : patch_) {
            if (depth[index] == 0) ++blank;
        }
        out.blank_share = static_cast<double>(blank) / static_cast<double>(patch_.size());

        // ---- Twice a second: does the watched floor still read as it did? ----
        if (frames_ % config_.check_every_frames == 0) {
            ratios_.clear();
            for (std::size_t k = 0; k < patch_.size(); ++k) {
                const std::uint16_t mm = depth[patch_[k]];
                if (mm != 0) ratios_.push_back(mm / patch_mm_[k]);
            }
            if (static_cast<double>(ratios_.size()) >=
                config_.moved_min_seen_share * static_cast<double>(patch_.size())) {
                std::size_t unchanged = 0;
                for (double r : ratios_) {
                    if (std::abs(r - 1.0) <= config_.unchanged_band) ++unchanged;
                }
                std::nth_element(ratios_.begin(), ratios_.begin() + ratios_.size() / 2,
                                 ratios_.end());
                floor_shift_ = ratios_[ratios_.size() / 2] - 1.0;
                const bool differs =
                    std::abs(floor_shift_) > config_.moved_shift &&
                    static_cast<double>(unchanged) <
                        config_.unchanged_share_max * static_cast<double>(ratios_.size());
                moved_checks_ = differs ? std::min(moved_checks_ + 1, 2)
                                        : std::max(moved_checks_ - 1, 0);
                if (moved_checks_ == 2 && state_ == State::Watching) {
                    state_ = State::Moved;
                    begin_calibration();
                    out.event = WatcherEvent::CameraMoved;
                } else if (moved_checks_ == 0 && state_ == State::Moved) {
                    state_ = State::Watching;
                    out.event = WatcherEvent::FloorBack;
                }
            }
            // Too little floor in sight: the checks below cover that.
        }
        out.floor_shift = floor_shift_;

        // ---- After a move: look for the floor again, on every frame ----
        if (state_ == State::Moved && out.event == WatcherEvent::None) {
            switch (calibrate(depth)) {
                case Calibration::NeedMore:
                    break;
                case Calibration::Done:
                    state_ = State::Watching;
                    moved_checks_ = 0;
                    floor_shift_ = 0.0;
                    out.floor_shift = 0.0;
                    out.event = WatcherEvent::FloorFoundAgain;
                    break;
                case Calibration::Failed:
                    begin_calibration();
                    out.event = WatcherEvent::StillNoFloor;
                    break;
            }
            if (state_ == State::Watching) {
                // Judge this frame against the new floor from the next frame on.
                out.reason = reason::kCameraMoved;
                return out;
            }
        }

        const bool dark_rule = config_.blind_rule == BlindRule::DarkStretch && have_tiers_;
        if (dark_rule) measure_dark_stretch(out);
        const double empty_share =
            dark_rule ? config_.dark_stretch_empty_valid_share : config_.empty_valid_share;
        const bool blind =
            dark_rule ? out.dark_stretch >= 1.0 : out.blank_share > config_.blank_share_max;
        if (out.seen.valid < empty_share * out.seen.total) {
            out.reason = reason::kImageEmpty;
        } else if (out.seen.nearest_mm != 0 &&
                   out.seen.nearest_mm < config_.stop_distance_m * 1000.0) {
            out.reason = reason::kObstacleAhead;
        } else if (blind) {
            out.reason = reason::kFloorHidden;
        } else if (state_ == State::Moved) {
            out.reason = reason::kCameraMoved;
        } else {
            out.reason = reason::kClear;
        }
        out.clear = out.reason == reason::kClear;
        return out;
    }

    bool watching() const noexcept { return state_ == State::Watching; }
    bool failed() const noexcept { return state_ == State::Failed; }
    bool camera_moved() const noexcept { return state_ == State::Moved; }
    const Plane& floor() const noexcept { return floor_; }
    std::size_t watched_pixels() const noexcept { return patch_.size(); }
    // Why the last calibration failed, as a sentence.
    const std::string& problem() const noexcept { return problem_; }
    // The last surface a calibration looked at, accepted or not, so a
    // refusal can say what it measured.
    const Plane& last_fit() const noexcept { return last_fit_; }
    bool have_last_fit() const noexcept { return have_last_fit_; }
    const FloorLimits& limits() const noexcept { return config_.limits; }

private:
    enum class State { Starting, Watching, Moved, Failed };
    enum class Calibration { NeedMore, Done, Failed };

    // For every pixel looked at: how many frames since it last had a reading.
    void note_readings(const std::uint16_t* depth) {
        std::size_t cell = 0;
        for (int v = 0; v < kDepthHeight; v += kDepthStep) {
            const std::uint16_t* row = depth + static_cast<std::size_t>(v) * kDepthWidth;
            for (int u = 0; u < kDepthWidth; u += kDepthStep, ++cell) {
                if (row[u] != 0) {
                    age_[cell] = 0;
                } else if (age_[cell] != 255) {
                    ++age_[cell];
                }
            }
        }
    }

    // The image rows at which the floor is each tier's distance ahead, from
    // the floor in use. A tier whose row leaves fewer than 8 rows below it
    // (a camera pointing too high to see that floor) is left out; with no
    // tier left the FloorShare rule is used.
    void place_tiers() {
        have_tiers_ = false;
        for (std::size_t k = 0; k < config_.dark_tiers.size(); ++k) {
            const double range = config_.dark_tiers[k].floor_range_m;
            // On the centre line the floor is at height a z + c, seen at image
            // row cy - f (a + c / z).
            const double v = (kDepthHeight / 2 - 0.5) - kDepthFocalPx * (floor_.a + floor_.c / range);
            const int row = static_cast<int>(std::ceil(v / kDepthStep));
            tier_row_[k] = (range > 0.0 && row >= 0 && row <= kRows - 8) ? row : -1;
            have_tiers_ = have_tiers_ || tier_row_[k] >= 0;
        }
    }

    void measure_dark_stretch(WatcherOutput& out) {
        const int window = std::clamp(config_.seen_window_frames, 1, 255);
        // Per column: the top row of the dark run that starts at the bottom edge.
        for (int c = 0; c < kCols; ++c) {
            int r = kRows;
            while (r > 0 && age_[static_cast<std::size_t>(r - 1) * kCols + c] >= window) --r;
            dark_top_[c] = r;
        }
        for (std::size_t k = 0; k < config_.dark_tiers.size(); ++k) {
            if (tier_row_[k] < 0 || config_.dark_tiers[k].columns <= 0) continue;
            int widest = 0;
            for (int c = 0; c < kCols;) {
                if (dark_top_[c] > tier_row_[k]) {
                    ++c;
                    continue;
                }
                const int first = c;
                while (c < kCols && dark_top_[c] <= tier_row_[k]) ++c;
                const bool at_edge = first == 0 || c == kCols;
                widest = std::max(widest, (c - first) * (at_edge ? 2 : 1));
            }
            const double share =
                static_cast<double>(widest) / static_cast<double>(config_.dark_tiers[k].columns);
            if (share > out.dark_stretch) {
                out.dark_stretch = share;
                out.dark_columns = widest;
                out.dark_range_m = config_.dark_tiers[k].floor_range_m;
            }
        }
    }

    void begin_calibration() {
        cal_frames_ = 0;
        cal_fits_ = 0;
        cal_sum_ = Plane{};
        cal_height_min_ = 1e9;
        cal_height_max_ = -1e9;
        cal_reject_ = nullptr;
        have_last_fit_ = false;
        std::fill(hits_.begin(), hits_.end(), std::uint16_t{0});
        std::fill(mm_sum_.begin(), mm_sum_.end(), 0.0);
    }

    // One frame of a calibration. On Done, floor_ and the watched pixels are
    // replaced; on anything else they are left as they were.
    Calibration calibrate(const std::uint16_t* depth) {
        const FloorLimits& limits = config_.limits;
        if (cal_frames_ == 0) begin_calibration();
        ++cal_frames_;

        Plane p;
        int used = 0;
        int seen = 0;
        double residual = 0.0;
        const int first_row =
            floor_fit_first_row(limits.nominal_height_m, limits.nominal_tilt_down_deg);
        if (!fit_floor(depth, p, used, residual, &seen, first_row)) {
            cal_reject_ = "too little of the lower image has a depth reading";
        } else if (residual >= limits.residual_max_m) {
            cal_reject_ = "the lower image is not flat";
        } else if (used < limits.min_inlier_share * seen) {
            cal_reject_ = "most of the lower image is not floor (something is in the way)";
        } else if (const char* why = floor_problem(p, limits)) {
            cal_reject_ = why;
            last_fit_ = p;
            have_last_fit_ = true;
        } else {
            cal_sum_.a += p.a;
            cal_sum_.b += p.b;
            cal_sum_.c += p.c;
            ++cal_fits_;
            cal_height_min_ = std::min(cal_height_min_, p.camera_height_m());
            cal_height_max_ = std::max(cal_height_max_, p.camera_height_m());
            for (int v = 0; v < kDepthHeight; v += kDepthStep) {
                for (int u = 0; u < kDepthWidth; u += kDepthStep) {
                    const std::uint16_t mm = depth[v * kDepthWidth + u];
                    if (mm == 0) continue;
                    const double z = mm / 1000.0;
                    const double x = pixel_x(u, z);
                    if (std::abs(x) <= config_.zones.half_width_m && z <= 2.5 &&
                        std::abs(p.height_of(x, pixel_y(v, z), z)) <= kFloorBandM) {
                        const std::size_t cell =
                            (v / kDepthStep) * (kDepthWidth / kDepthStep) + u / kDepthStep;
                        ++hits_[cell];
                        mm_sum_[cell] += mm;
                    }
                }
            }
        }
        if (cal_frames_ < limits.frames) return Calibration::NeedMore;

        // ---- All frames in: is there a floor? ----
        const int frames = cal_frames_;
        cal_frames_ = 0;  // the next call starts a new calibration
        char text[320];
        if (cal_fits_ < frames / 2) {
            std::snprintf(text, sizeof(text),
                          "no floor found in the depth image (%d usable frames of %d): %s", cal_fits_,
                          frames, cal_reject_ != nullptr ? cal_reject_ : "no reason recorded");
            problem_ = text;
            return Calibration::Failed;
        }
        if (cal_height_max_ - cal_height_min_ > limits.height_spread_max_m) {
            std::snprintf(text, sizeof(text),
                          "the view was changing (camera height measured between %.3f and %.3f m); "
                          "keep the robot and the area in front of it still",
                          cal_height_min_, cal_height_max_);
            problem_ = text;
            return Calibration::Failed;
        }
        Plane mean;
        mean.a = cal_sum_.a / cal_fits_;
        mean.b = cal_sum_.b / cal_fits_;
        mean.c = cal_sum_.c / cal_fits_;
        if (const char* why = floor_problem(mean, limits)) {
            problem_ = why;
            return Calibration::Failed;
        }
        last_fit_ = mean;
        have_last_fit_ = true;
        std::vector<int> patch;
        std::vector<double> patch_mm;
        for (int v = 0; v < kDepthHeight; v += kDepthStep) {
            for (int u = 0; u < kDepthWidth; u += kDepthStep) {
                const std::size_t cell =
                    (v / kDepthStep) * (kDepthWidth / kDepthStep) + u / kDepthStep;
                if (hits_[cell] * 10 >= cal_fits_ * 6) {
                    patch.push_back(v * kDepthWidth + u);
                    patch_mm.push_back(mm_sum_[cell] / hits_[cell]);
                }
            }
        }
        if (static_cast<int>(patch.size()) < limits.min_patch) {
            std::snprintf(text, sizeof(text),
                          "too little floor is in view in the strip ahead (%zu pixels, need %d)",
                          patch.size(), limits.min_patch);
            problem_ = text;
            return Calibration::Failed;
        }
        floor_ = mean;
        place_tiers();
        patch_.swap(patch);
        patch_mm_.swap(patch_mm);
        problem_.clear();
        return Calibration::Done;
    }

    WatcherConfig config_;
    State state_ = State::Starting;
    long frames_ = 0;

    Plane floor_;
    std::vector<int> patch_;        // indices into the frame of the watched floor pixels
    std::vector<double> patch_mm_;  // their distance at calibration
    std::vector<double> ratios_;
    int moved_checks_ = 0;
    double floor_shift_ = 0.0;
    std::string problem_;
    Plane last_fit_;
    bool have_last_fit_ = false;

    // The calibration in progress.
    int cal_frames_ = 0;
    int cal_fits_ = 0;
    Plane cal_sum_;
    double cal_height_min_ = 1e9;
    double cal_height_max_ = -1e9;
    const char* cal_reject_ = nullptr;
    // DarkStretch.
    std::vector<std::uint8_t> age_;   // frames since each looked-at pixel last had a reading
    std::vector<int> dark_top_;
    std::array<int, 7> tier_row_{};
    bool have_tiers_ = false;

    std::vector<std::uint16_t> hits_;
    std::vector<double> mm_sum_;
};

}  // namespace tb::perception

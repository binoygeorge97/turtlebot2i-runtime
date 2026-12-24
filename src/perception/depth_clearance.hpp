// depth_clearance.hpp
//
// What a forward-looking depth image says about the room in front of the
// robot. Pure arithmetic on a 640x480 depth frame in millimetres: no camera
// SDK, no I/O, so it is tested with drawn scenes (tests/test_clearance.cpp).
// The program that owns the camera (extras/astra_drive/astra_guard.cpp for
// the Astra) calls it for every frame.
//
//   fit_floor()       finds the floor plane in a frame, and from it the
//                     camera's height and tilt. Done once, robot at rest.
//   analyse_frame()   for one frame, given that plane:
//                       * the nearest thing in the strip the robot would
//                         drive through (its own width, floor up to its
//                         height);
//                       * how much room there is on each side of that strip.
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
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace tb::perception {

inline constexpr int kDepthWidth = 640;
inline constexpr int kDepthHeight = 480;
inline constexpr int kDepthStep = 2;            // every 2nd pixel each way is looked at
inline constexpr double kDepthFocalPx = 570.3;  // Astra depth at 640x480
inline constexpr double kFloorBandM = 0.05;     // within this of the floor counts as floor
inline constexpr double kBinM = 0.05;           // distances are binned this finely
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
inline bool fit_floor(const std::uint16_t* depth, Plane& out, int& points_used,
                      double& residual_m) {
    struct P {
        double x, y, z;
    };
    std::vector<P> pts;
    for (int v = kDepthHeight - 110; v < kDepthHeight; v += kDepthStep) {
        for (int u = 0; u < kDepthWidth; u += kDepthStep) {
            const std::uint16_t mm = depth[v * kDepthWidth + u];
            if (mm == 0 || mm > 2500) continue;
            const double z = mm / 1000.0;
            pts.push_back({pixel_x(u, z), pixel_y(v, z), z});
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
        static_cast<int>(std::ceil((zones.side_width_m - zones.half_width_m) / kBinM)), 0,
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
                const int bin = static_cast<int>(beside / kBinM);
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
                return static_cast<int>(std::lround((zones.half_width_m + k * kBinM) * 1000.0));
            }
        }
        return 0;
    };
    out.left_mm = nearest_side(left);
    out.right_mm = nearest_side(right);
    return out;
}

}  // namespace tb::perception

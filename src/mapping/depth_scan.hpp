// depth_scan.hpp
//
// Turns one depth image into a flat "scan": for each direction the camera can
// see, how far away the nearest obstacle is and how far the floor is known to
// be clear. It is the depth camera standing in for a laser scanner.
//
//   depth image (640x480 mm)                scan (128 beams)
//   +----------------------+
//   |  wall      box       |       beam 0 ... beam 127, left to right:
//   |  wall     [box]      |  -->    hit_m   nearest obstacle on that bearing
//   |  floor floor floor   |         free_m  floor seen clear out to here
//   +----------------------+
//
// How a pixel is judged. The floor plane (measured by the watcher at
// start-up) gives every 3D point a height above the floor:
//
//   within 5 cm of the floor            -> floor: that spot is free
//   5 cm up to the robot's own height   -> obstacle: the robot would hit it
//   higher                              -> ignored (the robot fits under it)
//   below the floor                     -> ignored for now (stairs: later)
//
// A single noisy pixel must not become a wall, so points are counted in bins
// (beam x 5 cm of range) and a bin needs several points before it counts.
//
// Pure: no I/O, no clock, no allocation after construction.

#pragma once

#include <array>
#include <cstdint>

namespace tb::mapping {

// Where the camera is and how it looks at the world.
struct CameraGeometry {
    int width = 640;
    int height = 480;
    double focal_px = 570.3;
    // Floor plane in camera coordinates (x right, y up, z forward, metres):
    //   y = floor_a * z + floor_b * x + floor_c
    double floor_a = 0.0;
    double floor_b = 0.0;
    double floor_c = -0.30;
    // Camera lens position on the robot, from the centre between the wheels.
    double forward_m = 0.0;
    double left_m = 0.0;

    // The same thing in everyday terms.
    double height_m() const noexcept;       // lens above the floor
    double tilt_up_rad() const noexcept;    // + looks up
};

struct ScanConfig {
    double floor_band_m = 0.05;       // within this of the floor plane = floor
    double max_obstacle_height_m = 0.60;
    double max_range_m = 4.5;         // beyond this the Astra's depth is too coarse
    int pixel_step = 2;               // use every n-th pixel each way
    int min_obstacle_points = 4;      // per bin (and its neighbour) before it counts
    int min_floor_points = 2;
};

struct Scan {
    static constexpr int kBeams = 128;
    static constexpr double kFieldOfViewRad = 1.1170107;   // 64 degrees, a little wider than the lens

    // Bearing of beam i in the robot's frame, + is left. Beam 0 is leftmost.
    static double bearing_rad(int beam) noexcept {
        return kFieldOfViewRad * (0.5 - (beam + 0.5) / kBeams);
    }

    // All ranges are along the floor from the camera lens, in metres.
    std::array<float, kBeams> hit_m{};    // nearest obstacle, 0 = none seen
    std::array<float, kBeams> free_m{};   // clear out to here, 0 = nothing known
    double origin_forward_m = 0.0;        // lens position in the robot's frame
    double origin_left_m = 0.0;
    int obstacle_beams = 0;
    int free_beams = 0;
};

class DepthToScan {
public:
    explicit DepthToScan(ScanConfig config = {}) : config_(config) {}

    // `depth_mm` is row-major, width*height values, 0 = no reading.
    void convert(const std::uint16_t* depth_mm, const CameraGeometry& camera, Scan& out) noexcept;

private:
    static constexpr double kBinM = 0.05;
    static constexpr int kBins = 96;   // 4.8 m

    ScanConfig config_;
    std::array<std::uint16_t, Scan::kBeams * kBins> obstacle_{};
    std::array<std::uint16_t, Scan::kBeams * kBins> floor_{};
};

}  // namespace tb::mapping

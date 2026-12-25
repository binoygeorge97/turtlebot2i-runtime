#include "mapping/depth_scan.hpp"

#include <algorithm>
#include <cmath>

namespace tb::mapping {

namespace {

struct Vec3 {
    double x, y, z;
};
double dot(const Vec3& a, const Vec3& b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 scaled(const Vec3& a, double s) noexcept { return {a.x * s, a.y * s, a.z * s}; }
Vec3 minus(const Vec3& a, const Vec3& b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 unit(const Vec3& a) noexcept { return scaled(a, 1.0 / std::sqrt(dot(a, a))); }

}  // namespace

double CameraGeometry::height_m() const noexcept {
    return -floor_c / std::sqrt(1.0 + floor_a * floor_a + floor_b * floor_b);
}

double CameraGeometry::tilt_up_rad() const noexcept { return std::atan(-floor_a); }

void DepthToScan::convert(const std::uint16_t* depth_mm, const CameraGeometry& camera,
                          Scan& out) noexcept {
    obstacle_.fill(0);
    floor_.fill(0);
    out = Scan{};
    out.origin_forward_m = camera.forward_m;
    out.origin_left_m = camera.left_m;

    // Three directions fixed to the floor, written in camera coordinates:
    // straight up, straight ahead along the floor, and to the right along it.
    const Vec3 up = unit({-camera.floor_b, 1.0, -camera.floor_a});
    const Vec3 camera_forward{0.0, 0.0, 1.0};
    const Vec3 ahead = unit(minus(camera_forward, scaled(up, dot(camera_forward, up))));
    const Vec3 camera_right{1.0, 0.0, 0.0};
    Vec3 right = minus(camera_right, scaled(up, dot(camera_right, up)));
    right = unit(minus(right, scaled(ahead, dot(right, ahead))));
    const double lens_height = camera.height_m();

    const double cx = camera.width / 2.0 - 0.5;
    const double cy = camera.height / 2.0 - 0.5;
    const double inv_focal = 1.0 / camera.focal_px;
    const double max_range_mm = config_.max_range_m * 1000.0 * 1.2;  // slant range is a little longer
    const double beams_per_rad = Scan::kBeams / Scan::kFieldOfViewRad;

    for (int v = 0; v < camera.height; v += config_.pixel_step) {
        const std::uint16_t* row = depth_mm + static_cast<std::ptrdiff_t>(v) * camera.width;
        const double ray_y = (cy - v) * inv_focal;
        for (int u = 0; u < camera.width; u += config_.pixel_step) {
            const std::uint16_t mm = row[u];
            if (mm == 0 || mm > max_range_mm) continue;
            const double z = mm * 0.001;
            const Vec3 p{(u - cx) * inv_focal * z, ray_y * z, z};

            const double height = dot(p, up) + lens_height;
            const bool is_floor = std::abs(height) <= config_.floor_band_m;
            const bool is_obstacle =
                height > config_.floor_band_m && height < config_.max_obstacle_height_m;
            if (!is_floor && !is_obstacle) continue;

            const double forward = dot(p, ahead);
            const double left = -dot(p, right);
            if (forward <= 0.05) continue;
            const double range = std::sqrt(forward * forward + left * left);
            if (range >= config_.max_range_m) continue;
            const int beam = static_cast<int>(
                (0.5 * Scan::kFieldOfViewRad - std::atan2(left, forward)) * beams_per_rad);
            if (beam < 0 || beam >= Scan::kBeams) continue;
            const int bin = static_cast<int>(range / kBinM);
            if (bin >= kBins) continue;
            auto& count = (is_obstacle ? obstacle_ : floor_)[static_cast<std::size_t>(beam * kBins + bin)];
            if (count < 65535) ++count;
        }
    }

    for (int beam = 0; beam < Scan::kBeams; ++beam) {
        const std::uint16_t* obstacle = &obstacle_[static_cast<std::size_t>(beam * kBins)];
        const std::uint16_t* floor = &floor_[static_cast<std::size_t>(beam * kBins)];

        int hit_bin = -1;
        for (int bin = 0; bin < kBins; ++bin) {
            const int next = bin + 1 < kBins ? obstacle[bin + 1] : 0;
            if (obstacle[bin] > 0 && obstacle[bin] + next >= config_.min_obstacle_points) {
                hit_bin = bin;
                break;
            }
        }
        int floor_bin = -1;
        const int floor_limit = hit_bin >= 0 ? hit_bin : kBins;
        for (int bin = 0; bin < floor_limit; ++bin) {
            if (floor[bin] >= config_.min_floor_points) floor_bin = bin;
        }

        const auto index = static_cast<std::size_t>(beam);
        if (hit_bin >= 0) {
            // The camera saw the obstacle, so the line of sight to it is clear.
            out.hit_m[index] = static_cast<float>((hit_bin + 0.5) * kBinM);
            out.free_m[index] = static_cast<float>(hit_bin * kBinM);
            ++out.obstacle_beams;
            ++out.free_beams;
        } else if (floor_bin >= 0) {
            out.free_m[index] = static_cast<float>((floor_bin + 1) * kBinM);
            ++out.free_beams;
        }
    }
}

}  // namespace tb::mapping

// Tests for src/mapping: depth image -> scan -> occupancy grid.

#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "mapping/depth_scan.hpp"
#include "mapping/occupancy_grid.hpp"
#include "test_framework.hpp"

using namespace tb::mapping;

namespace {

constexpr double kPi = 3.14159265358979323846;

// What a perfect depth camera would see: a flat floor, and optionally a wall
// straight across the view at `wall_m` along the floor from the lens.
// `tilt_up` is the camera's pitch in radians.
std::vector<std::uint16_t> render(const CameraGeometry& camera, double lens_height, double tilt_up,
                                  double wall_m, double wall_top_m = 2.5) {
    std::vector<std::uint16_t> depth(static_cast<std::size_t>(camera.width) * camera.height, 0);
    const double c = std::cos(tilt_up), s = std::sin(tilt_up);
    for (int v = 0; v < camera.height; ++v) {
        for (int u = 0; u < camera.width; ++u) {
            const double rx = (u - (camera.width / 2.0 - 0.5)) / camera.focal_px;
            const double ry = ((camera.height / 2.0 - 0.5) - v) / camera.focal_px;
            // Ray in a level frame: forward, left(unused), up.
            const double forward = c - ry * s;
            const double up = s + ry * c;
            double t = 0.0;
            if (up < -1e-9) t = -lens_height / up;                      // floor
            if (wall_m > 0.0 && forward > 1e-9) {
                const double t_wall = wall_m / forward;
                const double z = lens_height + t_wall * up;
                if ((t == 0.0 || t_wall < t) && z >= 0.0 && z <= wall_top_m) t = t_wall;
            }
            (void)rx;
            if (t > 0.6 && t < 8.0) depth[static_cast<std::size_t>(v) * camera.width + u] =
                static_cast<std::uint16_t>(std::lround(t * 1000.0));
        }
    }
    return depth;
}

CameraGeometry camera_at(double lens_height, double tilt_up) {
    CameraGeometry camera;
    camera.floor_a = -std::tan(tilt_up);
    camera.floor_b = 0.0;
    camera.floor_c = -lens_height / std::cos(tilt_up);
    return camera;
}

}  // namespace

TEST(camera_geometry_reports_height_and_tilt) {
    const CameraGeometry camera = camera_at(0.33, 9.0 * kPi / 180.0);
    CHECK_NEAR(camera.height_m(), 0.33, 1e-9);
    CHECK_NEAR(camera.tilt_up_rad(), 9.0 * kPi / 180.0, 1e-9);
}

TEST(scan_of_empty_floor_is_free_with_no_hits) {
    const CameraGeometry camera = camera_at(0.30, 0.0);
    const auto depth = render(camera, 0.30, 0.0, 0.0);
    DepthToScan scanner;
    auto scan = std::make_unique<Scan>();
    scanner.convert(depth.data(), camera, *scan);
    CHECK_EQ(scan->obstacle_beams, 0);
    CHECK(scan->free_beams > Scan::kBeams / 2);
    const float centre_free = scan->free_m[Scan::kBeams / 2];
    CHECK(centre_free > 3.0F);   // floor seen far ahead
}

TEST(scan_finds_a_wall_at_the_right_distance) {
    for (const double tilt_degrees : {0.0, 9.0, -8.0}) {
        const double tilt = tilt_degrees * kPi / 180.0;
        const CameraGeometry camera = camera_at(0.33, tilt);
        const auto depth = render(camera, 0.33, tilt, 2.0);
        DepthToScan scanner;
        auto scan = std::make_unique<Scan>();
        scanner.convert(depth.data(), camera, *scan);
        CHECK(scan->obstacle_beams > Scan::kBeams * 3 / 4);
        for (const int beam : {20, Scan::kBeams / 2, Scan::kBeams - 20}) {
            const double expected = 2.0 / std::cos(Scan::bearing_rad(beam));   // flat wall, slanted ray
            CHECK_NEAR(scan->hit_m[static_cast<std::size_t>(beam)], expected, 0.08);
            CHECK(scan->free_m[static_cast<std::size_t>(beam)] <= scan->hit_m[static_cast<std::size_t>(beam)]);
            CHECK(scan->free_m[static_cast<std::size_t>(beam)] > 1.7F);
        }
    }
}

TEST(scan_ignores_what_the_robot_fits_under) {
    // A "wall" that only exists above 1 m (think: a table top seen edge-on
    // is not modelled; this is a hanging sign). Nothing below 0.6 m.
    const CameraGeometry camera = camera_at(0.30, 0.15);
    auto depth = render(camera, 0.30, 0.15, 0.0);
    // Paint the top third of the image as something 1.5 m away: with the
    // camera looking up, those pixels are all well above 0.6 m.
    for (int v = 0; v < 60; ++v) {
        for (int u = 0; u < camera.width; ++u) depth[static_cast<std::size_t>(v) * camera.width + u] = 1500;
    }
    DepthToScan scanner;
    auto scan = std::make_unique<Scan>();
    scanner.convert(depth.data(), camera, *scan);
    CHECK_EQ(scan->obstacle_beams, 0);
}

TEST(scan_is_not_fooled_by_a_few_stray_pixels) {
    const CameraGeometry camera = camera_at(0.30, 0.0);
    auto depth = render(camera, 0.30, 0.0, 0.0);
    depth[static_cast<std::size_t>(230) * camera.width + 320] = 1000;   // one pixel "1 m away", 30 cm up
    DepthToScan scanner;
    auto scan = std::make_unique<Scan>();
    scanner.convert(depth.data(), camera, *scan);
    CHECK_EQ(scan->obstacle_beams, 0);
}

TEST(grid_starts_unknown) {
    OccupancyGrid grid;
    CHECK_EQ(grid.at(0, 0), 0);
    CHECK_EQ(grid.at(OccupancyGrid::kSize / 2, OccupancyGrid::kSize / 2), 0);
    CHECK(grid.take_changed().empty());
    CHECK(grid.known().empty());
}

TEST(grid_world_to_cell) {
    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(0.0, 0.0, x, y));
    CHECK_EQ(x, OccupancyGrid::kSize / 2);
    CHECK_EQ(y, OccupancyGrid::kSize / 2);
    CHECK(OccupancyGrid::world_to_cell(-12.8, -12.8, x, y));
    CHECK_EQ(x, 0);
    CHECK(!OccupancyGrid::world_to_cell(12.81, 0.0, x, y));
    CHECK(!OccupancyGrid::world_to_cell(0.0, -13.0, x, y));
}

TEST(grid_marks_free_then_occupied_along_a_beam) {
    OccupancyGrid grid;
    auto scan = std::make_unique<Scan>();
    const int beam = Scan::kBeams / 2;   // nearly straight ahead
    scan->hit_m[static_cast<std::size_t>(beam)] = 2.0F;
    scan->free_m[static_cast<std::size_t>(beam)] = 1.95F;
    const double bearing = Scan::bearing_rad(beam);
    for (int k = 0; k < 3; ++k) grid.integrate(Pose2{}, *scan);

    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(2.0 * std::cos(bearing), 2.0 * std::sin(bearing), x, y));
    CHECK(grid.at(x, y) > OccupancyGrid::kOccupiedAbove);
    CHECK(OccupancyGrid::world_to_cell(1.0 * std::cos(bearing), 1.0 * std::sin(bearing), x, y));
    CHECK(grid.at(x, y) < 0);
    CHECK(OccupancyGrid::world_to_cell(3.0, 0.0, x, y));   // behind the wall: still unknown
    CHECK_EQ(grid.at(x, y), 0);
    CHECK(OccupancyGrid::world_to_cell(0.0, 2.0, x, y));   // off to the side: unknown
    CHECK_EQ(grid.at(x, y), 0);

    const CellRect changed = grid.take_changed();
    CHECK(!changed.empty());
    CHECK(changed.width() >= 39);          // about 2 m of cells
    CHECK(grid.take_changed().empty());    // reported once
    CHECK(!grid.known().empty());          // but remembered
}

TEST(grid_follows_the_robot_pose) {
    OccupancyGrid grid;
    auto scan = std::make_unique<Scan>();
    const int beam = Scan::kBeams / 2;
    scan->hit_m[static_cast<std::size_t>(beam)] = 1.0F;
    scan->free_m[static_cast<std::size_t>(beam)] = 0.95F;
    // Robot at (1, 1) facing +y (left of the start direction).
    const Pose2 pose{1.0, 1.0, kPi / 2.0};
    for (int k = 0; k < 3; ++k) grid.integrate(pose, *scan);
    const double bearing = kPi / 2.0 + Scan::bearing_rad(beam);
    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(1.0 + std::cos(bearing), 1.0 + std::sin(bearing), x, y));
    CHECK(grid.at(x, y) > OccupancyGrid::kOccupiedAbove);
}

TEST(grid_obstacle_fades_when_seen_through) {
    OccupancyGrid grid;
    auto scan = std::make_unique<Scan>();
    const int beam = Scan::kBeams / 2;
    scan->hit_m[static_cast<std::size_t>(beam)] = 1.0F;
    scan->free_m[static_cast<std::size_t>(beam)] = 0.95F;
    for (int k = 0; k < 3; ++k) grid.integrate(Pose2{}, *scan);
    // The thing moves away: the same beam now reaches 3 m.
    scan->hit_m[static_cast<std::size_t>(beam)] = 3.0F;
    scan->free_m[static_cast<std::size_t>(beam)] = 2.95F;
    for (int k = 0; k < 40; ++k) grid.integrate(Pose2{}, *scan);
    const double bearing = Scan::bearing_rad(beam);
    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(std::cos(bearing), std::sin(bearing), x, y));
    CHECK(grid.at(x, y) < OccupancyGrid::kFreeBelow);
}

TEST(grid_survives_a_pose_outside_the_map) {
    OccupancyGrid grid;
    auto scan = std::make_unique<Scan>();
    for (int beam = 0; beam < Scan::kBeams; ++beam) {
        scan->hit_m[static_cast<std::size_t>(beam)] = 4.0F;
        scan->free_m[static_cast<std::size_t>(beam)] = 3.9F;
    }
    grid.integrate(Pose2{12.7, 12.7, 0.3}, *scan);    // at the very edge
    grid.integrate(Pose2{500.0, -500.0, 0.0}, *scan); // nowhere near
    grid.mark_free_disc(-12.8, -12.8, 0.2);
    grid.mark_free_disc(100.0, 0.0, 0.2);
    CHECK(true);   // not crashing (run under TB_SANITIZE) is the test
}

TEST(grid_free_disc_clears_the_robot_footprint) {
    OccupancyGrid grid;
    grid.mark_free_disc(0.0, 0.0, 0.18);
    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(0.1, 0.1, x, y));
    CHECK(grid.at(x, y) < OccupancyGrid::kFreeBelow);
    CHECK(OccupancyGrid::world_to_cell(0.3, 0.0, x, y));
    CHECK_EQ(grid.at(x, y), 0);
}

TEST(depth_to_map_end_to_end) {
    // A wall 2 m ahead, seen from a tilted camera, lands 2 m ahead on the map.
    const double tilt = 9.0 * kPi / 180.0;
    const CameraGeometry camera = camera_at(0.33, tilt);
    const auto depth = render(camera, 0.33, tilt, 2.0);
    DepthToScan scanner;
    auto scan = std::make_unique<Scan>();
    OccupancyGrid grid;
    for (int k = 0; k < 3; ++k) {
        scanner.convert(depth.data(), camera, *scan);
        grid.integrate(Pose2{}, *scan);
    }
    int x = 0, y = 0;
    CHECK(OccupancyGrid::world_to_cell(2.02, 0.0, x, y));
    CHECK(grid.at(x, y) > OccupancyGrid::kOccupiedAbove || grid.at(x - 1, y) > OccupancyGrid::kOccupiedAbove);
    CHECK(OccupancyGrid::world_to_cell(1.5, 0.0, x, y));
    CHECK(grid.at(x, y) < OccupancyGrid::kFreeBelow);
}

#include "mapping/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace tb::mapping {

namespace {

void grow(CellRect& rect, int x, int y) noexcept {
    if (rect.empty()) {
        rect = {x, y, x, y};
        return;
    }
    rect.x0 = std::min(rect.x0, x);
    rect.y0 = std::min(rect.y0, y);
    rect.x1 = std::max(rect.x1, x);
    rect.y1 = std::max(rect.y1, y);
}

}  // namespace

OccupancyGrid::OccupancyGrid() : cells_(new std::int8_t[static_cast<std::size_t>(kSize) * kSize]) {
    clear();
}

void OccupancyGrid::clear() noexcept {
    std::memset(cells_.get(), 0, static_cast<std::size_t>(kSize) * kSize);
    changed_ = CellRect{};
    known_ = CellRect{};
}

bool OccupancyGrid::world_to_cell(double x_m, double y_m, int& cell_x, int& cell_y) noexcept {
    const double fx = std::floor((x_m - kOriginM) / kResolutionM);
    const double fy = std::floor((y_m - kOriginM) / kResolutionM);
    if (fx < 0.0 || fy < 0.0 || fx >= kSize || fy >= kSize) return false;
    cell_x = static_cast<int>(fx);
    cell_y = static_cast<int>(fy);
    return true;
}

void OccupancyGrid::add(int cell_x, int cell_y, int amount) noexcept {
    if (cell_x < 0 || cell_y < 0 || cell_x >= kSize || cell_y >= kSize) return;
    std::int8_t& cell = cells_[static_cast<std::size_t>(cell_y) * kSize + cell_x];
    const int updated = std::clamp(static_cast<int>(cell) + amount, -kLimit, kLimit);
    if (updated == cell) return;
    cell = static_cast<std::int8_t>(updated);
    grow(changed_, cell_x, cell_y);
    grow(known_, cell_x, cell_y);
}

// Marks the cells under the straight line from (x0,y0) towards (x1,y1), in
// metres, a little more free. It steps along the line half a cell at a time
// and touches each cell once. Working in metres rather than whole cells
// matters: a line drawn between cell centres can miss, by one cell, the very
// obstacle cell that the same beam marked earlier, which then never fades.
void OccupancyGrid::trace_free(double x0, double y0, double x1, double y1) noexcept {
    const double length = std::hypot(x1 - x0, y1 - y0);
    const int steps = static_cast<int>(length / (0.5 * kResolutionM));
    if (steps <= 0) return;
    const double step_x = (x1 - x0) / length * 0.5;   // half a cell, in cells
    const double step_y = (y1 - y0) / length * 0.5;
    double cell_x = (x0 - kOriginM) / kResolutionM;
    double cell_y = (y0 - kOriginM) / kResolutionM;
    int last_x = -1, last_y = -1;
    for (int k = 0; k < steps; ++k) {
        const int ix = static_cast<int>(std::floor(cell_x));
        const int iy = static_cast<int>(std::floor(cell_y));
        if (ix != last_x || iy != last_y) {
            add(ix, iy, -kFreeStep);
            last_x = ix;
            last_y = iy;
        }
        cell_x += step_x;
        cell_y += step_y;
    }
}

void OccupancyGrid::integrate(const Pose2& robot, const Scan& scan) noexcept {
    const double cos_h = std::cos(robot.heading_rad);
    const double sin_h = std::sin(robot.heading_rad);
    const double lens_x = robot.x_m + scan.origin_forward_m * cos_h - scan.origin_left_m * sin_h;
    const double lens_y = robot.y_m + scan.origin_forward_m * sin_h + scan.origin_left_m * cos_h;
    // A lens far outside the grid has nothing to add.
    if (std::abs(lens_x) > 2.0 * -kOriginM || std::abs(lens_y) > 2.0 * -kOriginM) return;

    // Free space first, obstacles second: where one beam's "free" crosses
    // another beam's obstacle cell, the obstacle has to win.
    for (int pass = 0; pass < 2; ++pass) {
        for (int beam = 0; beam < Scan::kBeams; ++beam) {
            const auto index = static_cast<std::size_t>(beam);
            const double range = pass == 0 ? scan.free_m[index] : scan.hit_m[index];
            if (range <= 0.0) continue;
            const double bearing = robot.heading_rad + Scan::bearing_rad(beam);
            const double end_x = lens_x + range * std::cos(bearing);
            const double end_y = lens_y + range * std::sin(bearing);
            if (pass == 0) {
                trace_free(lens_x, lens_y, end_x, end_y);
            } else {
                add(static_cast<int>(std::floor((end_x - kOriginM) / kResolutionM)),
                    static_cast<int>(std::floor((end_y - kOriginM) / kResolutionM)), kHitStep);
            }
        }
    }
}

void OccupancyGrid::mark_free_disc(double x_m, double y_m, double radius_m) noexcept {
    const int reach = static_cast<int>(std::ceil(radius_m / kResolutionM));
    const int centre_x = static_cast<int>(std::floor((x_m - kOriginM) / kResolutionM));
    const int centre_y = static_cast<int>(std::floor((y_m - kOriginM) / kResolutionM));
    const double reach_squared = (radius_m / kResolutionM) * (radius_m / kResolutionM);
    for (int dy = -reach; dy <= reach; ++dy) {
        for (int dx = -reach; dx <= reach; ++dx) {
            if (dx * dx + dy * dy <= reach_squared) add(centre_x + dx, centre_y + dy, -kLimit);
        }
    }
}

CellRect OccupancyGrid::take_changed() noexcept {
    const CellRect result = changed_;
    changed_ = CellRect{};
    return result;
}

}  // namespace tb::mapping

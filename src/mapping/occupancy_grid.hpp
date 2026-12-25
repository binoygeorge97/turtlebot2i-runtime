// occupancy_grid.hpp
//
// The global map: a top-down grid of the floor, 5 cm per cell, that remembers
// what the robot has seen.
//
// Each cell holds one signed number, the evidence for "something is here":
//
//   -100 ......... 0 ......... +100
//   surely free   unknown    surely occupied
//
// Every scan nudges the cells it covers: cells a beam passed through move
// towards free, the cell where a beam ended on an obstacle moves towards
// occupied. One wrong reading is outvoted by the readings that follow, and a
// thing that moved away fades out.
//
// The grid is a fixed 25.6 m square centred on where the robot started. What
// lies outside is simply not mapped (no crash, no growth, no allocation).
//
// The map is only as good as the pose it is given. With dead reckoning alone
// the pose drifts, so walls seen again after a long loop land a little off.
// Correcting that (scan matching) is the next step, not done here.
//
// Pure: no I/O, no clock, no allocation after construction.

#pragma once

#include <cstdint>
#include <memory>

#include "mapping/depth_scan.hpp"

namespace tb::mapping {

struct Pose2 {
    double x_m = 0.0;
    double y_m = 0.0;
    double heading_rad = 0.0;
};

// A block of cells, used to say which part of the map changed.
struct CellRect {
    int x0 = 0, y0 = 0, x1 = -1, y1 = -1;   // inclusive; empty when x1 < x0
    bool empty() const noexcept { return x1 < x0 || y1 < y0; }
    int width() const noexcept { return empty() ? 0 : x1 - x0 + 1; }
    int height() const noexcept { return empty() ? 0 : y1 - y0 + 1; }
};

class OccupancyGrid {
public:
    static constexpr int kSize = 512;               // cells per side
    static constexpr double kResolutionM = 0.05;
    static constexpr double kOriginM = -kSize * kResolutionM / 2.0;   // world x and y of cell (0,0)'s corner

    static constexpr int kHitStep = 28;      // evidence added where a beam ends on an obstacle
    static constexpr int kFreeStep = 6;      // evidence removed where a beam passes
    static constexpr int kLimit = 100;
    static constexpr int kOccupiedAbove = 30;   // a cell counts as occupied / free
    static constexpr int kFreeBelow = -20;      // beyond these values

    OccupancyGrid();

    // Adds one scan taken with the robot at `robot`.
    void integrate(const Pose2& robot, const Scan& scan) noexcept;

    // Marks a disc as free: the ground the robot is standing on, which the
    // camera can never see, is clear because the robot is there.
    void mark_free_disc(double x_m, double y_m, double radius_m) noexcept;

    // World metres -> cell index. Returns false outside the grid.
    static bool world_to_cell(double x_m, double y_m, int& cell_x, int& cell_y) noexcept;

    std::int8_t at(int cell_x, int cell_y) const noexcept {
        return cells_[static_cast<std::size_t>(cell_y) * kSize + cell_x];
    }
    const std::int8_t* data() const noexcept { return cells_.get(); }   // row-major, row = y

    // The cells changed since the last call (their bounding box), and forget it.
    CellRect take_changed() noexcept;
    // Every cell that has ever been touched (bounding box).
    CellRect known() const noexcept { return known_; }

    void clear() noexcept;

private:
    void add(int cell_x, int cell_y, int amount) noexcept;
    void trace_free(double x0, double y0, double x1, double y1) noexcept;

    std::unique_ptr<std::int8_t[]> cells_;
    CellRect changed_;
    CellRect known_;
};

}  // namespace tb::mapping

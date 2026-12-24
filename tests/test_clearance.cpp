// test_clearance.cpp — perception/depth_clearance.hpp against drawn scenes:
// a flat floor seen from the Astra's place on the robot, with boxes on it.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "control/clearance_message.hpp"
#include "perception/depth_clearance.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::perception;

namespace {

// A box standing on the floor. X is to the robot's right, Z is ahead, metres.
struct Box {
    double x0, x1;   // sideways extent
    double z0, z1;   // extent ahead
    double height;
};

// What the depth camera would see: mounted `height` above the floor and
// tilted `down_deg` towards it, as measured on the robot (33 cm, 6.5 deg).
// Nearer than 0.6 m and further than 6 m it reads nothing, like the Astra.
std::vector<std::uint16_t> draw(const std::vector<Box>& boxes, double height = 0.33,
                                double down_deg = 6.5) {
    const double t = down_deg * 3.14159265358979323846 / 180.0;
    std::vector<std::uint16_t> depth(static_cast<std::size_t>(kDepthWidth) * kDepthHeight, 0);
    for (int v = 0; v < kDepthHeight; ++v) {
        for (int u = 0; u < kDepthWidth; ++u) {
            // Ray for this pixel, per unit of camera depth, in world axes.
            const double cx = pixel_x(u, 1.0);
            const double cy = pixel_y(v, 1.0);
            const double dx = cx;
            const double dy = cy * std::cos(t) - std::sin(t);
            const double dz = cy * std::sin(t) + std::cos(t);
            double best = 1e9;
            if (dy < 0.0) best = height / -dy;  // the floor
            for (const Box& b : boxes) {
                // Slab test against the box [x0,x1] x [0,height] x [z0,z1].
                double near = 0.0;
                double far = 1e9;
                const double lo[3] = {b.x0, 0.0, b.z0};
                const double hi[3] = {b.x1, b.height, b.z1};
                const double origin[3] = {0.0, height, 0.0};
                const double dir[3] = {dx, dy, dz};
                bool hit = true;
                for (int k = 0; k < 3 && hit; ++k) {
                    if (std::abs(dir[k]) < 1e-12) {
                        hit = origin[k] >= lo[k] && origin[k] <= hi[k];
                        continue;
                    }
                    double t0 = (lo[k] - origin[k]) / dir[k];
                    double t1 = (hi[k] - origin[k]) / dir[k];
                    if (t0 > t1) std::swap(t0, t1);
                    near = std::max(near, t0);
                    far = std::min(far, t1);
                    hit = near <= far;
                }
                if (hit && near > 0.0) best = std::min(best, near);
            }
            if (best >= 0.6 && best <= 6.0) {
                depth[static_cast<std::size_t>(v) * kDepthWidth + u] =
                    static_cast<std::uint16_t>(std::lround(best * 1000.0));
            }
        }
    }
    return depth;
}

Plane floor_of(const std::vector<std::uint16_t>& depth) {
    Plane p;
    int used = 0;
    double residual = 1.0;
    CHECK(fit_floor(depth.data(), p, used, residual));
    CHECK(residual < 0.005);
    return p;
}

// The floor is found once on the empty scene, as the watcher does at start-up.
FrameClearance look(const std::vector<Box>& boxes, ClearanceZones zones = {}) {
    static const Plane floor = floor_of(draw({}));
    return analyse_frame(draw(boxes).data(), floor, zones);
}

}  // namespace

TEST(floor_fit_recovers_camera_height_and_tilt) {
    const Plane p = floor_of(draw({}));
    CHECK_NEAR(p.camera_height_m(), 0.33, 0.005);
    CHECK_NEAR(p.tilt_up_deg(), -6.5, 0.2);
    CHECK_NEAR(p.roll_deg(), 0.0, 0.2);

    const Plane q = floor_of(draw({}, 0.40, 12.0));
    CHECK_NEAR(q.camera_height_m(), 0.40, 0.005);
    CHECK_NEAR(q.tilt_up_deg(), -12.0, 0.2);
}

TEST(floor_fit_fails_when_no_floor_is_in_view) {
    // A wall across the whole view, 0.7 m ahead.
    const auto depth = draw({{-3.0, 3.0, 0.7, 0.8, 2.0}});
    Plane p;
    int used = 0;
    double residual = 0.0;
    CHECK(!fit_floor(depth.data(), p, used, residual) || residual > 0.02 ||
          std::abs(p.camera_height_m() - 0.33) > 0.05);
}

TEST(empty_floor_is_clear_ahead_and_on_both_sides) {
    const FrameClearance c = look({});
    CHECK_EQ(c.nearest_mm, 0);
    CHECK_EQ(c.left_mm, 0);
    CHECK_EQ(c.right_mm, 0);
    CHECK(c.valid * 2 > c.total);
}

TEST(box_straight_ahead_gives_its_distance_and_no_side_reading) {
    const FrameClearance c = look({{-0.10, 0.10, 1.00, 1.20, 0.30}});
    CHECK(c.nearest_mm >= 950 && c.nearest_mm <= 1000);
    CHECK_EQ(c.left_mm, 0);
    CHECK_EQ(c.right_mm, 0);
}

TEST(box_on_the_left_is_reported_on_the_left_only) {
    // Its near edge is 35 cm left of the centreline, a metre ahead.
    const FrameClearance c = look({{-0.50, -0.35, 0.95, 1.10, 0.30}});
    CHECK_EQ(c.nearest_mm, 0);
    CHECK(c.left_mm >= 300 && c.left_mm <= 350);
    CHECK_EQ(c.right_mm, 0);
}

TEST(box_on_the_right_is_reported_on_the_right_only) {
    const FrameClearance c = look({{0.30, 0.45, 0.80, 0.95, 0.30}});
    CHECK_EQ(c.nearest_mm, 0);
    CHECK_EQ(c.left_mm, 0);
    CHECK(c.right_mm >= 250 && c.right_mm <= 300);
}

TEST(side_reading_is_the_nearer_of_two_things) {
    const FrameClearance c = look({{0.60, 0.70, 1.00, 1.10, 0.30}, {0.40, 0.45, 0.90, 1.00, 0.30}});
    CHECK(c.right_mm >= 350 && c.right_mm <= 400);
}

TEST(things_far_ahead_or_far_to_the_side_are_not_side_readings) {
    // Beside the path but 2 m ahead: beyond the side range.
    CHECK_EQ(look({{0.35, 0.50, 2.00, 2.20, 0.30}}).right_mm, 0);
    // A metre to the side: beyond the watched band.
    CHECK_EQ(look({{-1.20, -1.00, 1.00, 1.10, 0.30}}).left_mm, 0);
    // ... unless the zones are widened.
    ClearanceZones wide;
    wide.side_width_m = 1.30;
    wide.side_range_m = 2.50;
    CHECK(look({{0.35, 0.50, 2.00, 2.20, 0.30}}, wide).right_mm >= 300);
    CHECK(look({{-1.20, -1.00, 2.20, 2.30, 0.30}}, wide).left_mm >= 950);
}

TEST(walls_of_an_aisle_give_the_room_on_each_side) {
    // The lab aisle of the first floor drive: cubicle wall 60 cm to the left,
    // table edge 45 cm to the right.
    const FrameClearance c = look({{-0.70, -0.60, 0.0, 4.0, 1.0}, {0.45, 0.55, 0.0, 4.0, 0.5}});
    CHECK_EQ(c.nearest_mm, 0);
    CHECK(c.left_mm >= 550 && c.left_mm <= 600);
    CHECK(c.right_mm >= 400 && c.right_mm <= 450);
}

TEST(thing_lower_than_the_floor_band_is_ignored) {
    // A 3 cm cable cover on the floor, ahead and to the side.
    CHECK_EQ(look({{-0.2, 0.2, 1.0, 1.1, 0.03}}).nearest_mm, 0);
    CHECK_EQ(look({{0.3, 0.5, 1.0, 1.1, 0.03}}).right_mm, 0);
}

TEST(clearance_message_is_16_bytes_and_starts_like_the_old_one) {
    control::ClearanceMessage m;
    m.sequence = 7;
    m.clear = 1;
    m.nearest_mm = 1234;
    m.left_mm = 300;
    m.right_mm = 450;
    CHECK_EQ(sizeof(m), 16u);
    const auto* bytes = reinterpret_cast<const unsigned char*>(&m);
    std::uint16_t nearest = 0;
    std::memcpy(&nearest, bytes + 10, 2);
    CHECK_EQ(nearest, 1234);  // the first 12 bytes are the old message
}

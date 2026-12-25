// test_clearance.cpp — perception/depth_clearance.hpp against drawn scenes:
// a flat floor seen from the Astra's place on the robot, with boxes on it.

#include <algorithm>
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

// ---- Is that plane the floor? ------------------------------------------------

TEST(floor_seen_from_the_mounting_is_plausible_and_others_are_not) {
    const FloorLimits limits;
    CHECK(floor_problem(floor_of(draw({})), limits) == nullptr);
    CHECK(floor_problem(floor_of(draw({}, 0.341, 6.5)), limits) == nullptr);  // as fitted on the robot
    CHECK(floor_problem(floor_of(draw({}, 0.33, 8.0)), limits) == nullptr);   // knocked a little
    // A platform 10 cm high filling the view, or the same seen as "the robot
    // was lowered": either way not where the floor has to be.
    CHECK(floor_problem(floor_of(draw({}, 0.23, 6.5)), limits) != nullptr);
    CHECK(floor_problem(floor_of(draw({}, 0.45, 6.5)), limits) != nullptr);   // a drop, or a prop
    CHECK(floor_problem(floor_of(draw({}, 0.33, 14.0)), limits) != nullptr);  // camera knocked hard
    CHECK(floor_problem(floor_of(draw({}, 0.33, 1.0)), limits) != nullptr);
    // What the robot's fit gave with a bag in view: 5.6 cm.
    Plane bag;
    bag.c = -0.056;
    CHECK(floor_problem(bag, limits) != nullptr);
    CHECK(floor_problem(bag, FloorLimits::propped()) != nullptr);
    // Propped up 10 cm is fine for a propped-up session only.
    CHECK(floor_problem(floor_of(draw({}, 0.43, 6.5)), FloorLimits::propped()) == nullptr);
    CHECK(floor_problem(floor_of(draw({}, 0.43, 6.5)), limits) != nullptr);
    // A camera mounted elsewhere brings its own numbers.
    CHECK(floor_problem(floor_of(draw({}, 0.50, 15.0)), FloorLimits::mounted(0.50, 15.0)) == nullptr);
}

// ---- The watcher, frame by frame ---------------------------------------------

namespace {

struct WatcherRig {
    ClearanceWatcher watcher;
    WatcherOutput last;
    std::vector<WatcherEvent> events;

    explicit WatcherRig(WatcherConfig config = {}) : watcher(config) {}

    // Show the watcher the same scene for a number of frames (30 = a second).
    void show(const std::vector<std::uint16_t>& frame, int frames) {
        for (int i = 0; i < frames; ++i) {
            last = watcher.add_frame(frame.data());
            if (last.event != WatcherEvent::None) events.push_back(last.event);
        }
    }
    bool saw(WatcherEvent e) const {
        return std::find(events.begin(), events.end(), e) != events.end();
    }
};

const std::vector<Box> kNoBoxes;

}  // namespace

TEST(watcher_finds_the_floor_and_reports_clear) {
    WatcherRig rig;
    const auto floor = draw({});
    rig.show(floor, 20);
    CHECK(!rig.last.clear && rig.last.reason == reason::kCalibrating);  // warm-up
    rig.show(floor, 20);
    CHECK(rig.saw(WatcherEvent::FloorFound));
    CHECK(rig.watcher.watching());
    CHECK_NEAR(rig.watcher.floor().camera_height_m(), 0.33, 0.005);
    CHECK(rig.watcher.watched_pixels() > 1000);
    rig.show(floor, 30);
    CHECK(rig.last.clear && rig.last.reason == reason::kClear);
    CHECK_NEAR(rig.last.floor_shift, 0.0, 0.01);
}

TEST(watcher_stops_for_an_obstacle_and_a_blocked_view_then_carries_on) {
    WatcherRig rig;
    rig.show(draw({}), 60);
    CHECK(rig.last.clear);
    // A box 70 cm ahead.
    rig.show(draw({{-0.15, 0.15, 0.70, 0.90, 0.30}}), 30);
    CHECK(!rig.last.clear && rig.last.reason == reason::kObstacleAhead);
    // Something right in front of the lens: nearer than the camera can measure.
    rig.show(draw({{-1.0, 1.0, 0.20, 0.30, 1.0}}), 30);
    CHECK(!rig.last.clear);
    CHECK(rig.last.reason == reason::kImageEmpty || rig.last.reason == reason::kFloorHidden);
    // Both gone: clear again, and nothing was taken for a camera move.
    rig.show(draw({}), 30);
    CHECK(rig.last.clear);
    CHECK(!rig.saw(WatcherEvent::CameraMoved));
}

TEST(watcher_does_not_start_on_a_surface_that_is_not_the_floor) {
    // Propped up with a big bag in view (what happened on the robot): the
    // bag's top, 12 cm under the camera, fills the lower image.
    {
        WatcherRig rig;
        rig.show(draw({{-1.5, 1.5, 0.3, 3.0, 0.31}}, 0.43, 6.5), 60);
        CHECK(rig.saw(WatcherEvent::CannotStart));
        CHECK(rig.watcher.failed());
        CHECK(!rig.last.clear);
        CHECK(!rig.watcher.problem().empty());
    }
    // The same prop and bag with the propped-up limits: still refused.
    {
        WatcherConfig config;
        config.limits = FloorLimits::propped();
        WatcherRig rig(config);
        rig.show(draw({{-1.5, 1.5, 0.3, 3.0, 0.31}}, 0.43, 6.5), 60);
        CHECK(rig.saw(WatcherEvent::CannotStart));
    }
    // Propped up with a clear view: starts only when told it is propped up.
    {
        WatcherRig strict;
        strict.show(draw({}, 0.43, 6.5), 60);
        CHECK(strict.saw(WatcherEvent::CannotStart));
        WatcherConfig config;
        config.limits = FloorLimits::propped();
        WatcherRig propped(config);
        propped.show(draw({}, 0.43, 6.5), 90);
        CHECK(propped.saw(WatcherEvent::FloorFound));
        CHECK(propped.last.clear);
    }
    // A box close in front hiding most of the floor at start-up.
    {
        WatcherRig rig;
        rig.show(draw({{-0.6, 0.6, 0.62, 0.80, 0.5}}), 60);
        CHECK(rig.saw(WatcherEvent::CannotStart));
    }
    // The scene changing while it calibrates.
    {
        WatcherConfig config;
        config.limits = FloorLimits::propped();
        WatcherRig rig(config);
        rig.show(draw({}, 0.30, 6.5), 30);
        rig.show(draw({}, 0.40, 6.5), 10);
        CHECK(rig.saw(WatcherEvent::CannotStart));
    }
}

TEST(watcher_notices_the_camera_knocked_and_finds_the_floor_again_by_itself) {
    WatcherRig rig;
    rig.show(draw({}), 60);
    CHECK(rig.last.clear);
    // Knocked 3.5 degrees further down: the floor now reads 14% nearer.
    const auto knocked = draw({}, 0.33, 10.0);
    rig.show(knocked, 35);
    CHECK(rig.saw(WatcherEvent::CameraMoved));
    CHECK(!rig.last.clear && rig.last.reason == reason::kCameraMoved);
    // Within a second it has a new floor, with no restart.
    rig.show(knocked, 30);
    CHECK(rig.saw(WatcherEvent::FloorFoundAgain));
    CHECK(rig.last.clear);
    CHECK_NEAR(rig.watcher.floor().tilt_up_deg(), -10.0, 0.3);
    // And it still sees an obstacle, measured from the new floor.
    rig.show(draw({{-0.15, 0.15, 0.70, 0.90, 0.30}}, 0.33, 10.0), 10);
    CHECK(!rig.last.clear && rig.last.reason == reason::kObstacleAhead);
}

TEST(watcher_stays_not_clear_while_no_plausible_floor_is_in_view) {
    WatcherRig rig;
    rig.show(draw({}), 60);
    CHECK(rig.last.clear);
    // Knocked far out of place: 16 degrees down is not the mounting.
    const auto far_off = draw({}, 0.33, 16.0);
    rig.show(far_off, 300);  // ten seconds
    CHECK(rig.saw(WatcherEvent::CameraMoved));
    CHECK(rig.saw(WatcherEvent::StillNoFloor));
    CHECK(!rig.saw(WatcherEvent::FloorFoundAgain));
    CHECK(!rig.last.clear);
    CHECK(rig.watcher.camera_moved());
    CHECK(!rig.watcher.problem().empty());
    // Put back roughly where it was: carries on by itself.
    rig.show(draw({}, 0.33, 7.0), 60);
    CHECK(rig.last.clear);
}

TEST(watcher_never_takes_a_platform_or_a_drop_for_the_floor) {
    // The robot has turned on the spot and now faces a platform 8 cm high
    // that fills its view. From depth alone that looks like "the camera was
    // lowered 8 cm". It must not become the new floor.
    {
        WatcherRig rig;
        rig.show(draw({}), 60);
        rig.show(draw({{-2.0, 2.0, 0.3, 4.0, 0.08}}), 300);
        CHECK(!rig.last.clear);
        CHECK(!rig.saw(WatcherEvent::FloorFoundAgain));
    }
    // The floor ahead is 15 cm lower (a step down that fills the view).
    {
        WatcherRig rig;
        rig.show(draw({}), 60);
        rig.show(draw({}, 0.48, 6.5), 300);
        CHECK(!rig.last.clear);
        CHECK(!rig.saw(WatcherEvent::FloorFoundAgain));
    }
}

TEST(watcher_recovers_when_the_floor_reads_as_before_again) {
    WatcherRig rig;
    rig.show(draw({}), 60);
    // The robot is lifted for a moment and put back down.
    rig.show(draw({}, 0.55, 6.5), 60);
    CHECK(rig.saw(WatcherEvent::CameraMoved));
    CHECK(!rig.last.clear);
    rig.show(draw({}), 60);
    CHECK(rig.last.clear);
    CHECK(rig.saw(WatcherEvent::FloorBack) || rig.saw(WatcherEvent::FloorFoundAgain));
}

TEST(watcher_started_on_a_bag_finds_the_real_floor_when_the_bag_is_taken_away) {
    // The robot's own case, 2026-12-24: propped up, a big bag in view at
    // start-up. Its top is low enough to pass for the floor under the
    // propped-up limits, so the watcher starts on it.
    WatcherConfig config;
    config.limits = FloorLimits::propped();
    WatcherRig rig(config);
    rig.show(draw({{-1.5, 1.5, 0.3, 3.0, 0.10}}, 0.43, 6.5), 60);
    CHECK(rig.saw(WatcherEvent::FloorFound));
    CHECK_NEAR(rig.watcher.floor().camera_height_m(), 0.33, 0.01);  // the bag's top
    // The bag is taken away: the "floor" now reads about 30% farther.
    const auto real_floor = draw({}, 0.43, 6.5);
    rig.show(real_floor, 35);
    CHECK(rig.saw(WatcherEvent::CameraMoved));
    CHECK(rig.last.floor_shift > 0.2);
    CHECK(!rig.last.clear);
    // No restart needed: it finds the real floor and carries on.
    rig.show(real_floor, 30);
    CHECK(rig.saw(WatcherEvent::FloorFoundAgain));
    CHECK(rig.last.clear);
    CHECK_NEAR(rig.watcher.floor().camera_height_m(), 0.43, 0.01);
}

TEST(box_or_wall_in_the_strip_is_an_obstacle_not_a_camera_move) {
    // A wide box 1 m ahead covers most of the watched floor beyond it. The
    // floor in front of it still reads as it did, so the camera has not moved.
    {
        WatcherRig rig;
        rig.show(draw({}), 60);
        rig.show(draw({{-0.6, 0.6, 1.00, 1.20, 0.50}}), 150);
        CHECK(!rig.saw(WatcherEvent::CameraMoved));
        CHECK(rig.last.clear);  // further than the stop distance
        CHECK(rig.last.seen.nearest_mm >= 900 && rig.last.seen.nearest_mm <= 1000);
        rig.show(draw({{-0.6, 0.6, 0.72, 0.92, 0.50}}), 150);
        CHECK(!rig.saw(WatcherEvent::CameraMoved));
        CHECK(!rig.last.clear && rig.last.reason == reason::kObstacleAhead);
        rig.show(draw({}), 30);
        CHECK(rig.last.clear);
    }
    // A wall across everything, 1.5 m ahead.
    {
        WatcherRig rig;
        rig.show(draw({}), 60);
        const std::size_t watched = rig.watcher.watched_pixels();
        rig.show(draw({{-3.0, 3.0, 1.50, 1.60, 2.0}}), 150);
        CHECK(!rig.saw(WatcherEvent::CameraMoved));
        CHECK(rig.last.clear);
        CHECK_EQ(rig.watcher.watched_pixels(), watched);  // nothing was re-fitted
    }
}

TEST(floor_fit_rows_follow_the_mounting) {
    // The mounting the robot has had so far: the lowest 110 rows, as before.
    CHECK_EQ(floor_fit_first_row(0.34, 6.5), kDepthHeight - 110);
    // Tilted further down, the near floor is higher in the image, and the
    // lowest rows are nearer than the camera can measure.
    CHECK(floor_fit_first_row(0.34, 16.5) < 290);
    CHECK(floor_fit_first_row(0.34, 16.5) > 250);
    // Never fewer rows than before.
    CHECK_EQ(floor_fit_first_row(0.34, 0.0), kDepthHeight - 110);
}

TEST(watcher_works_with_the_camera_tilted_further_down) {
    // The camera re-mounted 10 degrees further down, and the watcher told so.
    WatcherConfig config;
    config.limits = FloorLimits::mounted(0.34, 16.5);
    {
        WatcherRig rig(config);
        rig.show(draw({}, 0.34, 16.5), 60);
        CHECK(rig.saw(WatcherEvent::FloorFound));
        CHECK(rig.last.clear);
        CHECK(std::abs(rig.watcher.floor().camera_height_m() - 0.34) < 0.005);
        CHECK(std::abs(-rig.watcher.floor().tilt_up_deg() - 16.5) < 0.3);
        CHECK(rig.watcher.watched_pixels() > 5000);
        rig.show(draw({{-0.10, 0.10, 0.70, 0.90, 0.20}}, 0.34, 16.5), 30);
        CHECK(!rig.last.clear && rig.last.reason == reason::kObstacleAhead);
        CHECK(rig.last.seen.nearest_mm >= 600 && rig.last.seen.nearest_mm <= 700);
        rig.show(draw({{-0.40, -0.33, 0.90, 1.00, 0.30}}, 0.34, 16.5), 30);
        CHECK(rig.last.clear);
        CHECK(rig.last.seen.left_mm >= 300 && rig.last.seen.left_mm <= 330);
    }
    // Not told: it does not start, on the floor or anywhere.
    {
        WatcherRig rig;
        rig.show(draw({}, 0.34, 16.5), 60);
        CHECK(rig.saw(WatcherEvent::CannotStart));
        CHECK(!rig.last.clear);
    }
    // Told of the new mounting, a camera still at the old one does not start either.
    {
        WatcherRig rig(config);
        rig.show(draw({}, 0.34, 6.5), 60);
        CHECK(rig.saw(WatcherEvent::CannotStart));
    }
}

// ---- The blind rule on a floor that returns little depth ----------------------

namespace {

// The lab's carpet, as recorded on 2026-12-24: most of the floor without a
// reading, a different set of pixels every frame, and a patch at the bottom
// of the image that never reads at all.
std::vector<std::uint16_t> on_carpet(std::vector<std::uint16_t> frame, int frame_number,
                                     int dead_first_column = 100, int dead_columns = 140,
                                     int dead_top_row = 360) {
    for (int v = 244; v < kDepthHeight; ++v) {  // the floor is below the middle of the image
        for (int u = 0; u < kDepthWidth; ++u) {
            std::uint32_t h = static_cast<std::uint32_t>(u) * 73856093u ^
                              static_cast<std::uint32_t>(v) * 19349663u ^
                              static_cast<std::uint32_t>(frame_number) * 83492791u;
            h ^= h >> 13;
            h *= 0x5bd1e995u;
            h ^= h >> 15;
            const bool dropped = h % 100 < 70;
            const bool dead = v >= dead_top_row && u >= dead_first_column &&
                              u < dead_first_column + dead_columns;
            if (dropped || dead) frame[static_cast<std::size_t>(v) * kDepthWidth + u] = 0;
        }
    }
    return frame;
}

// What the camera returns for a thing too close to measure, standing on the
// floor: nothing, from its top edge down to the bottom of the image.
std::vector<std::uint16_t> hidden_behind(std::vector<std::uint16_t> frame, double wide, double tall,
                                         double away, double right = 0.0, double camera = 0.33,
                                         double down_deg = 6.5) {
    const double t = down_deg * 3.14159265358979323846 / 180.0;
    const double up = camera - tall;
    const double depth = away * std::cos(t) + up * std::sin(t);
    const double below = up * std::cos(t) - away * std::sin(t);
    const int top = std::max(0, static_cast<int>(std::ceil(239.5 + kDepthFocalPx * below / depth)));
    const int first =
        std::max(0, static_cast<int>(std::ceil(319.5 + kDepthFocalPx * (right - wide / 2) / depth)));
    const int last = std::min(
        kDepthWidth - 1, static_cast<int>(std::floor(319.5 + kDepthFocalPx * (right + wide / 2) / depth)));
    for (int v = top; v < kDepthHeight; ++v) {
        for (int u = first; u <= last; ++u) frame[static_cast<std::size_t>(v) * kDepthWidth + u] = 0;
    }
    return frame;
}

// A wall 3 m ahead, so that the upper half of the image has readings.
const std::vector<Box> kRoom = {{-3.0, 3.0, 3.0, 3.1, 2.0}};

WatcherConfig with_rule(BlindRule rule) {
    WatcherConfig config;
    config.blind_rule = rule;
    return config;
}

}  // namespace

TEST(dark_stretch_rule_drives_on_over_carpet_that_stops_the_floor_share_rule) {
    const auto room = draw(kRoom);
    WatcherRig share(with_rule(BlindRule::FloorShare));
    WatcherRig dark(with_rule(BlindRule::DarkStretch));
    share.show(room, 60);
    dark.show(room, 60);
    CHECK(share.last.clear && dark.last.clear);

    int share_clear = 0, dark_clear = 0;
    double widest = 0.0;
    for (int i = 0; i < 150; ++i) {
        const auto frame = on_carpet(room, i);
        share.show(frame, 1);
        dark.show(frame, 1);
        share_clear += share.last.clear ? 1 : 0;
        dark_clear += dark.last.clear ? 1 : 0;
        widest = std::max(widest, dark.last.dark_stretch);
    }
    CHECK_EQ(share_clear, 0);  // 70% of the floor without a reading: blind, with nothing there
    CHECK(share.last.reason == reason::kFloorHidden);
    CHECK_EQ(dark_clear, 150);
    // The patch that never reads is 70 columns wide and reaches up to the
    // floor 1.0 m ahead, where 120 columns block the view.
    CHECK(widest > 0.5 && widest < 0.7);
    CHECK(!share.saw(WatcherEvent::CameraMoved) && !dark.saw(WatcherEvent::CameraMoved));
}

TEST(dark_stretch_rule_stops_for_things_too_close_to_measure) {
    struct Thing {
        double wide, tall, away, right;
    };
    const Thing things[] = {
        {0.15, 0.25, 0.30, 0.0},    // a low box: hides the floor out to about 1.2 m
        {0.30, 0.30, 0.40, 0.0},
        {0.04, 1.00, 0.30, 0.0},    // a chair leg: narrow, but dark all the way up
        {0.10, 1.00, 0.30, -0.15},  // half out of view on the left: counts double
        {0.08, 0.50, 0.30, 0.10},   // off to the right
        {0.22, 0.22, 0.30, 0.0},    // wide and low: hides the floor only out to 0.9 m
    };
    const auto room = draw(kRoom);
    for (const Thing& thing : things) {
        WatcherRig rig(with_rule(BlindRule::DarkStretch));
        rig.show(room, 60);
        for (int i = 0; i < 60; ++i) rig.show(on_carpet(room, i), 1);
        CHECK(rig.last.clear);

        // It takes one second without a reading (30 frames) to call a pixel dark.
        int frames_until_stop = -1;
        for (int i = 0; i < 45; ++i) {
            rig.show(hidden_behind(on_carpet(room, 100 + i), thing.wide, thing.tall, thing.away,
                                   thing.right),
                     1);
            if (!rig.last.clear && frames_until_stop < 0) frames_until_stop = i + 1;
        }
        CHECK(frames_until_stop >= 28 && frames_until_stop <= 31);
        CHECK(!rig.last.clear && rig.last.reason == reason::kFloorHidden);
        CHECK(rig.last.dark_stretch >= 1.0);

        // Taken away: the floor reads again and so does the watcher, at once.
        for (int i = 0; i < 5; ++i) rig.show(on_carpet(room, 200 + i), 1);
        CHECK(rig.last.clear);
    }
}

TEST(dark_stretch_rule_calls_a_mostly_covered_view_empty) {
    const auto room = draw(kRoom);
    WatcherRig rig(with_rule(BlindRule::DarkStretch));
    rig.show(room, 60);
    CHECK(rig.last.clear);
    // Something over the lens that leaves only a quarter of the image.
    auto covered = room;
    for (int v = 0; v < kDepthHeight; ++v) {
        for (int u = 160; u < kDepthWidth; ++u) covered[static_cast<std::size_t>(v) * kDepthWidth + u] = 0;
    }
    rig.show(covered, 1);
    CHECK(!rig.last.clear && rig.last.reason == reason::kImageEmpty);  // without waiting a second
    rig.show(std::vector<std::uint16_t>(room.size(), 0), 1);
    CHECK(!rig.last.clear && rig.last.reason == reason::kImageEmpty);
    rig.show(room, 1);
    CHECK(rig.last.clear);
    // A wide, tall thing right in front does the same: no second to wait.
    rig.show(hidden_behind(room, 0.25, 0.60, 0.25), 1);
    CHECK(!rig.last.clear && rig.last.reason == reason::kImageEmpty);
}

TEST(neither_blind_rule_sees_a_low_thing_right_in_front) {
    // 18 cm tall, 30 cm from the lens: only its top edge is in the image at
    // all. This is the bottle of 2026-12-24. Only the bumper finds it.
    const auto room = draw(kRoom);
    for (BlindRule rule : {BlindRule::FloorShare, BlindRule::DarkStretch}) {
        WatcherRig rig(with_rule(rule));
        rig.show(room, 60);
        rig.show(hidden_behind(room, 0.30, 0.18, 0.30), 60);
        CHECK(rig.last.clear);
    }
}

TEST(blind_rules_agree_on_a_floor_that_reads_well) {
    // On a good floor the two rules give the same answers for the same things.
    const auto room = draw(kRoom);
    for (BlindRule rule : {BlindRule::FloorShare, BlindRule::DarkStretch}) {
        WatcherRig rig(with_rule(rule));
        rig.show(room, 60);
        CHECK(rig.last.clear);
        rig.show(draw({kRoom[0], {-0.15, 0.15, 0.70, 0.90, 0.30}}), 40);
        CHECK(!rig.last.clear && rig.last.reason == reason::kObstacleAhead);
        rig.show(hidden_behind(room, 0.40, 0.30, 0.30), 40);
        CHECK(!rig.last.clear && rig.last.reason == reason::kFloorHidden);
        rig.show(room, 5);
        CHECK(rig.last.clear);
    }
}

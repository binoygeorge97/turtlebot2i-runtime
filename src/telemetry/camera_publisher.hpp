// camera_publisher.hpp
//
// What the process that owns the camera calls to share its frames. Each
// frame is copied once, straight into shared memory; nothing is sent.
//
//   tb::telemetry::CameraPublisher camera;
//   camera.open();                                   // once, at start-up
//   camera.set_floor(a, b, c);                       // once the floor is found
//   camera.set_watcher(clear, reason, nearest_mm);   // whenever it is decided
//   camera.publish_depth(depth_mm, 640, 480, 570.3); // every depth frame
//   camera.publish_colour(rgb, 640, 480);            // every colour frame
//
// Every call is safe when open() failed or the frame has an unexpected
// size: it simply does nothing. Publishing can never stop the watcher.
//
// C++17, POSIX only.

#pragma once

#include <cstdint>
#include <cstring>
#include <ctime>

#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"

namespace tb::telemetry {

class CameraPublisher {
public:
    bool open(const char* prefix = "tb") noexcept {
        const bool depth_ok = depth_.open(TopicName(prefix, "depth").c_str());
        const bool colour_ok = colour_.open(TopicName(prefix, "colour").c_str());
        return depth_ok && colour_ok;
    }

    // Floor plane in camera coordinates: y = a*z + b*x + c (x right, y up, z forward).
    void set_floor(double a, double b, double c) noexcept {
        floor_valid_ = true;
        floor_a_ = static_cast<float>(a);
        floor_b_ = static_cast<float>(b);
        floor_c_ = static_cast<float>(c);
    }

    void set_watcher(bool clear, int reason, int nearest_mm, int left_mm = 0, int right_mm = 0) noexcept {
        watcher_valid_ = true;
        watcher_clear_ = clear;
        watcher_reason_ = static_cast<std::uint8_t>(reason);
        nearest_mm_ = clamp_mm(nearest_mm);
        left_mm_ = clamp_mm(left_mm);
        right_mm_ = clamp_mm(right_mm);
    }

    void publish_depth(const std::uint16_t* mm, int width, int height, double focal_px) noexcept {
        if (mm == nullptr || width != kCameraWidth || height != kCameraHeight) return;
        const std::int64_t stamp = now_ns();
        depth_.write([&](DepthFrame& out) {
            out.stamp_ns = stamp;
            out.frame = ++depth_count_;
            out.width = static_cast<std::uint16_t>(width);
            out.height = static_cast<std::uint16_t>(height);
            out.focal_px = static_cast<float>(focal_px);
            out.floor_valid = floor_valid_ ? 1 : 0;
            out.floor_a = floor_a_;
            out.floor_b = floor_b_;
            out.floor_c = floor_c_;
            out.watcher_valid = watcher_valid_ ? 1 : 0;
            out.watcher_clear = watcher_clear_ ? 1 : 0;
            out.watcher_reason = watcher_reason_;
            out.nearest_mm = nearest_mm_;
            out.left_mm = left_mm_;
            out.right_mm = right_mm_;
            std::memcpy(out.mm, mm, sizeof(out.mm));
        });
    }

    void publish_colour(const std::uint8_t* rgb, int width, int height) noexcept {
        if (rgb == nullptr || width != kCameraWidth || height != kCameraHeight) return;
        const std::int64_t stamp = now_ns();
        colour_.write([&](ColourFrame& out) {
            out.stamp_ns = stamp;
            out.frame = ++colour_count_;
            out.width = static_cast<std::uint16_t>(width);
            out.height = static_cast<std::uint16_t>(height);
            std::memcpy(out.rgb, rgb, sizeof(out.rgb));
        });
    }

private:
    static std::int64_t now_ns() noexcept {
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
    }
    static std::uint16_t clamp_mm(int mm) noexcept {
        return static_cast<std::uint16_t>(mm < 0 ? 0 : mm > 65535 ? 65535 : mm);
    }

    ShmWriter<DepthFrame> depth_;
    ShmWriter<ColourFrame> colour_;
    std::uint32_t depth_count_ = 0;
    std::uint32_t colour_count_ = 0;
    bool floor_valid_ = false;
    float floor_a_ = 0.0F, floor_b_ = 0.0F, floor_c_ = 0.0F;
    bool watcher_valid_ = false;
    bool watcher_clear_ = false;
    std::uint8_t watcher_reason_ = 0;
    std::uint16_t nearest_mm_ = 0, left_mm_ = 0, right_mm_ = 0;
};

}  // namespace tb::telemetry

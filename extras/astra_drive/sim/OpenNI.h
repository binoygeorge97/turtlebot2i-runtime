// OpenNI.h -- NOT the real one. A stand-in for Orbbec's OpenNI SDK, just big
// enough to build astra_guard.cpp without the SDK or a camera, so the real
// watcher program can be run in simulation (see ../drive_sim.sh, "watcher").
//
// Instead of a camera it plays drawn scenes: a flat floor seen from a camera
// at a given height and tilt, with boxes standing on it. The scenes come
// from the text file named by the environment variable TB_FAKE_ASTRA, one
// line per scene, played in order at 30 frames a second; the last line
// repeats for ever:
//
//   FRAMES CAMERA_HEIGHT_M TILT_DOWN_DEG  [X0 X1 Z0 Z1 HEIGHT]...
//
// A box spans X0..X1 sideways (+ is the robot's right) and Z0..Z1 ahead, in
// metres. Like the Astra, nothing nearer than 0.6 m or further than 6 m
// gives a reading. There is no colour stream.
//
// Never install this next to the real SDK: guard_build.sh does not use it.

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace openni {

enum Status { STATUS_OK = 0, STATUS_ERROR = 1 };
enum SensorType { SENSOR_DEPTH, SENSOR_COLOR };
enum PixelFormat { PIXEL_FORMAT_DEPTH_1_MM, PIXEL_FORMAT_RGB888 };
inline const char* const ANY_DEVICE = nullptr;

namespace fake {

struct Box {
    double x0, x1, z0, z1, height;
};
struct Scene {
    int frames = 0;
    double camera_height = 0.33;
    double tilt_down_deg = 6.5;
    std::vector<Box> boxes;
};

constexpr int kW = 640;
constexpr int kH = 480;
constexpr double kFocal = 570.3;

inline std::vector<std::uint16_t> draw(const Scene& scene) {
    const double t = scene.tilt_down_deg * 3.14159265358979323846 / 180.0;
    std::vector<std::uint16_t> depth(static_cast<std::size_t>(kW) * kH, 0);
    for (int v = 0; v < kH; ++v) {
        for (int u = 0; u < kW; ++u) {
            const double cx = (u - (kW / 2 - 0.5)) / kFocal;
            const double cy = ((kH / 2 - 0.5) - v) / kFocal;
            const double dir[3] = {cx, cy * std::cos(t) - std::sin(t), cy * std::sin(t) + std::cos(t)};
            const double origin[3] = {0.0, scene.camera_height, 0.0};
            double best = 1e9;
            if (dir[1] < 0.0) best = scene.camera_height / -dir[1];
            for (const Box& b : scene.boxes) {
                const double lo[3] = {b.x0, 0.0, b.z0};
                const double hi[3] = {b.x1, b.height, b.z1};
                double near = 0.0, far = 1e9;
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
                depth[static_cast<std::size_t>(v) * kW + u] =
                    static_cast<std::uint16_t>(std::lround(best * 1000.0));
            }
        }
    }
    return depth;
}

struct Player {
    std::vector<Scene> scenes;
    std::size_t index = 0;
    int shown = 0;                       // frames of the current scene already played
    std::vector<std::uint16_t> frame;    // the current scene, drawn once
    std::chrono::steady_clock::time_point next = std::chrono::steady_clock::now();

    bool load() {
        const char* path = std::getenv("TB_FAKE_ASTRA");
        if (path == nullptr) return false;
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream words(line);
            Scene s;
            if (!(words >> s.frames >> s.camera_height >> s.tilt_down_deg)) continue;
            Box b{};
            while (words >> b.x0 >> b.x1 >> b.z0 >> b.z1 >> b.height) s.boxes.push_back(b);
            scenes.push_back(s);
        }
        if (scenes.empty()) return false;
        frame = draw(scenes[0]);
        return true;
    }
    // Waits for the next frame time and moves on to the next scene when due.
    void advance() {
        std::this_thread::sleep_until(next);
        next += std::chrono::microseconds(33333);
        if (shown >= scenes[index].frames && index + 1 < scenes.size()) {
            ++index;
            shown = 0;
            frame = draw(scenes[index]);
        }
        ++shown;
    }
};

inline Player& player() {
    static Player p;
    return p;
}

}  // namespace fake

class Device {
public:
    Status open(const char*) { return fake::player().load() ? STATUS_OK : STATUS_ERROR; }
    void close() {}
    // Orbbec's extensions (infrared gain 11, exposure 12): remembered, with
    // no effect on the drawn scenes.
    template <class T>
    Status getProperty(int id, T* value) const {
        if (id != 11 && id != 12) return STATUS_ERROR;
        *value = static_cast<T>(id == 11 ? gain_ : exposure_);
        return STATUS_OK;
    }
    template <class T>
    Status setProperty(int id, const T& value) {
        if (id != 11 && id != 12) return STATUS_ERROR;
        (id == 11 ? gain_ : exposure_) = static_cast<int>(value);
        return STATUS_OK;
    }

private:
    int gain_ = 8;
    int exposure_ = 1000;
};

class VideoMode {
public:
    void setResolution(int, int) {}
    void setFps(int) {}
    void setPixelFormat(PixelFormat) {}
};

class VideoFrameRef {
public:
    const void* getData() const { return fake::player().frame.data(); }
    int getDataSize() const { return static_cast<int>(fake::player().frame.size() * 2); }
    int getWidth() const { return fake::kW; }
    int getHeight() const { return fake::kH; }
};

class VideoStream {
public:
    Status create(Device&, SensorType type) { return type == SENSOR_DEPTH ? STATUS_OK : STATUS_ERROR; }
    Status setVideoMode(const VideoMode&) { return STATUS_OK; }
    void setMirroringEnabled(bool) {}
    Status start() { return STATUS_OK; }
    void stop() {}
    void destroy() {}
    Status readFrame(VideoFrameRef*) { return STATUS_OK; }
};

class OpenNI {
public:
    static Status initialize() { return STATUS_OK; }
    static void shutdown() {}
    static const char* getExtendedError() {
        return "stand-in OpenNI: set TB_FAKE_ASTRA to a scene file";
    }
    static Status waitForAnyStream(VideoStream**, int, int* ready, int) {
        fake::player().advance();
        *ready = 0;  // the depth stream
        return STATUS_OK;
    }
};

}  // namespace openni

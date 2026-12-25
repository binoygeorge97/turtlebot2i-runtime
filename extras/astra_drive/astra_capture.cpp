// astra_capture.cpp
//
// Proves the Orbbec Astra works through Orbbec's OpenNI2 driver, with no ROS.
// Lives next to the vendor SDK in ~/orbbec-openni, NOT in turtlebot2i-runtime.
//
// Lists every video mode the camera offers, then for depth and colour:
// streams N frames, measures the frame rate on the host clock, counts frames
// the driver skipped (gaps in its frame index), and saves one frame.
//
//   astra_capture [frames=300] [out_dir=.]

#include <OpenNI.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace openni;

namespace {

const char* format_name(PixelFormat f) {
    switch (f) {
        case PIXEL_FORMAT_DEPTH_1_MM: return "DEPTH_1_MM";
        case PIXEL_FORMAT_DEPTH_100_UM: return "DEPTH_100_UM";
        case PIXEL_FORMAT_SHIFT_9_2: return "SHIFT_9_2";
        case PIXEL_FORMAT_SHIFT_9_3: return "SHIFT_9_3";
        case PIXEL_FORMAT_RGB888: return "RGB888";
        case PIXEL_FORMAT_YUV422: return "YUV422";
        case PIXEL_FORMAT_GRAY8: return "GRAY8";
        case PIXEL_FORMAT_GRAY16: return "GRAY16";
        case PIXEL_FORMAT_JPEG: return "JPEG";
        case PIXEL_FORMAT_YUYV: return "YUYV";
        default: return "other";
    }
}

void list_modes(Device& device, SensorType type, const char* name) {
    const SensorInfo* info = device.getSensorInfo(type);
    if (info == nullptr) {
        std::printf("%s sensor: not present\n", name);
        return;
    }
    const auto& modes = info->getSupportedVideoModes();
    std::printf("%s sensor: %d modes:", name, modes.getSize());
    for (int i = 0; i < modes.getSize(); ++i) {
        std::printf(" %dx%d@%d/%s", modes[i].getResolutionX(), modes[i].getResolutionY(),
                    modes[i].getFps(), format_name(modes[i].getPixelFormat()));
    }
    std::printf("\n");
}

bool run_stream(Device& device, SensorType type, const char* name, PixelFormat format,
                int frames_wanted, const std::string& out_path) {
    if (device.getSensorInfo(type) == nullptr) return false;

    VideoStream stream;
    if (stream.create(device, type) != STATUS_OK) {
        std::printf("%s: create failed: %s\n", name, OpenNI::getExtendedError());
        return false;
    }
    VideoMode mode;
    mode.setResolution(640, 480);
    mode.setFps(30);
    mode.setPixelFormat(format);
    if (stream.setVideoMode(mode) != STATUS_OK) {
        std::printf("%s: could not set 640x480@30 %s (%s), using the default mode\n", name,
                    format_name(format), OpenNI::getExtendedError());
    }
    if (stream.start() != STATUS_OK) {
        std::printf("%s: start failed: %s\n", name, OpenNI::getExtendedError());
        return false;
    }

    using clock = std::chrono::steady_clock;
    VideoFrameRef frame;
    int got = 0, timeouts = 0, skipped = 0, last_index = -1;
    double max_gap_ms = 0.0;
    clock::time_point first, last;
    std::vector<std::uint8_t> saved;
    int saved_w = 0, saved_h = 0;

    while (got < frames_wanted && timeouts < 5) {
        VideoStream* p = &stream;
        int ready = 0;
        if (OpenNI::waitForAnyStream(&p, 1, &ready, 2000) != STATUS_OK) {
            ++timeouts;
            continue;
        }
        if (stream.readFrame(&frame) != STATUS_OK) continue;
        const auto now = clock::now();
        if (got == 0) first = now;
        else max_gap_ms = std::max(max_gap_ms,
                                   std::chrono::duration<double, std::milli>(now - last).count());
        last = now;
        if (last_index >= 0 && frame.getFrameIndex() > last_index + 1) {
            skipped += frame.getFrameIndex() - last_index - 1;
        }
        last_index = frame.getFrameIndex();
        ++got;
        if (got == std::min(frames_wanted, 60)) {  // after auto-exposure has settled
            const auto* d = static_cast<const std::uint8_t*>(frame.getData());
            saved.assign(d, d + frame.getDataSize());
            saved_w = frame.getWidth();
            saved_h = frame.getHeight();
        }
    }
    const VideoMode actual = stream.getVideoMode();
    stream.stop();
    stream.destroy();

    const double secs = std::chrono::duration<double>(last - first).count();
    std::printf("%s: mode %dx%d@%d/%s  frames=%d  fps=%.2f  skipped=%d  timeouts=%d  "
                "max gap=%.1f ms\n",
                name, actual.getResolutionX(), actual.getResolutionY(), actual.getFps(),
                format_name(actual.getPixelFormat()), got, got > 1 ? (got - 1) / secs : 0.0,
                skipped, timeouts, max_gap_ms);
    if (saved.empty()) return got > 0;

    const bool is_depth = (type == SENSOR_DEPTH);
    if (is_depth) {
        const auto* px = reinterpret_cast<const std::uint16_t*>(saved.data());
        const std::size_t n = static_cast<std::size_t>(saved_w) * saved_h;
        std::vector<std::uint16_t> valid;
        for (std::size_t i = 0; i < n; ++i) if (px[i] != 0) valid.push_back(px[i]);
        std::sort(valid.begin(), valid.end());
        if (!valid.empty()) {
            std::printf("%s: saved frame has %.1f%% valid pixels, depth min=%u median=%u max=%u "
                        "(mm), centre=%u\n",
                        name, 100.0 * valid.size() / n, valid.front(), valid[valid.size() / 2],
                        valid.back(), px[(saved_h / 2) * saved_w + saved_w / 2]);
        } else {
            std::printf("%s: saved frame has no valid pixels\n", name);
        }
    }
    // PGM (16-bit, big-endian) for depth, PPM for RGB. Both are raw and header-only.
    if (std::FILE* f = std::fopen(out_path.c_str(), "wb")) {
        if (is_depth) {
            std::fprintf(f, "P5\n%d %d\n65535\n", saved_w, saved_h);
            for (std::size_t i = 0; i + 1 < saved.size(); i += 2) {
                std::fputc(saved[i + 1], f);
                std::fputc(saved[i], f);
            }
        } else {
            std::fprintf(f, "P6\n%d %d\n255\n", saved_w, saved_h);
            std::fwrite(saved.data(), 1, saved.size(), f);
        }
        std::fclose(f);
        std::printf("%s: wrote %s\n", name, out_path.c_str());
    }
    return got > 0;
}

}  // namespace

int main(int argc, char** argv) {
    const int frames = argc > 1 ? std::atoi(argv[1]) : 300;
    const std::string out_dir = argc > 2 ? argv[2] : ".";

    if (OpenNI::initialize() != STATUS_OK) {
        std::printf("initialize failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    Array<DeviceInfo> devices;
    OpenNI::enumerateDevices(&devices);
    std::printf("devices found: %d\n", devices.getSize());
    for (int i = 0; i < devices.getSize(); ++i) {
        std::printf("  %s / %s  %04x:%04x  uri=%s\n", devices[i].getVendor(), devices[i].getName(),
                    devices[i].getUsbVendorId(), devices[i].getUsbProductId(), devices[i].getUri());
    }
    Device device;
    if (device.open(ANY_DEVICE) != STATUS_OK) {
        std::printf("open failed: %s\n", OpenNI::getExtendedError());
        OpenNI::shutdown();
        return 2;
    }
    list_modes(device, SENSOR_DEPTH, "depth");
    list_modes(device, SENSOR_COLOR, "colour");
    list_modes(device, SENSOR_IR, "ir");

    const bool depth_ok = run_stream(device, SENSOR_DEPTH, "depth", PIXEL_FORMAT_DEPTH_1_MM,
                                     frames, out_dir + "/astra_depth.pgm");
    const bool colour_ok = run_stream(device, SENSOR_COLOR, "colour", PIXEL_FORMAT_RGB888,
                                      frames, out_dir + "/astra_colour.ppm");
    std::printf("result: depth %s, colour %s\n", depth_ok ? "OK" : "FAILED",
                colour_ok ? "OK" : "not available");
    device.close();
    OpenNI::shutdown();
    return depth_ok ? 0 : 3;
}

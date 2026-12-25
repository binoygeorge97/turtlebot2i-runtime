// Does the Astra see the dark carpet better with more infrared gain or
// exposure? Prints the two settings, and can step through a list of values
// while it measures how much of the image has a depth reading. No motion,
// nothing is sent to the base, and the watcher must not be running (only one
// program can open the camera).
//
//   astra_ir                          print the infrared gain and exposure
//   astra_ir --gain 8,16,32,64        try each gain, measure, put the first value back
//   astra_ir --exposure 500,1000,...  the same for the exposure
//   astra_ir --keep                   leave the last value set instead of putting it back
//   astra_ir --out DIR                also save one depth picture per value (16-bit PGM)
//
// For each value it waits a second and then looks at 20 depth frames. It
// prints the share of pixels with a reading in the whole image, in the lower
// third (mostly floor), and in the middle of the lower third (the floor the
// robot drives over), and the median distance there, which should not move.
//
// The settings are Orbbec's extensions to OpenNI (device properties 11 and
// 12). Whether a value survives the camera being closed is not known; the
// program says what it reads back.

#include <OpenNI.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace openni;

namespace {

constexpr int kW = 640, kH = 480;
constexpr int kIrGain = 11;      // OBEXTENSION_ID_IR_GAIN
constexpr int kIrExposure = 12;  // OBEXTENSION_ID_IR_EXP

std::vector<int> numbers(const char* text) {
    std::vector<int> out;
    for (const char* p = text; *p != '\0';) {
        char* end = nullptr;
        const long v = std::strtol(p, &end, 0);
        if (end == p) break;
        out.push_back(static_cast<int>(v));
        p = *end == ',' ? end + 1 : end;
    }
    return out;
}

bool get(Device& device, int id, int& value) {
    value = 0;
    return device.getProperty(id, &value) == STATUS_OK;
}

struct Measured {
    double all = 0, lower = 0, middle = 0;  // share of pixels with a reading
    int middle_median_mm = 0;
    int frames = 0;
};

Measured measure(VideoStream& depth_stream, std::vector<std::uint16_t>& last) {
    Measured m;
    long all = 0, lower = 0, middle = 0, n_all = 0, n_lower = 0, n_middle = 0;
    std::vector<std::uint16_t> mids;
    for (int tries = 0; m.frames < 20 && tries < 60; ++tries) {
        VideoStream* streams[1] = {&depth_stream};
        int ready = -1;
        if (OpenNI::waitForAnyStream(streams, 1, &ready, 500) != STATUS_OK) continue;
        VideoFrameRef frame;
        if (depth_stream.readFrame(&frame) != STATUS_OK) continue;
        if (frame.getWidth() != kW || frame.getHeight() != kH) continue;
        std::memcpy(last.data(), frame.getData(), last.size() * 2);
        ++m.frames;
        for (int v = 0; v < kH; ++v) {
            for (int u = 0; u < kW; ++u) {
                const std::uint16_t mm = last[static_cast<std::size_t>(v) * kW + u];
                const bool in_lower = v >= 320;
                const bool in_middle = in_lower && u >= 160 && u < 480;
                ++n_all;
                n_lower += in_lower;
                n_middle += in_middle;
                if (mm == 0) continue;
                ++all;
                lower += in_lower;
                middle += in_middle;
                if (in_middle && m.frames == 20) mids.push_back(mm);
            }
        }
    }
    if (n_all > 0) {
        m.all = static_cast<double>(all) / static_cast<double>(n_all);
        m.lower = static_cast<double>(lower) / static_cast<double>(n_lower);
        m.middle = static_cast<double>(middle) / static_cast<double>(n_middle);
    }
    if (!mids.empty()) {
        std::nth_element(mids.begin(), mids.begin() + mids.size() / 2, mids.end());
        m.middle_median_mm = mids[mids.size() / 2];
    }
    return m;
}

void save(const std::string& path, const std::vector<std::uint16_t>& depth) {
    std::vector<std::uint8_t> be(depth.size() * 2);
    for (std::size_t i = 0; i < depth.size(); ++i) {
        be[2 * i] = static_cast<std::uint8_t>(depth[i] >> 8);
        be[2 * i + 1] = static_cast<std::uint8_t>(depth[i] & 0xFF);
    }
    if (std::FILE* f = std::fopen(path.c_str(), "wb")) {
        std::fputs("P5\n640 480\n65535\n", f);
        std::fwrite(be.data(), 1, be.size(), f);
        std::fclose(f);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<int> gains, exposures;
    std::string out_dir;
    bool keep = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--gain" && i + 1 < argc) gains = numbers(argv[++i]);
        else if (arg == "--exposure" && i + 1 < argc) exposures = numbers(argv[++i]);
        else if (arg == "--out" && i + 1 < argc) out_dir = argv[++i];
        else if (arg == "--keep") keep = true;
        else {
            std::fprintf(stderr, "usage: %s [--gain A,B,...] [--exposure A,B,...] [--out DIR] "
                                 "[--keep]\n", argv[0]);
            return 2;
        }
    }

    if (OpenNI::initialize() != STATUS_OK) {
        std::printf("initialize failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    Device device;
    if (device.open(ANY_DEVICE) != STATUS_OK) {
        std::printf("open failed (is the watcher still running?): %s\n",
                    OpenNI::getExtendedError());
        OpenNI::shutdown();
        return 1;
    }
    VideoStream depth_stream;
    VideoMode mode;
    mode.setResolution(kW, kH);
    mode.setFps(30);
    mode.setPixelFormat(PIXEL_FORMAT_DEPTH_1_MM);
    if (depth_stream.create(device, SENSOR_DEPTH) != STATUS_OK ||
        depth_stream.setVideoMode(mode) != STATUS_OK || depth_stream.start() != STATUS_OK) {
        std::printf("depth setup failed: %s\n", OpenNI::getExtendedError());
        return 1;
    }

    int gain0 = 0, exposure0 = 0;
    const bool have_gain = get(device, kIrGain, gain0);
    const bool have_exposure = get(device, kIrExposure, exposure0);
    std::printf("infrared gain: %s%d    exposure: %s%d\n", have_gain ? "" : "cannot be read, ",
                gain0, have_exposure ? "" : "cannot be read, ", exposure0);

    std::vector<std::uint16_t> depth(static_cast<std::size_t>(kW) * kH);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    auto report = [&](const char* what, int asked) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        (void)measure(depth_stream, depth);  // let the new setting take hold
        const Measured m = measure(depth_stream, depth);
        int gain = 0, exposure = 0;
        get(device, kIrGain, gain);
        get(device, kIrExposure, exposure);
        std::printf("%-9s %6d  (reads back gain %d, exposure %d)  with a reading: whole image "
                    "%3.0f%%, lower third %3.0f%%, its middle %3.0f%%; median distance there "
                    "%d mm; %d frames\n",
                    what, asked, gain, exposure, 100 * m.all, 100 * m.lower, 100 * m.middle,
                    m.middle_median_mm, m.frames);
        if (!out_dir.empty()) {
            char name[64];
            std::snprintf(name, sizeof(name), "/ir_%s_%05d.pgm", what, asked);
            save(out_dir + name, depth);
        }
    };
    report("as-found", 0);

    auto sweep = [&](const char* what, int id, const std::vector<int>& values, int original,
                     bool readable) {
        if (values.empty()) return;
        for (int value : values) {
            if (device.setProperty(id, value) != STATUS_OK) {
                std::printf("%s %d was refused: %s\n", what, value, OpenNI::getExtendedError());
                continue;
            }
            report(what, value);
        }
        if (keep) {
            std::printf("%s left at the last value (--keep)\n", what);
        } else if (readable) {
            const bool back = device.setProperty(id, original) == STATUS_OK;
            std::printf("%s put back to %d%s\n", what, original, back ? "" : ": REFUSED");
        } else {
            std::printf("%s could not be read at the start, so it is NOT put back; unplug the "
                        "camera to reset it\n", what);
        }
    };
    sweep("gain", kIrGain, gains, gain0, have_gain);
    sweep("exposure", kIrExposure, exposures, exposure0, have_exposure);
    if (!gains.empty() || !exposures.empty()) report("at-end", 0);

    depth_stream.stop();
    depth_stream.destroy();
    device.close();
    OpenNI::shutdown();
    return 0;
}

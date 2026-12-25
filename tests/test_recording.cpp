// Tests for src/recording: the files a recording is made of.

#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "recording/recording_writer.hpp"
#include "telemetry/jpeg_encoder.hpp"
#include "telemetry/topics.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::recording;

namespace {

// A folder under /tmp that is removed again when the test ends.
struct ScratchFolder {
    std::string path;
    explicit ScratchFolder(const char* tag) {
        path = "/tmp/tbrec_" + std::to_string(::getpid()) + "_" + tag;
        remove_all();
    }
    ~ScratchFolder() { remove_all(); }
    void remove_all() const {
        for (const char* file : {"meta.json", "meta.json.tmp", "base.csv", "frames.csv", "colour.mjpeg", "depth.u16"}) {
            ::unlink((path + "/" + file).c_str());
        }
        ::rmdir(path.c_str());
    }
};

std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> lines;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    return lines;
}

std::vector<std::string> fields_of(const std::string& line) {
    std::vector<std::string> fields;
    std::istringstream in(line);
    for (std::string field; std::getline(in, field, ',');) fields.push_back(field);
    return fields;
}

// The value in `row` under the column called `name` in `header`.
std::string column(const std::string& header, const std::string& row, const char* name) {
    const auto names = fields_of(header);
    const auto values = fields_of(row);
    for (std::size_t i = 0; i < names.size() && i < values.size(); ++i) {
        if (names[i] == name) return values[i];
    }
    return "<no such column>";
}

long file_size(const std::string& path) {
    struct stat info {};
    return ::stat(path.c_str(), &info) == 0 ? static_cast<long>(info.st_size) : -1;
}

}  // namespace

TEST(recording_subsample_takes_every_second_pixel) {
    std::vector<std::uint16_t> image(8 * 4);
    for (std::size_t i = 0; i < image.size(); ++i) image[i] = static_cast<std::uint16_t>(i);
    std::vector<std::uint16_t> half;
    subsample_depth(image.data(), 8, 4, 2, half);
    CHECK_EQ(half.size(), 8u);
    CHECK_EQ(half[0], 0);
    CHECK_EQ(half[1], 2);
    CHECK_EQ(half[3], 6);
    CHECK_EQ(half[4], 16);   // row 2, column 0
    CHECK_EQ(half[7], 22);
}

TEST(recording_refuses_an_existing_folder) {
    ScratchFolder folder("exists");
    Settings settings;
    settings.directory = folder.path;
    {
        RecordingWriter first;
        CHECK(first.open(settings));
        first.close({});
    }
    RecordingWriter second;
    CHECK(!second.open(settings));   // never write over an earlier drive
    CHECK(!second.error().empty());
}

TEST(recording_rows_carry_commands_and_point_at_the_pictures) {
    ScratchFolder folder("rows");
    Settings settings;
    settings.directory = folder.path;
    settings.name = "test";
    settings.depth = DepthMode::Half;
    RecordingWriter writer;
    CHECK(writer.open(settings));

    telemetry::BaseSample base;
    base.stamp_ns = 1'000'000'000;
    base.tick = 41;
    base.v_target_m_s = 0.125;
    base.w_target_rad_s = -0.5;
    base.v_measured_m_s = 0.11;
    base.x_m = 1.5;
    base.move_kind = 1;
    base.battery_decivolts = 156;
    writer.add_base(base);
    base.stamp_ns += 20'000'000;
    base.tick = 42;
    writer.add_base(base);

    const auto depth = std::make_unique<telemetry::DepthFrame>();
    depth->stamp_ns = 1'015'000'000;
    depth->frame = 7;
    depth->width = telemetry::kCameraWidth;
    depth->height = telemetry::kCameraHeight;
    depth->focal_px = 570.0F;
    depth->floor_valid = 1;
    depth->floor_c = -0.34F;
    depth->nearest_mm = 900;
    for (int i = 0; i < telemetry::kCameraWidth * telemetry::kCameraHeight; ++i) {
        depth->mm[i] = static_cast<std::uint16_t>(i % 5000);
    }

    // Two real JPEGs of different sizes, so the offsets mean something.
    std::vector<std::uint8_t> rgb(64 * 48 * 3, 90);
    telemetry::JpegEncoder encoder(85);
    std::vector<std::uint8_t> jpeg_a, jpeg_b;
    encoder.encode(rgb.data(), 64, 48, jpeg_a);
    for (std::size_t i = 0; i < rgb.size(); ++i) rgb[i] = static_cast<std::uint8_t>(i * 7);
    encoder.encode(rgb.data(), 64, 48, jpeg_b);
    CHECK(jpeg_a.size() != jpeg_b.size());

    writer.add_frame(1'010'000'000, 3, jpeg_a, depth.get(), &base);
    writer.add_frame(1'110'000'000, 6, jpeg_b, nullptr, nullptr);   // no depth, no drive program
    CHECK(writer.flush());

    Summary summary;
    summary.complete = true;
    summary.stop_reason = "test \"done\"";
    summary.base_samples_missed = 2;
    writer.close(summary);

    // base.csv: a header and one row per sample, with the command in it.
    const auto base_lines = lines_of(read_file(folder.path + "/base.csv"));
    CHECK_EQ(base_lines.size(), 3u);
    CHECK_EQ(fields_of(base_lines[0]).size(), fields_of(base_lines[1]).size());
    CHECK_EQ(column(base_lines[0], base_lines[1], "tick"), "41");
    CHECK_EQ(column(base_lines[0], base_lines[2], "stamp_ns"), "1020000000");
    CHECK_NEAR(std::atof(column(base_lines[0], base_lines[1], "v_cmd_m_s").c_str()), 0.125, 1e-9);
    CHECK_NEAR(std::atof(column(base_lines[0], base_lines[1], "w_cmd_rad_s").c_str()), -0.5, 1e-9);
    CHECK_EQ(column(base_lines[0], base_lines[1], "battery_dv"), "156");

    // frames.csv: where each picture is, and the command that went with it.
    const auto frame_lines = lines_of(read_file(folder.path + "/frames.csv"));
    CHECK_EQ(frame_lines.size(), 3u);
    const std::string& header = frame_lines[0];
    CHECK_EQ(fields_of(header).size(), fields_of(frame_lines[1]).size());
    CHECK_EQ(fields_of(header).size(), fields_of(frame_lines[2]).size());
    CHECK_EQ(column(header, frame_lines[1], "jpeg_offset"), "0");
    CHECK_EQ(column(header, frame_lines[1], "jpeg_bytes"), std::to_string(jpeg_a.size()));
    CHECK_EQ(column(header, frame_lines[2], "jpeg_offset"), std::to_string(jpeg_a.size()));
    CHECK_EQ(column(header, frame_lines[1], "depth_index"), "0");
    CHECK_EQ(column(header, frame_lines[2], "depth_index"), "-1");
    CHECK_EQ(column(header, frame_lines[1], "base_tick"), "42");
    CHECK_EQ(column(header, frame_lines[1], "nearest_mm"), "900");
    CHECK_NEAR(std::atof(column(header, frame_lines[1], "v_cmd_m_s").c_str()), 0.125, 1e-9);
    CHECK_EQ(column(header, frame_lines[2], "base_stamp_ns"), "0");

    // The pictures are back to back, byte for byte.
    const std::string colour = read_file(folder.path + "/colour.mjpeg");
    CHECK_EQ(colour.size(), jpeg_a.size() + jpeg_b.size());
    CHECK(std::memcmp(colour.data(), jpeg_a.data(), jpeg_a.size()) == 0);
    CHECK(std::memcmp(colour.data() + jpeg_a.size(), jpeg_b.data(), jpeg_b.size()) == 0);

    // One half-size depth image: 320x240 values, pixel (x, y) from (2x, 2y).
    const std::string depth_bytes = read_file(folder.path + "/depth.u16");
    CHECK_EQ(depth_bytes.size(), 320u * 240u * 2u);
    std::uint16_t value = 0;
    std::memcpy(&value, depth_bytes.data() + (1 * 320 + 3) * 2, 2);   // (3, 1) <- (6, 2)
    CHECK_EQ(value, static_cast<std::uint16_t>((2 * 640 + 6) % 5000));

    // meta.json says how it went, and stays valid JSON when a string has quotes.
    const std::string meta = read_file(folder.path + "/meta.json");
    CHECK(meta.find("\"format\": \"tb-recording\"") != std::string::npos);
    CHECK(meta.find("\"complete\": true") != std::string::npos);
    CHECK(meta.find("\"frames\": 2,") != std::string::npos);
    CHECK(meta.find("\"base_samples\": 2,") != std::string::npos);
    CHECK(meta.find("\"base_samples_missed\": 2,") != std::string::npos);
    CHECK(meta.find("\"focal_px\": 285.000") != std::string::npos);   // halved with the image
    CHECK(meta.find("test \\\"done\\\"") != std::string::npos);
    CHECK_EQ(file_size(folder.path + "/meta.json.tmp"), -1L);
}

TEST(recording_killed_midway_is_marked_incomplete) {
    ScratchFolder folder("killed");
    Settings settings;
    settings.directory = folder.path;
    settings.depth = DepthMode::Off;
    {
        RecordingWriter writer;
        CHECK(writer.open(settings));
        telemetry::BaseSample base;
        writer.add_base(base);
        // meta.json exists from the start and says the recording is not finished.
        const std::string meta = read_file(folder.path + "/meta.json");
        CHECK(meta.find("\"complete\": false") != std::string::npos);
        CHECK_EQ(file_size(folder.path + "/depth.u16"), -1L);   // depth off: no file
    }   // destroyed without close()
    const std::string meta = read_file(folder.path + "/meta.json");
    CHECK(meta.find("\"complete\": false") != std::string::npos);
    CHECK_EQ(lines_of(read_file(folder.path + "/base.csv")).size(), 2u);
}

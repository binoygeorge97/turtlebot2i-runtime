// recording_writer.hpp
//
// Writes one drive to disk in a layout that is easy to train from:
//
//   recordings/20261224_215500/
//   ├── meta.json       what was recorded, with which settings, and how it ended
//   ├── base.csv        one row per control tick (50 Hz): pose, measured and
//   │                   commanded speeds, sensors, what the drive program was doing
//   ├── frames.csv      one row per recorded camera frame: its time, where its
//   │                   picture and depth image are, and the base row nearest to it
//   ├── colour.mjpeg    the colour pictures, one JPEG after another
//   └── depth.u16       the depth images, raw 16-bit millimetres, one after another
//
// Why this shape:
//   * A training step needs "this picture -> this speed command". frames.csv
//     has both in one row, so a loader needs no joining to get started.
//   * Every row carries the CLOCK_MONOTONIC time its source stamped it with.
//     The drive program and the camera watcher run on the same computer, so
//     the two stamps are on the same clock and base.csv can be lined up with
//     the frames exactly, for example to predict the command 200 ms ahead.
//   * Two big files instead of one file per frame: quicker to write, to copy
//     off the robot and to upload. frames.csv says where each frame starts.
//   * Text for the small data, so a recording can be opened in a spreadsheet.
//
// The writer only appends. If the recorder is killed, everything flushed so
// far is still a valid recording; meta.json then says "complete": false.
// python/tb_recording.py reads the format (and copes with a cut-off last row).
//
// Not thread-safe: one thread calls everything.

#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "telemetry/topics.hpp"

namespace tb::recording {

inline constexpr int kFormatVersion = 1;

enum class DepthMode : std::uint8_t {
    Off,    // no depth.u16
    Half,   // every second pixel each way: 320x240, a quarter of the bytes
    Full,   // 640x480
};

struct Settings {
    std::string directory;       // created by open(); must not exist yet
    std::string name;            // shown in meta.json
    double fps = 10.0;           // camera frames per second asked for (0 = every frame)
    int jpeg_quality = 85;
    DepthMode depth = DepthMode::Half;
    std::string topic_prefix = "tb";
};

// How the recording went. The recorder fills in the parts the writer cannot
// know (missed samples, why it stopped) before close().
struct Summary {
    std::uint64_t frames = 0;
    std::uint64_t depth_frames = 0;
    std::uint64_t base_samples = 0;
    std::uint64_t base_samples_missed = 0;   // control ticks the recorder did not see
    std::uint64_t frames_late = 0;           // gaps over 1.5x the frame period
    std::uint64_t torn_reads = 0;            // frames given up on because the writer was mid-copy
    double longest_frame_gap_ms = 0.0;
    double duration_s = 0.0;
    std::uint64_t bytes_written = 0;
    std::string stop_reason = "not stopped";
    bool complete = false;
};

// The depth frame's small fields without its 600 kB of pixels.
struct DepthInfo {
    std::int64_t stamp_ns = 0;
    std::uint32_t frame = 0;
    float focal_px = 0.0F;
    bool floor_valid = false;
    float floor_a = 0.0F, floor_b = 0.0F, floor_c = 0.0F;
    bool watcher_valid = false;
    bool watcher_clear = false;
    std::uint16_t nearest_mm = 0, left_mm = 0, right_mm = 0;
};

DepthInfo info_of(const telemetry::DepthFrame& frame) noexcept;

// Picks every `step`-th pixel each way. `out` gets (width/step)*(height/step) values.
void subsample_depth(const std::uint16_t* mm, int width, int height, int step,
                     std::vector<std::uint16_t>& out);

class RecordingWriter {
public:
    RecordingWriter() = default;
    RecordingWriter(const RecordingWriter&) = delete;
    RecordingWriter& operator=(const RecordingWriter&) = delete;
    ~RecordingWriter();

    // Creates the folder and the files. False (see error()) if the folder
    // already exists or cannot be created.
    bool open(const Settings& settings);
    bool is_open() const noexcept { return base_csv_ != nullptr; }
    const std::string& error() const noexcept { return error_; }

    // One control tick.
    void add_base(const telemetry::BaseSample& sample);

    // One camera frame. `jpeg` is the encoded colour picture. `depth` is the
    // newest depth frame or nullptr if there is none (or depth is off).
    // `base` is the newest base sample or nullptr if the drive program is
    // not publishing; its columns are then left at zero.
    void add_frame(std::int64_t colour_stamp_ns, std::uint32_t colour_frame,
                   const std::vector<std::uint8_t>& jpeg, const telemetry::DepthFrame* depth,
                   const telemetry::BaseSample* base);

    // Hands buffered rows to the operating system. Call about once a second.
    // Returns false once any write has failed (disk full, folder removed).
    bool flush();

    std::uint64_t frames() const noexcept { return frames_; }
    std::uint64_t base_samples() const noexcept { return base_samples_; }
    std::uint64_t bytes_written() const noexcept { return bytes_; }

    // Writes the final meta.json and closes the files. The counts the writer
    // keeps itself (frames, samples, bytes) overwrite those in `summary`.
    void close(Summary summary);

private:
    void write_meta(const Summary& summary);

    Settings settings_;
    std::string error_;
    std::FILE* base_csv_ = nullptr;
    std::FILE* frames_csv_ = nullptr;
    std::FILE* colour_ = nullptr;
    std::FILE* depth_ = nullptr;
    std::vector<std::uint16_t> depth_scratch_;

    std::uint64_t frames_ = 0;
    std::uint64_t depth_frames_ = 0;
    std::uint64_t base_samples_ = 0;
    std::uint64_t bytes_ = 0;
    std::uint64_t colour_offset_ = 0;
    bool failed_ = false;

    // For meta.json.
    std::int64_t start_unix_ns_ = 0;
    std::int64_t start_monotonic_ns_ = 0;
    std::int64_t first_stamp_ns_ = 0;
    std::int64_t last_stamp_ns_ = 0;
    int colour_width_ = telemetry::kCameraWidth;
    int colour_height_ = telemetry::kCameraHeight;
    int depth_width_ = 0;
    int depth_height_ = 0;
    int depth_step_ = 1;
    DepthInfo camera_;          // focal length and floor, from the newest depth frame
    bool meta_has_camera_ = false;
};

}  // namespace tb::recording

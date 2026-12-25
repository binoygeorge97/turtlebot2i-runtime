#include "recording/recording_writer.hpp"

#include <sys/stat.h>

#include <cerrno>
#include <cinttypes>
#include <cstring>
#include <ctime>

namespace tb::recording {

namespace {

std::int64_t clock_ns(clockid_t id) noexcept {
    timespec ts{};
    clock_gettime(id, &ts);
    return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

// CSV rows are small and frequent: give each file a large buffer so a row
// costs a memory copy, and the disk is touched only on flush().
std::FILE* open_file(const std::string& path, std::size_t buffer_bytes) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (f != nullptr) std::setvbuf(f, nullptr, _IOFBF, buffer_bytes);
    return f;
}

const char* depth_mode_name(DepthMode mode) {
    switch (mode) {
        case DepthMode::Off: return "off";
        case DepthMode::Half: return "half";
        case DepthMode::Full: return "full";
    }
    return "off";
}

// Folder names and prefixes come from the command line: keep meta.json valid
// whatever they contain.
std::string json_text(const std::string& text) {
    std::string out;
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out;
}

}  // namespace

DepthInfo info_of(const telemetry::DepthFrame& frame) noexcept {
    DepthInfo info;
    info.stamp_ns = frame.stamp_ns;
    info.frame = frame.frame;
    info.focal_px = frame.focal_px;
    info.floor_valid = frame.floor_valid != 0;
    info.floor_a = frame.floor_a;
    info.floor_b = frame.floor_b;
    info.floor_c = frame.floor_c;
    info.watcher_valid = frame.watcher_valid != 0;
    info.watcher_clear = frame.watcher_clear != 0;
    info.nearest_mm = frame.nearest_mm;
    info.left_mm = frame.left_mm;
    info.right_mm = frame.right_mm;
    return info;
}

void subsample_depth(const std::uint16_t* mm, int width, int height, int step,
                     std::vector<std::uint16_t>& out) {
    const int out_width = width / step;
    const int out_height = height / step;
    out.resize(static_cast<std::size_t>(out_width) * static_cast<std::size_t>(out_height));
    std::uint16_t* write = out.data();
    for (int y = 0; y < out_height; ++y) {
        const std::uint16_t* row = mm + static_cast<std::size_t>(y * step) * static_cast<std::size_t>(width);
        for (int x = 0; x < out_width; ++x) *write++ = row[x * step];
    }
}

RecordingWriter::~RecordingWriter() {
    if (is_open()) {
        Summary summary;
        summary.stop_reason = "writer destroyed without close()";
        close(summary);
    }
}

bool RecordingWriter::open(const Settings& settings) {
    settings_ = settings;
    error_.clear();
    if (::mkdir(settings.directory.c_str(), 0755) != 0) {
        error_ = "cannot create " + settings.directory + ": " + std::strerror(errno);
        return false;
    }
    const std::string dir = settings.directory + "/";
    base_csv_ = open_file(dir + "base.csv", 256 * 1024);
    frames_csv_ = open_file(dir + "frames.csv", 64 * 1024);
    colour_ = open_file(dir + "colour.mjpeg", 1024 * 1024);
    if (settings.depth != DepthMode::Off) depth_ = open_file(dir + "depth.u16", 1024 * 1024);
    if (base_csv_ == nullptr || frames_csv_ == nullptr || colour_ == nullptr ||
        (settings.depth != DepthMode::Off && depth_ == nullptr)) {
        error_ = "cannot create the files in " + settings.directory + ": " + std::strerror(errno);
        for (std::FILE** f : {&base_csv_, &frames_csv_, &colour_, &depth_}) {
            if (*f != nullptr) std::fclose(*f);
            *f = nullptr;
        }
        return false;
    }

    depth_step_ = settings.depth == DepthMode::Half ? 2 : 1;
    depth_width_ = settings.depth == DepthMode::Off ? 0 : telemetry::kCameraWidth / depth_step_;
    depth_height_ = settings.depth == DepthMode::Off ? 0 : telemetry::kCameraHeight / depth_step_;
    start_unix_ns_ = clock_ns(CLOCK_REALTIME);
    start_monotonic_ns_ = clock_ns(CLOCK_MONOTONIC);

    // The column names are the format: python/tb_recording.py reads them by name.
    std::fputs("stamp_ns,tick,x_m,y_m,heading_rad,v_cmd_m_s,w_cmd_rad_s,v_meas_m_s,w_meas_rad_s,"
               "distance_m,gyro_bias_deg_s,faults_active,faults_latched,link_ok,gyro_calibrated,"
               "bumper,cliff,wheel_drop,charger,battery_dv,buttons,over_current,"
               "has_drive,move_id,move_kind,move_phase,locked,faulted,"
               "watcher_fresh,watcher_clear,nearest_mm,left_mm,right_mm,"
               "heading_error_deg,to_go\n",
               base_csv_);
    std::fputs("index,stamp_ns,colour_frame,jpeg_offset,jpeg_bytes,"
               "depth_index,depth_stamp_ns,depth_frame,watcher_clear,nearest_mm,left_mm,right_mm,"
               "base_stamp_ns,base_tick,v_cmd_m_s,w_cmd_rad_s,v_meas_m_s,w_meas_rad_s,"
               "x_m,y_m,heading_rad,move_id,move_kind,move_phase,locked,faulted\n",
               frames_csv_);

    Summary starting;
    starting.stop_reason = "still recording, or the recorder was killed";
    write_meta(starting);
    return true;
}

void RecordingWriter::add_base(const telemetry::BaseSample& s) {
    if (base_csv_ == nullptr) return;
    const int n = std::fprintf(
        base_csv_,
        "%" PRId64 ",%" PRIu64 ",%.5f,%.5f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%u,%u,%u,%u,"
        "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.3f,%.4f\n",
        s.stamp_ns, s.tick, s.x_m, s.y_m, s.heading_rad, s.v_target_m_s, s.w_target_rad_s,
        s.v_measured_m_s, s.w_measured_rad_s, s.distance_m, s.gyro_bias_deg_s,
        unsigned{s.faults_active}, unsigned{s.faults_latched}, unsigned{s.link_ok},
        unsigned{s.gyro_calibrated}, unsigned{s.bumper}, unsigned{s.cliff}, unsigned{s.wheel_drop},
        unsigned{s.charger}, unsigned{s.battery_decivolts}, unsigned{s.buttons},
        unsigned{s.over_current}, unsigned{s.has_drive}, unsigned{s.move_id}, unsigned{s.move_kind},
        unsigned{s.move_phase}, unsigned{s.locked}, unsigned{s.faulted}, unsigned{s.watcher_fresh},
        unsigned{s.watcher_clear}, unsigned{s.nearest_mm}, unsigned{s.left_mm},
        unsigned{s.right_mm}, s.heading_error_deg, s.to_go);
    if (n < 0) failed_ = true; else bytes_ += static_cast<std::uint64_t>(n);
    ++base_samples_;
}

void RecordingWriter::add_frame(std::int64_t colour_stamp_ns, std::uint32_t colour_frame,
                                const std::vector<std::uint8_t>& jpeg,
                                const telemetry::DepthFrame* depth,
                                const telemetry::BaseSample* base) {
    if (frames_csv_ == nullptr) return;

    if (std::fwrite(jpeg.data(), 1, jpeg.size(), colour_) != jpeg.size()) failed_ = true;
    bytes_ += jpeg.size();

    std::int64_t depth_index = -1;
    DepthInfo info;
    if (depth != nullptr) {
        info = info_of(*depth);
        camera_ = info;
        if (depth_ != nullptr && depth->width == telemetry::kCameraWidth &&
            depth->height == telemetry::kCameraHeight) {
            const std::uint16_t* pixels = depth->mm;
            std::size_t count = static_cast<std::size_t>(depth_width_) * static_cast<std::size_t>(depth_height_);
            if (depth_step_ != 1) {
                subsample_depth(depth->mm, depth->width, depth->height, depth_step_, depth_scratch_);
                pixels = depth_scratch_.data();
            }
            if (std::fwrite(pixels, sizeof(std::uint16_t), count, depth_) != count) failed_ = true;
            bytes_ += count * sizeof(std::uint16_t);
            depth_index = static_cast<std::int64_t>(depth_frames_++);
        }
    }

    static const telemetry::BaseSample kNoBase{};
    const telemetry::BaseSample& b = base != nullptr ? *base : kNoBase;
    const int n = std::fprintf(
        frames_csv_,
        "%" PRIu64 ",%" PRId64 ",%u,%" PRIu64 ",%zu,%" PRId64 ",%" PRId64 ",%u,%u,%u,%u,%u,"
        "%" PRId64 ",%" PRIu64 ",%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%u,%u,%u,%u,%u\n",
        frames_, colour_stamp_ns, colour_frame, colour_offset_, jpeg.size(), depth_index,
        info.stamp_ns, info.frame, unsigned{info.watcher_clear}, unsigned{info.nearest_mm},
        unsigned{info.left_mm}, unsigned{info.right_mm}, b.stamp_ns, b.tick, b.v_target_m_s,
        b.w_target_rad_s, b.v_measured_m_s, b.w_measured_rad_s, b.x_m, b.y_m, b.heading_rad,
        unsigned{b.move_id}, unsigned{b.move_kind}, unsigned{b.move_phase}, unsigned{b.locked},
        unsigned{b.faulted});
    if (n < 0) failed_ = true; else bytes_ += static_cast<std::uint64_t>(n);

    colour_offset_ += jpeg.size();
    if (frames_ == 0) first_stamp_ns_ = colour_stamp_ns;
    last_stamp_ns_ = colour_stamp_ns;
    ++frames_;

    // The focal length and the floor arrive with the first depth frame:
    // put them in meta.json now, in case the recorder never gets to close().
    if (depth != nullptr && !meta_has_camera_) {
        meta_has_camera_ = true;
        Summary so_far;
        so_far.stop_reason = "still recording, or the recorder was killed";
        write_meta(so_far);
    }
}

bool RecordingWriter::flush() {
    for (std::FILE* f : {base_csv_, frames_csv_, colour_, depth_}) {
        if (f != nullptr && std::fflush(f) != 0) failed_ = true;
    }
    return !failed_;
}

void RecordingWriter::close(Summary summary) {
    if (!is_open()) return;
    flush();
    summary.complete = summary.complete && !failed_;
    write_meta(summary);
    for (std::FILE** f : {&base_csv_, &frames_csv_, &colour_, &depth_}) {
        if (*f != nullptr) std::fclose(*f);
        *f = nullptr;
    }
}

void RecordingWriter::write_meta(const Summary& summary) {
    // Written to a temporary file and renamed, so a reader never sees half of it.
    const std::string path = settings_.directory + "/meta.json";
    const std::string tmp = path + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (f == nullptr) {
        failed_ = true;
        return;
    }
    char started[32] = "";
    const std::time_t seconds = static_cast<std::time_t>(start_unix_ns_ / 1'000'000'000);
    std::tm utc{};
    gmtime_r(&seconds, &utc);
    std::strftime(started, sizeof(started), "%Y-%m-%dT%H:%M:%SZ", &utc);
    const double span_s = frames_ > 1 ? static_cast<double>(last_stamp_ns_ - first_stamp_ns_) * 1e-9 : 0.0;

    std::fprintf(f, "{\n");
    std::fprintf(f, "  \"format\": \"tb-recording\",\n");
    std::fprintf(f, "  \"format_version\": %d,\n", kFormatVersion);
    std::fprintf(f, "  \"name\": \"%s\",\n", json_text(settings_.name).c_str());
    std::fprintf(f, "  \"started_utc\": \"%s\",\n", started);
    std::fprintf(f, "  \"start_unix_ns\": %" PRId64 ",\n", start_unix_ns_);
    std::fprintf(f, "  \"start_monotonic_ns\": %" PRId64 ",\n", start_monotonic_ns_);
    std::fprintf(f, "  \"topic_prefix\": \"%s\",\n", json_text(settings_.topic_prefix).c_str());
    std::fprintf(f, "  \"clock\": \"every stamp_ns is CLOCK_MONOTONIC on the robot's computer\",\n");
    std::fprintf(f, "  \"colour\": {\"file\": \"colour.mjpeg\", \"width\": %d, \"height\": %d, "
                    "\"fps_asked\": %.3f, \"jpeg_quality\": %d},\n",
                 colour_width_, colour_height_, settings_.fps, settings_.jpeg_quality);
    std::fprintf(f, "  \"depth\": {\"mode\": \"%s\", \"file\": %s, \"width\": %d, \"height\": %d, "
                    "\"step\": %d, \"dtype\": \"<u2\", \"unit\": \"mm, 0 = no reading\", \"focal_px\": %.3f},\n",
                 depth_mode_name(settings_.depth),
                 settings_.depth == DepthMode::Off ? "null" : "\"depth.u16\"", depth_width_,
                 depth_height_, depth_step_,
                 static_cast<double>(camera_.focal_px) / static_cast<double>(depth_step_));
    std::fprintf(f, "  \"floor\": {\"valid\": %s, \"a\": %.6f, \"b\": %.6f, \"c\": %.6f, "
                    "\"meaning\": \"camera coordinates, metres: y_up = a*z_forward + b*x_right + c\"},\n",
                 camera_.floor_valid ? "true" : "false", static_cast<double>(camera_.floor_a),
                 static_cast<double>(camera_.floor_b), static_cast<double>(camera_.floor_c));
    std::fprintf(f, "  \"base\": {\"file\": \"base.csv\", \"rate_hz\": 50},\n");
    std::fprintf(f, "  \"frames_file\": \"frames.csv\",\n");
    std::fprintf(f, "  \"complete\": %s,\n", summary.complete ? "true" : "false");
    std::fprintf(f, "  \"stop_reason\": \"%s\",\n", json_text(summary.stop_reason).c_str());
    std::fprintf(f, "  \"duration_s\": %.3f,\n", summary.duration_s);
    std::fprintf(f, "  \"frames\": %" PRIu64 ",\n", frames_);
    std::fprintf(f, "  \"frames_span_s\": %.3f,\n", span_s);
    std::fprintf(f, "  \"depth_frames\": %" PRIu64 ",\n", depth_frames_);
    std::fprintf(f, "  \"base_samples\": %" PRIu64 ",\n", base_samples_);
    std::fprintf(f, "  \"base_samples_missed\": %" PRIu64 ",\n", summary.base_samples_missed);
    std::fprintf(f, "  \"frames_late\": %" PRIu64 ",\n", summary.frames_late);
    std::fprintf(f, "  \"longest_frame_gap_ms\": %.1f,\n", summary.longest_frame_gap_ms);
    std::fprintf(f, "  \"torn_reads\": %" PRIu64 ",\n", summary.torn_reads);
    std::fprintf(f, "  \"bytes_written\": %" PRIu64 "\n", bytes_);
    std::fprintf(f, "}\n");
    if (std::fclose(f) != 0 || std::rename(tmp.c_str(), path.c_str()) != 0) failed_ = true;
}

}  // namespace tb::recording

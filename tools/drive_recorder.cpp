// drive_recorder.cpp
//
// Saves a drive to disk for training: the camera's pictures and depth, the
// wheel and gyro data, and the speed commands that were sent, all with
// timestamps on one clock. See docs/recording.md and
// src/recording/recording_writer.hpp for what the files look like.
//
//   ./build/drive_recorder                 record until Ctrl-C
//   ./build/drive_recorder --seconds 60    record one minute
//
// It is a spectator, like the viewer bridge: a separate, low-priority process
// that maps the shared-memory topics read-only. It can start, stop or crash
// without the drive program or the obstacle watcher noticing, and it runs
// alongside the viewer.
//
//   drive program ──▶ /tb_base_log  (the last 20 s of control ticks) ─┐
//   Astra watcher ──▶ /tb_colour    (the newest picture) ── JPEG ─────┼──▶ files
//                     /tb_depth     (the newest depth image) ─────────┘
//
// Nothing may go missing unnoticed, and the two kinds of data need different
// care:
//   * Base data must be complete: every control tick, 50 a second. A topic
//     that holds only the newest value cannot promise that (two ticks
//     published close together, or a reader busy compressing a picture, and
//     one is gone). So the drive program also keeps a short history
//     (shm_history.hpp), and the recorder reads everything since its last
//     look. It would have to stall for 20 seconds to lose a tick, and it
//     counts them if it does.
//   * Camera frames are recorded at --fps (10 by default, of the camera's
//     30), so skipping frames is intended and there is time to compress each
//     one. A frame that came late is counted, and every frame keeps the time
//     the camera process stamped it with, so late never means mislabelled.
//
//   drive_recorder [--out recordings] [--name NAME] [--fps 10] [--jpeg-quality 85]
//                  [--depth half|full|off] [--seconds N] [--min-free-gb 2]
//                  [--cpu N] [--prefix tb]

#include <sched.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <string>
#include <vector>

#include "core/clock.hpp"
#include "recording/recording_writer.hpp"
#include "telemetry/jpeg_encoder.hpp"
#include "telemetry/shm_history.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"

using namespace tb;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_stop(int) { g_stop = 1; }

struct Options {
    std::string out = "recordings";
    std::string name;            // default: the date and time
    std::string prefix = "tb";
    double fps = 10.0;
    int jpeg_quality = 85;
    recording::DepthMode depth = recording::DepthMode::Half;
    double seconds = 0.0;        // 0 = until stopped
    double min_free_gb = 2.0;
    int cpu = -1;
};

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (arg == "--out" && (v = value())) o.out = v;
        else if (arg == "--name" && (v = value())) o.name = v;
        else if (arg == "--prefix" && (v = value())) o.prefix = v;
        else if (arg == "--fps" && (v = value())) o.fps = std::atof(v);
        else if (arg == "--jpeg-quality" && (v = value())) o.jpeg_quality = std::atoi(v);
        else if (arg == "--seconds" && (v = value())) o.seconds = std::atof(v);
        else if (arg == "--min-free-gb" && (v = value())) o.min_free_gb = std::atof(v);
        else if (arg == "--cpu" && (v = value())) o.cpu = std::atoi(v);
        else if (arg == "--depth" && (v = value())) {
            const std::string mode = v;
            if (mode == "half") o.depth = recording::DepthMode::Half;
            else if (mode == "full") o.depth = recording::DepthMode::Full;
            else if (mode == "off") o.depth = recording::DepthMode::Off;
            else return false;
        } else return false;
    }
    return o.fps >= 0.0 && o.jpeg_quality >= 1 && o.jpeg_quality <= 100 && o.seconds >= 0.0 &&
           o.name.find('/') == std::string::npos;
}

double cpu_seconds_used() {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
           static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) * 1e-6;
}

double free_gb(const std::string& path) {
    struct statvfs info {};
    if (statvfs(path.c_str(), &info) != 0) return -1.0;
    return static_cast<double>(info.f_bavail) * static_cast<double>(info.f_frsize) / 1e9;
}

std::string time_name() {
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char text[32];
    std::strftime(text, sizeof(text), "%Y%m%d_%H%M%S", &local);
    return text;
}

void sleep_ms(long ms) {
    timespec ts{0, ms * 1'000'000L};
    clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);
}

// ---- Base data -------------------------------------------------------------------

// Every base sample since the last look, from the drive program's history
// topic. A drive program built before that topic existed only publishes its
// newest sample; the recorder then falls back to watching that, which can
// miss ticks, and says so.
class BaseSource {
public:
    explicit BaseSource(const std::string& prefix)
        : history_name_(telemetry::TopicName(prefix.c_str(), "base_log").c_str()),
          newest_name_(telemetry::TopicName(prefix.c_str(), "base").c_str()) {}

    // Call now and then until attached().
    void try_open() {
        if (history_.is_open()) return;
        if (history_.open(history_name_.c_str())) {
            if (newest_.is_open()) std::printf("the drive program now keeps a history: no more missed ticks\n");
            newest_.close();
            return;
        }
        if (!newest_.is_open() && newest_.open(newest_name_.c_str())) {
            newest_writes_ = newest_.writes();
            std::printf("note: %s exists but %s does not. The drive program is an older build;\n"
                        "      rebuild and restart it, or some control ticks will be missed.\n",
                        newest_name_.c_str(), history_name_.c_str());
        }
    }

    bool attached() const { return history_.is_open() || newest_.is_open(); }
    bool complete() const { return history_.is_open(); }
    const std::string& newest_name() const { return newest_name_; }

    // Calls take(sample) for every new sample, oldest first.
    template <typename Take>
    void read(Take&& take) {
        const auto accept = [&](const telemetry::BaseSample& sample) {
            if (have_last_ && sample.tick == last_.tick && sample.stamp_ns == last_.stamp_ns) return;
            if (have_last_ && sample.tick < last_.tick) ++restarts_;
            else if (have_last_ && !history_.is_open() && sample.tick > last_.tick + 1) {
                missed_ += sample.tick - last_.tick - 1;
            }
            last_ = sample;
            have_last_ = true;
            take(sample);
        };
        if (history_.is_open()) {
            missed_ += history_.read_new(accept);
        } else if (newest_.is_open()) {
            const std::uint64_t writes = newest_.writes();
            telemetry::BaseSample sample;
            if (writes != newest_writes_ && newest_.load(sample)) {
                newest_writes_ = writes;
                accept(sample);
            }
        }
    }

    // The newest sample read so far, or nullptr.
    const telemetry::BaseSample* last() const { return have_last_ ? &last_ : nullptr; }
    std::uint64_t missed() const { return missed_; }
    std::uint64_t restarts() const { return restarts_; }

private:
    std::string history_name_, newest_name_;
    telemetry::ShmHistoryReader<telemetry::BaseSample, telemetry::kBaseHistory> history_;
    telemetry::ShmReader<telemetry::BaseSample> newest_;
    std::uint64_t newest_writes_ = 0;
    telemetry::BaseSample last_;
    bool have_last_ = false;
    std::uint64_t missed_ = 0;
    std::uint64_t restarts_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: %s [--out recordings] [--name NAME] [--fps 10] [--jpeg-quality 85]\n"
                     "          [--depth half|full|off] [--seconds N] [--min-free-gb 2]\n"
                     "          [--cpu N] [--prefix tb]\n"
                     "  --fps 0 records every camera frame.\n", argv[0]);
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);

    if (options.name.empty()) options.name = time_name();
    if (::mkdir(options.out.c_str(), 0755) != 0 && errno != EEXIST) {
        std::fprintf(stderr, "cannot create %s: %s\n", options.out.c_str(), std::strerror(errno));
        return 1;
    }
    const double free_at_start = free_gb(options.out);
    if (free_at_start >= 0.0 && free_at_start < options.min_free_gb) {
        std::fprintf(stderr, "only %.1f GB free in %s, and --min-free-gb is %.1f: not recording\n",
                     free_at_start, options.out.c_str(), options.min_free_gb);
        return 1;
    }

    recording::Settings settings;
    settings.directory = options.out + "/" + options.name;
    settings.name = options.name;
    settings.fps = options.fps;
    settings.jpeg_quality = options.jpeg_quality;
    settings.depth = options.depth;
    settings.topic_prefix = options.prefix;
    recording::RecordingWriter writer;
    if (!writer.open(settings)) {
        std::fprintf(stderr, "%s\n", writer.error().c_str());
        return 1;
    }

    // Stay out of the robot's way: lowest ordinary priority, and optionally
    // one fixed core (use one the control thread is not on).
    if (options.cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(options.cpu, &set);
        if (sched_setaffinity(0, sizeof(set), &set) != 0) std::printf("could not pin to cpu %d\n", options.cpu);
    }
    if (nice(10) == -1) { /* not important */ }

    BaseSource base(options.prefix);
    telemetry::ShmReader<telemetry::ColourFrame> colour_reader;
    telemetry::ShmReader<telemetry::DepthFrame> depth_reader;
    const telemetry::TopicName colour_topic(options.prefix.c_str(), "colour");
    const telemetry::TopicName depth_topic(options.prefix.c_str(), "depth");
    // Camera frames are 0.6 and 0.9 MB: on the heap, not the stack.
    const auto colour = std::make_unique<telemetry::ColourFrame>();
    const auto depth = std::make_unique<telemetry::DepthFrame>();
    telemetry::JpegEncoder encoder(options.jpeg_quality);
    std::vector<std::uint8_t> jpeg;
    jpeg.reserve(512 * 1024);

    std::printf("recording to %s  (%.0f frames/s, depth %s, %.1f GB free)\n", settings.directory.c_str(),
                options.fps, options.depth == recording::DepthMode::Off ? "off" :
                options.depth == recording::DepthMode::Half ? "320x240" : "640x480", free_at_start);
    std::printf("stop with Ctrl-C%s\n", options.seconds > 0.0 ? " or wait for --seconds" : "");

    recording::Summary summary;
    summary.stop_reason = "stopped by the user";
    // 0 = every frame. Otherwise take a frame once this long has passed since
    // the last one taken, less a margin so that "every third frame" does not
    // become "every fourth" when a frame arrives a little early.
    const core::TimeNs period_ns = options.fps > 0.0 ? static_cast<core::TimeNs>(1e9 / options.fps) : 0;
    const core::TimeNs margin_ns = std::min<core::TimeNs>(15 * core::kNsPerMs, period_ns / 4);
    const double late_gap_ms = 1.5 * std::max(core::ns_to_ms(period_ns), 1000.0 / 30.0);

    const core::TimeNs start = core::now_ns();
    core::TimeNs next_open = start;
    core::TimeNs next_flush = start + core::kNsPerSec;
    core::TimeNs next_report = start + 5 * core::kNsPerSec;
    core::TimeNs last_taken_stamp = 0;
    std::uint64_t colour_seen = 0;
    double cpu_at_report = cpu_seconds_used();
    core::TimeNs time_at_report = start;
    std::uint64_t bytes_at_report = 0;
    double encode_ms_total = 0.0, encode_ms_worst = 0.0;
    bool warned_no_camera = false, warned_no_base = false;

    while (!g_stop) {
        const core::TimeNs now = core::now_ns();
        if (options.seconds > 0.0 && now - start >= static_cast<core::TimeNs>(options.seconds * 1e9)) {
            summary.stop_reason = "reached --seconds";
            break;
        }

        // ---- Attach to whatever is publishing (again every second until it is there) ----
        if (now >= next_open) {
            next_open = now + core::kNsPerSec;
            if (!colour_reader.is_open() && colour_reader.open(colour_topic.c_str())) {
                colour_seen = colour_reader.writes();
            }
            if (!depth_reader.is_open()) depth_reader.open(depth_topic.c_str());
            base.try_open();
            if (now - start > 3 * core::kNsPerSec) {
                if (!colour_reader.is_open() && !warned_no_camera) {
                    warned_no_camera = true;
                    std::printf("note: no camera frames yet (%s does not exist). Is the watcher running?\n",
                                colour_topic.c_str());
                }
                if (!base.attached() && !warned_no_base) {
                    warned_no_base = true;
                    std::printf("note: no base data yet (%s does not exist). Is the drive program running?\n",
                                base.newest_name().c_str());
                }
            }
        }

        // ---- Every control tick since the last look ----
        base.read([&](const telemetry::BaseSample& sample) { writer.add_base(sample); });

        // ---- A camera frame, if a new one is due ----
        if (colour_reader.is_open()) {
            const std::uint64_t writes = colour_reader.writes();
            const bool is_new = writes != colour_seen;
            const bool due = period_ns == 0 || last_taken_stamp == 0 ||
                             now - last_taken_stamp >= period_ns - margin_ns;
            if (is_new) colour_seen = writes;
            if (is_new && due) {
                if (!colour_reader.load(*colour) || colour->width != telemetry::kCameraWidth ||
                    colour->height != telemetry::kCameraHeight) {
                    ++summary.torn_reads;
                } else {
                    const bool have_depth = options.depth != recording::DepthMode::Off &&
                                            depth_reader.is_open() && depth_reader.load(*depth);
                    // The base sample stored with the frame is the newest
                    // one at this moment, at most one tick (20 ms) old.
                    base.read([&](const telemetry::BaseSample& sample) { writer.add_base(sample); });

                    const core::TimeNs encode_start = core::now_ns();
                    encoder.encode(colour->rgb, colour->width, colour->height, jpeg);
                    const double encode_ms = core::ns_to_ms(core::now_ns() - encode_start);
                    encode_ms_total += encode_ms;
                    encode_ms_worst = std::max(encode_ms_worst, encode_ms);

                    if (last_taken_stamp != 0) {
                        const double gap_ms = core::ns_to_ms(colour->stamp_ns - last_taken_stamp);
                        summary.longest_frame_gap_ms = std::max(summary.longest_frame_gap_ms, gap_ms);
                        if (gap_ms > late_gap_ms) ++summary.frames_late;
                    }
                    last_taken_stamp = colour->stamp_ns;
                    writer.add_frame(colour->stamp_ns, colour->frame, jpeg, have_depth ? depth.get() : nullptr,
                                     base.last());
                }
            }
        }

        // ---- Housekeeping ----
        if (now >= next_flush) {
            next_flush = now + core::kNsPerSec;
            if (!writer.flush()) {
                summary.stop_reason = "a write failed (disk full?)";
                std::printf("stopping: %s\n", summary.stop_reason.c_str());
                break;
            }
            const double free_now = free_gb(options.out);
            if (free_now >= 0.0 && free_now < options.min_free_gb) {
                summary.stop_reason = "disk space fell below --min-free-gb";
                std::printf("stopping: %s (%.1f GB left)\n", summary.stop_reason.c_str(), free_now);
                break;
            }
        }
        if (now >= next_report) {
            const double cpu = cpu_seconds_used();
            const double seconds = static_cast<double>(now - time_at_report) * 1e-9;
            std::printf("%6.0f s  frames %llu (late %llu)  base %llu (missed %llu)  %.2f MB/s  "
                        "cpu %.0f%% of one core  jpeg %.1f ms\n",
                        static_cast<double>(now - start) * 1e-9,
                        static_cast<unsigned long long>(writer.frames()),
                        static_cast<unsigned long long>(summary.frames_late),
                        static_cast<unsigned long long>(writer.base_samples()),
                        static_cast<unsigned long long>(base.missed()),
                        static_cast<double>(writer.bytes_written() - bytes_at_report) / 1e6 / seconds,
                        100.0 * (cpu - cpu_at_report) / seconds,
                        writer.frames() > 0 ? encode_ms_total / static_cast<double>(writer.frames()) : 0.0);
            cpu_at_report = cpu;
            time_at_report = now;
            bytes_at_report = writer.bytes_written();
            next_report = now + 5 * core::kNsPerSec;
        }

        sleep_ms(2);
    }

    // Whatever arrived while the last frame was being written, then finish.
    base.read([&](const telemetry::BaseSample& sample) { writer.add_base(sample); });

    summary.base_samples_missed = base.missed();
    summary.duration_s = static_cast<double>(core::now_ns() - start) * 1e-9;
    summary.complete = true;
    const std::uint64_t frames = writer.frames();
    const std::uint64_t samples = writer.base_samples();
    const std::uint64_t bytes = writer.bytes_written();
    writer.close(summary);

    std::printf("\nsaved %s\n", settings.directory.c_str());
    std::printf("  %.1f s, %.1f MB, %s\n", summary.duration_s, static_cast<double>(bytes) / 1e6,
                summary.stop_reason.c_str());
    std::printf("  camera frames %llu, late %llu, longest gap %.0f ms, jpeg %.1f ms mean / %.1f ms worst\n",
                static_cast<unsigned long long>(frames), static_cast<unsigned long long>(summary.frames_late),
                summary.longest_frame_gap_ms, frames > 0 ? encode_ms_total / static_cast<double>(frames) : 0.0,
                encode_ms_worst);
    std::printf("  base samples %llu, missed %llu%s\n", static_cast<unsigned long long>(samples),
                static_cast<unsigned long long>(summary.base_samples_missed),
                base.restarts() > 0 ? "  (the drive program restarted during the recording)" : "");
    if (frames == 0) std::printf("  no camera frames were recorded: the watcher was not publishing\n");
    if (samples == 0) std::printf("  no base samples were recorded: the drive program was not publishing\n");
    return 0;
}

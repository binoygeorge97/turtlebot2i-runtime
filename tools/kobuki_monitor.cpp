// kobuki_monitor.cpp
//
// Listens to the Kobuki and prints what it says. It never sends anything:
// the serial port is opened read-only, so the wheels cannot move because of
// this program. Use it to check the cable, the parser and the sensors before
// running anything that drives.
//
//   kobuki_monitor [--port /dev/ttyUSB0] [--seconds N] [--record FILE]
//
//   --seconds N    stop after N seconds (default: run until Ctrl-C)
//   --record FILE  also write every raw byte received to FILE, for tests
//
// It prints one status line per second and a summary at the end.

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <string>

#include "core/clock.hpp"
#include "core/latency_histogram.hpp"
#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/protocol.hpp"
#include "drivers/kobuki/serial_port.hpp"

namespace {

using namespace tb;

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

const char* charger_name(std::uint8_t state) {
    switch (state) {
        case kobuki::charger::kDischarging: return "on battery";
        case kobuki::charger::kDockingCharged: return "dock, charged";
        case kobuki::charger::kDockingCharging: return "dock, charging";
        case kobuki::charger::kAdapterCharged: return "adapter, charged";
        case kobuki::charger::kAdapterCharging: return "adapter, charging";
        default: return "unknown";
    }
}

void print_status(double t, const kobuki::Feedback& fb) {
    const auto& b = fb.basic;
    std::printf("%6.1fs  enc L=%5u R=%5u  bump=%u%u%u cliff=%u%u%u drop=%u%u  "
                "yaw=%7.2f deg  %4.1f V (%s)",
                t, b.left_encoder, b.right_encoder,
                (b.bumper & kobuki::bumper::kLeft) ? 1 : 0,
                (b.bumper & kobuki::bumper::kCenter) ? 1 : 0,
                (b.bumper & kobuki::bumper::kRight) ? 1 : 0,
                (b.cliff & kobuki::cliff::kLeft) ? 1 : 0,
                (b.cliff & kobuki::cliff::kCenter) ? 1 : 0,
                (b.cliff & kobuki::cliff::kRight) ? 1 : 0,
                (b.wheel_drop & kobuki::wheel_drop::kLeft) ? 1 : 0,
                (b.wheel_drop & kobuki::wheel_drop::kRight) ? 1 : 0,
                fb.inertial.angle_centideg / 100.0,
                b.battery_decivolts / 10.0, charger_name(b.charger));
    if (fb.has_cliff_adc) {
        std::printf("  cliff adc L=%u C=%u R=%u",
                    fb.cliff_adc.left, fb.cliff_adc.center, fb.cliff_adc.right);
    }
    std::printf("  rate=%+.2f deg/s", fb.inertial.angle_rate_centideg / 100.0);
    if (fb.has_raw_gyro && fb.raw_gyro.sample_count > 0) {
        const auto& g = fb.raw_gyro.samples[0];
        std::printf("  raw gyro x%u [%+.2f %+.2f %+.2f] deg/s", fb.raw_gyro.sample_count,
                    g.x * kobuki::kGyroDegPerSecPerDigit, g.y * kobuki::kGyroDegPerSecPerDigit,
                    g.z * kobuki::kGyroDegPerSecPerDigit);
    }
    std::printf("\n");
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
    std::string port_path = "/dev/ttyUSB0";
    std::string record_path;
    double seconds = 0.0;  // 0 = until Ctrl-C
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port_path = argv[++i];
        else if (arg == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (arg == "--record" && i + 1 < argc) record_path = argv[++i];
        else {
            std::fprintf(stderr, "usage: %s [--port PATH] [--seconds N] [--record FILE]\n",
                         argv[0]);
            return 2;
        }
    }

    kobuki::SerialPort port;
    if (const auto s = port.open(port_path, kobuki::SerialPort::Access::ReadOnly); !s.ok) {
        std::fprintf(stderr, "error: %s\n", s.message.c_str());
        return 1;
    }
    std::FILE* record = nullptr;
    if (!record_path.empty()) {
        record = std::fopen(record_path.c_str(), "wb");
        if (record == nullptr) {
            std::perror(record_path.c_str());
            return 1;
        }
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::fprintf(stderr, "listening on %s (read-only)\n", port_path.c_str());

    kobuki::FrameParser parser;
    core::LatencyHistogram packet_period;
    std::array<std::uint8_t, 256> rx{};
    std::array<std::uint64_t, 256> id_counts{};
    std::uint64_t bytes = 0;
    std::uint64_t packets_without_basic = 0;
    std::uint64_t bad_sizes = 0;
    std::uint64_t base_clock_gaps = 0;  // packets whose stamp is not +20 ms
    bool have_stamp = false;
    std::uint16_t last_stamp = 0;

    const core::TimeNs start = core::now_ns();
    core::TimeNs last_packet = 0;
    core::TimeNs next_print = start + core::kNsPerSec;

    while (!g_stop) {
        const long n = port.read_some(rx, 100);
        const core::TimeNs now = core::now_ns();
        if (n < 0) {
            std::fprintf(stderr, "error: serial port closed or unplugged\n");
            break;
        }
        if (record != nullptr && n > 0) {
            std::fwrite(rx.data(), 1, static_cast<std::size_t>(n), record);
        }
        bytes += static_cast<std::uint64_t>(n);

        for (long i = 0; i < n; ++i) {
            if (!parser.push(rx[static_cast<std::size_t>(i)])) continue;

            const auto payload = parser.payload();
            for (std::size_t k = 0; k + 2 <= payload.size(); k += 2 + payload[k + 1]) {
                ++id_counts[payload[k]];
            }
            const kobuki::Feedback fb = kobuki::decode_feedback(payload);
            bad_sizes += fb.bad_size_subpayloads;
            if (!fb.has_basic) {
                ++packets_without_basic;
                continue;
            }
            if (last_packet != 0) packet_period.record(now - last_packet);
            last_packet = now;
            if (have_stamp &&
                static_cast<std::uint16_t>(fb.basic.timestamp_ms - last_stamp) != 20) {
                ++base_clock_gaps;
            }
            have_stamp = true;
            last_stamp = fb.basic.timestamp_ms;

            if (now >= next_print) {
                print_status(static_cast<double>(now - start) / core::kNsPerSec, fb);
                next_print += core::kNsPerSec;
            }
        }
        if (seconds > 0.0 && now - start >= static_cast<core::TimeNs>(seconds * core::kNsPerSec)) {
            break;
        }
    }
    if (record != nullptr) std::fclose(record);

    const double elapsed = static_cast<double>(core::now_ns() - start) / core::kNsPerSec;
    std::printf("\n--- summary ---\n");
    std::printf("%.2f s, %llu bytes, %llu packets ok (%.1f Hz), %llu checksum errors\n",
                elapsed, static_cast<unsigned long long>(bytes),
                static_cast<unsigned long long>(parser.frames_ok()),
                static_cast<double>(parser.frames_ok()) / elapsed,
                static_cast<unsigned long long>(parser.checksum_errors()));
    std::printf("packets without sensor block: %llu, wrong-size blocks: %llu, "
                "base clock steps other than 20 ms: %llu\n",
                static_cast<unsigned long long>(packets_without_basic),
                static_cast<unsigned long long>(bad_sizes),
                static_cast<unsigned long long>(base_clock_gaps));
    std::printf("blocks seen (id:count):");
    for (std::size_t id = 0; id < id_counts.size(); ++id) {
        if (id_counts[id] != 0) {
            std::printf(" %zu:%llu", id, static_cast<unsigned long long>(id_counts[id]));
        }
    }
    std::printf("\n");
    packet_period.print("packet period (host clock)");
    return 0;
}

// teleop_protocol.hpp
//
// The parts of keyboard driving that need no socket, so they can be unit
// tested: what the page says to the teleop server, how held keys become a
// speed and a turn rate, and how messages that arrive too late are noticed.
//
//   page (teleop/teleop.js) --WebSocket text--> tools/teleop_server.cpp
//                                               --"vel V W" over UDP--> kobuki_drive
//
// What the page sends, one short line of text per message:
//
//   hello KEY              first message: the key that the server printed
//   d SEQ MS THROTTLE STEER   20 times a second while driving is switched on:
//                          SEQ counts up, MS is the page's own clock in
//                          milliseconds, THROTTLE is 0..1 (forward),
//                          STEER is -1..1 (+ is left)
//   stop                   zero now, and end whatever move is running
//   lock                   stop, and lock the robot (creates the stop file)
//
// What the server sends back is JSON, written in teleop_server.cpp.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

#include "drivers/kobuki/protocol.hpp"

namespace tb::teleop {

// ---- Keys to speeds -------------------------------------------------------------

// What full throttle and full steer mean on this robot.
struct KeyMix {
    double forward_m_s = 0.05;       // straight ahead, both wheels
    double spin_wheel_m_s = 0.04;    // turning on the spot: each wheel, opposite ways
    // Forward and turn together: the outer wheel keeps forward_m_s and the
    // inner wheel runs at this share of it. Not lower than about 0.5 at
    // 0.05 m/s: below 0.02 m/s a wheel of this base does not turn at all.
    double arc_inner_ratio = 0.5;
};

struct Velocity {
    double v_m_s = 0.0;
    double w_rad_s = 0.0;   // + is left
};

// Throttle 0..1 and steer -1..1 to a body velocity. Continuous in both, so
// the same function serves keys (0 or 1) and a joystick (anything between).
// No wheel is ever asked for more than the faster of forward_m_s and
// spin_wheel_m_s.
inline Velocity mix(double throttle, double steer, const KeyMix& k) noexcept {
    if (!std::isfinite(throttle) || !std::isfinite(steer)) return {};
    const double t = std::clamp(throttle, 0.0, 1.0);
    const double s = std::clamp(steer, -1.0, 1.0);
    const double half_base = kobuki::kWheelBaseM / 2.0;
    const double spin_rate = k.spin_wheel_m_s / half_base;
    const double arc_rate = k.forward_m_s * (1.0 - k.arc_inner_ratio) / kobuki::kWheelBaseM;
    Velocity out;
    out.w_rad_s = s * (spin_rate * (1.0 - t) + arc_rate * t);
    out.v_m_s = t * (k.forward_m_s - std::abs(out.w_rad_s) * half_base);
    return out;
}

// ---- Messages from the page -------------------------------------------------------

struct PageMessage {
    enum class Kind : std::uint8_t { Bad, Hello, Drive, Stop, Lock };
    Kind kind = Kind::Bad;
    std::string key;            // Hello
    std::uint32_t sequence = 0; // Drive
    double page_ms = 0.0;
    double throttle = 0.0;
    double steer = 0.0;
};

inline PageMessage parse_page_message(std::string_view text) {
    PageMessage m;
    if (text == "stop") {
        m.kind = PageMessage::Kind::Stop;
    } else if (text == "lock") {
        m.kind = PageMessage::Kind::Lock;
    } else if (text.substr(0, 6) == "hello ") {
        const std::string_view key = text.substr(6);
        const bool plain = !key.empty() && key.size() <= 64 &&
                           std::all_of(key.begin(), key.end(), [](char c) {
                               return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') ||
                                      (c >= 'A' && c <= 'Z');
                           });
        if (plain) {
            m.kind = PageMessage::Kind::Hello;
            m.key = std::string(key);
        }
    } else if (text.substr(0, 2) == "d " && text.size() < 100) {
        const std::string copy(text);
        unsigned sequence = 0;
        char extra = 0;
        const int fields = std::sscanf(copy.c_str(), "d %u %lf %lf %lf %c", &sequence, &m.page_ms,
                                       &m.throttle, &m.steer, &extra);
        const bool sane = fields == 4 && std::isfinite(m.page_ms) && std::isfinite(m.throttle) &&
                          std::isfinite(m.steer) && m.throttle >= 0.0 && m.throttle <= 1.0 &&
                          m.steer >= -1.0 && m.steer <= 1.0;
        if (sane) {
            m.kind = PageMessage::Kind::Drive;
            m.sequence = sequence;
        }
    }
    return m;
}

// Comparing the key in the same time whether it is nearly right or all wrong.
inline bool same_key(std::string_view given, std::string_view expected) noexcept {
    unsigned char difference = given.size() == expected.size() ? 0 : 1;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const char g = i < given.size() ? given[i] : '\0';
        difference = static_cast<unsigned char>(difference | (g ^ expected[i]));
    }
    return difference == 0;
}

// ---- Messages that arrive late -----------------------------------------------------
//
// A drive message says what the keys were at one moment. Wi-Fi can hold
// messages back and then deliver them in a rush; acting on a "forward" that
// is a second old would move the robot after the key was let go. The drive
// program's own 300 ms time limit stops the robot when messages stop coming,
// and this throws away the old ones when they then arrive.
//
// The page and the robot have different clocks, so "late" is measured
// against the quickest message seen so far: its (arrival time - page time)
// is taken as the normal difference between the clocks plus the normal trip.
class LatenessFilter {
public:
    explicit LatenessFilter(double max_late_ms = 200.0) noexcept : max_late_ms_(max_late_ms) {}

    // False if this message should be thrown away: older than max_late_ms,
    // or not newer than the last one let through.
    bool fresh(std::uint32_t sequence, double page_ms, double arrival_ms) noexcept {
        const double difference = arrival_ms - page_ms;
        // Two clocks never run at quite the same rate. Let the "normal"
        // difference creep up by a millisecond per second, so that hours of
        // slow drift are followed instead of being taken for lateness.
        if (have_) smallest_ += kDriftAllowance * std::max(arrival_ms - last_arrival_ms_, 0.0);
        last_arrival_ms_ = arrival_ms;
        if (!have_ || difference < smallest_) smallest_ = difference;
        late_ms_ = difference - smallest_;
        const bool in_order = !have_ || sequence > last_sequence_;
        have_ = true;
        if (!in_order || late_ms_ > max_late_ms_) {
            ++dropped_;
            return false;
        }
        last_sequence_ = sequence;
        return true;
    }

    void reset() noexcept { *this = LatenessFilter(max_late_ms_); }
    double last_late_ms() const noexcept { return late_ms_; }
    std::uint32_t last_sequence() const noexcept { return last_sequence_; }
    std::uint64_t dropped() const noexcept { return dropped_; }

private:
    static constexpr double kDriftAllowance = 0.001;

    double max_late_ms_;
    bool have_ = false;
    double last_arrival_ms_ = 0.0;
    double smallest_ = 0.0;
    double late_ms_ = 0.0;
    std::uint32_t last_sequence_ = 0;
    std::uint64_t dropped_ = 0;
};

// ---- Text for JSON ------------------------------------------------------------------

// `text` made safe to put between double quotes in JSON.
inline std::string json_escape(std::string_view text) {
    std::string out;
    out.reserve(text.size() + 8);
    for (const char c : text) {
        const auto u = static_cast<unsigned char>(c);
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else if (u < 0x20 || u >= 0x7F) {
            out.push_back(' ');   // answers are plain ASCII; anything else is noise
        } else {
            out.push_back(c);
        }
    }
    return out;
}

}  // namespace tb::teleop

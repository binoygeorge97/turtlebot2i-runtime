// clearance_message.hpp
//
// What an obstacle watcher tells the drive program, once per depth frame, as
// one UDP datagram on the loopback interface (host byte order: it never
// leaves the machine). The watcher is any program that looks at a depth
// camera; the one for the Astra is extras/astra_drive/astra_guard.cpp.
//
// Silence means "not clear": the receiver stops if no message arrives for
// 300 ms.
//
// The message used to be 12 bytes (up to nearest_mm). The side readings were
// added on 2026-12-24; a receiver accepts both sizes, and a 12-byte message
// simply carries no side readings.
//
// Plain C++17 on purpose, so the watcher can include it.

#pragma once

#include <cstddef>
#include <cstdint>

namespace tb::control {

inline constexpr std::uint32_t kClearanceMagic = 0x47444254;  // "TBDG"

struct ClearanceMessage {
    std::uint32_t magic = kClearanceMagic;
    std::uint32_t sequence = 0;
    std::uint8_t clear = 0;        // 1 = the strip straight ahead is clear
    std::uint8_t reason = 0;       // why not: the watcher's own code, printed as is
    std::uint16_t nearest_mm = 0;  // nearest obstacle in the strip ahead, 0 = none seen

    // Room beside the path: sideways distance from the robot's centreline to
    // the nearest obstacle left / right of the strip, within the watcher's
    // side range ahead. 0 = nothing seen in the watched band on that side.
    std::uint16_t left_mm = 0;
    std::uint16_t right_mm = 0;
};

inline constexpr std::size_t kClearanceSizeWithoutSides = 12;
inline constexpr std::size_t kClearanceSize = 16;
static_assert(sizeof(ClearanceMessage) == kClearanceSize);

// Watcher reason codes (astra_guard). 0 = clear.
namespace clearance_reason {
inline constexpr std::uint8_t kObstacleAhead = 1;
inline constexpr std::uint8_t kFloorHidden = 2;     // something very close blocks the view
inline constexpr std::uint8_t kImageEmpty = 3;
inline constexpr std::uint8_t kNoFrames = 4;
inline constexpr std::uint8_t kCalibrating = 5;
inline constexpr std::uint8_t kExiting = 6;
inline constexpr std::uint8_t kCameraMoved = 7;
}  // namespace clearance_reason

}  // namespace tb::control

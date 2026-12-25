// viewer_protocol.hpp
//
// What the bridge sends down the WebSocket to a viewer. viewer/app.js is the
// other end; change both together and bump kProtocolVersion.
//
// Text messages are JSON and carry the small things:
//   {"type":"hello", ...}   once, when the viewer connects
//   {"type":"state", ...}   20 times a second: pose, speeds, battery, faults
//
// Binary messages carry the bulky things. Everything is little-endian. Each
// starts with the same 16 bytes:
//
//   offset 0  u8   kind (MessageKind)
//          1  u8   kProtocolVersion
//          2  u16  0
//          4  u32  sequence number, per kind
//          8  f64  robot time in seconds (CLOCK_MONOTONIC on the robot)
//
// followed by:
//
//   Camera (1)   u16 width, u16 height, u32 0, then a complete JPEG file
//
//   Depth (2)    u16 width, u16 height, f32 focal_px (for this width),
//                f32 floor_a, floor_b, floor_c   camera's floor plane, see topics.hpp
//                f32 lens_forward_m, lens_left_m  lens position on the robot
//                f32 robot_x_m, robot_y_m, robot_heading_rad   pose when the frame was taken
//                then width*height u16 distances in mm, 0 = no reading
//
//   Map (3)      f32 cell_size_m, f32 origin_x_m, f32 origin_y_m (corner of cell 0,0),
//                u16 grid_width, u16 grid_height (whole map, in cells),
//                u16 x0, u16 y0, u16 width, u16 height (the block that follows),
//                then width*height i8 cells, row by row from y0 upwards:
//                -100 = free ... 0 = unknown ... +100 = occupied
//
//   Path (4)     u32 index of the first point, u32 count,
//                then count pairs of f32 x_m, y_m. Index 0 restarts the path.

#pragma once

#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

namespace tb::telemetry {

inline constexpr std::uint8_t kProtocolVersion = 1;

enum class MessageKind : std::uint8_t { Camera = 1, Depth = 2, Map = 3, Path = 4 };

// Appends plain values to a byte buffer that is reused between messages.
class MessageWriter {
public:
    void begin(MessageKind kind, std::uint32_t sequence, double robot_time_s) {
        bytes_.clear();
        put(static_cast<std::uint8_t>(kind));
        put(kProtocolVersion);
        put(std::uint16_t{0});
        put(sequence);
        put(robot_time_s);
    }

    template <typename T>
    void put(T value) {
        static_assert(std::is_arithmetic_v<T>, "numbers only");
        const std::size_t at = bytes_.size();
        bytes_.resize(at + sizeof(T));
        std::memcpy(bytes_.data() + at, &value, sizeof(T));   // x86 is little-endian
    }

    void put_bytes(const void* data, std::size_t size) {
        const auto* p = static_cast<const std::uint8_t*>(data);
        bytes_.insert(bytes_.end(), p, p + size);
    }

    const std::uint8_t* data() const noexcept { return bytes_.data(); }
    std::size_t size() const noexcept { return bytes_.size(); }

private:
    std::vector<std::uint8_t> bytes_;
};

}  // namespace tb::telemetry

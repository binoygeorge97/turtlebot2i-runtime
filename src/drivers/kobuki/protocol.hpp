// protocol.hpp
//
// The Kobuki serial protocol: constants and plain structs for the data we
// read and write. No I/O here, so everything is easy to unit test.
//
// Reference: https://kobuki.readthedocs.io/en/devel/protocol.html
//
// Every packet, in both directions, looks like this:
//
//   0xAA 0x55 | length | sub-payload, sub-payload, ... | checksum
//              ^^^^^^   ^-- "payload": `length` bytes --^
//
//   * Each sub-payload is [id][size][size bytes of data].
//   * checksum = XOR of the length byte and every payload byte.
//   * Multi-byte fields are little-endian.
//
// The base sends a feedback packet every 20 ms (50 Hz). We send command
// packets whenever we like; the control loop sends one per feedback packet.

#pragma once

#include <array>
#include <cstdint>

namespace tb::kobuki {

// ---- Framing ---------------------------------------------------------------

inline constexpr std::uint8_t kHeader0 = 0xAA;
inline constexpr std::uint8_t kHeader1 = 0x55;
inline constexpr std::size_t kMaxPayload = 255;  // length is a single byte

// ---- Robot geometry (from the Kobuki driver's published constants) ---------

inline constexpr double kWheelBaseM = 0.230;              // left-right wheel spacing
inline constexpr double kWheelRadiusM = 0.035;
inline constexpr double kTicksPerRevolution = 2578.33;    // encoder ticks per wheel turn
inline constexpr double kMetersPerTick =
    (2.0 * 3.14159265358979323846 * kWheelRadiusM) / kTicksPerRevolution;

// ---- Feedback sub-payload ids (base -> host) --------------------------------

enum class FeedbackId : std::uint8_t {
    BasicSensorData = 1,
    DockingIr = 3,
    Inertial = 4,
    Cliff = 5,
    Current = 6,
    HardwareVersion = 10,
    FirmwareVersion = 11,
    RawGyro = 13,
    GeneralPurposeInput = 16,
    UniqueDeviceId = 19,
    ControllerInfo = 21,
};

// ---- Command sub-payload ids (host -> base) --------------------------------

enum class CommandId : std::uint8_t {
    BaseControl = 1,
    Sound = 3,
    SoundSequence = 4,
    RequestExtra = 9,
    GeneralPurposeOutput = 12,
    SetControllerGain = 13,
    GetControllerGain = 14,
};

// ---- Bit masks inside BasicSensorData --------------------------------------

namespace bumper {
inline constexpr std::uint8_t kRight = 0x01;
inline constexpr std::uint8_t kCenter = 0x02;
inline constexpr std::uint8_t kLeft = 0x04;
}  // namespace bumper

namespace wheel_drop {
inline constexpr std::uint8_t kRight = 0x01;
inline constexpr std::uint8_t kLeft = 0x02;
}  // namespace wheel_drop

namespace cliff {
inline constexpr std::uint8_t kRight = 0x01;
inline constexpr std::uint8_t kCenter = 0x02;
inline constexpr std::uint8_t kLeft = 0x04;
}  // namespace cliff

namespace over_current {
inline constexpr std::uint8_t kLeft = 0x01;
inline constexpr std::uint8_t kRight = 0x02;
}  // namespace over_current

// ---- Decoded feedback -------------------------------------------------------

// Sub-payload 1, 15 bytes, sent every cycle.
struct BasicSensorData {
    std::uint16_t timestamp_ms = 0;   // base's own clock, wraps at 65535
    std::uint8_t bumper = 0;          // bumper::k* bits
    std::uint8_t wheel_drop = 0;      // wheel_drop::k* bits
    std::uint8_t cliff = 0;           // cliff::k* bits
    std::uint16_t left_encoder = 0;   // ticks, wraps at 65535, + is forward
    std::uint16_t right_encoder = 0;
    std::int8_t left_pwm = 0;         // signed, - is backward
    std::int8_t right_pwm = 0;
    std::uint8_t buttons = 0;
    std::uint8_t charger = 0;
    std::uint8_t battery_decivolts = 0;  // 0.1 V units, ~167 when full
    std::uint8_t over_current = 0;       // over_current::k* bits
};

// Sub-payload 4, 7 bytes, sent every cycle. Factory-calibrated yaw only.
struct Inertial {
    std::int16_t angle_centideg = 0;       // heading, 0.01 degree units
    std::int16_t angle_rate_centideg = 0;  // 0.01 degree/s units
};

// Sub-payload 6, 4 bytes, sent every cycle.
struct MotorCurrent {
    std::uint16_t left_10ma = 0;   // 10 mA units
    std::uint16_t right_10ma = 0;
};

// Everything we care about from one feedback packet. `has_*` says whether
// that sub-payload was present in this packet.
struct Feedback {
    bool has_basic = false;
    BasicSensorData basic{};

    bool has_inertial = false;
    Inertial inertial{};

    bool has_current = false;
    MotorCurrent current{};

    std::uint8_t unknown_subpayloads = 0;  // present but not decoded
};

// ---- Commands ---------------------------------------------------------------

// The Kobuki does not take left/right wheel speeds. It takes a forward speed
// and a turning radius:
//
//   radius == 0      drive straight at `speed`
//   radius == +1/-1  spin in place (left / right) at wheel speed `speed`
//   otherwise        follow an arc of `radius` mm, centre on the left if > 0
struct BaseControl {
    std::int16_t speed_mm_s = 0;
    std::int16_t radius_mm = 0;
};

}  // namespace tb::kobuki

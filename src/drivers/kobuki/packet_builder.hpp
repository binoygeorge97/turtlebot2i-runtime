// packet_builder.hpp
//
// Builds complete Kobuki packets (header, length, sub-payloads, checksum)
// into a fixed-size buffer on the stack. No allocation.
//
//   PacketBuilder p;
//   p.add_base_control({.speed_mm_s = 200, .radius_mm = 0});
//   port.write_all(p.finish());
//
// It can also build *feedback* packets, which only the fake Kobuki simulator
// and the tests need, so both directions share one encoder.

#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "drivers/kobuki/protocol.hpp"

namespace tb::kobuki {

class PacketBuilder {
public:
    PacketBuilder();

    // ---- Commands (host -> base) ----
    void add_base_control(const BaseControl& cmd);

    // ---- Feedback (base -> host), for the simulator and tests ----
    void add_basic_sensor_data(const BasicSensorData& data);
    void add_inertial(const Inertial& data);
    void add_raw_gyro(const RawGyro& data);

    // Writes the length and checksum and returns the finished packet.
    // The returned span points into this builder.
    std::span<const std::uint8_t> finish();

private:
    void begin_subpayload(std::uint8_t id, std::uint8_t size);
    void put_u8(std::uint8_t v);
    void put_u16(std::uint16_t v);

    // 2 header bytes + 1 length + 255 payload + 1 checksum
    std::array<std::uint8_t, 2 + 1 + kMaxPayload + 1> bytes_{};
    std::size_t size_ = 0;
};

// Converts a desired body velocity (v forward in m/s, w counter-clockwise in
// rad/s) into the Kobuki's speed + radius form. Mirrors the conversion used
// by Yujin's own kobuki_driver so behaviour matches the stock robot.
BaseControl to_base_control(double v_m_s, double w_rad_s) noexcept;

}  // namespace tb::kobuki

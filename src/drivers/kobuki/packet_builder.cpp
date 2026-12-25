// packet_builder.cpp — see packet_builder.hpp.

#include "drivers/kobuki/packet_builder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace tb::kobuki {

// Layout inside bytes_: [0]=0xAA [1]=0x55 [2]=length [3..]=payload ... checksum
namespace {
constexpr std::size_t kLengthIndex = 2;
constexpr std::size_t kPayloadStart = 3;
}  // namespace

PacketBuilder::PacketBuilder() {
    bytes_[0] = kHeader0;
    bytes_[1] = kHeader1;
    size_ = kPayloadStart;
}

void PacketBuilder::put_u8(std::uint8_t v) { bytes_[size_++] = v; }

void PacketBuilder::put_u16(std::uint16_t v) {
    put_u8(static_cast<std::uint8_t>(v & 0xFF));         // little-endian:
    put_u8(static_cast<std::uint8_t>((v >> 8) & 0xFF));  // low byte first
}

void PacketBuilder::begin_subpayload(std::uint8_t id, std::uint8_t size) {
    put_u8(id);
    put_u8(size);
}

void PacketBuilder::add_base_control(const BaseControl& cmd) {
    begin_subpayload(static_cast<std::uint8_t>(CommandId::BaseControl), 4);
    put_u16(static_cast<std::uint16_t>(cmd.speed_mm_s));
    put_u16(static_cast<std::uint16_t>(cmd.radius_mm));
}

void PacketBuilder::add_basic_sensor_data(const BasicSensorData& d) {
    begin_subpayload(static_cast<std::uint8_t>(FeedbackId::BasicSensorData), 15);
    put_u16(d.timestamp_ms);
    put_u8(d.bumper);
    put_u8(d.wheel_drop);
    put_u8(d.cliff);
    put_u16(d.left_encoder);
    put_u16(d.right_encoder);
    put_u8(static_cast<std::uint8_t>(d.left_pwm));
    put_u8(static_cast<std::uint8_t>(d.right_pwm));
    put_u8(d.buttons);
    put_u8(d.charger);
    put_u8(d.battery_decivolts);
    put_u8(d.over_current);
}

void PacketBuilder::add_raw_gyro(const RawGyro& d) {
    const std::uint8_t n = std::min<std::uint8_t>(d.sample_count, kMaxGyroSamples);
    begin_subpayload(static_cast<std::uint8_t>(FeedbackId::RawGyro),
                     static_cast<std::uint8_t>(2 + 6 * n));
    put_u8(d.frame_id);
    put_u8(static_cast<std::uint8_t>(3 * n));
    for (std::uint8_t k = 0; k < n; ++k) {
        put_u16(static_cast<std::uint16_t>(d.samples[k].x));
        put_u16(static_cast<std::uint16_t>(d.samples[k].y));
        put_u16(static_cast<std::uint16_t>(d.samples[k].z));
    }
}

void PacketBuilder::add_inertial(const Inertial& d) {
    begin_subpayload(static_cast<std::uint8_t>(FeedbackId::Inertial), 7);
    put_u16(static_cast<std::uint16_t>(d.angle_centideg));
    put_u16(static_cast<std::uint16_t>(d.angle_rate_centideg));
    put_u8(0);  // three unused bytes
    put_u8(0);
    put_u8(0);
}

std::span<const std::uint8_t> PacketBuilder::finish() {
    const auto length = static_cast<std::uint8_t>(size_ - kPayloadStart);
    bytes_[kLengthIndex] = length;

    std::uint8_t checksum = 0;
    for (std::size_t i = kLengthIndex; i < size_; ++i) {
        checksum ^= bytes_[i];
    }
    bytes_[size_] = checksum;
    return {bytes_.data(), size_ + 1};
}

BaseControl to_base_control(double v, double w) noexcept {
    constexpr double kEpsilon = 1e-4;
    constexpr double kBias = kWheelBaseM;

    auto clamp_i16 = [](double x) {
        constexpr double lo = std::numeric_limits<std::int16_t>::min();
        constexpr double hi = std::numeric_limits<std::int16_t>::max();
        return static_cast<std::int16_t>(std::clamp(std::round(x), lo, hi));
    };

    // Radius: 0 = straight, +-1 = spin in place, otherwise arc radius in mm.
    // An arc tighter than 1.5 mm would round to 0 ("straight") or +-1
    // ("spin"), so it is sent as the spin it very nearly is. Without this, a
    // spin with a trace of forward speed would go out as a straight drive.
    double radius_mm = 0.0;
    if (std::abs(w) < kEpsilon) {
        radius_mm = 0.0;
    } else if (std::abs(v) < kEpsilon || std::abs(v * 1000.0 / w) < 1.5) {
        v = 0.0;
        radius_mm = (w > 0.0) ? 1.0 : -1.0;
    } else {
        radius_mm = v * 1000.0 / w;
    }

    // Speed: the speed of the *outer* wheel, signed by direction of travel.
    // For a pure spin this is |w| * wheelbase / 2.
    const double left = v - kBias * w / 2.0;
    const double right = v + kBias * w / 2.0;
    const double speed_m_s = (v < 0.0) ? std::min(left, right) : std::max(left, right);

    BaseControl cmd;
    cmd.speed_mm_s = clamp_i16(speed_m_s * 1000.0);
    cmd.radius_mm = clamp_i16(radius_mm);
    // A very gentle turn can produce |radius| > 32767 mm; treat that as
    // straight rather than as a tight turn the other way.
    if (std::abs(radius_mm) > std::numeric_limits<std::int16_t>::max()) {
        cmd.radius_mm = 0;
    }
    return cmd;
}

}  // namespace tb::kobuki

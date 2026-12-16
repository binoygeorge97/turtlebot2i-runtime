// frame_parser.cpp — see frame_parser.hpp.

#include "drivers/kobuki/frame_parser.hpp"

namespace tb::kobuki {

// ---- Byte-level state machine ----------------------------------------------

bool FrameParser::push(std::uint8_t byte) noexcept {
    switch (state_) {
        case State::WaitHeader0:
            if (byte == kHeader0) {
                state_ = State::WaitHeader1;
            }
            return false;

        case State::WaitHeader1:
            if (byte == kHeader1) {
                state_ = State::WaitLength;
            } else if (byte != kHeader0) {
                // "0xAA 0xAA 0x55" must still sync, so a repeated 0xAA keeps
                // us waiting for 0x55; anything else starts over.
                state_ = State::WaitHeader0;
            }
            return false;

        case State::WaitLength:
            length_ = byte;
            received_ = 0;
            checksum_ = byte;  // the checksum covers the length byte too
            // A real packet always carries at least one sub-payload header.
            state_ = (length_ >= 2) ? State::ReadPayload : State::WaitHeader0;
            return false;

        case State::ReadPayload:
            buffer_[received_++] = byte;
            checksum_ ^= byte;
            if (received_ == length_) {
                state_ = State::WaitChecksum;
            }
            return false;

        case State::WaitChecksum:
            state_ = State::WaitHeader0;
            if (byte == checksum_) {
                ++frames_ok_;
                return true;
            }
            ++checksum_errors_;
            return false;
    }
    return false;
}

// ---- Sub-payload decoding --------------------------------------------------

namespace {

// Little-endian readers. The data pointer is always inside a span whose size
// has already been checked by the caller.
std::uint16_t read_u16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}
std::int16_t read_i16(const std::uint8_t* p) noexcept {
    return static_cast<std::int16_t>(read_u16(p));
}

BasicSensorData decode_basic(const std::uint8_t* d) noexcept {
    BasicSensorData b;
    b.timestamp_ms = read_u16(d + 0);
    b.bumper = d[2];
    b.wheel_drop = d[3];
    b.cliff = d[4];
    b.left_encoder = read_u16(d + 5);
    b.right_encoder = read_u16(d + 7);
    b.left_pwm = static_cast<std::int8_t>(d[9]);
    b.right_pwm = static_cast<std::int8_t>(d[10]);
    b.buttons = d[11];
    b.charger = d[12];
    b.battery_decivolts = d[13];
    b.over_current = d[14];
    return b;
}

}  // namespace

Feedback decode_feedback(std::span<const std::uint8_t> payload) noexcept {
    Feedback fb;
    std::size_t i = 0;

    // Each sub-payload: [id][size][size bytes]
    while (i + 2 <= payload.size()) {
        const auto id = static_cast<FeedbackId>(payload[i]);
        const std::size_t size = payload[i + 1];
        const std::uint8_t* data = payload.data() + i + 2;
        if (i + 2 + size > payload.size()) {
            break;  // truncated sub-payload: stop, keep what we have
        }

        switch (id) {
            case FeedbackId::BasicSensorData:
                if (size >= 15) {
                    fb.basic = decode_basic(data);
                    fb.has_basic = true;
                }
                break;
            case FeedbackId::Inertial:
                if (size >= 4) {
                    fb.inertial.angle_centideg = read_i16(data + 0);
                    fb.inertial.angle_rate_centideg = read_i16(data + 2);
                    fb.has_inertial = true;
                }
                break;
            case FeedbackId::Current:
                if (size >= 4) {
                    fb.current.left_10ma = read_u16(data + 0);
                    fb.current.right_10ma = read_u16(data + 2);
                    fb.has_current = true;
                }
                break;
            default:
                // Cliff ADC, raw gyro, GPIO, ...: not needed for phase 1.
                ++fb.unknown_subpayloads;
                break;
        }
        i += 2 + size;
    }
    return fb;
}

}  // namespace tb::kobuki

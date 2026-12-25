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

        // Sizes below are the ones in the Kobuki protocol document, checked
        // against bytes captured from this robot (tests/kobuki_capture.hpp).
        // A known id with any other size is counted and skipped, never
        // half-decoded.
        bool size_ok = true;
        switch (id) {
            case FeedbackId::BasicSensorData:
                if ((size_ok = (size == 15))) {
                    fb.basic = decode_basic(data);
                    fb.has_basic = true;
                }
                break;
            case FeedbackId::DockingIr:
                if ((size_ok = (size == 3))) {
                    fb.docking_ir = {.right = data[0], .center = data[1], .left = data[2]};
                    fb.has_docking_ir = true;
                }
                break;
            case FeedbackId::Inertial:
                if ((size_ok = (size == 7))) {  // angle, rate, 3 unused bytes
                    fb.inertial.angle_centideg = read_i16(data + 0);
                    fb.inertial.angle_rate_centideg = read_i16(data + 2);
                    fb.has_inertial = true;
                }
                break;
            case FeedbackId::Cliff:
                if ((size_ok = (size == 6))) {
                    fb.cliff_adc = {.right = read_u16(data + 0),
                                    .center = read_u16(data + 2),
                                    .left = read_u16(data + 4)};
                    fb.has_cliff_adc = true;
                }
                break;
            case FeedbackId::Current:
                if ((size_ok = (size == 2))) {
                    fb.current = {.left_10ma = data[0], .right_10ma = data[1]};
                    fb.has_current = true;
                }
                break;
            case FeedbackId::RawGyro:
                // [frame id][3N][N samples of x, y, z as int16]
                if ((size_ok = (size >= 2 && (size - 2) % 6 == 0 &&
                                data[1] == (size - 2) / 2))) {
                    const std::size_t n = (size - 2) / 6;
                    fb.raw_gyro.frame_id = data[0];
                    fb.raw_gyro.sample_count =
                        static_cast<std::uint8_t>(n < kMaxGyroSamples ? n : kMaxGyroSamples);
                    for (std::size_t k = 0; k < fb.raw_gyro.sample_count; ++k) {
                        const std::uint8_t* s = data + 2 + 6 * k;
                        fb.raw_gyro.samples[k] = {.x = read_i16(s + 0),
                                                  .y = read_i16(s + 2),
                                                  .z = read_i16(s + 4)};
                    }
                    fb.has_raw_gyro = true;
                }
                break;
            case FeedbackId::GeneralPurposeInput:
                if ((size_ok = (size == 16))) {  // digital, 4 analog, 3 unused words
                    fb.gpio.digital = read_u16(data + 0);
                    for (std::size_t k = 0; k < fb.gpio.analog.size(); ++k) {
                        fb.gpio.analog[k] = read_u16(data + 2 + 2 * k);
                    }
                    fb.has_gpio = true;
                }
                break;
            default:
                // Version, UDID and controller replies: only sent on request.
                ++fb.unknown_subpayloads;
                break;
        }
        if (!size_ok) {
            ++fb.bad_size_subpayloads;
        }
        i += 2 + size;
    }
    return fb;
}

}  // namespace tb::kobuki

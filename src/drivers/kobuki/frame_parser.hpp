// frame_parser.hpp
//
// Turns a raw byte stream from the serial port into complete, checksum-valid
// packets.
//
// Serial reads return whatever bytes happen to be available: half a packet,
// two and a half packets, garbage after a cable glitch. The parser is a small
// state machine fed one byte at a time, so it does not care where read()
// boundaries fall, and it resynchronises on the next 0xAA 0x55 after any
// error.
//
//   WaitHeader0 --0xAA--> WaitHeader1 --0x55--> WaitLength --n--> ReadPayload
//        ^                                                            |
//        |                                               n bytes read  |
//        +------------------- WaitChecksum <--------------------------+
//
// The payload is stored in a fixed internal buffer. When push() returns true,
// payload() points at that buffer and stays valid until the next push().

#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "drivers/kobuki/protocol.hpp"

namespace tb::kobuki {

class FrameParser {
public:
    // Feed one byte. Returns true when this byte completed a valid packet.
    bool push(std::uint8_t byte) noexcept;

    // The payload of the packet that push() just completed.
    std::span<const std::uint8_t> payload() const noexcept {
        return {buffer_.data(), length_};
    }

    // Counters, handy for spotting a flaky cable.
    std::uint64_t frames_ok() const noexcept { return frames_ok_; }
    std::uint64_t checksum_errors() const noexcept { return checksum_errors_; }

private:
    enum class State : std::uint8_t {
        WaitHeader0,
        WaitHeader1,
        WaitLength,
        ReadPayload,
        WaitChecksum,
    };

    State state_ = State::WaitHeader0;
    std::array<std::uint8_t, kMaxPayload> buffer_{};
    std::size_t length_ = 0;    // payload length announced by the packet
    std::size_t received_ = 0;  // payload bytes received so far
    std::uint8_t checksum_ = 0; // running XOR

    std::uint64_t frames_ok_ = 0;
    std::uint64_t checksum_errors_ = 0;
};

// Walks the sub-payloads of a feedback packet's payload and decodes the ones
// we understand. Malformed sub-payloads stop decoding; whatever was decoded
// before that is still returned.
Feedback decode_feedback(std::span<const std::uint8_t> payload) noexcept;

}  // namespace tb::kobuki

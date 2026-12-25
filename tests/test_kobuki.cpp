// test_kobuki.cpp — packet framing, decoding and the velocity conversion.

#include <vector>

#include "drivers/kobuki/frame_parser.hpp"
#include "drivers/kobuki/packet_builder.hpp"
#include "kobuki_capture.hpp"
#include "test_framework.hpp"

using namespace tb::kobuki;

namespace {

// Feeds bytes to a parser and returns how many complete packets it found.
int feed(FrameParser& parser, std::span<const std::uint8_t> bytes) {
    int packets = 0;
    for (auto b : bytes) {
        if (parser.push(b)) ++packets;
    }
    return packets;
}

std::vector<std::uint8_t> sample_feedback_packet() {
    BasicSensorData basic;
    basic.timestamp_ms = 0x1234;
    basic.bumper = bumper::kLeft;
    basic.left_encoder = 65535;
    basic.right_encoder = 42;
    basic.left_pwm = -5;
    basic.battery_decivolts = 165;
    Inertial inertial;
    inertial.angle_centideg = -9000;  // -90.00 degrees

    PacketBuilder p;
    p.add_basic_sensor_data(basic);
    p.add_inertial(inertial);
    const auto bytes = p.finish();
    return {bytes.begin(), bytes.end()};
}

}  // namespace

TEST(base_control_packet_matches_spec_bytes) {
    // 200 mm/s straight: AA 55 | 06 | 01 04 C8 00 00 00 | checksum
    PacketBuilder p;
    p.add_base_control({.speed_mm_s = 200, .radius_mm = 0});
    const auto bytes = p.finish();
    const std::vector<std::uint8_t> expected = {
        0xAA, 0x55, 0x06, 0x01, 0x04, 0xC8, 0x00, 0x00, 0x00,
        static_cast<std::uint8_t>(0x06 ^ 0x01 ^ 0x04 ^ 0xC8)};
    CHECK(std::vector<std::uint8_t>(bytes.begin(), bytes.end()) == expected);
}

TEST(feedback_round_trips_through_parser_and_decoder) {
    const auto packet = sample_feedback_packet();
    FrameParser parser;
    CHECK_EQ(feed(parser, packet), 1);

    const Feedback fb = decode_feedback(parser.payload());
    CHECK(fb.has_basic);
    CHECK(fb.has_inertial);
    CHECK_EQ(fb.basic.timestamp_ms, 0x1234);
    CHECK_EQ(fb.basic.bumper, bumper::kLeft);
    CHECK_EQ(fb.basic.left_encoder, 65535);
    CHECK_EQ(fb.basic.right_encoder, 42);
    CHECK_EQ(fb.basic.left_pwm, -5);
    CHECK_EQ(fb.basic.battery_decivolts, 165);
    CHECK_EQ(fb.inertial.angle_centideg, -9000);
}

TEST(parser_resyncs_after_garbage_and_split_reads) {
    const auto packet = sample_feedback_packet();
    std::vector<std::uint8_t> stream = {0x00, 0xAA, 0x13, 0x55, 0xAA};  // junk
    stream.insert(stream.end(), packet.begin(), packet.end());
    stream.insert(stream.end(), packet.begin(), packet.end());

    FrameParser parser;
    int packets = 0;
    // Feed in awkward 3-byte chunks, as a serial read might deliver them.
    for (std::size_t i = 0; i < stream.size(); i += 3) {
        const std::size_t n = std::min<std::size_t>(3, stream.size() - i);
        packets += feed(parser, std::span(stream).subspan(i, n));
    }
    CHECK_EQ(packets, 2);
}

TEST(parser_rejects_bad_checksum) {
    auto packet = sample_feedback_packet();
    packet.back() ^= 0xFF;  // corrupt the checksum
    FrameParser parser;
    CHECK_EQ(feed(parser, packet), 0);
    CHECK_EQ(parser.checksum_errors(), 1u);
}

TEST(decoder_skips_unknown_subpayloads) {
    // [id 99, size 2, xx xx] then a Current sub-payload [6, 2, 10, 20]
    const std::vector<std::uint8_t> payload = {99, 2, 0xDE, 0xAD, 6, 2, 10, 20};
    const Feedback fb = decode_feedback(payload);
    CHECK_EQ(fb.unknown_subpayloads, 1);
    CHECK(fb.has_current);
    CHECK_EQ(fb.current.left_10ma, 10);
    CHECK_EQ(fb.current.right_10ma, 20);
}

TEST(decoder_stops_at_truncated_subpayload) {
    const std::vector<std::uint8_t> payload = {1, 15, 0, 0, 0};  // claims 15, has 3
    const Feedback fb = decode_feedback(payload);
    CHECK(!fb.has_basic);
}

TEST(velocity_conversion_straight_spin_and_arc) {
    // Straight: radius 0, speed = v
    BaseControl c = to_base_control(0.3, 0.0);
    CHECK_EQ(c.speed_mm_s, 300);
    CHECK_EQ(c.radius_mm, 0);

    // Spin left in place: radius +1, speed = w * wheelbase / 2
    c = to_base_control(0.0, 1.0);
    CHECK_EQ(c.radius_mm, 1);
    CHECK_EQ(c.speed_mm_s, 115);

    // Spin right: radius -1, speed still positive
    c = to_base_control(0.0, -1.0);
    CHECK_EQ(c.radius_mm, -1);
    CHECK_EQ(c.speed_mm_s, 115);

    // Arc: 0.2 m/s at 0.5 rad/s -> radius 400 mm, outer wheel 0.2575 m/s
    c = to_base_control(0.2, 0.5);
    CHECK_EQ(c.radius_mm, 400);
    CHECK_EQ(c.speed_mm_s, 258);

    // Very gentle turn: radius beyond int16 is sent as straight
    c = to_base_control(0.5, 0.00011);
    CHECK_EQ(c.radius_mm, 0);
}

// ---- Bytes captured from the real base (tests/kobuki_capture.hpp) ----------

TEST(real_capture_yields_four_packets_and_no_checksum_errors) {
    FrameParser parser;
    CHECK_EQ(feed(parser, tb::test::kKobukiCapture), 4);
    CHECK_EQ(parser.frames_ok(), 4u);
    CHECK_EQ(parser.checksum_errors(), 0u);
}

TEST(real_capture_decodes_every_subpayload) {
    FrameParser parser;
    std::vector<Feedback> packets;
    for (auto b : tb::test::kKobukiCapture) {
        if (parser.push(b)) {
            CHECK_EQ(parser.payload().size(), 0x3Du);
            packets.push_back(decode_feedback(parser.payload()));
        }
    }
    CHECK_EQ(packets.size(), 4u);
    if (packets.size() != 4) return;

    // The base stamps packets on its own clock, 20 ms apart.
    const std::uint16_t expected_stamp[4] = {46884, 46904, 46924, 46944};

    for (std::size_t i = 0; i < 4; ++i) {
        const Feedback& fb = packets[i];
        CHECK(fb.has_basic);
        CHECK(fb.has_docking_ir);
        CHECK(fb.has_inertial);
        CHECK(fb.has_cliff_adc);
        CHECK(fb.has_current);
        CHECK(fb.has_gpio);
        CHECK(!fb.has_raw_gyro);
        CHECK_EQ(fb.unknown_subpayloads, 0);
        CHECK_EQ(fb.bad_size_subpayloads, 0);

        // Sitting still on the adapter: nothing pressed, wheels not moving.
        CHECK_EQ(fb.basic.timestamp_ms, expected_stamp[i]);
        CHECK_EQ(fb.basic.bumper, 0);
        CHECK_EQ(fb.basic.wheel_drop, 0);
        CHECK_EQ(fb.basic.cliff, 0);
        CHECK_EQ(fb.basic.left_encoder, 64968);
        CHECK_EQ(fb.basic.right_encoder, 210);
        CHECK_EQ(fb.basic.left_pwm, 0);
        CHECK_EQ(fb.basic.right_pwm, 0);
        CHECK_EQ(fb.basic.buttons, 0);
        CHECK_EQ(fb.basic.charger, charger::kAdapterCharging);
        CHECK_EQ(fb.basic.battery_decivolts, 157);  // 15.7 V
        CHECK_EQ(fb.basic.over_current, 0);

        CHECK_EQ(fb.docking_ir.right, 0);
        CHECK_EQ(fb.docking_ir.center, 0);
        CHECK_EQ(fb.docking_ir.left, 0);
        CHECK_EQ(fb.inertial.angle_centideg, -4192);
        CHECK_EQ(fb.inertial.angle_rate_centideg, 117);
        CHECK_EQ(fb.current.left_10ma, 0);
        CHECK_EQ(fb.current.right_10ma, 0);
        CHECK_EQ(fb.gpio.digital, 0);
        for (auto a : fb.gpio.analog) CHECK_EQ(a, 4095);  // inputs float high
    }

    // Cliff ADC readings jitter by a few counts; pin the first packet.
    CHECK_EQ(packets[0].cliff_adc.right, 1548);
    CHECK_EQ(packets[0].cliff_adc.center, 1871);
    CHECK_EQ(packets[0].cliff_adc.left, 1658);
}

TEST(real_capture_survives_any_read_chunking) {
    const std::span<const std::uint8_t> stream = tb::test::kKobukiCapture;
    for (std::size_t chunk = 1; chunk <= 70; ++chunk) {
        FrameParser parser;
        int packets = 0;
        for (std::size_t i = 0; i < stream.size(); i += chunk) {
            packets += feed(parser, stream.subspan(i, std::min(chunk, stream.size() - i)));
        }
        CHECK_EQ(packets, 4);
    }
}

TEST(real_capture_with_one_flipped_bit_loses_only_that_packet) {
    std::vector<std::uint8_t> stream(tb::test::kKobukiCapture.begin(),
                                     tb::test::kKobukiCapture.end());
    stream[62 + 20] ^= 0x04;  // inside the first complete packet's payload
    FrameParser parser;
    CHECK_EQ(feed(parser, stream), 3);
    CHECK_EQ(parser.checksum_errors(), 1u);
}

// ---- Sub-payloads the capture does not contain ------------------------------

TEST(decoder_reads_raw_gyro_samples) {
    // [13][size 14][frame 7][followed length 6 = 3 * 2 samples][x y z][x y z]
    const std::vector<std::uint8_t> payload = {13, 14, 7, 6,
                                               0x01, 0x00, 0xFE, 0xFF, 0x10, 0x00,
                                               0x00, 0x80, 0xFF, 0x7F, 0x00, 0x00};
    const Feedback fb = decode_feedback(payload);
    CHECK(fb.has_raw_gyro);
    CHECK_EQ(fb.raw_gyro.frame_id, 7);
    CHECK_EQ(fb.raw_gyro.sample_count, 2);
    CHECK_EQ(fb.raw_gyro.samples[0].x, 1);
    CHECK_EQ(fb.raw_gyro.samples[0].y, -2);
    CHECK_EQ(fb.raw_gyro.samples[0].z, 16);
    CHECK_EQ(fb.raw_gyro.samples[1].x, -32768);
    CHECK_EQ(fb.raw_gyro.samples[1].y, 32767);
    CHECK_EQ(fb.raw_gyro.samples[1].z, 0);
}

TEST(decoder_counts_known_ids_with_the_wrong_size) {
    // Current with 4 bytes instead of 2, then a good docking IR block.
    const std::vector<std::uint8_t> payload = {6, 4, 1, 2, 3, 4, 3, 3, 0x01, 0x02, 0x04};
    const Feedback fb = decode_feedback(payload);
    CHECK(!fb.has_current);
    CHECK_EQ(fb.bad_size_subpayloads, 1);
    CHECK(fb.has_docking_ir);
    CHECK_EQ(fb.docking_ir.right, docking_ir::kNearLeft);
    CHECK_EQ(fb.docking_ir.center, docking_ir::kNearCenter);
    CHECK_EQ(fb.docking_ir.left, docking_ir::kNearRight);
}
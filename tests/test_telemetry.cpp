// Tests for src/telemetry: shared-memory topics, dead reckoning, the JPEG
// encoder and the viewer's web server.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "telemetry/base_publisher.hpp"
#include "telemetry/camera_publisher.hpp"
#include "telemetry/jpeg_encoder.hpp"
#include "telemetry/pose_integrator.hpp"
#include "telemetry/shm_topic.hpp"
#include "telemetry/topics.hpp"
#include "telemetry/web_server.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::telemetry;

namespace {

struct Sample {
    static constexpr std::uint32_t kVersion = 7;
    std::uint64_t a = 0;
    std::uint64_t b = 0;
    std::uint64_t filler[62] = {};
};

struct OtherLayout {
    static constexpr std::uint32_t kVersion = 7;
    std::uint64_t a = 0;
};

// A topic name nobody else uses, removed again when the test ends.
struct ScratchTopic {
    std::string name;
    explicit ScratchTopic(const char* tag) {
        name = "/tbtest_" + std::to_string(::getpid()) + "_" + tag;
        ::shm_unlink(name.c_str());
    }
    ~ScratchTopic() { ::shm_unlink(name.c_str()); }
    const char* c_str() const { return name.c_str(); }
};

constexpr double kPi = 3.14159265358979323846;

}  // namespace

// ---- Shared-memory topics -------------------------------------------------------

TEST(shm_reader_waits_for_a_writer) {
    ScratchTopic topic("absent");
    ShmReader<Sample> reader;
    CHECK(!reader.open(topic.c_str()));   // no writer has ever run
    Sample out;
    CHECK(!reader.load(out));
    CHECK_EQ(reader.writes(), 0u);
}

TEST(shm_value_reaches_the_reader) {
    ScratchTopic topic("roundtrip");
    ShmWriter<Sample> writer;
    CHECK(writer.open(topic.c_str()));
    ShmReader<Sample> reader;
    CHECK(reader.open(topic.c_str()));

    Sample out;
    CHECK(!reader.load(out));   // created, but nothing published yet

    Sample in;
    in.a = 41;
    in.b = 42;
    writer.store(in);
    CHECK_EQ(reader.writes(), 1u);
    CHECK(reader.load(out));
    CHECK_EQ(out.a, 41u);
    CHECK_EQ(out.b, 42u);

    writer.write([](Sample& s) { s.a = 100; });   // in place
    CHECK(reader.load(out));
    CHECK_EQ(out.a, 100u);
    CHECK_EQ(out.b, 42u);
    CHECK_EQ(reader.writes(), 2u);
}

TEST(shm_second_writer_is_refused) {
    ScratchTopic topic("twowriters");
    ShmWriter<Sample> first;
    ShmWriter<Sample> second;
    CHECK(first.open(topic.c_str()));
    CHECK(!second.open(topic.c_str()));
    second.store(Sample{});   // harmless no-op
    first.close();
    CHECK(second.open(topic.c_str()));   // free again once the first has gone
}

TEST(shm_reader_refuses_a_different_layout) {
    ScratchTopic topic("layout");
    ShmWriter<Sample> writer;
    CHECK(writer.open(topic.c_str()));
    ShmReader<OtherLayout> reader;
    CHECK(!reader.open(topic.c_str()));
}

TEST(shm_restarted_writer_keeps_readers_attached) {
    ScratchTopic topic("restart");
    ShmReader<Sample> reader;
    {
        ShmWriter<Sample> writer;
        CHECK(writer.open(topic.c_str()));
        Sample s;
        s.a = 1;
        writer.store(s);
        CHECK(reader.open(topic.c_str()));
    }
    ShmWriter<Sample> again;
    CHECK(again.open(topic.c_str()));
    Sample s;
    s.a = 2;
    again.store(s);
    Sample out;
    CHECK(reader.load(out));   // same reader, no re-open
    CHECK_EQ(out.a, 2u);
}

TEST(shm_reader_never_sees_a_half_written_value) {
    ScratchTopic topic("race");
    ShmWriter<Sample> writer;
    CHECK(writer.open(topic.c_str()));
    ShmReader<Sample> reader;
    CHECK(reader.open(topic.c_str()));

    std::atomic<bool> stop{false};
    std::thread producer([&] {
        std::uint64_t n = 0;
        while (!stop.load(std::memory_order_relaxed)) {
            ++n;
            writer.write([n](Sample& s) {
                s.a = n;
                for (auto& word : s.filler) word = n;
                s.b = n;
            });
            // A real writer publishes 50 times a second. This one leaves only
            // a sliver of time between writes, to make collisions likely.
            std::atomic<int> pause{0};
            while (pause.fetch_add(1, std::memory_order_relaxed) < 100) {}
        }
    });
    int torn = 0;
    int loaded = 0;
    Sample out;
    while (reader.writes() == 0) std::this_thread::yield();   // let the producer get going
    for (int i = 0; i < 20000; ++i) {
        if (!reader.load(out)) continue;
        ++loaded;
        if (out.a != out.b || out.filler[0] != out.a || out.filler[61] != out.a) ++torn;
    }
    stop = true;
    producer.join();
    CHECK(loaded > 0);
    CHECK_EQ(torn, 0);
}

TEST(camera_publisher_shares_frames_and_floor) {
    const std::string prefix = "tbtest_" + std::to_string(::getpid()) + "_cam";
    const TopicName depth_name(prefix.c_str(), "depth");
    const TopicName colour_name(prefix.c_str(), "colour");
    {
        CameraPublisher camera;
        CHECK(camera.open(prefix.c_str()));
        std::vector<std::uint16_t> mm(kCameraWidth * kCameraHeight, 1234);
        mm[5] = 777;
        std::vector<std::uint8_t> rgb(kCameraWidth * kCameraHeight * 3, 9);
        camera.set_floor(-0.1, 0.02, -0.3);
        camera.set_watcher(false, 1, 640, 300, 70000);
        camera.publish_depth(mm.data(), kCameraWidth, kCameraHeight, 570.3);
        camera.publish_depth(mm.data(), 320, 240, 570.3);   // wrong size: ignored
        camera.publish_colour(rgb.data(), kCameraWidth, kCameraHeight);

        ShmReader<DepthFrame> depth_reader;
        CHECK(depth_reader.open(depth_name.c_str()));
        auto depth = std::make_unique<DepthFrame>();
        CHECK(depth_reader.load(*depth));
        CHECK_EQ(depth_reader.writes(), 1u);
        CHECK_EQ(depth->frame, 1u);
        CHECK_EQ(depth->mm[5], 777);
        CHECK_EQ(depth->mm[kCameraWidth * kCameraHeight - 1], 1234);
        CHECK(depth->floor_valid == 1);
        CHECK_NEAR(depth->floor_c, -0.3F, 1e-6F);
        CHECK(depth->watcher_valid == 1 && depth->watcher_clear == 0);
        CHECK_EQ(depth->nearest_mm, 640);
        CHECK_EQ(depth->right_mm, 65535);   // clamped
        CHECK(depth->stamp_ns > 0);

        ShmReader<ColourFrame> colour_reader;
        CHECK(colour_reader.open(colour_name.c_str()));
        auto colour = std::make_unique<ColourFrame>();
        CHECK(colour_reader.load(*colour));
        CHECK_EQ(colour->rgb[100], 9);
    }
    ::shm_unlink(depth_name.c_str());
    ::shm_unlink(colour_name.c_str());
}

// ---- Dead reckoning ---------------------------------------------------------------

TEST(pose_straight_line) {
    PoseIntegrator pose;
    PoseIntegrator::Input in;
    in.gyro_calibrated = true;
    for (int tick = 0; tick <= 100; ++tick) {
        in.stamp_ns = tick * 20'000'000LL;
        in.distance_m = tick * 0.002;
        pose.update(in);
    }
    CHECK_NEAR(pose.x_m(), 0.2, 1e-9);
    CHECK_NEAR(pose.y_m(), 0.0, 1e-9);
    CHECK_NEAR(pose.heading_rad(), 0.0, 1e-12);
}

TEST(pose_quarter_circle_with_gyro) {
    // Radius 1 m, turning left: ends at (1, 1) facing +y.
    PoseIntegrator pose;
    PoseIntegrator::Input in;
    in.gyro_calibrated = true;
    const int ticks = 500;
    for (int tick = 0; tick <= ticks; ++tick) {
        const double angle = (kPi / 2.0) * tick / ticks;
        in.stamp_ns = tick * 20'000'000LL;
        in.distance_m = angle * 1.0;
        in.gyro_heading_deg = angle * 180.0 / kPi;
        pose.update(in);
    }
    CHECK_NEAR(pose.x_m(), 1.0, 1e-4);
    CHECK_NEAR(pose.y_m(), 1.0, 1e-4);
    CHECK_NEAR(pose.heading_rad(), kPi / 2.0, 1e-9);
}

TEST(pose_uses_wheels_when_there_is_no_gyro) {
    PoseIntegrator pose;
    PoseIntegrator::Input in;
    in.gyro_calibrated = false;
    in.gyro_heading_deg = 0.0;        // held at zero by the drive program
    in.w_encoders_rad_s = 0.5;
    for (int tick = 0; tick <= 100; ++tick) {   // 2 s
        in.stamp_ns = tick * 20'000'000LL;
        pose.update(in);
    }
    CHECK_NEAR(pose.heading_rad(), 1.0, 1e-9);
}

TEST(pose_ignores_a_restarted_source) {
    PoseIntegrator pose;
    PoseIntegrator::Input in;
    in.gyro_calibrated = true;
    in.stamp_ns = 0;
    in.distance_m = 5.0;
    in.gyro_heading_deg = 90.0;
    pose.update(in);
    in.stamp_ns = 20'000'000;
    in.distance_m = 5.002;
    pose.update(in);
    in.stamp_ns = 40'000'000;
    in.distance_m = 0.0;        // totals jumped back to zero
    in.gyro_heading_deg = 0.0;
    pose.update(in);
    CHECK_NEAR(pose.x_m(), 0.002, 1e-9);   // only the one real step counted
    CHECK_NEAR(pose.heading_rad(), 0.0, 1e-9);
}

TEST(base_sample_carries_the_state) {
    control::BaseState state;
    state.stamp_ns = 123;
    state.tick = 9;
    state.sensors.bumper = kobuki::bumper::kLeft;
    state.sensors.battery_decivolts = 158;
    state.faults_latched = control::kFaultBumper;
    state.v_measured_m_s = 0.05;
    state.v_out_m_s = 0.06;
    state.gyro_calibrated = true;
    PoseIntegrator pose;
    const BaseSample sample = to_sample(state, pose);
    CHECK_EQ(sample.stamp_ns, 123);
    CHECK_EQ(sample.tick, 9u);
    CHECK_EQ(sample.bumper, kobuki::bumper::kLeft);
    CHECK_EQ(sample.battery_decivolts, 158);
    CHECK_EQ(sample.faults_latched, control::kFaultBumper);
    CHECK_NEAR(sample.v_measured_m_s, 0.05, 1e-12);
    CHECK_NEAR(sample.v_target_m_s, 0.06, 1e-12);
    CHECK(sample.gyro_calibrated == 1);
}

TEST(base_sample_carries_the_drive_status) {
    control::BaseState state;
    PoseIntegrator pose;
    PoseIntegrator::Input in;
    in.gyro_calibrated = true;
    pose.update(in);
    in.stamp_ns = 20'000'000;
    in.gyro_heading_deg = 20.0;
    pose.update(in);   // the pose now faces 20 degrees left

    BaseSample plain = to_sample(state, pose);
    CHECK(plain.has_drive == 0);

    control::DriveStatus status;
    status.move_id = 7;
    status.kind = control::MoveKind::Turn;
    status.phase = control::MovePhase::Running;
    status.heading_source = control::HeadingSource::Gyro;
    status.heading_error_deg = 10.0;
    status.to_go = 10.0;
    status.locked = true;
    status.faulted = true;
    status.watcher_has_sides = true;
    status.left_mm = 450;
    BaseSample sample = to_sample(state, pose);
    add_drive_status(sample, status);
    CHECK(sample.has_drive == 1);
    CHECK_EQ(sample.move_id, 7u);
    CHECK_EQ(sample.move_kind, 2);
    CHECK_EQ(sample.move_phase, 1);
    CHECK(sample.heading_from_gyro == 1 && sample.locked == 1 && sample.faulted == 1);
    CHECK_EQ(sample.left_mm, 450);
    CHECK_NEAR(sample.heading_setpoint_rad, 30.0 * kPi / 180.0, 1e-9);   // heading + error
    CHECK_NEAR(sample.to_go, 10.0, 1e-12);
}

// ---- JPEG -------------------------------------------------------------------------

TEST(pseudo_terminal_is_recognised_as_a_pretend_base) {
    // What fake_kobuki hands the drive program: a pseudo terminal.
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    CHECK(master >= 0);
    CHECK(::grantpt(master) == 0 && ::unlockpt(master) == 0);
    const char* pts = ::ptsname(master);
    CHECK(pts != nullptr);
    CHECK(is_pseudo_terminal(pts));
    // Also through a link to it, which is how a fixed name would be set up.
    const std::string link = "/tmp/tb_test_pts_link_" + std::to_string(::getpid());
    ::unlink(link.c_str());
    CHECK(::symlink(pts, link.c_str()) == 0);
    CHECK(is_pseudo_terminal(link.c_str()));
    ::unlink(link.c_str());
    ::close(master);

    // The real robot's port, and things that are not ports at all.
    CHECK(!is_pseudo_terminal("/dev/ttyUSB0"));
    CHECK(!is_pseudo_terminal("/dev/kobuki"));
    CHECK(!is_pseudo_terminal("/dev/null"));
    CHECK(!is_pseudo_terminal(""));
    CHECK(!is_pseudo_terminal(nullptr));
}

TEST(base_publisher_marks_a_pretend_base) {
    const std::string prefix = "tbtest_sim_" + std::to_string(::getpid());
    const std::string base_name = TopicName(prefix.c_str(), "base").c_str();
    const std::string log_name = TopicName(prefix.c_str(), "base_log").c_str();
    ::shm_unlink(base_name.c_str());
    ::shm_unlink(log_name.c_str());
    {
        BasePublisher publisher;
        CHECK(publisher.open(prefix.c_str()));
        ShmReader<BaseSample> reader;
        CHECK(reader.open(base_name.c_str()));
        control::BaseState state;
        control::DriveStatus status;
        BaseSample sample;

        publisher.publish(state, status);          // the real robot unless told otherwise
        CHECK(reader.load(sample));
        CHECK(sample.simulated == 0);

        publisher.set_simulated(true);
        publisher.publish(state, status);
        CHECK(reader.load(sample));
        CHECK(sample.simulated == 1);
        publisher.publish(state);                  // and without a drive status too
        CHECK(reader.load(sample));
        CHECK(sample.simulated == 1);
    }
    ::shm_unlink(base_name.c_str());
    ::shm_unlink(log_name.c_str());
}

TEST(jpeg_has_the_right_shape) {
    // Whether the picture decodes correctly was checked against a real
    // decoder (docs/viewer.md); here we check the file structure and that
    // odd sizes and reuse work.
    JpegEncoder encoder(70);
    std::vector<std::uint8_t> out;
    for (const auto& size : {std::pair{640, 480}, std::pair{37, 21}, std::pair{16, 16}, std::pair{1, 1}}) {
        std::vector<std::uint8_t> rgb(static_cast<std::size_t>(size.first) * size.second * 3);
        for (std::size_t i = 0; i < rgb.size(); ++i) rgb[i] = static_cast<std::uint8_t>((i * 7) ^ (i >> 3));
        encoder.encode(rgb.data(), size.first, size.second, out);
        CHECK(out.size() > 600);   // the headers alone are about 620 bytes
        CHECK(out[0] == 0xFF && out[1] == 0xD8);
        CHECK(out[out.size() - 2] == 0xFF && out[out.size() - 1] == 0xD9);
    }
}

TEST(jpeg_flat_picture_is_tiny_and_quality_costs_bytes) {
    std::vector<std::uint8_t> flat(640 * 480 * 3, 128);
    std::vector<std::uint8_t> out;
    JpegEncoder(70).encode(flat.data(), 640, 480, out);
    CHECK(out.size() < 6000);   // 921600 bytes of grey

    std::vector<std::uint8_t> busy(320 * 240 * 3);
    std::uint32_t rng = 1;
    for (auto& byte : busy) {
        rng = rng * 1664525U + 1013904223U;
        byte = static_cast<std::uint8_t>(rng >> 24);
    }
    std::vector<std::uint8_t> low, high;
    JpegEncoder(20).encode(busy.data(), 320, 240, low);
    JpegEncoder(90).encode(busy.data(), 320, 240, high);
    CHECK(low.size() < high.size());
}

// ---- Web server ---------------------------------------------------------------------

namespace {

int connect_to(int port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        ::close(fd);
        return -1;
    }
    timeval timeout{0, 200'000};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    return fd;
}

// Lets the server work, then returns what the client has received so far.
std::string exchange(WebServer& server, int fd, const std::string& to_send, std::size_t want_bytes) {
    if (!to_send.empty()) (void)!::send(fd, to_send.data(), to_send.size(), 0);
    std::string received;
    for (int round = 0; round < 50 && received.size() < want_bytes; ++round) {
        server.poll(10);
        char buffer[4096];
        const ssize_t n = ::recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT);
        if (n > 0) received.append(buffer, static_cast<std::size_t>(n));
    }
    return received;
}

}  // namespace

TEST(websocket_accept_key_matches_the_standard) {
    // The worked example from RFC 6455, section 1.3.
    CHECK(websocket_accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
}

TEST(web_server_serves_files_and_refuses_escapes) {
    char dir[] = "/tmp/tb_www_XXXXXX";
    CHECK(::mkdtemp(dir) != nullptr);
    const std::string index = std::string(dir) + "/index.html";
    std::FILE* f = std::fopen(index.c_str(), "wb");
    std::fputs("<p>hello</p>", f);
    std::fclose(f);

    WebServer server;
    CHECK(server.start(0, dir));
    CHECK(server.port() > 0);

    int fd = connect_to(server.port());
    std::string reply = exchange(server, fd, "GET / HTTP/1.1\r\nHost: x\r\n\r\n", 60);
    CHECK(reply.find("200 OK") != std::string::npos);
    CHECK(reply.find("text/html") != std::string::npos);
    CHECK(reply.find("<p>hello</p>") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());
    reply = exchange(server, fd, "GET /../etc/passwd HTTP/1.1\r\n\r\n", 20);
    CHECK(reply.find("400") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());
    reply = exchange(server, fd, "GET /nothing.js HTTP/1.1\r\n\r\n", 20);
    CHECK(reply.find("404") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());
    reply = exchange(server, fd, "POST / HTTP/1.1\r\n\r\n", 20);
    CHECK(reply.find("405") != std::string::npos);
    ::close(fd);

    ::unlink(index.c_str());
    ::rmdir(dir);
}

TEST(web_server_pushes_messages_to_a_viewer) {
    WebServer server;
    CHECK(server.start(0, "/nonexistent"));
    int greeted = 0;
    server.on_viewer([&](int id) {
        ++greeted;
        server.send(id, WebServer::Kind::Text, "hi", 2, false);
    });

    const int fd = connect_to(server.port());
    const std::string upgrade = "GET /ws HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\n"
                                "Connection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                                "Sec-WebSocket-Version: 13\r\n\r\n";
    std::string reply = exchange(server, fd, upgrade, 130);
    CHECK(reply.find("101 Switching Protocols") != std::string::npos);
    CHECK(reply.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos);
    CHECK_EQ(greeted, 1);
    CHECK_EQ(server.viewers(), 1);
    // The greeting follows the handshake: a text frame, length 2, "hi".
    const std::size_t body = reply.find("\r\n\r\n") + 4;
    CHECK(reply.size() >= body + 4);
    CHECK(static_cast<unsigned char>(reply[body]) == 0x81 && reply[body + 1] == 2);
    CHECK(reply.substr(body + 2, 2) == "hi");

    // A 300-byte binary message uses the 16-bit length form.
    std::vector<std::uint8_t> payload(300, 0xAB);
    CHECK_EQ(server.broadcast(WebServer::Kind::Binary, payload.data(), payload.size(), true), 1);
    reply = exchange(server, fd, "", 304);
    CHECK_EQ(reply.size(), 304u);
    CHECK(static_cast<unsigned char>(reply[0]) == 0x82 && static_cast<unsigned char>(reply[1]) == 126);
    CHECK(static_cast<unsigned char>(reply[2]) == 1 && static_cast<unsigned char>(reply[3]) == 44);
    CHECK(static_cast<unsigned char>(reply[303]) == 0xAB);

    // A masked ping gets a pong with the same payload; a close ends it.
    const unsigned char ping[] = {0x89, 0x82, 1, 2, 3, 4, 'o' ^ 1, 'k' ^ 2};
    reply = exchange(server, fd, std::string(reinterpret_cast<const char*>(ping), sizeof(ping)), 4);
    CHECK(reply.size() == 4 && static_cast<unsigned char>(reply[0]) == 0x8A && reply.substr(2) == "ok");
    const unsigned char close_frame[] = {0x88, 0x80, 0, 0, 0, 0};
    exchange(server, fd, std::string(reinterpret_cast<const char*>(close_frame), sizeof(close_frame)), 1);
    CHECK_EQ(server.viewers(), 0);
    ::close(fd);
}

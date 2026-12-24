// test_teleop.cpp — the socket-free parts of keyboard driving
// (teleop/teleop_protocol.hpp) and what the web server lets a page send.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <string>
#include <vector>

#include "telemetry/web_server.hpp"
#include "teleop/teleop_protocol.hpp"
#include "test_framework.hpp"

using namespace tb;
using namespace tb::teleop;

namespace {
constexpr double kHalfBase = kobuki::kWheelBaseM / 2.0;
double left_wheel(const Velocity& v) { return v.v_m_s - v.w_rad_s * kHalfBase; }
double right_wheel(const Velocity& v) { return v.v_m_s + v.w_rad_s * kHalfBase; }
}  // namespace

// ---- Keys to speeds -----------------------------------------------------------------

TEST(teleop_mix_keys_mean_what_the_page_says) {
    const KeyMix k;   // 0.05 forward, 0.04 spin, inner wheel at half
    Velocity v = mix(0.0, 0.0, k);
    CHECK_EQ(v.v_m_s, 0.0);
    CHECK_EQ(v.w_rad_s, 0.0);

    v = mix(1.0, 0.0, k);                       // W
    CHECK_NEAR(v.v_m_s, 0.05, 1e-12);
    CHECK_EQ(v.w_rad_s, 0.0);

    v = mix(0.0, 1.0, k);                       // A: on the spot, to the left
    CHECK_EQ(v.v_m_s, 0.0);
    CHECK_NEAR(left_wheel(v), -0.04, 1e-12);
    CHECK_NEAR(right_wheel(v), 0.04, 1e-12);

    v = mix(1.0, 1.0, k);                       // W+A: outer wheel full, inner half
    CHECK_NEAR(right_wheel(v), 0.05, 1e-12);
    CHECK_NEAR(left_wheel(v), 0.025, 1e-12);

    v = mix(1.0, -1.0, k);                      // W+D: the mirror image
    CHECK_NEAR(left_wheel(v), 0.05, 1e-12);
    CHECK_NEAR(right_wheel(v), 0.025, 1e-12);
}

TEST(teleop_mix_never_reverses_and_never_exceeds_the_fastest_setting) {
    const KeyMix k;
    for (double t = -0.5; t <= 1.5; t += 0.05) {
        for (double s = -1.5; s <= 1.5; s += 0.05) {
            const Velocity v = mix(t, s, k);
            CHECK(v.v_m_s >= 0.0);
            CHECK(std::abs(left_wheel(v)) <= 0.05 + 1e-12);
            CHECK(std::abs(right_wheel(v)) <= 0.05 + 1e-12);
        }
    }
    const Velocity nonsense = mix(std::nan(""), 1.0, k);
    CHECK_EQ(nonsense.v_m_s, 0.0);
    CHECK_EQ(nonsense.w_rad_s, 0.0);
}

// ---- Messages from the page -----------------------------------------------------------

TEST(teleop_page_messages_are_parsed_strictly) {
    PageMessage m = parse_page_message("hello abc123DEF");
    CHECK(m.kind == PageMessage::Kind::Hello);
    CHECK(m.key == "abc123DEF");

    m = parse_page_message("d 17 123456.5 1 -1");
    CHECK(m.kind == PageMessage::Kind::Drive);
    CHECK_EQ(m.sequence, 17u);
    CHECK_NEAR(m.page_ms, 123456.5, 1e-9);
    CHECK_EQ(m.throttle, 1.0);
    CHECK_EQ(m.steer, -1.0);

    CHECK(parse_page_message("stop").kind == PageMessage::Kind::Stop);
    CHECK(parse_page_message("lock").kind == PageMessage::Kind::Lock);

    // Anything else is not understood, and so not acted on.
    const char* bad[] = {"", "d", "d 1 2 3", "d 1 2 1.5 0", "d 1 2 -0.1 0", "d 1 2 1 2", "d 1 2 nan 0",
                         "d 1 2 1 0 extra", "d 1 inf 1 0", "hello ", "hello has space", "hello \"quote\"",
                         "vel 0.05 0", "release", "clear", "STOP", "stop now", "quit"};
    for (const char* text : bad) CHECK(parse_page_message(text).kind == PageMessage::Kind::Bad);
    CHECK(parse_page_message(std::string(300, 'd')).kind == PageMessage::Kind::Bad);
}

TEST(teleop_key_must_match_exactly) {
    CHECK(same_key("3f9a1c0b77de", "3f9a1c0b77de"));
    CHECK(!same_key("3f9a1c0b77dd", "3f9a1c0b77de"));
    CHECK(!same_key("3f9a1c0b77d", "3f9a1c0b77de"));
    CHECK(!same_key("3f9a1c0b77dee", "3f9a1c0b77de"));
    CHECK(!same_key("", "3f9a1c0b77de"));
}

TEST(teleop_late_messages_are_thrown_away) {
    LatenessFilter filter(200.0);
    // The page's clock and the robot's differ by a lot; the trip takes 5 ms.
    const double offset = 5'000'000.0;
    CHECK(filter.fresh(1, 1000.0, 1000.0 + offset + 5.0));
    CHECK(filter.fresh(2, 1050.0, 1050.0 + offset + 9.0));     // a little jitter
    CHECK_NEAR(filter.last_late_ms(), 4.0, 0.1);
    CHECK(filter.fresh(3, 1100.0, 1100.0 + offset + 150.0));   // slow, but in time

    // Wi-Fi holds three messages back for a second and delivers them at once.
    CHECK(!filter.fresh(4, 1150.0, 2150.0 + offset));
    CHECK(!filter.fresh(5, 1200.0, 2150.0 + offset + 0.2));
    CHECK(!filter.fresh(6, 1250.0, 2150.0 + offset + 0.4));
    CHECK_EQ(filter.dropped(), 3u);
    // The next one, sent just now, is fine again.
    CHECK(filter.fresh(7, 2148.0, 2148.0 + offset + 6.0));

    // Never the same message twice, never backwards.
    CHECK(!filter.fresh(7, 2200.0, 2200.0 + offset + 5.0));
    CHECK(!filter.fresh(3, 2250.0, 2250.0 + offset + 5.0));
    CHECK(filter.fresh(8, 2300.0, 2300.0 + offset + 5.0));
    CHECK_EQ(filter.last_sequence(), 8u);

    filter.reset();   // a new driver starts counting from 1 on another clock
    CHECK(filter.fresh(1, 50.0, 9'000'000.0));
}

TEST(teleop_slow_clock_drift_is_not_taken_for_lateness) {
    LatenessFilter filter(200.0);
    // An hour of messages at 20 Hz, the page's clock running 100 parts per
    // million slow: 360 ms of drift in all.
    std::uint32_t sequence = 0;
    bool all_fresh = true;
    for (double t = 0.0; t < 3'600'000.0; t += 50.0) {
        if (!filter.fresh(++sequence, t * (1.0 - 100e-6), t + 5.0)) all_fresh = false;
    }
    CHECK(all_fresh);
    CHECK(filter.last_late_ms() < 20.0);
}

TEST(teleop_json_text_cannot_break_out_of_its_quotes) {
    CHECK(json_escape("refused bumper pressed") == "refused bumper pressed");
    CHECK(json_escape("say \"hi\"\\") == "say \\\"hi\\\"\\\\");
    CHECK(json_escape(std::string("a\nb\tc\x01", 6)) == "a b c ");
}

// ---- What the web server lets a page send ------------------------------------------------

namespace {

using telemetry::WebServer;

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
    return fd;
}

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

std::string upgrade(const std::string& extra_headers) {
    return "GET /ws HTTP/1.1\r\nHost: robot:8090\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n" +
           extra_headers + "\r\n";
}

// A text frame the way a browser sends it: masked.
std::string text_frame(const std::string& text, bool final_frame = true) {
    const unsigned char mask[4] = {0x11, 0x22, 0x33, 0x44};
    std::string frame;
    frame.push_back(static_cast<char>((final_frame ? 0x80 : 0x00) | 0x1));
    if (text.size() < 126) {
        frame.push_back(static_cast<char>(0x80 | text.size()));
    } else {
        frame.push_back(static_cast<char>(0x80 | 126));
        frame.push_back(static_cast<char>(text.size() >> 8));
        frame.push_back(static_cast<char>(text.size() & 0xFF));
    }
    frame.append(reinterpret_cast<const char*>(mask), 4);
    for (std::size_t i = 0; i < text.size(); ++i) frame.push_back(static_cast<char>(text[i] ^ mask[i % 4]));
    return frame;
}

}  // namespace

TEST(web_server_throws_away_what_a_viewer_sends_unless_asked_to_listen) {
    // This is the viewer bridge's case: no on_text(), so text goes nowhere.
    WebServer server;
    CHECK(server.start(0, "/nonexistent"));
    const int fd = connect_to(server.port());
    CHECK(exchange(server, fd, upgrade(""), 100).find("101") != std::string::npos);
    (void)exchange(server, fd, text_frame("vel 0.05 0") + text_frame("d 1 1 1 0"), 1);
    CHECK_EQ(server.viewers(), 1);   // still connected, nothing happened
    ::close(fd);
}

TEST(web_server_hands_text_to_a_program_that_asks_for_it) {
    WebServer server;
    std::vector<std::string> heard;
    int closed = 0;
    server.on_text([&](int id, std::string_view text) {
        heard.emplace_back(text);
        if (text == "bye") server.close_viewer(id);
        else server.send(id, WebServer::Kind::Text, "ok", 2, false);
    });
    server.on_closed([&](int) { ++closed; });
    CHECK(server.start(0, "/nonexistent", true));   // loopback only

    const int fd = connect_to(server.port());
    CHECK(exchange(server, fd, upgrade(""), 100).find("101") != std::string::npos);
    // Two messages in one packet, then one split across two packets.
    std::string reply = exchange(server, fd, text_frame("hello abc") + text_frame("stop"), 8);
    CHECK_EQ(heard.size(), 2u);
    CHECK(heard.size() == 2 && heard[0] == "hello abc" && heard[1] == "stop");
    CHECK(reply.size() == 8 && reply.substr(2, 2) == "ok" && reply.substr(6, 2) == "ok");
    const std::string split = text_frame("d 5 100.0 1 0");
    (void)exchange(server, fd, split.substr(0, 7), 1);
    CHECK_EQ(heard.size(), 2u);
    (void)exchange(server, fd, split.substr(7), 4);
    CHECK(heard.size() == 3 && heard[2] == "d 5 100.0 1 0");

    // The program closes the viewer: the callback runs once.
    (void)exchange(server, fd, text_frame("bye"), 1);
    CHECK_EQ(server.viewers(), 0);
    CHECK_EQ(closed, 1);
    ::close(fd);

    // A message that is too long, or sent in pieces, ends the connection.
    int fd2 = connect_to(server.port());
    (void)exchange(server, fd2, upgrade(""), 100);
    (void)exchange(server, fd2, text_frame(std::string(WebServer::kMaxTextBytes + 1, 'x')), 1);
    CHECK_EQ(server.viewers(), 0);
    ::close(fd2);
    fd2 = connect_to(server.port());
    (void)exchange(server, fd2, upgrade(""), 100);
    (void)exchange(server, fd2, text_frame("part", false), 1);
    CHECK_EQ(server.viewers(), 0);
    CHECK_EQ(closed, 3);
    CHECK_EQ(heard.size(), 4u);   // only "bye" was added
    ::close(fd2);
}

TEST(web_server_refuses_websockets_from_pages_it_did_not_serve) {
    WebServer server;
    server.require_same_origin(true);
    CHECK(server.start(0, "/nonexistent", true));

    int fd = connect_to(server.port());   // the page this server handed out
    CHECK(exchange(server, fd, upgrade("Origin: http://robot:8090\r\n"), 100).find("101") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());       // a page from some other site
    std::string reply = exchange(server, fd, upgrade("Origin: http://evil.example\r\n"), 20);
    CHECK(reply.find("403") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());       // the same host on another port is another site too
    reply = exchange(server, fd, upgrade("Origin: http://robot:8080\r\n"), 20);
    CHECK(reply.find("403") != std::string::npos);
    ::close(fd);

    fd = connect_to(server.port());       // not a browser (a test script): no Origin at all
    CHECK(exchange(server, fd, upgrade(""), 100).find("101") != std::string::npos);
    ::close(fd);

    // Without the setting (the viewer bridge), any page may connect, as before.
    WebServer open_server;
    CHECK(open_server.start(0, "/nonexistent"));
    fd = connect_to(open_server.port());
    CHECK(exchange(open_server, fd, upgrade("Origin: http://elsewhere:1\r\n"), 100).find("101") != std::string::npos);
    ::close(fd);
}

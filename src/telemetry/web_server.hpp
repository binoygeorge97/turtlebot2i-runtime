// web_server.hpp
//
// The one network door of the viewer bridge: a tiny web server that
//
//   * hands out the viewer's files (the page, its scripts) over plain HTTP,
//   * and keeps a WebSocket open to each viewer, down which the bridge
//     pushes robot data.
//
// It is one-way unless the program that owns it says otherwise. Whatever a
// viewer sends is read and thrown away (apart from "ping" and "close"), so
// nothing on the network can command the robot through the viewer bridge,
// which never asks for more.
//
// One program does ask for more: the teleop server (tools/teleop_server.cpp)
// calls on_text() to receive short text messages from its page. It also
// listens on the loopback interface only unless told otherwise, and refuses
// WebSockets opened by pages that some other server handed out.
//
// Single-threaded: call poll() often. It never blocks longer than the given
// timeout. All sockets are non-blocking; a viewer on a slow link cannot hold
// the bridge up. Each viewer has a bounded queue:
//
//   * "latest value" messages (picture, state) are simply skipped for a
//     viewer whose queue is still full, so it sees a lower frame rate rather
//     than an ever-growing delay,
//   * a viewer that stays too far behind is disconnected.
//
// No dependencies beyond POSIX sockets. Not a general web server: it does
// GET, WebSocket upgrade, and nothing else.

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace tb::telemetry {

class WebServer {
public:
    enum class Kind : std::uint8_t { Text = 1, Binary = 2 };

    WebServer() = default;
    WebServer(const WebServer&) = delete;
    WebServer& operator=(const WebServer&) = delete;
    ~WebServer();

    // Starts listening on every network interface, or with `loopback_only`
    // on 127.0.0.1 alone (reachable from this machine and through an SSH
    // tunnel, not from the network). `files_dir` is the folder holding
    // index.html. Returns false (with a message in error()) on failure.
    // Port 0 lets the system pick a free one; port() says which.
    bool start(int port, std::string files_dir, bool loopback_only = false);
    int port() const noexcept { return port_; }
    const std::string& error() const noexcept { return error_; }

    // Called once for each viewer when its WebSocket opens, with an id to
    // pass to send(). Use it to send that viewer the data it has missed.
    void on_viewer(std::function<void(int viewer_id)> callback) { on_viewer_ = std::move(callback); }

    // Off by default. Once set, each complete text message a viewer sends
    // (at most kMaxTextBytes; longer ones end the connection) is handed to
    // the callback. The callback may send() and close_viewer().
    void on_text(std::function<void(int viewer_id, std::string_view text)> callback) {
        on_text_ = std::move(callback);
    }
    // Called once when a viewer's WebSocket has gone, however that happened.
    void on_closed(std::function<void(int viewer_id)> callback) { on_closed_ = std::move(callback); }

    // Refuse a WebSocket unless the page that opens it was served by this
    // server (the browser's Origin header names the same host and port as
    // its Host header). Stops a page from some other site, open in the same
    // browser, from talking to this server. Programs that are not browsers
    // send no Origin and are let through. Off by default.
    void require_same_origin(bool on) noexcept { same_origin_only_ = on; }

    // Ends one viewer's connection.
    void close_viewer(int viewer_id);

    // Does whatever the sockets are ready for, waiting at most `timeout_ms`.
    void poll(int timeout_ms);

    int viewers() const noexcept;   // open WebSockets

    // Sends a message to every viewer / to one viewer. With `skippable`, a
    // viewer that still has more than kBusyBytes queued does not get it.
    // Returns how many viewers it was queued for.
    int broadcast(Kind kind, const void* data, std::size_t size, bool skippable);
    bool send(int viewer_id, Kind kind, const void* data, std::size_t size, bool skippable);

    // Totals since start, for the status line.
    std::uint64_t bytes_sent() const noexcept { return bytes_sent_; }
    std::uint64_t messages_skipped() const noexcept { return messages_skipped_; }

    static constexpr std::size_t kBusyBytes = 128 * 1024;
    static constexpr std::size_t kMaxQueuedBytes = 16 * 1024 * 1024;
    static constexpr int kMaxConnections = 16;
    static constexpr std::size_t kMaxTextBytes = 256;

private:
    struct Connection {
        int fd = -1;
        int id = 0;
        bool websocket = false;
        bool close_after_send = false;
        std::string input;                  // bytes received and not yet understood
        std::vector<std::uint8_t> output;   // bytes waiting to be sent
        std::size_t output_sent = 0;
    };

    void accept_new();
    void read_from(Connection& c);
    void write_to(Connection& c);
    void handle_http(Connection& c);
    void handle_websocket_input(Connection& c);
    void serve_file(Connection& c, std::string_view path);
    void respond(Connection& c, const char* status, const char* content_type, std::string_view body);
    void queue_frame(Connection& c, std::uint8_t opcode, const void* data, std::size_t size);
    void drop(Connection& c);

    int listen_fd_ = -1;
    int port_ = 0;
    int next_id_ = 1;
    std::string files_dir_;
    std::string error_;
    std::vector<Connection> connections_;
    std::function<void(int)> on_viewer_;
    std::function<void(int, std::string_view)> on_text_;
    std::function<void(int)> on_closed_;
    bool same_origin_only_ = false;
    std::uint64_t bytes_sent_ = 0;
    std::uint64_t messages_skipped_ = 0;
};

// Exposed for the unit tests.
std::string websocket_accept_key(std::string_view client_key);

}  // namespace tb::telemetry

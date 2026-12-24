#include "telemetry/web_server.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>

namespace tb::telemetry {

namespace {

// ---- SHA-1 and base64: needed only for the WebSocket handshake ----------------
//
// The browser sends a random key; the server must answer with
// base64(sha1(key + a fixed string)). It proves the server speaks WebSocket,
// nothing more. It is not security.

std::array<std::uint8_t, 20> sha1(std::string_view text) {
    std::uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    std::string message(text);
    const std::uint64_t bit_length = static_cast<std::uint64_t>(message.size()) * 8;
    message.push_back(static_cast<char>(0x80));
    while (message.size() % 64 != 56) message.push_back('\0');
    for (int shift = 56; shift >= 0; shift -= 8) {
        message.push_back(static_cast<char>((bit_length >> shift) & 0xFF));
    }
    const auto rotate = [](std::uint32_t v, int n) { return (v << n) | (v >> (32 - n)); };
    for (std::size_t block = 0; block < message.size(); block += 64) {
        std::uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(message.data()) + block + i * 4;
            w[i] = (std::uint32_t{p[0]} << 24) | (std::uint32_t{p[1]} << 16) |
                   (std::uint32_t{p[2]} << 8) | std::uint32_t{p[3]};
        }
        for (int i = 16; i < 80; ++i) w[i] = rotate(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; ++i) {
            std::uint32_t f = 0, k = 0;
            if (i < 20) {
                f = (b & c) | (~b & d);
                k = 0x5A827999;
            } else if (i < 40) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1;
            } else if (i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDC;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6;
            }
            const std::uint32_t next = rotate(a, 5) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotate(b, 30);
            b = a;
            a = next;
        }
        h[0] += a;
        h[1] += b;
        h[2] += c;
        h[3] += d;
        h[4] += e;
    }
    std::array<std::uint8_t, 20> digest{};
    for (int i = 0; i < 20; ++i) {
        digest[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(h[i / 4] >> (24 - 8 * (i % 4)));
    }
    return digest;
}

std::string base64(const std::uint8_t* data, std::size_t size) {
    static constexpr char kAlphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (std::size_t i = 0; i < size; i += 3) {
        const std::uint32_t b0 = data[i];
        const std::uint32_t b1 = i + 1 < size ? data[i + 1] : 0;
        const std::uint32_t b2 = i + 2 < size ? data[i + 2] : 0;
        const std::uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
        out.push_back(kAlphabet[(triple >> 18) & 63]);
        out.push_back(kAlphabet[(triple >> 12) & 63]);
        out.push_back(i + 1 < size ? kAlphabet[(triple >> 6) & 63] : '=');
        out.push_back(i + 2 < size ? kAlphabet[triple & 63] : '=');
    }
    return out;
}

// ---- Small HTTP helpers ------------------------------------------------------------

// Value of a header in a raw request, or empty. Header names ignore case.
std::string_view header_value(std::string_view request, std::string_view name) {
    std::size_t line_start = request.find("\r\n");
    while (line_start != std::string_view::npos) {
        line_start += 2;
        const std::size_t line_end = request.find("\r\n", line_start);
        if (line_end == std::string_view::npos || line_end == line_start) break;
        const std::string_view line = request.substr(line_start, line_end - line_start);
        const std::size_t colon = line.find(':');
        if (colon == name.size() &&
            std::equal(name.begin(), name.end(), line.begin(), [](char a, char b) {
                return std::tolower(static_cast<unsigned char>(a)) ==
                       std::tolower(static_cast<unsigned char>(b));
            })) {
            std::string_view value = line.substr(colon + 1);
            while (!value.empty() && value.front() == ' ') value.remove_prefix(1);
            while (!value.empty() && value.back() == ' ') value.remove_suffix(1);
            return value;
        }
        line_start = line_end;
    }
    return {};
}

bool contains_ignoring_case(std::string_view text, std::string_view word) {
    return std::search(text.begin(), text.end(), word.begin(), word.end(), [](char a, char b) {
               return std::tolower(static_cast<unsigned char>(a)) ==
                      std::tolower(static_cast<unsigned char>(b));
           }) != text.end();
}

const char* content_type_for(std::string_view path) {
    const auto ends_with = [&](std::string_view suffix) {
        return path.size() >= suffix.size() && path.substr(path.size() - suffix.size()) == suffix;
    };
    if (ends_with(".html")) return "text/html; charset=utf-8";
    if (ends_with(".js")) return "text/javascript; charset=utf-8";
    if (ends_with(".css")) return "text/css; charset=utf-8";
    if (ends_with(".json")) return "application/json";
    if (ends_with(".svg")) return "image/svg+xml";
    if (ends_with(".png")) return "image/png";
    if (ends_with(".txt") || ends_with(".md")) return "text/plain; charset=utf-8";
    return "application/octet-stream";
}

void set_non_blocking(int fd) { ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK); }

}  // namespace

std::string websocket_accept_key(std::string_view client_key) {
    std::string joined(client_key);
    joined += "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    const auto digest = sha1(joined);
    return base64(digest.data(), digest.size());
}

WebServer::~WebServer() {
    for (Connection& c : connections_) {
        if (c.fd >= 0) ::close(c.fd);
    }
    if (listen_fd_ >= 0) ::close(listen_fd_);
}

bool WebServer::start(int port, std::string files_dir, bool loopback_only) {
    files_dir_ = std::move(files_dir);
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        error_ = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    const int yes = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(loopback_only ? INADDR_LOOPBACK : INADDR_ANY);
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(listen_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(listen_fd_, 8) != 0) {
        error_ = "cannot listen on port " + std::to_string(port) + ": " + std::strerror(errno);
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }
    socklen_t length = sizeof(address);
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&address), &length);
    port_ = ntohs(address.sin_port);
    set_non_blocking(listen_fd_);
    connections_.reserve(kMaxConnections);
    return true;
}

int WebServer::viewers() const noexcept {
    int count = 0;
    for (const Connection& c : connections_) {
        if (c.fd >= 0 && c.websocket) ++count;
    }
    return count;
}

void WebServer::poll(int timeout_ms) {
    if (listen_fd_ < 0) return;
    std::array<pollfd, kMaxConnections + 1> fds{};
    fds[0] = {listen_fd_, POLLIN, 0};
    nfds_t count = 1;
    for (const Connection& c : connections_) {
        short events = POLLIN;
        if (c.output_sent < c.output.size()) events |= POLLOUT;
        fds[count++] = {c.fd, events, 0};
    }
    if (::poll(fds.data(), count, timeout_ms) <= 0) return;

    // connections_ may grow (accept) but entries are only erased at the end,
    // so index i of fds matches connections_[i - 1] throughout.
    const std::size_t existing = connections_.size();
    for (std::size_t i = 0; i < existing; ++i) {
        const short events = fds[i + 1].revents;
        Connection& c = connections_[i];
        if (c.fd >= 0 && (events & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (events & POLLIN) == 0) drop(c);
        if (c.fd >= 0 && (events & POLLIN) != 0) read_from(c);
        if (c.fd >= 0 && (events & POLLOUT) != 0) write_to(c);
    }
    if ((fds[0].revents & POLLIN) != 0) accept_new();
    connections_.erase(std::remove_if(connections_.begin(), connections_.end(),
                                      [](const Connection& c) { return c.fd < 0; }),
                       connections_.end());
}

void WebServer::accept_new() {
    for (;;) {
        const int fd = ::accept(listen_fd_, nullptr, nullptr);
        if (fd < 0) return;
        if (static_cast<int>(connections_.size()) >= kMaxConnections) {
            ::close(fd);
            continue;
        }
        set_non_blocking(fd);
        const int yes = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        Connection c;
        c.fd = fd;
        c.id = next_id_++;
        connections_.push_back(std::move(c));
    }
}

void WebServer::drop(Connection& c) {
    if (c.fd < 0) return;
    ::close(c.fd);
    c.fd = -1;
    if (c.websocket && on_closed_) on_closed_(c.id);
}

void WebServer::close_viewer(int viewer_id) {
    // What is already queued for the viewer (the reason, say) is sent first.
    // The entry itself is removed at the end of poll().
    for (Connection& c : connections_) {
        if (c.fd < 0 || c.id != viewer_id) continue;
        c.close_after_send = true;
        write_to(c);
    }
}

void WebServer::read_from(Connection& c) {
    char buffer[4096];
    for (;;) {
        const ssize_t n = ::recv(c.fd, buffer, sizeof(buffer), 0);
        if (n > 0) {
            c.input.append(buffer, static_cast<std::size_t>(n));
            if (c.input.size() > 64 * 1024) {   // nothing legitimate is this large
                drop(c);
                return;
            }
            continue;
        }
        if (n == 0) {
            drop(c);
            return;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        if (errno == EINTR) continue;
        drop(c);
        return;
    }
    if (c.websocket) {
        handle_websocket_input(c);
    } else if (c.input.find("\r\n\r\n") != std::string::npos) {
        handle_http(c);
    }
}

void WebServer::write_to(Connection& c) {
    while (c.output_sent < c.output.size()) {
        const ssize_t n = ::send(c.fd, c.output.data() + c.output_sent,
                                 c.output.size() - c.output_sent, MSG_NOSIGNAL);
        if (n > 0) {
            c.output_sent += static_cast<std::size_t>(n);
            bytes_sent_ += static_cast<std::uint64_t>(n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
        if (n < 0 && errno == EINTR) continue;
        drop(c);
        return;
    }
    c.output.clear();
    c.output_sent = 0;
    if (c.close_after_send) drop(c);
}

void WebServer::respond(Connection& c, const char* status, const char* content_type,
                        std::string_view body) {
    char head[256];
    const int length = std::snprintf(head, sizeof(head),
                                     "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                                     "Cache-Control: no-cache\r\nConnection: close\r\n\r\n",
                                     status, content_type, body.size());
    c.output.insert(c.output.end(), head, head + length);
    c.output.insert(c.output.end(), body.begin(), body.end());
    c.close_after_send = true;
    write_to(c);
}

void WebServer::handle_http(Connection& c) {
    const std::string request = std::move(c.input);
    c.input.clear();
    const std::string_view view(request);
    const std::size_t first_space = view.find(' ');
    const std::size_t second_space = view.find(' ', first_space + 1);
    if (view.substr(0, 4) != "GET " || second_space == std::string_view::npos) {
        respond(c, "405 Method Not Allowed", "text/plain", "this server only answers GET\n");
        return;
    }
    std::string_view path = view.substr(first_space + 1, second_space - first_space - 1);
    if (const std::size_t query = path.find('?'); query != std::string_view::npos) {
        path = path.substr(0, query);
    }

    const std::string_view key = header_value(view, "Sec-WebSocket-Key");
    if (!key.empty() && contains_ignoring_case(header_value(view, "Upgrade"), "websocket")) {
        if (same_origin_only_) {
            // "http://host:port" must name the host and port the request was sent to.
            std::string_view origin = header_value(view, "Origin");
            if (const std::size_t scheme = origin.find("://"); scheme != std::string_view::npos) {
                origin.remove_prefix(scheme + 3);
            }
            if (!origin.empty() && origin != header_value(view, "Host")) {
                respond(c, "403 Forbidden", "text/plain", "this page was not served from here\n");
                return;
            }
        }
        const std::string reply = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                                  "Connection: Upgrade\r\nSec-WebSocket-Accept: " +
                                  websocket_accept_key(key) + "\r\n\r\n";
        c.output.insert(c.output.end(), reply.begin(), reply.end());
        c.websocket = true;
        const int id = c.id;
        if (on_viewer_) on_viewer_(id);   // may queue more for this viewer; `c` stays valid
        write_to(c);
        return;
    }
    serve_file(c, path);
}

void WebServer::serve_file(Connection& c, std::string_view path) {
    // Only plain names inside the files folder: no "..", no odd characters.
    const bool safe = !path.empty() && path.front() == '/' &&
                      path.find("..") == std::string_view::npos &&
                      std::all_of(path.begin(), path.end(), [](char ch) {
                          return std::isalnum(static_cast<unsigned char>(ch)) || ch == '/' ||
                                 ch == '.' || ch == '_' || ch == '-';
                      });
    if (!safe) {
        respond(c, "400 Bad Request", "text/plain", "bad path\n");
        return;
    }
    std::string file = files_dir_ + std::string(path);
    if (file.back() == '/') file += "index.html";
    std::FILE* f = std::fopen(file.c_str(), "rb");
    if (f == nullptr) {
        respond(c, "404 Not Found", "text/plain", "not found\n");
        return;
    }
    std::string body;
    char buffer[16384];
    std::size_t n = 0;
    while ((n = std::fread(buffer, 1, sizeof(buffer), f)) > 0) body.append(buffer, n);
    std::fclose(f);
    respond(c, "200 OK", content_type_for(file), body);
}

// Frames from a browser are always masked. We only act on close and ping,
// and on short text messages if the owner asked for them with on_text().
void WebServer::handle_websocket_input(Connection& c) {
    for (;;) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(c.input.data());
        const std::size_t available = c.input.size();
        if (available < 2) return;
        const int opcode = p[0] & 0x0F;
        const bool masked = (p[1] & 0x80) != 0;
        std::uint64_t length = p[1] & 0x7F;
        std::size_t header = 2;
        if (length == 126) {
            if (available < 4) return;
            length = (std::uint64_t{p[2]} << 8) | p[3];
            header = 4;
        } else if (length == 127) {
            drop(c);   // no viewer has a reason to send us that much
            return;
        }
        if (masked) header += 4;
        if (available < header + length) return;

        if (opcode == 0x8) {   // close
            drop(c);
            return;
        }
        if (opcode == 0x9 && masked) {   // ping -> pong with the same payload
            std::array<std::uint8_t, 125> payload{};
            const std::size_t size = std::min<std::size_t>(length, payload.size());
            for (std::size_t i = 0; i < size; ++i) payload[i] = p[header + i] ^ p[header - 4 + i % 4];
            queue_frame(c, 0xA, payload.data(), size);
            write_to(c);
            if (c.fd < 0) return;
        }
        if (opcode == 0x1 && on_text_) {
            // One whole, masked message of a sensible size, or goodbye.
            const bool whole = (p[0] & 0x80) != 0;
            if (!whole || !masked || length > kMaxTextBytes) {
                drop(c);
                return;
            }
            std::array<char, kMaxTextBytes> text{};
            for (std::size_t i = 0; i < length; ++i) {
                text[i] = static_cast<char>(p[header + i] ^ p[header - 4 + i % 4]);
            }
            const int id = c.id;
            c.input.erase(0, header + static_cast<std::size_t>(length));
            on_text_(id, std::string_view(text.data(), static_cast<std::size_t>(length)));
            if (c.fd < 0) return;   // the callback closed it
            write_to(c);            // whatever the callback queued for this viewer
            if (c.fd < 0) return;
            continue;
        }
        c.input.erase(0, header + static_cast<std::size_t>(length));
    }
}

void WebServer::queue_frame(Connection& c, std::uint8_t opcode, const void* data, std::size_t size) {
    std::uint8_t header[10];
    std::size_t header_size = 2;
    header[0] = static_cast<std::uint8_t>(0x80 | opcode);   // one complete message
    if (size < 126) {
        header[1] = static_cast<std::uint8_t>(size);
    } else if (size < 65536) {
        header[1] = 126;
        header[2] = static_cast<std::uint8_t>(size >> 8);
        header[3] = static_cast<std::uint8_t>(size & 0xFF);
        header_size = 4;
    } else {
        header[1] = 127;
        for (int i = 0; i < 8; ++i) {
            header[2 + i] = static_cast<std::uint8_t>((static_cast<std::uint64_t>(size) >> (56 - 8 * i)) & 0xFF);
        }
        header_size = 10;
    }
    c.output.insert(c.output.end(), header, header + header_size);
    const auto* bytes = static_cast<const std::uint8_t*>(data);
    c.output.insert(c.output.end(), bytes, bytes + size);
}

bool WebServer::send(int viewer_id, Kind kind, const void* data, std::size_t size, bool skippable) {
    for (Connection& c : connections_) {
        if (c.fd < 0 || !c.websocket || c.id != viewer_id) continue;
        const std::size_t queued = c.output.size() - c.output_sent;
        if (skippable && queued > kBusyBytes) {
            ++messages_skipped_;
            return false;
        }
        if (queued + size > kMaxQueuedBytes) {   // hopelessly behind
            drop(c);
            return false;
        }
        queue_frame(c, static_cast<std::uint8_t>(kind), data, size);
        return true;
    }
    return false;
}

int WebServer::broadcast(Kind kind, const void* data, std::size_t size, bool skippable) {
    int sent = 0;
    for (std::size_t i = 0; i < connections_.size(); ++i) {
        Connection& c = connections_[i];
        if (c.fd < 0 || !c.websocket) continue;
        if (send(c.id, kind, data, size, skippable)) {
            ++sent;
            write_to(c);   // try straight away; whatever does not fit waits for poll()
        }
    }
    return sent;
}

}  // namespace tb::telemetry

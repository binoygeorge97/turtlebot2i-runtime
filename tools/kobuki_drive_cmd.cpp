// kobuki_drive_cmd.cpp
//
// Sends one request to a running kobuki_drive and prints what it answers.
//
//   kobuki_drive_cmd [--port 47801] [--no-wait] [--timeout SECONDS] WORD [AMOUNT]
//
//   kobuki_drive_cmd fwd 0.20      forward 20 cm, waits until the move has ended
//   kobuki_drive_cmd turn -10      10 degrees to the right
//   kobuki_drive_cmd --no-wait fwd 0.20   returns as soon as it is accepted, so
//                                         the next one can be sent to keep rolling
//   kobuki_drive_cmd stop | status | clear | quit
//   kobuki_drive_cmd vel 0.05 0    steer by hand: forward 5 cm/s, no turn. One
//                                  request is good for 0.3 s; the teleop server
//                                  repeats it while a key is held
//
// Exit code: 0 the move was done (or the request was carried out), 1 it was
// refused or stopped, 3 nobody answered (kobuki_drive is not running),
// 2 bad usage.
//
// This program cannot move the robot by itself: it only talks to
// kobuki_drive over the loopback interface, and that program decides.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    int port = 47801;
    bool wait = true;
    double timeout_s = 40.0;
    std::string request;
    bool bad_option = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--port" && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (arg == "--no-wait") wait = false;
        else if (arg == "--timeout" && i + 1 < argc) timeout_s = std::atof(argv[++i]);
        else if (arg.rfind("--", 0) == 0) bad_option = true;
        else request += (request.empty() ? "" : " ") + arg;
    }
    if (bad_option || request.empty() || port < 1024 || port > 65535 || request.size() > 100) {
        std::fprintf(stderr, "usage: %s [--port N] [--no-wait] [--timeout S] "
                             "fwd METRES | turn DEGREES | vel M_PER_S DEG_PER_S | stop | status | "
                             "clear | quit\n", argv[0]);
        return 2;
    }

    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(static_cast<std::uint16_t>(port));
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (fd < 0 || ::connect(fd, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) != 0 ||
        ::send(fd, request.data(), request.size(), 0) < 0) {
        std::perror("send");
        return 3;
    }

    // The first answer comes at once; "accepted" and "queued" are followed
    // by a second one when the move has ended.
    int wait_ms = 1000;
    for (;;) {
        pollfd pfd{fd, POLLIN, 0};
        if (::poll(&pfd, 1, wait_ms) <= 0) {
            std::printf("no answer: is kobuki_drive running?\n");
            return 3;
        }
        char buffer[600];
        const ssize_t n = ::recv(fd, buffer, sizeof(buffer) - 1, 0);
        if (n < 0) {  // connection refused: nobody is listening on that port
            std::printf("no answer: kobuki_drive is not running\n");
            return 3;
        }
        buffer[n] = '\0';
        std::printf("%s\n", buffer);
        std::fflush(stdout);
        const std::string answer = buffer;
        const bool more_to_come = answer.rfind("accepted", 0) == 0 || answer.rfind("queued", 0) == 0;
        if (more_to_come && wait) {
            wait_ms = static_cast<int>(timeout_s * 1000.0);
            continue;
        }
        const bool good = more_to_come || answer.rfind("done", 0) == 0 ||
                          answer.rfind("ok", 0) == 0 || answer.rfind("status", 0) == 0;
        return good ? 0 : 1;
    }
}

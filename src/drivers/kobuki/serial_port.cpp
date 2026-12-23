// serial_port.cpp — see serial_port.hpp.

#include "drivers/kobuki/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace tb::kobuki {

namespace {
core::Status errno_failure(const std::string& what) {
    return core::Status::failure(what + ": " + std::strerror(errno));
}
}  // namespace

SerialPort::~SerialPort() { close(); }

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

core::Status SerialPort::open(const std::string& path, Access access) {
    close();
    const int mode = (access == Access::ReadOnly) ? O_RDONLY : O_RDWR;
    fd_ = ::open(path.c_str(), mode | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        return errno_failure("open " + path);
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        return errno_failure("tcgetattr");
    }
    // cfmakeraw: no echo, no line buffering, no byte translation. Exactly the
    // bytes on the wire reach us.
    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);  // ignore modem lines, enable receiver
    tty.c_cflag &= ~CSTOPB;           // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;          // no hardware flow control
    tty.c_cc[VMIN] = 0;               // we use poll(), so never block in read()
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        return errno_failure("tcsetattr");
    }
    tcflush(fd_, (access == Access::ReadOnly) ? TCIFLUSH : TCIOFLUSH);

    // FTDI chips buffer incoming bytes for up to 16 ms by default before
    // handing them to the host. That is most of a 20 ms control period, so
    // ask for low latency. Fails harmlessly on a pseudo terminal.
    serial_struct serial{};
    if (ioctl(fd_, TIOCGSERIAL, &serial) == 0) {
        serial.flags |= ASYNC_LOW_LATENCY;
        ioctl(fd_, TIOCSSERIAL, &serial);
    }
    return core::Status::success();
}

long SerialPort::read_some(std::span<std::uint8_t> out, int timeout_ms) {
    pollfd pfd{fd_, POLLIN, 0};
    const int ready = ::poll(&pfd, 1, timeout_ms);
    if (ready == 0) {
        return 0;  // timeout
    }
    if (ready < 0) {
        return (errno == EINTR) ? 0 : -1;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 &&
        (pfd.revents & POLLIN) == 0) {
        return -1;  // device unplugged or closed
    }
    const ssize_t n = ::read(fd_, out.data(), out.size());
    if (n < 0) {
        return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
    }
    return static_cast<long>(n);
}

core::Status SerialPort::write_all(std::span<const std::uint8_t> bytes) {
    std::size_t written = 0;
    while (written < bytes.size()) {
        const ssize_t n = ::write(fd_, bytes.data() + written, bytes.size() - written);
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            return errno_failure("write");
        }
        written += static_cast<std::size_t>(n);
    }
    return core::Status::success();
}

}  // namespace tb::kobuki

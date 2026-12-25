// serial_port.hpp
//
// A thin wrapper around a Linux serial device (/dev/ttyUSB0, or a pseudo
// terminal from the fake Kobuki). Raw mode, 8N1, no flow control.
//
// It owns the file descriptor and closes it on destruction. Reads use poll()
// with a timeout so the control loop can notice when the base goes silent.

#pragma once

#include <cstdint>
#include <span>
#include <string>

#include "core/realtime.hpp"

namespace tb::kobuki {

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // Opens `path` at 115200 baud, raw mode. Also asks the FTDI driver for
    // low-latency mode; that part is best-effort (a pseudo terminal has no
    // such setting).
    //
    // Access::ReadOnly opens the device without write permission, so a
    // listen-only tool cannot send the base anything even by mistake;
    // write_all() then fails.
    enum class Access { ReadWrite, ReadOnly };
    core::Status open(const std::string& path, Access access = Access::ReadWrite);
    void close();
    bool is_open() const noexcept { return fd_ >= 0; }

    // Waits up to `timeout_ms` for data, then reads what is available into
    // `out`. Returns bytes read, 0 on timeout, -1 on error.
    long read_some(std::span<std::uint8_t> out, int timeout_ms);

    // Writes every byte or fails.
    core::Status write_all(std::span<const std::uint8_t> bytes);

    int fd() const noexcept { return fd_; }

private:
    int fd_ = -1;
};

}  // namespace tb::kobuki

// Minimal non-blocking serial port (POSIX termios), raw 8N1.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace robot_hardware
{

class SerialPort
{
public:
  ~SerialPort();

  // Open the port at the given baud rate. Returns false and sets error() on failure.
  bool open(const std::string & port, int baud_rate);
  void close();
  bool is_open() const {return fd_ >= 0;}

  // Read the bytes available now (never waits). Returns the count, or -1 on error.
  long read_some(uint8_t * buffer, size_t size);
  // Write all bytes, waiting at most timeout_ms for room in the output buffer.
  bool write_all(const uint8_t * data, size_t size, int timeout_ms = 20);

  const std::string & error() const {return error_;}

private:
  int fd_ = -1;
  std::string error_;
};

}  // namespace robot_hardware

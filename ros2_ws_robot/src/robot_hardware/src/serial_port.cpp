#include "robot_hardware/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace robot_hardware
{

namespace
{
speed_t to_speed(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: return 0;  // not a standard rate: set with termios2 (custom_baud.cpp)
  }
}
}  // namespace

bool set_custom_baud(int fd, int baud_rate);

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & port, int baud_rate)
{
  close();
  if (baud_rate <= 0) {
    error_ = "invalid baud rate " + std::to_string(baud_rate);
    return false;
  }
  const speed_t standard = to_speed(baud_rate);
  const speed_t speed = standard != 0 ? standard : B38400;  // replaced below for a custom rate
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error_ = "cannot open " + port + ": " + std::strerror(errno);
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error_ = std::string("tcgetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~(CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error_ = std::string("tcsetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  if (standard == 0 && !set_custom_baud(fd_, baud_rate)) {
    error_ = "cannot set the baud rate " + std::to_string(baud_rate) + ": " + std::strerror(errno);
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  error_.clear();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

long SerialPort::read_some(uint8_t * buffer, size_t size)
{
  if (fd_ < 0) {
    error_ = "port not open";
    return -1;
  }
  ssize_t n = ::read(fd_, buffer, size);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    error_ = std::string("read: ") + std::strerror(errno);
    return -1;
  }
  return n;
}

bool SerialPort::write_all(const uint8_t * data, size_t size, int timeout_ms)
{
  if (fd_ < 0) {
    error_ = "port not open";
    return false;
  }
  size_t done = 0;
  while (done < size) {
    ssize_t n = ::write(fd_, data + done, size - done);
    if (n > 0) {
      done += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      error_ = std::string("write: ") + std::strerror(errno);
      return false;
    }
    pollfd pfd{fd_, POLLOUT, 0};
    if (poll(&pfd, 1, timeout_ms) <= 0) {
      error_ = "write timeout";
      return false;
    }
  }
  return true;
}

}  // namespace robot_hardware

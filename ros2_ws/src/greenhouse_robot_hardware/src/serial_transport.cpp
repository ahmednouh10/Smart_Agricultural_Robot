#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "greenhouse_robot_hardware/transport.hpp"

namespace greenhouse_robot_hardware
{

static speed_t to_speed(uint32_t b)
{
  switch (b) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    default: return 0;
  }
}

bool SerialTransport::open(std::string & err)
{
  const speed_t sp = to_speed(baud_);
  if (!sp) {err = "unsupported baud rate " + std::to_string(baud_); return false;}
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {err = "open " + port_ + ": " + std::strerror(errno); return false;}
  termios t{};
  if (tcgetattr(fd_, &t) != 0) {
    // a pty from fake_esp32_pty may refuse some attributes; raw mode below is best effort there
    err = "tcgetattr " + port_ + ": " + std::strerror(errno); ::close(fd_); fd_ = -1; return false;
  }
  cfmakeraw(&t); t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS; t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
  cfsetispeed(&t, sp); cfsetospeed(&t, sp);
  if (tcsetattr(fd_, TCSANOW, &t) != 0) {err = "tcsetattr " + port_ + ": " + std::strerror(errno); ::close(fd_); fd_ = -1; return false;}
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialTransport::close()
{
  if (fd_ >= 0) {::close(fd_); fd_ = -1;}
}

bool SerialTransport::write(const uint8_t * d, size_t n)
{
  if (fd_ < 0) {return false;}
  size_t done = 0;
  for (int tries = 0; done < n && tries < 100; ++tries) {
    const ssize_t k = ::write(fd_, d + done, n - done);
    if (k > 0) {done += static_cast<size_t>(k);} else if (k < 0 && errno != EAGAIN && errno != EINTR) {return false;}
  }
  return done == n;
}

size_t SerialTransport::read(uint8_t * d, size_t cap)
{
  if (fd_ < 0) {return 0;}
  const ssize_t k = ::read(fd_, d, cap);
  return k > 0 ? static_cast<size_t>(k) : 0;
}

}  // namespace greenhouse_robot_hardware

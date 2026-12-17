// A pseudo-terminal that stands in for one ESP32's USB serial port (fake_esp32_pty, mujoco_esp32_sim): master end + a symlink to the slave.
#pragma once
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace greenhouse_robot_hardware
{

class PtyPort
{
public:
  PtyPort() = default;
  ~PtyPort() {if (linked_) {unlink(link_.c_str());} if (m_ >= 0) {::close(m_);} if (s_ >= 0) {::close(s_);}}
  PtyPort(const PtyPort &) = delete; PtyPort & operator=(const PtyPort &) = delete;
  bool open(const std::string & link)
  {
    link_ = link; m_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (m_ < 0 || grantpt(m_) || unlockpt(m_)) {return false;}
    const char * slave = ptsname(m_); termios t{};
    s_ = ::open(slave, O_RDWR | O_NOCTTY);                       // keep a slave descriptor open: no EIO while nobody is connected
    if (s_ >= 0 && tcgetattr(s_, &t) == 0) {cfmakeraw(&t); tcsetattr(s_, TCSANOW, &t);}
    fcntl(m_, F_SETFL, O_NONBLOCK); unlink(link_.c_str());
    linked_ = symlink(slave, link_.c_str()) == 0; return linked_;
  }
  size_t read(uint8_t * d, size_t cap) {const ssize_t n = ::read(m_, d, cap); return n > 0 ? static_cast<size_t>(n) : 0;}
  bool write(const uint8_t * d, size_t n) {return ::write(m_, d, n) == static_cast<ssize_t>(n);}   // false: nobody reads yet

private:
  std::string link_; int m_ = -1, s_ = -1; bool linked_ = false;
};

}  // namespace greenhouse_robot_hardware

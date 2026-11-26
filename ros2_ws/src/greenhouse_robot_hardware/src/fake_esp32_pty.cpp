// Fake ESP32 behind a pseudo-terminal: exercises the real SerialTransport path without hardware.
//   ros2 run greenhouse_robot_hardware fake_esp32_pty [link_path=/tmp/gh_fake_esp32] [--unhomed]
// then start the robot with port:=/tmp/gh_fake_esp32 transport:=serial.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include "greenhouse_robot_hardware/transport.hpp"

static volatile std::sig_atomic_t g_stop = 0;

int main(int argc, char ** argv)
{
  std::string link = "/tmp/gh_fake_esp32"; bool homed = true;
  for (int i = 1; i < argc; ++i) {if (std::string(argv[i]) == "--unhomed") {homed = false;} else {link = argv[i];}}
  int m = posix_openpt(O_RDWR | O_NOCTTY);
  if (m < 0 || grantpt(m) || unlockpt(m)) {std::perror("pty"); return 1;}
  termios t{}; const char * slave = ptsname(m); int s = open(slave, O_RDWR | O_NOCTTY);   // keep a slave fd: no EIO
  if (s >= 0 && tcgetattr(s, &t) == 0) {cfmakeraw(&t); tcsetattr(s, TCSANOW, &t);}
  fcntl(m, F_SETFL, O_NONBLOCK);
  unlink(link.c_str());
  if (symlink(slave, link.c_str()) != 0) {std::perror("symlink"); return 1;}
  std::signal(SIGINT, [](int) {g_stop = 1;}); std::signal(SIGTERM, [](int) {g_stop = 1;});
  std::printf("fake ESP32 on %s -> %s (config 0x%08X, %s)\n", link.c_str(), slave, gh_hw::kConfigHash, homed ? "homed" : "unhomed");
  std::fflush(stdout);
  gh_hw::FakeEsp32 esp(1234567, homed); uint8_t buf[4096];
  while (!g_stop) {
    const ssize_t n = read(m, buf, sizeof(buf));
    if (n > 0) {esp.receive(buf, static_cast<size_t>(n), greenhouse_robot_hardware::host_now_us());}
    const size_t k = esp.poll(greenhouse_robot_hardware::host_now_us(), buf, sizeof(buf));
    if (k > 0 && write(m, buf, k) < 0) {/* nobody connected yet */}
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  unlink(link.c_str()); close(m); if (s >= 0) {close(s);}
  return 0;
}

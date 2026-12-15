// The two fake ESP32s behind two pseudo-terminals: exercises the real SerialTransport path without hardware.
//   ros2 run greenhouse_robot_hardware fake_esp32_pty [link_prefix=/tmp/gh_fake_esp32] [--unhomed]
// creates <prefix>_arm and <prefix>_base; then start the robot with
//   transport:=serial port_arm:=/tmp/gh_fake_esp32_arm port_base:=/tmp/gh_fake_esp32_base
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include "greenhouse_robot_hardware/fake_esp32.hpp"
#include "greenhouse_robot_hardware/pty_port.hpp"
#include "greenhouse_robot_hardware/transport.hpp"

static volatile std::sig_atomic_t g_stop = 0;

int main(int argc, char ** argv)
{
  using greenhouse_robot_hardware::PtyPort; using greenhouse_robot_hardware::host_now_us;
  std::string prefix = "/tmp/gh_fake_esp32"; bool homed = true;
  for (int i = 1; i < argc; ++i) {if (std::string(argv[i]) == "--unhomed") {homed = false;} else {prefix = argv[i];}}
  std::signal(SIGINT, [](int) {g_stop = 1;}); std::signal(SIGTERM, [](int) {g_stop = 1;});
  PtyPort port[gh_hw::kNumBoards]; std::unique_ptr<gh_hw::FakeEsp32> esp[gh_hw::kNumBoards];
  for (int b = 0; b < gh_hw::kNumBoards; ++b) {
    const std::string link = prefix + "_" + gh_hw::kBoardName[b];
    if (!port[b].open(link)) {std::perror(link.c_str()); return 1;}
    esp[b] = std::make_unique<gh_hw::FakeEsp32>(1234567 + 6419754 * static_cast<int64_t>(b), homed, static_cast<uint8_t>(b));
    std::printf("fake %s ESP32 on %s (config 0x%08X, %s)\n", gh_hw::kBoardName[b], link.c_str(), gh_hw::kConfigHash, homed ? "homed" : "unhomed");
  }
  std::fflush(stdout); uint8_t buf[4096];
  while (!g_stop) {
    for (int b = 0; b < gh_hw::kNumBoards; ++b) {
      const size_t n = port[b].read(buf, sizeof(buf)); if (n > 0) {esp[b]->receive(buf, n, host_now_us());}
      const size_t k = esp[b]->poll(host_now_us(), buf, sizeof(buf)); if (k > 0) {port[b].write(buf, k);}
    }
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  return 0;
}

// Byte transports for the SystemInterface: the real serial port, or the in-process fake ESP32.
#pragma once
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "greenhouse_robot_hardware/fake_esp32.hpp"

namespace greenhouse_robot_hardware
{

inline uint64_t host_now_us()
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
}

class Transport
{
public:
  virtual ~Transport() = default;
  virtual bool open(std::string & err) = 0;
  virtual void close() = 0;
  virtual bool write(const uint8_t * d, size_t n) = 0;   // whole buffer or false
  virtual size_t read(uint8_t * d, size_t cap) = 0;      // non-blocking: 0 = nothing available
};

// POSIX serial port, raw 8N1, non-blocking.
class SerialTransport : public Transport
{
public:
  SerialTransport(std::string port, uint32_t baud) : port_(std::move(port)), baud_(baud) {}
  ~SerialTransport() override {close();}
  bool open(std::string & err) override;
  void close() override;
  bool write(const uint8_t * d, size_t n) override;
  size_t read(uint8_t * d, size_t cap) override;

private:
  std::string port_; uint32_t baud_; int fd_ = -1;
};

// In-process fake ESP32 on the host's steady clock.
class FakeTransport : public Transport
{
public:
  FakeTransport(int64_t clock_offset_us, bool start_homed, uint8_t board) : esp_(clock_offset_us, start_homed, board) {}
  void set_silent(bool s) {silent_ = s;}   // tests: cable unplugged (nothing arrives in either direction)
  bool open(std::string &) override {return true;}
  void close() override {}
  bool write(const uint8_t * d, size_t n) override {if (!silent_) {esp_.receive(d, n, host_now_us());} return true;}
  size_t read(uint8_t * d, size_t cap) override {const size_t n = esp_.poll(host_now_us(), d, cap); return silent_ ? 0 : n;}
  gh_hw::FakeEsp32 & esp() {return esp_;}

private:
  gh_hw::FakeEsp32 esp_; bool silent_ = false;
};

}  // namespace greenhouse_robot_hardware

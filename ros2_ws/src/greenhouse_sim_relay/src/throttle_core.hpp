// Pure logic of topic_throttle (no ROS): parse "in:out:max_hz" entries and decide which messages pass.
#pragma once
#include <stdexcept>
#include <string>
#include <vector>

namespace greenhouse_sim_relay
{

struct Route
{
  std::string in, out;
  double max_hz = 0.0;
};

// "in_topic:out_topic:max_hz"; max_hz > 0. Throws std::invalid_argument on a malformed entry.
inline Route parseRoute(const std::string & s)
{
  const auto a = s.find(':');
  const auto b = a == std::string::npos ? std::string::npos : s.find(':', a + 1);
  if (a == std::string::npos || b == std::string::npos || s.find(':', b + 1) != std::string::npos) {
    throw std::invalid_argument("route must be in:out:max_hz, got '" + s + "'");
  }
  Route r{s.substr(0, a), s.substr(a + 1, b - a - 1), 0.0};
  try {
    r.max_hz = std::stod(s.substr(b + 1));
  } catch (const std::exception &) {
    throw std::invalid_argument("bad max_hz in '" + s + "'");
  }
  if (r.in.empty() || r.out.empty() || r.in == r.out || !(r.max_hz > 0.0)) {
    throw std::invalid_argument("route needs two different topics and max_hz > 0: '" + s + "'");
  }
  return r;
}

// passes a message when at least 1/max_hz seconds (wall clock) went by since the last passed one; the first one always passes.
// A slower input passes unchanged. The gate keeps a small tolerance (2 %) so a source at exactly max_hz is not halved by jitter.
class RateGate
{
public:
  explicit RateGate(double max_hz) : period_(0.98 / max_hz) {}
  bool pass(double t_now)
  {
    if (!started_ || t_now - last_ >= period_) {
      started_ = true;
      last_ = t_now;
      return true;
    }
    return false;
  }

private:
  double period_;
  double last_ = 0.0;
  bool started_ = false;
};

}  // namespace greenhouse_sim_relay

// One-shot mode requests (PROTOCOL.md 5.7): each request is written for one control cycle, then 0 for one cycle, so the hardware plugin, which
// acts on a change of the value, sees every request, also the same one twice and several in one cycle. No ROS: unit-tested alone.
#pragma once
#include <cmath>
#include <deque>
#include <mutex>

namespace greenhouse_robot_controllers
{
class ModeRequestQueue
{
public:
  static constexpr size_t kMax = 16;
  // from the subscription thread; false = not a request (1 enable, 2 hold, 3 home arm, 4 home steering, 5 clear fault) or the queue is full
  bool push(double v)
  {
    if (!(v >= 1.0 && v <= 5.0) || v != std::floor(v)) {return false;}
    std::lock_guard<std::mutex> lk(m_);
    if (v == 2.0) {q_.clear();}                       // HOLD: whatever was still waiting is void
    if (q_.size() >= kMax) {return false;}
    q_.push_back(v); return true;
  }
  // from the control loop (never waits): the value to write in this cycle
  double next()
  {
    if (wrote_) {wrote_ = false; return 0.0;}
    std::unique_lock<std::mutex> lk(m_, std::try_to_lock);
    if (!lk.owns_lock() || q_.empty()) {return 0.0;}  // busy: next cycle
    const double v = q_.front(); q_.pop_front(); wrote_ = true; return v;
  }
  void clear() {std::lock_guard<std::mutex> lk(m_); q_.clear(); wrote_ = false;}

private:
  std::mutex m_; std::deque<double> q_; bool wrote_ = false;
};
}  // namespace greenhouse_robot_controllers

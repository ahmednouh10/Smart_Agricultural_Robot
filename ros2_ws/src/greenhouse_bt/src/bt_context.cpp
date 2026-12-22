#include "greenhouse_bt/bt_context.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>

namespace greenhouse_bt
{

std::string jsonEscape(const std::string & s)
{
  std::string o;
  for (const char c : s) {
    if (c == '"' || c == '\\') {o += '\\'; o += c;}
    else if (c == '\n') {o += "\\n";}
    else if (static_cast<unsigned char>(c) < 0x20) {char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o += b;}
    else {o += c;}
  }
  return o;
}

void FaultLatch::raise(const std::string & reason)
{
  std::lock_guard<std::mutex> lk(m_);
  ++count_;
  if (bypass_) {last_bypassed_ = reason; return;}   // sim_safety_bypass (DIAGNOSTIC): recorded, not latched
  if (!set_) {
    set_ = true;
    reason_ = reason;
  }
}
void FaultLatch::setBypass(bool on)
{
  std::lock_guard<std::mutex> lk(m_);
  bypass_ = on;
}
std::string FaultLatch::lastBypassed() const
{
  std::lock_guard<std::mutex> lk(m_);
  return last_bypassed_;
}
void FaultLatch::clear()
{
  std::lock_guard<std::mutex> lk(m_);
  set_ = false;
  reason_.clear();
}
bool FaultLatch::isSet() const {std::lock_guard<std::mutex> lk(m_); return set_;}
std::string FaultLatch::reason() const {std::lock_guard<std::mutex> lk(m_); return reason_;}
int FaultLatch::raiseCount() const {std::lock_guard<std::mutex> lk(m_); return count_;}

BtContext::BtContext(rclcpp::Node::SharedPtr n, const BtParams & params)
: node(std::move(n)), p(params)
{
  latch.setBypass(p.sim_safety_bypass);
  if (p.sim_safety_bypass && node) {
    RCLCPP_WARN(node->get_logger(), "DIAGNOSTIC sim_safety_bypass = true: SystemHealthy, the fault latch and the homing gate only LOG "
      "(simulation only, student request 2026-12-06); this run is context, not a result");
  }
  cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions so;
  so.callback_group = cbg;
  auto be = rclcpp::QoS(5).best_effort();

  subs_.push_back(node->create_subscription<greenhouse_interfaces::msg::SafetyStatus>(
      "/safety/status", be, [this](greenhouse_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
        if (m->homing) {++homing_msgs;}
        noteBattery(m->battery_v);
        safety.set(*m);
      }, so));
  subs_.push_back(node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", be, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        joints.set(*m);
        auto & pv = pj_;
        std::lock_guard<std::mutex> lk(pj_.m);
        const auto now = SteadyClock::now();
        if (pv.have && pv.js.position.size() == m->position.size() && !m->position.empty()) {
          const double dt = std::chrono::duration<double>(now - pv.t).count();
          if (dt > 1e-4) {
            double mx = 0.0;
            for (std::size_t i = 0; i < m->position.size(); ++i) {
              mx = std::max(mx, std::abs(m->position[i] - pv.js.position[i]) / dt);
            }
            pv.derived = mx;
          }
        }
        pv.js = *m;
        pv.t = now;
        pv.have = true;
      }, so));
  subs_.push_back(node->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", be, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom.set(*m);}, so));
  subs_.push_back(node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "/arm_controller/joint_trajectory", be,
      [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr) {servo_output_seen.set(1);}, so));
  auto st = rclcpp::QoS(1).transient_local().reliable();
  subs_.push_back(node->create_subscription<action_msgs::msg::GoalStatusArray>(
      p.fjt_action + "/_action/status", st,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr m) {fjt_status.set(*m);}, so));
  subs_.push_back(node->create_subscription<action_msgs::msg::GoalStatusArray>(
      p.move_arm_action + "/_action/status", st,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr m) {move_arm_status.set(*m);}, so));
  subs_.push_back(node->create_subscription<std_msgs::msg::String>(
      "/bt/operator_command", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(cmd_m_);
        cmds_.emplace_back(++cmd_seq_, m->data);
        while (cmds_.size() > 64) {cmds_.pop_front();}
      }, so));

  lock_pub_ = node->create_publisher<std_msgs::msg::Bool>("/hold_chassis", rclcpp::QoS(1).reliable());
  zero_pub_ = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_hold", rclcpp::QoS(1).reliable());
  mode_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(p.mode_command_topic, rclcpp::QoS(10).reliable());
  status_pub_ = node->create_publisher<std_msgs::msg::String>("/bt/status", rclcpp::QoS(10).reliable());
  events_pub_ = node->create_publisher<std_msgs::msg::String>("/bt/events", rclcpp::QoS(100).reliable());
  if (p.transit_prefetch) {   // CANDIDATE, amendment 6 (speed-up B)
    prefetch_pub_ = node->create_publisher<greenhouse_interfaces::action::MoveArm::Goal>("/arm_commander/prefetch", rclcpp::QoS(1).reliable());
  }

  const auto period = std::chrono::duration<double>(1.0 / p.chassis_rate_hz);
  timer_ = node->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() {tick10Hz();}, cbg);
}

void BtContext::noteBattery(double v)
{
  std::lock_guard<std::mutex> lk(batt_m_);
  const bool low = std::isfinite(v) && v > 1.0 && v < p.battery_min_v;   // NaN or 0: not measured
  if (low && !batt_low_) {batt_low_since_ = SteadyClock::now();}
  batt_low_ = low;
  batt_v_ = v;
}
bool BtContext::batteryLow(double & v) const
{
  std::lock_guard<std::mutex> lk(batt_m_);
  v = batt_v_;
  return batt_low_ && std::chrono::duration<double>(SteadyClock::now() - batt_low_since_).count() >= p.battery_low_s;
}

void BtContext::tick10Hz()
{
  std_msgs::msg::Bool b;
  b.data = lock_.load();
  lock_pub_->publish(b);
  if (zero_.load()) {zero_pub_->publish(geometry_msgs::msg::Twist());}   // all fields 0: explicit stop at priority 255
  pollRestores();
}

bool BtContext::allowMotionSend(const std::string & who)
{
  if (g_in_halt) {
    ++halt_violations;
    RCLCPP_ERROR(node->get_logger(), "motion goal sent from onHalted by %s: forbidden", who.c_str());
    return false;
  }
  return true;
}

std::uint64_t BtContext::commandSeq() const {std::lock_guard<std::mutex> lk(cmd_m_); return cmd_seq_;}

bool BtContext::commandSince(const std::string & cmd, std::uint64_t since_seq) const
{
  std::lock_guard<std::mutex> lk(cmd_m_);
  for (const auto & c : cmds_) {
    if (c.first > since_seq && c.second == cmd) {return true;}
  }
  return false;
}

void BtContext::sendMode(int mode)
{
  std_msgs::msg::Float64MultiArray m;
  m.data = {static_cast<double>(mode)};
  mode_pub_->publish(m);
}

void BtContext::notify(const std::string & text)
{
  std_msgs::msg::String s;
  s.data = text;
  status_pub_->publish(s);
  RCLCPP_INFO(node->get_logger(), "%s", text.c_str());
}

void BtContext::emit(const std::string & name, const std::string & detail)
{
  Event e;
  e.t_ros = node->now().seconds();
  e.t_wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  e.name = name;
  e.detail = detail;
  {
    std::lock_guard<std::mutex> lk(ev_m_);
    events_.push_back(e);
    if (events_.size() > 100000) {events_.erase(events_.begin(), events_.begin() + 50000);}
  }
  std::ostringstream os;
  os << std::fixed << std::setprecision(6);   // the default (6 digits) rounds the wall time to 10 000 s
  os << "{\"t_ros\":" << e.t_ros << ",\"t_wall\":" << e.t_wall << ",\"event\":\"" << jsonEscape(name) << "\",\"detail\":\"" << jsonEscape(detail) << "\"}";
  std_msgs::msg::String s;
  s.data = os.str();
  events_pub_->publish(s);
}

std::vector<Event> BtContext::events() const {std::lock_guard<std::mutex> lk(ev_m_); return events_;}

bool BtContext::systemHealthy(double max_age_ms, std::string & reason) const
{
  if (systemHealthyRaw(max_age_ms, reason)) {return true;}
  if (!p.sim_safety_bypass) {return false;}
  // DIAGNOSTIC sim_safety_bypass: report what the guard would have stopped (once per new reason) and let the mission continue
  {
    std::lock_guard<std::mutex> lk(bypass_m_);
    if (reason != last_bypass_reason_) {
      last_bypass_reason_ = reason;
      if (node) {RCLCPP_WARN(node->get_logger(), "SAFETY GUARD BYPASSED (sim_safety_bypass): %s", reason.c_str());}
    }
  }
  reason = "BYPASSED: " + reason;
  return true;
}

bool BtContext::systemHealthyRaw(double max_age_ms, std::string & reason) const
{
  if (latch.isSet()) {reason = "fault latch: " + latch.reason(); return false;}
  greenhouse_interfaces::msg::SafetyStatus s;
  double age = 0.0;
  if (!safety.get(s, age)) {reason = "no /safety/status received"; return false;}
  if (age > max_age_ms) {
    std::ostringstream os;
    os << "/safety/status stale (" << age << " ms)";
    reason = os.str();
    return false;
  }
  if (!hardwareOk(s, reason)) {return false;}
  const ArmState st = arm.state();
  if ((st == ArmState::PlannedMotion || st == ArmState::ServoActive) && !s.position_valid_arm) {
    reason = "arm position not valid while the arm moves";
    return false;
  }
  return true;
}

bool BtContext::hardwareOk(const greenhouse_interfaces::msg::SafetyStatus & s, std::string & reason)
{
  if (s.estop) {reason = "E-stop"; return false;}
  if (s.watchdog) {reason = "ESP32 watchdog"; return false;}
  if (s.fault) {reason = "ESP32 fault " + std::to_string(s.fault_code); return false;}
  if (!s.link_ok) {reason = "ESP32 link lost"; return false;}
  if (!s.enabled) {reason = "motors not enabled"; return false;}
  if (!s.controllers_ok) {reason = "controllers not active"; return false;}
  if (!s.clock_ok) {reason = "clock / joint states not ok"; return false;}
  return true;
}

double BtContext::maxJointSpeed() const
{
  sensor_msgs::msg::JointState js;
  double age = 0.0;
  if (!joints.get(js, age)) {return -1.0;}
  if (age > 500.0) {return -1.0;}   // stale joint states: unknown
  if (!js.velocity.empty() && js.velocity.size() == js.name.size()) {
    double mx = 0.0;
    bool any = false;
    for (std::size_t i = 0; i < js.name.size(); ++i) {
      if (std::find(p.arm_joint_names.begin(), p.arm_joint_names.end(), js.name[i]) != p.arm_joint_names.end()) {
        mx = std::max(mx, std::abs(js.velocity[i]));
        any = true;
      }
    }
    return any ? mx : -1.0;
  }
  std::lock_guard<std::mutex> lk(pj_.m);
  return pj_.derived;
}

void BtContext::watchRestore(
  std::shared_ptr<AsyncCall<ApplyScene>> call, double timeout_s, const std::string & what,
  std::shared_ptr<AsyncCall<ApplyScene>> after, std::function<void()> start)
{
  Watch w;
  w.call = std::move(call);
  w.timeout_s = timeout_s;
  w.deadline = SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(timeout_s));
  w.what = what;
  w.after = std::move(after);
  w.start = std::move(start);
  w.started = !w.start;
  std::lock_guard<std::mutex> lk(watch_m_);
  watches_.push_back(std::move(w));
}

void BtContext::pollRestores()
{
  std::vector<std::string> bad;
  std::vector<std::function<void()>> to_start;
  {
    std::lock_guard<std::mutex> lk(watch_m_);
    for (auto it = watches_.begin(); it != watches_.end();) {
      if (!it->started) {
        const bool pre_over = !it->after || !it->after->pending() || SteadyClock::now() > it->deadline;
        if (pre_over) {
          to_start.push_back(it->start);
          it->started = true;
          it->deadline = SteadyClock::now() +
            std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(it->timeout_s));
        }
        ++it;
        continue;
      }
      if (it->call->done()) {
        auto r = it->call->response();
        if (!r || !r->success) {bad.push_back(it->what + ": ApplyPlanningScene refused");}
        it = watches_.erase(it);
      } else if (SteadyClock::now() > it->deadline) {
        it->call->forget();
        bad.push_back(it->what + ": ApplyPlanningScene not answered");
        it = watches_.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (auto & f : to_start) {f();}   // outside the lock: sends the ordered restore
  for (const auto & b : bad) {
    latch.raise("ACM restore failed: " + b);
    RCLCPP_ERROR(node->get_logger(), "ACM restore failed: %s", b.c_str());
  }
}

int BtContext::outstandingRestores() const {std::lock_guard<std::mutex> lk(watch_m_); return static_cast<int>(watches_.size());}

void BtContext::rememberLeaf(const std::string & id, const geometry_msgs::msg::PoseStamped & coarse, const std::string &)
{
  std::lock_guard<std::mutex> lk(leaf_m_);
  leaves_[id] = coarse;
}
bool BtContext::leafPose(const std::string & id, geometry_msgs::msg::PoseStamped & out) const
{
  std::lock_guard<std::mutex> lk(leaf_m_);
  auto it = leaves_.find(id);
  if (it == leaves_.end()) {return false;}
  out = it->second;
  return true;
}

}  // namespace greenhouse_bt

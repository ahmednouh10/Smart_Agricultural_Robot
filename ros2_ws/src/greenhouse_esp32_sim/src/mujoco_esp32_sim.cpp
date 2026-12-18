// mujoco_esp32_sim: the two simulated ESP32s (arm, base) in one process (roadmap step 3; two boards since 2026-12-15). The portable firmware core + honest actuator models + MuJoCo,
// behind two pseudo-terminals, <link>_arm and <link>_base, that speak the real serial protocol. Start the robot with
//   ros2 launch greenhouse_robot_bringup real.launch.py transport:=serial port:=<link>_robot   (one board since 2026-12-18)
// Usage:
//   mujoco_esp32_sim --model robot.xml --motors motors.yaml --link /path/to/pty [--set a.b.c=v ...] [--keyframe home]
//       [--log run.bin --log-dec 1] [--rtf-log run.rtf.csv] [--leaf-bodies a,b] [--no-ros] [--unhomed]
//   mujoco_esp32_sim --selftest --model robot.xml --motors motors.yaml        (no pty, no ROS: smoke test, exit code)
// Wall-clock paced: the physics catches up to the host steady clock (as FakeEsp32); the lag is logged every second.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_resource.hpp"
#include "greenhouse_esp32_sim/mujoco_esp32.hpp"
#include "greenhouse_robot_hardware/pty_port.hpp"
#include "greenhouse_robot_hardware/transport.hpp"
#include "mujoco_ros2_control_msgs/msg/free_joint_state_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

using gh_sim::MujocoEsp32;
using greenhouse_robot_hardware::host_now_us;
static volatile std::sig_atomic_t g_stop = 0;

namespace
{
struct Args
{
  std::string model, motors, link = "/tmp/gh_sim_esp32", keyframe = "home", log, rtf_log, leaf_bodies, plugin_dir;
  std::vector<std::string> sets; int log_dec = 1; bool ros = true, homed = true, selftest = false; double battery = -1.0;
};

Args parse(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i]; auto next = [&]() -> std::string {if (i + 1 >= argc) {std::fprintf(stderr, "missing value for %s\n", s.c_str()); std::exit(2);} return argv[++i];};
    if (s == "--model") {a.model = next();} else if (s == "--motors") {a.motors = next();} else if (s == "--link") {a.link = next();}
    else if (s == "--set") {a.sets.push_back(next());} else if (s == "--keyframe") {a.keyframe = next();} else if (s == "--log") {a.log = next();}
    else if (s == "--log-dec") {a.log_dec = std::stoi(next());} else if (s == "--rtf-log") {a.rtf_log = next();}
    else if (s == "--leaf-bodies") {a.leaf_bodies = next();} else if (s == "--no-ros") {a.ros = false;} else if (s == "--unhomed") {a.homed = false;}
    else if (s == "--selftest") {a.selftest = true; a.ros = false;} else if (s == "--plugin-dir") {a.plugin_dir = next();}
    else if (s == "--battery") {a.battery = std::stod(next());}
    else {std::fprintf(stderr, "unknown argument %s\n", s.c_str()); std::exit(2);}
  }
  if (a.model.empty() || a.motors.empty()) {std::fprintf(stderr, "--model and --motors are required\n"); std::exit(2);}
  return a;
}

void load_plugins(const std::string & dir_arg)
{
  std::string dir = dir_arg;
  if (dir.empty()) {
    std::string content, prefix;
    if (ament_index_cpp::get_resource("mujoco_plugins", "greenhouse_mujoco_plugins", content, &prefix)) {
      while (!content.empty() && (content.back() == '\n' || content.back() == ' ')) {content.pop_back();}
      dir = prefix + "/" + content;
    }
  }
  if (dir.empty() || !std::filesystem::exists(dir)) {return;}
  for (const auto & e : std::filesystem::directory_iterator(dir)) {
    if (e.path().extension() == ".so") {mj_loadPluginLibrary(e.path().c_str());}
  }
}

mjModel * load_model(const Args & a)
{
  load_plugins(a.plugin_dir);
  char err[1000] = "";
  mjModel * m = mj_loadXML(a.model.c_str(), nullptr, err, sizeof(err));
  if (!m) {std::fprintf(stderr, "cannot load %s: %s\n", a.model.c_str(), err); std::exit(1);}
  return m;
}

gh_sim::Params load_params(const Args & a)
{
  gh_sim::Params p = gh_sim::Params::from_file(a.motors);
  for (const auto & s : a.sets) {p.set_assignment(s);}
  return p;
}

// ---- snapshot for the publisher thread ---------------------------------------------------------------------------------
struct Snapshot
{
  double t = 0.0; bool valid = false;
  double q[6] = {}, qd[6] = {}, tau[4] = {}, wheel_q[2] = {}, wheel_qd[2] = {};
  double base[7] = {}, base_v[6] = {};
  long slips[4] = {}; double max_load[4] = {}; double rtf = 0.0, lag_ms = 0.0; long ticks = 0; double clamp = 0.0, resync = 0.0, fault = 0.0;
  double duty_rev = 0.0, wheel_rev = 0.0, duty_sq = 0.0, base_disp = 0.0;   // parked-hold hunting (RULES R2/A3)
  double bad_frames = 0.0, cmd_rx = 0.0, state_tx = 0.0, t_po[4] = {}, duty = 0.0, motor_torque = 0.0, kingpin[2] = {};   // flow_monitor extras
  std::vector<double> leaf;     // per leaf body: pose (7) + twist (6)
};

class Publisher
{
public:
  Publisher(const std::vector<std::string> & leaf_names) : leaf_names_(leaf_names)
  {
    node_ = std::make_shared<rclcpp::Node>("mujoco_esp32_sim");
    gt_ = node_->create_publisher<nav_msgs::msg::Odometry>("/ground_truth", 10);
    js_ = node_->create_publisher<sensor_msgs::msg::JointState>("/sim_truth/joint_states", 10);
    dg_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/sim_truth/diag", 10);
    if (!leaf_names_.empty()) {leaf_ = node_->create_publisher<mujoco_ros2_control_msgs::msg::FreeJointStateArray>("/leaf_states", rclcpp::SystemDefaultsQoS());}
    th_ = std::thread([this]() {loop();});
  }
  ~Publisher() {stop_ = true; if (th_.joinable()) {th_.join();}}
  void offer(const Snapshot & s) {std::unique_lock<std::mutex> l(mu_, std::try_to_lock); if (l.owns_lock()) {snap_ = s;}}

private:
  void loop()
  {
    using namespace std::chrono_literals;
    int k = 0;
    while (!stop_ && rclcpp::ok()) {
      std::this_thread::sleep_for(10ms); Snapshot s; {std::lock_guard<std::mutex> l(mu_); s = snap_;}
      if (!s.valid) {continue;}
      const auto now = node_->now();
      nav_msgs::msg::Odometry o; o.header.stamp = now; o.header.frame_id = "world"; o.child_frame_id = "base_link";
      o.pose.pose.position.x = s.base[0]; o.pose.pose.position.y = s.base[1]; o.pose.pose.position.z = s.base[2];
      o.pose.pose.orientation.w = s.base[3]; o.pose.pose.orientation.x = s.base[4]; o.pose.pose.orientation.y = s.base[5]; o.pose.pose.orientation.z = s.base[6];
      o.twist.twist.linear.x = s.base_v[0]; o.twist.twist.linear.y = s.base_v[1]; o.twist.twist.linear.z = s.base_v[2];
      o.twist.twist.angular.x = s.base_v[3]; o.twist.twist.angular.y = s.base_v[4]; o.twist.twist.angular.z = s.base_v[5];
      gt_->publish(o);
      sensor_msgs::msg::JointState j; j.header.stamp = now;
      j.name = {"lift_joint", "shoulder_joint", "elbow_joint", "steering_nut_joint", "wrist_pitch_joint", "right_blade_joint", "rear_right_wheel_joint", "rear_left_wheel_joint"};
      for (int i = 0; i < 6; ++i) {j.position.push_back(s.q[i]); j.velocity.push_back(s.qd[i]); j.effort.push_back(i < 4 ? s.tau[i] : 0.0);}
      for (int i = 0; i < 2; ++i) {j.position.push_back(s.wheel_q[i]); j.velocity.push_back(s.wheel_qd[i]); j.effort.push_back(0.0);}
      js_->publish(j);
      std_msgs::msg::Float64MultiArray d;   // rtf, lag_ms, ticks, slip x4, max_load x4, clamp, resync, fault, sim_time
      // [0] rtf, [1] lag_ms, [2] ticks, [3..6] slips, [7..10] max_load, [11] clamp, [12] resync, [13] fault, [14] sim_time,
      // [15] bad frames, [16] COMMAND frames received, [17] STATE frames sent (cumulative; flow_monitor differentiates),
      // [18..21] T_po(w) of lift/shoulder/elbow/nut [N m] (torque % = |tau_el| / T_po), [22] drive duty, [23] drive motor torque [N m],
      // [24..25] TRUE kingpin angles right/left [rad] (the steering axis is reported through them),
      // [26] duty sign reversals, [27] wheel-count reversals, [28] sum of duty^2 per tick (RMS = sqrt(x / ticks)), [29] max base displacement [m] (cumulative)
      d.data = {s.rtf, s.lag_ms, static_cast<double>(s.ticks), static_cast<double>(s.slips[0]), static_cast<double>(s.slips[1]), static_cast<double>(s.slips[2]),
                static_cast<double>(s.slips[3]), s.max_load[0], s.max_load[1], s.max_load[2], s.max_load[3], s.clamp, s.resync, s.fault, s.t,
                s.bad_frames, s.cmd_rx, s.state_tx, s.t_po[0], s.t_po[1], s.t_po[2], s.t_po[3], s.duty, s.motor_torque, s.kingpin[0], s.kingpin[1],
                s.duty_rev, s.wheel_rev, s.duty_sq, s.base_disp};
      dg_->publish(d);
      if (leaf_ && (k++ % 2) == 0 && s.leaf.size() == leaf_names_.size() * 13) {
        mujoco_ros2_control_msgs::msg::FreeJointStateArray a; a.header.stamp = now;
        for (size_t n = 0; n < leaf_names_.size(); ++n) {
          mujoco_ros2_control_msgs::msg::FreeJointState f; f.name = leaf_names_[n]; const double * v = &s.leaf[13 * n];
          f.pose.header.stamp = now; f.twist.header.stamp = now;
          f.pose.pose.position.x = v[0]; f.pose.pose.position.y = v[1]; f.pose.pose.position.z = v[2];
          f.pose.pose.orientation.w = v[3]; f.pose.pose.orientation.x = v[4]; f.pose.pose.orientation.y = v[5]; f.pose.pose.orientation.z = v[6];
          f.twist.twist.linear.x = v[7]; f.twist.twist.linear.y = v[8]; f.twist.twist.linear.z = v[9];
          f.twist.twist.angular.x = v[10]; f.twist.twist.angular.y = v[11]; f.twist.twist.angular.z = v[12];
          a.free_joints.push_back(f);
        }
        leaf_->publish(a);
      }
    }
  }
  std::vector<std::string> leaf_names_; rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr gt_; rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr dg_; rclcpp::Publisher<mujoco_ros2_control_msgs::msg::FreeJointStateArray>::SharedPtr leaf_;
  std::mutex mu_; Snapshot snap_; std::atomic<bool> stop_{false}; std::thread th_;
};

void fill_snapshot(Snapshot & s, MujocoEsp32 & esp, const std::vector<int> & leaf_bodies, double rtf, double lag_ms)
{
  using namespace gh_hw; const mjModel * m = esp.model(); mjData * d = esp.data();
  s.valid = true; s.t = esp.esp_time() * 1e-6; s.rtf = rtf; s.lag_ms = lag_ms; s.ticks = esp.stats().ticks;
  const int axes[6] = {LIFT, SHOULDER, ELBOW, STEER_NUT, WRIST_PITCH, SHEAR};
  for (int i = 0; i < 6; ++i) {s.q[i] = esp.q_true(axes[i]); s.qd[i] = esp.qd_true(axes[i]);}
  for (int i = 0; i < 4; ++i) {s.tau[i] = esp.stepper(i).tau_el; s.slips[i] = esp.stats().slip_events[i]; s.max_load[i] = esp.stats().max_load_ratio[i];}
  for (int k = 0; k < 2; ++k) {s.wheel_q[k] = esp.wheel_q(k); s.wheel_qd[k] = d->qvel[m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, k == 0 ? "rear_right_wheel_joint" : "rear_left_wheel_joint")]];}
  const int bj = mj_name2id(m, mjOBJ_JOINT, "base_free"), qa = m->jnt_qposadr[bj], da = m->jnt_dofadr[bj];
  for (int i = 0; i < 7; ++i) {s.base[i] = d->qpos[qa + i];}
  for (int i = 0; i < 6; ++i) {s.base_v[i] = d->qvel[da + i];}
  s.duty_rev = static_cast<double>(esp.stats().duty_reversals); s.wheel_rev = static_cast<double>(esp.stats().wheel_count_reversals);
  s.duty_sq = esp.stats().duty_sq_sum; s.base_disp = esp.stats().max_base_disp;
  s.bad_frames = esp.bad_frames(); s.cmd_rx = esp.cmd_frames_rx(); s.state_tx = esp.state_frames_tx();
  for (int i = 0; i < 4; ++i) {s.t_po[i] = esp.stepper(i).T_po;}
  s.duty = esp.owner(DRIVE).drive_duty(); s.motor_torque = esp.dc().T_m;
  { static const int kp[2] = {mj_name2id(m, mjOBJ_JOINT, "front_right_steering_joint"), mj_name2id(m, mjOBJ_JOINT, "front_left_steering_joint")};
    for (int k = 0; k < 2; ++k) {s.kingpin[k] = kp[k] >= 0 ? d->qpos[m->jnt_qposadr[kp[k]]] : 0.0;} }
  s.clamp = esp.clamp_count(); s.resync = esp.resync_count(); s.fault = esp.fault_code();
  s.leaf.clear();
  for (int b : leaf_bodies) {
    const int ja = m->body_jntadr[b], q0 = m->jnt_qposadr[ja], d0 = m->jnt_dofadr[ja];
    for (int i = 0; i < 7; ++i) {s.leaf.push_back(d->qpos[q0 + i]);} for (int i = 0; i < 6; ++i) {s.leaf.push_back(d->qvel[d0 + i]);}
  }
}

// ---- selftest: virtual clock, hold the keyframe pose for 5 s, no pty / ROS -----------------------------------------------
int selftest(const Args & a)
{
  using namespace gh_hw;
  mjModel * m = load_model(a); gh_sim::Params p = load_params(a);
  MujocoEsp32::Options o; o.keyframe = a.keyframe; o.clock_offset_us = 0; o.battery_v = a.battery; MujocoEsp32 esp(m, p, o);
  uint64_t t = 1000000; uint16_t seq = 0; uint8_t buf[kMaxFrame], out[16384];
  double q0[6]; const int axes[6] = {LIFT, SHOULDER, ELBOW, STEER_NUT, WRIST_PITCH, SHEAR};
  for (int i = 0; i < 6; ++i) {q0[i] = esp.q_true(axes[i]);}
  const auto w0 = std::chrono::steady_clock::now();
  for (int k = 0; k < 500; ++k) {
    CommandMsg c; c.host_time_us = t; c.t_exec_us = t + static_cast<uint64_t>(kLeadTime * 1e6); c.mode = k == 0 ? ModeRequest::ENABLE : ModeRequest::NONE;
    for (int i = 0; i < kNumAxes; ++i) {c.axis[i].cmd = AxisCmd::TRACK; c.axis[i].ref = i < 6 ? static_cast<float>(q0[i]) : 0.f; c.axis[i].ref_dot = 0.f;}
    esp.receive(buf, encode_frame(c, seq++, buf), t); t += 10000; esp.poll(t, out, sizeof(out));
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
  double drift[6]; double worst_arm = 0.0; for (int i = 0; i < 6; ++i) {drift[i] = esp.q_true(axes[i]) - q0[i]; if (i < 3) {worst_arm = std::max(worst_arm, std::fabs(drift[i]) * (i == 0 ? 1.0 : 0.56));}}
  const auto & s = esp.stats();
  std::printf("selftest: 5.0 s of simulated time in %.2f s wall (%.1fx real time, %d physics steps per tick, dt %.2f ms)\n", wall, 5.0 / wall, esp.nsub(), esp.dt() * 1e3);
  std::printf("  drift lift %.3g m, shoulder %.3g, elbow %.3g, nut %.3g, pitch %.3g, blade %.3g\n", drift[0], drift[1], drift[2], drift[3], drift[4], drift[5]);
  std::printf("  fault %d, clamp %d, resync %d, bad frames %u, slips %ld/%ld/%ld/%ld, base displacement %.3g m, enabled %d\n", esp.core().fault_code(),
    esp.core().clamp_count(), esp.core().resync_count(), esp.bad_frames(), s.slip_events[0], s.slip_events[1], s.slip_events[2], s.slip_events[3], s.max_base_disp, esp.core().enabled());
  bool ok = esp.core().enabled() && !esp.core().fault() && esp.core().clamp_count() == 0 && esp.core().resync_count() == 0 && esp.bad_frames() == 0 && !esp.diverged();
  for (int i = 0; i < 4; ++i) {ok = ok && s.slip_events[i] == 0;}
  ok = ok && std::fabs(drift[0]) < 2e-4 && std::fabs(drift[1]) < 2e-3 && std::fabs(drift[2]) < 2e-3 && std::fabs(drift[3]) < 5e-5 && s.max_base_disp < 2e-3 && 5.0 / wall > 1.0;
  std::printf("selftest %s\n", ok ? "PASS" : "FAIL"); mj_deleteModel(m); return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char ** argv)
{
  Args a = parse(argc, argv);
  if (a.selftest) {return selftest(a);}
  mjModel * m = load_model(a); gh_sim::Params params = load_params(a);
  MujocoEsp32::Options opt; opt.keyframe = a.keyframe; opt.start_homed = a.homed; opt.battery_v = a.battery; opt.two_boards = gh_hw::kNumBoards > 1;
  opt.drive_brake = std::getenv("GH_SIM_DRIVE_BRAKE") != nullptr;   // RULES S9
  if (const char * e = std::getenv("GH_SIM_ENC_JOINT_CPR")) {opt.enc_joint_cpr = std::atoi(e); std::printf("S8 test hook: shoulder/elbow encoders on the joint, %d counts/rev\n", opt.enc_joint_cpr);}
  if (opt.drive_brake) {std::printf("S9 test hook: the drive axis is forced to BRAKE\n");}
  MujocoEsp32 esp(m, params, opt);
  if (!a.log.empty()) {
    if (!esp.open_log(a.log, a.log_dec)) {std::perror("log"); return 1;}
    std::ofstream h(a.log + ".json"); std::stringstream cols; bool first = true;
    for (const auto & c : MujocoEsp32::log_columns()) {cols << (first ? "" : ",") << "\"" << c << "\""; first = false;}
    h << "{\"columns\":[" << cols.str() << "],\"decimation\":" << a.log_dec << ",\"tick_s\":0.001,\"config_hash\":" << gh_hw::kConfigHash << ",\"timestep\":" << esp.dt() << ",\"overrides\":{";
    first = true; for (const auto & kv : params.overrides()) {h << (first ? "" : ",") << "\"" << kv.first << "\":" << kv.second; first = false;}
    h << "}}\n";
  }
  std::vector<std::string> leaf_names; std::vector<int> leaf_ids;
  { std::stringstream ss(a.leaf_bodies); std::string n; while (std::getline(ss, n, ',')) {const int b = mj_name2id(m, mjOBJ_BODY, n.c_str()); if (b >= 0 && m->body_jntnum[b] > 0) {leaf_names.push_back(n); leaf_ids.push_back(b);} else if (!n.empty()) {std::fprintf(stderr, "leaf body %s not found\n", n.c_str());}} }

  greenhouse_robot_hardware::PtyPort port[gh_hw::kNumBoards];
  for (int b = 0; b < gh_hw::kNumBoards; ++b) {
    const std::string link = a.link + "_" + gh_hw::kBoardName[b]; if (!port[b].open(link)) {std::perror(link.c_str()); return 1;}
  }
  std::signal(SIGINT, [](int) {g_stop = 1;}); std::signal(SIGTERM, [](int) {g_stop = 1;});
  std::printf("mujoco_esp32_sim on %s_%s%s (config 0x%08X, dt %.2f ms, %s, model %s)\n", a.link.c_str(), gh_hw::kBoardName[0], gh_hw::kNumBoards > 1 ? " and the other boards" : "", gh_hw::kConfigHash, esp.dt() * 1e3,
    a.homed ? "homed" : "unhomed", a.model.c_str());
  std::fflush(stdout);

  std::unique_ptr<Publisher> pub;
  if (a.ros) {rclcpp::init(argc, argv); pub = std::make_unique<Publisher>(leaf_names);}
  std::ofstream rtf; if (!a.rtf_log.empty()) {rtf.open(a.rtf_log); rtf << "wall_s,sim_s,rtf,lag_max_ms,compute_us_per_tick,ticks\n";}

  uint8_t buf[4096]; Snapshot snap; int rc = 0;
  using clk = std::chrono::steady_clock;
  auto win_start = clk::now(); long win_ticks0 = 0; double win_lag_max = 0.0; double win_compute = 0.0; const auto wall0 = win_start;
  double rtf_now = 1.0, lag_now = 0.0; long snap_cnt = 0;
  while (!g_stop) {
    const auto c0 = clk::now();
    for (int b = 0; b < gh_hw::kNumBoards; ++b) {
      const size_t n = port[b].read(buf, sizeof(buf)); if (n > 0) {esp.receive(buf, n, host_now_us(), b);}
      const size_t k = esp.poll(host_now_us(), buf, sizeof(buf), b); if (k > 0) {port[b].write(buf, k);}
    }
    if (esp.diverged()) {std::fprintf(stderr, "[ERROR] physics diverged: MuJoCo reset the state; the run is invalid (RULES V9)\n"); rc = 3; break;}
    const auto c1 = clk::now(); win_compute += std::chrono::duration<double, std::micro>(c1 - c0).count();
    lag_now = (static_cast<int64_t>(host_now_us()) - esp.sim_host_time_us()) * 1e-3; win_lag_max = std::max(win_lag_max, lag_now);
    if (pub && (++snap_cnt % 10) == 0) {fill_snapshot(snap, esp, leaf_ids, rtf_now, lag_now); pub->offer(snap);}
    const double ws = std::chrono::duration<double>(c1 - win_start).count();
    if (ws >= 1.0) {
      const long dt_ticks = esp.stats().ticks - win_ticks0; rtf_now = dt_ticks * 1e-3 / ws;
      if (rtf.is_open()) {rtf << std::chrono::duration<double>(c1 - wall0).count() << "," << esp.esp_time() * 1e-6 << "," << rtf_now << "," << win_lag_max << ","
        << (dt_ticks > 0 ? win_compute / dt_ticks : 0.0) << "," << esp.stats().ticks << "\n"; rtf.flush();}
      win_start = c1; win_ticks0 = esp.stats().ticks; win_lag_max = 0.0; win_compute = 0.0;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(300));
  }
  pub.reset(); if (a.ros) {rclcpp::shutdown();}
  esp.close_log(); mj_deleteModel(m);
  return rc;
}

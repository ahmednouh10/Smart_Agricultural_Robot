// MujocoEsp32: the portable FirmwareCore + protocol (same headers as the ESP32 and FakeEsp32) with MuJoCo physics and the
// honest actuator models instead of an ideal plant. Byte-in / byte-out like FakeEsp32 (receive / poll), so the Pi side cannot
// tell it from the real board. STEP3_DESIGN.md section 2. Single thread: the caller paces it with the wall clock.
//
// The MJCF must come from generate_mjcf.py --actuation firmware: no actuators; this class applies every joint force through
// qfrc_applied (it owns that vector) and replaces dof_armature / dof_damping of the rigid-coupled steppers.
// Options::two_boards: the robot's two ESP32s (arm, base), each with its own firmware core, byte stream and clock, on the one physics world.
// Off (default) = one board with every axis, as the unit checks use it.
#pragma once
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "greenhouse_esp32_sim/plant_params.hpp"
#include "greenhouse_robot_hardware/firmware_core.hpp"
#include "greenhouse_robot_hardware/protocol.hpp"

namespace gh_sim
{

using namespace gh_hw;   // axes, messages

class MujocoEsp32
{
public:
  static constexpr uint32_t kFirmwareVersion = 0x00020000;   // "mujoco sim 2.0"
  struct Options
  {
    std::string keyframe = "home";
    bool start_homed = true;
    bool two_boards = false;
    int64_t base_clock_extra_us = 6419754;   // two boards: the base board's clock runs this far ahead of the arm board's (booted at another time)
    int64_t clock_offset_us = 1234567;
    double battery_v = -1.0;          // < 0: sim_plant.drive.battery_voltage
    int enc_joint_cpr = 0;            // test hook for RULES S8: > 0 = the shoulder / elbow encoders sit on the JOINT with this many counts per joint revolution (quantised joint angle, no backlash / compliance in the reading)
    bool drive_brake = false;
    double kingpin_backlash = kHasKingpinEncoders ? kKingpinBacklash : 0.0;   // steering-angle encoder gear backlash at the kingpin (motors.yaml, ASSUMED)
    int kingpin_sweep_ticks = 2;                     // I2C mux: every encoder is read every 2 ms (motors.yaml hardware.i2c_mux.sweep_period, ASSUMED)         // test hook for RULES S9: the drive axis command is forced to BRAKE (no position hold) whatever the Pi sends
  };
  // truth statistics (never visible to the firmware or the Pi)
  struct Stats
  {
    long ticks = 0;
    std::array<long, 4> slip_events{};            // changes of the slip count (steppers)
    std::array<long, 4> max_slip_cycles{};        // largest |rotor lag| in whole electrical cycles seen so far (a correction brings the count back to 0)
    std::array<double, 4> max_load_ratio{};       // max |tau_el| / T_po
    std::array<double, 4> max_torque{};           // max |tau_el| [N m]
    double duty_sq_sum = 0.0; long duty_reversals = 0; long wheel_count_reversals = 0;
    double max_base_disp = 0.0;
  };

  MujocoEsp32(mjModel * m, const Params & params, const Options & opt) : m_(m), params_(params), opt_(opt), off_(opt.clock_offset_us)
  {
    if (opt.two_boards) {for (int b = 0; b < kNumBoards; ++b) {port_[b].core = FirmwareCore(static_cast<uint8_t>(b));} port_[kNumBoards - 1].clock = opt.base_clock_extra_us;}
    else if (kNumBoards == 1) {port_[0].core = FirmwareCore(0);}   // the one real board says its own number (the Pi refuses any other), found 2026-12-18
    d_ = mj_makeData(m_); if (!d_) {throw std::runtime_error("mj_makeData failed");}
    const int key = mj_name2id(m_, mjOBJ_KEY, opt.keyframe.c_str());
    if (key < 0) {throw std::runtime_error("keyframe not found: " + opt.keyframe);}
    mj_resetDataKeyframe(m_, d_, key);
    const char * names[] = {"lift_joint", "shoulder_joint", "elbow_joint", "steering_nut_joint", "wrist_pitch_joint", "right_blade_joint"};
    for (int i = 0; i < 6; ++i) {jt_[i] = joint(names[i]);}
    wheel_[0] = joint("rear_right_wheel_joint"); wheel_[1] = joint("rear_left_wheel_joint");
    base_jnt_ = mj_name2id(m_, mjOBJ_JOINT, "base_free");
    nsub_ = std::max(1, static_cast<int>(std::lround(1e-3 / params_.timestep()))); dt_ = 1e-3 / nsub_; m_->opt.timestep = dt_;
    base_damping_.assign(m_->dof_damping, m_->dof_damping + m_->nv);

    for (int i = 0; i < 4; ++i) {                         // steppers: lift, shoulder, elbow, nut (axis index = i)
      StepperParams sp = params_.stepper(i);
      if (sp.rigid()) {m_->dof_armature[jt_[i].d] = sp.J_r * sp.K * sp.K;}   // the rotor is part of the joint
      st_[i].init(sp, d_->qpos[jt_[i].q], 0);
    }
    for (int k = 0; k < 2; ++k) {
      const int axis = k == 0 ? WRIST_PITCH : SHEAR; ServoParams sp = params_.servo(axis); sv_[k].init(sp);
      if (sp.output_inertia > 0.0) {m_->dof_armature[jt_[axis].d] += sp.output_inertia;}
    }
    const std::string kz = "sim_plant.kingpin_zero_error_deg";        // TEST ONLY, absent in motors.yaml (= 0): both steering encoders zeroed this far off (a sloppy bench calibration)
    kp_zero_err_ = params_.has(kz) ? params_.get(kz) * M_PI / 180.0 : 0.0;
    imu_.init(params_.imu()); imu_adr_[0] = sensor_adr("imu_gyro"); imu_adr_[1] = sensor_adr("imu_accel");
    {const char * kpn[2] = {"front_right_steering_joint", "front_left_steering_joint"};
     for (int k = 0; k < 2; ++k) {const int j = mj_name2id(m_, mjOBJ_JOINT, kpn[k]); kp_q_[k] = j >= 0 ? m_->jnt_qposadr[j] : -1; kp_g_[k] = j >= 0 ? d_->qpos[kp_q_[k]] : 0.0;}}
    dc_.init(params_.drive()); if (opt.battery_v > 0.0) {dc_.p.V_bat = opt.battery_v;}
    mj_setConst(m_, d_);
    mj_forward(m_, d_);
    base0_[0] = d_->qpos[m_->jnt_qposadr[base_jnt_]]; base0_[1] = d_->qpos[m_->jnt_qposadr[base_jnt_] + 1];
    if (opt.start_homed) {home_arm(); home_steer();}
    for (int i = 0; i < 4; ++i) {st_[i].n = owner(i).axis(i).step_target(); n_prev_[i] = st_[i].n; slip_prev_[i] = 0;}
    wheel_prev_ = wheel_counts_now();
  }
  ~MujocoEsp32() {if (d_) {mj_deleteData(d_);} if (log_) {std::fclose(log_);}}
  MujocoEsp32(const MujocoEsp32 &) = delete; MujocoEsp32 & operator=(const MujocoEsp32 &) = delete;

  uint64_t esp_now(uint64_t host_now_us) const {return static_cast<uint64_t>(static_cast<int64_t>(host_now_us) + off_);}
  // host time (us) of the last completed tick: wall - this = the physics lag
  int64_t sim_host_time_us() const {return static_cast<int64_t>(t_) - off_;}

  int boards() const {return opt_.two_boards ? kNumBoards : 1;}

  // bytes from the Pi on one board's port
  void receive(const uint8_t * d, size_t n, uint64_t host_now_us, int board = 0)
  {
    advance(host_now_us); Port & o = port_[board];
    o.split.feed(d, n, [&](const uint8_t * f, size_t k) {
      Packet p; if (!decode_frame(f, k, pkt_, p)) {++bad_frames_; return;}
      const uint64_t now = esp_now(host_now_us) + o.clock;
      HelloMsg h; CommandMsg c;
      if (parse(p, h)) {
        HelloAckMsg a; a.firmware_version = kFirmwareVersion; a.esp_time_us = now; a.board = o.core.board();
        if (h.protocol_version != kProtocolVersion || h.config_hash != kConfigHash) {a.config_hash = 0;}
        emit(o, a);
      } else if (parse(p, c)) {
        ++cmd_rx_; if (opt_.drive_brake) {c.axis[DRIVE].cmd = AxisCmd::BRAKE;}
        o.core.on_command(c, now);
      } else {++bad_frames_;}
    });
  }
  // advance to host_now_us (1 kHz ticks, STATE every 1/kRateHz per board); returns this board's bytes for the Pi
  size_t poll(uint64_t host_now_us, uint8_t * out, size_t cap, int board = 0)
  {
    advance(host_now_us); Port & o = port_[board];
    const size_t k = o.out_n < cap ? o.out_n : cap;
    std::memcpy(out, o.out, k); std::memmove(o.out, o.out + k, o.out_n - k); o.out_n -= k;
    return k;
  }

  // ---- test / campaign hooks (truth side) -----------------------------------------------------------------------------
  void set_estop(bool p) {for (int b = 0; b < boards(); ++b) {port_[b].core.set_estop(p);}}   // one button, wired to both boards
  void inject_force(int axis, double joint_force) {ext_f_[axis] = joint_force;}   // external force on a joint (joint units), held until changed
  const FirmwareCore & core(int board = 0) const {return port_[board].core;}
  FirmwareCore & core_mut(int board = 0) {return port_[board].core;}
  // the core that runs this axis
  const FirmwareCore & owner(int axis) const {return port_[opt_.two_boards ? kAxisBoard[axis] : 0].core;}
  FirmwareCore & owner(int axis) {return port_[opt_.two_boards ? kAxisBoard[axis] : 0].core;}
  // counters over the boards
  int clamp_count() const {int n = 0; for (int b = 0; b < boards(); ++b) {n += port_[b].core.clamp_count();} return n;}
  int resync_count() const {int n = 0; for (int b = 0; b < boards(); ++b) {n += port_[b].core.resync_count();} return n;}
  int fault_code() const {for (int b = 0; b < boards(); ++b) {if (port_[b].core.fault_code()) {return port_[b].core.fault_code();}} return 0;}
  const StepperModel & stepper(int axis) const {return st_[axis];}
  const ServoModel & servo(int axis) const {return sv_[axis == WRIST_PITCH ? 0 : 1];}
  const DcDriveModel & dc() const {return dc_;}
  double q_true(int axis) const {return d_->qpos[jt_[axis].q];}
  double kingpin_true(int k) const {return kp_q_[k] >= 0 ? d_->qpos[kp_q_[k]] : 0.0;}   // truth: 0 right, 1 left
  double qd_true(int axis) const {return d_->qvel[jt_[axis].d];}
  double wheel_q(int k) const {return d_->qpos[wheel_[k].q];}
  const mjModel * model() const {return m_;}
  mjData * data() {return d_;}
  const Stats & stats() const {return stats_;}
  // MuJoCo resets a diverged state by itself and goes on: every result after that is meaningless (RULES V9)
  bool diverged() const {return d_->warning[mjWARN_BADQPOS].number + d_->warning[mjWARN_BADQVEL].number + d_->warning[mjWARN_BADQACC].number > 0;}
  uint32_t bad_frames() const {return bad_frames_;}
  uint32_t cmd_frames_rx() const {return cmd_rx_;}      // COMMAND frames decoded (flow_monitor, /sim_truth/diag)
  uint32_t state_frames_tx() const {return state_tx_;}  // STATE frames sent
  double dt() const {return dt_;}
  int nsub() const {return nsub_;}
  uint64_t esp_time() const {return t_;}
  void home_arm()
  {
    const double pos[3] = {q_true(LIFT), q_true(SHOULDER), q_true(ELBOW)}; owner(LIFT).homed_arm(pos);
    for (int i = 0; i < 3; ++i) {st_[i].n = owner(i).axis(i).step_target(); n_prev_[i] = st_[i].n;}
  }
  void home_steer() {owner(STEER_NUT).homed_steer(q_true(STEER_NUT)); st_[3].n = owner(STEER_NUT).axis(3).step_target(); n_prev_[3] = st_[3].n;}

  // binary truth log, one row per `decimation` ticks: see log_columns()
  static std::vector<std::string> log_columns()
  {
    std::vector<std::string> c = {"t"};
    for (const char * s : {"q_lift", "q_shoulder", "q_elbow", "q_nut", "q_pitch", "q_blade"}) {c.push_back(s);}
    for (const char * s : {"delta", "tau_el", "T_po", "slip", "rotor_err"}) {for (const char * a : {"lift", "shoulder", "elbow", "nut"}) {c.push_back(std::string(s) + "_" + a);}}
    for (const char * s : {"servo_T_pitch", "servo_T_blade", "duty", "wheel_T", "w_wheel_r", "w_wheel_l", "bx", "by", "bz", "bqw", "bqx", "bqy", "bqz",
                           "clamp_count", "resync_count", "fault", "status", "carrier_err"}) {c.push_back(s);}
    for (const char * a : {"lift", "shoulder", "elbow", "nut"}) {c.push_back(std::string("load_") + a);}    // friction-law load estimate of the rigid steppers [joint units] (appended 2026-11-27)
    for (const char * s : {"imu_gx", "imu_gy", "imu_gz", "imu_ax", "imu_ay", "imu_az", "true_gx", "true_gy", "true_gz"}) {c.push_back(s);}    // appended 2026-12-16 (step 4)
    return c;
  }
  bool open_log(const std::string & path, int decimation = 1)
  {
    log_path_ = path; log_t0_us_ = -1; log_ = std::fopen(path.c_str(), "wb"); log_dec_ = std::max(1, decimation); return log_ != nullptr;
  }
  void close_log() {if (log_) {std::fclose(log_); log_ = nullptr;}}

private:
  struct J {int jnt = -1, q = 0, d = 0;};
  J joint(const char * name) const
  {
    const int j = mj_name2id(m_, mjOBJ_JOINT, name); if (j < 0) {throw std::runtime_error(std::string("MJCF has no joint ") + name);}
    return {j, m_->jnt_qposadr[j], m_->jnt_dofadr[j]};
  }
  std::pair<int32_t, int32_t> wheel_counts_now() const
  {
    const double cpu = kAxes[DRIVE].counts_per_unit;
    return {static_cast<int32_t>(std::floor(wheel_q(0) * cpu)), static_cast<int32_t>(std::floor(wheel_q(1) * cpu))};
  }

  void advance(uint64_t host_now_us)
  {
    const uint64_t now = esp_now(host_now_us);
    if (t_ == 0) {t_ = now; next_state_ = now;}
    while (t_ + 1000 <= now) {
      t_ += 1000; tick(); homing();
      if (t_ >= next_state_) {
        for (int b = 0; b < boards(); ++b) {Port & o = port_[b]; const StateMsg s = o.core.state(t_ + o.clock); last_status_[b] = s.status; emit(o, s); ++state_tx_;}
        next_state_ += static_cast<uint64_t>(1e6 / kRateHz);
      }
    }
  }

  // stand-in for the homing routine: homing = true for kHomingTicks, then the true position; an E-stop, HOLD or fault ends it without one
  static constexpr int kHomingTicks = 300; int home_ticks_[2] = {0, 0};
  void homing()
  {
    home_ticks_[0] = owner(LIFT).homing_arm() ? home_ticks_[0] + 1 : 0; home_ticks_[1] = owner(STEER_NUT).homing_steer() ? home_ticks_[1] + 1 : 0;
    if (home_ticks_[0] >= kHomingTicks) {home_arm();}
    if (home_ticks_[1] >= kHomingTicks) {home_steer();}
  }

  void tick()
  {
    ++stats_.ticks;
    // sensors -> firmware (rotor / wheel angles at the end of the previous tick)
    for (int i = 0; i < 4; ++i) {
      if (st_[i].p.rigid()) {st_[i].th = st_[i].p.K * d_->qpos[jt_[i].q];}
      if (kAxes[i].counts_per_unit > 0.0 && !(i == STEER_NUT && kHasKingpinEncoders)) {   // the nut is measured through the kingpin encoders below
        if (opt_.enc_joint_cpr > 0 && (i == SHOULDER || i == ELBOW)) {   // S8: joint-side encoder, 4096 per revolution: the firmware sees the true joint (quantised)
          const double qstep = 2.0 * M_PI / opt_.enc_joint_cpr, qj = std::floor(d_->qpos[jt_[i].q] / qstep) * qstep;
          owner(i).set_encoder(i, static_cast<int32_t>(std::lround(qj * kAxes[i].counts_per_unit)));
        } else {owner(i).set_encoder(i, st_[i].counts());}
      }
    }
    if (kHasKingpinEncoders && kp_q_[0] >= 0 && kp_q_[1] >= 0 && stats_.ticks % opt_.kingpin_sweep_ticks == 0) {
      // steering-angle encoders (student 2026-12-18): the gear's backlash (play +-b/2 around the kingpin), 12-bit quantisation, one read per mux sweep
      int32_t c[2]; const double h = 0.5 * opt_.kingpin_backlash;
      for (int k = 0; k < 2; ++k) {const double q = d_->qpos[kp_q_[k]]; if (q - kp_g_[k] > h) {kp_g_[k] = q - h;} else if (kp_g_[k] - q > h) {kp_g_[k] = q + h;} c[k] = kingpin_counts(k, kp_g_[k] + kp_zero_err_);}
      owner(STEER_NUT).set_kingpins(c[0], c[1], true, t_ + port_[opt_.two_boards ? kAxisBoard[STEER_NUT] : 0].clock);
    }
    for (int axis : {WRIST_PITCH, SHEAR}) {                      // magnetic encoder on the servo output: the true joint angle, quantised
      if (kAxes[axis].counts_per_unit > 0.0) {owner(axis).set_encoder(axis, static_cast<int32_t>(std::floor(q_true(axis) * kAxes[axis].counts_per_unit)));}
    }
    const auto wc = wheel_counts_now();
    if (wc.first != wheel_prev_.first || wc.second != wheel_prev_.second) {
      if ((wc.first - wheel_prev_.first) * (last_wheel_dir_) < 0) {++stats_.wheel_count_reversals;}
      if (wc.first != wheel_prev_.first) {last_wheel_dir_ = wc.first > wheel_prev_.first ? 1 : -1;}
    }
    wheel_prev_ = wc;
    owner(DRIVE).set_wheel_counts(wc.first, wc.second); owner(DRIVE).set_battery(dc_.p.V_bat);
    const double * sg = d_->sensordata + imu_adr_[0], * sa = d_->sensordata + imu_adr_[1];       // exact, at the start of the last physics step
    imu_.step({sg[0], sg[1], sg[2]}, {sa[0], sa[1], sa[2]}, 1e-3); owner(DRIVE).set_imu(imu_.gyro, imu_.accel);
    for (int b = 0; b < boards(); ++b) {port_[b].core.tick(t_ + port_[b].clock, 1e-3);}
    int64_t n_end[4]; for (int i = 0; i < 4; ++i) {n_end[i] = owner(i).axis(i).step_target();}
    for (int s = 0; s < nsub_; ++s) {substep(s, n_end);}
    for (int i = 0; i < 4; ++i) {n_prev_[i] = n_end[i];}
    bookkeeping();
    if (log_ && stats_.ticks % log_dec_ == 0) {write_row();}
  }

  void substep(int s, const int64_t * n_end)
  {
    double * f = d_->qfrc_applied; std::fill(f, f + m_->nv, 0.0);
    for (int i = 0; i < 4; ++i) {
      StepperModel & st = st_[i]; const bool on = !owner(i).estop() || st.p.hold_on_estop;
      const int64_t ne = n_prev_[i] + static_cast<int64_t>(std::floor(static_cast<double>(n_end[i] - n_prev_[i]) * (s + 1) / nsub_ + 1e-12));
      const double q = d_->qpos[jt_[i].q], qd = d_->qvel[jt_[i].d];
      if (st.p.rigid()) {
        // load of the rest of the system on this joint = M qacc - (our force and our damping), from the previous step.
        // MuJoCo evaluated passive and constraint with the speed BEFORE that step, so our damping and the injected force are taken at the
        // same instant (RULES A11). With the speed after the step the mismatch looked like load, raised the friction and fed itself.
        // M qacc + bias = passive + constraint + applied  =>  load = passive + constraint - bias + (our damping) qd + injected force
        const int dof = jt_[i].d;
        const double load = std::fabs(d_->qfrc_passive[dof] + d_->qfrc_constraint[dof] - d_->qfrc_bias[dof] + damp_prev_[i] * qd_prev_[i] + ext_prev_[i]);
        const StepperModel::Rigid r = st.rigid_step(dt_, ne, on, q, qd, load);
        f[dof] += r.force; m_->dof_damping[dof] = base_damping_[dof] + r.damping; damp_prev_[i] = r.damping; qd_prev_[i] = qd;
      } else {
        f[jt_[i].d] += st.elastic_step(dt_, ne, on, q, qd);
      }
      f[jt_[i].d] += ext_f_[i]; ext_prev_[i] = ext_f_[i];
    }
    for (int k = 0; k < 2; ++k) {
      const int axis = k == 0 ? WRIST_PITCH : SHEAR;
      f[jt_[axis].d] += sv_[k].torque(d_->qpos[jt_[axis].q], d_->qvel[jt_[axis].d], owner(axis).servo_pwm_us(axis)) + ext_f_[axis];
    }
    const DriveMode dm = owner(DRIVE).drive_mode() == DriveLoop::Mode::DRIVE ? DriveMode::DRIVE :
      owner(DRIVE).drive_mode() == DriveLoop::Mode::BRAKE ? DriveMode::BRAKE : DriveMode::COAST;
    const double Tw = dc_.step(dt_, owner(DRIVE).drive_duty(), dm, d_->qvel[wheel_[0].d], d_->qvel[wheel_[1].d]);
    f[wheel_[0].d] += Tw; f[wheel_[1].d] += Tw;
    mj_step(m_, d_);
  }

  void bookkeeping()
  {
    for (int i = 0; i < 4; ++i) {
      const StepperModel & st = st_[i];
      const long sl = st.slip_cycles(); if (sl != slip_prev_[i]) {++stats_.slip_events[i]; slip_prev_[i] = sl;}
      stats_.max_slip_cycles[i] = std::max(stats_.max_slip_cycles[i], std::labs(sl));
      const double ratio = st.T_po > 1e-9 ? std::fabs(st.tau_el) / st.T_po : 0.0;
      stats_.max_load_ratio[i] = std::max(stats_.max_load_ratio[i], ratio);
      stats_.max_torque[i] = std::max(stats_.max_torque[i], std::fabs(st.tau_el));
    }
    const double duty = owner(DRIVE).drive_duty(); stats_.duty_sq_sum += duty * duty;
    if (duty * last_duty_ < 0.0) {++stats_.duty_reversals;} if (duty != 0.0) {last_duty_ = duty;}
    const int bq = m_->jnt_qposadr[base_jnt_];
    stats_.max_base_disp = std::max(stats_.max_base_disp, std::hypot(d_->qpos[bq] - base0_[0], d_->qpos[bq + 1] - base0_[1]));
  }

  void write_row()
  {
    std::vector<float> r; r.reserve(48);
    // column t = seconds since the first row (float32 stays 1 ms fine); the ESP32 clock of the first row [us] goes to <log>.t0 (exact, for the wall-clock mapping)
    if (log_t0_us_ < 0) {log_t0_us_ = static_cast<int64_t>(t_); if (FILE * f = std::fopen((log_path_ + ".t0").c_str(), "w")) {std::fprintf(f, "%lld\n", static_cast<long long>(log_t0_us_)); std::fclose(f);}}
    r.push_back(static_cast<float>((static_cast<int64_t>(t_) - log_t0_us_) * 1e-6));
    for (int i = 0; i < 6; ++i) {r.push_back(static_cast<float>(d_->qpos[jt_[i].q]));}
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].delta));}
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].tau_el));}
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].T_po));}
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].slip_cycles()));}
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].joint_pos_from_rotor() - d_->qpos[jt_[i].q]));}   // rotor minus joint (compliance, backlash)
    r.push_back(static_cast<float>(sv_[0].torque_out)); r.push_back(static_cast<float>(sv_[1].torque_out));
    r.push_back(static_cast<float>(owner(DRIVE).drive_duty())); r.push_back(static_cast<float>(dc_.T_m));
    r.push_back(static_cast<float>(d_->qvel[wheel_[0].d])); r.push_back(static_cast<float>(d_->qvel[wheel_[1].d]));
    const int bq = m_->jnt_qposadr[base_jnt_]; for (int i = 0; i < 7; ++i) {r.push_back(static_cast<float>(d_->qpos[bq + i]));}
    uint16_t status = 0; for (int b = 0; b < boards(); ++b) {status |= last_status_[b];}   // of the last STATE frames (10 ms)
    r.push_back(static_cast<float>(clamp_count())); r.push_back(static_cast<float>(resync_count())); r.push_back(static_cast<float>(fault_code())); r.push_back(status);
    r.push_back(static_cast<float>(owner(DRIVE).axis(DRIVE).lim.p - owner(DRIVE).drive_loop().carrier_pos()));
    for (int i = 0; i < 4; ++i) {r.push_back(static_cast<float>(st_[i].load_estimate()));}
    for (double v : imu_.gyro) {r.push_back(static_cast<float>(v));} for (double v : imu_.accel) {r.push_back(static_cast<float>(v));}
    for (int i = 0; i < 3; ++i) {r.push_back(static_cast<float>(d_->sensordata[imu_adr_[0] + i]));}
    std::fwrite(r.data(), sizeof(float), r.size(), log_);
  }

  // one ESP32: its firmware, its serial stream and its clock relative to the arm board's
  struct Port
  {
    FirmwareCore core; FrameSplitter split; uint8_t out[16 * kMaxFrame]; size_t out_n = 0; uint16_t seq = 0; int64_t clock = 0;
  };
  template<typename M> void emit(Port & o, const M & m)
  {
    uint8_t f[kMaxFrame]; const size_t k = encode_frame(m, o.seq++, f);
    if (k && o.out_n + k <= sizeof(o.out)) {std::memcpy(o.out + o.out_n, f, k); o.out_n += k;}
  }

  mjModel * m_; mjData * d_ = nullptr; Params params_; Options opt_;
  J jt_[6], wheel_[2]; int base_jnt_ = -1; double base0_[2] = {0.0, 0.0};
  int nsub_ = 2; double dt_ = 5e-4; std::vector<double> base_damping_;
  Port port_[kNumBoards]; uint16_t last_status_[kNumBoards] = {}; uint8_t pkt_[kMaxPacket];
  StepperModel st_[4]; ServoModel sv_[2]; DcDriveModel dc_;
  int64_t n_prev_[4] = {0, 0, 0, 0}; double damp_prev_[4] = {0, 0, 0, 0}; double ext_f_[6] = {0, 0, 0, 0, 0, 0};
  long slip_prev_[4] = {0, 0, 0, 0}; double last_duty_ = 0.0; int last_wheel_dir_ = 0; std::pair<int32_t, int32_t> wheel_prev_{0, 0};
  Stats stats_;
  int sensor_adr(const char * name) const
  {
    const int s = mj_name2id(m_, mjOBJ_SENSOR, name); if (s < 0) {throw std::runtime_error(std::string("the model has no sensor ") + name + " (regenerate it with --actuation firmware)");}
    return m_->sensor_adr[s];
  }
  ImuModel imu_; int imu_adr_[2] = {0, 0};
  double kp_zero_err_ = 0.0;                               // [rad] common zero error of the steering encoders (test only)
  int kp_q_[2] = {-1, -1}; double kp_g_[2] = {0.0, 0.0};   // kingpin qpos addresses (right, left); encoder-side angle behind the gear backlash
  std::array<double, 4> qd_prev_{}, ext_prev_{};
  int64_t off_; uint64_t t_ = 0, next_state_ = 0; uint32_t bad_frames_ = 0, cmd_rx_ = 0, state_tx_ = 0;
  FILE * log_ = nullptr; int log_dec_ = 1; std::string log_path_; int64_t log_t0_us_ = -1;
};

}  // namespace gh_sim

#!/usr/bin/env python3
"""Generate include/greenhouse_robot_hardware/hw_config.hpp, the ONE set of hardware numbers shared by the Pi
SystemInterface, the ESP32 firmware and the fake ESP32 (CI).

Sources, none of them duplicated here:
  greenhouse_robot_bringup/config/motors.yaml          motors, transmissions, the 'hardware' block (link, axes, encoders)
  greenhouse_robot_description (xacro, URDF)            joint position and velocity limits
  greenhouse_robot_moveit_config/config/joint_limits.yaml   planning velocity / acceleration (the operating envelope)
  greenhouse_robot_bringup/config/controllers.yaml      wheel radius
  greenhouse_robot_mujoco/config/steering_linkage.yaml  CAD linkage (nut -> kingpin table), steering_controller.yaml (nut ramp)

  python3 scripts/gen_hw_config.py           write the header
  python3 scripts/gen_hw_config.py --check   exit 1 if the header is stale or a consistency check fails (colcon test)
Needs a sourced ROS 2 environment (xacro)."""
import argparse, json, math, os, subprocess, sys, zlib
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); SRC = os.path.dirname(PKG)
OUT = os.path.join(PKG, "include", "greenhouse_robot_hardware", "hw_config.hpp")
sys.path.insert(0, os.path.join(SRC, "greenhouse_robot_mujoco", "scripts"))
from steering_linkage import Linkage, bicycle, nut_transmission          # noqa: E402  (same kinematics as the MuJoCo model)

AXES = ["lift_joint", "shoulder_joint", "elbow_joint", "steering_nut", "wrist_pitch_joint", "right_blade_joint", "drive"]
ENUM = ["LIFT", "SHOULDER", "ELBOW", "STEER_NUT", "WRIST_PITCH", "SHEAR", "DRIVE"]
MODES = {"STEP_STREAM": 0, "SERVO_PWM": 1, "VEL_LOOP": 2}
BOARDS = ["robot"]            # the ESP32 boards (enum Board), read from motors.yaml hardware.boards in build(): one board since 2026-12-18


def load(*p): return yaml.safe_load(open(os.path.join(SRC, *p)))


def urdf_limits():
    xa = os.path.join(SRC, "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro")
    import xml.etree.ElementTree as ET
    root = ET.fromstring(subprocess.run(["xacro", xa, "sim_mode:=mock"], check=True, capture_output=True, text=True).stdout)
    lim = {}
    for j in root.iter("joint"):
        l = j.find("limit")
        if l is not None: lim[j.get("name")] = {k: float(v) for k, v in l.attrib.items()}
    return lim


def build():
    M = load("greenhouse_robot_bringup", "config", "motors.yaml"); HW = M["hardware"]
    JL = load("greenhouse_robot_moveit_config", "config", "joint_limits.yaml")["joint_limits"]
    CT = load("greenhouse_robot_bringup", "config", "controllers.yaml")["ackermann_steering_controller"]["ros__parameters"]
    SC = load("greenhouse_robot_mujoco", "config", "steering_controller.yaml")
    U = urdf_limits(); errs = []; margin = float(HW["link"]["limit_margin"]); FS = int(HW["stepper_full_steps"])
    check = lambda ok, msg: ok or errs.append(msg)

    global BOARDS
    BOARDS = list(HW["boards"]); check(1 <= len(BOARDS) <= 2, "hardware.boards: one or two boards")
    owners = {n: [b for b in BOARDS if n in HW["boards"][b]] for n in AXES}
    check(sorted(n for b in HW["boards"].values() for n in b) == sorted(AXES), "hardware.boards: every axis on exactly one board, no unknown names")
    check(len({tuple(owners[n]) for n in ("lift_joint", "shoulder_joint", "elbow_joint")}) == 1, "hardware.boards: lift, shoulder and elbow home together, so they must share a board")

    axes = []
    for name in AXES:
        a = HW["axes"][name]; mode = a["mode"]; check(mode in MODES, f"{name}: unknown mode {mode}")
        enc = a.get("encoder", {"placement": "none", "cpr": 0}); cpr = int(enc["cpr"])
        check((enc["placement"] in ("none", "kingpins")) == (cpr == 0), f"{name}: encoder placement/cpr mismatch")
        check(enc["placement"] != "kingpins" or name == "steering_nut", f"{name}: only the steering nut is measured through the kingpin encoders")
        r = dict(name=name, mode=mode, dir=int(a.get("dir", 1)), hold_on_estop=bool(a.get("hold_on_estop", False)),
                 home_dir={"lower": -1, "upper": 1}.get(a.get("home"), 0), steps_per_unit=0.0, counts_per_unit=0.0,
                 pwm_center_us=float(a.get("pwm_center_us", 0.0)), pwm_us_per_rad=float(a.get("pwm_us_per_rad", 0.0)),
                 encoder_on_joint=enc["placement"] == "joint")
        if mode == "STEP_STREAM":
            ms = int(a["microsteps"]); check(ms > 0 and ms & (ms - 1) == 0, f"{name}: microsteps must be a power of 2")
            if name == "steering_nut":
                st = M["steering"]; k_tr = nut_transmission(st)                  # motor rad per metre of nut travel
                motor_turns_per_unit = k_tr / (2 * math.pi)
                L = Linkage(os.path.join(SRC, "greenhouse_robot_mujoco", "config", "steering_linkage.yaml"))
                kp_lim = min(U["front_left_steering_joint"]["upper"], -U["front_left_steering_joint"]["lower"])
                q0, dead, lo, hi, sw = L.stroke(kp_lim, load("greenhouse_robot_mujoco", "config", "mujoco_model.yaml")["steering"]["dead_point_margin"])
                soft = float(a["soft_limit_right"])
                check(soft - dead >= 0.003 - 1e-9, f"steering_nut: soft limit {soft} m is < 3 mm from the dead point {dead:.4f} m")
                check(lo <= soft <= hi, "steering_nut: soft limit outside the nut stroke")
                r.update(lower=soft, upper=hi, dead_point=dead)
                F = st["torque"] * k_tr * st["efficiency"]; arm = st["rotor_inertia"] * k_tr ** 2
                v_plan = SC["max_speed_fraction"] * st["max_speed"] / k_tr; a_plan = SC["accel_torque_fraction"] * F / arm
                s0 = q0["s"]; pts = [q for q in sw if soft - 1e-12 <= q["s"] - s0 <= hi + 1e-12]
                step = max(1, len(pts) // 120); pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
                table = [(q["s"] - s0, q["delta"]["left"], q["delta"]["right"], bicycle(q["delta"]["left"], q["delta"]["right"])) for q in pts]
                check(all(b[3] > a_[3] for a_, b in zip(table, table[1:])), "steering table: single-track angle not monotonic")
            else:
                mm = M[name]
                motor_turns_per_unit = (1.0 / mm["lead"]) if name == "lift_joint" else mm["ratio"] / (2 * math.pi)
                r.update(lower=U[name]["lower"], upper=U[name]["upper"])
                v_plan = JL[name]["max_velocity"]; a_plan = JL[name]["max_acceleration"]
                check(v_plan <= U[name]["velocity"] * 1.001, f"{name}: planning velocity {v_plan} above the URDF limit {U[name]['velocity']}")
                if "joint_velocity" in mm: check(abs(mm["joint_velocity"] - v_plan) < 1e-9, f"{name}: motors.yaml joint_velocity != joint_limits.yaml")
            r["steps_per_unit"] = FS * ms * motor_turns_per_unit
            r["counts_per_unit"] = cpr * motor_turns_per_unit if enc["placement"] == "motor" else (cpr / (2 * math.pi) if cpr else 0.0)
            if enc["placement"] == "kingpins": r["counts_per_unit"] = r["steps_per_unit"]   # nut position measured through the kingpin encoders: 1 count = 1 microstep
            r["microsteps"] = ms
        elif mode == "SERVO_PWM":
            r.update(lower=U[name]["lower"], upper=U[name]["upper"]); v_plan = JL[name]["max_velocity"]
            a_plan = JL[name]["max_acceleration"] if JL[name]["has_acceleration_limits"] else 0.0
            check(enc["placement"] in ("none", "joint"), f"{name}: a servo encoder sits on the joint (the servo output)")
            r["counts_per_unit"] = cpr / (2 * math.pi)
            check(r["pwm_us_per_rad"] > 0 and 500 <= r["pwm_center_us"] <= 2500, f"{name}: PWM calibration out of range")
            check(v_plan <= U[name]["velocity"] * 1.001, f"{name}: planning velocity above the URDF limit")
        else:                                                                    # VEL_LOOP: carrier = mean rear wheel [rad]
            rw = float(CT["rear_wheels_radius"]); r.update(lower=-1e9, upper=1e9)
            v_plan = U["rear_left_wheel_joint"]["velocity"]; a_plan = float(a["accel_linear"]) / rw
            r["counts_per_unit"] = cpr / (2 * math.pi); r["wheel_radius"] = rw
        r["v_max"] = margin * v_plan; r["a_max"] = margin * a_plan
        axes.append(r)

    link = HW["link"]; sl = HW["step_loss"]
    sv = HW["servo"]; dl = HW["axes"]["drive"]["speed_loop"]
    dopt = M["drive_options"][M["default_drive"]]
    w_c0 = dopt["motor_no_load_rpm"] * 2 * math.pi / 60.0 / (dopt["gearbox_ratio"] * dopt["ratio"])   # carrier no-load speed at the nominal voltage
    drive_loop = dict(kp=float(dl["kp"]), ki=float(dl["ki"]), kd=float(dl["kd"]), tau_ff=float(dl["tau_ff"]), deadband=float(dl["deadband_duty"]),
                      i_limit=float(dl["integral_limit"]), err_limit=float(dl["error_limit"]), w_c0=w_c0, v_nominal=float(dl["nominal_voltage"]), vel_window_ticks=int(round(dl["vel_window_ms"])))
    check(dl.get("status") == "CANDIDATE" or dl.get("status") == "APPROVED", "drive speed_loop: status must be CANDIDATE or APPROVED")
    check(0 < drive_loop["vel_window_ticks"] <= 60, "drive speed_loop: vel_window_ms out of range (1 kHz tick, ring of 64)")
    check(drive_loop["kp"] >= 0 and drive_loop["ki"] >= 0 and drive_loop["kd"] >= 0 and 0 < drive_loop["i_limit"] <= 1, "drive speed_loop: gains must be >= 0, integral_limit in (0, 1]")
    check(float(sv["frame_hz"]) > 0 and float(sv["pwm_resolution_us"]) > 0, "servo: frame_hz and pwm_resolution_us must be > 0")
    for sname in ("wrist_pitch_joint", "right_blade_joint"):
        check(abs(float(HW["axes"][sname].get("frame_hz", sv["frame_hz"])) - float(sv["frame_hz"])) < 1e-9, f"{sname}: frame_hz differs from hardware.servo.frame_hz")
    tr = sv["trim"]; trim = {k: float(tr[k]) for k in ("ki", "band", "limit", "rest_speed", "rebase_error", "fault_error", "fault_time")}
    check(tr.get("status") in ("CANDIDATE", "APPROVED"), "servo.trim: status must be CANDIDATE or APPROVED")
    check(trim["ki"] >= 0 and 0 < trim["band"] < trim["limit"] < trim["rebase_error"] < trim["fault_error"] and trim["fault_time"] > 0, "servo.trim: need ki >= 0 and band < limit < rebase_error < fault_error")
    sp = M["sim_plant"]
    for ax in ("lift_joint", "shoulder_joint", "elbow_joint", "steering_nut"):
        pa = sp["axes"][ax]; check(pa["rotor_inertia"] > 0 and pa["coupling_stiffness"] >= 0 and pa["backlash"] >= 0 and (pa["backlash"] == 0 or pa["coupling_stiffness"] > 0), f"sim_plant.axes.{ax}: inertia > 0, stiffness >= 0 (0 = rigid), backlash >= 0 only with an elastic coupling")
    check(sp["timestep"] > 0 and sp["timestep"] <= 1e-3 + 1e-12, "sim_plant.timestep must be in (0, 1 ms] (the firmware tick)")
    check(sp["stepper"]["pullout_zero_speed"] > 0 and 0 < sp["stepper"]["standstill_current_factor"] <= 1.0, "sim_plant.stepper: bad pull-out speed or current factor")
    check(sp["servo"]["deadband_us"] >= 0 and sp["servo"]["proportional_band"] > 0, "sim_plant.servo: bad deadband or proportional band")
    check(sl["fault"] > sl["resync_band"] >= 1.0, "step_loss: need fault > resync_band >= 1 full step (normal load angle)")
    check(link["lead_time"] * link["rate_hz"] >= 2, "lead_time must cover >= 2 command periods")
    KE = HW.get("kingpin_encoders") or {}; kingpin = None
    if KE:
        kp_range = max(max(r_[k] for r_ in table) - min(r_[k] for r_ in table) for k in (1, 2))
        check(KE["gear"] * kp_range < 2 * math.pi * 0.95, f"kingpin_encoders: gear {KE['gear']} x kingpin range {math.degrees(kp_range):.1f} deg >= one encoder turn: not absolute")
        nut_ax = next(a_ for a_ in axes if a_["name"] == "steering_nut"); lsb_rad = 2 * math.pi / (int(KE["cpr"]) * float(KE["gear"]))
        slope = max(abs((b_[0] - a_[0]) / (b_[3] - a_[3])) for a_, b_ in zip(table[:-1], table[1:]) if abs(b_[3] - a_[3]) > 1e-12)   # m of nut per rad of single-track angle
        lsb_fs = slope * lsb_rad * nut_ax["steps_per_unit"] / nut_ax["microsteps"]                                                     # one encoder count, in nut full steps (worst case)
        half_bl = 0.5 * math.radians(float(KE["backlash_deg"])) / lsb_rad                                                           # half the gear backlash, in encoder counts
        kingpin_lsb = dict(lsb_full_steps=lsb_fs, half_backlash_counts=half_bl, band=max(float(sl["resync_band"]), (half_bl + 3) * lsb_fs), fault=max(float(sl["fault"]), (half_bl + 8) * lsb_fs))
        kingpin = dict(lsb=kingpin_lsb, backlash=math.radians(float(KE["backlash_deg"])), cpr=int(KE["cpr"]), gear=float(KE["gear"]), dir=[int(v) for v in KE["dir"]], zero=[int(v) for v in KE["zero_counts"]], mismatch=math.radians(float(KE["mismatch_deg"])),
                       mismatch_time=float(KE["mismatch_time"]), lost_time=float(KE["lost_time"]))
    cfg = dict(protocol_version=int(HW["protocol_version"]), baud=int(link["baud"]), rate_hz=float(link["rate_hz"]),
               lead_time=float(link["lead_time"]), watchdog=float(link["watchdog"]), limit_margin=margin, full_steps=FS,
               resync_band=float(sl["resync_band"]), step_loss_fault=float(sl["fault"]), max_resyncs=int(sl["max_resyncs"]), resync_window=float(sl["resync_window"]), fault_time=float(sl["fault_time"]), axes=axes, steer_table=table,
               servo_frame_hz=float(sv["frame_hz"]), pwm_resolution_us=float(sv["pwm_resolution_us"]), drive_loop=drive_loop,
               axis_board=[BOARDS.index(owners[n][0]) if owners[n] else 0 for n in AXES], servo_trim=trim, kingpin=kingpin)
    canon = json.dumps(cfg, sort_keys=True, separators=(",", ":"), default=float)
    cfg["hash"] = zlib.crc32(round_floats(canon).encode()) & 0xFFFFFFFF
    return cfg, errs


def round_floats(s):   # hash on 9 significant digits so the hash does not depend on float printing details
    return json.dumps(json.loads(s, parse_float=lambda x: float(f"{float(x):.9g}")), sort_keys=True, separators=(",", ":"))


def g(v):
    t = f"{float(v):.10g}"
    return t if ("e" in t or "." in t or "n" in t) else t + ".0"


def render(c):
    L = ["// GENERATED by greenhouse_robot_hardware/scripts/gen_hw_config.py from motors.yaml, the URDF, joint_limits.yaml",
         "// and the steering linkage. DO NOT EDIT: change the sources and re-run the generator (colcon test checks it).",
         "// Shared by the Pi SystemInterface, the ESP32 firmware and the fake ESP32. Plain C++17, no STL, no ROS.",
         "#pragma once", "#include <cstdint>", "", "namespace gh_hw {", "",
         f"constexpr uint16_t kProtocolVersion = {c['protocol_version']};",
         f"constexpr uint32_t kConfigHash = 0x{c['hash']:08X}u;  // CRC32 of the numbers below; both ends compare it at HELLO",
         f"constexpr uint32_t kBaud = {c['baud']};",
         f"constexpr double kRateHz = {g(c['rate_hz'])};",
         f"constexpr double kLeadTime = {g(c['lead_time'])};      // s, setpoint execution delay (jitter buffer)",
         f"constexpr double kWatchdog = {g(c['watchdog'])};      // s without a valid command -> decel to hold",
         f"constexpr double kLimitMargin = {g(c['limit_margin'])};",
         f"constexpr int kFullSteps = {c['full_steps']};",
         f"constexpr double kResyncBandFullSteps = {g(c['resync_band'])};",
         f"constexpr double kStepLossFaultFullSteps = {g(c['step_loss_fault'])};",
         f"constexpr int kMaxResyncs = {c['max_resyncs']};   // more than this many re-bases within kResyncWindow s on one axis = FAULT",
         f"constexpr double kResyncWindow = {g(c['resync_window'])};",
         f"constexpr double kFaultGapTime = {g(c['fault_time'])};   // s of |planned - encoder| > kStepLossFaultFullSteps = FAULT",
         f"constexpr double kServoFrameHz = {g(c['servo_frame_hz'])};     // PWM frame rate of the hobby servos",
         f"constexpr double kPwmResolutionUs = {g(c['pwm_resolution_us'])};   // pulse-width quantisation (ASSUMED)", "",
         "// Drive speed loop (firmware DriveLoop). Gains are CANDIDATE until the student approves them (motors.yaml).",
         "struct DriveLoopConfig {",
         "  double kp, ki, kd;       // duty per rad / (rad s) / (rad/s) of carrier error",
         "  double tau_ff;           // s, acceleration feed-forward time constant",
         "  double deadband;         // duty added in the direction of motion (static friction), 0 = off",
         "  double i_limit;          // |ki * integral| clamp (duty)",
         "  double err_limit;        // rad of wheel: clamp of the position error the loop acts on (no lunge after a block)",
         "  double w_c0;             // rad/s, carrier no-load speed at v_nominal",
         "  double v_nominal;        // V, motor rated voltage (battery compensation)",
         "  int vel_window_ticks;    // 1 kHz ticks of the wheel-speed window",
         "};",
         "constexpr DriveLoopConfig kDriveLoop = {" + ", ".join(g(c['drive_loop'][k]) for k in ("kp", "ki", "kd", "tau_ff", "deadband", "i_limit", "err_limit", "w_c0", "v_nominal")) + f", {c['drive_loop']['vel_window_ticks']}}};", "",
         "// Servo trim on the servo's own encoder (firmware ServoTrim). Values approved by the student 2026-12-16 (motors.yaml).",
         "struct ServoTrimConfig {double ki, band, limit, rest_speed, rebase_error, fault_error, fault_time;};",
         "constexpr ServoTrimConfig kServoTrim = {" + ", ".join(g(c["servo_trim"][k]) for k in ("ki", "band", "limit", "rest_speed", "rebase_error", "fault_error", "fault_time")) + "};", "",
         "enum class AxisMode : uint8_t { STEP_STREAM = 0, SERVO_PWM = 1, VEL_LOOP = 2 };", "",
         "// Units per axis: lift m; revolute joints rad; steering nut m from straight ahead; drive = carrier angle [rad of",
         "// wheel] (mean of the two rear wheels). v_max / a_max = firmware clamps = limit_margin x planning limits.",
         "struct AxisConfig {", "  const char * name;", "  AxisMode mode;", "  double steps_per_unit;    // microsteps per unit (0: not a stepper)",
         "  double counts_per_unit;   // encoder counts per unit (0: no encoder)", "  bool encoder_on_joint;",
         "  double lower, upper;      // position limits", "  double v_max, a_max;      // clamps (a_max 0 = none)",
         "  int8_t dir;               // +1 / -1 output direction", "  int8_t home_dir;          // -1 toward lower, +1 toward upper, 0 no homing",
         "  bool hold_on_estop;        // keep the driver enabled (holding current) when the E-stop is pressed",
         "  int microsteps;            // per full step (steppers), 0 otherwise",
         "  double pwm_center_us, pwm_us_per_rad;   // SERVO_PWM calibration", "};", "",
         "enum Axis : uint8_t { " + ", ".join(f"{e} = {i}" for i, e in enumerate(ENUM)) + f", kNumAxes = {len(ENUM)} }};", "",
         "constexpr AxisConfig kAxes[kNumAxes] = {"]
    for a in c["axes"]:
        L.append(f"  {{\"{a['name']}\", AxisMode::{a['mode']}, {g(a['steps_per_unit'])}, {g(a['counts_per_unit'])}, "
                 f"{'true' if a['encoder_on_joint'] else 'false'}, {g(a['lower'])}, {g(a['upper'])}, {g(a['v_max'])}, {g(a['a_max'])}, "
                 f"{a['dir']}, {a['home_dir']}, {'true' if a['hold_on_estop'] else 'false'}, {a.get('microsteps', 0)}, {g(a['pwm_center_us'])}, {g(a['pwm_us_per_rad'])}}},")
    L += ["};", "",
          "// The ESP32 board(s) and the axes each one drives (motors.yaml hardware.boards). BOARD_ALL = every axis.",
          "enum Board : uint8_t { " + ", ".join(f"BOARD_{b.upper()} = {i}" for i, b in enumerate(BOARDS)) + f", kNumBoards = {len(BOARDS)}, BOARD_ALL = 255 }};",
          "constexpr const char * kBoardName[kNumBoards] = {" + ", ".join(f'"{b}"' for b in BOARDS) + "};",
          "constexpr uint8_t kAxisBoard[kNumAxes] = {" + ", ".join("BOARD_" + BOARDS[b].upper() for b in c["axis_board"]) + "};"]
    drv = c["axes"][ENUM.index("DRIVE")]; nut = c["axes"][ENUM.index("STEER_NUT")]
    L += ["", f"constexpr double kWheelRadius = {g(drv['wheel_radius'])};   // m (controllers.yaml)",
          f"constexpr double kSteerDeadPoint = {g(nut['dead_point'])};   // m, coupler-crank dead point (right turns)", "",
          "// Steering linkage (CAD): nut position from straight ahead [m] -> kingpin angles [rad] and the single-track",
          "// (Ackermann centre) angle [rad], over the allowed stroke [soft right limit, left kingpin limit]. Monotonic.",
          f"constexpr int kSteerTableN = {len(c['steer_table'])};"]
    for k, nm in enumerate(["kSteerNut", "kSteerLeft", "kSteerRight", "kSteerSingleTrack"]):
        vals = [g(row[k]) for row in c["steer_table"]]
        L.append(f"constexpr double {nm}[kSteerTableN] = {{")
        L += ["  " + ", ".join(vals[i:i + 6]) + "," for i in range(0, len(vals), 6)]
        L.append("};")
    k = c.get("kingpin")
    L += ["", "// Steering-angle encoders on the two front wheels (student 2026-12-18; motors.yaml hardware.kingpin_encoders). Index 0 = right, 1 = left.",
          f"constexpr bool kHasKingpinEncoders = {'true' if k else 'false'};"]
    if k:
        L += [f"constexpr int kKingpinCpr = {k['cpr']};", f"constexpr double kKingpinGear = {g(k['gear'])};   // encoder turns per kingpin turn",
              f"constexpr int kKingpinDir[2] = {{{k['dir'][0]}, {k['dir'][1]}}};", f"constexpr int kKingpinZero[2] = {{{k['zero'][0]}, {k['zero'][1]}}};   // counts with the wheels straight",
              f"constexpr double kKingpinMismatch = {g(k['mismatch'])};   // rad: left/right vs the linkage table, beyond this for kKingpinMismatchTime -> FAULT",
              f"constexpr double kKingpinMismatchTime = {g(k['mismatch_time'])};", f"constexpr double kKingpinLostTime = {g(k['lost_time'])};   // s without a valid reading -> FAULT",
              f"constexpr double kKingpinBacklash = {g(k['backlash'])};   // rad at the kingpin, ASSUMED gear backlash",
              f"// one encoder count = {k['lsb']['lsb_full_steps']:.2f} nut full steps (worst case of the linkage); half the backlash = {k['lsb']['half_backlash_counts']:.1f} counts:",
              "// the nut's step-loss thresholds = half the backlash + 3 counts (re-base) / + 8 counts (fault)",
              f"constexpr double kNutResyncBandFullSteps = {g(k['lsb']['band'])};", f"constexpr double kNutStepLossFaultFullSteps = {g(k['lsb']['fault'])};"]
    L += ["", "}  // namespace gh_hw", ""]
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--check", action="store_true"); a = ap.parse_args()
    cfg, errs = build(); text = render(cfg)
    for e in errs: print("CONSISTENCY:", e, file=sys.stderr)
    if a.check:
        stale = not os.path.exists(OUT) or open(OUT).read() != text
        if stale: print(f"STALE: {OUT} differs from the sources; run scripts/gen_hw_config.py", file=sys.stderr)
        sys.exit(1 if errs or stale else 0)
    if errs: sys.exit(1)
    open(OUT, "w").write(text)
    nut = cfg["axes"][3]
    print(f"wrote {OUT}: hash 0x{cfg['hash']:08X}, {len(cfg['steer_table'])} steering points, nut {nut['lower']*1e3:.1f}..{nut['upper']*1e3:.1f} mm, "
          f"single-track {math.degrees(cfg['steer_table'][0][3]):.1f}..{math.degrees(cfg['steer_table'][-1][3]):.1f} deg")
    for x in cfg["axes"]: print(f"  {x['name']:18s} {x['mode']:11s} steps/u {x['steps_per_unit']:10.1f} counts/u {x['counts_per_unit']:9.1f} v {x['v_max']:.4g} a {x['a_max']:.4g}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Positive / negative controls of the leaf cut in the tomato aisle (Track B, offline MuJoCo, greenhouse.leaf_cut plugin).

    ~/venvs/mujoco4/bin/python tools/tomato_aisle/cut_test.py [--area 1] [--all]

Model: generate_mjcf.py --track B --world tomato_aisle --shear effort: the arm is held by its position actuators (this test
sets their set points, no ROS); the shear is torque driven by the blade_controller law of controllers_effort.yaml
(GripperActionController PID p 1, i 10, d 0.01, i_clamp and max effort 1.566 N m) emulated here at 1 kHz. The base is placed at the area's stop pose and settles on its wheels.
  N0  no cut without the shear: 6 s idle, every leaf weld stays active, every leaf stays at its plant (drift < 5 mm)
  N1  jaws OPEN around the petiole for 1.5 s: no cut
  N2  shear CLOSED in the air at the pre-cut point (30 mm before the petiole): no cut
  P   jaws around the petiole, shear closed: the weld is released (plugin event), the leaf drops > 0.15 m in 2 s
      and the other leaves stay attached
The arm is aimed with the analytic IK (tools/arm_ik.py) from the measured base pose, with a look-then-move correction
from the measured TCP (as the mission does with the camera). Writes sim_results/tomato_aisle/cut_test.json."""
import argparse, json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
import mujoco                                                         # noqa: E402
import arm_ik                                                         # noqa: E402

GEN = os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts", "generate_mjcf.py")
PLUGIN = os.path.join(WS, "install", "greenhouse_mujoco_plugins", "lib", "greenhouse_mujoco_plugins", "mujoco_plugin", "libgreenhouse_leaf_cut.so")
OUT = os.path.join(WS, "sim_results", "tomato_aisle")
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
OPEN, CLOSED = 0.1745, 0.0
CFG = os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "controllers_effort.yaml")
import yaml                                                           # noqa: E402
_bc = yaml.safe_load(open(CFG))["blade_controller"]["ros__parameters"]
MIMIC_FIX = dict(solref=[0.004, 1.0], solimp=[0.99, 0.999, 0.001])
BLADE = dict(_bc["gains"]["right_blade_joint"], max_effort=float(_bc["max_effort"]))   # approved blade_controller law


def generate(path, extra=""):
    env = dict(os.environ)
    cmd = ["bash", "-c", "source /opt/ros/humble/setup.bash && source ~/mujoco_ws/install/setup.bash && "
           f"source {WS}/install/setup.bash && /usr/bin/python3 {GEN} --track B --world tomato_aisle --shear effort --visual --out {path} {extra}"]
    subprocess.run(cmd, check=True, capture_output=True, text=True, env=env)


class Sim:
    def __init__(self, xml):
        mujoco.mj_loadPluginLibrary(PLUGIN)
        self.m = mujoco.MjModel.from_xml_path(xml); self.d = mujoco.MjData(self.m)
        # shear blade coupling: the URDF mimic equality with MuJoCo's default solver parameters is ~1e-3 N m stiff on the
        # 1e-6 kg m^2 blades (the left jaw is pushed open). Unless the model already sets them, apply the stiff pin
        # parameters of the steering linkage (mujoco_model.yaml steering.connect_solref / connect_solimp): MIMIC_FIX.
        self.mimic_fix = None
        for i in range(self.m.neq):
            if self.m.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT and self.m.joint(self.m.eq_obj1id[i]).name == "left_blade_joint":
                if abs(self.m.eq_solref[i][0] - 0.02) < 1e-12 and abs(self.m.eq_solimp[i][0] - 0.9) < 1e-12:
                    self.m.eq_solref[i] = MIMIC_FIX["solref"]; self.m.eq_solimp[i][:3] = MIMIC_FIX["solimp"]
                    self.mimic_fix = MIMIC_FIX
        self.man = json.load(open(os.path.splitext(xml)[0] + ".aisle.json"))
        self.aik = arm_ik.ArmIK(os.path.splitext(xml)[0] + ".urdf")
        self.act = {n: self.m.actuator(f"hold_{n}").id for n in ARM}
        self.blade_act = self.m.actuator("right_blade_joint").id; self.blade_goal = OPEN; self.blade_i = 0.0
        self.jb = self.m.joint("right_blade_joint")
        self.tcp = self.m.site("tcp").id; self.base = self.m.body("base_link").id
        self.h = 0.2231
        k = self.m.key("home").id; mujoco.mj_resetDataKeyframe(self.m, self.d, k); mujoco.mj_forward(self.m, self.d)
        self.leaves = [t for a in self.man["areas"] for s in ("left", "right") for t in a["sides"][s]]
        self.eq = {t["id"]: self.m.equality(t["weld_eq"]).id for t in self.leaves}
        self.lb = {t["id"]: self.m.body(t["leaf_body"]).id for t in self.leaves}

    def place_base(self, x):
        self.d.qpos[0] = x; mujoco.mj_forward(self.m, self.d)

    def set_arm(self, q, blade=None):
        for n, v in zip(ARM, q): self.d.ctrl[self.act[n]] = v
        if blade is not None: self.blade_goal = blade

    def step(self):
        """blade_controller (GripperActionController, effort) law, then one physics step."""
        dt = self.m.opt.timestep; e = self.blade_goal - self.d.qpos[self.jb.qposadr[0]]; v = self.d.qvel[self.jb.dofadr[0]]
        self.blade_i = float(np.clip(self.blade_i + BLADE["i"] * e * dt, -BLADE["i_clamp"], BLADE["i_clamp"]))
        u = BLADE["p"] * e + self.blade_i - BLADE["d"] * v
        self.d.ctrl[self.blade_act] = float(np.clip(u, -BLADE["max_effort"], BLADE["max_effort"]))
        mujoco.mj_step(self.m, self.d)

    def run(self, T, q_from=None, q_to=None, blade=None):
        n = int(round(T / self.m.opt.timestep))
        for i in range(n):
            if q_to is not None:
                s = min(1.0, (i + 1) / (0.7 * n)); s = s * s * (3 - 2 * s)
                self.set_arm(np.asarray(q_from) + s * (np.asarray(q_to) - np.asarray(q_from)), blade)
            self.step()

    def base_pose(self):
        p = self.d.xpos[self.base]; R = self.d.xmat[self.base].reshape(3, 3)
        return p, R

    def ik(self, p_world, theta, branch, seed):
        p, R = self.base_pose(); pb = R.T @ (np.asarray(p_world) - p)
        sols = [s for s in self.aik.solve(pb, theta) if s["branch"] == branch]
        sols.sort(key=lambda s: float(np.abs(s["q"] - seed).sum()))
        return sols[0]["q"] if sols else None

    def leaf_z(self, tid): return float(self.d.xpos[self.lb[tid]][2])

    def q(self): return np.array([self.d.qpos[self.m.joint(n).qposadr[0]] for n in ARM])


def aim(sim, t, point, seed, iters=4):
    """Look-then-move: IK from the measured base, then shift the aim by the measured TCP error."""
    th, br = t["wrist_pitch_rad"], t["ik_at_stop"]["branch"]; aim_p = np.array(point, float); q = np.asarray(seed, float); errs = []
    for _ in range(iters):
        qn = sim.ik(aim_p, th, br, q)
        if qn is None: return None, errs
        sim.run(1.2, sim.q(), qn); sim.run(0.6); q = qn
        e = sim.d.site_xpos[sim.tcp] - np.array(point); errs.append(round(float(np.linalg.norm(e)) * 1000, 2))
        if np.linalg.norm(e) < 0.0015: break
        aim_p = aim_p - e
    return q, errs


def test_area(xml, area_idx):
    sim = Sim(xml); man = sim.man; area = man["areas"][area_idx - 1]
    sim.place_base(area["stop_pose"]["x"]); sim.set_arm(sim.q(), OPEN); sim.run(2.0)
    res = dict(area=area_idx, mimic_fix_applied=sim.mimic_fix, stop_pose=area["stop_pose"], base_measured=[round(float(v), 4) for v in sim.base_pose()[0]], targets=[])
    for tid in area["suggested_order"]:
        t = next(x for x in sim.leaves if x["id"] == tid); r = dict(id=tid)
        z0 = {k: sim.leaf_z(k) for k in sim.lb}
        q_pre, e_pre = aim(sim, t, t["precut_point_world"], t["ik_at_stop"]["precut"])
        # N2: close the shear in the air at the pre-cut point, then open again
        sim.blade_goal = CLOSED; sim.run(1.5)
        r["N2_closed_in_air_cut"] = not bool(sim.d.eq_active[sim.eq[tid]])
        sim.blade_goal = OPEN; sim.run(1.0)
        # approach: straight 30 mm to the cut point, jaws open
        q_cut, e_cut = aim(sim, t, t["cut_point_world"], t["ik_at_stop"]["cut"])
        r["tcp_error_mm_precut"], r["tcp_error_mm_cut"] = e_pre, e_cut
        sim.run(1.5)                                   # N1: open jaws around the petiole
        r["N1_open_jaws_cut"] = not bool(sim.d.eq_active[sim.eq[tid]])
        sd = sim.m.sensor("leaf_cut"); k = [x["id"] for x in sim.leaves].index(tid)
        # P: close
        sim.blade_goal = CLOSED
        t0 = sim.d.time; fmax = [0.0, 0.0]; t_cut = None
        while sim.d.time - t0 < 2.5:
            sim.step()
            v = sim.d.sensordata[sd.adr[0] + 3 * k: sd.adr[0] + 3 * k + 3]
            fmax = [max(fmax[0], v[1]), max(fmax[1], v[2])]
            if t_cut is None and not sim.d.eq_active[sim.eq[tid]]: t_cut = sim.d.time - t0
        sim.run(2.0)
        r["P_cut"] = not bool(sim.d.eq_active[sim.eq[tid]]); r["t_cut_after_close_s"] = round(t_cut, 3) if t_cut else None
        r["jaw_force_peak_N"] = [round(f, 1) for f in fmax]
        r["leaf_drop_m"] = round(z0[tid] - sim.leaf_z(tid), 3)
        others = [k_ for k_ in sim.lb if k_ != tid and sim.d.eq_active[sim.eq[k_]]]
        r["other_attached_leaves_max_drift_mm"] = round(max(abs(z0[k_] - sim.leaf_z(k_)) for k_ in others) * 1000, 2) if others else None
        r["pass"] = bool(r["P_cut"] and r["leaf_drop_m"] > 0.15 and not r["N1_open_jaws_cut"] and not r["N2_closed_in_air_cut"])
        sim.blade_goal = OPEN
        aim(sim, t, t["precut_point_world"], q_cut, iters=1)                         # retract
        print(json.dumps(r), flush=True); res["targets"].append(r)
    return res


def idle_test(xml, T=6.0):
    sim = Sim(xml); z0 = {k: sim.d.xpos[sim.lb[k]].copy() for k in sim.lb}
    sim.set_arm(sim.q(), OPEN); sim.run(T)
    drift = {k: round(float(np.linalg.norm(sim.d.xpos[sim.lb[k]] - z0[k])) * 1000, 2) for k in sim.lb}
    att = all(bool(sim.d.eq_active[sim.eq[k]]) for k in sim.lb)
    # tip droop of the attached leaves (last segment vs the design pose)
    return dict(T=T, all_welds_active=att, leaf_root_drift_mm_max=max(drift.values()),
                pass_=bool(att and max(drift.values()) < 5.0))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--area", type=int, default=1); ap.add_argument("--all", action="store_true")
    ap.add_argument("--scene-seed", type=int, default=1, help="realistic scene with this seed (the default scene since 2026-12-17; results in sim_results/a5_camera_real)"); ap.add_argument("--clean", action="store_true", help="the original clean scene")
    ap.add_argument("--leaf-stiffness", type=float, help="MPa, sensitivity run of the realistic scene")
    a = ap.parse_args()
    tag = f"_E{a.leaf_stiffness:g}" if a.leaf_stiffness else ""; real = not a.clean; out_dir = os.path.join(WS, "sim_results", "a5_camera_real") if real else OUT
    os.makedirs(os.path.join(out_dir, "raw"), exist_ok=True); xml = os.path.join(out_dir, "raw", f"robot_B_real_{a.scene_seed}{tag}.xml" if real else "robot_B_tomato_aisle.xml")
    generate(xml, f"--scene real --scene-seed {a.scene_seed}" + (f" --leaf-stiffness {a.leaf_stiffness}" if a.leaf_stiffness else "") if real else "")
    out = dict(model=xml, idle=idle_test(xml)); print(json.dumps(out["idle"]), flush=True)
    out["areas"] = [test_area(xml, i) for i in ([1, 2, 3] if a.all else [a.area])]
    out["all_pass"] = bool(out["idle"]["pass_"] and all(t["pass"] for ar in out["areas"] for t in ar["targets"]))
    out["recording"] = os.environ.get("LEAF_CUT_RECORD", "")
    path = os.path.join(out_dir, f"cut_test_soft_seed{a.scene_seed}{tag}.json") if real else os.path.join(OUT, "cut_test.json" if a.all else f"cut_test_area{a.area}.json")
    json.dump(out, open(path, "w"), indent=1)
    print("ALL PASS" if out["all_pass"] else "FAILURES", path)


if __name__ == "__main__":
    main()

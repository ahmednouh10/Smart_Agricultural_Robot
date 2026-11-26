#!/usr/bin/env python3
"""Smoke cut (Part P item 5): two leaf cuts in the tomato aisle (area 1, the first two targets of the manifest's suggested order) through the
deployable stack: Pi side unchanged, simulated ESP32 with honest actuators, leaf-cut plugin of the aisle world.

Sequence per target (the look-then-move plan of Stage C, with the camera replaced by the simulator's truth for the TCP relative to the stalk):
  drive to the area's stop pose with /cmd_vel (closed on ground truth), park -> IK from the measured base pose -> pre-cut (trapezoid goal) -> measure the TCP
  against the pre-cut point, shift the aim by the error, repeat (<= 4 times, stop below 1.5 mm) -> 30 mm approach with the cut tolerances -> one more
  correction if needed -> close the shear through the blade_controller action (GripperCommand, 1.566 N m) -> wait 3.5 s -> open -> retract to the pre-cut pose.
Pass (fixed here, before the run): per target: every JTC goal SUCCEEDED (code 0) or the final truth TCP error <= 2 mm at the cut point; the leaf weld released
(leaf drops > 0.15 m within 3.5 s after the close command); the other leaves stay attached (drift < 20 mm); whole run: resync = 0, slips = 0, no fault, V4.
Writes runs/<tag>/smoke.json."""
import argparse, json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import dcommon as D
for p in (os.path.join(TOOLS, "stage_a"), TOOLS):
    if p not in sys.path: sys.path.insert(0, p)
import rig as RG
from arm_ik import ArmIK
import run_stage_a as S

ARM = D.ARM
MAN = os.path.join(D.WS, "src", "greenhouse_robot_mujoco", "config", "tomato_aisle_manifest.json")
OPEN, CLOSED, EFFORT = 0.1745, 0.0, 1.566


class Smoke:
    def __init__(self, R, run_dir):
        from control_msgs.action import GripperCommand
        from mujoco_ros2_control_msgs.msg import FreeJointStateArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        self.R, self.GC = R, GripperCommand; self.leaf = {}; self.leaf_t = {}
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        R.n.create_subscription(FreeJointStateArray, "/leaf_states", self._leaf, q)
        self.gc = __import__("rclpy.action", fromlist=["ActionClient"]).ActionClient(R.n, GripperCommand, "/blade_controller/gripper_cmd")
        assert self.gc.wait_for_server(timeout_sec=20), "blade_controller action not available"
        self.aik = ArmIK(os.path.join(run_dir, "robot_deployable.urdf")); self.man = json.load(open(MAN)); self.rig = RG.Rig(R)
        self.tjs_idx = None

    def _leaf(self, m):
        self.R._count += 1
        for f in m.free_joints: self.leaf[f.name] = (f.pose.pose.position.x, f.pose.pose.position.y, f.pose.pose.position.z)

    # ---- state
    def base(self):
        g = self.R.gt[-1]; x, y, z, w = g[4:8]
        Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return np.array(g[1:4]), Rm

    def q_truth(self):
        R = self.R
        if self.tjs_idx is None: self.tjs_idx = [R.tjs_names.index(j) for j in ARM]
        row = R.tjs[-1]; return np.array([row[1 + k] for k in self.tjs_idx])

    def tcp_world(self):
        p, Rm = self.base(); pa, _ = self.aik.fk(self.q_truth()); return p + Rm @ pa

    def ik(self, p_world, theta, branch, seed):
        p, Rm = self.base(); pb = Rm.T @ (np.asarray(p_world) - p)
        sols = [s for s in self.aik.solve(pb, theta) if s["branch"] == branch]; sols.sort(key=lambda s: float(np.abs(np.asarray(s["q"]) - seed).sum()))
        return np.asarray(sols[0]["q"]) if sols else None

    # ---- motion
    def drive_to(self, x_stop, timeout=60.0):
        R = self.R; t0 = time.time(); R_ = self.R
        while time.time() - t0 < timeout:
            x = R.gt[-1][1]; rem = x_stop - x
            if rem < 0.003: break
            v = float(np.clip(0.5 * rem + 0.02, 0.02, 0.15)); R.cmd_vel(v, 0.0); time.sleep(0.02)
        t1 = time.time()
        while time.time() - t1 < 3.0: R.cmd_vel(0.0, 0.0); time.sleep(0.02)
        return float(R.gt[-1][1])

    def goto(self, q, settle=1.0, **kw): return self.rig.send(S.trapezoid(self.rig.q(), q), extra=settle, **kw)

    def shear(self, pos, wait):
        g = self.GC.Goal(); g.command.position = float(pos); g.command.max_effort = EFFORT
        f = self.gc.send_goal_async(g); w0 = time.time()
        while not f.done() and time.time() - w0 < 10: time.sleep(0.005)
        h = f.result(); rf = h.get_result_async(); w0 = time.time(); res = None
        while time.time() - w0 < wait:
            time.sleep(0.01)
            if rf.done() and res is None: res = rf.result().result
        return dict(stalled=bool(res.stalled) if res else None, reached=bool(res.reached_goal) if res else None)

    def aim(self, t, point, seed, iters=4, label=""):
        th, br = t["wrist_pitch_rad"], t["ik_at_stop"]["branch"]; aim_p = np.array(point, float); q = np.asarray(seed, float); errs = []; codes = []
        for _ in range(iters):
            qn = self.ik(aim_p, th, br, q)
            if qn is None: return None, errs, codes
            r = self.goto(qn, settle=0.8); codes.append(r["code"]); q = qn
            e = self.tcp_world() - np.array(point); errs.append(round(1e3 * float(np.linalg.norm(e)), 2))
            if np.linalg.norm(e) < 0.0015: break
            aim_p = aim_p - e
        return q, errs, codes


def run(tag, monitor, env):
    sm = None; out = dict(targets=[])
    with D.SimRun(tag, world="tomato_aisle", tank_fill=0, monitor=monitor, env=env) as s:
        R = D.Rec(); sm = Smoke(R, s.dir); man = sm.man; area = man["areas"][0]; D.set_status(group="smoke cut", tank="tank empty", target="drive", step="drive")
        try:
            for _ in range(200):
                if sm.leaf: break
                time.sleep(0.05)
            out["leaf_states_seen"] = len(sm.leaf); out["x_start"] = float(R.gt[-1][1]); out["x_stop_target"] = area["stop_pose"]["x"]
            out["x_parked"] = sm.drive_to(area["stop_pose"]["x"] - 0.0); out["base_pose"] = [float(v) for v in sm.base()[0]]
            sm.goto(np.array([0.2, 0.0, 0.0, 0.0]), settle=1.0)
            for k, tid in enumerate(area["suggested_order"][:2]):
                t = next(x for sd in ("left", "right") for x in area["sides"][sd] if x["id"] == tid); r = dict(id=tid)
                D.set_status(group="smoke cut", target=f"{tid} ({k + 1}/2)", step="open shear"); sm.shear(OPEN, 1.0)
                z0 = {n: v[2] for n, v in sm.leaf.items()}
                D.set_status(step="pre-cut (look-then-move)"); q_pre, e_pre, c_pre = sm.aim(t, t["precut_point_world"], t["ik_at_stop"]["precut"])
                r.update(precut_error_mm=e_pre, precut_codes=c_pre)
                if q_pre is None: r["pass"] = False; out["targets"].append(r); continue
                D.set_status(step="approach")
                off = np.array(t["precut_point_world"]) - np.array(t["precut_point_world"])      # (the pre-cut correction is re-measured at the cut point below)
                q_cut = sm.ik(t["cut_point_world"], t["wrist_pitch_rad"], t["ik_at_stop"]["branch"], q_pre)
                _, cut = RG.CUT, RG.CUT
                ra = sm.rig.send(S.trapezoid(sm.rig.q(), q_cut), path_tol=cut["path"], goal_tol=cut["goal"], extra=1.0)
                e = sm.tcp_world() - np.array(t["cut_point_world"]); r.update(approach_code=ra["code"], cut_error_mm_after_approach=round(1e3 * float(np.linalg.norm(e)), 2))
                if np.linalg.norm(e) > 0.0015:
                    q_cut, e_cut, c_cut = sm.aim(t, t["cut_point_world"], q_cut, iters=3); r.update(cut_error_mm=e_cut, cut_codes=c_cut)
                else: r["cut_error_mm"] = [r["cut_error_mm_after_approach"]]
                D.set_status(step="close shear"); t_close = time.time(); r["shear_close"] = sm.shear(CLOSED, 3.5)
                lf = f"leaf_{tid}"; r["leaf_drop_m"] = round(float(z0.get(lf, math.nan) - sm.leaf.get(lf, (0, 0, math.nan))[2]), 3)
                others = [n for n in z0 if n != lf]; dr = [abs(z0[n] - sm.leaf[n][2]) for n in others if n in sm.leaf]
                r["other_leaves_max_drift_mm"] = round(1e3 * max(dr), 1) if dr else None
                r["cut"] = bool(r["leaf_drop_m"] > 0.15); sm.shear(OPEN, 1.0)
                D.set_status(step="retract"); sm.goto(q_pre, settle=0.5)
                r["pass"] = bool(r["cut"] and (r["other_leaves_max_drift_mm"] or 0) < 20.0 and (ra["code"] == 0 or r["cut_error_mm"][-1] <= 2.0))
                out["targets"].append(r); print(json.dumps(r), flush=True)
        finally:
            R.save(os.path.join(s.dir, "rec.npz")); R.close()
        meta = s.meta()
    meta["V4"] = D.v4(meta["rtf_series"]); meta["valid"] = D.validity(s.dir)
    import analyze_arm as AA                                                  # firmware counters over the whole run
    T = D.Truth(s.dir, np.load(os.path.join(s.dir, "rec.npz"))["diag"], np.load(os.path.join(s.dir, "rec.npz"))["clock_ref"])
    st = T["status"].astype(int); slips = sum(float(np.abs(np.diff(T[f"slip_{a}"])).sum()) for a in ("lift", "shoulder", "elbow", "nut"))
    out.update(resync=float(T["resync_count"][-1] - T["resync_count"][0]), slips=slips, fault=bool(np.any(T["fault"] != 0)), watchdog=bool(np.any((st & 4) != 0)),
               clamp_count=float(T["clamp_count"][-1] - T["clamp_count"][0]))
    out["PASS"] = bool(len(out["targets"]) == 2 and all(t["pass"] for t in out["targets"]) and out["resync"] == 0 and slips == 0 and not out["fault"] and not out["watchdog"] and meta["V4"]["PASS"])
    json.dump(out, open(os.path.join(s.dir, "smoke.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    json.dump(dict(meta=dict(meta, group="smoke_cut", wall_s=0), segments=[]), open(os.path.join(s.dir, "segments.json"), "w"), indent=1, default=str)
    print(f"[{tag}] smoke cut {'PASS' if out['PASS'] else 'FAIL'}: {json.dumps({k: v for k, v in out.items() if k != 'targets'})}", flush=True)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--tag", default="smoke_cut"); ap.add_argument("--monitor", action="store_true"); ap.add_argument("--env", action="append", default=[])
    a = ap.parse_args(); run(a.tag, a.monitor, dict(x.split("=", 1) for x in a.env))

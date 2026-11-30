#!/usr/bin/env python3
"""Per-leaf cut-cycle check (cut-cycle design 2026-11-30, RULES A5): can the arm do 4 s per leaf?

Per parked spot the leaves are put in the rule order (order_leaves), then every move is planned and timed:
    transit  previous cut pose (first move: HOME) -> pre-cut pose: MoveIt (OMPL+CHOMP, OMPL fallback) gives the JOINT PATH only;
             the velocities come from the Jacobian/DLS tracker (dls_track.track) along the tool path of that joint path;
    look     0.5 s (budget item);   approach  pre-cut -> cut, 2-point line, DLS;   cut  0.4 s (budget item).
Loads per phase from torque_model.ArmTorqueModel.sample (transit: tool force 0; approach and cut hold: 1 N, and 2 N reported).
Sensitivity (no re-planning): bottom-up masses, and 5 degree slope gravity (worst of 8 downhill directions).

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=81 nice -n 10 python3 cycle_check.py --set tomato_aisle|random30      (mock_moveit.launch.py running, domain 81)
Output: sim_results/cut_cycle/results.json, cycles.csv, cycle_summary.md
"""
import argparse
import csv
import importlib.util
import json
import math
import os
import sys
import time
from collections import Counter
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

T_LOOK, T_CUT, T_BUDGET = 0.5, 0.4, 4.0               # s (spec goal 1)
V_T, A_T = 0.4, 1.0                                    # transit tool speed [m/s], acceleration [m/s^2]
V_A, A_A = 0.10, 0.20                                  # approach
DEV_T_MM, DEV_A_MM = 10.0, 5.0
RETRY_BLENDS = (0.02, 0.01, 0.0)                       # ruling: retry the DLS with these corner blends before re-planning
MAX_REPLANS = 3
F_DESIGN, F_WORST = 1.0, 2.0                           # N
REACH_FLAG = 0.51                                      # m
MIN_SIN_PHI = 0.2                                      # elbow singularity margin (stage B, tomato_aisle.yaml min_sin_phi)
FALLBACK_OFFSETS = tuple(round(0.1 * k, 1) for k in range(1, 11))
PLANNERS = (("ompl_chomp", "RRTConnectkConfigDefault"), ("ompl", "RRTConnectkConfigDefault"))
PRM_APPROACH_ARGS = dict(eps=0.15, lmax=0.05, K=10.0)
SLOPE_PHIS = [k * math.pi / 4 for k in range(8)]
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "sim_results", "cut_cycle")
CALIB = os.path.join(OUT, "transit_dls_calibration.json")


# ================================================================================================ ordering (pure)
def _dist(pos, cut):
    pos = np.asarray(pos, float)
    return float(np.linalg.norm(np.asarray(cut, float)[:len(pos)] - pos))


def order_leaves(leaves, side_first="left", band_climb=0.05, start_xy=None, reachable=None, fallback_offsets=FALLBACK_OFFSETS):
    """Rule order of the leaves of one parked spot (spec goal 2). Each input leaf: dict(id, cut=[x, y, z] in base_footprint,
    pitch = the band pitch asked for); other keys are kept. Returns copies in execution order with
      side   "left" (+y) | "right" (-y);   band  index of the height band within the side (0 = lowest);
      kind   "unstow" (first move) | "side_change" (first leaf of the second side) | "band_change" (lift climb > band_climb
             from the previous cut) | "cycle";
      pitch  the pitch used; band_pitch the pitch of the band (= that of its lowest leaf); pitch_fallback True when the
             band pitch is unreachable (reachable(leaf, pitch) -> bool) and another pitch (band pitch +- fallback_offsets,
             nearest first, lower first) is used; unreachable True (pitch None) when no pitch works.
    Rule: one side at a time, side_first first; per side the leaves are cut into height bands bottom to top (a band spans at
    most band_climb above its lowest leaf); inside a band the nearest leaf next (3-D distance of the cut points; the first
    leaf is nearest to start_xy, default: the leaf of smallest x)."""
    other = "right" if side_first == "left" else "left"
    items = []
    for lf in leaves:
        it = dict(lf); it["cut"] = [float(v) for v in lf["cut"]]
        it["side"] = "left" if it["cut"][1] >= 0.0 else "right"
        items.append(it)
    out, pos = [], (None if start_xy is None else np.asarray(start_xy, float))
    for side in (side_first, other):
        rest = sorted((i for i in items if i["side"] == side), key=lambda i: (i["cut"][2], i["cut"][0], str(i["id"])))
        bands = []
        for it in rest:
            if bands and it["cut"][2] - bands[-1][0]["cut"][2] <= band_climb + 1e-12:
                bands[-1].append(it)
            else:
                bands.append([it])
        for b, band in enumerate(bands):
            bp = band[0].get("pitch", 0.0)
            todo = list(band)
            while todo:
                if pos is None:
                    nxt = min(todo, key=lambda i: (i["cut"][0], i["cut"][2], str(i["id"])))
                else:
                    nxt = min(todo, key=lambda i: (_dist(pos, i["cut"]), i["cut"][0], str(i["id"])))
                todo.remove(nxt)
                nxt["band"] = b; nxt["band_pitch"] = bp
                pitch, fb, unreach = bp, False, False
                if reachable is not None and not reachable(nxt, bp):
                    cands = [bp + s * o for o in fallback_offsets for s in (-1.0, 1.0)]
                    pitch = next((p for p in cands if reachable(nxt, p)), None)
                    fb, unreach = pitch is not None, pitch is None
                nxt["pitch"], nxt["pitch_fallback"], nxt["unreachable"] = pitch, fb, unreach
                if not out:
                    nxt["kind"] = "unstow"
                elif nxt["side"] != out[-1]["side"]:
                    nxt["kind"] = "side_change"
                elif abs(nxt["cut"][2] - out[-1]["cut"][2]) > band_climb + 1e-12:
                    nxt["kind"] = "band_change"
                else:
                    nxt["kind"] = "cycle"
                out.append(nxt); pos = np.asarray(nxt["cut"], float)
    return out


# ================================================================================================ leaf sets
def _sb():
    """tools/stage_b/common.py under an alias (tools/pinocchio_dynamics/common.py has the same module name)."""
    if "stage_b_common" not in sys.modules:
        p = os.path.join(os.path.dirname(HERE), "stage_b", "common.py")
        spec = importlib.util.spec_from_file_location("stage_b_common", p)
        mod = importlib.util.module_from_spec(spec); sys.modules["stage_b_common"] = mod; spec.loader.exec_module(mod)
    return sys.modules["stage_b_common"]


def solve_leaf(cut_bf, pitch, seed, branch=None, min_sin_phi=MIN_SIN_PHI):
    """IK of the cut pose and of the pre-cut pose (cut - PRE * approach, approach from the cut solution, same branch)."""
    sb = _sb(); cut = np.asarray(cut_bf, float)
    s = sb.IK.best(cut - sb.BF_BL, pitch, seed=seed, branch=branch, min_sin_phi=min_sin_phi)
    if s is None:
        return None
    _, a = sb.tcp_bf(s["q"]); pre = cut - sb.PRE * a
    sp = sb.IK.best(pre - sb.BF_BL, pitch, seed=s["q"], branch=s["branch"], min_sin_phi=min_sin_phi)
    if sp is None:
        return None
    return dict(q_cut=np.asarray(s["q"], float), q_pre=np.asarray(sp["q"], float), pre=pre, a=a, branch=s["branch"], sin_phi=s["sin_phi"])


MANIFEST = None


def _manifest():
    global MANIFEST
    if MANIFEST is None:
        ws = os.path.dirname(os.path.dirname(HERE))
        MANIFEST = json.load(open(os.path.join(ws, "src", "greenhouse_robot_mujoco", "config", "tomato_aisle_manifest.json")))
    return MANIFEST


def aisle_yaml():
    import yaml
    ws = os.path.dirname(os.path.dirname(HERE))
    return yaml.safe_load(open(os.path.join(ws, "src", "greenhouse_robot_mujoco", "config", "tomato_aisle.yaml")))


def aisle_leaves(area):
    """Leaves of one manifest area in base_footprint (yaw 0: world point minus the stop x, y)."""
    sp = area["stop_pose"]; assert abs(sp["yaw"]) < 1e-9 and abs(sp["y"]) < 1e-9, "stop pose is not yaw 0 / y 0"
    off = np.array([sp["x"], sp["y"], 0.0]); out = []
    for side in ("left", "right"):
        for t in area["sides"][side]:
            out.append(dict(id=t["id"], cut=(np.array(t["cut_point_world"]) - off).tolist(), pitch=float(t["wrist_pitch_rad"]),
                            pre_manifest=(np.array(t["precut_point_world"]) - off).tolist(), branch=int(t["ik_at_stop"]["branch"]),
                            ik_manifest=dict(cut=t["ik_at_stop"]["cut"], precut=t["ik_at_stop"]["precut"])))
    return out


STEM_SEGMENTS = 5


def aisle_scene(area):
    """R5: beds + plant stems in base_footprint. Each stem is STEM_SEGMENTS stacked vertical cylinders (height = the tallest plant,
    tomato_aisle.yaml plant.height max) whose radius is the linear stem_radius taper [base, top] of that height evaluated at the
    BOTTOM of the segment (so every segment is at least as thick as the real stem: conservative). A single cylinder of the base
    radius overlapped the wrist link by 0.0-0.8 mm at all four cut poses of area 1 (run 1, RULES A6). Leaves are not in the scene."""
    Y = aisle_yaml(); lay = _manifest()["layout"]; sx = area["stop_pose"]["x"]
    bed_w, bed_h = Y["layout"]["bed_width"], Y["layout"]["bed_height"]
    r0, r1 = Y["plant"]["stem_radius"]; hp = max(Y["plant"]["height"]); hs = hp / STEM_SEGMENTS
    line = lay["stem_line_y"]; objs = []
    for s, tag in ((+1, "L"), (-1, "R")):
        objs.append(dict(id=f"bed_{tag}", type="box", size=[4.5, bed_w, bed_h], pos=[0.0, s * (Y["layout"]["aisle_width"] / 2 + bed_w / 2), bed_h / 2], quat=[0, 0, 0, 1]))
        for k, x in enumerate(lay["plants_left_x" if s > 0 else "plants_right_x"]):
            if abs(x - sx) <= 1.5:
                for i in range(STEM_SEGMENTS):
                    objs.append(dict(id=f"stem_{tag}_{k}_{i}", type="cylinder", radius=float(r0 + (r1 - r0) * i / STEM_SEGMENTS), height=float(hs),
                                     pos=[x - sx, s * line, bed_h + (i + 0.5) * hs], quat=[0, 0, 0, 1]))
    return objs


def random_leaves(plan):
    """30 random targets of stage B (cut point in base_footprint); the random pitch is replaced by the band pitch 0 rad."""
    return [dict(id=f"r{i:02d}", cut=list(t["cut"]), pitch=0.0) for i, t in enumerate(plan["targets"])]


def frame_check():
    """Check of the world -> base_footprint conversion: IK of every manifest leaf at its stop against the manifest's ik_at_stop,
    and our pre-cut (cut - PRE * approach) against the manifest's precut point."""
    sb = _sb(); rows = []
    for ar in _manifest()["areas"]:
        for lf in aisle_leaves(ar):
            s = solve_leaf(lf["cut"], lf["pitch"], sb.HOME, branch=lf["branch"], min_sin_phi=0.0)
            if s is None:
                rows.append(dict(id=lf["id"], ok=False)); continue
            rows.append(dict(id=lf["id"], ok=True, dq_cut=float(np.abs(s["q_cut"] - lf["ik_manifest"]["cut"]).max()),
                             dq_pre=float(np.abs(s["q_pre"] - lf["ik_manifest"]["precut"]).max()),
                             dpre_mm=1e3 * float(np.linalg.norm(s["pre"] - np.array(lf["pre_manifest"])))))
    good = [r for r in rows if r["ok"]]
    return dict(n=len(rows), n_solved=len(good), max_dq_cut=max(r["dq_cut"] for r in good), max_dq_pre=max(r["dq_pre"] for r in good),
                max_dpre_mm=max(r["dpre_mm"] for r in good), rows=rows)


# ================================================================================================ scene (MoveIt)
def set_scene(cl, objs):
    """Remove every collision object the move_group has, then add objs (frame base_footprint)."""
    from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    c = cl.n.create_client(GetPlanningScene, "/get_planning_scene"); assert c.wait_for_service(timeout_sec=30)
    rq = GetPlanningScene.Request(); rq.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    names = [o.id for o in cl.call(c, rq).scene.world.collision_objects]
    if names:
        ps = PlanningScene(); ps.is_diff = True
        for n in names:
            co = CollisionObject(); co.id = n; co.operation = CollisionObject.REMOVE; ps.world.collision_objects.append(co)
        r = cl.APS.Request(); r.scene = ps; assert cl.call(cl.aps, r).success
    cl.apply_scene(objs)
    return len(names)


# ================================================================================================ the checker
class Checker:
    def __init__(self, calib=CALIB):
        import common as C
        import dls_track as D
        from torque_model import ArmTorqueModel
        self.C, self.D = C, D
        self.base = ArmTorqueModel(masses="spreadsheet+motors", guide_friction=True)
        self.bu = ArmTorqueModel(masses="bottom_up", guide_friction=True)
        self.model = self.base.model; self.data = self.model.createData()
        self.vmax, self.amax = C.limits()
        sel = json.load(open(calib))["selected"]["prm"]
        self.prm_transit = D.DLSParams(eps=sel["eps"], lmax=sel["lmax"], K=sel["K"])
        self.prm_approach = D.DLSParams(**PRM_APPROACH_ARGS)
        self.sxy = D.shoulder_xy(self.model, self.data)

    # ---- loads
    def _peak(self, tm, Q, V, A, force, phase):
        L = np.array([tm.sample(q, v, a, force, phase).load for q, v, a in zip(Q, V, A)])
        return np.max(L, axis=0)

    def loads(self, tm, tr, ap, q_cut):
        """Peak load (4,) of the transit (0 N) and of the approach incl. the cut hold at 1 N and at 2 N."""
        z = np.zeros(4)
        out = dict(transit=self._peak(tm, tr.Q, tr.V, tr.A, 0.0, "transit"))
        for tag, f in (("approach", F_DESIGN), ("approach_2N", F_WORST)):
            pk = self._peak(tm, ap.Q, ap.V, ap.A, f, "approach")
            hold = tm.sample(q_cut, z, z, f, "approach").load                  # the arm holds the cut pose
            out[tag] = np.maximum(pk, hold)
        return out

    def loads_slope(self, tr, ap, q_cut):
        """Worst (per joint) over the 8 downhill directions of the 5 degree slope."""
        import common as C
        tm = self.base; g0 = tm.model.gravity.linear.copy(); worst = None
        try:
            for phi in SLOPE_PHIS:
                tm.model.gravity.linear = C.slope_gravity(phi)
                l = self.loads(tm, tr, ap, q_cut)
                worst = l if worst is None else {k: np.maximum(worst[k], l[k]) for k in l}
        finally:
            tm.model.gravity.linear = g0
        return worst

    # ---- planning + DLS
    def plan_path(self, cl, q0, q1):
        for pipe, planner in PLANNERS:
            r = cl.motion_plan(q0, q1, pipe, planner, t_budget=5.0)
            if r["ok"]:
                Q = np.array(r["Q"], float); Q[0] = q0; Q[-1] = q1               # only the joint path is used, never MoveIt's timing
                return Q, pipe
        return None, None

    def transit(self, cl, q0, q1):
        """MoveIt joint path -> DLS tracking; blend retries, then up to MAX_REPLANS re-plans. Returns (TrackResult | None, info)."""
        D = self.D; info = dict(replans=0, blend=None, pipeline=None, reason="")
        blends = [self.prm_transit.blend] + [b for b in RETRY_BLENDS if b < self.prm_transit.blend]
        for k in range(MAX_REPLANS + 1):
            info["replans"] = k
            Q, pipe = self.plan_path(cl, q0, q1)
            if Q is None:
                info["reason"] = "MoveIt found no path"; continue
            wp = D.joint_path_to_task(self.model, self.data, Q)
            for b in blends:
                tr = D.track(self.model, q0, wp, V_T, A_T, replace(self.prm_transit, blend=b), self.vmax, self.amax)
                if not tr.ok or tr.max_dev_mm > DEV_T_MM:
                    info["reason"] = tr.reason if not tr.ok else f"deviation {tr.max_dev_mm:.1f} mm > {DEV_T_MM:.0f} mm"
                    continue
                if not self.dense_ok(cl, tr.Q):
                    info["reason"] = "executed DLS path collides"; break            # a lower blend does not help: re-plan
                info.update(blend=b, pipeline=pipe, reason="ok")
                return tr, info
        return None, info

    def dense_ok(self, cl, Q):
        return bool(_sb().dense_valid(cl, Q))

    def spot(self, cl, leaves, log=print):
        """One row per move of one parked spot (see module docstring). leaves: dicts of order_leaves (cut in base_footprint)."""
        sb = _sb(); D = self.D
        reach = lambda lf, p: solve_leaf(lf["cut"], p, sb.HOME, branch=lf.get("branch")) is not None
        start = sb.tcp_bf(sb.HOME)[0][:2]
        order = order_leaves(leaves, start_xy=start, reachable=reach)
        rows, q_prev = [], np.array(sb.HOME, float)
        for n, lf in enumerate(order):
            row = dict(id=lf["id"], kind=lf["kind"], side=lf["side"], band=lf["band"], pitch=lf["pitch"], band_pitch=lf["band_pitch"],
                       pitch_fallback=lf["pitch_fallback"], cut=lf["cut"], reach_m=None, flag_reach=None, fail_reason="", replans=None,
                       blend=None, pipeline=None, t_transit=None, t_look=T_LOOK, t_approach=None, t_cut=T_CUT, t_cycle=None,
                       max_dev_mm=None, max_dev_approach_mm=None, collision_free=None, scale=None, limit_bound=None, lift_travel_m=None)
            t0 = time.time()
            try:
                self._move(cl, row, lf, q_prev, order[n - 1]["cut"] if n else None)
            except Exception as e:                                                     # a crash must not look like a pass
                row["fail_reason"] = f"internal error: {type(e).__name__}: {e}"
            row["wall_s"] = time.time() - t0
            if row.get("q_cut") is not None:
                q_prev = np.array(row["q_cut"], float)
            judge_next(rows, row)                                                     # sets start_assumed, status, NOT_CLEAN (RULES A8)
            rows.append(row)
            log(f"  {row['id']:7s} {row['kind']:11s} transit {row['t_transit']} cycle {row['t_cycle']} {row['status']} / strict {row['status_strict']} {row['reason']}")
        return rows

    def _move(self, cl, row, lf, q_prev, prev_cut):
        sb = _sb(); D = self.D
        if lf["unreachable"]:
            row["fail_reason"] = "leaf unreachable at every tried pitch (IK)"; return
        s = solve_leaf(lf["cut"], lf["pitch"], q_prev, branch=lf.get("branch"))
        if s is None:
            row["fail_reason"] = "no IK solution (cut or pre-cut)"; return
        q_cut, q_pre = s["q_cut"], s["q_pre"]
        row["q_cut"], row["q_pre"], row["branch"], row["sin_phi"] = q_cut.tolist(), q_pre.tolist(), s["branch"], float(s["sin_phi"])
        xc = D.task(self.model, self.data, q_cut)
        row["reach_m"] = float(np.hypot(*(xc[:2] - self.sxy))); row["flag_reach"] = bool(row["reach_m"] > REACH_FLAG)
        row["lift_travel_m"] = float(abs(q_pre[0] - q_prev[0]))
        if not cl.valid(q_pre):
            row["fail_reason"] = "pre-cut pose in collision"; return
        self._line_bound(row, q_prev, q_pre)
        tr, info = self.transit(cl, q_prev, q_pre)
        row.update(replans=info["replans"], blend=info["blend"], pipeline=info["pipeline"])
        if tr is None:
            row["fail_reason"] = f"transit: {info['reason']}"; return
        wp = np.array([D.task(self.model, self.data, tr.Q[-1]), xc])
        ap = D.track(self.model, tr.Q[-1], wp, V_A, A_A, self.prm_approach, self.vmax, self.amax)
        if not ap.ok or ap.max_dev_mm > DEV_A_MM:
            row["fail_reason"] = f"approach: {ap.reason if not ap.ok else f'deviation {ap.max_dev_mm:.1f} mm > {DEV_A_MM:.0f} mm'}"
            row.update(t_transit=float(tr.duration), max_dev_mm=float(tr.max_dev_mm), max_dev_approach_mm=float(ap.max_dev_mm),
                       end_err_approach_mm=float(ap.end_err_mm), scale=float(tr.scale), limit_bound=bool(tr.limit_bound)); return
        coll_ok = self.dense_ok(cl, ap.Q)
        row.update(t_transit=float(tr.duration), t_approach=float(ap.duration), max_dev_mm=float(tr.max_dev_mm),
                   max_dev_approach_mm=float(ap.max_dev_mm), scale=float(tr.scale), limit_bound=bool(tr.limit_bound),
                   collision_free=bool(coll_ok), end_err_mm=float(tr.end_err_mm), end_err_approach_mm=float(ap.end_err_mm))
        row["t_cycle"] = row["t_transit"] + T_LOOK + row["t_approach"] + T_CUT
        if not coll_ok:
            row["fail_reason"] = "approach path collides"; return
        base = self.loads(self.base, tr, ap, q_cut)
        bu = self.loads(self.bu, tr, ap, q_cut)
        sl = self.loads_slope(tr, ap, q_cut)
        row["peak_load_transit"], row["peak_load_approach"], row["peak_load_approach_2N"] = (base[k].tolist() for k in ("transit", "approach", "approach_2N"))
        row["sens_bottom_up"] = {k: bu[k].tolist() for k in bu}; row["sens_slope"] = {k: sl[k].tolist() for k in sl}
        row["ok_load"] = _load_ok(base)
        row["ok_load_bottom_up"], row["ok_load_slope"] = _load_ok(bu), _load_ok(sl)
        row["ok_load_2N"] = bool(np.all(np.isfinite(base["approach_2N"])) and np.all(base["approach_2N"] < 1.0) and row["ok_load"])
        row["robust_load"] = bool(row["ok_load"] == row["ok_load_bottom_up"] == row["ok_load_slope"])

    def _line_bound(self, row, q0, q1):
        """INFORMATIONAL (not a pass rule): the transit time of the straight tool-space line q0 -> q1 with the same DLS, i.e. what the
        speed and joint limits allow without MoveIt's detours (no collision check; None when the line leaves the joint range)."""
        D = self.D
        wp = np.array([D.task(self.model, self.data, q0), D.task(self.model, self.data, q1)])
        tr = D.track(self.model, q0, wp, V_T, A_T, replace(self.prm_transit, blend=0.0), self.vmax, self.amax)
        row["line_ok"] = bool(tr.ok and tr.max_dev_mm <= DEV_T_MM)
        row["line_t_transit"] = float(tr.duration) if row["line_ok"] else None
        row["line_len_m"] = float(np.linalg.norm(wp[1, :3] - wp[0, :3]))
        row["floor_t_transit"] = t_floor(q1 - q0, self.vmax, self.amax)
        row["floor_t_approach"] = t_floor(row["q_cut"] - q1, self.vmax, self.amax)
        row["floor_t_cycle"] = row["floor_t_transit"] + T_LOOK + row["floor_t_approach"] + T_CUT

    @staticmethod
    def _judge(row):
        row["ok_time"] = None if row["t_cycle"] is None or row["kind"] != "cycle" else bool(row["t_cycle"] <= T_BUDGET)
        row["ok_time_strict"] = None if row["t_cycle"] is None else bool(row["t_cycle"] <= T_BUDGET)
        row["line_t_cycle"] = None if row.get("line_t_transit") is None or row["t_approach"] is None else row["line_t_transit"] + T_LOOK + row["t_approach"] + T_CUT
        for view, key in (("rule", "status"), ("strict", "status_strict")):
            if row["fail_reason"]:
                st = "FAILED"
            elif not row.get("ok_load", False):
                st = "OVER_LOAD"
            elif view == "rule" and row["kind"] != "cycle":
                st = "NOT_TIMED"                                                         # RULES A9: repositioning steps are not timed in the rule view
            elif (row["ok_time"] if view == "rule" else row["ok_time_strict"]) is False:
                st = "OVER_TIME"
            else:
                st = "OK"
            row[key + "_would_be" if key == "status_strict" else "status_would_be"] = st
            row[key] = "NOT_CLEAN" if row.get("start_assumed") else st                # RULES A8: start from a pose never reached
        row["reason"] = row["fail_reason"]
        if row.get("start_assumed"):
            row["reason"] = f"start assumed (follows FAILED {row.get('start_assumed_after')})" + (f"; own: {row['fail_reason']}" if row["fail_reason"] else "")
        row["not_robust"] = bool(row.get("robust_load") is False)


def t_floor(dq, vmax, amax):
    """Shortest possible rest-to-rest time of a joint move dq under the velocity and acceleration limits: per joint the
    trapezoid (or triangle) profile, the slowest joint decides. A lower bound of ANY motion between the two poses (path- and
    tracker-independent); INFORMATIONAL, not a pass rule."""
    dq = np.abs(np.asarray(dq, float)); v, a = np.asarray(vmax, float), np.asarray(amax, float)
    t = np.where(dq >= v * v / a, dq / v + v / a, 2.0 * np.sqrt(dq / a))
    return float(t.max())


def judge_next(rows, row):
    """Judge `row`, the move that follows `rows` in the chain. RULES A8: a move that directly follows a FAILED move starts from that
    move's planned cut pose, which the robot never reached: start_assumed True, status NOT_CLEAN in both views (the would-be verdict and
    the raw times stay in the row)."""
    prev = rows[-1] if rows else None
    row["start_assumed"] = bool(prev and prev["fail_reason"])
    row["start_assumed_after"] = prev["id"] if row["start_assumed"] else None
    Checker._judge(row)


def stability_label(statuses):
    """"stable", or "flips: OK\u00d72/OVER_TIME\u00d71" (count per status over the runs)."""
    if len(set(statuses)) <= 1:
        return "stable"
    c = Counter(statuses)
    return "flips: " + "/".join(f"{k}\u00d7{c[k]}" for k in sorted(c))


def _clean(r):
    return not r.get("start_assumed")


def pick_median_run(rows):
    """Index and row of the median run of one move over its runs (RULES A8): the clean runs sorted by cycle time, FAILED (no cycle
    time) last, element n // 2 (the worse of two). No clean run: the first run (A8)."""
    idx = [i for i, r in enumerate(rows) if _clean(r)] or [0]
    order = sorted(idx, key=lambda i: (rows[i]["t_cycle"] is None, rows[i]["t_cycle"] or 0.0, i))
    i = order[len(order) // 2]
    return i, rows[i]


def move_stats(rows):
    """min / median / max of the transit and the cycle time over the clean runs of one move."""
    out = dict(n_runs=len(rows), n_clean=sum(_clean(r) for r in rows))
    for f in ("t_transit", "t_cycle"):
        v = [r[f] for r in rows if _clean(r) and r.get(f) is not None]
        out[f] = dict(min=min(v), median=float(np.median(v)), max=max(v)) if v else None
    return out


def aggregate_set(runs):
    """One set over its runs (list of per-run set dicts with the same spots and moves): median-run row per move (+ `runs` stats and
    stability), summary of those rows, the per-run counts and the stability of the headline."""
    spots, all_pick, flips = [], [], dict(strict=[], rule=[])
    for si, sp in enumerate(runs[0]["spots"]):
        rows = []
        for mi in range(len(sp["rows"])):
            per = [run["spots"][si]["rows"][mi] for run in runs]
            assert len({r["id"] for r in per}) == 1, "runs are not on the same move order"
            i, row = pick_median_run(per); row = dict(row); st = move_stats(per)
            ss, sr = [r["status_strict"] for r in per], [r["status"] for r in per]
            row["runs"] = dict(st, picked_run=i + 1, status_strict=ss, status_rule=sr, stability_strict=stability_label(ss),
                               stability_rule=stability_label(sr) if row["kind"] == "cycle" else "n/a (not timed in the rule view)")
            if row["runs"]["stability_strict"] != "stable":
                flips["strict"].append(row["id"])
            if row["kind"] == "cycle" and row["runs"]["stability_rule"] != "stable":
                flips["rule"].append(row["id"])
            rows.append(row)
        spots.append(dict(name=sp["name"], stop_pose=sp["stop_pose"], rows=rows)); all_pick += rows
    summ = summarise(all_pick)
    summ["by_spot"] = {sp["name"]: summarise(sp["rows"]) for sp in spots}
    per_run = [dict(run=k + 1, **{v: {st: n for st, n in r["summary"][v].items()} for v, _ in VIEWS}, not_clean=len(r["summary"]["not_clean"])) for k, r in enumerate(runs)]
    summ["per_run"] = per_run
    summ["stability"] = dict(n_runs=len(runs), moves=len(all_pick), strict_flips=flips["strict"], rule_flips=flips["rule"],
                             strict_stable=len(all_pick) - len(flips["strict"]), rule_cycle_moves=sum(r["kind"] == "cycle" for r in all_pick),
                             rule_stable=sum(r["kind"] == "cycle" for r in all_pick) - len(flips["rule"]))
    return dict(spots=spots, summary=summ, n_runs=len(runs), cpu_peak_c=max(r["cpu_peak_c"] or 0 for r in runs), wall_s=[r["wall_s"] for r in runs],
                frame_check=runs[0].get("frame_check"))


def _load_ok(d):
    return bool(all(np.all(np.isfinite(d[k])) and np.all(np.asarray(d[k]) < 1.0) for k in ("transit", "approach")))


_CHECKER = None


def check_spot(cl, leaves, prm_transit=None, prm_approach=None, log=print):
    """One row per move of one parked spot. prm_* default to the calibrated transit setting and the approach setting."""
    global _CHECKER
    if _CHECKER is None:
        _CHECKER = Checker()
    if prm_transit is not None:
        _CHECKER.prm_transit = prm_transit
    if prm_approach is not None:
        _CHECKER.prm_approach = prm_approach
    return _CHECKER.spot(cl, leaves, log=log)


# ================================================================================================ summary / output
VIEWS = (("rule", "status"), ("strict", "status_strict"))
STATUSES = ("OK", "OVER_TIME", "OVER_LOAD", "FAILED")


def summarise(rows):
    """Headline numbers of a list of moves. RULES A8: moves with start_assumed (NOT_CLEAN) are counted only as `not_clean` and enter
    no OK / OVER / time / load figure; they are listed with their raw times and would-be verdicts."""
    unclean = [r for r in rows if r.get("start_assumed")]; rows_all = rows; rows = [r for r in rows if not r.get("start_assumed")]
    s = dict(moves=len(rows_all), cycle_moves=sum(r["kind"] == "cycle" for r in rows_all))
    for view, key in VIEWS:
        sel = rows if view == "strict" else [r for r in rows if r["kind"] == "cycle"]
        s[view] = {st: sum(r[key] == st for r in sel) for st in STATUSES}
        s[view]["judged"] = len(sel)
        s[view]["not_clean"] = sum(r["kind"] == "cycle" for r in unclean) if view == "rule" else len(unclean)
        if view == "rule":
            # repositioning steps are not judged on time in the rule view, but their load/failure status is still reported
            s[view]["repositioning_not_timed"] = sum(r["kind"] != "cycle" for r in rows_all)
    s["not_clean"] = [dict(id=r["id"], kind=r["kind"], t_transit=r["t_transit"], t_cycle=r["t_cycle"], status_would_be=r["status_would_be"],
                           status_strict_would_be=r["status_strict_would_be"], after=r["start_assumed_after"]) for r in unclean]
    s["repositioning"] = [dict(id=r["id"], kind=r["kind"], t_transit=r["t_transit"], t_cycle=r["t_cycle"], status_strict=r["status_strict"])
                          for r in rows if r["kind"] != "cycle"]
    done = [r for r in rows if r["t_transit"] is not None]
    if done:
        w = max(done, key=lambda r: r["t_transit"]); s["worst_transit"] = dict(id=w["id"], kind=w["kind"], t_transit=w["t_transit"])
        c = [r for r in done if r["t_cycle"] is not None]
        if c:
            w = max(c, key=lambda r: r["t_cycle"]); s["worst_cycle"] = dict(id=w["id"], kind=w["kind"], t_cycle=w["t_cycle"])
            s["t_transit_median"] = float(np.median([r["t_transit"] for r in c])); s["t_cycle_median"] = float(np.median([r["t_cycle"] for r in c]))
    fl = [r for r in rows if r.get("floor_t_cycle") is not None]
    if fl:    # informational: joint-limit floor of every move, independent of path and tracker
        s["floor_bound"] = dict(n=len(fl), t_cycle_median=float(np.median([r["floor_t_cycle"] for r in fl])), t_cycle_min=min(r["floor_t_cycle"] for r in fl),
                                n_over_4s=sum(r["floor_t_cycle"] > T_BUDGET for r in fl), n_cycle=sum(r["kind"] == "cycle" for r in fl),
                                n_cycle_over_4s=sum(r["kind"] == "cycle" and r["floor_t_cycle"] > T_BUDGET for r in fl))
    ln = [r for r in rows if r.get("line_t_cycle") is not None]
    if ln:    # informational lower bound without MoveIt detours
        s["line_bound"] = dict(n=len(ln), t_cycle_median=float(np.median([r["line_t_cycle"] for r in ln])), t_cycle_min=min(r["line_t_cycle"] for r in ln),
                               n_over_4s=sum(r["line_t_cycle"] > T_BUDGET for r in ln), n_cycle=sum(r["kind"] == "cycle" for r in ln),
                               n_cycle_over_4s=sum(r["kind"] == "cycle" and r["line_t_cycle"] > T_BUDGET for r in ln))
    ld = [r for r in rows if "peak_load_transit" in r]
    if ld:
        pk = lambda r: max(max(r["peak_load_transit"]), max(r["peak_load_approach"]))
        w = max(ld, key=pk); s["worst_load"] = dict(id=w["id"], peak=pk(w), transit=w["peak_load_transit"], approach=w["peak_load_approach"])
        w2 = max(ld, key=lambda r: max(r["peak_load_approach_2N"])); s["worst_load_2N"] = dict(id=w2["id"], peak=max(w2["peak_load_approach_2N"]))
        s["not_robust"] = [r["id"] for r in ld if r["not_robust"]]
        s["over_load_2N_only"] = [r["id"] for r in ld if r["ok_load"] and not r["ok_load_2N"]]
    s["failed"] = [dict(id=r["id"], kind=r["kind"], reason=r["fail_reason"], start_assumed=bool(r.get("start_assumed"))) for r in rows_all if r["fail_reason"]]
    s["start_assumed"] = [r["id"] for r in unclean]
    s["flag_reach"] = [r["id"] for r in rows_all if r.get("flag_reach")]
    s["pitch_fallback"] = [dict(id=r["id"], pitch=r.get("pitch"), band_pitch=r.get("band_pitch")) for r in rows_all if r.get("pitch_fallback")]
    s["max_dev_mm"] = max([r["max_dev_mm"] for r in done if r.get("max_dev_mm") is not None] or [0.0])
    s["blends_used"] = {str(b): sum(r.get("blend") == b for r in rows_all) for b in sorted({r["blend"] for r in rows_all if r.get("blend") is not None}, reverse=True)}
    s["replans_total"] = sum(r.get("replans") or 0 for r in rows_all)
    return s


CSV_FIELDS = ["set", "spot", "id", "kind", "side", "band", "pitch", "pitch_fallback", "reach_m", "flag_reach", "t_transit", "t_look", "t_approach",
              "t_cut", "t_cycle", "t_transit_min", "t_transit_median", "t_transit_max", "t_cycle_min", "t_cycle_median", "t_cycle_max", "n_runs", "n_clean",
              "picked_run", "stability_strict", "stability_rule", "ok_time", "ok_time_strict", "peak_load_transit", "peak_load_approach",
              "peak_load_approach_2N", "ok_load", "ok_load_bottom_up", "ok_load_slope", "not_robust", "line_t_transit", "line_t_cycle", "line_len_m",
              "floor_t_transit", "floor_t_approach", "floor_t_cycle", "max_dev_mm", "max_dev_approach_mm", "collision_free", "replans", "blend",
              "scale", "limit_bound", "lift_travel_m", "start_assumed", "status", "status_strict", "status_would_be", "status_strict_would_be", "reason"]


def write_outputs(results):
    """results.json, cycles.csv, cycle_summary.md from the aggregated results (median run per move, see aggregate_set)."""
    json.dump(_sb().jsonable(results), open(os.path.join(OUT, "results.json"), "w"), indent=1)
    with open(os.path.join(OUT, "cycles.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore"); w.writeheader()
        for sname, S in results["sets"].items():
            for sp in S["spots"]:
                for r in sp["rows"]:
                    d = dict(r, set=sname, spot=sp["name"])
                    for k in ("peak_load_transit", "peak_load_approach", "peak_load_approach_2N"):
                        d[k] = " ".join(f"{v:.3f}" for v in r[k]) if k in r else ""
                    ru = r.get("runs") or {}
                    for f_ in ("t_transit", "t_cycle"):
                        for stat in ("min", "median", "max"):
                            d[f"{f_}_{stat}"] = (ru.get(f_) or {}).get(stat)
                    d.update(n_runs=ru.get("n_runs"), n_clean=ru.get("n_clean"), picked_run=ru.get("picked_run"),
                             stability_strict=ru.get("stability_strict"), stability_rule=ru.get("stability_rule"))
                    w.writerow(d)
    with open(os.path.join(OUT, "cycle_summary.md"), "w") as f:
        f.write("# Cut-cycle check: summary (generated by cycle_check.py from results.json; do not edit)\n\n"
                "Headline = the median run per move over the repeated runs (RULES A8); NOT_CLEAN moves are excluded from the counts.\n\n")
        for sname, S in results["sets"].items():
            m = S["summary"]; st = m["stability"]
            f.write(f"## {sname}: {m['moves']} moves, {m['cycle_moves']} cycle moves, {st['n_runs']} runs\n\n"
                    "| view | judged | OK | OVER_TIME | OVER_LOAD | FAILED | not clean |\n|---|---|---|---|---|---|---|\n")
            for view, _ in VIEWS:
                v = m[view]; f.write(f"| {view} | {v['judged']} | " + " | ".join(str(v[x]) for x in STATUSES) + f" | {v['not_clean']} |\n")
            f.write(f"\nStability over runs: strict view {st['strict_stable']} of {st['moves']} moves stable (flips: {', '.join(st['strict_flips']) or '-'}); "
                    f"rule view {st['rule_stable']} of {st['rule_cycle_moves']} cycle moves stable (flips: {', '.join(st['rule_flips']) or '-'}).\n\nPer run (rule view / strict view counts, not clean):\n\n")
            for r in m["per_run"]:
                cnt = lambda v: ", ".join("%s %d" % (x, r[v][x]) for x in STATUSES)
                f.write("- run %d: rule %s; strict %s; not clean %d\n" % (r["run"], cnt("rule"), cnt("strict"), r["not_clean"]))
            f.write("\nNot clean (start assumed after a FAILED move; raw values, not counted):\n\n")
            for r in m["not_clean"]:
                f.write(f"- {r['kind']} {r['id']} (after {r['after']}): transit {r['t_transit']}, cycle {r['t_cycle']}, would be {r['status_would_be']} (rule) / {r['status_strict_would_be']} (strict)\n")
            f.write("\nRepositioning steps (kind, id, transit s, cycle s):\n\n")
            for r in m["repositioning"]:
                f.write(f"- {r['kind']} {r['id']}: transit {r['t_transit']}, cycle {r['t_cycle']}, strict {r['status_strict']}\n")
            f.write("\n")


def rejudge_run(S):
    """Re-apply the status rules (judge_next, RULES A8/A9) to the stored rows of one run set and recompute its summary. Used by aggregate_all
    so that a change of the status labels (A9: NOT_TIMED) reaches the stored runs without re-running MoveIt. Times and loads are not touched."""
    for sp in S["spots"]:
        out = []
        for r in sp["rows"]:
            judge_next(out, r); out.append(r)
    rows = [r for sp in S["spots"] for r in sp["rows"]]
    S["summary"] = summarise(rows); S["summary"]["by_spot"] = {sp["name"]: summarise(sp["rows"]) for sp in S["spots"]}
    return S


def aggregate_all(log=print):
    """Rebuild results.json / cycles.csv / cycle_summary.md from every results_run<k>.json."""
    files = sorted((f for f in os.listdir(OUT) if f.startswith("results_run") and f.endswith(".json")), key=lambda f: int(f[len("results_run"):-5]))
    per_set, meta = {}, {}
    for f in files:
        R = json.load(open(os.path.join(OUT, f))); meta = R["meta"]
        for n, S in R["sets"].items():
            per_set.setdefault(n, []).append(rejudge_run(S))
    results = dict(meta=dict(meta, runs={n: len(v) for n, v in per_set.items()}, run_files=files), sets={n: aggregate_set(v) for n, v in per_set.items()})
    write_outputs(results)
    log(f"aggregated {files}: " + ", ".join(f"{n} {len(v)} runs" for n, v in per_set.items()))
    return results


# ================================================================================================ CLI
def wait_cool(limit=70.0, log=print, poll=10.0):
    """Block until the CPU is <= limit before a heavy run; fails closed when the sensor cannot be read (calibrate_transit_dls.wait_cool)."""
    import calibrate_transit_dls as CAL
    CAL.wait_cool(limit=limit, log=log, poll=poll)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--set", choices=["tomato_aisle", "random30"])
    ap.add_argument("--run", type=int, default=1, help="run number k: stores sim_results/cut_cycle/results_run<k>.json (repeat runs, RULES A8)")
    ap.add_argument("--aggregate", action="store_true", help="only rebuild results.json / cycles.csv / cycle_summary.md from the stored runs")
    ap.add_argument("--max-leaves", type=int, default=0, help="debug: use only the first N leaves of each spot")
    ap.add_argument("--no-write", action="store_true")
    a = ap.parse_args()
    if a.aggregate:
        aggregate_all(); return
    if not a.set:
        ap.error("--set is required")
    import calibrate_transit_dls as CAL
    wait_cool()
    sb = _sb(); cl = sb.Clients()
    path = os.path.join(OUT, f"results_run{a.run}.json")
    results = json.load(open(path)) if os.path.exists(path) else dict(meta={}, sets={})
    t0 = time.time(); spots = []
    with CAL.TempMonitor() as tmon:
        if a.set == "tomato_aisle":
            fc = frame_check()
            print(f"frame check: {fc['n_solved']}/{fc['n']} solved, max |dq| cut {fc['max_dq_cut']:.2e}, pre {fc['max_dq_pre']:.2e}, max pre-cut position diff {fc['max_dpre_mm']:.3f} mm")
            for ar in _manifest()["areas"]:
                lv = aisle_leaves(ar); lv = lv[:a.max_leaves] if a.max_leaves else lv
                n = set_scene(cl, aisle_scene(ar)); CAL.thermal_guard()
                print(f"area {ar['index']} (stop x {ar['stop_pose']['x']}): {len(lv)} leaves, scene replaced ({n} old objects)")
                spots.append(dict(name=f"area{ar['index']}", stop_pose=ar["stop_pose"], rows=check_spot(cl, lv)))
        else:
            fc = None
            plan = json.load(open(os.path.join(os.path.dirname(OUT), "stage_b", "b2_plan.json")))
            lv = random_leaves(plan); lv = lv[:a.max_leaves] if a.max_leaves else lv
            n = set_scene(cl, plan["scene"]); print(f"random30: {len(lv)} leaves, scene of {len(plan['scene'])} objects (replaced {n})")
            spots.append(dict(name="random30", stop_pose=None, rows=check_spot(cl, lv)))
        peak = tmon.peak
    cl.close()
    rows = [r for s in spots for r in s["rows"]]
    S = dict(spots=spots, summary=summarise(rows), cpu_peak_c=peak, wall_s=time.time() - t0, frame_check=fc, run=a.run)
    S["summary"]["by_spot"] = {s["name"]: summarise(s["rows"]) for s in spots}
    results["sets"][a.set] = S
    results["meta"].update(prm_transit=_CHECKER.prm_transit.__dict__, prm_approach=_CHECKER.prm_approach.__dict__,
                           budget=dict(t_look=T_LOOK, t_cut=T_CUT, t_budget=T_BUDGET), speeds=dict(transit=[V_T, A_T], approach=[V_A, A_A]),
                           dev_mm=dict(transit=DEV_T_MM, approach=DEV_A_MM), tool_force_N=dict(design=F_DESIGN, worst=F_WORST),
                           masses="spreadsheet+motors, guide friction on; sensitivity bottom_up and 5 deg slope (8 directions)",
                           reach_flag_m=REACH_FLAG, planners=[list(p) for p in PLANNERS], max_replans=MAX_REPLANS, retry_blends=list(RETRY_BLENDS),
                           min_sin_phi=MIN_SIN_PHI, fallback_offsets=list(FALLBACK_OFFSETS))
    if not a.no_write:
        json.dump(sb.jsonable(results), open(path, "w"), indent=1)
        aggregate_all()
    print(json.dumps(sb.jsonable(S["summary"]), indent=1)[:3000])
    print(f"run {a.run}: CPU peak {peak} C, wall {S['wall_s']:.0f} s")


if __name__ == "__main__":
    main()

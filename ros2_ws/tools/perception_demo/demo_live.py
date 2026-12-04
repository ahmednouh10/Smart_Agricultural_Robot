#!/usr/bin/env python3
"""ONE-LEAF DEMO, live part: the stage-1 perception pipeline drives the real robot in physics from detection to the cut.
Physics = the existing mission simulation (mujoco_ros2_control, approved controller gains, leaf_cut plugin); this client sends joint-trajectory goals and
/cmd_vel like tools/mujoco_mission/mission.py and uses the mission's own cut sequence (Mission.cut_leaf). Every camera frame is rendered (NVIDIA EGL) from the
MEASURED state of the physics, YOLO (CUDA) runs on it, then the unchanged stage-1 code (tools/perception_eval/optionb_a4.py) estimates. The ground truth is never
read by the pipeline; the manifest is read only for (a) the row map the pipeline always had and (b) the leaf body name to measure whether the leaf fell.
Writes EVENTS.json (pipeline events with simulation time); the physics state is recorded by the leaf_cut plugin (LEAF_CUT_RECORD).
  run via tools/perception_demo/run_demo.sh (launches the sim, watchdog) ; python demo_live.py MJCF EVENTS.json [--leaf a2_L1]"""
import json, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.abspath(os.path.join(HERE, "..", ".."))
for p in (os.path.join(WS, "tools", "perception_eval"), os.path.join(WS, "tools", "mujoco_mission"), os.path.join(WS, "src", "greenhouse_perception")):
    sys.path.insert(0, p)
DOMAIN = os.environ.get("ROS_DOMAIN_ID", "82")
import numpy as np

import mission as MS                                                              # noqa: E402  (sets ROS_DOMAIN_ID 67 at import)
os.environ["ROS_DOMAIN_ID"] = DOMAIN
from optionb_a4 import A4Run                                                      # noqa: E402
from greenhouse_perception.mirror import ARM_JOINTS                               # noqa: E402

STOW = MS.STOW
LOOSE = {j: (0.01 if j == 'lift_joint' else 0.03) for j in MS.ARM}          # goal tolerance of positioning moves (view poses, pre-cut): the measured pose is used anyway; the approach + cut keep the mission tolerances


def jf(o):
    if isinstance(o, dict): return {k: jf(v) for k, v in o.items() if not callable(v)}
    if isinstance(o, (list, tuple)): return [jf(v) for v in o]
    if isinstance(o, np.ndarray): return o.tolist()
    if isinstance(o, (np.floating, np.integer, np.bool_)): return o.item()
    if hasattr(o, "cls_name"): return dict(cls=o.cls_name, score=float(o.score), box=[float(v) for v in o.box])
    return o if (o is None or isinstance(o, (str, int, float, bool))) else str(o)


class LiveRun(A4Run):
    def __init__(self, mjcf, out, R, M, side):
        super().__init__(mjcf, out); self.R, self.M, self.side = R, M, side; self.events = []; self.cur_stop = None; self.open_blade_next = False; self.compute_marks = []

    # ------------------------------------------------------------------ events
    def log(self, kind, **kw):
        self.events.append(dict(t=float(self.R.now()), wall=time.time(), kind=kind, **jf(kw)))
        print(f"[{self.R.now():8.2f}] {kind} {json.dumps({k: v for k, v in jf(kw).items() if k in ('what', 'label', 'stop_idx', 'it', 'n', 'status', 'via', 'msg', 'name', 'd')}, default=str)}", flush=True)

    def ev(self, kind, **kw):
        if kind == "detect": self.log("detect", dets=kw["dets"])
        elif kind == "scan_candidates":
            self.log("scan_candidates", cands=[{k: c.get(k) for k in ("centre", "not_healthy", "classes", "scores", "boxes", "coarse_cut", "junction", "petiole_dir", "stem_xy", "stem_r", "reachable")} for c in kw["cands"]])
        elif kind == "nbv_view": self.log("nbv_view", it=kw["it"], stop_idx=kw["stop_idx"], view={k: kw["view"][k] for k in ("pitch_deg", "standoff", "score", "visible", "rigid_gap_mm")})
        elif kind == "nbv_fit":
            e = kw["est"]; self.log("nbv_fit", it=kw["it"], J=e["J"], d=e["d"], stem_xy=e["stem_xy"], stem_r=e["stem_r"], pet_r=e["pet_r"], n=e["n"], length=e["length"], ok=e["ok"])
        elif kind == "cut_choice":
            r = kw["rule"]; self.log("cut_choice", d=r["d"], inliers=r["inliers"], cut=r["cut"], junction=kw["J_avg"], d_avg=kw["d_avg"], C2=kw["C2"], stem_xy=kw["stem"]["xy_at"](kw["C2"][2]), stem_r=kw["stem"]["r"])
        elif kind == "relook_view": self.open_blade_next = True; self.log("relook_view", C2=kw["C2"])

    # ------------------------------------------------------------------ motion (physics)
    def mark(self, what, **kw): self.log("move_start", what=what, **kw)

    def path_ok(self, q0, q1, stop, ignore=None, n=14):
        for u in np.linspace(0, 1, n):
            ok, rg, sg = self.collision_free(np.asarray(q0) + u * (np.asarray(q1) - np.asarray(q0)), stop, ignore)
            if not ok: return False
        return True

    def arm_to(self, q, stop, label, ignore=None, blade=None):
        q0, _ = self.R.q(); q = np.asarray(q, float)
        if np.abs(q - q0).max() < 1e-3: return
        route = [q]
        if not self.path_ok(q0, q, stop, ignore):
            for name, via in (("side-safe", self.M.side_safe(self.side, 0.5 * (q0[0] + q[0]))), ("stow", STOW)):
                if self.path_ok(q0, via, stop, ignore) and self.path_ok(via, q, stop, ignore): route = [via, q]; self.log("route", via=name, label=label); break
            else: self.log("route", via="NONE (path in collision, going direct)", label=label)
        for qq in route:
            self.mark("arm", label=label, q=qq, route=len(route))
            hb = self.R.blade_async(MS.BLADE_OPEN) if (blade == "open" and qq is route[-1]) else None
            r = self.M.move(qq, goal_tol=LOOSE)
            if hb is not None: self.R.blade_wait(hb)
            qn, _ = self.R.q(); self.log("arrived", label=label, code=r["code"], q_goal=qq, q_meas=qn, err_max=float(np.abs(qn - np.asarray(qq)).max()))
            if r["code"] != 0: self.log("warn", msg=f"arm move code {r['code']} {r.get('error')}")

    def drive_any(self, stop):
        """Mission drive law (Mission.drive_to) for forward AND reverse travel along the aisle (the mission only drives forward; the stops of one area are visited
        in both directions here). Reverse: the damping term of the curvature law changes sign (x_dot = v psi with v < 0)."""
        R, D = self.R, MS.CFG["drive"]; xg, yg, yawg = stop["x"], stop["y"], stop["yaw"]; c, s_ = math.cos(yawg), math.sin(yawg)
        b = R.base(); sg = 1.0 if (c * (xg - b["p"][0]) + s_ * (yg - b["p"][1])) >= 0 else -1.0
        v = 0.0; t_prev = R.now(); t0 = t_prev
        while True:
            time.sleep(0.01); b = R.base(); t = R.now(); dt = max(t - t_prev, 1e-4); t_prev = t
            dx, dy = xg - b["p"][0], yg - b["p"][1]; d_along = sg * (c * dx + s_ * dy); e_lat = -(-s_ * dx + c * dy); e_yaw = MS.wrap(b["yaw"] - yawg)
            if d_along <= D["stop_window"]: break
            v = max(min(D["v_max"], math.sqrt(2 * D["a_dec"] * max(d_along - D["stop_window"], 0.0)), v + D["a_acc"] * dt), D["v_min"])
            kappa = float(np.clip(-(D["k_lat"] * e_lat + sg * D["k_yaw"] * e_yaw), -D["kappa_max"], D["kappa_max"]))
            R.v_cmd = (sg * v, sg * v * kappa)
            if t - t0 > D["timeout_s"]: raise RuntimeError("drive timeout")
        R.v_cmd = (0.0, 0.0)

    def goto_stop(self, stop):
        R = self.R; b = R.base()
        if self.cur_stop is not None and math.hypot(b["p"][0] - stop["x"], b["p"][1] - stop["y"]) < 0.01: return
        q0, _ = R.q()
        if np.abs(q0 - STOW).max() > 0.02: self.arm_to(STOW, self.cur_stop or stop, "stow before driving")
        self.mark("drive", to=[stop["x"], stop["y"]]); self.drive_any(dict(x=stop["x"], y=stop["y"], yaw=stop["yaw"])); self.M.hold = self.M.hold_chassis(); self.cur_stop = dict(stop)
        self.log("at_stop", x=float(self.M.hold["p"][0]), y=float(self.M.hold["p"][1]))

    def frame(self, q, stop):
        R = self.R; self.goto_stop(stop)
        self.arm_to(q, stop, "view", ignore=getattr(self, "_ignore", None), blade="open" if self.open_blade_next else None); self.open_blade_next = False
        R.wait(0.4); qm, qb = R.q(); b = R.base()
        self.mir.set_base_pose(float(b["p"][0]), float(b["p"][1]), float(b["yaw"])); self.mir.set_joints(ARM_JOINTS, qm); self.mir.set_joints(["right_blade_joint", "left_blade_joint"], [qb, qb]); self.mir.update()
        rgb, depth = self.mir.render_color(), self.mir.render_depth()
        self.log("capture", q=qm, base=[float(b["p"][0]), float(b["p"][1]), float(b["yaw"])], blade=qb)
        return rgb, depth

    # ------------------------------------------------------------------ the leaf
    def process_leaf(self, area, side, tid, stops):
        E = dict(id=tid, side=side, area=area["index"], steps={}, n_detections=0); nom, _, az = self.nominal(area, side, tid); allc = []; self._clouds = []
        for k, s in enumerate(stops):
            self.log("scan_begin", stop_idx=k)
            for c in self.scan_stop(s["stop"], nom, az, E): c["stop_idx"] = k; allc.append(c)
        E["candidates"] = self.fuse(allc); E["stops"] = [dict(dx=s["dx"], **s["stop"]) for s in stops]
        cands = [c for c in E["candidates"] if c.get("not_healthy") and "coarse_cut" in c and np.linalg.norm(np.array(c["centre"]) - nom) < 0.15]
        self.log("fused", n=len(E["candidates"]), n_diseased=len(cands), nominal=nom)
        if not cands: return E, None
        ce = min(cands, key=lambda c: np.linalg.norm(np.array(c["centre"]) - nom)); self._ignore = (np.array(ce["junction"]) + 0.045 * np.array(ce["petiole_dir"]), 0.12)
        self.log("selected", centre=ce["centre"], classes=ce["classes"], scores=ce["scores"], coarse_cut=ce["coarse_cut"], reachable_from_stops=ce["reachable_from_stops"])
        self.nbv(ce, stops, self._clouds); E["selected"] = ce; return E, ce


def main(mjcf, out, leaf):
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); phys = json.load(open(MS.MANIFEST))
    area = [a for a in man["areas"] if any(t["id"] == leaf for s in ("left", "right") for t in a["sides"][s])][0]; side = "left" if any(t["id"] == leaf for t in area["sides"]["left"]) else "right"
    tg_m = [t for t in area["sides"][side] if t["id"] == leaf][0]; tg_p = [t for a in phys["areas"] for s in ("left", "right") for t in a["sides"][s] if t["id"] == leaf][0]
    assert np.allclose(tg_m["cut_point_world"], tg_p["cut_point_world"], atol=1e-6) and tg_m["petiole_dir_world"] == tg_p["petiole_dir_world"], "mirror world differs from the physics world"
    R = MS.Robot(); R.alive = lambda: None; M = MS.Mission(R, phys); events = []; res = dict(leaf=leaf)
    try:
        R.wait(1.0); q, _ = R.q()
        if np.abs(q - STOW).max() > 1e-3: M.move(STOW)                                       # sim init (mission does the same): arm to the stow pose
        hb = R.blade_async(MS.BLADE_CLOSED); R.blade_wait(hb)
        LR = LiveRun(mjcf, os.path.join(os.path.dirname(out), 'pipeline'), R, M, side); events = LR.events
        LR.log("start", leaf=leaf, side=side, area=area["index"])
        stops = LR.stops_for(area); LR.log("stops", stops=[dict(dx=s["dx"], **s["stop"]) for s in stops])
        def wrap(f, name):                                                                      # log every mission arm motion; positioning moves get the loose goal tolerance
            def g(*a, **k):
                LR.mark(name)
                return f(*a, **k)
            return g
        for name in ("move", "line"): setattr(M, name, wrap(getattr(M, name), name))
        LR.log("step", name="drive_to_stop"); E, ce = LR.process_leaf(area, side, leaf, stops)
        if ce is None or "final_cut" not in ce: res["status"] = "no cut target"; LR.log("result", status=res["status"], note=str(ce and (ce.get("closeup"), ce.get("relook"))))
        else:
            cut = np.array(ce["final_cut"]); LR.log("final_cut", cut=cut, dir=ce["final_dir"], d_chosen=ce["cut_distance"], relook=ce["relook"], closeup=ce["closeup"])
            k = ce["cut_plan"]["stop_idx"]; M.hold = R.base(); b = M.hold
            tg = dict(id=leaf, area=area["index"], leaf_body=tg_p["leaf_body"], cut_point_world=cut.tolist(), wrist_pitch_rad=float(LR.reach.pitch), ik_at_stop=dict(cut=ce["cut_plan"]["q_cut"]))
            plan, err = M.plan_target(tg, None)
            if plan is None: res["status"] = "no IK for the final cut: " + str(err); LR.log("result", status=res["status"])
            else:
                LR.log("step", name="cut"); rec = M.cut_leaf(tg, plan, side, plan["q_cut"][0]); R.wait(3.0)
                z1 = M.leaf_z(tg_p["leaf_body"]); res.update(status="done", cut_record=rec, leaf_z_after_wait=z1)
                LR.log("result", status=rec["result"], z_before=rec.get("z_leaf_before"), z_after=z1, jaws_through=rec.get("t_jaws_through") is not None)
        res["mission_log"] = M.log
    except Exception as e:
        import traceback; traceback.print_exc(); res["status"] = "error: " + repr(e)
        try: R.v_cmd = (0.0, 0.0)
        except Exception: pass
    finally:
        json.dump(dict(events=events, result=jf(res), mission_log=jf(M.log)), open(out, "w"), indent=1)
        R.close()
    print("status:", res.get("status"))


if __name__ == "__main__":
    a = sys.argv[1:]; main(a[0], a[1], a[a.index("--leaf") + 1] if "--leaf" in a else "a2_L1")

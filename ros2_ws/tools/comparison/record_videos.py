#!/usr/bin/env python3
"""Comparison videos: replay each method's saved S1 trajectories (compare.json) in Gazebo (effort mode, physics) and record
two cameras, the joint states and the phase events on sim time. Nothing is re-planned: the videos show exactly the
trajectories that were evaluated. Targets: 4 (pitch), 20 (near full reach), 21 (plant in the way).

  record:  start Gazebo with tools/comparison/video_world.world, then  python3 record_videos.py record <METHOD>
  compose: python3 record_videos.py compose <METHOD>     -> sim_results/comparison/videos/<METHOD>.mp4
  grid:    python3 record_videos.py grid                 -> sim_results/comparison/videos/compare_<target>.mp4"""
import json, math, os, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
for p in (os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS): sys.path.insert(0, p)
import common as C

WS = C.WS; RES = os.path.join(WS, "sim_results", "comparison"); VID = os.path.join(RES, "videos"); RAW = os.path.join(VID, "raw")
CMP = json.load(open(os.path.join(RES, "compare.json")))
TARGETS = [4, 20, 21]
METHODS = ["M1", "M2", "M2c", "M2b.2", "M3", "M3d-cal"]
NAME = {"M1": "M1 Analytical", "M2": "M2 MoveIt default", "M2c": "M2c MoveIt best configuration", "M2b.2": "M2b.2 MoveIt + exact IK plugin",
        "M3": "M3 Hybrid", "M3d-cal": "M3d-cal Hybrid + calibrated DLS"}
import yaml
JL = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
VL = np.array([JL[j]["max_velocity"] for j in C.ARM]); AL = np.array([JL[j]["max_acceleration"] for j in C.ARM])


_CAL = json.load(open(os.path.join(RES, "dls_calibration.json")))["selected"]["prm"]
DESC = {"M1": "Closed-form IK and its own trajectories (joint trapezoid, exact straight line). No collision checking, no joint-limit check on the line.",
        "M2": "MoveIt as delivered: KDL numerical IK (position only on a 4-DOF arm), OMPL + CHOMP for the move, Pilz LIN for the approach.",
        "M2c": "MoveIt tuned: pick_ik with the exact orientation (heading search), leaf contact allowed in the collision matrix, Pilz LIN approach.",
        "M2b.2": "MoveIt with our exact analytic IK as a plugin: same planners, pose goals solved exactly.",
        "M3": "Hybrid: analytic IK gives exact joint goals, OMPL + CHOMP plan the move, Pilz LIN with KDL pitch-lock does the 30 mm line.",
        "M3d-cal": f"Hybrid with a damped-least-squares approach; damping calibrated on 300 approaches (ε {_CAL['eps']}, λmax {_CAL['lmax']}, K {_CAL['K']:.0f})."}
WATCH = {"M1": "target 20 (acceleration above the limit) and target 21 (the arm passes through a plant).",
         "M2": "the tool angle at target 4 (wrong cutting pitch) and the refused approaches.",
         "M2c": "correct pitch, but the approach near full reach is refused; planning takes seconds.",
         "M2b.2": "correct pitch, safe paths; the near-full-reach approach is still refused.",
         "M3": "exact pitch and straight line; target 20's approach refused, target 21 skipped safely.",
         "M3d-cal": "target 20 is now cut, within the joint limits; target 21 still skipped safely."}


def outcome(m, k):
    """What the method planned for target k (from compare.json)."""
    r = CMP[m]["S1"][k]; mv, ap = r["move"], r.get("approach", {})
    o = dict(comp=r["comp_time"], move=bool(mv.get("found")), move_cf=bool(mv.get("collision_free", False)),
             appr=bool(mv.get("found")) and bool(ap.get("found")))
    if o["move"]: o["acc_move"] = float((np.abs(np.array(mv["traj"]["A"])) / AL).max())
    if o["appr"]:
        o["acc_appr"] = float((np.abs(np.array(ap["traj"]["A"])) / AL).max()); o["pitch_err"] = ap["end_pitch_err_deg"]; o["dev"] = ap["line_dev_mm"]
    return o


# =========================================================================================== record
def record(meth):
    import rclpy
    import live_demo_b as LB
    from sensor_msgs.msg import Image, JointState
    from rosgraph_msgs.msg import Clock
    from gazebo_msgs.srv import SetEntityState, SpawnEntity
    import cv2
    out = os.path.join(RAW, meth); os.makedirs(os.path.join(out, "overview"), exist_ok=True); os.makedirs(os.path.join(out, "closeup"), exist_ok=True)

    class Rec(LB.DemoB):
        def __init__(self):
            super().__init__("CHOMP"); self.B = {"scene": CMP["scene"]}
            self.clock = 0.0; self.js = []; self.ev = []; self.frames = {"overview": [], "closeup": []}; self.rec_on = False
            from rclpy.qos import qos_profile_sensor_data                 # /clock is published best-effort
            self.create_subscription(Clock, "/clock", lambda m: setattr(self, "clock", m.clock.sec + 1e-9 * m.clock.nanosec), qos_profile_sensor_data)
            self.create_subscription(JointState, "/joint_states", self.on_js2, 100)
            for cam in ("overview", "closeup"):
                self.create_subscription(Image, f"/vid_{cam}/cam/image_raw", lambda m, c=cam: self.on_img(c, m), 5)
            self.ses = self.create_client(SetEntityState, "/gazebo/set_entity_state")

        def on_js2(self, m):
            if not self.rec_on: return
            ix = [m.name.index(j) for j in C.ARM]; t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            self.js.append([t] + [m.position[i] for i in ix] + [m.velocity[i] for i in ix] + [m.effort[i] if m.effort else 0.0 for i in ix])

        def on_img(self, cam, m):
            if not self.rec_on: return
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
            fn = os.path.join(out, cam, f"{len(self.frames[cam]):05d}.jpg"); cv2.imwrite(fn, cv2.cvtColor(a, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
            self.frames[cam].append((t, fn))

        def event(self, label, **kw):
            self.ev.append(dict(t=self.clock, label=label, **kw)); print(f"[{self.clock:7.2f}] {label}", flush=True)

        def place(self, name, p, look):
            d = np.array(look) - np.array(p); yaw = math.atan2(d[1], d[0]); pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))
            cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
            q = SetEntityState.Request(); q.state.name = name; q.state.reference_frame = "world"
            q.state.pose.position.x, q.state.pose.position.y, q.state.pose.position.z = [float(v) for v in p]
            q.state.pose.orientation.w, q.state.pose.orientation.x = cy * cp, -sy * sp
            q.state.pose.orientation.y, q.state.pose.orientation.z = cy * sp, sy * cp
            self.wait(self.ses.call_async(q), 5)

        def markers(self, k, pb, Rb):
            """Required approach line (red, the 30 mm line extended 2 cm each side) and the cut point (yellow)."""
            t = CMP["targets"][k]; p0, c0 = np.array(t["pre"]), np.array(t["cut"]); u = (c0 - p0) / np.linalg.norm(c0 - p0)
            a, b = p0 - 0.02 * u, c0 + 0.02 * u; mid = pb + Rb @ ((a + b) / 2); L = float(np.linalg.norm(b - a)); uw = Rb @ u
            # cylinder z axis -> uw
            ax = np.cross([0, 0, 1], uw); s = np.linalg.norm(ax); ang = math.atan2(s, uw[2]); ax = ax / s if s > 1e-9 else np.array([1, 0, 0])
            for name, geo, col, pos, quat in (
                    (f"mk_line_{k}", f"<cylinder><radius>0.0018</radius><length>{L}</length></cylinder>", "0.9 0.1 0.1 1", mid,
                     (math.cos(ang / 2), *(ax * math.sin(ang / 2)))),
                    (f"mk_cut_{k}", "<sphere><radius>0.006</radius></sphere>", "1 0.85 0 1", pb + Rb @ c0, (1, 0, 0, 0))):
                rq = SpawnEntity.Request(); rq.name = name
                rq.xml = (f"<?xml version='1.0'?><sdf version='1.6'><model name='{name}'><static>true</static><link name='l'><visual name='v'>"
                          f"<geometry>{geo}</geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse><emissive>{col}</emissive></material>"
                          f"</visual></link></model></sdf>")
                rq.initial_pose.position.x, rq.initial_pose.position.y, rq.initial_pose.position.z = [float(v) for v in pos]
                rq.initial_pose.orientation.w, rq.initial_pose.orientation.x, rq.initial_pose.orientation.y, rq.initial_pose.orientation.z = [float(v) for v in quat]
                self.wait(self.spawn.call_async(rq), 10)

        def mission(self):
            self.ac.wait_for_server(); self.gs.wait_for_service(timeout_sec=10); self.grip.wait_for_server(timeout_sec=10)
            self.ses.wait_for_service(timeout_sec=10)
            self.show_scene(); pb, Rb = self.pose("greenhouse_robot::base_footprint")
            for k in TARGETS: self.markers(k, pb, Rb)
            self.place("vid_overview", pb + Rb @ np.array([1.45, 0.0, 1.2]), pb + Rb @ np.array([0.25, 0.0, 0.6]))
            self.go(C.HOME); self.shear(0.1745); time.sleep(1.0)
            self.rec_on = True; time.sleep(1.0); self.event("start")
            for k in TARGETS:
                t = CMP["targets"][k]; o = outcome(meth, k); r = CMP[meth]["S1"][k]
                p0, c0 = np.array(t["pre"]), np.array(t["cut"]); u = (c0 - p0) / np.linalg.norm(c0 - p0); mid = (p0 + c0) / 2
                n = np.array([-u[1], u[0], 0.0]); n = n / np.linalg.norm(n); n = n if n[0] > 0 else -n      # beside the line, toward +x
                self.place("vid_closeup", pb + Rb @ (mid + 0.34 * n + np.array([0, 0, 0.13])), pb + Rb @ mid)
                self.event("home", target=k); self.go(C.HOME); time.sleep(0.8)
                self.event("plan", target=k, **o); time.sleep(1.5)
                if not o["move"]:
                    self.event("no_move", target=k); time.sleep(2.5); continue
                self.event("move", target=k, T=r["move"]["traj"]["T"][-1]); self.run_traj(r["move"]["traj"]); time.sleep(0.8)
                if not o["appr"]:
                    self.event("no_appr", target=k); time.sleep(2.5); continue
                self.event("approach", target=k, T=r["approach"]["traj"]["T"][-1]); self.run_traj(r["approach"]["traj"], cut=True); time.sleep(0.6)
                self.event("cut", target=k); self.shear(0.0); time.sleep(0.8); self.shear(0.1745); time.sleep(0.8)
                self.event("done", target=k)
            self.event("end"); time.sleep(0.5); self.rec_on = False
            json.dump(dict(method=meth, events=self.ev, frames={c: self.frames[c] for c in self.frames}, base=[pb.tolist(), Rb.tolist()]),
                      open(os.path.join(out, "meta.json"), "w"))
            np.save(os.path.join(out, "js.npy"), np.array(self.js))
            print("RECORDED", meth, {c: len(v) for c, v in self.frames.items()}, len(self.js), flush=True)

    rclpy.init(); n = Rec(); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    while n.q is None: time.sleep(0.1)
    n.mission(); os._exit(0)


# =========================================================================================== compose
RATE = {"home": 3.0, "plan": 1.0, "move": 1.0, "approach": 0.35, "cut": 1.0, "no_move": 1.0, "no_appr": 1.0, "done": 1.0, "start": 1.0}
PHASE_TXT = {"home": "returning home", "plan": "planning", "move": "moving to the pre-cut pose", "approach": "straight 30 mm approach (slow motion)",
             "cut": "cutting", "no_move": "NO PATH: target skipped", "no_appr": "APPROACH REFUSED", "done": "done", "start": ""}


def plan_text(m, k, o):
    if not o["move"]: return f"No collision-free path to the pre-cut pose: target skipped (safe failure). Planning {o['comp']:.2f} s."
    s = []
    if not o["move_cf"]: s.append("path passes THROUGH a plant (no collision checking)")
    if not o["appr"]: s.append({"M2": "straight approach refused: Pilz LIN cannot follow the pose goal's orientation on a 4-DOF arm",
                                "M2c": "straight approach refused: Pilz LIN's interpolated orientations are not exactly reachable"}.get(
                                    m, "straight approach refused: near full reach it needs more joint acceleration than allowed"))
    else:
        s.append(f"pitch error {o['pitch_err']:.2f}°" + ("  (> 1°: wrong cutting angle)" if o["pitch_err"] > 1 else ""))
        s.append(f"approach peak acceleration {o['acc_appr']:.2f}× limit" + ("  (EXCEEDS the joint limit)" if o["acc_appr"] > 1.01 else ""))
    return "; ".join(s) + f".  Planning time {o['comp'] * 1000:.0f} ms." if o["comp"] < 0.1 else "; ".join(s) + f".  Planning time {o['comp']:.2f} s."


def timeline(ev):
    """Video time -> sim time with per-phase playback rates."""
    segs = []
    for a, b in zip(ev[:-1], ev[1:]):
        segs.append((a["t"], b["t"], RATE.get(a["label"], 1.0), a))
    return segs


def load(meth):
    d = os.path.join(RAW, meth); M = json.load(open(os.path.join(d, "meta.json"))); js = np.load(os.path.join(d, "js.npy"))
    return M, js


def series(meth, M, js):
    """Measured signals on sim time: deviation from the approach line [mm] during approaches, pitch error [deg] after planning,
    planned acceleration ratio laid on the execution time."""
    t = js[:, 0]; Q = js[:, 1:5]; ev = M["events"]
    dev = np.full(len(t), np.nan); perr = np.full(len(t), np.nan); acc = np.full(len(t), np.nan)
    for a, b in zip(ev[:-1], ev[1:]):
        k = a.get("target");
        if k is None: continue
        tg = CMP["targets"][k]; m = (t >= a["t"]) & (t < b["t"])
        if a["label"] in ("move", "approach", "cut", "no_appr", "done"): perr[m] = np.degrees(Q[m, 3] - tg["pitch"])
        if a["label"] in ("approach", "cut"):
            p0, c0 = np.array(tg["pre"]), np.array(tg["cut"]); u = (c0 - p0) / np.linalg.norm(c0 - p0)
            for i in np.where(m)[0]:
                x = C.tcp_bf(Q[i])[0] - p0; dev[i] = 1e3 * np.linalg.norm(x - (x @ u) * u)
        if a["label"] in ("move", "approach"):
            tr = CMP[meth]["S1"][k]["move" if a["label"] == "move" else "approach"]["traj"]
            T = np.array(tr["T"]); R = (np.abs(np.array(tr["A"])) / AL).max(axis=1)
            mm = m & (t <= a["t"] + T[-1]); acc[mm] = np.interp(t[mm] - a["t"], T, R)
    return t, dev, perr, acc


def compose(meth):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    M, js = load(meth); ev = M["events"]; t, dev, perr, acc = series(meth, M, js)
    fr = {c: (np.array([f[0] for f in M["frames"][c]]), [f[1] for f in M["frames"][c]]) for c in ("overview", "closeup")}
    fig = plt.figure(figsize=(12.8, 7.2), facecolor="white")
    ax_o = fig.add_axes((0.005, 0.33, 0.45, 0.56)); ax_c = fig.add_axes((0.005, 0.005, 0.29, 0.315))
    for a in (ax_o, ax_c): a.axis("off")
    ax_c.text(0.02, 0.97, "close-up: red = required straight line, yellow = cut point", transform=ax_c.transAxes, fontsize=8, va="top",
              color="white", bbox=dict(boxstyle="round", fc="black", ec="none", alpha=0.55))
    ax_o.text(0.01, 0.98, "overview from the aisle", transform=ax_o.transAxes, fontsize=8, va="top", color="white",
              bbox=dict(boxstyle="round", fc="black", ec="none", alpha=0.55))
    P = [fig.add_axes((0.53, 0.67 - 0.205 * i, 0.455, 0.17)) for i in range(3)]
    t0, t1 = ev[0]["t"], ev[-1]["t"]
    specs = [(acc, "planned peak joint\nacceleration / limit", (0, max(1.6, np.nanmax(acc) * 1.1 if np.isfinite(acc).any() else 1.6)), 1.0, "#2B6CB0"),
             (dev, "TCP deviation from the\nstraight line [mm]", (0, max(5.0, np.nanmax(dev) * 1.1 if np.isfinite(dev).any() else 5)), 1.0, "#2E7D4F"),
             (perr, "tool pitch − required\ncutting pitch [°]", None, 1.0, "#D08A0B")]
    lines = []
    for a, (y, lab, yl, lim, col) in zip(P, specs):
        a.set_xlim(0, t1 - t0); a.set_ylabel(lab, fontsize=8.5); a.tick_params(labelsize=8); a.grid(alpha=0.3)
        if yl: a.set_ylim(*yl)
        else:
            mx = np.nanmax(np.abs(perr)) if np.isfinite(perr).any() else 1; a.set_ylim(-max(3, mx * 1.1), max(3, mx * 1.1))
        a.axhline(lim, color="#C2413B", ls="--", lw=1);
        if a is P[2]: a.axhline(-lim, color="#C2413B", ls="--", lw=1)
        a.text(1.0, lim, " limit" if a is P[0] else " 1 mm rule" if a is P[1] else " ±1° rule", color="#C2413B", fontsize=7.5, va="bottom", ha="right",
               transform=a.get_yaxis_transform())
        for e in ev:
            if e["label"] in ("move", "approach", "no_move", "no_appr"):
                a.axvline(e["t"] - t0, color="0.75", lw=0.6)
        lines.append(a.plot([], [], color=col, lw=1.6)[0])
    P[2].set_xlabel("sim time [s]", fontsize=8.5)
    cur = [a.axvline(0, color="k", lw=0.8) for a in P]
    title = fig.text(0.01, 0.955, NAME[meth], fontsize=17, weight="bold", color="#17402F")
    phase = fig.text(0.01, 0.905, "", fontsize=12, color="#17402F")
    note = fig.text(0.305, 0.16, "", fontsize=10, va="center", wrap=True, color="#1B2A22")
    note._get_wrap_line_width = lambda: 0.17 * fig.get_figwidth() * fig.dpi
    io = ax_o.imshow(plt.imread(fr["overview"][1][0])); ic = ax_c.imshow(plt.imread(fr["closeup"][1][0]))
    segs = timeline(ev); fps = 20; os.makedirs(VID, exist_ok=True)
    meas = {}
    for k in TARGETS:                                          # measured in Gazebo: max deviation during the approach, pitch at the cut
        a = next((e for e in ev if e.get("target") == k and e["label"] == "approach"), None)
        b = next((e for e in ev if e.get("target") == k and e["label"] == "cut"), None)
        if a and b:
            mm = (t >= a["t"]) & (t <= b["t"]); meas[k] = (float(np.nanmax(dev[mm])), float(perr[mm][-1]))
    card = fig.text(0.5, 0.5, "", fontsize=14, ha="center", va="center", wrap=True, color="#1B2A22", zorder=10,
                    bbox=dict(boxstyle="round,pad=1.0", fc="white", ec="#17402F", lw=2, alpha=0.96))
    card._get_wrap_line_width = lambda: 0.62 * fig.get_figwidth() * fig.dpi
    summary = []
    for k in TARGETS:
        o = outcome(meth, k); lab = ["normal", "near full reach", "plant in the way"][TARGETS.index(k)]
        if not o["move"]: r = "no path found, skipped (safe)"
        elif not o["appr"]: r = ("approach refused (Pilz LIN orientation)" if meth in ("M2", "M2c") else "approach refused (joint limits near full reach)") + ("" if o["move_cf"] else "; path through a plant")
        else:
            r = (("PATH THROUGH A PLANT; " if not o["move_cf"] else "") + f"cut; pitch error {o['pitch_err']:.1f}°, approach acceleration "
                 f"{o['acc_appr']:.2f}× limit" + (f"; Gazebo: max {meas[k][0]:.1f} mm off the line" if k in meas else ""))
        summary.append(f"Target {k} ({lab}): {r}")
    out = os.path.join(VID, f"{meth}.mp4"); w = FFMpegWriter(fps=fps, bitrate=2500, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    last = {"overview": -1, "closeup": -1}
    with w.saving(fig, out, dpi=100):
        card.set_text(f"{NAME[meth]}\n\n{DESC[meth]}\n\nWatch: {WATCH[meth]}")
        for _ in range(int(4.0 * fps)): w.grab_frame()
        card.set_text("")
        for a, b, rate, e in segs:
            n = max(1, int(round((b - a) / rate * fps)))
            k = e.get("target")
            for j in range(n):
                ts = a + (b - a) * j / n
                for cam, im in (("overview", io), ("closeup", ic)):
                    i = int(np.clip(np.searchsorted(fr[cam][0], ts) - 1, 0, len(fr[cam][1]) - 1))
                    if i != last[cam]: im.set_data(plt.imread(fr[cam][1][i])); last[cam] = i
                m = t <= ts
                for L, (y, *_r) in zip(lines, specs): L.set_data(t[m] - t0, y[m])
                for c in cur: c.set_xdata([ts - t0, ts - t0])
                lab = e["label"]; ph = PHASE_TXT.get(lab, lab)
                if k is not None:
                    phase.set_text(f"target {k} ({['', 'normal target', 'near full reach', 'plant in the way'][TARGETS.index(k) + 1]}): {ph}"
                                   + (f"   ×{rate:.0f} speed" if rate > 1 else "   slow motion" if rate < 1 else ""))
                    phase.set_color("#C2413B" if lab in ("no_move", "no_appr") else "#17402F")
                    o = outcome(meth, k); note.set_text(plan_text(meth, k, o) if lab not in ("home",) else "")
                if k is not None and lab in ("done", "cut") and k in meas:
                    note.set_text(plan_text(meth, k, outcome(meth, k)) + f"  Measured in Gazebo: max {meas[k][0]:.1f} mm off the line, "
                                  f"pitch error {meas[k][1]:+.1f}°.")
                w.grab_frame()
        card.set_text(f"{NAME[meth]}: summary\n\n" + "\n".join(summary)); card.set_fontsize(12.5)
        for _ in range(int(6.0 * fps)): w.grab_frame()
    plt.close(fig); print("wrote", out)


# =========================================================================================== grid comparison
def grid(k):
    """All methods' close-up views for target k side by side, aligned at the start of the move (each panel labelled)."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    data = {}
    for m in METHODS:
        M, js = load(m); ev = M["events"]
        i0 = next(i for i, e in enumerate(ev) if e.get("target") == k and e["label"] == "plan")
        seg = [e for e in ev[i0:] if e.get("target") == k or e["label"] == "end"]
        nxt = next((e for e in ev[i0 + 1:] if e.get("target") != k), ev[-1])
        data[m] = dict(ev=[e for e in seg if e["t"] <= nxt["t"]] + [dict(t=nxt["t"], label="end")],
                       fr=(np.array([f[0] for f in M["frames"]["closeup"]]), [f[1] for f in M["frames"]["closeup"]]))
    # common phase clock: plan, move, approach, cut (each method's own durations, padded to the longest)
    order = ["plan", "move", "approach", "cut", "done"]
    def dur(m, lab):
        ev = data[m]["ev"]; i = next((i for i, e in enumerate(ev) if e["label"] == lab), None)
        return (ev[i + 1]["t"] - ev[i]["t"]) if i is not None and i + 1 < len(ev) else 0.0
    D = {lab: max(dur(m, lab) for m in METHODS) for lab in order}
    fig = plt.figure(figsize=(12.8, 7.2), facecolor="white"); axs = [fig.add_axes((0.005 + 0.333 * (j % 3), 0.47 - 0.445 * (j // 3), 0.325, 0.40)) for j in range(6)]
    head = fig.text(0.01, 0.955, "", fontsize=15, weight="bold", color="#17402F")
    sub = fig.text(0.01, 0.915, "", fontsize=11, color="#17402F")
    ims, labs = {}, {}
    for a, m in zip(axs, METHODS):
        a.axis("off"); ims[m] = a.imshow(plt.imread(data[m]["fr"][1][0]))
        o = outcome(m, k); a.set_title(NAME[m], fontsize=10.5, weight="bold", pad=3)
        labs[m] = a.text(0.02, 0.03, "", transform=a.transAxes, fontsize=9, color="white", va="bottom",
                         bbox=dict(boxstyle="round", fc="#17402F", ec="none", alpha=0.85))
    desc = {4: "normal target: watch the tool angle at the cut", 20: "near full reach: watch who refuses the straight approach",
            21: "plant in the way: watch who drives through the stem"}[k]
    head.set_text(f"All methods, target {k}"); sub.set_text(desc + "  (approach in slow motion)")
    fps = 20; out = os.path.join(VID, f"compare_target{k}.mp4"); w = FFMpegWriter(fps=fps, bitrate=3000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    rate = {"plan": 1.0, "move": 1.0, "approach": 0.35, "cut": 1.0, "done": 1.0}
    with w.saving(fig, out, dpi=100):
        for lab in order:
            n = max(1, int(round(D[lab] / rate[lab] * fps)))
            for j in range(n):
                f = j / n
                for m in METHODS:
                    ev = data[m]["ev"]; i = next((i for i, e in enumerate(ev) if e["label"] == lab), None); o = outcome(m, k)
                    if i is None:                       # this method never reached the phase: hold its last frame
                        last = next((e for e in reversed(ev) if e["label"] in ("no_move", "no_appr")), ev[-2])
                        ts = last["t"] + 1.0; txt = "NO PATH: skipped" if not o["move"] else "APPROACH REFUSED" if not o["appr"] else ""
                    else:
                        ts = ev[i]["t"] + min(f * D[lab], dur(m, lab)); txt = ""
                    fr = data[m]["fr"]; ii = int(np.clip(np.searchsorted(fr[0], ts) - 1, 0, len(fr[1]) - 1)); ims[m].set_data(plt.imread(fr[1][ii]))
                    if o["appr"] and lab in ("cut", "done"):
                        txt = f"pitch error {o['pitch_err']:.1f}°, peak acc. {o['acc_appr']:.2f}× limit"
                    if o["move"] and not o["move_cf"]: txt = "path through a plant! " + txt
                    labs[m].set_text(txt or {"plan": "planning", "move": "moving", "approach": "approach", "cut": "cut", "done": ""}[lab])
                    labs[m].set_bbox(dict(boxstyle="round", fc="#C2413B" if ("NO" in txt or "REFUSED" in txt or "plant" in txt or "EXC" in txt
                                                                            or (o["appr"] and (o["pitch_err"] > 1 or o["acc_appr"] > 1.01) and lab in ("cut", "done")))
                                          else "#17402F", ec="none", alpha=0.85))
                w.grab_frame()
    plt.close(fig); print("wrote", out)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "record": record(sys.argv[2])
    elif cmd == "compose": compose(sys.argv[2])
    elif cmd == "grid": [grid(k) for k in TARGETS]

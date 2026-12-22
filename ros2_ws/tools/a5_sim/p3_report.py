#!/usr/bin/env python3
"""A5 Phase 3 report generator (RULES A5-P3 + amendment 4): verdicts P3-a a1-a3, P3-c c1 and c2 and the run validity, from one run dir.

  python3 tools/a5_sim/p3_report.py <run_dir>                    # writes sim_results/a5/p3/<run>/results.json + SUMMARY.md
  python3 tools/a5_sim/p3_report.py <run_dir> --out <dir>
Positive controls and unit tests: tools/a5_sim/test_p3_report.py.

Evidence (amendment 4): launch.log, bt_tree.xml, bt_events.jsonl, events.jsonl, leaf_cut.events.jsonl, STOPPED, model/robot_mission.aisle.json.
A check whose evidence is missing is NOT EVALUATED (never a pass). No number in SUMMARY.md is typed by hand.

Chart conformance (A5-CV2, amendment 2): tree nodes are mapped to the legacy chart states of mission.py ALLOWED with the table of
docs/rnd/2026-12-05/drafts/bt/migration_map.md section 2 (CHART_MAP below; the chart_map.yaml of BT_DESIGN was deferred to Phase 3)."""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import statistics
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))                       # ros2_ws
RULES = "ros2_ws/sim_results/a5/RULES.md (A5-P3, amendments 1-5, A5-T1, A5-CV2, A5-P2)"

# ----------------------------------------------------------------------------------------------------------- rules (numbers from RULES)
A1_LIMIT_S = 60.0                       # A5-P3 a1
C1_MIN_RATE = 0.90                      # A5-P3 c1 (= C2 of mujoco_integrated): cut / attempted
B8_MIN_STEM_M = 0.026                   # A5-P3 c1: no cut point closer than 26 mm to the stem
T_LEAF_GATE_S, T_LEAF_MAX_S, T_MOTOR_GATE_S = 10.0, 15.0, 4.0   # A5-T / A5-T1; 10 s and 15 s only with --old-time-rule (dropped by the student 2026-12-22)
T_CUT_MEDIAN_S, T_CUT_MAX_S = 30.0, 60.0                        # K7, a5_camera/RULES.md amendment 5
BAND_CHANGE_M = 0.05                    # A5-T1: band change = lift difference MORE than 5 cm
RTF_MIN = 0.9                           # A5-P3 validity
PARK_MM, PARK_DEG = 5.0, 0.5            # old C1 check 3 (analyze.py), unchanged by A5-CV2
STOW = (0.0, 1.4, -2.4, 0.0)            # mission.py STOW (SRDF stow)
TOL_STOW = (0.002, math.radians(1), math.radians(1), math.radians(1))   # analyze.py TOL_STOW
JAWS_OK = ("reached", "stalled")

# ----------------------------------------------------------------------------------------------------------- chart (mission.py ALLOWED)
ALLOWED = {
    None: {"OperatorAlign"},
    "OperatorAlign": {"StartRow"}, "StartRow": {"Preflight"}, "Preflight": {"HomeArm", "SafeStop"},
    "HomeArm": {"HoldChassis"},
    "HoldChassis": {"OrientArmToRow"},
    "OrientArmToRow": {"MoveToLevel"}, "MoveToLevel": {"SettlePose"},
    "SettlePose": {"InspectWindow"},
    "InspectWindow": {"MoveToPreCut", "TargetedSpray", "LogWindowResult", "Blacklist"},
    "MoveToPreCut": {"RefineTargetAtStandoff", "Blacklist"},
    "RefineTargetAtStandoff": {"CartesianApproach", "Blacklist"},
    "CartesianApproach": {"ActuateShear", "Blacklist"},
    "ActuateShear": {"RetractToSafe", "Blacklist"},
    "RetractToSafe": {"InspectWindow"}, "Blacklist": {"InspectWindow"},
    "TargetedSpray": {"LogWindowResult"},
    "LogWindowResult": {"StepUp", "SideDone"},
    "StepUp": {"SettlePose"},
    "SideDone": {"OrientArmToRow", "StowArm"},
    "StowArm": {"RowEndReached"},
    "RowEndReached": {"DriveSegment", "ReportRow"},
    "DriveSegment": {"HoldChassis"},
    "ReportRow": {"Idle"}, "SafeStop": {"Idle"}, "Idle": set(),
}
CV2_EDGES = {("Blacklist", "TargetedSpray"), ("Blacklist", "LogWindowResult"),          # A5-CV2 group 1
             ("SideDone", "MoveToPreCut"), ("SideDone", "StowArm"), ("RetractToSafe", "StowArm"), ("RetractToSafe", "MoveToPreCut"),  # 2
             ("SafeStop", "OperatorAlign")}                                            # group 3


def allowed_v2():
    """ALLOWED + A5-CV2 edges, with StepDown in the place of StepUp (amendment 2: same edges, renamed)."""
    a = {k: set(v) for k, v in ALLOWED.items()}
    for s, t in CV2_EDGES:
        a.setdefault(s, set()).add(t)
    a["StepDown"] = set(a.pop("StepUp"))
    for k in a:
        if "StepUp" in a[k]:
            a[k].discard("StepUp")
            a[k].add("StepDown")
    return a


# node id -> chart state (migration_map.md section 2). Nodes not listed are transparent (no chart state).
CHART_MAP = {"HomeArmIfNeeded": "HomeArm", "HoldChassis": "HoldChassis", "OrientArmToRow": "OrientArmToRow", "MoveToLevel": "MoveToLevel",
             "SettlePose": "SettlePose", "InspectWindow": "InspectWindow", "MoveToPreCut": "MoveToPreCut",
             "RefineTargetAtStandoff": "RefineTargetAtStandoff", "CartesianApproach": "CartesianApproach", "ActuateShear": "ActuateShear",
             "LinearRetract": "RetractToSafe", "RetractToSafe": "RetractToSafe", "RecoverRetract": "Blacklist", "BlacklistTarget": "Blacklist",
             "SelectPesticide": "TargetedSpray", "AimSprayer": "TargetedSpray", "Spray": "TargetedSpray", "LogWindowResult": "LogWindowResult",
             "StepUp": "StepDown", "StepDown": "StepDown", "StowArm": "StowArm", "RowEndReached": "RowEndReached", "DriveSegment": "DriveSegment"}


# ----------------------------------------------------------------------------------------------------------- loading
def read_jsonl(path):
    out = []
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass                                              # a torn last line of a killed run
    return out


def load_run(run_dir):
    ev = read_jsonl(os.path.join(run_dir, "events.jsonl")) or []
    by = {}
    for e in ev:
        by.setdefault(e.get("src"), []).append(e)
    tree = {}
    p = os.path.join(run_dir, "bt_tree.xml")
    if os.path.isfile(p):
        for el in ET.parse(p).getroot().iter():
            if "_uid" in el.attrib:
                tree[int(el.attrib["_uid"])] = dict(tag=el.tag, **{k: v for k, v in el.attrib.items() if k != "_uid"})
    log = open(os.path.join(run_dir, "launch.log"), errors="replace").read() if os.path.isfile(os.path.join(run_dir, "launch.log")) else None
    stopped = open(os.path.join(run_dir, "STOPPED")).read().strip() if os.path.isfile(os.path.join(run_dir, "STOPPED")) else ""
    man_p = os.path.join(run_dir, "model", "robot_mission.aisle.json")
    man = json.load(open(man_p)) if os.path.isfile(man_p) else None
    return dict(run_dir=run_dir, name=os.path.basename(os.path.normpath(run_dir)), by=by, tree=tree,
                bt=read_jsonl(os.path.join(run_dir, "bt_events.jsonl")), cuts=read_jsonl(os.path.join(run_dir, "leaf_cut.events.jsonl")),
                log=log, stopped=stopped, manifest=man)


def bt_events(R, name):
    return [e for e in R["by"].get("bt", []) if e.get("event") == name]


def parse_meta(R):
    m = R["by"].get("meta", [])
    kv = dict(x.split("=", 1) for x in (m[0]["meta"].split() if m else []) if "=" in x)
    return kv


def nearest(rows, t, key="t_sim"):
    """Row with the largest time <= t (else the first row); rows sorted by time."""
    best = None
    for r in rows:
        if r[key] <= t:
            best = r
        else:
            break
    return best if best is not None else (rows[0] if rows else None)


def ne(why):
    return dict(verdict="NOT EVALUATED", why=why)


def verdict(ok):
    return "PASS" if ok else "FAIL"


# ----------------------------------------------------------------------------------------------------------- validity
def check_validity(R):
    meta = parse_meta(R)
    diag = [k for k, bad in (("safety_bypass", "true"), ("align_verify", "false")) if meta.get(k) == bad]
    clk = R["by"].get("clock", [])
    rtf = None
    if len(clk) >= 2:
        dw = clk[-1]["t_wall"] - clk[0]["t_wall"]
        rtf = (clk[-1]["clock"] - clk[0]["clock"]) / dw if dw > 0 else None
    areas = []
    holds = bt_events(R, "HoldSettled")
    ends = bt_events(R, "drive_start")
    for i, h in enumerate(holds):
        t1 = ends[i]["t_wall"] if i < len(ends) else (clk[-1]["t_wall"] if clk else h["t_wall"])
        seg = [c for c in clk if h["t_wall"] <= c["t_wall"] <= t1]
        a = None
        if len(seg) >= 2 and seg[-1]["t_wall"] > seg[0]["t_wall"]:
            a = (seg[-1]["clock"] - seg[0]["clock"]) / (seg[-1]["t_wall"] - seg[0]["t_wall"])
        areas.append(dict(area=i + 1, rtf=None if a is None else round(a, 3)))
    thermal_stop = R["stopped"].startswith("thermal_stop")
    died = None
    if R["log"] is not None:
        cut = len(R["log"])
        for marker in ("user interrupted", "SIGINT", "signal_handler"):
            i = R["log"].find(marker)
            if i >= 0:
                cut = min(cut, i)
        died = re.findall(r"\[ERROR\] \[([^\]]+)\]: process has died", R["log"][:cut])
    ok = rtf is not None and rtf >= RTF_MIN and not thermal_stop and died == [] and not diag
    return dict(meta=meta, diagnostic_flags=diag, rtf_run=None if rtf is None else round(rtf, 3), rtf_per_area=areas,
                stopped=R["stopped"], thermal_stop=thermal_stop, processes_died=died,
                valid=bool(ok), verdict="VALID" if ok else ("DIAGNOSTIC (context only)" if diag else "INVALID"))


# ----------------------------------------------------------------------------------------------------------- P3-a
def check_a1(R):
    ready = R["by"].get("ready", [])
    if not ready:
        return ne("no 'ready' records in events.jsonl")
    m = re.search(r"\[(\d{10}\.\d+)\]", R["log"] or "")
    t_launch = float(m.group(1)) if m else None
    rows = [dict(name=r["name"], since_stack_s=r["since_start_s"],
                 since_launch_s=None if t_launch is None else round(r["t_wall"] - t_launch, 1)) for r in ready]
    n_expected = 14                    # event_logger._setup_probes: 4 A5 actions + 7 services + move_action + JTC + gripper
    b = len(rows) == n_expected and all(r["since_stack_s"] <= A1_LIMIT_S for r in rows)
    a = len(rows) == n_expected and t_launch is not None and all(r["since_launch_s"] <= A1_LIMIT_S for r in rows)
    return dict(n_ready=len(rows), n_expected=n_expected, rows=rows,
                verdict_as_written=verdict(a),
                verdict_from_stack_start=verdict(b),
                note="Amendment 5 (student, 2026-12-07): a1 counts from the stack start; the as-written reading (from the launch) is kept "
                     "visible and fails by design of the staggered start.",
                verdict=verdict(b))


def tree_status(R, ids=None, names=None, status=None):
    out = []
    for e in R["bt"] or []:
        if ids and e.get("id") not in ids:
            continue
        if names and e.get("name") not in names:
            continue
        if status and e.get("status") != status:
            continue
        out.append(e)
    return out


def check_a2(R):
    if R["bt"] is None:
        return ne("bt_events.jsonl missing")
    ready = bt_events(R, "StationReady")
    ss = [e for e in tree_status(R, status="RUNNING") if e.get("id") == "SubTree" and e.get("name") == "SafeStop"]
    unhealthy = [dict(t=s["t_sim"], reason=s.get("reason", "")) for s in R["by"].get("safety", []) if not s.get("healthy")
                 and ready and s["t_sim"] >= ready[0]["t_sim"]]
    row_done = [e for e in tree_status(R, ids={"HandBackToOperator"}, status="SUCCESS")
                if R["tree"].get(e["uid"], {}).get("summary") == "row complete"]
    stows = tree_status(R, ids={"StowArm"}, status="SUCCESS")
    ok = bool(ready) and not ss and bool(row_done)
    return dict(station_ready=len(ready), safe_stops=len(ss), safe_stop_times=[e["t_ros"] for e in ss],
                unhealthy_after_start=unhealthy, areas_stowed=len(stows), row_complete=bool(row_done), verdict=verdict(ok))


def goal_windows(R, action):
    """{goal_id: (t_first, t_last, statuses)} of one action from the logger's 'action' records."""
    g = {}
    for e in R["by"].get("action", []):
        if e["action"] != action:
            continue
        w = g.setdefault(e["goal"], [e["t_sim"], e["t_sim"], []])
        w[0] = min(w[0], e["t_sim"])
        w[1] = max(w[1], e["t_sim"])
        w[2].append(e["status"])
    return g


def servo_paused_before_goals(goals, calls):
    """Every goal: the last Servo call at or before its first record is a successful pause_servo (no start/unpause in between)."""
    calls = sorted(calls, key=lambda c: c["t_sim"])
    bad = []
    for gid, (t0, _t1, _s) in sorted(goals.items(), key=lambda kv: kv[1][0]):
        last = None
        for c in calls:
            if c["t_sim"] <= t0 + 1e-6:
                last = c
            else:
                break
        if not (last and last["service"] == "pause_servo" and last.get("success")):
            bad.append(dict(goal=gid, t=t0, last_call=None if last is None else last["service"]))
    return bad


def jtc_inside_move_arm(jtc, arm):
    wins = sorted((w[0], w[1]) for w in arm.values())
    out = []
    for gid, (t0, _t1, _s) in jtc.items():
        if not any(a0 - 1e-6 <= t0 <= a1 + 1e-6 for a0, a1 in wins):
            out.append(dict(goal=gid, t=t0))
    return out


def check_a3(R):
    arm = goal_windows(R, "/arm_commander/move_arm")
    jtc = goal_windows(R, "/arm_controller/follow_joint_trajectory")
    if not arm:
        return ne("no /arm_commander/move_arm action records")
    outside = jtc_inside_move_arm(jtc, arm)
    calls = R["by"].get("servo_call", [])
    unpaused = servo_paused_before_goals(arm, calls) if calls else None
    hv = None if R["log"] is None else len(re.findall(r"motion goal sent from onHalted", R["log"]))
    acm = R["by"].get("acm", [])
    acm_end_ok = None if not acm else (acm[-1].get("octomap_open") == [] and not acm[-1].get("has_octomap"))
    ok = not outside and unpaused == [] and hv == 0 and acm_end_ok is True
    return dict(move_arm_goals=len(arm), jtc_goals=len(jtc), jtc_goals_outside_move_arm=outside,
                servo_not_paused_before=unpaused, servo_paused_pct=None if unpaused is None else round(100 * (1 - len(unpaused) / len(arm)), 1),
                halt_violations=hv, acm_without_octomap_at_end=acm_end_ok, verdict=verdict(ok))


# ----------------------------------------------------------------------------------------------------------- chart (A5-CV2)
def chart_states(R):
    """Ordered chart states from the tree status changes (migration_map.md section 2)."""
    out = []

    def emit(s, t):
        if not out or out[-1][0] != s:
            out.append((s, t))
    for e in R["bt"] or []:
        prev, st, nid, uid, t = e.get("prev"), e.get("status"), e.get("id"), e.get("uid"), e.get("t_ros")
        attrs = R["tree"].get(uid, {})
        started = prev == "IDLE" and st in ("RUNNING", "SUCCESS", "FAILURE")
        if nid == "WaitForOperatorAck" and attrs.get("purpose") == "start_row":
            if started and out and out[-1][0] == "ReportRow":
                emit("Idle", t)            # migration_map.md section 2: Idle = end of the row, tree waiting at WaitForOperatorAck
                continue
            if out and out[-1][0] == "Idle":
                continue
            if started:
                emit("OperatorAlign", t)
            if st == "SUCCESS":
                emit("StartRow", t)
                emit("Preflight", t)
        elif nid == "SubTree" and e.get("name") == "SafeStop" and started:
            emit("SafeStop", t)
        elif nid == "SubTree" and e.get("name") == "ProcessRow" and st == "SUCCESS":
            emit("SideDone", t)
        elif nid == "HandBackToOperator" and started:
            emit("ReportRow" if attrs.get("summary") == "row complete" else "HandBackToOperator", t)
        elif nid in CHART_MAP and started:
            emit(CHART_MAP[nid], t)
    return out


def conformance(states, allowed):
    vocab_bad = sorted({s for s, _ in states if s not in allowed})
    edges_bad, prev = [], None
    for s, t in states:
        if s not in allowed.get(prev, set()):
            edges_bad.append(dict(t=t, prev=prev, state=s))
        prev = s
    return vocab_bad, edges_bad


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def check_chart(R):
    if R["bt"] is None or not R["tree"]:
        return ne("bt_events.jsonl or bt_tree.xml missing")
    st = chart_states(R)
    vocab_bad, edges_bad = conformance(st, allowed_v2())
    gt, cmd, js = R["by"].get("gt", []), R["by"].get("cmd_vel", []), R["by"].get("js", [])
    holds, rels = bt_events(R, "HoldSettled"), bt_events(R, "chassis_released")
    stow_ok_t = [e["t_ros"] for e in tree_status(R, ids={"StowArm"}, status="SUCCESS")]
    parked = []
    for i, h in enumerate(holds):
        t1 = rels[i]["t_sim"] if i < len(rels) else (stow_ok_t[i] if i < len(stow_ok_t) else None)
        if t1 is None or not gt:
            parked.append(dict(area=i + 1, ok=None, why="no end of the parked interval"))
            continue
        g = [r for r in gt if h["t_sim"] <= r["t_sim"] <= t1]
        if not g:
            parked.append(dict(area=i + 1, ok=None, why="no ground truth in the interval"))
            continue
        x0, y0, yaw0 = g[0]["x"], g[0]["y"], yaw_of(g[0]["q"])
        disp = 1000 * max(math.hypot(r["x"] - x0, r["y"] - y0) for r in g)
        dyaw = math.degrees(max(abs(math.atan2(math.sin(yaw_of(r["q"]) - yaw0), math.cos(yaw_of(r["q"]) - yaw0))) for r in g))
        nz = sum(1 for c in cmd if h["t_sim"] <= c["t_sim"] <= t1 and (abs(c["vx"]) > 1e-12 or abs(c["wz"]) > 1e-12))
        parked.append(dict(area=i + 1, max_disp_mm=round(disp, 3), max_dyaw_deg=round(dyaw, 4), nonzero_cmd=nz,
                           ok=bool(disp <= PARK_MM and dyaw <= PARK_DEG and nz == 0)))
    stowed = []
    for e in tree_status(R, ids={"DriveSegment"}):
        if e.get("prev") != "IDLE":
            continue
        end = next((x["t_ros"] for x in tree_status(R, ids={"DriveSegment"}) if x["t_ros"] > e["t_ros"] and x["status"] in ("SUCCESS", "FAILURE")), None)
        q = [r["q"][:4] for r in js if e["t_ros"] <= r["t_sim"] <= (end if end is not None else e["t_ros"])]
        if not q:
            stowed.append(dict(t0=e["t_ros"], ok=None, why="no joint states"))
            continue
        err = [max(abs(r[j] - STOW[j]) for r in q) for j in range(4)]
        stowed.append(dict(t0=e["t_ros"], t1=end, max_err=[round(x, 5) for x in err], ok=all(err[j] <= TOL_STOW[j] for j in range(4))))
    sides = []
    insp = [g for g in R["by"].get("gateway", []) if g.get("kind") == "inspect"]
    bounds = [h["t_sim"] for h in holds] + [float("inf")]
    for i in range(len(holds)):
        o = []
        for g in insp:
            if bounds[i] <= g["t_sim"] < bounds[i + 1] and (not o or o[-1] != g["side"]):
                o.append(g["side"])
        sides.append(dict(area=i + 1, order=o, ok=o == ["left", "right"]))
    ok = (not vocab_bad and not edges_bad and all(p.get("ok") for p in parked) and all(s.get("ok") for s in stowed)
          and all(s["ok"] for s in sides))
    return dict(n_states=len(st), vocabulary_bad=vocab_bad, edges_bad=edges_bad, base_parked=parked, stowed_while_driving=stowed,
                left_then_right=sides, verdict=verdict(ok))


# ----------------------------------------------------------------------------------------------------------- P3-c c1
def targets(man):
    return {t["id"]: t for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]}


def collateral(cuts, looks, target_ids):
    """A cut is collateral when the cut leaf is not a target, or not the leaf of the current CutLeaf (last look_done before it)."""
    looks = sorted(looks, key=lambda e: e["t_sim"])
    bad = []
    for c in cuts:
        cur = None
        for e in looks:
            if e["t_sim"] <= c["t"]:
                cur = e["detail"]
        if c["leaf"] not in target_ids or c["leaf"] != cur:
            bad.append(dict(t=c["t"], leaf=c["leaf"], current_target=cur))
    return bad


def check_c1(R, chart):
    if R["manifest"] is None:
        return ne("model/robot_mission.aisle.json missing")
    if R["cuts"] is None:
        return ne("leaf_cut.events.jsonl missing")
    tg = targets(R["manifest"])
    looks = bt_events(R, "look_done")
    attempted = sorted({e["detail"] for e in looks if e.get("detail")})
    cut = sorted({c["leaf"] for c in R["cuts"]})
    rate = (len([x for x in cut if x in attempted]) / len(attempted)) if attempted else None
    coll = collateral(R["cuts"], looks, set(tg))
    # B8 independent: TCP at jaws_through, horizontal distance to the leaf's stem axis (manifest stem_xy_world)
    tcp = R["by"].get("tcp", [])
    stem = []
    jaws = bt_events(R, "jaws_through")
    for j in jaws:
        cur = None
        for e in looks:
            if e["t_sim"] <= j["t_sim"]:
                cur = e["detail"]
        p = nearest(tcp, j["t_sim"])
        if cur in tg and p is not None:
            sx, sy = tg[cur]["stem_xy_world"][:2]
            d = math.hypot(p["p"][0] - sx, p["p"][1] - sy)
            stem.append(dict(leaf=cur, tcp_to_stem_m=round(d, 4), manifest_cut_distance_from_stem=tg[cur].get("cut_distance_from_stem")))
    b8_bad = [s for s in stem if s["tcp_to_stem_m"] < B8_MIN_STEM_M]
    relaxed, restored = bt_events(R, "acm_relaxed"), bt_events(R, "acm_restored")
    pairs_ok = len(relaxed) == len(restored) and all(r["t_sim"] <= s["t_sim"] for r, s in zip(relaxed, restored)) and all(
        restored[i]["t_sim"] <= relaxed[i + 1]["t_sim"] for i in range(len(relaxed) - 1))
    a3 = check_a3(R)
    hv = a3.get("halt_violations")
    ok = (rate is not None and rate >= C1_MIN_RATE and not coll and not b8_bad and len(stem) == len(jaws) and pairs_ok
          and a3.get("servo_not_paused_before") == [] and hv == 0 and chart.get("verdict") == "PASS")
    return dict(targets=len(tg), attempted=attempted, cut=cut, cut_over_attempted=None if rate is None else round(rate, 3),
                cut_over_targets=round(len(cut) / len(tg), 3), collateral=coll, stem_distance=stem, b8_violations=b8_bad,
                strokes=len(relaxed), acm_restored_after_every_stroke=pairs_ok, servo_paused_pct=a3.get("servo_paused_pct"),
                halt_violations=hv, chart_verdict=chart.get("verdict"), verdict=verdict(ok))


# ----------------------------------------------------------------------------------------------------------- P3-c c2 (A5-T1)
def leaf_times(R):
    jaws = [e for e in bt_events(R, "jaws_through")]
    if not jaws:
        return None
    looks = bt_events(R, "look_done")
    ready = bt_events(R, "StationReady")
    cam_pairs = [("look_arrived", "look_done"), ("align_start", "align_end"), ("verify_start", "verify_end")]
    js = R["by"].get("js", [])
    rows, prev_t, prev_lift, prev_leaf = [], None, None, None
    for j in jaws:
        t = j["t_ros"]
        st_ready = [r["t_ros"] for r in ready if r["t_ros"] < t and (prev_t is None or r["t_ros"] > prev_t)]
        first_of_station = bool(st_ready)
        t0 = st_ready[-1] if first_of_station else prev_t
        leaf = None
        for e in looks:
            if e["t_ros"] <= t:
                leaf = e["detail"]
        q = nearest(js, j["t_sim"])
        lift = q["q"][0] if q else None
        t_cam = 0.0
        for a, b in cam_pairs:
            starts, ends = bt_events(R, a), bt_events(R, b)
            for s in starts:
                if t0 is not None and t0 <= s["t_ros"] <= t:
                    e_ = next((x for x in ends if x["t_ros"] >= s["t_ros"]), None)
                    if e_ is not None:
                        t_cam += min(e_["t_ros"], t) - s["t_ros"]
        side_change = prev_leaf is not None and leaf is not None and ("_L" in prev_leaf) != ("_L" in leaf)
        band_change = (not first_of_station and lift is not None and prev_lift is not None and abs(lift - prev_lift) > BAND_CHANGE_M)
        t_leaf = None if t0 is None else t - t0
        reposition = first_of_station or side_change or band_change
        rows.append(dict(leaf=leaf, t_jaws=round(t, 3), jaws=j.get("detail"), first_of_station=first_of_station, side_change=side_change,
                         band_change=band_change, lift_m=None if lift is None else round(lift, 4),
                         T_leaf_s=None if t_leaf is None else round(t_leaf, 3), T_cam_s=round(t_cam, 3),
                         T_motor_s=None if t_leaf is None else round(t_leaf - t_cam, 3), repositioning=reposition))
        prev_t, prev_lift, prev_leaf = t, lift, leaf
    return rows


def cutleaf_windows(R):
    """CutLeaf subtree activations (RUNNING to SUCCESS/FAILURE): the window the tree's Timeout bounds (15 s until 2026-12-22, then 60 s)."""
    out, open_ = [], {}
    for e in R["bt"] or []:
        if e.get("id") != "SubTree" or e.get("name") != "CutLeaf":
            continue
        if e["status"] == "RUNNING" and e["prev"] == "IDLE":
            open_[e["uid"]] = e["t_ros"]
        elif e["status"] in ("SUCCESS", "FAILURE", "IDLE") and e["uid"] in open_:   # IDLE = halted (Timeout or SafeStop)
            t0 = open_.pop(e["uid"])
            out.append(dict(t0=t0, t1=e["t_ros"], dur_s=round(e["t_ros"] - t0, 3), status=e["status"]))
    return out


def cut_time(windows, cuts_t):
    """Rule K7 (a5_camera/RULES.md amendment 5) over the CutLeaf attempts; cuts_t = when a sick leaf was really cut (simulator).
    An attempt that cut the leaf counts whether the robot noticed it or not; attempts without a cut are reported, not graded."""
    hit = [w for w in windows if any(w["t0"] <= t <= w["t1"] for t in cuts_t)]
    d, lost = [w["dur_s"] for w in hit], [w["dur_s"] for w in windows if w not in hit]
    untimed = sum(not any(w["t0"] <= t <= w["t1"] for w in windows) for t in cuts_t)
    med, over = (statistics.median(d) if d else None), [x for x in d if x > T_CUT_MAX_S]
    v = "NOT EVALUATED" if not d else "FAIL" if over or med > T_CUT_MEDIAN_S else "NOT EVALUATED" if untimed else "PASS"
    return dict(verdict=v, leaves_cut=len(d), median_s=round(med, 1) if d else None, max_s=round(max(d), 1) if d else None, over_max_s=over,
                not_noticed=sum(w["status"] != "SUCCESS" for w in hit), untimed_cuts=untimed, attempts_without_cut=len(lost), time_without_cut_s=round(sum(lost), 1),
                attempt_time_per_cut_leaf_s=round((sum(d) + sum(lost)) / len(d), 1) if d else None)


def cut_time_text(t):
    if not t["leaves_cut"]:
        return f"no sick leaf cut in {t['attempts_without_cut']} attempts ({t['time_without_cut_s']:g} s)"
    return (f"median {t['median_s']:g} s (limit {T_CUT_MEDIAN_S:g}), longest {t['max_s']:g} s (limit {T_CUT_MAX_S:g}), {t['leaves_cut']} leaves, {t['not_noticed']} of them cut without the robot noticing"
            + (f", {t['untimed_cuts']} cuts outside every attempt" if t["untimed_cuts"] else "")
            + f"; {t['attempts_without_cut']} attempts without a cut took {t['time_without_cut_s']:g} s; all attempts together {t['attempt_time_per_cut_leaf_s']:g} s per cut leaf")


def check_c2(R, old_rule=False):
    rows = leaf_times(R)
    if rows is None:
        return ne("no jaws_through events")
    gated = [r for r in rows if not r["repositioning"] and r["T_leaf_s"] is not None]
    over10 = [r["leaf"] for r in gated if r["T_leaf_s"] > T_LEAF_GATE_S]
    over15 = [r["leaf"] for r in gated if r["T_leaf_s"] > T_LEAF_MAX_S]
    over4 = [r["leaf"] for r in gated if r["T_motor_s"] > T_MOTOR_GATE_S]
    bad_jaws = [r["leaf"] for r in rows if r["jaws"] not in JAWS_OK]
    vals = sorted(r["T_leaf_s"] for r in rows if r["T_leaf_s"] is not None)
    med = vals[len(vals) // 2] if vals else None
    cw = cutleaf_windows(R)
    cwv = sorted(w["dur_s"] for w in cw)
    if gated:
        v10, v15, v4 = verdict(not over10), verdict(not over15), verdict(not over4)
    else:                                   # A5-T1: repositioning leaves are outside both gates; an empty gate is not a pass
        v10 = v15 = v4 = "NOT EVALUATED (no gated leaf: every leaf is a repositioning step)"
    sick = targets(R["manifest"]) if R["manifest"] else {}
    k7 = cut_time(cw, [c["t"] for c in R["cuts"] or [] if c["leaf"] in sick])
    if old_rule:
        total = "NOT EVALUATED" if not gated else verdict(not over10 and not over15 and not over4)
    else:                                   # the 4 s motor gate and K7; a gate without a gated leaf is not a pass
        parts = [v4, k7["verdict"]]
        total = "FAIL" if "FAIL" in parts else "PASS" if parts == ["PASS"] * 2 else "NOT EVALUATED"
    return dict(old_time_rule=old_rule, cut_time=k7, leaves=rows, gated_leaves=len(gated), repositioning_leaves=len(rows) - len(gated),
                T_leaf_median_s=med, T_leaf_max_s=max(vals) if vals else None,
                over_10s=over10, over_15s=over15, motor_over_4s=over4, jaws_not_through=bad_jaws,
                cutleaf_windows=cw, cutleaf_median_s=cwv[len(cwv) // 2] if cwv else None, cutleaf_max_s=max(cwv) if cwv else None,
                cutleaf_over_15s=[w for w in cw if w["dur_s"] > T_LEAF_MAX_S or w["status"] != "SUCCESS"],
                verdict_T_leaf_10s=v10, verdict_T_leaf_15s=v15, verdict_T_motor_4s=v4,
                verdict=total if not bad_jaws else "FAIL")


# ----------------------------------------------------------------------------------------------------------- report
def evaluate(R, old_time_rule=False):
    validity = check_validity(R)
    chart = check_chart(R)
    res = dict(run=R["name"], rules=RULES, generator="ros2_ws/tools/a5_sim/p3_report.py",
               stand_ins="sim_hw_status (/safety/status), gt_perception_gateway (ground-truth cut targets): never perception or hardware evidence",
               validity=validity, a1=check_a1(R), a2=check_a2(R), a3=check_a3(R), chart=chart, c1=check_c1(R, chart), c2=check_c2(R, old_time_rule),
               a4_information=dict(tree_nodes=len(R["tree"]), status_changes=len(R["bt"] or [])))
    return res


def fmt(v):
    return "n/a" if v is None else v


def summary_md(r):
    v, a1, a2, a3, ch, c1, c2 = r["validity"], r["a1"], r["a2"], r["a3"], r["chart"], r["c1"], r["c2"]
    L = [f"# A5 Phase 3 run `{r['run']}`: generated summary",
         "",
         f"Generated by `{r['generator']}` from the run logs. Rules: {r['rules']}. **No number below is typed by hand.**",
         f"Stand-ins: {r['stand_ins']}.",
         "",
         "## Validity",
         "",
         f"- Run verdict: **{v['verdict']}** (meta: `{' '.join(f'{k}={x}' for k, x in v['meta'].items())}`)",
         f"- Real-time factor over the run: {fmt(v['rtf_run'])} (gate >= {RTF_MIN}); per area: "
         + ", ".join(f"area {x['area']} {fmt(x['rtf'])}" for x in v["rtf_per_area"]),
         f"- Thermal stop: {v['thermal_stop']}; run ended: `{v['stopped'] or 'n/a'}`; processes died before shutdown: {fmt(v['processes_died'])}",
         "",
         "## Verdicts",
         "",
         "| Check | Verdict | Evidence |",
         "|---|---|---|"]
    if "why" in a1:
        L.append(f"| a1 start-up | {a1['verdict']} | {a1['why']} |")
    else:
        mx_l = max((x['since_launch_s'] for x in a1['rows'] if x['since_launch_s'] is not None), default=None)
        mx_s = max(x['since_stack_s'] for x in a1['rows'])
        L.append(f"| a1 start-up, from stack start (amendment 5, counts) | {a1['verdict_from_stack_start']} | {a1['n_ready']}/{a1['n_expected']} "
                 f"servers; latest {mx_s} s after the stack started (limit {A1_LIMIT_S:g} s) |")
        L.append(f"| a1 as originally written (from launch; kept visible) | {a1['verdict_as_written']} | latest {fmt(mx_l)} s after launch |")
    L.append(f"| a2 no SafeStop, row finished | {a2.get('verdict')} | " + (a2.get('why') or
             f"StationReady {a2['station_ready']}, SafeStops {a2['safe_stops']}, areas stowed {a2['areas_stowed']}, row complete {a2['row_complete']}") + " |")
    L.append(f"| a3 arm ownership | {a3.get('verdict')} | " + (a3.get('why') or
             f"{a3['move_arm_goals']} MoveArm goals, {a3['jtc_goals']} JTC goals, {len(a3['jtc_goals_outside_move_arm'])} outside a MoveArm goal; "
             f"Servo paused before {fmt(a3['servo_paused_pct'])} % of goals; halt violations {fmt(a3['halt_violations'])}; "
             f"no octomap ACM entry at end: {fmt(a3['acm_without_octomap_at_end'])}") + " |")
    L.append(f"| chart conformance (A5-CV2) | {ch.get('verdict')} | " + (ch.get('why') or
             f"{ch['n_states']} chart states, bad vocabulary {len(ch['vocabulary_bad'])}, bad edges {len(ch['edges_bad'])}; "
             f"base parked {sum(1 for p in ch['base_parked'] if p.get('ok'))}/{len(ch['base_parked'])}; "
             f"stowed while driving {sum(1 for s in ch['stowed_while_driving'] if s.get('ok'))}/{len(ch['stowed_while_driving'])}; "
             f"left then right {sum(1 for s in ch['left_then_right'] if s['ok'])}/{len(ch['left_then_right'])}") + " |")
    L.append(f"| c1 cutting | {c1.get('verdict')} | " + (c1.get('why') or
             f"cut {len(c1['cut'])} of {len(c1['attempted'])} attempted ({fmt(c1['cut_over_attempted'])}, gate >= {C1_MIN_RATE}), "
             f"{len(c1['cut'])} of {c1['targets']} targets; collateral {len(c1['collateral'])}; closer than "
             f"{B8_MIN_STEM_M * 1000:g} mm to the stem {len(c1['b8_violations'])}; ACM restored after every stroke "
             f"{c1['acm_restored_after_every_stroke']} ({c1['strokes']} strokes)") + " |")
    if "why" in c2:
        L.append(f"| c2 time | {c2['verdict']} | {c2['why']} |")
    else:
        if c2["old_time_rule"]:
            L.append(f"| c2 T_leaf <= {T_LEAF_GATE_S:g} s (gated leaves) | {c2['verdict_T_leaf_10s']} | {len(c2['over_10s'])} of {c2['gated_leaves']} over: "
                     f"{', '.join(map(str, c2['over_10s'])) or 'none'} |")
            L.append(f"| c2 T_leaf <= {T_LEAF_MAX_S:g} s (gated leaves) | {c2['verdict_T_leaf_15s']} | over: {', '.join(map(str, c2['over_15s'])) or 'none'} |")
        else:
            L.append(f"| c2 time per cut leaf (K7) | {c2['cut_time']['verdict']} | {cut_time_text(c2['cut_time'])} |")
        L.append(f"| c2 T_motor <= {T_MOTOR_GATE_S:g} s (gated leaves) | {c2['verdict_T_motor_4s']} | {len(c2['motor_over_4s'])} of "
                 f"{c2['gated_leaves']} over (expected miss by design, A5-T1) |")
        L.append(f"| c2 repositioning leaves (reported, outside the gates) | reported | {c2['repositioning_leaves']} leaves; T_leaf median "
                 f"{fmt(c2['T_leaf_median_s'])} s, max {fmt(c2['T_leaf_max_s'])} s (includes scanning the bands between leaves) |")
        if c2["old_time_rule"]:
            L.append(f"| CutLeaf window vs the tree's {T_LEAF_MAX_S:g} s Timeout (A5-P2) | {verdict(not c2['cutleaf_over_15s']) if c2['cutleaf_windows'] else 'n/a'} | "
                     f"{len(c2['cutleaf_windows'])} windows, median {fmt(c2['cutleaf_median_s'])} s, max {fmt(c2['cutleaf_max_s'])} s; "
                     f"over or not SUCCESS: {len(c2['cutleaf_over_15s'])} |")
    if "leaves" in c2:
        L += ["", "## Per leaf (A5-T1 times)", "",
              "| Leaf | T_leaf s | T_cam s | T_motor s | Lift m | Repositioning | Jaws |", "|---|---|---|---|---|---|---|"]
        for x in c2["leaves"]:
            why = ", ".join(k for k in ("first_of_station", "side_change", "band_change") if x[k]) or "no"
            L.append(f"| {x['leaf']} | {fmt(x['T_leaf_s'])} | {x['T_cam_s']} | {fmt(x['T_motor_s'])} | {fmt(x['lift_m'])} | {why} | {x['jaws']} |")
    if isinstance(ch.get("edges_bad"), list) and ch["edges_bad"]:
        L += ["", "## Chart edges outside A5-CV2", ""] + [f"- t={e['t']}: {e['prev']} -> {e['state']}" for e in ch["edges_bad"]]
    if isinstance(a2.get("unhealthy_after_start"), list) and a2["unhealthy_after_start"]:
        L += ["", "## Safety status not healthy after the first StationReady", ""] + [f"- t={u['t']}: {u['reason']}" for u in a2["unhealthy_after_start"]]
    L += ["", "## Not evaluated by this run", "",
          "- P3-b OctoMap (needs `octomap:=true`), c3 Servo alignment mode (needs `aligner_mode:=servo`): separate runs (amendment 4).",
          "- Perception and hardware: the cut targets come from the ground-truth stand-in; nothing here is perception or hardware evidence."]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default="")
    ap.add_argument("--old-time-rule", action="store_true", help="grade a run of before 2026-12-22 again with the 10 s / 15 s rule it was made under")
    a = ap.parse_args()
    R = load_run(a.run_dir)
    res = evaluate(R, a.old_time_rule)
    out = a.out or os.path.join(WS, "sim_results", "a5", "p3", R["name"])
    os.makedirs(out, exist_ok=True)
    json.dump(res, open(os.path.join(out, "results.json"), "w"), indent=1)
    open(os.path.join(out, "SUMMARY.md"), "w").write(summary_md(res))
    print("wrote", os.path.join(out, "results.json"), "and SUMMARY.md;", res["validity"]["verdict"])


if __name__ == "__main__":
    sys.exit(main())

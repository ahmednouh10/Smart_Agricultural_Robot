#!/usr/bin/env python3
"""Base campaign rig (RULES §5): scripted /cmd_vel scenarios of tools/mujoco_base/run_scenario.py (same segment lists, same 50 Hz command rate,
same wheelbase), now in wall-clock time through the deployable stack (real Pi side + simulated ESP32).

  python3 run_base.py drive|steer|steer15|watchdog empty|full [--tag T] [--sets ...] [--monitor] [--env K=V]
steer15 = the steer scenario restricted to +-15 deg (sensitivity cases); watchdog = F2b: the ros2_control process is stopped (SIGSTOP) for 0.5 s at 0.2 m/s.
World: greenhouse (soil mu 0.5, C_rr 0.10, 5 deg ramp from x = 3 m), steering model linkage."""
import argparse, json, math, os, signal, subprocess, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(TOOLS, "mujoco_base"))
import dcommon as D
import run_scenario as RS            # SCENARIOS, WB, PUB_DT of the effort-PID record (identical segment lists)

SCEN = dict(RS.SCENARIOS)
SCEN["steer15"] = [s for s in RS.SCENARIOS["steer"] if s[0] in ("settle", "rev_room", "stop_rev_room") or s[0].endswith(("+15", "-15"))]
SCEN["watchdog"] = [("settle", "hold", (3.0, 0.0, 0.0)), ("cruise", "hold", (6.0, 0.2, 0.0)), ("freeze", "freeze", (0.5, 0.2)), ("after", "hold", (6.0, 0.0, 0.0))]


def ctl_pid(pgid):      # Linux keeps 15 characters of a process name (RULES A13)
    out = subprocess.run(["ps", "-o", "pid=,comm=", "-g", str(pgid)], capture_output=True, text=True).stdout.split("\n")
    for l in out:
        if "ros2_control_no" in l: return int(l.split()[0])
    return None


def run_scenario(R, name, pgid):
    segs = []; WB = RS.WB; dt = RS.PUB_DT
    for sname, kind, a in SCEN[name]:
        D.set_status(group=f"base {name}", target=sname, step=kind)
        ts = time.time(); last = -1e9; dur = a[0] if kind in ("hold", "silent", "freeze") else a[2]; stopped = False
        if kind == "freeze":
            pid = ctl_pid(pgid); assert pid, "ros2_control_node not found"; os.kill(pid, signal.SIGSTOP); stopped = True
        while True:
            t = time.time()
            if t - ts >= dur: break
            if kind == "until_x" and R.gt[-1][1] >= a[1]: break
            if kind != "silent" and t - last >= dt:
                if kind == "hold": v, dd = a[1], a[2]
                elif kind == "freeze": v, dd = a[1], 0.0
                else: v, dd = a[0], 0.0
                R.cmd_vel(v, v * math.tan(math.radians(dd)) / WB); last = t
            time.sleep(0.002)
        if stopped: os.kill(pid, signal.SIGCONT)
        segs.append(dict(name=sname, kind=kind, args=list(a), t0=ts, t1=time.time(), x_end=R.gt[-1][1]))
        print(f"{sname}: {time.time() - ts:.1f} s, x {R.gt[-1][1]:.3f} m", flush=True)
    R.cmd_vel(0.0, 0.0)
    return segs


def _js(o):
    if isinstance(o, np.ndarray): return o.tolist()
    if isinstance(o, (np.floating, np.integer)): return o.item()
    raise TypeError(type(o))


def run_base(scen, tank, tag=None, sets="", monitor=False, env=None, out=None):
    tag = tag or f"base_{scen}_{tank}"
    with D.SimRun(tag, world="greenhouse", tank_fill=1 if tank == "full" else 0, sets=sets, monitor=monitor, env=env, out=out) as s:
        R = D.Rec(base=True); w0 = time.time(); D.set_status(tank=f"tank {tank}")
        try: segs = run_scenario(R, scen, s.pgid)
        finally:
            R.save(os.path.join(s.dir, "rec.npz")); R.close()
        wall = time.time() - w0; meta = s.meta()
        for f in ("robot_deployable.xml", "robot_deployable.linkage.json"): pass
    meta.update(scen=scen, tank=tank, wall_s=wall, wheelbase=RS.WB)
    induced = ("watchdog",) if scen == "watchdog" else ()
    meta["V4"] = D.v4(meta["rtf_series"]); meta["valid"] = D.validity(s.dir, induced=induced)
    json.dump(dict(meta=meta, segments=segs), open(os.path.join(s.dir, "segments.json"), "w"), indent=1, default=_js)
    print(f"[{tag}] done, wall {wall:.0f} s, V4 {'PASS' if meta['V4']['PASS'] else 'FAIL'} (rtf_min {meta['V4'].get('rtf_min')}, lag_max {meta['V4'].get('lag_max_ms')}), "
          f"V6 {meta['valid']['V6']['PASS']}, V7 {meta['valid']['V7']['PASS']}", flush=True)
    return s.dir


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("scen", choices=list(SCEN)); ap.add_argument("tank", choices=["empty", "full"]); ap.add_argument("--tag"); ap.add_argument("--sets", default="")
    ap.add_argument("--monitor", action="store_true"); ap.add_argument("--env", action="append", default=[]); a = ap.parse_args()
    run_base(a.scen, a.tank, a.tag, a.sets, a.monitor, dict(x.split("=", 1) for x in a.env))

#!/usr/bin/env python3
"""Transit DLS calibration (cut-cycle check, Task 3): the plan section 10 procedure of tools/comparison/calibrate_dls.py re-run for
straight tool transits at 0.4 m/s instead of 30 mm approaches. Kinematics only (dls_track.track on the Pinocchio arm model).

Calibration set (seed 21): n straight tool-space transits between two random reachable poses at pitch 0, tool distance
0.15-0.60 m, spread evenly over 10 bins of the END pose's reach r (horizontal distance of the TCP from the shoulder axis,
0.35-0.553 m). Poses are made by forward kinematics of uniformly sampled joint configurations (lift 0.05-0.37 m as in
section 10, shoulder/elbow uniform within their limits, wrist pitch solved so theta = 0), so start and end are reachable
by construction. Start and end use the same elbow branch (sign of q_elbow) and the start reach is inside the same
0.35-0.553 m band: a straight line that has to change the elbow branch must pass the singularity and is not a
transit the cut cycle plans. The line itself is not guaranteed to be reachable all the way - failing that is what the
calibration measures. q0 is the start configuration, so its task pose is the first waypoint.

Grid eps x lmax x K, success = ok AND max_dev_mm <= 10 AND end_err_mm < 0.05, then the smallest median duration among
settings within 1 percentage point of the best, then the smallest eps. Laptop safety: the run starts only when the CPU is <= 70 C
(wait_cool, fails closed without the k10temp sensor), uses 2 processes, and the thermal guard (pause at >= 85 C, resume at <= 70 C) checks
between settings. Run it as:  nice -n 10 python3 calibrate_transit_dls.py
Output: sim_results/cut_cycle/transit_dls_calibration.json
"""
import itertools
import json
import math
import os
import sys
import threading
import time
from multiprocessing import Pool

import numpy as np

import common as C
import dls_track as D

GRID = dict(eps=[0.09, 0.11, 0.13, 0.15], lmax=[0.05, 0.08, 0.11, 0.15, 0.20], K=[5.0, 10.0])
NB, R_LO, R_HI = 10, 0.35, 0.553
DIST_LO, DIST_HI = 0.15, 0.60
LIFT_LO, LIFT_HI = 0.05, 0.37
DEV_MAX_MM, END_MAX_MM = 10.0, 0.05
TEMP_PAUSE, TEMP_RESUME = 85.0, 70.0
OUT = os.path.join(C.WS, "sim_results", "cut_cycle")


# ------------------------------------------------------------------------------------------------ thermal guard
def cpu_temp():
    """CPU temperature (deg C) of the k10temp hwmon device; None if it cannot be read."""
    try:
        for d in sorted(os.listdir("/sys/class/hwmon")):
            p = os.path.join("/sys/class/hwmon", d)
            if open(os.path.join(p, "name")).read().strip() == "k10temp":
                return int(open(os.path.join(p, "temp1_input")).read()) / 1000.0
    except (OSError, ValueError):
        pass
    return None


class SensorError(RuntimeError):
    """The CPU temperature sensor (k10temp) cannot be read: the thermal guard must not fail open."""


class TempMonitor:
    """Background sampler of the CPU temperature (peak over the run; None if no read ever succeeded)."""
    def __init__(self, period=2.0, read=cpu_temp):
        self.peak, self.period, self.read, self._stop = None, period, read, threading.Event()
        self._th = threading.Thread(target=self._loop, daemon=True)

    def _loop(self):
        while True:
            t = self.read()
            if t is not None:
                self.peak = t if self.peak is None else max(self.peak, t)
            if self._stop.wait(self.period):
                break

    def __enter__(self):
        self._th.start(); return self

    def __exit__(self, *a):
        self._stop.set(); self._th.join()


def thermal_guard(log=print, poll=5.0, read=cpu_temp, sleep=time.sleep, first=False, allow_no_sensor=False, max_missing=60):
    """Block while the CPU is >= 85 C until it has cooled to <= 70 C. Returns the seconds paused. Fails closed: with
    first=True (before the run starts) an unreadable sensor raises SensorError unless allow_no_sensor (then it warns); on
    a later unreadable sensor it warns and keeps pausing and re-reading (every `poll` s, at most max_missing times in a
    row, then SensorError) instead of continuing as if the CPU were cool."""
    t = read(); t0 = time.time(); missing = 0
    if t is None and first:
        return _no_sensor_at_start(log, allow_no_sensor)
    while t is None:
        missing = _count_missing(missing, max_missing)
        log("WARNING: k10temp read failed, pausing conservatively and retrying")
        sleep(poll); t = read()
    if t < TEMP_PAUSE:
        return time.time() - t0 if missing else 0.0
    log(f"thermal guard: {t:.1f} C >= {TEMP_PAUSE:.0f} C, pausing until <= {TEMP_RESUME:.0f} C")
    t = _wait_below(t, TEMP_RESUME, poll, read, sleep, missing, max_missing,
                    on_missing=lambda: log("WARNING: k10temp read failed while cooling down, still pausing"))
    log(f"thermal guard: resumed at {t} C after {time.time() - t0:.0f} s")
    return time.time() - t0


def _no_sensor_at_start(log, allow_no_sensor):
    """Fail closed when the sensor cannot be read before a heavy run starts; with allow_no_sensor warn and run unguarded (returns 0.0)."""
    if not allow_no_sensor:
        raise SensorError("k10temp CPU temperature cannot be read: refusing to start a heavy run without the thermal guard "
                          "(pass allow_no_sensor=True to override)")
    log("WARNING: k10temp CPU temperature cannot be read; running WITHOUT thermal guard (allow_no_sensor)")
    return 0.0


def _count_missing(missing, max_missing):
    """One more unreadable poll in a row; SensorError once there are more than max_missing."""
    missing += 1
    if missing > max_missing:
        raise SensorError(f"k10temp CPU temperature unreadable for {max_missing} consecutive polls")
    return missing


def _wait_below(t, limit, poll, read, sleep, missing, max_missing, on_missing, on_hot=None):
    """Poll until a readable temperature <= limit; unreadable polls count towards max_missing (fail closed). Returns that temperature."""
    while t is None or t > limit:
        if t is None:
            missing = _count_missing(missing, max_missing); on_missing()
        else:
            missing = 0
            if on_hot:
                on_hot(t)
        sleep(poll); t = read()
    return t


SAMPLING_NOTE = (
    "The success rate describes this transit family only, not general transits: (1) start and end poses are forward "
    "kinematics of joint configurations drawn uniformly in joint space (lift 0.05-0.37 m, shoulder/elbow/pitch within the model "
    "limits, wrist pitch solved so theta = 0); (2) start and end use the same elbow branch (sign of q_elbow), so no branch "
    "change through the singularity is ever asked for; (3) the start reach is inside 0.35-0.553 m, like the end reach; (4) "
    "transits are straight tool-space lines of 0.15-0.60 m at pitch 0, and a run counts as a failure when the straight line "
    "leaves the joint range or ends 0.05 mm or more from the target (the `reason` of every failed run is in selected_runs; nearly all are the joint range). The MoveIt-planned transits of Task 4 "
    "may differ (other pose distribution, branch changes, non-straight paths), so the numbers need not carry over.")


def patch_sampling_note(path):
    """Add the `sampling` key to an existing calibration JSON, leaving every other key untouched."""
    d = json.load(open(path)); d["sampling"] = SAMPLING_NOTE
    json.dump(d, open(path, "w"), indent=1)


# ------------------------------------------------------------------------------------------------ calibration set
def calibration_set(n, seed):
    rng = np.random.default_rng(seed)
    full, arm = C.load_arm(); data = arm.createData()
    lo, hi = arm.lowerPositionLimit.copy(), arm.upperPositionLimit.copy()
    lo[0], hi[0] = LIFT_LO, LIFT_HI
    sxy = D.shoulder_xy(arm, data)
    per = -(-n // NB); cnt = np.zeros(NB, int)

    def pose():
        q = lo + (hi - lo) * rng.random(4)
        for _ in range(3):
            q[3] -= D.task(arm, data, q)[3]           # theta = q_pitch + const (to 1e-7): iterate to theta = 0
        x = D.task(arm, data, q)
        return q, x, math.hypot(*(x[:2] - sxy))

    out = []
    while len(out) < n:
        qe, xe, re = pose()
        if not (R_LO <= re < R_HI):
            continue
        b = min(NB - 1, int((re - R_LO) / (R_HI - R_LO) * NB))
        if cnt[b] >= per:
            continue
        for _ in range(1000):                        # a start pose, same elbow branch, 0.15-0.60 m away
            q0, x0, r0 = pose()
            d = float(np.linalg.norm(xe[:3] - x0[:3]))
            if R_LO <= r0 < R_HI and DIST_LO <= d <= DIST_HI and q0[2] * qe[2] > 0:
                break
        else:
            continue
        cnt[b] += 1
        out.append(dict(q0=q0.tolist(), q_end=qe.tolist(), start=x0.tolist(), end=xe.tolist(), dist=d, r=re, r_start=r0, bin=b))
    return out


# ------------------------------------------------------------------------------------------------ evaluation
_W = {}


def _init():
    full, arm = C.load_arm(); vmax, amax = C.limits()
    _W.update(arm=arm, vmax=vmax, amax=amax)


def _one(args):
    prm, tr, v, a = args
    r = D.track(_W["arm"], np.array(tr["q0"]), np.array([tr["start"], tr["end"]]), v, a, prm, _W["vmax"], _W["amax"])
    ok = bool(r.ok and r.max_dev_mm <= DEV_MAX_MM and r.end_err_mm < END_MAX_MM)
    return dict(ok=ok, track_ok=bool(r.ok), dur=float(r.duration), dev=float(r.max_dev_mm), end=float(r.end_err_mm),
                limit_bound=bool(r.limit_bound), iters=int(r.iterations), cap=bool(r.iterations >= D.MAX_SCALE_ITERS),
                scale=float(r.scale), r=tr["r"], bin=tr["bin"], reason=r.reason)


def _summarise(prm, res):
    return dict(prm=prm, success=sum(x["ok"] for x in res) / len(res), dur_med=float(np.median([x["dur"] for x in res])),
                dev_max=max(x["dev"] for x in res), end_max=max(x["end"] for x in res),
                n_limit_bound=sum(x["limit_bound"] for x in res), n_cap=sum(x["cap"] for x in res),
                band_success=[float(np.mean([x["ok"] for x in res if x["bin"] == b])) if any(x["bin"] == b for x in res) else None
                              for b in range(NB)],
                fail_r=[round(x["r"], 3) for x in res if not x["ok"]][:20])


def select(rows):
    best = max(r["success"] for r in rows)
    cand = [r for r in rows if r["success"] >= best - 0.01]
    return sorted(cand, key=lambda r: (r["dur_med"], r["prm"]["eps"]))[0]


def wait_cool(limit=TEMP_RESUME, log=print, poll=5.0, read=cpu_temp, sleep=time.sleep, allow_no_sensor=False, max_missing=60):
    """Block until the CPU is <= limit (default 70 C) BEFORE a heavy run starts (the in-run guard only pauses at 85 C; the re-run reached
    86.1 C). Returns the seconds waited. Fails closed like thermal_guard: an unreadable sensor at the start raises SensorError (unless
    allow_no_sensor, then it warns); later unreadable reads are retried at most max_missing times in a row, then SensorError."""
    t = read(); t0 = time.time()
    if t is None:
        return _no_sensor_at_start(log, allow_no_sensor)
    _wait_below(t, limit, poll, read, sleep, 0, max_missing,
                on_missing=lambda: log("WARNING: k10temp read failed while waiting for the CPU to cool, still waiting"),
                on_hot=lambda tc: log(f"waiting for CPU <= {limit:.0f} C (now {tc:.1f} C)"))
    return time.time() - t0


def run(grid=GRID, n=300, seed=21, v=0.4, a=1.0, guard=True, procs=2, log=print, allow_no_sensor=False):
    trs = calibration_set(n, seed)
    if guard:
        wait_cool(log=log, allow_no_sensor=allow_no_sensor)
    settings = [dict(eps=e, lmax=l, K=k) for e, l, k in itertools.product(grid["eps"], grid["lmax"], grid["K"])]
    t0 = time.time(); rows, runs = [], {}
    with TempMonitor() as mon, Pool(procs or 2, initializer=_init) as pool:
        for i, s in enumerate(settings):
            if guard:
                thermal_guard(log, first=False, allow_no_sensor=allow_no_sensor)
            res = pool.map(_one, [(D.DLSParams(**s), tr, v, a) for tr in trs], chunksize=4)
            row = _summarise(s, res); rows.append(row); runs[json.dumps(s)] = res
            log(f"[{i + 1}/{len(settings)}] eps {s['eps']:.2f} lmax {s['lmax']:.2f} K {s['K']:>4.0f}: success {100 * row['success']:.1f} %, "
                f"median dur {row['dur_med']:.2f} s, max dev {row['dev_max']:.2f} mm, limit_bound {row['n_limit_bound']}, cap {row['n_cap']}, "
                f"T {cpu_temp()} C ({time.time() - t0:.0f} s)")
    sel = select(rows)
    sel_runs = runs[json.dumps(sel["prm"])]
    bands = [dict(bin=b, r_lo=R_LO + b * (R_HI - R_LO) / NB, r_hi=R_LO + (b + 1) * (R_HI - R_LO) / NB, n=sum(x["bin"] == b for x in sel_runs),
                  success=sel["band_success"][b]) for b in range(NB)]
    return dict(n=len(trs), seed=seed, v=v, a=a, grid=grid, criterion=f"ok AND max_dev_mm <= {DEV_MAX_MM:g} AND end_err_mm < {END_MAX_MM:g}",
                rows=rows, selected=sel, selected_band_success=bands, selected_runs=sel_runs, transits=trs,
                runtime_s=time.time() - t0, peak_cpu_temp_c=mon.peak, sampling=SAMPLING_NOTE)


def main():
    try:
        os.nice(10)
    except OSError:
        pass
    if "--patch-sampling-note" in sys.argv:           # add the note to the committed JSON without re-running
        patch_sampling_note(os.path.join(OUT, "transit_dls_calibration.json")); return
    r = run(GRID, n=300, seed=21, allow_no_sensor="--allow-no-sensor" in sys.argv)
    os.makedirs(OUT, exist_ok=True)
    json.dump(r, open(os.path.join(OUT, "transit_dls_calibration.json"), "w"), indent=1)
    s = r["selected"]
    print("SELECTED", json.dumps(s["prm"]), f"success {100 * s['success']:.1f} %, median duration {s['dur_med']:.2f} s")
    print("per-band success", [round(b["success"], 3) for b in r["selected_band_success"]])
    print(f"runtime {r['runtime_s']:.0f} s, peak CPU {r['peak_cpu_temp_c']} C")


if __name__ == "__main__":
    main()

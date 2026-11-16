#!/usr/bin/env python3
"""Singularity and manipulability analysis of the greenhouse arm (Modern Robotics Ch. 5). Writes
sim_results/singularity/results.json and figures. Thresholds fixed here BEFORE computing (2026-11-15):
  near-singular        : |sin phi| < 0.2   (same margin used for the Stage A/B targets), i.e. sigma_min/sigma_max small
  approach feasible    : joint-speed demand <= 1 x joint limit at the Pilz LIN speed (0.1 m/s) and acceleration (0.2 m/s^2)
Task space: TCP (x, y, z) + tool pitch theta. Joint order q = (lift d, shoulder q1, elbow q2, pitch q4)."""
import json, math, os, sys
import numpy as np, yaml
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Circle
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); sys.path.insert(0, TOOLS)
from arm_ik import ArmIK, ARM
ik = ArmIK(); WS = os.path.dirname(TOOLS); OUT = os.path.join(WS, "sim_results", "singularity"); os.makedirs(OUT, exist_ok=True)
JL = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
VMAX = np.array([JL[j]["max_velocity"] for j in ARM]); AMAX = np.array([JL[j]["max_acceleration"] for j in ARM])
CART = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config", "pilz_cartesian_limits.yaml")))["cartesian_limits"]
B2 = json.load(open(os.path.join(WS, "sim_results", "stage_b", "b2_plan.json"))); TG = B2["targets"]; SCENE = B2["scene"]
CMP = json.load(open(os.path.join(WS, "sim_results", "comparison", "compare.json")))
BF_BL = np.array([0.0, 0.0, 0.0])
from arm_ik import load_urdf_root
BF_BL = np.array([float(v) for v in next(j for j in load_urdf_root().findall("joint") if j.get("name") == "base_footprint_joint").find("origin").get("xyz").split()])
NEAR = 0.2
OI = dict(blue="#0072B2", red="#D55E00", green="#009E73", orange="#E69F00", purple="#CC79A7", sky="#56B4E9")
plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.3, "axes.spines.top": False, "axes.spines.right": False})


def task(q):
    p, R = ik.fk(q); a = R[:, 2]; return np.array([*p, math.atan2(-a[2], math.hypot(a[0], a[1]))])


def J4(q, h=1e-7):
    """Task Jacobian d(x, y, z, theta)/d(d, q1, q2, q4) by central differences of the exact FK."""
    J = np.zeros((4, 4))
    for k in range(4):
        e = np.zeros(4); e[k] = h; J[:, k] = (task(q + e) - task(q - e)) / (2 * h)
    return J


def J2(q): return J4(q)[:2, 1:3]                          # planar shoulder-elbow block (m/rad)


def b_len(theta):
    v = ik._v(theta); return float(np.hypot(v[0], v[1]))


def sin_phi(q):
    s = [x for x in ik.solve(ik.fk(q)[0], q[3], check_limits=False) if np.allclose(x["q"], q, atol=1e-6)]
    return s[0]["sin_phi"] if s else float("nan")


def ellipse_axes(J):
    U, S, Vt = np.linalg.svd(J); return S, U                 # columns of U: principal directions, S: semi-axes


def main():
    res = {}
    # ---- 1. structure check: det(J4) = det(J2) = a b sin(phi); z and pitch decoupled
    rng = np.random.default_rng(7); lo, hi = ik.limits[:, 0], ik.limits[:, 1]; errs = []; derr = []
    for q in lo + (hi - lo) * rng.random((2000, 4)):
        J = J4(q); sp = sin_phi(q); b = b_len(q[3])
        derr.append(abs(np.linalg.det(J) - ik.a * b * sp)); errs.append(abs(np.linalg.det(J) - np.linalg.det(J2(q))))
    res["structure"] = dict(n=2000, max_abs_det4_minus_det2=float(max(errs)), max_abs_det4_minus_ab_sinphi=float(max(derr)),
                            a=ik.a, b_at_pitch={f"{d:+d}": b_len(math.radians(d)) for d in (-17, 0, 17)})
    # ---- 2. singular set and optimal radius (planar 2R with links a, b(theta))
    rad = {}
    for d in (-17, 0, 17):
        b = b_len(math.radians(d)); rad[f"{d:+d}"] = dict(b=b, r_outer=ik.a + b, r_inner=abs(ik.a - b), r_best=math.hypot(ik.a, b),
                                                          sigma_best=None)
        # at phi = 90 deg the singular values of the 2R Jacobian are known in closed form; computed numerically below
    # ---- 3. workspace map (top view, pitch 0, lift mid) : best-branch sigma_min, condition, weak direction
    xs = np.linspace(-0.35, 0.85, 121); ys = np.linspace(-0.75, 0.75, 151); smin = np.full((len(ys), len(xs)), np.nan); cond = smin.copy()
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            best = None
            for s in ik.solve(np.array([x, y, 0.35]), 0.0):
                S = np.linalg.svd(J2(s["q"]), compute_uv=False)
                if best is None or S[1] > best[1]: best = S
            if best is not None: smin[iy, ix] = best[1]; cond[iy, ix] = best[0] / max(best[1], 1e-12)
    np.savez(os.path.join(OUT, "map.npz"), xs=xs, ys=ys, smin=smin, cond=cond)
    for d in rad:
        b = rad[d]["b"]; q90 = None
        for s in ik.solve(np.array([ik.shoulder_xy[0], ik.shoulder_xy[1] + math.hypot(ik.a, b), 0.35]), math.radians(int(d)), check_limits=False):
            q90 = s["q"]; break
        if q90 is not None:
            S = np.linalg.svd(J2(q90), compute_uv=False); rad[d]["sigma_best"] = [float(S[0]), float(S[1])]
    res["radii"] = rad
    # ---- 4. the 30 cut targets: conditioning, weak direction vs approach, joint-speed demand of the approach
    lin_ok = {m: [bool(r.get("approach", {}).get("found")) for r in CMP[m]["S1"]] for m in ("M3", "M2b.2") if m in CMP}
    rows = []
    for i, t in enumerate(TG):
        qc, qp = np.array(t["q_cut"]), np.array(t["q_pre"])
        J = J4(qc); S, U = ellipse_axes(J2(qc))
        u = np.array(t["cut"]) - np.array(t["pre"]); u /= np.linalg.norm(u)
        weak = U[:, 1]; ang = math.degrees(math.acos(min(1.0, abs(float(weak @ (u[:2] / max(np.linalg.norm(u[:2]), 1e-12)))))))
        qd = np.linalg.solve(J, np.array([*(CART["max_trans_vel"] * u), 0.0])); qdd = np.linalg.solve(J, np.array([*(CART["max_trans_acc"] * u), 0.0]))
        sh = ik.shoulder_xy; r = math.hypot(t["cut"][0] - BF_BL[0] - sh[0], t["cut"][1] - BF_BL[1] - sh[1])
        rows.append(dict(i=i, sin_phi_cut=abs(sin_phi(qc)), sin_phi_pre=abs(sin_phi(qp)), sigma=[float(S[0]), float(S[1])],
                         cond=float(S[0] / S[1]), weak_vs_approach_deg=ang, r_from_shoulder=r,
                         speed_ratio=float(np.max(np.abs(qd) / VMAX)), acc_ratio=float(np.max(np.abs(qdd) / AMAX)),
                         acc_joint=ARM[int(np.argmax(np.abs(qdd) / AMAX))],
                         lin_ok={m: v[i] for m, v in lin_ok.items()}))
    res["targets"] = rows
    # ---- 5. planned paths (hybrid M3): minimum |sin phi| along S1 moves and S2 transitions
    paths = {}
    for m in ("M3", "M2b.2"):
        if m not in CMP: continue
        mins = []
        for r in CMP[m]["S1"] + [dict(move=x) for x in CMP[m]["S2"]]:
            mv = r["move"]
            if mv.get("found"): mins.append(min(abs(sin_phi(np.array(q))) for q in mv["traj"]["Q"]))
        paths[m] = dict(n=len(mins), min_sin_phi=float(min(mins)), below_threshold=int(sum(v < NEAR for v in mins)))
    res["paths"] = paths
    # ---- 6. fix: base placement along the row (the base drives along x; the arm geometry is not changed)
    fix = []
    for t in TG:
        best = None
        for dx in np.arange(-0.30, 0.3001, 0.01):
            ok = True; worst = 1.0
            for key in ("pre", "cut"):
                x = np.array(t[key]) - BF_BL - np.array([dx, 0, 0])
                s = ik.best(x, t["pitch"], seed=np.array(t["q_" + key]), branch=t["branch"])
                if s is None: ok = False; break
                worst = min(worst, abs(s["sin_phi"]))
            if ok and (best is None or worst > best[1]): best = (float(dx), worst)
        fix.append(dict(before=min(abs(sin_phi(np.array(t["q_cut"]))), abs(sin_phi(np.array(t["q_pre"])))),
                        after=best[1] if best else None, dx=best[0] if best else None))
    res["base_fix"] = fix
    json.dump(res, open(os.path.join(OUT, "results.json"), "w"), indent=1)
    figures(res, xs, ys, smin)
    print(json.dumps({k: res[k] for k in ("structure", "radii", "paths")}, indent=1))
    lr = [r for r in rows if not all(r["lin_ok"].values())]
    print("targets near-singular (|sin phi|<0.2):", sum(min(r["sin_phi_cut"], r["sin_phi_pre"]) < NEAR for r in rows),
          "| approach acc ratio >1:", [(r["i"], round(r["acc_ratio"], 2), r["acc_joint"]) for r in rows if r["acc_ratio"] > 1],
          "| LIN failed (M3 or M2b.2):", [(r["i"], round(r["acc_ratio"], 2), round(r["sin_phi_cut"], 2)) for r in lr])
    print("base fix: median |sin phi| before %.3f after %.3f; |dx| median %.2f m" % (np.median([f["before"] for f in fix]),
          np.median([f["after"] for f in fix if f["after"] is not None]), np.median([abs(f["dx"]) for f in fix if f["dx"] is not None])))


def figures(res, xs, ys, smin):
    sh = ik.shoulder_xy + BF_BL[:2]
    fig, ax = plt.subplots(figsize=(7.2, 5.0))
    im = ax.pcolormesh(xs + BF_BL[0], ys + BF_BL[1], smin, shading="auto", cmap="viridis")
    fig.colorbar(im, ax=ax, label="smallest singular value of the shoulder–elbow Jacobian, σ_min [m/rad]")
    for o in SCENE:
        if o["type"] == "cylinder": ax.add_patch(Circle(o["pos"][:2], 0.012, color="#ff7f7f", zorder=3))
    cuts = np.array([t["cut"] for t in TG]); ax.plot(cuts[:, 0], cuts[:, 1], "w^", ms=4, mec="k", mew=0.4, zorder=4, label="cut targets")
    b = res["radii"]["+0"]
    for rr, ls, lab in ((b["r_outer"], "--", "singular: arm straight"), (b["r_best"], ":", "best conditioning (φ = 90°)")):
        ax.add_patch(Circle(sh, rr, fill=False, ls=ls, lw=1.2, ec="w", label=lab))
    # ellipse glyphs: velocity ellipse of the planar block on a coarse grid
    for x in np.arange(-0.2, 0.81, 0.2):
        for y in np.arange(-0.6, 0.61, 0.2):
            sols = ik.solve(np.array([x, y, 0.35]) - BF_BL * [1, 1, 0], 0.0)
            if not sols: continue
            S, U = ellipse_axes(J2(sols[0]["q"])); k = 0.12
            ax.add_patch(Ellipse((x, y), 2 * k * S[0], 2 * k * S[1], angle=math.degrees(math.atan2(U[1, 0], U[0, 0])), fill=False, ec=OI["orange"], lw=1.0))
    ax.plot(*sh, "k+", ms=9); ax.set_aspect("equal"); ax.set_xlabel("x [m] (along the row)"); ax.set_ylabel("y [m] (across the aisle)")
    ax.set_xlim(-0.55, 0.95); ax.set_ylim(-0.75, 0.75); ax.set_title("Horizontal plane, pitch 0 (base_footprint frame)", fontsize=8)
    ax.legend(loc="lower left", fontsize=6.5, framealpha=0.85); fig.tight_layout(); fig.savefig(os.path.join(OUT, "S1_map.png"), dpi=200); plt.close(fig)
    rows = res["targets"]
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.8))
    s = [min(r["sin_phi_cut"], r["sin_phi_pre"]) for r in rows]; a = [r["acc_ratio"] for r in rows]
    fail = [not all(r["lin_ok"].values()) for r in rows]
    axs[0].scatter(s, a, c=[OI["red"] if f else OI["blue"] for f in fail], s=18)
    axs[0].axhline(1.0, color="k", ls="--", lw=0.8); axs[0].axvline(NEAR, color="k", ls=":", lw=0.8)
    axs[0].set_xlabel("|sin φ| at pre-cut / cut (min)"); axs[0].set_ylabel("approach joint-acceleration demand\n[× joint limit]")
    axs[0].set_title("red: Pilz LIN approach failed", fontsize=7.5)
    f = res["base_fix"]; before = [x["before"] for x in f]; after = [x["after"] if x["after"] is not None else np.nan for x in f]
    axs[1].plot(range(len(f)), before, "o", color=OI["red"], ms=3.5, label="as planned"); axs[1].plot(range(len(f)), after, "o", color=OI["green"], ms=3.5, label="base shifted along the row")
    axs[1].axhline(NEAR, color="k", ls=":", lw=0.8); axs[1].set_xlabel("target #"); axs[1].set_ylabel("|sin φ| (min of pre-cut, cut)"); axs[1].legend(fontsize=6.5)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "S2_targets.png"), dpi=200); plt.close(fig)


if __name__ == "__main__" and len(sys.argv) == 1:
    main()


def fixes():
    """Quantify the fixes on the approach: (a) base shifted along the row (dx from base_fix), (b) Pilz LIN scaling factor needed."""
    R = json.load(open(os.path.join(OUT, "results.json"))); out = []
    for t, f, r in zip(TG, R["base_fix"], R["targets"]):
        d = dict(i=r["i"], acc_before=r["acc_ratio"], speed_before=r["speed_ratio"], dx=f["dx"])
        # (b) Pilz scales velocity and acceleration: demand ~ v (speed) and ~ a (acceleration) -> needed factor
        d["lin_scale_needed"] = float(min(1.0, 1.0 / max(r["acc_ratio"], 1e-9), 1.0 / max(r["speed_ratio"], 1e-9)))
        if f["dx"] is not None:
            qs = {}
            for key in ("pre", "cut"):
                x = np.array(t[key]) - BF_BL - np.array([f["dx"], 0, 0]); qs[key] = ik.best(x, t["pitch"], seed=np.array(t["q_" + key]), branch=t["branch"])["q"]
            u = np.array(t["cut"]) - np.array(t["pre"]); u /= np.linalg.norm(u); J = J4(qs["cut"])
            d["acc_after"] = float(np.max(np.abs(np.linalg.solve(J, np.array([*(CART["max_trans_acc"] * u), 0.0]))) / AMAX))
            d["speed_after"] = float(np.max(np.abs(np.linalg.solve(J, np.array([*(CART["max_trans_vel"] * u), 0.0]))) / VMAX))
            d["r_after"] = float(math.hypot(*(np.array(t["cut"][:2]) - BF_BL[:2] - [f["dx"], 0] - ik.shoulder_xy)))
        out.append(d)
    # (c) a well-conditioned ready pose: same lift and pitch, elbow bent so that |sin phi| = 1 (phi = 90 deg)
    beta = math.atan2(ik._v(0.0)[1], ik._v(0.0)[0]); q2 = math.pi / 2 - beta + ik.alpha
    ready = np.array([0.2, 0.0, q2, 0.0]); R["ready_pose"] = dict(q=ready.tolist(), sin_phi=abs(sin_phi(ready)),
                                                                     home_sin_phi=abs(sin_phi(np.array([0.2, 0.0, 0.0, 0.0]))))
    R["approach_fixes"] = out; json.dump(R, open(os.path.join(OUT, "results.json"), "w"), indent=1)
    bad = [d for d in out if d["acc_before"] > 1]
    print("approach acc>1 before:", [(d["i"], round(d["acc_before"], 2)) for d in bad])
    print("after base shift:", [(d["i"], round(d.get("acc_after", float("nan")), 2), round(d["dx"], 2), round(d.get("r_after", 0), 3)) for d in bad])
    print("all targets acc>1 after shift:", sum(d.get("acc_after", 0) > 1 for d in out), "| max acc after %.2f" % max(d.get("acc_after", 0) for d in out))
    print("LIN scaling needed (no base shift):", [(d["i"], round(d["lin_scale_needed"], 2)) for d in bad])
    print("ready pose:", R["ready_pose"])


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "fixes":
    fixes()
if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "figures":
    d = np.load(os.path.join(OUT, "map.npz")); figures(json.load(open(os.path.join(OUT, "results.json"))), d["xs"], d["ys"], d["smin"])

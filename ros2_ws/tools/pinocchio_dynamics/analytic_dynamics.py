#!/usr/bin/env python3
"""Analytic (symbolic) inverse and forward dynamics of the 4-DOF arm with BOTH Newton-Euler and Lagrange
(RULES amendment A3). Parameters = the 4-joint reduced Pinocchio model built from the MJCF (no URDF).

  * joint angles enter as c_i = cos q_i, s_i = sin q_i (polynomial algebra, reduced with s_i^2 + c_i^2 = 1, so all
    trigonometric identities are applied exactly); d/dq_i = -s_i d/dc_i + c_i d/ds_i (chain rule);
  * Lagrange: K = 1/2 qd^T M qd  ->  M = d2K/dqd2, Christoffel symbols -> C qd, g = dP/dq;
  * Newton-Euler: Craig's iterative method (outward w, dw, dv with dv_0 = -g; inward f, n), fully symbolic;
  * forward dynamics: Lagrange qdd = adj(M)/det(M) (tau - h);  NE: Walker-Orin (h = NE(q, qd, 0); M_j = NE(q, 0, e_j), no g);
  * checks V9-V13 against each other and against Pinocchio RNEA / CRBA / ABA.

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    python3 tools/pinocchio_dynamics/analytic_dynamics.py      # -> sim_results/pinocchio_dynamics/analytic_dynamics.json
"""
import json
import math
import os
import sys
import time

import numpy as np
import pinocchio as pin
import sympy as sp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C                                                    # noqa: E402

N = 4
q1 = sp.Symbol("q1")                                                  # lift [m] (prismatic)
c = sp.symbols("c1:5"); s = sp.symbols("s1:5")                       # c[k] = cos q_(k+1); c1, s1 unused (lift is prismatic)
qd = sp.symbols("qd1:5"); qdd = sp.symbols("qdd1:5")
TRIG = [c[1], s[1], c[2], s[2], c[3], s[3]]
CHOP = 1e-13                                                          # float round-off left by exact identities (|coef| below)
TOL = dict(V9=1e-12, V10=1e-10, V11=1e-8, V12=1e-6)                  # RULES A3 [P]
SHOW = 1e-7                                                           # print threshold (largest possible size of a term, SI)


# ---------------------------------------------------------------- algebra helpers
def reduce(e):
    """Expand, apply s_i^2 = 1 - c_i^2 exactly (polynomial remainder) and drop float round-off below CHOP."""
    e = sp.expand(e)
    for i in (1, 2, 3):
        if e.has(s[i]):
            e = sp.expand(sp.rem(sp.Poly(e, s[i]), sp.Poly(s[i]**2 + c[i]**2 - 1, s[i])).as_expr())
    return chop(e)


def chop(e, tol=CHOP):
    e = sp.expand(e)
    if e == 0:
        return sp.Integer(0)
    terms = sp.Add.make_args(e)
    return sp.Add(*[t for t in terms if abs(float(t.as_coeff_Mul()[0])) >= tol])


def D(e, k):
    """d/dq_k of a polynomial in (q1, c_i, s_i)."""
    if k == 0:
        return sp.diff(e, q1)
    return -s[k] * sp.diff(e, c[k]) + c[k] * sp.diff(e, s[k])


def rot(axis, k):
    ck, sk = c[k], s[k]
    if axis == "Z":
        return sp.Matrix([[ck, -sk, 0], [sk, ck, 0], [0, 0, 1]])
    if axis == "Y":
        return sp.Matrix([[ck, 0, sk], [0, 1, 0], [-sk, 0, ck]])
    return sp.Matrix([[1, 0, 0], [0, ck, -sk], [0, sk, ck]])


def unit(axis):
    return sp.Matrix({"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}[axis])


def mat(a):
    return sp.Matrix(np.asarray(a, dtype=float).tolist())


def params(model, mass_scale=None):
    """Per joint: type, axis, placement (R, p in the parent joint frame), mass, COM (joint frame), inertia at the COM."""
    out = []
    for j in range(1, model.njoints):
        X, I = model.jointPlacements[j], model.inertias[j]
        sh = model.joints[j].shortname()                                 # JointModelPZ / RZ / RY
        f = (mass_scale or {}).get(j, 1.0)
        out.append(dict(name=model.names[j], kind="P" if sh[-2] == "P" else "R", axis=sh[-1], Rp=X.rotation.copy(),
                        p=X.translation.copy(), m=float(I.mass) * f, com=I.lever.copy(), Ic=I.inertia.copy() * f))
    return out


# ---------------------------------------------------------------- Lagrange
def lagrange(P, g=9.81):
    R, p = sp.eye(3), sp.zeros(3, 1); Mm = sp.zeros(N, N); pot = sp.Integer(0)
    axes_w = []                                                       # world joint axes (revolute) or None
    for j, L in enumerate(P):
        Rp, pp, z = mat(L["Rp"]), mat(L["p"]), unit(L["axis"])
        if L["kind"] == "P":
            p = p + R * (pp + Rp * z * q1); R = R * Rp; axes_w.append(None)
        else:
            p = p + R * pp; axes_w.append(R * Rp * z); R = R * Rp * rot(L["axis"], j)
        R = R.applyfunc(reduce); p = p.applyfunc(reduce)
        pc = (p + R * mat(L["com"])).applyfunc(reduce)                 # COM in the world
        Jv = sp.Matrix.hstack(*[pc.applyfunc(lambda e: D(e, k)) if k <= j else sp.zeros(3, 1) for k in range(N)])
        Jw = sp.Matrix.hstack(*[axes_w[k] if (k <= j and axes_w[k] is not None) else sp.zeros(3, 1) for k in range(N)])
        Iw = R * mat(L["Ic"]) * R.T
        Mm += L["m"] * Jv.T * Jv + Jw.T * Iw * Jw
        pot += L["m"] * g * pc[2]                                     # P = sum m g z_c
    Mm = Mm.applyfunc(reduce)
    gv = sp.Matrix([reduce(D(pot, k)) for k in range(N)])
    h = sp.zeros(N, 1)                                                # C(q, qd) qd via Christoffel symbols
    dM = [[[D(Mm[a, b], k) for k in range(N)] for b in range(N)] for a in range(N)]
    for k in range(N):
        acc = 0
        for i in range(N):
            for j in range(N):
                acc += sp.Rational(1, 2) * (dM[k][j][i] + dM[k][i][j] - dM[i][j][k]) * qd[i] * qd[j]
        h[k] = reduce(acc)
    tau = (Mm * sp.Matrix(qdd) + h + gv).applyfunc(reduce)
    return dict(M=Mm, h=h, g=gv, tau=tau, P=reduce(pot))


# ---------------------------------------------------------------- Newton-Euler (Craig, iterative)
def newton_euler(P, qd_v, qdd_v, g=9.81):
    w, dw, dv = sp.zeros(3, 1), sp.zeros(3, 1), sp.Matrix([0, 0, g])  # dv_0 = -gravity (Craig's trick)
    frames = []
    for j, L in enumerate(P):
        Rp, pp, z = mat(L["Rp"]), mat(L["p"]), unit(L["axis"])
        if L["kind"] == "P":
            Rr, Pp = Rp, pp + Rp * z * q1
        else:
            Rr, Pp = Rp * rot(L["axis"], j), pp
        Rt = Rr.T
        if L["kind"] == "R":
            w_n = Rt * w + qd_v[j] * z
            dw_n = Rt * dw + (Rt * w).cross(qd_v[j] * z) + qdd_v[j] * z
            dv_n = Rt * (dw.cross(Pp) + w.cross(w.cross(Pp)) + dv)
        else:
            w_n, dw_n = Rt * w, Rt * dw
            dv_n = Rt * (dw.cross(Pp) + w.cross(w.cross(Pp)) + dv) + 2 * w_n.cross(qd_v[j] * z) + qdd_v[j] * z
        w, dw, dv = w_n.applyfunc(reduce), dw_n.applyfunc(reduce), dv_n.applyfunc(reduce)
        cm, Ic = mat(L["com"]), mat(L["Ic"])
        dvc = dw.cross(cm) + w.cross(w.cross(cm)) + dv
        F = (L["m"] * dvc).applyfunc(reduce); Nn = (Ic * dw + w.cross(Ic * w)).applyfunc(reduce)
        frames.append(dict(R=Rr, P=Pp, F=F, N=Nn, z=z, cm=cm, kind=L["kind"]))
    f, n = sp.zeros(3, 1), sp.zeros(3, 1); tau = [0] * N
    for j in reversed(range(N)):
        fr = frames[j]
        if j + 1 < N:
            Rn, Pn = frames[j + 1]["R"], frames[j + 1]["P"]
            f_new = Rn * f + fr["F"]
            n_new = fr["N"] + Rn * n + fr["cm"].cross(fr["F"]) + Pn.cross(Rn * f)
        else:
            f_new, n_new = fr["F"], fr["N"] + fr["cm"].cross(fr["F"])
        f, n = f_new.applyfunc(reduce), n_new.applyfunc(reduce)
        tau[j] = reduce((f if fr["kind"] == "P" else n).dot(fr["z"]))
    return sp.Matrix(tau)


def walker_orin(P):
    """NE forward dynamics ingredients: h = NE(q, qd, 0) with gravity; column j of M = NE(q, 0, e_j) without gravity."""
    z4 = [0] * N
    h = newton_euler(P, qd, z4)
    cols = [newton_euler(P, z4, [1 if k == j else 0 for k in range(N)], g=0.0) for j in range(N)]
    return sp.Matrix.hstack(*cols), h


# ---------------------------------------------------------------- numeric evaluation
ARGS = [q1, c[1], s[1], c[2], s[2], c[3], s[3], *qd, *qdd]


def numf(expr):
    f = sp.lambdify(ARGS, expr, "numpy"); shape = tuple(getattr(expr, "shape", ()))
    def call(q, v=np.zeros(N), a=np.zeros(N)):
        r = np.array(f(q[0], math.cos(q[1]), math.sin(q[1]), math.cos(q[2]), math.sin(q[2]), math.cos(q[3]), math.sin(q[3]), *v, *a), dtype=float)
        return r.reshape(-1) if shape[1:] == (1,) else r.reshape(shape)
    return call


def max_coef(e):
    e = sp.expand(e)
    return 0.0 if e == 0 else max(abs(float(t.as_coeff_Mul()[0])) for t in sp.Add.make_args(e))


# ---------------------------------------------------------------- printing (mathtext lines for the PDF)
def term_bound(mono, vmax, amax):
    """Largest possible size of a monomial: |trig| <= 1, |q1| <= 0.42, |qd_i| <= vmax_i, |qdd_i| <= amax_i."""
    b = 1.0
    for sym, pw in mono.as_powers_dict().items():
        if sym == q1:
            b *= 0.42**pw
        elif sym in qd:
            b *= vmax[qd.index(sym)]**pw
        elif sym in qdd:
            b *= amax[qdd.index(sym)]**pw
    return b


def tex_sym(sym):
    n = str(sym)
    if n.startswith("qdd"):
        return r"\ddot{q}_{%s}" % n[3:]
    if n.startswith("qd"):
        return r"\dot{q}_{%s}" % n[2:]
    if n == "q1":
        return "q_{1}"
    return "%s_{%s}" % (n[0], n[1:])                                  # c2 = cos q_2 (index = joint number)


def tex_mono(mono):
    parts = []
    rank = lambda n: (0 if n[0] in "cs" else 1 if n == "q1" else 3 if n.startswith("qdd") else 2, n)   # trig, q1, qd, qdd
    for sym, pw in sorted(mono.as_powers_dict().items(), key=lambda kv: rank(str(kv[0]))):
        parts.append(tex_sym(sym) + ("^{%d}" % pw if pw != 1 else ""))
    return "".join(parts)


def fmt_coef(x):
    return f"{x:.4g}".replace("e-0", "e-").replace("e+0", "e+")


def tex_lines(name, e, vmax, amax, per_line=4, rel=None):
    """Terms of e (largest first) as mathtext lines; terms whose largest possible size < SHOW (or < rel x the largest term,
    for quantities without a torque scale such as det M) are dropped from the print only."""
    e = sp.expand(e)
    terms = []
    for t in ([] if e == 0 else sp.Add.make_args(e)):
        co, mono = t.as_coeff_Mul()
        b = abs(float(co)) * term_bound(mono, vmax, amax)
        terms.append((b, float(co), mono))
    if terms:
        floor = rel * max(t_[0] for t_ in terms) if rel else SHOW
        terms = [t_ for t_ in terms if t_[0] >= floor]
    dropped = (0 if e == 0 else len(sp.Add.make_args(e))) - len(terms)
    terms.sort(key=lambda x: -x[0])
    if not terms:
        return [name + " = 0"], dropped
    pieces = []
    for k, (b, co, mono) in enumerate(terms):
        sgn = "-" if co < 0 else ("+" if k else "")
        m = tex_mono(mono) if mono != 1 else ""
        pieces.append(f"{sgn}{fmt_coef(abs(co))}" + (r"\,%s" % m if m else ""))
    lines = []
    for k in range(0, len(pieces), per_line):
        lines.append(("%s = " % name if k == 0 else r"\qquad ") + " ".join(pieces[k:k + per_line]))
    return lines, dropped


# ---------------------------------------------------------------- main
def main():
    t0 = time.time()
    full, red = C.load_arm(); d = red.createData()
    P = params(red)
    vmax, amax = C.limits()
    L = lagrange(P); tL = time.time() - t0
    tau_NE = newton_euler(P, qd, qdd); tN = time.time() - t0 - tL
    M_NE, h_NE = walker_orin(P)
    # forward dynamics, closed form: qdd = adj(M) (tau - h - g) / det(M)
    detM = reduce(L["M"].det(method="berkowitz")); adjM = L["M"].adjugate(method="berkowitz").applyfunc(reduce)
    # ---- V9: NE == Lagrange, symbolically (after the same exact reduction)
    v9 = max(max(max_coef(tau_NE[k] - L["tau"][k]) for k in range(N)),
             max(max_coef(M_NE[a, b] - L["M"][a, b]) for a in range(N) for b in range(N)),
             max(max_coef(h_NE[k] - (L["h"][k] + L["g"][k])) for k in range(N)))
    # ---- numeric functions
    fM, fh, fg, ftL, ftN = numf(L["M"]), numf(L["h"]), numf(L["g"]), numf(L["tau"]), numf(tau_NE)
    fMN, fhN, fdet, fadj = numf(M_NE), numf(h_NE), numf(detM), numf(adjM)
    tau_sym = sp.symbols("tau1:5")

    def fd_L(q, v, tau):
        return fadj(q) @ (tau - fh(q, v) - fg(q)) / float(fdet(q))

    def fd_NE(q, v, tau):
        return np.linalg.solve(fMN(q), tau - fhN(q, v))

    rng = np.random.default_rng(C.SEED + 3)
    lo, hi = red.lowerPositionLimit, red.upperPositionLimit
    v10 = v11 = 0.0; n_s = 2000
    for _ in range(n_s):
        q = rng.uniform(lo, hi); v = rng.uniform(-vmax, vmax); a = rng.uniform(-3 * amax, 3 * amax)
        tp = pin.rnea(red, d, q, v, a); Mp = pin.crba(red, d, q); Mp = np.triu(Mp) + np.triu(Mp, 1).T
        v10 = max(v10, np.abs(ftL(q, v, a) - tp).max(), np.abs(ftN(q, v, a) - tp).max(), np.abs(fM(q) - Mp).max())
        tau = rng.uniform(-np.array([20, 1.5, 1.5, 1.2]), np.array([20, 1.5, 1.5, 1.2]))
        ap = pin.aba(red, d, q, v, tau)
        v11 = max(v11, np.abs(fd_L(q, v, tau) - ap).max(), np.abs(fd_NE(q, v, tau) - ap).max())
    # ---- V12: integrate the analytic forward dynamics, driven by the analytic inverse-dynamics torque (target 11)
    R = json.load(open(os.path.join(C.OUT, "results.json"))); tg = R["targets"][11]
    qc = np.array(tg["q_cut"]); T = tg["T"]; dt = 1e-3

    def plan(t):
        sN = min(max(t / T, 0.0), 1.0); dq = qc - C.HOME
        return (C.HOME + dq * (10 * sN**3 - 15 * sN**4 + 6 * sN**5), dq * (30 * sN**2 - 60 * sN**3 + 30 * sN**4) / T,
                dq * (60 * sN - 180 * sN**2 + 120 * sN**3) / T**2)

    def tau_of(t):
        qq, vv, aa = plan(t); return ftL(qq, vv, aa)

    f = lambda t, x: np.concatenate([x[N:], fd_L(x[:N], x[N:], tau_of(t))])

    def simulate(dt_):
        """Open-loop RK4 integration of the analytic forward dynamics under the analytic inverse-dynamics torque."""
        x = np.concatenate([C.HOME, np.zeros(N)]); ts, err, sim, ref = [0.0], [0.0], [x[:N].copy()], [C.HOME.copy()]
        for k in range(int(round(T / dt_))):
            t = k * dt_
            k1 = f(t, x); k2 = f(t + dt_ / 2, x + dt_ / 2 * k1); k3 = f(t + dt_ / 2, x + dt_ / 2 * k2); k4 = f(t + dt_, x + dt_ * k3)
            x = x + dt_ / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            qp = plan(t + dt_)[0]; ts.append(t + dt_); sim.append(x[:N].copy()); ref.append(qp); err.append(float(np.abs(x[:N] - qp).max()))
        return np.array(ts), np.array(sim), np.array(ref), np.array(err)

    ts, sim, ref, err = simulate(dt); v12 = float(err.max())                   # original V12 (1 ms), verdict kept (A4)
    # ---- amendment A4: V12b (0.25 ms) and V12c (convergence order over 2, 1, 0.5 ms)
    conv = {}
    for dt_ in (2e-3, 1e-3, 5e-4, 2.5e-4):
        r_ = simulate(dt_); conv[dt_] = r_
    ts, sim, ref, err = conv[2.5e-4]; dt = 2.5e-4; v12b = float(err.max())
    e_end = {k: float(v[3].max()) for k, v in conv.items()}
    orders = [math.log2(e_end[a_] / e_end[b_]) for a_, b_ in ((2e-3, 1e-3), (1e-3, 5e-4))]
    err_curves = {f"{k * 1e3:g} ms": v[3][::max(1, int(round(0.02 / k)))].tolist() for k, v in conv.items()}
    t_curves = {f"{k * 1e3:g} ms": v[0][::max(1, int(round(0.02 / k)))].tolist() for k, v in conv.items()}
    # open-loop gravity instability of the wrist pitch along the move: d(qdd4)/d(q4) with the torque frozen
    lam = []
    for sN in np.linspace(0, 1, 21):
        qq, vv, aa = plan(sN * T); tq = ftL(qq, vv, aa); qp_ = qq.copy(); qp_[3] += 1e-6
        k44 = (fd_L(qp_, vv, tq)[3] - fd_L(qq, vv, tq)[3]) / 1e-6; lam.append(math.sqrt(k44) if k44 > 0 else 0.0)
    # ---- V13 positive control: elbow link mass +1 % must fail V10
    Lpc = lagrange(params(red, {3: 1.01})); ftpc = numf(Lpc["tau"]); v13 = 0.0
    for _ in range(200):
        q = rng.uniform(lo, hi); v = rng.uniform(-vmax, vmax); a = rng.uniform(-3 * amax, 3 * amax)
        v13 = max(v13, np.abs(ftpc(q, v, a) - pin.rnea(red, d, q, v, a)).max())
    # ---- printable closed forms
    pr = {}
    for a_ in range(N):
        for b_ in range(a_, N):
            pr[f"M{a_ + 1}{b_ + 1}"] = tex_lines("M_{%d%d}" % (a_ + 1, b_ + 1), L["M"][a_, b_], vmax, amax)
    for k in range(N):
        pr[f"h{k + 1}"] = tex_lines("h_{%d}" % (k + 1), L["h"][k], vmax, amax, per_line=4)
        pr[f"g{k + 1}"] = tex_lines("g_{%d}" % (k + 1), L["g"][k], vmax, amax)
        pr[f"tauNE{k + 1}"] = tex_lines(r"\tau_{%d}" % (k + 1), tau_NE[k], vmax, amax, per_line=4)
    pr["det"] = tex_lines(r"\det M", detM, vmax, amax, per_line=4, rel=1e-3)
    nterms = {k: len(sp.Add.make_args(sp.expand(v))) for k, v in
              (("tau_L_%d" % (k + 1), L["tau"][k]) for k in range(N))}
    nterms.update({"tau_NE_%d" % (k + 1): len(sp.Add.make_args(sp.expand(tau_NE[k]))) for k in range(N)})
    nterms["detM"] = len(sp.Add.make_args(detM)); nterms["adjM_total"] = sum(len(sp.Add.make_args(sp.expand(e))) for e in adjM)
    out = dict(
        meta=dict(sympy=sp.__version__, pinocchio=pin.__version__, mjcf_sha256=C.sha256(C.MJCF), notation="c_i = cos q_i, s_i = sin q_i; q_1 = lift [m]",
                  derive_seconds=dict(lagrange=tL, newton_euler=tN, total=time.time() - t0), print_threshold=SHOW, chop=CHOP),
        params=[dict(name=Lp["name"], kind=Lp["kind"], axis=Lp["axis"], m=Lp["m"], p=Lp["p"].tolist(), com=Lp["com"].tolist(),
                     Ic=Lp["Ic"].tolist(), Rp=Lp["Rp"].tolist()) for Lp in P],
        expr=dict(M=[[str(L["M"][a_, b_]) for b_ in range(N)] for a_ in range(N)], h=[str(e) for e in L["h"]], g=[str(e) for e in L["g"]],
                  tau_L=[str(e) for e in L["tau"]], tau_NE=[str(e) for e in tau_NE], P=str(L["P"]), detM=str(detM),
                  adjM=[[str(adjM[a_, b_]) for b_ in range(N)] for a_ in range(N)]),
        nterms=nterms, tex=pr,
        checks=dict(
            V9=dict(name="Newton-Euler = Lagrange, symbolically (tau, M, h+g): largest coefficient of the difference", max=float(v9), tol=TOL["V9"], passed=bool(v9 <= TOL["V9"])),
            V10=dict(name="analytic tau (L and NE) = pin.rnea, analytic M = pin.crba", max=float(v10), tol=TOL["V10"], n=n_s, passed=bool(v10 <= TOL["V10"])),
            V11=dict(name="analytic forward dynamics (L: adj/det, NE: Walker-Orin) = pin.aba", max=float(v11), tol=TOL["V11"], n=n_s, passed=bool(v11 <= TOL["V11"])),
            V12=dict(name="RK4 (1 ms) open-loop simulation follows the planned move (target 11) - superseded by A4", max=float(v12), tol=TOL["V12"],
                     passed=bool(v12 <= TOL["V12"]), superseded="A4: open-loop wrist is gravity-unstable; counts as reported only"),
            V12b=dict(name="A4: same simulation with 0.25 ms RK4 steps", max=v12b, tol=TOL["V12"], passed=bool(v12b <= TOL["V12"])),
            V12c=dict(name="A4: RK4 convergence order of the simulation error (2 -> 1 -> 0.5 ms), must be 3.5-4.5", max=float(min(orders)),
                      tol=3.5, orders=orders, passed=bool(all(3.5 <= o_ <= 4.5 for o_ in orders))),
            V13=dict(name="positive control: elbow mass +1 % must fail V10", max=float(v13), tol=TOL["V10"], passed=bool(v13 > TOL["V10"]))),
        sim=dict(target=11, T=T, dt=dt, t=ts[::80].tolist(), q_sim=sim[::80].tolist(), q_ref=ref[::80].tolist(), err=err[::80].tolist(),
                 err_curves=err_curves, t_curves=t_curves, err_end=e_end, orders=orders,
                 wrist_lambda=dict(min=float(min(lam)), max=float(max(lam)), e_fold_s=float(1 / max(lam)) if max(lam) > 0 else None)))
    out["all_valid"] = all(v["passed"] for k, v in out["checks"].items() if "superseded" not in v)
    json.dump(out, open(os.path.join(C.OUT, "analytic_dynamics.json"), "w"), indent=1)
    for k, v in out["checks"].items():
        print(k, f"{v['max']:.3g}", "PASS" if v["passed"] else "FAIL")
    print("terms:", nterms, "| derive s:", {k: round(v, 1) for k, v in out["meta"]["derive_seconds"].items()})


if __name__ == "__main__":
    main()

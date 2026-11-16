#!/usr/bin/env python3
"""Drive, differential, motor, Ackermann/steering sizing and the headland row-change check.
Inputs: tools/mass_model.json (calibrated masses) + CAD geometry. Prints a markdown report (stdout).
Usage: drivetrain_sizing.py [--no-planner]
"""
import sys, os, json, math, heapq
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MM = json.load(open(os.path.join(HERE, "mass_model.json")))
g = 9.81
out = []
def P(s=""): out.append(s)

# ------------------------------------------------------------------ vehicle data (CAD)
L = 0.390            # wheelbase (rear axle x=-0.20 -> kingpins x=+0.19)
w_k = 0.280          # kingpin track
T_r = 0.440          # rear track (tyre mid-planes)
e_s = 0.079          # scrub radius: kingpin (y=0.140) to front wheel mid-plane (y=0.219)
r_w = 0.103          # wheel radius
B_t = 0.050          # tyre width
M_e = 35.6           # empty (calibrated)
V_liq = 4 * MM["_tanks"]["cap_l"]          # L
M_f = M_e + V_liq * 1.0                    # full (water density)
# COM from the generated URDF (check_mass_urdf.py, q=0): rear-axle/ground frame
X_e, H_e = 0.1670, 0.3167
X_f, H_f = 0.1112, 0.3332
theta = math.radians(5.0)

P("## Drive train sizing (one rear motor + open bevel differential)\n")
P(f"Masses: empty **{M_e:.1f} kg** (calibrated), full **{M_f:.1f} kg** (4 x {MM['_tanks']['cap_l']:.0f} L = {V_liq:.0f} L liquid, ρ = 1000 kg/m³, ASSUMED tank size).")
P(f"COM from the rear axle (URDF, q = 0): empty X = {X_e*1e3:.0f} mm, H = {H_e*1e3:.0f} mm; full X = {X_f*1e3:.0f} mm, H = {H_f*1e3:.0f} mm.\n")

# ------------------------------------------------------------------ tractive demand
Crr_lo, Crr_hi = 0.08, 0.15     # rolling resistance, small hard-rubber wheel on agricultural soil (see text)
a_acc = 0.2 / 0.5               # 0 -> 0.2 m/s in 0.5 s
k_rot = 1.05                    # rotating-mass factor (wheels, gears)
m_cable = 25 * 0.14             # 25 m of 2 x 6 mm2 cable, ~0.14 kg/m (Cu 2 x 53.8 g/m + sheath)
mu_cable = 0.5
F_cable = mu_cable * m_cable * g  # worst case: whole cable dragged on the ground
rows = []
for tag, M in (("empty", M_e), ("full", M_f)):
    for Crr in (Crr_lo, Crr_hi):
        Fg = M * g * math.sin(theta); Fr = Crr * M * g * math.cos(theta); Fa = k_rot * M * a_acc
        rows.append((tag, Crr, Fg, Fr, Fa, F_cable, Fg + Fr + Fa + F_cable))
P("Tractive force on a 5° slope while accelerating 0 → 0.2 m/s in 0.5 s (a = 0.4 m/s²), plus the supply cable dragged:\n")
P("F = M·g·sinθ + C_rr·M·g·cosθ + k_rot·M·a + F_cable,  F_cable = μ·m_cable·g = 0.5 × (25 m × 0.14 kg/m) × 9.81 = %.1f N\n" % F_cable)
P("| load | C_rr | grade [N] | rolling [N] | accel. [N] | cable [N] | **total F [N]** | axle torque F·r [N·m] |\n|---|---|---|---|---|---|---|---|")
for tag, Crr, Fg, Fr, Fa, Fc, F in rows:
    P(f"| {tag} | {Crr} | {Fg:.1f} | {Fr:.1f} | {Fa:.1f} | {Fc:.1f} | **{F:.1f}** | {F*r_w:.2f} |")
F_worst = rows[-1][-1]

# traction limit on the driven rear axle (climbing, accelerating: load moves to the rear)
P("\nTraction limit of the rear (driven) axle, climbing 5° and accelerating (load transfer to the rear):\n")
P("N_r = M·g·(cosθ·(L − X)/L + sinθ·H/L) + M·a·H/L,   F_trac = μ·N_r  (open differential: equal torque split, equal loads)\n")
P("| load | N_rear [N] | μ = 0.3 | μ = 0.4 | μ = 0.5 | demand (C_rr 0.08 / 0.15) | verdict |\n|---|---|---|---|---|---|---|")
trac = {}
for tag, M, X, H in (("empty", M_e, X_e, H_e), ("full", M_f, X_f, H_f)):
    Nr = M * g * (math.cos(theta) * (L - X) / L + math.sin(theta) * H / L) + M * a_acc * H / L
    d_lo = [r for r in rows if r[0] == tag and r[1] == Crr_lo][0][-1]; d_hi = [r for r in rows if r[0] == tag and r[1] == Crr_hi][0][-1]
    trac[tag] = Nr
    v = "OK at μ ≥ %.2f (C_rr 0.08) / μ ≥ %.2f (C_rr 0.15)" % (d_lo / Nr, d_hi / Nr)
    P(f"| {tag} | {Nr:.0f} | {0.3*Nr:.0f} | {0.4*Nr:.0f} | {0.5*Nr:.0f} | {d_lo:.0f} / {d_hi:.0f} | {v} |")
P("\n**Traction, not motor torque, is the binding limit.** The EMPTY robot is the critical case (less load on the driven rear axle): "
  "on a 5° slope with C_rr = 0.15 it needs μ ≥ 0.49, i.e. it can slip on wet soil. Also, with full tanks on wet soil (μ = 0.3) and C_rr = 0.15 the demand "
  f"({F_worst:.0f} N) exceeds the rear-axle traction ({0.3*trac['full']:.0f} N). Remedies: keep C_rr low (wider/pneumatic tyres), avoid dragging the "
  "cable (overhead festoon or reel), limit acceleration on slopes, or carry less liquid on slopes. The paper in the project root sized to the "
  "same slip criterion (T ≤ μ·F_r·r, μ_max = 0.5).\n")

# ------------------------------------------------------------------ design torque & speed
SF = 1.3
T_axle_dem = SF * F_worst * r_w
T_axle_slip = 0.5 * trac["full"] * r_w
T_axle = max(T_axle_dem, T_axle_slip)
v_max = 0.30                                  # design top speed (nominal 0.2 m/s, 50 % margin)
n_w = v_max / r_w * 60 / (2 * math.pi)
P(f"Design axle torque (sum of both wheels): max(SF {SF} × worst demand × r, slip torque at μ = 0.5) = max({T_axle_dem:.1f}, {T_axle_slip:.1f}) = **{T_axle:.1f} N·m**; "
  f"design top speed {v_max} m/s → wheel speed **{n_w:.1f} rpm** (nominal 0.2 m/s → {0.2/r_w*60/(2*math.pi):.1f} rpm).\n")

# ------------------------------------------------------------------ bevel final drive + differential (ISO 10300 / DIN 3991 simplified)
P("### Bevel final drive (pinion → ring/carrier) and differential gears\n")
P("Straight bevel gears, Σ = 90°, steel 42CrMo4 QT (σ_Flim ≈ 300 MPa) or case-hardened 16MnCr5 (σ_Flim ≈ 430 MPa). Tooth-root bending per the "
  "ISO 10300/DIN 3991 virtual-cylindrical-gear method, simplified:\n")
P("σ_F = F_mt/(b·m_mn) · Y_FS · Y_ε · K_A·K_v·K_Fβ ;   σ_FP = σ_Flim·Y_ST/S_Fmin (Y_ST = 2.0, S_Fmin = 1.4) ;   "
  "F_mt = 2T/d_m ;  m_m = m_e(1 − 0.5·b/R_e) ;  R_e = 0.5·m_e·√(z1²+z2²) ;  b ≤ R_e/3 ;  z_v = z/cosδ\n")
K_A, K_v, K_Fb = 1.5, 1.05, 1.5     # shock (soil, stall), low speed, 'neither member straddle-mounted' (AGMA 2003 K_mb ~1.5)
def bevel(name, z1, z2, m_e, b, T1, YFS):
    d1, d2 = 90 - 0, 0
    dl1 = math.atan(z1 / z2)
    Re = 0.5 * m_e * math.hypot(z1, z2)
    mm_ = m_e * (1 - 0.5 * b / Re)
    dm1 = mm_ * z1
    Fmt = 2 * T1 / (dm1 / 1000)
    zv1 = z1 / math.cos(dl1)
    eps = 1.4; Ye = 0.25 + 0.75 / eps
    sF = Fmt / (b * mm_) * YFS * Ye * K_A * K_v * K_Fb
    res = dict(name=name, z1=z1, z2=z2, m_e=m_e, b=b, Re=Re, mm=mm_, dm1=dm1, Fmt=Fmt, zv1=zv1, sF=sF,
               SF_QT=300 * 2 / 1.4 / sF * 1.4 / 1.4, d_e2=m_e * z2, T1=T1)
    res["SF_QT"] = 300 * 2.0 / sF      # safety vs σ_FE = 2·σ_Flim (compare with S_Fmin = 1.4)
    res["SF_CH"] = 430 * 2.0 / sF
    return res
i_fd = 3.0; eta_fd = 0.95
T_pinion = T_axle / (i_fd * eta_fd)
g1 = bevel("final drive pinion z12 / ring z36", 12, 36, 2.5, 12, T_pinion, 4.5)        # pinion x = +0.3 profile shift
T_side = T_axle / 2
g2 = bevel("diff spider z10 / side gear z16 (2 spiders)", 10, 16, 2.5, 7, T_side / 2 * 10 / 16, 4.6)  # per spider mesh
P("| gear set | z1/z2 | m_e [mm] | b [mm] | R_e [mm] | m_m [mm] | d_m1 [mm] | z_v1 | T1 [N·m] | F_mt [N] | σ_F [MPa] | S_F (42CrMo4 QT) | S_F (16MnCr5 CH) |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|")
for G in (g1, g2):
    P(f"| {G['name']} | {G['z1']}/{G['z2']} | {G['m_e']} | {G['b']} | {G['Re']:.1f} | {G['mm']:.2f} | {G['dm1']:.1f} | {G['zv1']:.1f} | {G['T1']:.2f} | {G['Fmt']:.0f} | "
      f"{G['sF']:.0f} | {G['SF_QT']:.2f} | {G['SF_CH']:.2f} |")
P(f"\nFactors: K_A = {K_A}, K_v = {K_v}, K_Fβ = {K_Fb}, Y_ε = 0.79 (ε_α ≈ 1.4), Y_FS = 4.5 (pinion z_v ≈ 12.6 with x = +0.3 to avoid undercut) / 4.6 (spider). "
  "S_F = σ_FE/σ_F with σ_FE = 2·σ_Flim; required S_F ≥ 1.4 (ISO 6336 recommended minimum).\n")
P(f"- **Final drive ratio i = {i_fd:.0f}** (pinion 12 T / ring 36 T, m = 2.5, b = 12 mm, ring d_e = {g1['d_e2']:.0f} mm; fits inside the CAD ring-gear envelope Ø110 mm).")
P(f"- Differential: 2 spider gears 10 T + 2 side gears 16 T, m = 2.5, b = 7 mm; each side gear carries T_axle/2 = {T_side:.1f} N·m.")
P(f"- Half-shafts: τ = 16·K_A·T/(π·d³) ≤ 60 MPa (C45) → d ≥ {1000*(16*K_A*T_side/(math.pi*60e6))**(1/3):.1f} mm; the CAD shafts (Ø25) are ample.\n")

# differential mass from gear volumes + housing
def disc(d_out, d_in, b): return math.pi / 4 * (d_out ** 2 - d_in ** 2) * b * 1e-9
st, al = 7850, 2700
parts = [("ring gear z36 (annulus Ø92/Ø50 × 15)", disc(92, 50, 15) * st),
         ("pinion z12 + shaft (Ø32×15 + Ø12×60)", (disc(32, 0, 15) + disc(12, 0, 60)) * st),
         ("2 side gears z16 (Ø42×10 + hub Ø20×15)", 2 * (disc(42, 0, 10) + disc(20, 0, 15)) * st),
         ("2 spider gears z10 (Ø27×8)", 2 * disc(27, 10, 8) * st),
         ("cross pin Ø10×60", disc(10, 0, 60) * st),
         ("carrier/case (Al, CAD centre body 70 cm³)", 70e-6 * al),
         ("housing (Al, CAD shell 289 cm³)", 289e-6 * al),
         ("4 × 6004 bearings + grease", 4 * 0.069 + 0.05)]
P("Differential mass (gear volumes + housing):\n\n| part | mass [kg] |\n|---|---|")
for n, m in parts: P(f"| {n} | {m:.3f} |")
m_diff = sum(m for _, m in parts)
P(f"| **total** | **{m_diff:.2f}** |\n")

# ------------------------------------------------------------------ motor
T_mot = T_pinion
n_mot = n_w * i_fd
P("### Drive motor\n")
P(f"Motor (gearmotor output) operating point = axle demand / (i·η): **{T_mot:.1f} N·m at {n_mot:.0f} rpm** "
  f"(P_out = {T_mot*n_mot*2*math.pi/60:.0f} W). Nominal cruise (0.2 m/s, flat, empty, C_rr 0.08, cable dragged): "
  f"{(0.08*M_e*g + F_cable)*r_w/(i_fd*eta_fd):.2f} N·m at {0.2/r_w*60/(2*math.pi)*i_fd:.0f} rpm.\n")
P("**Choice: 12 V brushed DC planetary gearmotor with encoder**, rated ≥ 7 N·m continuous at ≥ 85 rpm output (≈ 60 W out, ~100 W in, "
  "class of 57 mm planetary gearmotors; ~1.2 kg), driven by the BTS7960 already in the architecture. Closed loop (encoder) keeps the "
  "speed under varying soil load; a stall is detected by current. The spreadsheet's NEMA 23 (3 N·m, 1:1) does NOT fit a single-motor "
  "differential: 3 N·m × i 3 × 0.95 = 8.6 N·m < %.0f N·m needed, and a stepper loses steps silently.\n" % T_axle)
P("Supply check (12 V / 33 A over 25 m of 2 × 6 mm² copper): R_loop = 0.0172 Ω·mm²/m × 50 m / 6 mm² = 0.143 Ω → at 25 A (drive 9 A + lift "
  "NEMA 23 ~4 A + 3 arm steppers ~3 A + steering ~1.5 A + pump ~5 A + Jetson/Pi ~2.5 A) the drop is **3.6 V (30 %)**. Use 24 V (or 48 V with a DC-DC on "
  "the robot) or 16 mm² cable; at 12 V the robot sees ~8.4 V under load.\n")

# ------------------------------------------------------------------ Ackermann
P("## Ackermann steering\n")
d_i = math.radians(20.0)
cot_o = 1 / math.tan(d_i) + w_k / L
d_o = math.atan(1 / cot_o)
R_c = L / math.tan(d_i) + w_k / 2          # rear-axle centre radius
R_bic = math.degrees(math.atan(L / R_c))
P(f"Ideal Ackermann: cot δ_o − cot δ_i = w/L = {w_k}/{L} = {w_k/L:.3f}. At δ_i = 20°: cot δ_o = {cot_o:.3f} → **δ_o = {math.degrees(d_o):.2f}°** "
  f"(equivalent bicycle angle {R_bic:.2f}°).")
corner = math.hypot(0.55, R_c + 0.255)
P(f"Minimum turning radius (rear-axle centre) R = L/tan δ_i + w/2 = **{R_c:.3f} m**; outer front wheel contact "
  f"{math.hypot(L, R_c + 0.2195):.2f} m; outer front body corner (0.55 m ahead of the axle, 0.255 m out) {corner:.2f} m → kerb-to-kerb "
  f"turning circle ≈ {2*corner:.2f} m.\n")

# trapezoid check
def trapezoid_error(a, beta, w=w_k):
    """4-bar trapezoid: arms length a at angle beta (from the longitudinal axis, pointing inward to the rear); tie rod length l."""
    l = w - 2 * a * math.sin(beta)
    res = []
    for di_deg in np.linspace(0.5, 20, 40):
        di = math.radians(di_deg)
        # inner wheel (left, turning left): arm rotates by +di; coordinates with kingpins at (0, ±w/2)
        A = np.array([-a * math.cos(beta + di), w / 2 - a * math.sin(beta + di)])   # left arm tip
        # right arm tip on circle radius a about (0, -w/2) with |B - A| = l, solve
        best = None
        for do in np.linspace(0, math.radians(30), 3001):
            Bp = np.array([-a * math.cos(beta - do), -w / 2 + a * math.sin(beta - do)])
            err = abs(np.linalg.norm(Bp - A) - l)
            if best is None or err < best[0]: best = (err, do)
        do_ideal = math.atan(1 / (1 / math.tan(di) + w / L))
        res.append((di_deg, math.degrees(best[1]), math.degrees(do_ideal)))
    return l, res
beta_ack = math.atan(w_k / 2 / L)
P(f"Steering-arm angle for the classical trapezoid (arm lines meet at the rear-axle centre): β = atan((w/2)/L) = **{math.degrees(beta_ack):.1f}°**.")
P("Outer-wheel error of a trapezoid with arm length a = 60 mm (CAD knuckle arm length) vs ideal Ackermann:\n")
P("| β | tie rod l [mm] | δ_o error at δ_i = 5° | 10° | 15° | 20° |\n|---|---|---|---|---|---|")
for bdeg in (math.degrees(beta_ack), 15.0, 25.0):
    l, res = trapezoid_error(0.06, math.radians(bdeg))
    pick = {round(r[0]): r for r in res}
    errs = []
    for d in (5, 10, 15, 20):
        r = min(res, key=lambda r: abs(r[0] - d)); errs.append(r[1] - r[2])
    P(f"| {bdeg:.1f}° | {l*1000:.0f} | " + " | ".join(f"{e:+.2f}°" for e in errs) + " |")
P("\nThe CAD does **not** use a trapezoid: a lead-screw nut turns a bell-crank (steering rod, 120 mm) and **both tie rods share one "
  "joint on the bell-crank tip** (centre-point steering, joints `SJ M1`/`SJ M2` coincide in the export). With a common inner "
  "joint the Ackermann effect comes only from the knuckle-arm angle; the export alone cannot give the rod-eye positions accurately "
  "enough to compute its error curve. In the CAD pose it steers 39.2°/26.5° (inner/outer), which corresponds to cot δ_o − cot δ_i = "
  f"{1/math.tan(math.radians(26.52)) - 1/math.tan(math.radians(39.17)):.3f} vs ideal {w_k/L:.3f}, i.e. close to Ackermann "
  "at large angles. **Measure the rod-eye positions** (or set β = 19.7° on the knuckle arms) and re-run this check.\n")

# steering torque
P("### Steering actuator (kingpin scrub torque)\n")
P("Stationary ('dry-park') kingpin torque per wheel: T_k = μ·N·√(B²/8 + e²), with tyre width B = 0.05 m and scrub radius e = 0.079 m "
  "(CAD: kingpin y = 0.140, wheel mid-plane y = 0.219; vertical kingpin, no caster/trail).\n")
N_front = max(M_e * g * X_e / L, M_f * g * X_f / L)
N_down = M_e * g * (math.cos(theta) * X_e / L + math.sin(theta) * H_e / L)   # downhill on 5°: load moves forward
N_w = max(N_front, N_down) / 2
P(f"Front axle load: empty {M_e*g*X_e/L:.0f} N, full {M_f*g*X_f/L:.0f} N (rear-heavy!), empty downhill 5° {N_down:.0f} N → design **N = {N_w:.0f} N per wheel**.\n")
P("| case | μ | T_k per wheel [N·m] | both wheels [N·m] |\n|---|---|---|---|")
rk = math.sqrt(B_t ** 2 / 8 + e_s ** 2)
Tk = {}
for case, mu in (("soil, stationary", 0.5), ("concrete headland, stationary", 0.8), ("rolling small correction (~30 % of stationary, soil)", 0.5 * 0.3)):
    Tk[case] = mu * N_w * rk
    P(f"| {case} | {mu:.2f} | {mu*N_w*rk:.2f} | {2*mu*N_w*rk:.2f} |")
a_k, a_b, a_n = 0.060, 0.120, 0.035     # knuckle arm, bell-crank arm, nut lever on the bell-crank (CAD, approx.)
lead, eta_s = 0.00125, 0.30             # M8x1.25 threaded rod (99055A314), steel-steel, single start
P(f"\nTransmission (CAD, approximate lever lengths): knuckle arm {a_k*1e3:.0f} mm → tie rod → bell-crank {a_b*1e3:.0f} mm → nut lever {a_n*1e3:.0f} mm → "
  f"M8×1.25 threaded rod (lead {lead*1e3} mm, η ≈ {eta_s}) → timing belt 1:1 → stepper.\n")
P("| case | tie-rod force [N] | bell-crank torque [N·m] | nut force [N] | screw/motor torque [N·m] |\n|---|---|---|---|---|")
for case, t in Tk.items():
    F_tr = t / a_k; T_bc = 2 * F_tr * a_b; F_n = T_bc / a_n; T_s = F_n * lead / (2 * math.pi * eta_s)
    P(f"| {case} | {F_tr:.0f} | {T_bc:.1f} | {F_n:.0f} | **{T_s:.3f}** |")
theta_bc = math.radians(20) * a_k / a_b
nut_travel = a_n * theta_bc
rpm = nut_travel / lead / 1.0 * 60
P(f"\nSpeed: 0 → 20° in 1 s needs ≈ {theta_bc*180/math.pi:.0f}° of bell-crank, {nut_travel*1e3:.1f} mm of nut travel = {nut_travel/lead:.1f} screw turns → "
  f"**{rpm:.0f} rpm** at the motor (1:1 belt).")
P("**Holding at 20°:** an M8×1.25 screw is self-locking (lead angle 2.9° < friction angle ≈ 8.5° at μ = 0.15), so the wheel load cannot "
  "back-drive the nut: the 20° angle is held with the motor unpowered. **Choice: NEMA 17, 48 mm, ≥ 0.5 N·m holding (e.g. 17HS19 class)**, "
  "pull-out ≈ 0.35 N·m at 300 rpm: margin **4.4×** for rolling small-angle corrections (0.08 N·m), **1.3×** for a stationary 20° steer on soil (0.27 N·m), but **< 1 (0.82×) for a stationary steer on concrete** (0.43 N·m). Therefore use a **2:1 belt reduction** (motor torque 0.21 N·m on concrete, 1.6× margin, 0 → 20° in ~2 s) or steer only while rolling.\n")

# ------------------------------------------------------------------ aisle reversing
W_rob = 0.51        # CAD chassis width (wheels inside, outer wheel faces at |y| = 0.244)
W_wheel = 2 * 0.2445
x_front, x_rear = 0.55, -0.15   # footprint from the rear axle (stowed arm inside the footprint)
P("## Reversing straight down the aisle\n")
P(f"Robot width (CAD chassis) {W_rob:.2f} m; outer wheel faces ±{W_wheel/2:.3f} m (track over tyres {W_wheel:.3f} m). The coordinator's ~0.49 m equals the wheel "
  "envelope; the chassis frame is 0.51 m.\n")
P("| aisle [m] | clearance per side, chassis [mm] | per side, wheels [mm] | max heading error at zero lateral offset [°] | heading error with 3 cm lateral offset [°] |\n|---|---|---|---|---|")
for A in (0.70, 0.80):
    c = (A - W_rob) / 2
    def eps_max(ey):
        f = lambda e: (W_rob / 2) * math.cos(e) + x_front * math.sin(e) + ey - A / 2
        lo, hi = 0.0, 0.6
        for _ in range(60):
            mid = (lo + hi) / 2
            (lo, hi) = (mid, hi) if f(mid) < 0 else (lo, mid)
        return math.degrees(lo)
    P(f"| {A:.2f} | {c*1e3:.0f} | {(A-W_wheel)/2*1e3:.0f} | {eps_max(0):.1f} | {eps_max(0.03):.1f} |")
P("\nWhile reversing, a heading error ε makes the robot drift laterally by s·sinε: 1° over 10 m = 17 cm, more than the 95 mm clearance "
  "of a 70 cm aisle. Straight reversing therefore needs **closed-loop line keeping** (rear-facing sensor / row-following on the beds, "
  "speed ≤ 0.1 m/s) with |lateral error| ≤ 3–5 cm and |ε| ≤ ~4°. Front-steered vehicles are hard to stabilise in reverse; keep the "
  "loop gain low and the reversing speed slow.\n")

# ------------------------------------------------------------------ row change in the headland (lattice search)
P("## Row change in the headland (no U-turn)\n")
P("Manoeuvre: drive down aisle k, reverse straight back into the headland, shift sideways by one row pitch p, then drive forward into "
  "aisle k+1. The robot keeps its heading along the rows (it never U-turns). Footprint 0.70 × 0.51 m (rear overhang 0.15, front 0.55 from "
  "the rear axle; **arm in `stow`**), steering ≤ 20° inner (bicycle 17.8°, R = 1.21 m), forward and reverse arcs/straights.\n")
P("A direct S-curve (two opposite arcs of radius R) for a lateral shift p needs ψ = acos(1 − p/(2R)) and a longitudinal run of 2R·sinψ:\n")
P("| p [m] | turn angle ψ per arc | longitudinal run [m] |\n|---|---|---|")
for p in (1.6, 1.8):
    psi = math.acos(1 - p / (2 * R_c)); P(f"| {p} | {math.degrees(psi):.1f}° | {2*R_c*math.sin(psi):.2f} |")
P("\nThat run (plus the 0.70 m body) is far longer than a 1.2–1.5 m headland, so a single S-curve cannot work. A minimum-cusp search "
  "(hybrid-A* over ±17.8°/0° arcs, forward/reverse, 5 cm steps) gives the shortest feasible shuffle:\n")

if "--no-planner" not in sys.argv:
    # Reduced problem: beds = wall at x = 0 (row side), headland back edge = wall at x = -D. Collisions then depend only on
    # (x, heading) -> exact minimum-cusp search in 2-D. Row change = reorient 0 -> 90 deg, drive along the headland by p,
    # reorient 90 -> 0 (mirror) and enter the next aisle.
    Rb = R_c; STEP = 0.02
    fx = np.concatenate([np.linspace(x_rear, x_front, 36), np.full(26, x_front), np.linspace(x_front, x_rear, 36), np.full(26, x_rear)])
    fy = np.concatenate([np.full(36, W_rob / 2), np.linspace(W_rob / 2, -W_rob / 2, 26), np.full(36, -W_rob / 2), np.linspace(-W_rob / 2, W_rob / 2, 26)])
    def reorient(D, target_deg=90.0):
        def free(x, h):
            X = x + math.cos(h) * fx - math.sin(h) * fy
            return X.min() >= -D and X.max() <= 0.0
        def key(x, h, d): return (round(x / 0.01), round(math.degrees(h) / 1.0), d)
        pq = []; seen = set(); cnt = 0
        for x0 in np.arange(-D - x_rear, -x_front + 1e-9, 0.01):          # any position reached by straight reversing
            if free(x0, 0.0):
                for d in (1, -1): cnt += 1; heapq.heappush(pq, (0, 0.0, cnt, x0, 0.0, d))
        while pq:
            cusps, length, _, x, h, d0 = heapq.heappop(pq)
            k = key(x, h, d0)
            if k in seen: continue
            seen.add(k)
            if abs(math.degrees(h) - target_deg) < 1.0:
                return cusps + 1, length
            for d in (1, -1):
                for kk in (-1, 0, 1):
                    xx, hh, ok = x, h, True
                    for _ in range(5):                        # 10 cm primitive
                        if kk == 0: xx += d * STEP * math.cos(hh)
                        else:
                            dh = d * kk * STEP / Rb; xx += Rb * kk * (math.sin(hh + dh) - math.sin(hh)); hh += dh
                        if not free(xx, hh): ok = False; break
                    if not ok or abs(math.degrees(hh)) > 135: continue
                    nc = cusps + (1 if d != d0 else 0)
                    cnt += 1; heapq.heappush(pq, (nc, length + 0.10, cnt, xx, hh, d))
        return None
    P("| headland depth D [m] | segments for a 90° reorientation | path length [m] | total row change (2 reorientations + headland run) |\n|---|---|---|---|")
    for D in (0.90, 1.00, 1.10, 1.20, 1.35, 1.50):
        r = reorient(D)
        if r is None: P(f"| {D:.2f} | infeasible | - | - |")
        else: P(f"| {D:.2f} | {r[0]} | {r[1]:.1f} | ≈ {2*r[0]+1} segments, ≈ {2*r[1]+1.6:.1f}–{2*r[1]+1.8:.1f} m driven |")
    P("\nDepth used = the full D (the robot works against both edges). The row pitch p only sets the straight run along the headland at "
      "heading 90° (1.6–1.8 m; the 0.70 m robot fits lengthwise in it). Using the aisle openings as extra room (nose into the "
      "next aisle during the last segments) saves 1–2 segments; this conservative count treats the beds as a continuous wall.\n")
print("\n".join(out))

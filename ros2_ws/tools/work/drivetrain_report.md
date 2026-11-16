## Drive train sizing (one rear motor + open bevel differential)

Masses: empty **35.6 kg** (calibrated), full **47.6 kg** (4 x 3 L = 12 L liquid, ρ = 1000 kg/m³, ASSUMED tank size).
COM from the rear axle (URDF, q = 0): empty X = 167 mm, H = 317 mm; full X = 111 mm, H = 333 mm.

Tractive force on a 5° slope while accelerating 0 → 0.2 m/s in 0.5 s (a = 0.4 m/s²), plus the supply cable dragged:

F = M·g·sinθ + C_rr·M·g·cosθ + k_rot·M·a + F_cable,  F_cable = μ·m_cable·g = 0.5 × (25 m × 0.14 kg/m) × 9.81 = 17.2 N

| load | C_rr | grade [N] | rolling [N] | accel. [N] | cable [N] | **total F [N]** | axle torque F·r [N·m] |
|---|---|---|---|---|---|---|---|
| empty | 0.08 | 30.4 | 27.8 | 15.0 | 17.2 | **90.4** | 9.31 |
| empty | 0.15 | 30.4 | 52.2 | 15.0 | 17.2 | **114.7** | 11.82 |
| full | 0.08 | 40.7 | 37.2 | 20.0 | 17.2 | **115.1** | 11.85 |
| full | 0.15 | 40.7 | 69.8 | 20.0 | 17.2 | **147.6** | 15.21 |

Traction limit of the rear (driven) axle, climbing 5° and accelerating (load transfer to the rear):

N_r = M·g·(cosθ·(L − X)/L + sinθ·H/L) + M·a·H/L,   F_trac = μ·N_r  (open differential: equal torque split, equal loads)

| load | N_rear [N] | μ = 0.3 | μ = 0.4 | μ = 0.5 | demand (C_rr 0.08 / 0.15) | verdict |
|---|---|---|---|---|---|---|
| empty | 235 | 71 | 94 | 118 | 90 / 115 | OK at μ ≥ 0.38 (C_rr 0.08) / μ ≥ 0.49 (C_rr 0.15) |
| full | 384 | 115 | 153 | 192 | 115 / 148 | OK at μ ≥ 0.30 (C_rr 0.08) / μ ≥ 0.38 (C_rr 0.15) |

**Traction, not motor torque, is the binding limit.** The EMPTY robot is the critical case (less load on the driven rear axle): on a 5° slope with C_rr = 0.15 it needs μ ≥ 0.49, i.e. it can slip on wet soil. Also, with full tanks on wet soil (μ = 0.3) and C_rr = 0.15 the demand (148 N) exceeds the rear-axle traction (115 N). Remedies: keep C_rr low (wider/pneumatic tyres), avoid dragging the cable (overhead festoon or reel), limit acceleration on slopes, or carry less liquid on slopes. The paper in the project root sized to the same slip criterion (T ≤ μ·F_r·r, μ_max = 0.5).

Design axle torque (sum of both wheels): max(SF 1.3 × worst demand × r, slip torque at μ = 0.5) = max(19.8, 19.8) = **19.8 N·m**; design top speed 0.3 m/s → wheel speed **27.8 rpm** (nominal 0.2 m/s → 18.5 rpm).

### Bevel final drive (pinion → ring/carrier) and differential gears

Straight bevel gears, Σ = 90°, steel 42CrMo4 QT (σ_Flim ≈ 300 MPa) or case-hardened 16MnCr5 (σ_Flim ≈ 430 MPa). Tooth-root bending per the ISO 10300/DIN 3991 virtual-cylindrical-gear method, simplified:

σ_F = F_mt/(b·m_mn) · Y_FS · Y_ε · K_A·K_v·K_Fβ ;   σ_FP = σ_Flim·Y_ST/S_Fmin (Y_ST = 2.0, S_Fmin = 1.4) ;   F_mt = 2T/d_m ;  m_m = m_e(1 − 0.5·b/R_e) ;  R_e = 0.5·m_e·√(z1²+z2²) ;  b ≤ R_e/3 ;  z_v = z/cosδ

| gear set | z1/z2 | m_e [mm] | b [mm] | R_e [mm] | m_m [mm] | d_m1 [mm] | z_v1 | T1 [N·m] | F_mt [N] | σ_F [MPa] | S_F (42CrMo4 QT) | S_F (16MnCr5 CH) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| final drive pinion z12 / ring z36 | 12/36 | 2.5 | 12 | 47.4 | 2.18 | 26.2 | 12.6 | 6.94 | 529 | 169 | 3.56 | 5.10 |
| diff spider z10 / side gear z16 (2 spiders) | 10/16 | 2.5 | 7 | 23.6 | 2.13 | 21.3 | 11.8 | 3.09 | 290 | 166 | 3.61 | 5.17 |

Factors: K_A = 1.5, K_v = 1.05, K_Fβ = 1.5, Y_ε = 0.79 (ε_α ≈ 1.4), Y_FS = 4.5 (pinion z_v ≈ 12.6 with x = +0.3 to avoid undercut) / 4.6 (spider). S_F = σ_FE/σ_F with σ_FE = 2·σ_Flim; required S_F ≥ 1.4 (ISO 6336 recommended minimum).

- **Final drive ratio i = 3** (pinion 12 T / ring 36 T, m = 2.5, b = 12 mm, ring d_e = 90 mm; fits inside the CAD ring-gear envelope Ø110 mm).
- Differential: 2 spider gears 10 T + 2 side gears 16 T, m = 2.5, b = 7 mm; each side gear carries T_axle/2 = 9.9 N·m.
- Half-shafts: τ = 16·K_A·T/(π·d³) ≤ 60 MPa (C45) → d ≥ 10.8 mm; the CAD shafts (Ø25) are ample.

Differential mass (gear volumes + housing):

| part | mass [kg] |
|---|---|
| ring gear z36 (annulus Ø92/Ø50 × 15) | 0.552 |
| pinion z12 + shaft (Ø32×15 + Ø12×60) | 0.148 |
| 2 side gears z16 (Ø42×10 + hub Ø20×15) | 0.291 |
| 2 spider gears z10 (Ø27×8) | 0.062 |
| cross pin Ø10×60 | 0.037 |
| carrier/case (Al, CAD centre body 70 cm³) | 0.189 |
| housing (Al, CAD shell 289 cm³) | 0.780 |
| 4 × 6004 bearings + grease | 0.326 |
| **total** | **2.39** |

### Drive motor

Motor (gearmotor output) operating point = axle demand / (i·η): **6.9 N·m at 83 rpm** (P_out = 61 W). Nominal cruise (0.2 m/s, flat, empty, C_rr 0.08, cable dragged): 1.63 N·m at 56 rpm.

**Choice: 12 V brushed DC planetary gearmotor with encoder**, rated ≥ 7 N·m continuous at ≥ 85 rpm output (≈ 60 W out, ~100 W in, class of 57 mm planetary gearmotors; ~1.2 kg), driven by the BTS7960 already in the architecture. Closed loop (encoder) keeps the speed under varying soil load; a stall is detected by current. The spreadsheet's NEMA 23 (3 N·m, 1:1) does NOT fit a single-motor differential: 3 N·m × i 3 × 0.95 = 8.6 N·m < 20 N·m needed, and a stepper loses steps silently.

Supply check (12 V / 33 A over 25 m of 2 × 6 mm² copper): R_loop = 0.0172 Ω·mm²/m × 50 m / 6 mm² = 0.143 Ω → at 25 A (drive 9 A + lift NEMA 23 ~4 A + 3 arm steppers ~3 A + steering ~1.5 A + pump ~5 A + Jetson/Pi ~2.5 A) the drop is **3.6 V (30 %)**. Use 24 V (or 48 V with a DC-DC on the robot) or 16 mm² cable; at 12 V the robot sees ~8.4 V under load.

## Ackermann steering

Ideal Ackermann: cot δ_o − cot δ_i = w/L = 0.28/0.39 = 0.718. At δ_i = 20°: cot δ_o = 3.465 → **δ_o = 16.10°** (equivalent bicycle angle 17.84°).
Minimum turning radius (rear-axle centre) R = L/tan δ_i + w/2 = **1.212 m**; outer front wheel contact 1.48 m; outer front body corner (0.55 m ahead of the axle, 0.255 m out) 1.57 m → kerb-to-kerb turning circle ≈ 3.13 m.

Steering-arm angle for the classical trapezoid (arm lines meet at the rear-axle centre): β = atan((w/2)/L) = **19.7°**.
Outer-wheel error of a trapezoid with arm length a = 60 mm (CAD knuckle arm length) vs ideal Ackermann:

| β | tie rod l [mm] | δ_o error at δ_i = 5° | 10° | 15° | 20° |
|---|---|---|---|---|---|
| 19.7° | 239 | +0.11° | +0.41° | +0.79° | +1.18° |
| 15.0° | 249 | +0.16° | +0.59° | +1.20° | +1.88° |
| 25.0° | 229 | +0.05° | +0.18° | +0.31° | +0.36° |

The CAD does **not** use a trapezoid: a lead-screw nut turns a bell-crank (steering rod, 120 mm) and **both tie rods share one joint on the bell-crank tip** (centre-point steering, joints `SJ M1`/`SJ M2` coincide in the export). With a common inner joint the Ackermann effect comes only from the knuckle-arm angle; the export alone cannot give the rod-eye positions accurately enough to compute its error curve. In the CAD pose it steers 39.2°/26.5° (inner/outer), which corresponds to cot δ_o − cot δ_i = 0.777 vs ideal 0.718, i.e. close to Ackermann at large angles. **Measure the rod-eye positions** (or set β = 19.7° on the knuckle arms) and re-run this check.

### Steering actuator (kingpin scrub torque)

Stationary ('dry-park') kingpin torque per wheel: T_k = μ·N·√(B²/8 + e²), with tyre width B = 0.05 m and scrub radius e = 0.079 m (CAD: kingpin y = 0.140, wheel mid-plane y = 0.219; vertical kingpin, no caster/trail).

Front axle load: empty 150 N, full 133 N (rear-heavy!), empty downhill 5° 174 N → design **N = 87 N per wheel**.

| case | μ | T_k per wheel [N·m] | both wheels [N·m] |
|---|---|---|---|
| soil, stationary | 0.50 | 3.52 | 7.03 |
| concrete headland, stationary | 0.80 | 5.62 | 11.25 |
| rolling small correction (~30 % of stationary, soil) | 0.15 | 1.05 | 2.11 |

Transmission (CAD, approximate lever lengths): knuckle arm 60 mm → tie rod → bell-crank 120 mm → nut lever 35 mm → M8×1.25 threaded rod (lead 1.25 mm, η ≈ 0.3) → timing belt 1:1 → stepper.

| case | tie-rod force [N] | bell-crank torque [N·m] | nut force [N] | screw/motor torque [N·m] |
|---|---|---|---|---|
| soil, stationary | 59 | 14.1 | 402 | **0.266** |
| concrete headland, stationary | 94 | 22.5 | 643 | **0.426** |
| rolling small correction (~30 % of stationary, soil) | 18 | 4.2 | 121 | **0.080** |

Speed: 0 → 20° in 1 s needs ≈ 10° of bell-crank, 6.1 mm of nut travel = 4.9 screw turns → **293 rpm** at the motor (1:1 belt).
**Holding at 20°:** an M8×1.25 screw is self-locking (lead angle 2.9° < friction angle ≈ 8.5° at μ = 0.15), so the wheel load cannot back-drive the nut: the 20° angle is held with the motor unpowered. **Choice: NEMA 17, 48 mm, ≥ 0.5 N·m holding (e.g. 17HS19 class)**, pull-out ≈ 0.35 N·m at 300 rpm: margin ≥ 3× for rolling corrections and ~1.3× for a stationary 20° steer on concrete. Prefer steering only while rolling; if stationary steering on concrete is needed, use a 2:1 belt reduction (halves the torque, doubles the time).

## Reversing straight down the aisle

Robot width (CAD chassis) 0.51 m; outer wheel faces ±0.244 m (track over tyres 0.489 m). The coordinator's ~0.49 m equals the wheel envelope; the chassis frame is 0.51 m.

| aisle [m] | clearance per side, chassis [mm] | per side, wheels [mm] | max heading error at zero lateral offset [°] | heading error with 3 cm lateral offset [°] |
|---|---|---|---|---|
| 0.70 | 95 | 105 | 10.4 | 7.0 |
| 0.80 | 145 | 156 | 16.4 | 12.7 |

While reversing, a heading error ε makes the robot drift laterally by s·sinε: 1° over 10 m = 17 cm, more than the 95 mm clearance of a 70 cm aisle. Straight reversing therefore needs **closed-loop line keeping** (rear-facing sensor / row-following on the beds, speed ≤ 0.1 m/s) with |lateral error| ≤ 3–5 cm and |ε| ≤ ~4°. Front-steered vehicles are hard to stabilise in reverse; keep the loop gain low and the reversing speed slow.

## Row change in the headland (no U-turn)

Manoeuvre: drive down aisle k, reverse straight back into the headland, shift sideways by one row pitch p, then drive forward into aisle k+1. The robot keeps its heading along the rows (it never U-turns). Footprint 0.70 × 0.51 m (rear overhang 0.15, front 0.55 from the rear axle; **arm in `stow`**), steering ≤ 20° inner (bicycle 17.8°, R = 1.21 m), forward and reverse arcs/straights.

A direct S-curve (two opposite arcs of radius R) for a lateral shift p needs ψ = acos(1 − p/(2R)) and a longitudinal run of 2R·sinψ:

| p [m] | turn angle ψ per arc | longitudinal run [m] |
|---|---|---|
| 1.6 | 70.1° | 2.28 |
| 1.8 | 75.1° | 2.34 |

That run (plus the 0.70 m body) is far longer than a 1.2–1.5 m headland, so a single S-curve cannot work. A minimum-cusp search (hybrid-A* over ±17.8°/0° arcs, forward/reverse, 5 cm steps) gives the shortest feasible shuffle:

| headland depth D [m] | segments for a 90° reorientation | path length [m] | total row change (2 reorientations + headland run) |
|---|---|---|---|
| 0.90 | infeasible | - | - |
| 1.00 | 10 | 1.9 | ≈ 21 segments, ≈ 5.4–5.6 m driven |
| 1.10 | 5 | 1.9 | ≈ 11 segments, ≈ 5.4–5.6 m driven |
| 1.20 | 3 | 1.9 | ≈ 7 segments, ≈ 5.4–5.6 m driven |
| 1.35 | 2 | 1.9 | ≈ 5 segments, ≈ 5.4–5.6 m driven |
| 1.50 | 2 | 1.9 | ≈ 5 segments, ≈ 5.4–5.6 m driven |

Depth used = the full D (the robot works against both edges). The row pitch p only sets the straight run along the headland at heading 90° (1.6–1.8 m; the 0.70 m robot fits lengthwise in it). Using the aisle openings as extra room (nose into the next aisle during the last segments) saves 1–2 segments; this conservative count treats the beds as a continuous wall.


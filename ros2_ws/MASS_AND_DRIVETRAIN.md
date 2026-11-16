# Mass properties and drivetrain sizing: greenhouse robot

Date 2026-11-09. Generated numbers come from `tools/mass_model.py` (mass model, writes `tools/mass_model.json`, read by
`tools/generate_body.py`) and `tools/drivetrain_sizing.py` (sections 3–6 below are its output). `tools/check_mass_urdf.py`
re-computes total mass, COM and inertia sanity from the generated URDF. Re-run all three after any change.

**Student decisions applied:**
- Drivetrain: ONE rear motor + open mechanical differential, as in the CAD. This reverses the earlier "two motors" decision.
- Wrist: pitch. End-effector: leaf shear. The spreadsheet's tomato gripper and box are ignored.
- Geometry: all from the CAD.
- Materials:
  - arm: Al 6061;
  - end-effector: PLA;
  - base: Al frame + mild-steel sheets;
  - buy-in parts at catalog mass.
- Tanks: four separate pesticide tanks, with the liquid as xacro args.

## 1. Summary

| quantity | target (spreadsheet, OLD values) | bottom-up estimate | final URDF (empty tanks) | final URDF (4 × 3 L full) |
|---|---|---|---|---|
| total mass | 35.6 kg | 55.9 kg | **35.60 kg** | **47.92 kg** |
| COM X (from the rear axle, forward) | 317.7 mm (*) | 147 mm | **167.0 mm** | 111.2 mm |
| COM Y (left +) | 12.4 mm | 1.4 mm | **7.4 mm** | 5.5 mm |
| COM Z (above the ground) | 221.1 mm (*) | 365 mm | **316.7 mm** | 333.2 mm |

(*) The spreadsheet COM cannot be in the frame Sheet 2 describes (rear-axle midpoint on the ground):
- Matching X = 317.7 mm from the rear axle would need **~30 kg of front ballast**.
- Matching Z = 221 mm above the ground would need ~24 kg of ballast at the ground.

It matches, within a few mm, an origin at the **rear end of the chassis (x = −0.35) at wheel-axle height (0.103 m above the ground)**,
probably the SolidWorks assembly reference ("interpretation C"):
- target in the URDF frame: X = 167.7 mm, Y = 12.4 mm, Z = 324.0 mm;
- final residual: **−1.8 / −4.9 / −7.4 mm**.

**The student must redo Mass Properties with the Sheet-2 coordinate system to confirm this.** That is the #1 open item.

Final link masses [kg]: base_link 28.159 · rear wheels 1.560 each · front wheels 1.439 each · knuckles 0.130 each · lift_link 0.447 ·
arm_link1 0.219 · arm_link2 0.234 · wrist_link 0.256 · blades 0.013 each · tank liquid 0–3.08 each (`tank_fill_N` 0..1).

## 2. Method

1. **Part inventory from the meshes.** Every STL is split into connected shells, one per SolidWorks body (`tools/shells.py`).
   - base_link: **82 shells**, all closed, 8.73 L of solid.
   - Each shell's volume, COM and inertia come from **signed tetrahedra**.
   - Shells are classified by size, position and projected coverage:
     - coverage ≈ 1 marks a plate: steel sheet;
     - coverage ≤ 0.6 marks a perimeter frame of square-profile members: aluminium;
     - the rest are matched to the SolidWorks component names in `Assem6_urdf.csv` / `export.log`.
2. **Materials:**

   | material | density | used for |
   |---|---|---|
   | Al 6061 | 2700 kg/m³ | frame, C-beam, brackets, arm links, wheel drums |
   | mild steel | 7850 kg/m³ | sheets, shafts, screws, gears |
   | PLA | 1240 × **0.55** = 682 kg/m³ | end-effector (**assumption:** 3 walls + 30 % infill ≈ 0.55 of solid) |
   | solid rubber | 1150 kg/m³ | tyres (assumption) |
   | PVC | 1400 kg/m³ | pipes |
   | water | 1000 kg/m³ | tank liquid |

   - Buy-in parts use typical catalog masses. These are **not verified**: the manufacturer sites (OpenBuilds, StepperOnline, Intel) refused automated fetches.
   - The CAD frame members are modelled with real profile sections (20×20 bars ≈ 157 mm² → 0.42 kg/m; C-beam 837 mm² → 2.26 kg/m), so CAD volume × 2700 equals the catalog kg/m for those sections.
3. **Parts that are not in the URDF export.** 61 of 160 assembly components were never assigned to a link: `Tank-1`, `tank_enclousere-1`, `door-1/2`, `enclousre-3/4/10/11/12`, `table-1`, `plate-1`, 4× SK8, 5× 605ZZ, fittings and fasteners. They are added as estimated items.
4. **Parts not in the CAD at all**, added at engineering positions:
   - drive gearmotor (sized below);
   - steering stepper;
   - Jetson, Pi, 5× TB6600, BTS7960/ESP32/DC-DC;
   - harness;
   - 2 m of supply cable;
   - frame fasteners;
   - 4 empty tanks.
5. **Arm links:**
   - The bottom-up composite gives the COM and inertia.
   - Mass and inertia are then **scaled to the spreadsheet masses** (shape unchanged, so I scales with the mass ratio).
   - End-effector 283 g = wrist + 2 blades + shear servo + D405, split by the bottom-up proportions.
6. **base_link inertia** is the parallel-axis composite of all component inertias.
   - All 17 inertias are positive-definite and satisfy the triangle inequality (`check_mass_urdf.py`).
7. **Calibration (only uncertain items):**
   - **Total mass:** one factor k on the sheet-metal group: the 3 CAD panel shells, where sheet and frame members are merged so the thickness is unknown, plus the unexported enclosure skin.
   - **COM:** the position of the electronics box, which is not in the CAD, so its location is free. It goes on the front floor deck under the arm (x ≤ 0.30, |y| ≤ 0.15, z = 0.10 in base_link).

## 3. Calibration table

| item | estimated | spreadsheet | final | adjustment |
|---|---|---|---|---|
| total mass | 55.93 kg | 35.6 kg | 35.60 kg | sheet-metal group 25.41 → **5.08 kg (k = 0.200)** |
| non-CAD parts (motors, electronics, harness, fasteners, cable) | 5.70 kg | (not in a SolidWorks total) | 5.70 kg | none |
| electronics box (1.58 kg) position | rear bay (−0.20, −0.07, 0.36) | – | front deck (0.30, 0.15, 0.10) | moved 0.50 m forward, 0.26 m down |
| COM X / Y / Z (interp. C) | 147 / 1 / 365 mm | 168 / 12 / 324 mm | 167 / 7 / 317 mm | residual −2 / −5 / −7 mm |
| carriage (lift_link) | 0.919 kg (2× NEMA17 0.28 kg + plates) | 0.447 kg | 0.447 kg | ×0.49 — **only possible with pancake NEMA17s** |
| link1 | 0.250 kg | 0.219 kg | 0.219 kg | ×0.88 |
| link2 (incl. NEMA11) | 0.414 kg | 0.234 kg | 0.234 kg | ×0.57 — **too light for an Al link + NEMA11 (~0.15 kg)** |
| end-effector (wrist + blades + servo + D405) | 0.205 kg | 0.283 kg | 0.282 kg | ×1.38 |

**Where the gap is.** With the student's stated materials (mild-steel sheets) on the CAD geometry, the three panel shells alone weigh
20.5 kg; their equivalent wall thickness is 2.2–2.8 mm because sheet and frame members are merged. Reaching 35.6 kg means the
sheet-metal group weighs only ~5.1 kg. That is equivalent to ~0.6 mm steel, or aluminium sheet, or it means the panels are smaller
than the shells suggest.

Also, a SolidWorks total cannot include parts that are not in the CAD (≈ 5.7 kg here). If 35.6 kg is the CAD-only mass, **the real
robot weighs about 41 kg**. **Weigh the robot** and re-run `mass_model.py` with `TARGET_TOTAL` set to the scale reading.


## 4. Part inventory

### base_link components (base_link frame; COM in mm)

| group | part | material | volume source | volume [cm³] | mass [kg] | COM x, y, z |
|---|---|---|---|---|---|---|
| diff | open bevel differential, sized (i=3, m2.5 gears + Al housing; drivetrain_sizing.py) | sized | CAT (typical datasheet, not verified); placed on CAD shell | 438.0 | 2.390 | -191, -5, -104 |
| drive | drive gearmotor 12 V DC planetary 57 mm, >=7 N.m @ 85 rpm, + mount (sized) | catalog/est | CAT/EST: not in CAD | - | 1.200 | -105, -30, -120 |
| electronics | 5x TB6600 stepper drivers | catalog/est | CAT (typical) | - | 0.900 | 300, 154, 100 |
| electronics | BTS7960 + ESP32 + 2x DC-DC + fuses/terminals | catalog/est | CAT/EST | - | 0.400 | 300, 122, 100 |
| electronics | on-robot supply cable 2 m 2x6 mm2 + strain relief | catalog/est | EST (Cu 53.8 g/m/conductor) | - | 0.300 | -330, 0, 200 |
| electronics | Jetson Orin Nano devkit | catalog/est | CAT (typical) | - | 0.180 | 300, 167, 100 |
| electronics | Raspberry Pi 4 + case | catalog/est | CAT (typical) | - | 0.100 | 300, 197, 100 |
| fluid | 5x Janatics 12 V solenoid valve | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 599.0 | 1.250 | -100, 122, 167 |
| fluid | 12 V diaphragm pump (Pump-1 + mask-1) | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 724.0 | 0.750 | -95, -114, 48 |
| fluid | manifold, pipes, hoses (PVC) | PVC | CAD STL volume | 223.9 | 0.313 | -59, 108, 124 |
| fluid | valve bracket (tank_mount), printed | PLA_eff | CAD STL volume | 320.1 | 0.218 | -53, 122, 87 |
| frame | rear-bay U-frame (sides) | Al6061 | CAD STL volume | 720.0 | 1.944 | -201, -5, 155 |
| frame | lower chassis frame (SQUARE_CUBIC_ASSIMBLY) | Al6061 | CAD STL volume | 582.4 | 1.572 | 0, 0, -39 |
| frame | rear Pi-frame (back-1) | Al6061 | CAD STL volume | 339.9 | 0.918 | -335, -5, 303 |
| frame | 20x20 profile bars | Al6061 | CAD STL volume | 287.3 | 0.776 | 45, 0, -19 |
| frame | under-floor cross members | Al6061 | CAD STL volume | 173.1 | 0.467 | 0, -1, -55 |
| frame | rear axle bearing rails (rear_bearing_housing) | Al6061 | CAD STL volume | 156.8 | 0.423 | -189, 0, -99 |
| frame | front steering side plates | Al6061 | CAD STL volume | 132.0 | 0.356 | 174, -0, -90 |
| frame | tower diagonal brace | Al6061 | CAD STL volume | 120.6 | 0.326 | -174, -5, 603 |
| frame | door hinges / corner blocks | steel | CAD STL volume | 28.1 | 0.221 | -335, -5, 227 |
| hardware | frame fasteners, T-nuts, corner brackets | catalog/est | EST | - | 0.600 | -50, 0, 50 |
| hardware | small hardware (screws, fittings) | steel | CAD STL volume | 15.9 | 0.125 | -72, -29, 35 |
| missing | enclosure panels, doors, table, tank enclosure (not exported) | catalog/est | EST: 0.62 m2 x 1 mm steel | - | 0.974 | -200, 0, 230 |
| missing | SK8 x4, 605ZZ x5, GT2 pulley, collars, shoulder screws, nuts (in assembly, not exported) | catalog/est | EST from part names | - | 0.250 | 34, 0, 700 |
| motor | lift stepper NEMA 23 (76 mm body) | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 290.8 | 1.000 | 34, -3, 63 |
| sheet | floor deck sheet + edge frame (sheet2/support) | steel | CAD STL volume | 1155.9 | 1.815 | 51, 30, 14 |
| sheet | front bulkhead panel + frame (five_hole_back_side / sides) | steel | CAD STL volume | 916.6 | 1.440 | -10, -5, 303 |
| sheet | top deck sheet (top-1) | steel | CAD STL volume | 544.8 | 0.856 | -139, -10, 432 |
| steering | steering stepper NEMA 17 (48 mm) + belt | catalog/est | CAT/EST: not in CAD | - | 0.400 | 262, -110, -95 |
| steering | steering linkage Steering (frozen, visual-only) | steel | CAD STL volume (signed tetrahedra) | 35.3 | 0.277 | 261, 21, -123 |
| steering | steering linkage SJ1 (frozen, visual-only) | steel | CAD STL volume (signed tetrahedra) | 14.6 | 0.115 | 178, -7, -108 |
| steering | steering timing pulley (3709N25) | Al6061 | CAD STL volume | 29.9 | 0.081 | 262, -61, -124 |
| steering | steering threaded rod M8 (99055A314) | steel | CAD STL volume | 7.9 | 0.062 | 262, 1, -124 |
| steering | steering linkage SJ M1 (frozen, visual-only) | Al6061 | CAD STL volume (signed tetrahedra) | 12.6 | 0.034 | 143, 20, -126 |
| steering | steering linkage SJ M2 (frozen, visual-only) | Al6061 | CAD STL volume (signed tetrahedra) | 12.6 | 0.034 | 124, -90, -135 |
| steering | steering bearing housings | Al6061 | CAD STL volume | 10.0 | 0.027 | 262, 0, -119 |
| tanks | pesticide tank 1 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, 180, 160 |
| tanks | pesticide tank 2 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, 60, 160 |
| tanks | pesticide tank 3 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, -60, 160 |
| tanks | pesticide tank 4 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, -180, 160 |
| tower | C-beam lift column (clargebeam) | Al6061 | CAD STL volume | 502.0 | 1.356 | 22, -2, 471 |
| tower | tower top bracket (carrier1/beamstarting) | Al6061 | CAD STL volume | 218.4 | 0.590 | 12, -5, 749 |
| tower | lift guide shafts 8 mm | steel | CAD STL volume | 69.1 | 0.543 | 33, -2, 373 |
| tower | lift lead screw T8 (spindle) | steel | CAD STL volume | 46.5 | 0.365 | 34, -3, 460 |
| tower | lift motor mount + coupling (motor_mount) | Al6061 | CAD STL volume | 78.5 | 0.212 | 29, -3, 149 |
| wiring | wiring harness (motors, sensors, valves) | catalog/est | EST | - | 0.800 | -80, 0, 150 |
| **sum** | | | | | **28.159** | |

### other links (bottom-up estimate; arm links then scaled to the spreadsheet masses)

| link | part | material | volume [cm³] | est. mass [kg] |
|---|---|---|---|---|
| RR WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| RR WHEEL | wheel drums/disk | Al6061 | 63.5 | 0.172 |
| RR WHEEL | half-shaft (transimission_shaft) | steel | 18.3 | 0.144 |
| RL WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| RL WHEEL | wheel drums/disk | Al6061 | 63.5 | 0.172 |
| RL WHEEL | half-shaft (transimission_shaft) | steel | 18.3 | 0.144 |
| FL WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| FL WHEEL | wheel drums | Al6061 | 32.8 | 0.088 |
| FL WHEEL | flange bearing BFH12 | steel | 13.5 | 0.106 |
| FR wheel | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| FR wheel | wheel drums | Al6061 | 32.8 | 0.088 |
| FR wheel | flange bearing BFH12 | steel | 13.5 | 0.106 |
| SJ L | knuckle (steering_angel, housings) | Al6061 | 48.0 | 0.130 |
| SJ R | knuckle (steering_angel, housings) | Al6061 | 48.0 | 0.130 |
| PRISMATIC | carriage body incl. 2x NEMA17 (shell merges motors) | catalog | 395.1 | 0.680 |
| PRISMATIC | 3-hole plate | Al6061 | 26.3 | 0.071 |
| PRISMATIC | SCS8UU linear bearings | catalog | 29.9 | 0.090 |
| PRISMATIC | pulleys, shafts, screws | steel | 9.9 | 0.078 |
| R1 | link1 plate | Al6061 | 77.9 | 0.210 |
| R1 | GT2 60T pulley | Al6061 | 14.5 | 0.039 |
| R2 | link2 plate | Al6061 | 83.0 | 0.224 |
| R2 | NEMA 11 + bracket | catalog | 33.0 | 0.150 |
| R2 | GT2 60T pulley | Al6061 | 14.5 | 0.039 |
| R2 | screws | steel | 0.1 | 0.000 |
| R3 | cutter body, gears, gear pushers (PLA) | PLA_eff | 103.2 | 0.070 |
| R3 | RealSense D405 + mount | catalog | 52.8 | 0.060 |
| R3 | shear servo MG996R-class (in servo holder) | catalog | - | 0.055 |
| RIGHT BLADE | grip arm + linkage (PLA) | PLA_eff | 14.3 | 0.010 |
| LEFT BLADE | grip arm + linkage (PLA) | PLA_eff | 14.1 | 0.010 |

| arm link | bottom-up [kg] | spreadsheet [kg] | scale applied |
|---|---|---|---|
| PRISMATIC | 0.919 | 0.447 | 0.486 |
| R1 | 0.250 | 0.219 | 0.877 |
| R2 | 0.414 | 0.234 | 0.565 |
| R3 | 0.185 | 0.256 | 1.382 |
| RIGHT BLADE | 0.010 | 0.013 | 1.382 |
| LEFT BLADE | 0.010 | 0.013 | 1.382 |

## 5. Drive train sizing (one rear motor + open bevel differential)

> **Superseded on 2026-11-11 (§5.1–5.2).** The student fixed the drive as built: ONE motor → open differential, **final drive 2:1**. The motor is the **SG775125000-60K** (RAM Electronics). See **§5.3** below, `VALIDATION_PLAN.md` and `VALIDATION.md`. §5.1–5.2 are kept as the record of the earlier 3:1 sizing.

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

### 5.1 Bevel final drive (pinion → ring/carrier) and differential gears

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

### 5.2 Drive motor

Motor (gearmotor output) operating point = axle demand / (i·η): **6.9 N·m at 83 rpm** (P_out = 61 W). Nominal cruise (0.2 m/s, flat, empty, C_rr 0.08, cable dragged): 1.63 N·m at 56 rpm.

**Choice: 12 V brushed DC planetary gearmotor with encoder**, rated ≥ 7 N·m continuous at ≥ 85 rpm output (≈ 60 W out, ~100 W in, class of 57 mm planetary gearmotors; ~1.2 kg), driven by the BTS7960 already in the architecture. Closed loop (encoder) keeps the speed under varying soil load; a stall is detected by current. The spreadsheet's NEMA 23 (3 N·m, 1:1) does NOT fit a single-motor differential: 3 N·m × i 3 × 0.95 = 8.6 N·m < 20 N·m needed, and a stepper loses steps silently.

Supply check (12 V / 33 A over 25 m of 2 × 6 mm² copper): R_loop = 0.0172 Ω·mm²/m × 50 m / 6 mm² = 0.143 Ω → at 25 A (drive 9 A + lift NEMA 23 ~4 A + 3 arm steppers ~3 A + steering ~1.5 A + pump ~5 A + Jetson/Pi ~2.5 A) the drop is **3.6 V (30 %)**. Use 24 V (or 48 V with a DC-DC on the robot) or 16 mm² cable; at 12 V the robot sees ~8.4 V under load.

### 5.3 Final drive 2:1 and the selected motor (2026-11-11)

**Inputs** are the math-model values (`tools/single_motor_model.py`): M = 35.6 / 47.9 kg, C_rr = 0.10, η = 0.85, n = 2, the 5° slope as a short ramp, and a = 0.4 m/s². The supply-cable drag of §5 is NOT in these inputs (see the note at the end).

**Requirements:**
- rated torque ≥ 2.85 N·m (full tanks, flat cruise);
- stall torque ≥ 8.1 N·m (ramp start 6.48 N·m ≤ 80 % of stall);
- speed ≥ 37.1 rpm under load;
- output ≥ 11.1 W continuous.

**Selected motor: SG775125000-60K**, 12 V, 775 motor with a spur gearbox, RAM Electronics, 1,950 EGP. The student chose it over the PG45775126500-71.2K (2,950 EGP).
- Store data: no-load 83 rpm / 0.5 A; rated 2.79 N·m at 63 rpm / 4 A; stall current 14 A; 20 W.
- Stall torque is not stated by the store. It is estimated at **10.8 N·m**: k_t = 2.79 / (4 − 0.5) = 0.797 N·m/A, times (14 − 0.5) A. The straight torque–speed line gives 11.6 N·m.

| check | value | rule | result |
|---|---|---|---|
| continuous torque, full tanks, flat | 102 % of rated (76 % empty) | ≤ 100 % | **marginal: 2 % over with full tanks** |
| peak torque, full tanks, 5° start | 60 % of the estimated stall | ≤ 80 % | pass |
| speed on the motor line, full tanks | flat 61 rpm, 5° ramp 42 rpm | ≥ 37.1 rpm | pass: 0.2 m/s is held on the ramp too |
| current (estimate, I = I₀ + T/k_t) | flat full 4.1 A, ramp 7.2 A, start peak 8.6 A | driver ≥ 15 A peak | BTS7960 (43 A) is ample; fuse 15 A |

**Gears for 2:1** (`tools/gear_check_2to1.py`, the same simplified ISO 10300 method as §5.1). The design torque is the most the motor can put into the gears: stall 10.8 N·m × 2 × 0.85 = **18.4 N·m** at the axle. Tyre slip at μ = 0.5 would allow 19.9 N·m, so the motor limit governs.

| gear set | z1/z2 | m_e [mm] | b [mm] | ring d_e [mm] | z_v1 | T1 [N·m] | σ_F [MPa] | S_F 42CrMo4 QT | S_F 16MnCr5 CH |
|---|---|---|---|---|---|---|---|---|---|
| final drive pinion / ring | 15/30 | 2.5 | 12 | 75 | 16.8 | 10.80 | 214 | 2.81 | 4.03 |
| differential spider / side gear | 10/16 | 2.5 | 7 | 40 | 11.8 | 2.87 | 154 | 3.89 | 5.57 |

- All safety factors are ≥ 2.8, against the 1.4 required.
- The ring (Ø75 mm) fits the CAD envelope (Ø110 mm).
- Half-shafts need d ≥ 10.5 mm, and the CAD has Ø25.
- The tooth counts are a proposal that meets the 2:1 ratio: confirm them against the gears actually fitted.

**Supply cable (not in the math model).** If the 25 m supply cable of §5 is dragged on the ground (worst case, 17.2 N), the motor needs **+1.04 N·m**. The full-tank cruise torque would then rise to 139 % of the SG775's rated torque. A cable reel or overhead festoon keeps the motor inside its rating.

**Voltage drop (not in the math model).** At the 30 % drop of §5, the motor line shrinks to about 0.7 × (stall, no-load speed). The full-tank cruise speed then falls to about 36 rpm (≈ 0.19 m/s). Feeding 24 V with a DC-DC converter on the robot, or a thicker cable, avoids this.

## 6. Ackermann steering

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

### 6.0 Steering actuator (kingpin scrub torque)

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
**Holding at 20°:** an M8×1.25 screw is self-locking (lead angle 2.9° < friction angle ≈ 8.5° at μ = 0.15), so the wheel load cannot back-drive the nut: the 20° angle is held with the motor unpowered. **Choice: NEMA 17, 48 mm, ≥ 0.5 N·m holding (e.g. 17HS19 class)**, pull-out ≈ 0.35 N·m at 300 rpm: margin **4.4×** for rolling small-angle corrections (0.08 N·m), **1.3×** for a stationary 20° steer on soil (0.27 N·m), but **< 1 (0.82×) for a stationary steer on concrete** (0.43 N·m). Therefore use a **2:1 belt reduction** (motor torque 0.21 N·m on concrete, 1.6× margin, 0 → 20° in ~2 s) or steer only while rolling.

### 6.1 Reversing straight down the aisle

Robot width (CAD chassis) 0.51 m; outer wheel faces ±0.244 m (track over tyres 0.489 m). The coordinator's ~0.49 m equals the wheel envelope; the chassis frame is 0.51 m.

| aisle [m] | clearance per side, chassis [mm] | per side, wheels [mm] | max heading error at zero lateral offset [°] | heading error with 3 cm lateral offset [°] |
|---|---|---|---|---|
| 0.70 | 95 | 105 | 10.4 | 7.0 |
| 0.80 | 145 | 156 | 16.4 | 12.7 |

While reversing, a heading error ε makes the robot drift laterally by s·sinε: 1° over 10 m = 17 cm, more than the 95 mm clearance of a 70 cm aisle. Straight reversing therefore needs **closed-loop line keeping** (rear-facing sensor / row-following on the beds, speed ≤ 0.1 m/s) with |lateral error| ≤ 3–5 cm and |ε| ≤ ~4°. Front-steered vehicles are hard to stabilise in reverse; keep the loop gain low and the reversing speed slow.

### 6.2 Row change in the headland (the robot never U-turns)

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


**Verdict, row change:** a **1.2 m headland is enough, but tight.**
- Each 90° reorientation takes 3 forward/reverse segments, so the row change is about 7 segments and 5.5 m of driving.
- 1.35–1.5 m reduces it to 2 segments per reorientation (about 5 in total).
- Below about 1.0 m it becomes impractical (10 segments per reorientation), and at 0.9 m it is infeasible.
- The whole headland depth is used, so obstacles (hoses, pillars) in the headland break it.
- The arm must be in `stow`: at `home` the TCP sticks out 0.35 m beyond the chassis.
- Designing the row change as the student described (reverse out, small correction, forward into the next row) works only if the
  lateral shift is done as a **90°-reorientation shuffle**, not a shallow S-curve: a direct S needs a 2.3 m longitudinal run.
  Raising the steering lock does not change this materially (R = 1.21 m at 20°).

## 7. How the URDF models the differential

The simulation keeps **two velocity-commanded rear wheel joints**, driven by `ackermann_steering_controller`.
- **Kinematics:** an open differential lets the two wheels turn at different speeds while their mean equals the carrier speed. The controller's per-wheel speeds (inner/outer split for the turn radius) are therefore a valid kinematic model of a differential.
- **Real hardware:** the hardware plugin must command **one** motor:
  - motor speed = mean(ω_left, ω_right) × i_final (3.0) × gearmotor ratio;
  - reported wheel positions/velocities come from the motor encoder (mean), split by the commanded turn ratio, or from wheel encoders if fitted.
- **Future effort mode:** the effort-based simulation must apply an **equal torque split** (an open differential gives T_left = T_right = T_motor·i·η/2), not two independent PIDs. Otherwise one simulated wheel can deliver torque that the real differential sends to the slipping wheel.
- **Masses:**
  - the differential's 2.39 kg (sized below) and the gearmotor's 1.2 kg are in base_link;
  - the half-shafts are in the wheel links;
  - the rotating inertia of the motor and gears is neglected; it is covered by k_rot = 1.05 in the sizing.

## 8. Geometry conflicts (the CAD wins)

| item | spreadsheet | CAD / URDF | used |
|---|---|---|---|
| wheel diameter | 200 mm | 206 mm (tyre vertices r = 0.103) | 206 |
| wheelbase | 396.6 mm | 390 mm (rear axle x = −0.200, kingpins x = +0.190) | 390 |
| track | 438 mm | 440 mm rear tyre mid-planes, 280 mm kingpins, 439 mm front contact | 440 / 280 |
| link 2 length | 117.7 mm (?) | 208.8 mm (pivot to pivot) | 208.8 |
| link 1 length | 199.7 mm | 197.5 mm | 197.5 |
| lift travel | 600 mm (?) | 441.5 mm (`lift_upper` 0.42) | 0.42 |
| wheel motors | 2× NEMA 23, 3 N·m, 1:1 | CAD: no drive motor; one differential; the only NEMA 23 drives the **lift** | 1 DC gearmotor (sized) |
| steering | stepper, 20° max | lead-screw nut + bell-crank, no motor in the CAD | NEMA 17 (sized) |
| tanks | (four, student) | one `Tank-1`, not exported | 4 × 3 L placeholders |
| COM frame | Sheet 2: rear axle / ground | values fit rear chassis end / axle height | see §1 |
| robot width | ~0.49 m (coordinator) | chassis 0.51 m; wheel envelope 0.489 m | 0.51 for clearances |

## 9. Assumptions and what to measure or weigh

| # | assumption (estimate) | replace with |
|---|---|---|
| 1 | spreadsheet COM measured from the rear chassis end at axle height | **SolidWorks Mass Properties with the Sheet-2 coordinate system** (rear-axle midpoint on the ground) |
| 2 | total 35.6 kg includes everything | **weigh the robot** (and each axle: front/rear scale readings give COM X directly) |
| 3 | sheet-metal factor k = 0.20 (≈ 5.1 kg of panels) | sheet thickness/material of `sheet2`, `top`, `sides`, `back`, `five_hole_back_side`, enclosure and doors |
| 4 | 4 tanks × 3 L, 0.30 kg empty, positions at x = −0.25, y = ±0.06/±0.18 | real tank model, volume, mounting; update `TANK_*` in `mass_model.py` |
| 5 | carriage 447 g with 2 NEMA 17 | stepper model (a 17HS4401 alone is ~0.28 kg) |
| 6 | link2 234 g incl. NEMA 11 | weigh link2 |
| 7 | PLA effective density 0.55 | slicer-reported mass of the printed parts |
| 8 | solid rubber tyres 1.25 kg each | catalog wheel mass (a pneumatic 200 × 50 tyre is ~0.6 kg) |
| 9 | catalog masses: NEMA 23 1.0 kg, NEMA 17 0.28/0.40 kg, NEMA 11 0.15 kg, valves 0.25 kg each, pump 0.75 kg, Jetson 0.18, Pi 0.10, TB6600 0.18 each | datasheets / kitchen scale |
| 10 | electronics box on the front floor deck at (0.30, 0.15, 0.10) | real layout; the stowed wrist is ~6 cm above the box top |
| 11 | C_rr 0.08–0.15 (agricultural soil), μ 0.3–0.5 (paper in the project root), cable dragged on the ground | measure the pull force of the robot on the real floor |
| 12 | steering levers 60/120/35 mm, M8×1.25 screw | measure the knuckle-arm and rod-eye positions, the screw lead |
| 13 | design speed 0.3 m/s (nominal 0.2) | mission requirement |

## 10. Verification (clean env, ROS_DOMAIN_ID 77)

| check | result |
|---|---|
| `colcon build` | 3 packages; `colcon test` 3/3 pass |
| `xacro sim_mode:={mock,gazebo,real}` + `check_urdf`; full tanks (`tank_fill_N:=1`) | all "Successfully Parsed XML" |
| `check_mass_urdf.py` | 17 inertias OK (PD + triangle); empty 35.604 kg COM (167.0, 7.4, 316.7) mm; full 47.920 kg COM (111.2, 5.5, 333.2) mm |
| mock bringup (`mock_moveit.launch.py`) | 4/4 controllers active; MoveIt `check_state_validity` home **valid**, stow **valid**; stow trajectory SUCCEEDED; stowed TCP at x = +0.331 (inside the 0.35 m chassis front) |
| gzserver, `tank_fill:=0` | 4/4 active; z −1.09 mm, roll −2.8e-5, pitch 5.2e-4 rad over 6 s (creep < 10 µm/s); worst-case arm (lift 0.42, shoulder 1.57, pitch 0.7) SUCCEEDED, base unmoved |
| gzserver, `tank_fill:=1` | 4/4 active; z −1.10 mm, roll −2.8e-5, pitch 4.1e-4 rad; no sinking or jitter |

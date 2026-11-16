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


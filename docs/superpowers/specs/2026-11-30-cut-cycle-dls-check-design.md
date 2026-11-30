# Cut-cycle timing and torque check with Jacobian/DLS velocities: design

Date 2026-11-30. Branch `cut-cycle-dls`. Status: **approved by the student**. Every decision below was confirmed one by one during the 2026-11-30 grilling (25 questions), and the whole summary was confirmed at the end.

## Intent
- **Question to answer:** can the arm meet **4 s per leaf** with the real motors, under the cut cycle the student designed?
- **Product:** a check that plans the motions the way the robot will run them, times them, and computes the motor loads per phase. The result goes to a report, the PDF, and the live torque view.

## Goals
1. **Cycle per leaf ≤ 4 s.** It runs from leaving the previous pose to the shear closing; the retract overlaps the next transit.
   - **Budget:** transit ≤ 2.33 s + look 0.5 s + approach 0.77 s + cut 0.4 s.
   - **Reported separately, outside the 4 s:** the unstow move, a lift climb of more than 5 cm (band change), and the side change (one per spot).
2. **Order at a parked spot:**
   - one aisle side at a time;
   - both sides bottom to top, in height bands;
   - nearest leaf next within a band;
   - one wrist pitch per band.
3. **Motions:**
   - analytic IK for the goal poses;
   - MoveIt (OMPL + CHOMP, OMPL fallback) **for paths only**;
   - **joint velocities for every motion (transit, approach, retract) from the Jacobian with DLS**: q̇ = Jᵀ(JJᵀ + λ²I)⁻¹(ẋ + K·e) along the tool path.
4. **Speeds:**
   - approach: 0.10 m/s, 0.20 m/s², DLS ε 0.15 / λ_max 0.05 / K 10;
   - transit: 0.4 m/s, 1.0 m/s², with DLS settings recalibrated at that speed using the plan §10 procedure;
   - speed is scaled down wherever a joint would exceed its **approved** limit (unchanged: shoulder/elbow 1.5 rad/s and 2.0 rad/s², wrist 2.0 / 3.0, lift 0.04 m/s and 0.1 m/s²).
5. **Safety:** every executed DLS motion is collision-checked again; re-plan if it collides or deviates more than 10 mm (5 mm on the approach).
6. **Loads per phase:**
   - transit = motion + friction;
   - approach/cut = slow motion + ≤ 1 N tool contact + friction;
   - the worse phase decides OK/OVER, and 2 N is reported as the worst case;
   - static forces are **τ = Jᵀf exactly, without damping**.
7. **Model updates:**
   - spreadsheet link masses + datasheet motor masses at their mounting points (two 17HS8401S on the carriage, MG995 at the link 2 tip, FT5835M + D405 on the wrist), with the NEMA 11 dropped;
   - bottom-up masses as a sensitivity case;
   - pose-dependent lift guide friction (ASSUMED);
   - the 5° slope as a sensitivity case only.
8. **Cut timing:** stall timeout about 0.15 s; the simulated servo torque build-up gets fixed. The real cut time is a bench item.
9. **Verification:** on the tomato-aisle leaves, with the 30 random targets as a stress test. Flag leaves beyond about 0.51 m reach. Report:
   - per-leaf cycle time vs 4 s;
   - per-phase motor loads;
   - the repositioning steps.
10. **Live view:** the torque view's default tool force becomes 1 N.

## Non-goals
- No change to the approved joint limits, gains, `motors.yaml` motor data or the CAD.
- No hardware or bench results; these are listed as open: contact force, cut time, masses, Pi 4 look time, D405 on the Pi 4.
- No perception work (that's the AI team's).

## Anti-goals
- Using MoveIt's time parameterization for any motion.
- Damping the static force mapping.
- Hiding a leaf over 4 s inside an average.
- Calling a repositioning step a leaf cycle.

## Approaches considered (decided in the grilling)
- **Joint velocities:**
  - (a) MoveIt's joint-space time scaling;
  - (b) exact IK per sample (= J⁻¹ẋ) for straight lines only;
  - (c) **Jacobian with DLS for every motion**, which the student picked. It's robust at the stretched-arm singularity, where the radial cut approach is the weak direction. It trades a small path error for bounded joint speeds.
- **Order:**
  - mixed sides per band, rejected: cross-aisle swings exceed the budget;
  - **one side at a time**, picked;
  - a snake (second side top to bottom), rejected to keep the bottom-to-top method.
- **Pitch:**
  - per-leaf random pitch, rejected: about 40 mm of lift travel per move;
  - **one pitch per band**, picked.
- **Band changes:**
  - a faster lift (hardware change), rejected;
  - **> 5 cm lift climb = reported repositioning step**, picked.

## Constraints
- Pinocchio on the MJCF for all dynamics (project rule). Static forces through τ = Jᵀf.
- Pass rules are written before any run, as a RULES amendment.
- No hand-typed numbers in reports.
- Laptop safety: no GPU, one heavy job at a time, thermal guard.
- MoveIt runs with mock hardware (light) for planning and collision checks only.

## Left to the builder (marked as the executor's calls in the plan)
- The tool speed profile along a MoveIt path (trapezoid on arc length, then joint-limit scaling).
- Band partition details and leaf-to-pitch choice when the band pitch is unreachable.
- How DLS deviation is measured against the MoveIt path.
- Report and figure layout.

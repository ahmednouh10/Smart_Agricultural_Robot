# A5 campaign rules (close-range refinement, BT executive, OctoMap): header and dated amendments

Status: **header only, 2026-12-05.** The pass rules of the A5 runs (D*, O*, S*, B*) are drafts in the Phase 1 design notes
(`docs/rnd/2026-12-05/*_DESIGN.md`, section "Proposed pass rules (DRAFT)"). They are copied here only after the student approves them.
Until then this file holds the amendments the student has already approved.

## 9 Amendments

### A5-T (2026-12-05, BEFORE any A5 result): time rule, two budgets. Approved by the student (decision Q4, "accept all defaults", 2026-12-05)

**Where the 4 s comes from (history, nothing below is changed):**
1. Student requirement of 2026-11-29: the arm reaches its target in an *average* of 4 s; the same day the student corrected it to a **hard maximum of 4 s for the whole process of each leaf** (deck slide 2 note; `ros2_ws/sim_results/pinocchio_dynamics/RULES.md` section 2 and amendment A1, in this branch).
2. Cut-cycle design of 2026-11-30 (student, 25 questions): budget transit <= 2.33 s + look 0.5 s + approach 0.77 s + cut 0.4 s.
3. The per-leaf gate itself is **RULES A5** of `ros2_ws/sim_results/pinocchio_dynamics/RULES.md`, which exists on branch `cut-cycle-dls` (commit fcf9f56, not merged into this branch):
   `t_cycle = t_transit + 0.5 s (look, ASSUMED) + t_approach + 0.4 s (cut, ASSUMED) <= 4.0 s`; repositioning steps (unstow, a lift climb of more than 5 cm, the side change) are reported outside the gate (A5, A9).
4. Perception rule **B6** (`ros2_ws/sim_results/perception/RULES.md` line 48): scan + close-up + re-look per leaf reported against the cut-cycle budget (look 0.5 s); **not gated**.

**Original verdicts (unchanged, stay visible; from `sim_results/cut_cycle/cycle_summary.md` on branch `cut-cycle-dls`, quoted in `docs/SYSTEM_OVERVIEW.md` 6.2):**
random-30 stress test, rule view: 21 of 24 leaf cycles <= 4 s (median 2.84 s, quoted from SYSTEM_OVERVIEW 6.2); tomato aisle: 0 cycle moves, all 12 moves are repositioning steps with cycle times of 5.4-7.9 s (lift 0.04 m/s).
These verdicts were obtained with the 0.5 s look term inside the 4 s. They are not re-labelled.

**Change (what is new):**

| Budget | Covers | Gate | Label |
|---|---|---|---|
| **Motor-only** | transit (previous cut pose to the pre-cut pose, TCP 30 mm from the cut point) + straight 30 mm approach (no camera feedback) + shear close | **<= 4.0 s** (the original per-leaf limit, kept) | [REC] same limit as A5 |
| **Camera-included leaf** | motor-only + image capture, YOLO, petiole fit, MoveIt Servo alignment at the pre-cut pose | **<= 10 s; hard maximum 15 s** | [P] student decision Q4 |

- Both budgets are judged **per leaf** (a maximum, not an average), as in A5.
- Repositioning steps (unstow, band change of more than 5 cm, side change) stay outside both gates and are reported with their times, as in A5/A9.
- Neither gate is relaxed after a result. Failing leaves are reported by name.
- **Measurement boundaries (phase start and end events):** owned by the S design note `docs/rnd/2026-12-05/A5_REFINEMENT_DESIGN.md`. Wording assumed by D until S confirms (board entry D1): motor-only runs from the start of the transit to the closed shear; camera-included runs from the previous leaf's shear closed (retract overlaps the transit) to this leaf's shear closed. If S defines other events, a further amendment (A5-T1, BEFORE results) replaces this paragraph.
- **Flagged to the student (decision needed, not made here):** the motor-only gate has no look term, so it is 0.5 s looser than the original 3.5 s motor part of A5. Question 3 in `docs/rnd/2026-12-05/DOCS_RECONCILIATION.md`.
- **Expected weak points (stated before any run, not rule changes):** (1) leaves more than about 7.6 cm apart in height cannot meet 4 s at the approved lift speed of 0.04 m/s; these are band changes, reported as repositioning steps; (2) the camera-included time has no measurement yet: the Servo alignment time is unknown; (3) the YOLO time on the real laptop link is unknown (57 ms per frame on the RTX 3050 was measured in simulation, `docs/rnd/2026-12-04/PERCEPTION_DESIGN.md` line 175).
- **Does not change:** gains, the 1.5 rad/s and 2.0 rad/s^2 gates, goal 2 mm / 1 deg, any earlier RULES file. Those files are not edited; this amendment applies to them from 2026-12-05 for the A5 campaign.

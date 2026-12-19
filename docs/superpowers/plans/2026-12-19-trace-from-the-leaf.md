# Trace from the leaf back to the stem: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans (this plan is carried out inline, the student asked for no subagents). Steps use checkbox syntax.

**Goal:** find the cut point by starting on the stalk piece the scan knows well and walking to the main stem.

**Architecture:** the scan's leaf-to-stem path (`leaf_follow`) is kept on the `Track`. A new module walks from that piece to the stem in one fused depth picture, reusing the runs and the voting idea of
`stalk_tracer.py` (which stays frozen). `refine_cut_trace` asks the new method first and the present one second.

**Tech stack:** Python 3.10, numpy, pytest; MuJoCo replay of saved missions (yolo venv).

**Spec:** `docs/superpowers/specs/2026-12-19-trace-from-the-leaf-design.md`

## Global constraints
- Stored piece: 15 to 45 mm from the stem. Search 10 mm around it. Stalk width 2.5 to 12 mm.
- No stored stem position is used by the new method. No stem met = no answer.
- Cut halfway between the stem surface and the first side branch; 9 mm past the surface when no branch is seen (as now).
- `stalk_tracer.py`, `best.pt`, gains and hardware stay unchanged. A setting switches the new method off.
- Limits are in `sim_results/a5_camera_real/RULES.md` before the trial. `c11`+`c13` to set up, `c14`+`c15` once.
- No mission in this plan.

## Review focus
1. The piece lies behind a leaf in this picture: "no stalk at the stored piece", never an answer on the leaf in front (Task 2).
2. The walk reaches a wide leaf blade, not a stem: no answer (Task 2).
3. A thicker stalk crosses in front of the piece: the answer stays on the stored piece's depth (Task 2).
4. A leaf from an older scan path without a stored piece: the present method is used, no crash (Task 3).
5. The stem leans or is 14 mm beside the scan's position: the cut point does not move (Task 3).

### Task 1: keep the piece
**Files:** modify `greenhouse_a5_bringup/cam_gateway_core.py` (`Track`, `analyse_scan_follow`, `LeafTracker`), `cam_perception_gateway.py` (debug file); test `test_cam_gateway_core.py`.
**Produces:** `Track.piece: np.ndarray | None` (N x 3, odom, ordered stem to leaf); `stalk_piece(path, lo=0.015, hi=0.045) -> np.ndarray | None` (None when under 3 points or shorter than 10 mm).
- [ ] Test: `stalk_piece` of a straight 60 mm path starts at 15 +- 2 mm, ends at 45 +- 2 mm; of a 12 mm path it is None; a track made by `LeafTracker.add` carries the piece, a refined one keeps it.
- [ ] Implement; store `piece` in the close-up debug file; run the package tests; commit.

### Task 2: walk to the stem
**Files:** create `greenhouse_perception/leaf_to_stem.py`; test `greenhouse_perception/test/test_leaf_to_stem.py`.
**Produces:** `trace_to_stem(z, K, piece_cam, up_cam=None, cfg=None) -> TraceResult` (the dataclass of `stalk_tracer`, plus `stem_px`, `stem_r`, `stem_axis` (point, direction) as attributes). `up_cam` None: the stem's direction is searched.
- [ ] Tests on drawn depth pictures: cut within 3 mm with the start 0, 5 and 8 mm beside the stalk; a 20 px hole is bridged; a leaf over the piece gives no answer; a wide blade in place of the stem gives no answer; a crossing stalk 30 mm nearer is ignored; no branch seen gives 9 mm past the surface.
- [ ] Implement; run; commit.

### Task 3: use it in the close-up
**Files:** modify `cam_gateway_core.py` (`CamConfig.from_leaf = True`, `refine_cut_trace`); test `test_cam_gateway_core.py`.
**Consumes:** Tasks 1 and 2. **Produces:** the result of `refine_cut_trace` gains `method` ("leaf" or "stem"); `stem_seen` is True for "leaf".
- [ ] Tests: with a piece and the stored stem moved by 14 mm the cut stays within 4 mm of the truth and `method == "leaf"`; without a piece the answer equals the present one; `from_leaf=False` equals the present one.
- [ ] Implement; run both packages' tests; commit.

### Task 4: the trial
**Files:** create `tools/a5_sim/leaf_trace_bench.py`, `tools/real_d405/eval_leaf_to_stem.py`; amend `RULES.md`.
- [ ] Write the limits and the counting rule into RULES.md; commit.
- [ ] Rebuild the pieces from the saved scans; set up on `c11` + `c13`; commit the frozen settings.
- [ ] Run `c14` + `c15` once (3 noise draws) and the real recording; write the verdict; commit.

### Task 5: angles (only if Task 4 passes)
**Files:** modify `close_up_views` in `cam_gateway_core.py`; test there.
- [ ] Samples and direction come from the piece; angles that show it in front of the stem rank lower. Test with a piece pointing at the camera.
- [ ] Render the new ranking on the recorded plants; report; stop. The next mission is a separate go.

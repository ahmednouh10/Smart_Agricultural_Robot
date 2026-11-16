# Checks of the 2026-11-16 review fixes (Gazebo, headless; nothing on real hardware)

- `verify_fixes.sh`: starts the effort-mode sim, reads the live controller tolerances, checks that a second launch is
  refused while a gzserver runs, replays M3d-cal trajectories (targets 3,1,2,4..10,0,12,18,20) through
  `live_demo_b.run_traj` (transit: controller defaults; approach: `cut=True`, per-goal tolerances from
  `src/greenhouse_robot_bringup/config/cut_tolerances.yaml`), then kills gzserver and checks the launch shuts down.
- `tol_positive_control.py`: proves the per-goal cut tolerance is enforced: the same approach must SUCCEED with the real
  tolerances and ABORT (PATH_TOLERANCE_VIOLATED, -4) with an impossible 1e-5 tolerance. Start the sim first.

Results 2026-11-16: 14/14 moves and approaches successful; positive control PASS (0 / -4); shutdown: 0 processes left;
second launch refused. Earlier run with a 5 mm path tolerance on every motion: 8/14 aborted (mostly transit moves).
Limitation: the controller gate is 5 mm per joint during the approach; it does NOT enforce R3 (1 mm from the line).
The measured 3-4 mm near-reach deviation passes it; R3 is still checked by the analysis scripts.

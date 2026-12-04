# One-leaf demo: detection to cut (stage-1 pipeline, live in physics)

Hybrid, standalone (no ROS orchestration, no visual servoing). Two steps:

1. `run_demo.sh MIRROR_MJCF OUT_DIR [LEAF]` (needs `source /tmp/p2env.sh`, venv `~/venvs/yolo`):
   starts the existing physics (`mission_sim.launch.py world:=tomato_aisle headless:=true visual:=false`,
   approved controller gains, `greenhouse.leaf_cut` shear plugin) with `LEAF_CUT_RECORD`, and runs
   `demo_live.py`: it drives the base and arm through the real controllers, renders the D405 (NVIDIA EGL)
   from the MEASURED state, runs YOLO best.pt (CUDA) and the stage-1 code (`optionb_a4.py`: Q4 selection,
   stem + petiole RANSAC, A4 view search, next-best views, 4-5 cm cut rule with 26 mm clearance, pre-cut
   re-look), then executes the cut with `Mission.cut_leaf` (existing mechanism). Output: `events.json`,
   `rec.*` (qpos at 100 Hz). Thermal watchdog built in (pause >= 78 C, resume <= 65 C).
2. `demo_video.py MIRROR_MJCF OUT_DIR OUT.mp4 [--leaf L] [--preview T1,T2,..]`: re-renders the recorded
   physics (overview + wrist D405 with overlays, checklist, captions, compressed computation pauses,
   time-lapse for drives) and streams frames to ffmpeg (h264_nvenc, fallback libx264). Ground truth is used
   only for the final on-screen check.

Honest limits: ideal depth (no sensor noise); the pipeline runs live but the video is rendered afterwards
from the recorded physics; computation pauses and drives are shown compressed (badges on screen).
Leaf a2_L2 was used instead of a2_L1: at the a2_L1 pre-cut pose the wrist touches the neighbouring
petiole of a2_L2 (0.5 mm), and the mission cuts top-down, so a2_L2 is cut first.

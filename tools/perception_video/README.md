# Perception demonstration video (generator)

`make_video.py` builds `docs/presentation/Perception_Problems_and_Methods.mp4` (1280x720, 30 fps, H.264, no audio, about 4 minutes). The MP4 is large and is NOT committed.

```
cd <worktree>
nice -n 19 ~/venvs/yolo/bin/python tools/perception_video/make_video.py OUT.mp4
nice -n 19 ~/venvs/yolo/bin/python tools/perception_video/make_video.py OUT.mp4 --stills DIR "7:20,8:12"   # JPEG layout checks only (chapter:seconds)
```

Laptop rules built in: frames are streamed raw into ffmpeg (`h264_nvenc`; no frame image is written to disk); MuJoCo renders on the NVIDIA GPU
through EGL (`greenhouse_perception.mirror` selects the vendor file before MuJoCo is imported; never the AMD iGPU); YOLO runs on CUDA with 2 threads;
the thermal guard (`vlib.Guard`) waits for CPU <= 65 C before starting, polls every 2.5 s, pauses at >= 78 C and resumes at <= 65 C.

Every number on screen is read or recomputed, never typed: `pv_data.py` reads `ros2_ws/sim_results/perception/{results,optionb_results,optionb_ms_results,
optionb_ms_estimates,jaw_capture}.json`, the limits from `RULES.md`, the spike result from `PERCEPTION_DESIGN.md`, and recomputes from the saved frames
(`/tmp/p2/frames/*_best.npz`) and the MJCF (`/tmp/p2/ph/robot.xml`): view angles, stalk / stem pixels, stalk visibility, the drawn-versus-physical gap (rachis
mesh ring centres against the capsule axis), YOLO detections of real photos / old stills / new renders.

Files: `make_video.py` (chapters, timeline, caption scheduler, main), `pv_data.py` (numbers, model findings, frame analysis, YOLO), `pv_world.py`
(GPU rendering of the posed simulation model, multi-stop scan views), `vlib.py` (drawing, guard, ffmpeg sink / clip reader).

## Storyboard (times approximate; chapters cross-fade 0.4 s; each starts with a 1.4 s title card)
1. Title (6 s).
2. The task (15 s): simulation footage (`aisle_operation_720p.mp4`, two short clips) and the shear capture region drawn to scale (jaw_capture.json).
3. The perception chain (15 s): camera, YOLO (best.pt, fixed), 3-D points, cut point, arm; thumbnails from a saved frame and a GPU render.
4. What the model is (20 s): best.pt run on real photos: boxes, the leaflet-base keypoint, label accuracy on the PlantVillage photos.
5. Problem 1, unrealistic leaves (15 s): old synthetic still vs the spike vs a new GPU render with photo-textured leaves.
6. Method 1, leaflet keypoints to the cut point (30 s): idea drawing, YOLO on a saved wrist frame, result bars (P3, P5, P7), why it failed.
7. Method 2, option B one parking spot (35 s): idea, "what the camera sees" masks (success from the side, failure end-on), per-leaf chart, B1-B4.
8. Method 3, more parking spots (35 s): live GPU render: the base slides between the three stops, the wrist-camera view of one leaf that failed before, top-view
   schematic, single versus multi-stop results.
9. Problem found, drawn versus physical stalk (25 s): GPU close-up with the hidden collision capsule made visible, gap versus distance from the stem.
10. Idea, cut closer to the stem (20 s): stalk visibility and worst-case gap at 3-6 cm, stem clearance risk.
11. Scoreboard (20 s): methods x problems, solved / partly / not solved / not applicable, one-line why.
12. Next steps (10 s).

Footage kinds: real simulation footage (chapter 2 clips only), frames rendered for the video on the GPU from the posed simulation model (kinematic, no physics;
chapters 3, 5, 8, 9), saved camera frames from the evaluation runs (chapters 3, 6, 7), real photos (chapter 4), drawn graphics (all other pictures).

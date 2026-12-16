Offline study behind `greenhouse_perception/stalk_tracker.py` (2026-12-16). Scratch quality, kept as evidence. `rms_clouds.py <run>` re-renders the depth of every alignment of a
recorded run (with small pose changes) and saves the clouds with the true stalk position; `clutter2.py` compares the fits on clean, noisy and leaflet-covered clouds; `final.py` runs the
robot's own `refine_cut` + `measure_cut` on them. They read the paths in `$J` and `~/.ros/a5_runs`.

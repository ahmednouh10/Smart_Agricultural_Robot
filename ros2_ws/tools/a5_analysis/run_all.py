#!/usr/bin/env python3
"""Run the four A5 analysis scripts in order (pure Python, a few seconds in total), then render the design note from the JSON results."""
import subprocess
import sys
import os

HERE = os.path.dirname(os.path.abspath(__file__))
for s in ("a5_geometry_final30.py", "a5_latency_budget.py", "a5_stroke_singularity.py", "a5_leaf_time_budget.py", "render_note.py"):
    print("==", s, flush=True)
    subprocess.run([sys.executable, os.path.join(HERE, s)], check=True, cwd=HERE, stdout=subprocess.DEVNULL if s != "render_note.py" else None)

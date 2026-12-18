"""Shared test setup: a private DDS domain per pytest session (parallel agents must not cross-talk), results JSON writer."""
import json
import os
import pathlib
import random
import sys

# MUST happen before rclpy is imported anywhere
os.environ["ROS_DOMAIN_ID"] = str(random.choice([d for d in range(60, 101) if d not in (80, 81)]))   # 80 and 81 belong to the simulation campaigns
os.environ["ROS_LOCALHOST_ONLY"] = "1"
sys.path.insert(0, str(pathlib.Path(__file__).parent))

import pytest  # noqa: E402

PKG = pathlib.Path(__file__).resolve().parent.parent
RESULTS = PKG.parent.parent / "sim_results" / "a5" / "phase2_d" / "results.json"
_results = {}


def record(key, value):
    """Store a measured value; written to results.json at the end of the session (generated numbers only)."""
    _results[key] = value


@pytest.fixture(scope="session", autouse=True)
def ros_context():
    import rclpy
    rclpy.init()
    yield
    rclpy.shutdown()
    if _results:
        RESULTS.parent.mkdir(parents=True, exist_ok=True)
        _results["_domain_id"] = os.environ["ROS_DOMAIN_ID"]     # a full session overwrites the file (no stale numbers)
        RESULTS.write_text(json.dumps(_results, indent=1, sort_keys=True, default=float))

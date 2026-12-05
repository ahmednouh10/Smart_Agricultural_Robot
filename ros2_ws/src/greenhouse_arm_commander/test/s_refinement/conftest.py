"""Test setup for the S part of greenhouse_arm_commander (servo_gate, align_core, standoff_aligner).

Isolation: other agents run ROS tests on the same laptop at the same time (mock servers on the same topic names), so every pytest process picks
its own DDS domain and stays on localhost. Generated numbers of the tests are collected in ``NUMBERS`` and written to a JSON file at the end
(``A5_TEST_NUMBERS`` or docs/rnd/2026-12-05/drafts/servo/phase2/test_numbers.json); the design note and the report quote that file only.
"""
import json
import os
import pathlib
import sys

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = str(110 + os.getpid() % 100)
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))   # the package source dir, so tests run without an install

import pytest  # noqa: E402

NUMBERS: dict = {}


@pytest.fixture(scope="session")
def numbers():
    return NUMBERS


@pytest.fixture(scope="session", autouse=True)
def ros_context():
    import rclpy
    rclpy.init()
    yield
    rclpy.try_shutdown()


def pytest_sessionfinish(session, exitstatus):
    default = pathlib.Path(__file__).resolve().parents[5] / "docs/rnd/2026-12-05/drafts/servo/phase2/test_numbers.json"
    out = pathlib.Path(os.environ.get("A5_TEST_NUMBERS", default))
    if NUMBERS and (out.parent.exists() or os.environ.get("A5_TEST_NUMBERS")):
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(NUMBERS, indent=1, sort_keys=True))

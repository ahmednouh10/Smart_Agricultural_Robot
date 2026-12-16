"""The fits give the same result in the worker process, and a dead worker does not lose a leaf."""
import os

import numpy as np

from greenhouse_a5_bringup import cam_gateway_core as C
from greenhouse_a5_bringup.fit_worker import FitWorker
from greenhouse_perception.petiole_finder import steady_stem  # noqa: F401  (import check of the worker's dependency)


def die():
    if os.environ.get("PARENT_OF_FIT_WORKER") != str(os.getpid()):
        os._exit(1)
    return "computed in the node"


def cloud():
    rng = np.random.default_rng(0)
    d = np.array([0.2, -1.0, 0.05]) / np.linalg.norm([0.2, -1.0, 0.05])
    a = np.cross(d, [0, 0, 1.0])
    a /= np.linalg.norm(a)
    b, t, th = np.cross(d, a), rng.uniform(0, 0.1, 3000), rng.uniform(-np.pi / 2, np.pi / 2, 3000)
    J = np.array([1.0, 0.5, 0.40])
    return J + np.outer(t, d) + 0.0025 * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b)), dict(cut=J + 0.045 * d, junction=J, dir=d, r=0.0025)


def test_same_result_and_recovery():
    os.environ["PARENT_OF_FIT_WORKER"] = str(os.getpid())
    msgs, (P, ref) = [], cloud()
    w = FitWorker(msgs.append)
    try:
        assert np.array_equal(w.call(C.measure_cut, P, ref), C.measure_cut(P, ref))
        assert w.call(die) == "computed in the node" and len(msgs) == 1
        assert np.array_equal(w.call(C.measure_cut, P, ref), C.measure_cut(P, ref))      # the new worker works
    finally:
        w.close()

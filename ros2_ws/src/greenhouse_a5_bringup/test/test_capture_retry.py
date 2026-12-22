"""capture(): a lost image of a colour + depth pair leads to a new request, not to a lost leaf."""
import pytest

pytest.importorskip("rclpy")
from greenhouse_a5_bringup.cam_perception_gateway import CamPerceptionGateway as G  # noqa: E402


class Fake:
    def __init__(self, answers):
        self.answers, self.events, self.calls = list(answers), [], 0

    def _capture_once(self, timeout=None):
        self.calls += 1
        return self.answers.pop(0)

    def _event(self, kind, **kw):
        self.events.append((kind, kw))


def test_lost_pair_is_requested_again():
    f = Fake([None, None, "pair"])
    assert G.capture(f) == "pair" and f.calls == 3 and len(f.events) == 2


def test_dead_camera_still_ends():
    f = Fake([None] * 10)
    assert G.capture(f) is None and f.calls == 4


def test_frame_stamped_just_before_the_request_is_asked_again():
    """The camera answered with a frame 2 ms older than the request: one more request, then the next frame is used."""
    import threading
    import types

    import numpy as np
    from greenhouse_perception.camera_model import Intrinsics
    f = types.SimpleNamespace(_depth_ev=threading.Condition(), _last_depth=(9.0, None), _color={10.2: "img"}, _lock=threading.RLock(), intr=Intrinsics.from_fovy(8, 6),
                              cam_tool=(np.eye(3), np.zeros(3)), sent=0)
    f._now = lambda: 10.0
    f.T_odom_cam = lambda t: np.eye(4)

    def publish(_):
        f.sent += 1
        stamp = {1: 9.998, 2: 10.2}[f.sent]

        def answer():
            with f._depth_ev:
                f._last_depth = (stamp, np.full((6, 8), 0.4))
                f._depth_ev.notify_all()
        threading.Timer(0.02, answer).start()
    f._pub_req = types.SimpleNamespace(publish=publish)
    import greenhouse_a5_bringup.cam_perception_gateway as M
    keep, M.image_to_array = M.image_to_array, lambda m: m
    try:
        r = G._capture_once(f, timeout=1.0)
    finally:
        M.image_to_array = keep
    assert r is not None and r[3] == 10.2 and f.sent == 2 and np.isfinite(r[1]).all()


def test_given_up_leaf_is_not_measured_any_more():
    import types

    from greenhouse_a5_bringup.leaf_register import LeafRegister
    from greenhouse_interfaces.srv import Blacklist
    f = types.SimpleNamespace(state=types.SimpleNamespace(blacklist=lambda *a: None), station=1, active="a", _event=lambda *a, **k: None, _now=lambda: 0.0, register=LeafRegister())
    rq = Blacklist.Request()
    rq.leaf_id = "b"
    G._srv_blacklist(f, rq, Blacklist.Response())
    assert f.active == "a"
    rq.leaf_id = "a"
    G._srv_blacklist(f, rq, Blacklist.Response())
    assert f.active is None


def test_ready_check_needs_a_fresh_picture_with_depth():
    import types

    import numpy as np
    from std_srvs.srv import Trigger
    d = np.full((4, 4), np.nan)
    for frame, ok in ((None, False), (("rgb", d, None, 0.0), False), (("rgb", np.zeros((4, 4)), None, 0.0), False), (("rgb", np.full((4, 4), 0.3), None, 0.0), True)):
        f = types.SimpleNamespace(capture=lambda timeout, attempts, fr=frame: fr, _event=lambda *a, **k: None)
        r = G._srv_ready(f, None, Trigger.Response())
        assert r.success is ok and r.message


def test_pose_history_refuses_a_pose_that_is_too_far_in_time():
    """Review 2026-12-22 (N12): with a gap in /odom or /joint_states the picture was placed with an old pose, before the first sample with a later one."""
    from greenhouse_a5_bringup.cam_perception_gateway import History
    h = History()
    assert h.at(1.0) is None
    h.add(10.0, "a")
    h.add(10.2, "b")
    assert h.at(10.1) == "a" and h.at(10.25) == "b"
    assert h.at(10.6) == "b" and h.at(10.71) is None                               # up to 0.5 s old
    assert h.at(9.99) is None                                                       # no sample yet at that time


def test_live_target_waits_longer_than_a_normal_capture():
    """Review 2026-12-22: the limit was 1.0 s, a normal capture takes 0.95 s (median, real_c17): 169 of 315 pictures were given up just before they arrived."""
    import types
    seen = []
    f = types.SimpleNamespace(active="a", refined={"a": {}}, _event=lambda *a, **k: None)
    f.capture = lambda timeout=None, attempts=4: seen.append(timeout)
    G._stream_target(f)
    assert seen and seen[0] >= 2 * 0.95

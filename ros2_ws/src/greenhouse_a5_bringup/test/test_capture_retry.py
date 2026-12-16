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

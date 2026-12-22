"""The fixed test set: what is read back equals what was saved, a changed file is noticed, and the comparison calls a worse method worse."""
import json, os, pickle, sys, zlib
import numpy as np, pytest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cut_point_set as S
from greenhouse_a5_bringup import cam_gateway_core as C
from greenhouse_perception.camera_model import Intrinsics


def small(folder):
    os.makedirs(folder / "model"); (folder / "model" / "robot_mission.urdf").write_text("<robot/>")
    tr = C.Track("cam1_left_0", "left", np.array([1.0, 0.4, 0.5]), np.array([1.0, 0.45, 0.5]), np.array([0, -1.0, 0]), np.array([1.0, 0.45])); tr.piece = np.ones((3, 3)); tr.piece_cost = 0.2
    pic = lambda v: dict(q=np.arange(4.0), cam=np.eye(4), depth=zlib.compress(np.full((480, 848), v, np.uint16).tobytes()), shown=0.9, forecast=1.0)
    B = dict(model=str(folder / "model"), seed=99, stop=2, base=dict(p=np.zeros(3), quat=np.array([1.0, 0, 0, 0])), intr=Intrinsics.from_fovy(848, 480), T={"a2_L1": dict(gap_mm=12.0, petiole_curve_world=[[0, 0, 0], [0, 1, 0]])},
             stems={"plant": np.ones((4, 3))}, leaves=[dict(id="cam1_left_0", leaf="a2_L1", planned=True, why="", track=tr, pictures=[pic(3000), pic(4000)])])
    pickle.dump(B, open(folder / "s99_2.pkl", "wb")); return B


def test_what_is_read_back_is_what_was_saved(tmp_path):
    B = small(tmp_path); S.make(str(tmp_path), str(tmp_path / "set"), str(tmp_path / "manifest.json"))
    man = json.load(open(tmp_path / "manifest.json")); assert man["stops"] == 1 and man["records"] == 1 and man["pictures"] == 2
    A = S.load(str(tmp_path / "set"), "s99_2"); a, b = A["leaves"][0], B["leaves"][0]
    assert A["seed"] == 99 and A["intr"] == B["intr"] and A["T"] == B["T"] and np.array_equal(A["stems"]["plant"], B["stems"]["plant"]) and os.path.exists(os.path.join(A["model"], "robot_mission.urdf"))
    for k, v in vars(b["track"]).items(): assert np.array_equal(getattr(a["track"], k), v), k
    assert [p["depth"] for p in a["pictures"]] == [p["depth"] for p in b["pictures"]] and np.array_equal(a["pictures"][1]["cam"], np.eye(4))
    assert not any(f.endswith(".pkl") for f in os.listdir(tmp_path / "set"))


def test_a_changed_or_missing_file_is_refused(tmp_path):
    small(tmp_path); m = str(tmp_path / "manifest.json"); S.make(str(tmp_path), str(tmp_path / "set"), m); S.check(str(tmp_path / "set"), m)
    f = tmp_path / "set" / "s99_2.json"; f.write_text(f.read_text().replace("12.0", "13.0"))
    with pytest.raises(SystemExit, match="s99_2.json"): S.check(str(tmp_path / "set"), m)
    f.unlink()
    with pytest.raises(SystemExit, match="s99_2.json"): S.check(str(tmp_path / "set"), m)


def test_a_set_is_never_overwritten(tmp_path):
    small(tmp_path); S.make(str(tmp_path), str(tmp_path / "set"), str(tmp_path / "m.json"))
    with pytest.raises(SystemExit): S.make(str(tmp_path), str(tmp_path / "set"), str(tmp_path / "m.json"))


def rows(*outcomes): return [dict(seed=1, stop=1, id=f"c{i}", leaf="healthy" if o == "healthy leaf" else f"L{i}", method="present", outcome=o) for i, o in enumerate(outcomes)]


@pytest.mark.parametrize("new, word", [(("right", "right", "wrong"), "SAME"), (("right", "right", "not found"), "BETTER"), (("right", "wrong", "wrong"), "WORSE"), (("right", "not found", "wrong"), "WORSE"), (("right", "not found", "not found"), "MIXED")])
def test_verdict(new, word):
    v = S.compare(rows("right", "right", "wrong"), rows(*new)); assert v["verdict"] == word
    assert len(v["changed"]) == sum(a != b for a, b in zip(("right", "right", "wrong"), new))


def test_a_cut_on_a_healthy_leaf_counts_as_wrong():
    assert S.count(rows("right", "healthy leaf", "no path"))["bad_cuts"] == 1 and S.count(rows("right", "healthy leaf", "no path"))["good"] == 2      # no path = right point, arm cannot reach it (student 2026-12-19)


def test_only_the_same_records_are_compared():
    with pytest.raises(SystemExit): S.compare(rows("right"), rows("right", "right"), subset=False)
    assert S.compare(rows("right", "wrong"), rows("right"), subset=True)["verdict"] == "SAME"


def test_summary_is_written_from_the_saved_scores(tmp_path):
    save = lambda n, m, rows: json.dump(dict(method=m, quick=False, count=S.count(rows), rows=rows), open(tmp_path / n, "w"))
    save("reference.json", "present", rows("right", "right", "wrong", "healthy leaf")); save("score_G.json", "G", rows("right", "right", "wrong", "route unclear")[:3] + [dict(rows("healthy leaf")[0], id="c3", outcome="route unclear")])
    t = S.summary(str(tmp_path)).splitlines(); line = lambda n: next(x for x in t if x.startswith("| " + n))
    assert line("present").startswith("| present (reference) | 2 | 1 | 1 | 0 | 1.0 |") and line("G").startswith("| G | 2 | 1 | 0 | 1 | 0.5 | BETTER |")


def test_real_photos_any_changed_stalk_is_reported():
    old = dict(answers=2, G2=dict(median_mm=2.0), stalks=[dict(frame=1, ok=True, cut_mm=1.0, ms=5.0), dict(frame=2, ok=True, cut_mm=3.0, ms=5.0)])
    same = json.loads(json.dumps(old)); same["stalks"][0]["ms"] = 9.0; assert S.compare_real(old, same) == []                       # the run time is not a result
    new = json.loads(json.dumps(old)); new["stalks"][1]["cut_mm"] = 4.0; assert [c["frame"] for c in S.compare_real(old, new)] == [2]
    with pytest.raises(SystemExit): S.compare_real(old, dict(old, stalks=old["stalks"][:1]))

"""A5 Phase 2 (agent O): light tests of the OctoMap switch in move_group.launch.py. No simulation, no GPU, no move_group process.
Pass rules (written before the tests were run): docs/rnd/2026-12-05/PHASE2_TESTS_O.md, ids T0 to T10 appear in the test names.
Needs the package built and installed (the launch reads the installed share directory), like every launch of this package.
"""
import ast
import copy
import glob
import hashlib
import importlib.util
import json
import os
import re
import subprocess
import sys

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.utilities import evaluate_parameters

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_SRC = os.path.dirname(HERE)
WS_SRC = os.path.dirname(PKG_SRC)
NEW_LAUNCH = os.path.join(PKG_SRC, "launch", "move_group.launch.py")
BASELINE = os.path.join(HERE, "fixtures", "move_group_baseline.launch.py.txt")
BASELINE_SHA256 = "27391528303793cd3729616569bfcc5f0162c2b0d412c3b139eb3c8ed177a8dc"     # launch/move_group.launch.py at commit 612d519
SENSORS_YAML = os.path.join(PKG_SRC, "config", "sensors_3d_d405.yaml")
SIM_CAMERA = os.path.join(WS_SRC, "greenhouse_perception", "greenhouse_perception", "d405_sim_camera.py")
SENSOR_KEYS = ("sensors", "d405_depth", "octomap_resolution")          # the only parameters octomap:=true may add


# ----------------------------------------------------------------------------------------------------------------- helpers
def load_launch(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_baseline():       # .txt extension (not a launch file for colcon/ament): load through an explicit loader
    from importlib.machinery import SourceFileLoader
    loader = SourceFileLoader("mg_baseline", BASELINE)
    spec = importlib.util.spec_from_loader("mg_baseline", loader)
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def baseline():
    return _load_baseline()


@pytest.fixture(scope="module")
def new():
    return load_launch(NEW_LAUNCH, "mg_new")


def declared_args(mod):
    """{name: default string} of the DeclareLaunchArgument entities of generate_launch_description()."""
    out = {}
    for e in mod.generate_launch_description().entities:
        if isinstance(e, DeclareLaunchArgument):
            out[e.name] = "".join(s.text for s in e.default_value) if e.default_value else None
    return out


def context_for(mod, **overrides):
    ctx = LaunchContext()
    for k, v in declared_args(mod).items():
        ctx.launch_configurations[k] = v
    for k, v in overrides.items():
        if k in declared_args(mod):
            ctx.launch_configurations[k] = v
    return ctx


def perform(x, ctx):
    if isinstance(x, (list, tuple)):
        if x and all(hasattr(i, "perform") for i in x):
            return perform_substitutions(ctx, list(x))
        return [perform(i, ctx) for i in x]
    return x.perform(ctx) if hasattr(x, "perform") else x


def describe(node, ctx):
    """Everything a launch Node hands to the process that can change move_group's behaviour, as plain JSON-able data."""
    params = evaluate_parameters(ctx, node._Node__parameters)
    return dict(
        package=node.node_package, executable=node.node_executable,
        output=perform(getattr(node, "_ExecuteLocal__output", None), ctx),
        parameters=json.loads(json.dumps(params, sort_keys=True, default=str)),
        remappings=[[perform(a, ctx), perform(b, ctx)] for a, b in node._Node__remappings],
        env=sorted([perform(k, ctx), perform(v, ctx)] for k, v in (node.additional_env or [])),
    )


def move_group_node(mod, **overrides):
    ctx = context_for(mod, **overrides)
    nodes = mod.launch_setup(ctx)
    assert len(nodes) == 1, "rviz:=false must give exactly the move_group node"
    return nodes[0], ctx


def diff(a, b, path=""):
    """List of differences between two JSON-like structures (positive-control friendly comparator)."""
    if type(a) != type(b):
        return [path + ": type %s vs %s" % (type(a).__name__, type(b).__name__)]
    if isinstance(a, dict):
        out = []
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append("%s/%s: only in %s" % (path, k, "second" if k not in a else "first"))
            else:
                out += diff(a[k], b[k], path + "/" + str(k))
        return out
    if isinstance(a, list):
        if len(a) != len(b):
            return ["%s: length %d vs %d" % (path, len(a), len(b))]
        return [d for x, y in zip(a, b) for d in diff(x, y, path + "[]")]
    return [] if a == b else ["%s: %r vs %r" % (path, a, b)]


def flat_params(desc):
    """Merge the evaluated parameter dicts of a described node into one dict (later entries win, as in ROS)."""
    merged = {}
    for p in desc["parameters"]:
        assert isinstance(p, dict), "expected inline dict parameters, got %r" % (p,)
        merged.update(p)
    return merged


def read_lib_bytes(pkg, pattern):
    paths = glob.glob(os.path.join(get_package_prefix(pkg), "lib", pattern))
    assert paths, "library %s not found under %s" % (pattern, get_package_prefix(pkg))
    return open(sorted(paths)[0], "rb").read()


def unknown_names(names, lib_bytes):
    """Names that do not occur as a whole NUL-terminated string in the library (a typo would be silently ignored by MoveIt)."""
    return [n for n in names if not re.search(rb"(?<![A-Za-z0-9_])" + re.escape(n.encode()) + rb"\0", lib_bytes)]


def published(path):
    """{topic: message class name} for every self.create_publisher(Type, "topic", ...) call in a python file (static, ast)."""
    out = {}
    for n in ast.walk(ast.parse(open(path).read())):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "create_publisher"
                and len(n.args) >= 2 and isinstance(n.args[1], ast.Constant) and isinstance(n.args[0], ast.Name)):
            out[n.args[1].value] = n.args[0].id
    return out


def publisher_qos(path, topic):
    for n in ast.walk(ast.parse(open(path).read())):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "create_publisher"
                and len(n.args) >= 3 and isinstance(n.args[1], ast.Constant) and n.args[1].value == topic):
            return ast.unparse(n.args[2])
    return None


def image_transport_info_topic(image_topic):
    """image_transport: the camera_info topic is 'camera_info' in the same namespace as the base image topic."""
    return image_topic.rsplit("/", 1)[0] + "/camera_info"


@pytest.fixture(scope="module")
def sensors():
    return yaml.safe_load(open(SENSORS_YAML))


# ----------------------------------------------------------------------------------------------------------------- T0, T1, T2
def test_T0_baseline_fixture_is_the_original_launch():
    assert hashlib.sha256(open(BASELINE, "rb").read()).hexdigest() == BASELINE_SHA256


def test_T1_sensors_file_holds_the_decided_values(sensors):
    s = sensors["d405_depth"]
    assert sensors["octomap_resolution"] == 0.01
    assert sensors["sensors"] == ["d405_depth"]
    assert "octomap_frame" not in sensors                                       # no effect in 2.5.10 (OCTOMAP_DESIGN 1.2)
    assert s["sensor_plugin"] == "occupancy_map_monitor/DepthImageOctomapUpdater"
    assert s["image_topic"] == "/camera/aligned_depth_to_color/image_raw"
    assert s["padding_offset"] == 0.01 and s["padding_scale"] == 0.0
    assert s["near_clipping_plane_distance"] == 0.08
    assert s["far_clipping_plane_distance"] == 0.5
    assert s["shadow_threshold"] == 0.01
    assert "filtered_cloud_topic" not in s                                      # debug only, stays off in runs
    assert set(sensors) == {"octomap_resolution", "sensors", "d405_depth"}


def test_T2_parameter_names_and_types_match_the_installed_moveit(sensors):
    updater = read_lib_bytes("moveit_ros_perception", "libmoveit_depth_image_octomap_updater_core.so*")
    occ = read_lib_bytes("moveit_ros_occupancy_map_monitor", "libmoveit_ros_occupancy_map_monitor.so*")
    block = sensors["d405_depth"]
    assert unknown_names([k for k in block if k != "sensor_plugin"], updater) == []
    assert unknown_names(["sensor_plugin", "octomap_resolution", "sensors"], occ) == []
    xml = open(os.path.join(get_package_share_directory("moveit_ros_perception"), "depth_image_octomap_updater_plugin_description.xml")).read()
    assert block["sensor_plugin"] in xml
    for k in ("padding_offset", "padding_scale", "near_clipping_plane_distance", "far_clipping_plane_distance", "shadow_threshold", "max_update_rate"):
        assert type(block[k]) is float, k                                      # declared as double: an int would be rejected
    for k in ("queue_size", "skip_vertical_pixels", "skip_horizontal_pixels"):
        assert type(block[k]) is int, k
    assert type(sensors["octomap_resolution"]) is float
    assert all(isinstance(x, str) for x in sensors["sensors"])
    # positive control: a misspelt name must be reported by the same checker
    assert unknown_names([k for k in block if k != "sensor_plugin"] + ["padding_offest"], updater) == ["padding_offest"]


# ----------------------------------------------------------------------------------------------------------------- T3
PARITY_CASES = [
    {},                                                          # all defaults
    {"octomap": "false"},                                        # explicit
    {"octomap": "false", "sim_mode": "gazebo", "use_sim_time": "true"},
    {"octomap": "false", "kinematics": "kinematics.yaml"},
    {"octomap": "false", "pipelines": "ompl,chomp,pilz_industrial_motion_planner",
     # octomap-only arguments must be ignored when octomap is false
     "octomap_gl": "software", "depth_info_topic": "/x/camera_info", "octomap_resolution": "0.05"},
]


@pytest.mark.parametrize("case", PARITY_CASES, ids=lambda c: ",".join("%s=%s" % kv for kv in c.items()) or "defaults")
def test_T3_octomap_false_is_identical_to_the_baseline_launch(baseline, new, case):
    base_args = {k: v for k, v in case.items() if k in declared_args(baseline)}
    nb, cb = move_group_node(baseline, **base_args)
    nn, cn = move_group_node(new, **case)
    db, dn = describe(nb, cb), describe(nn, cn)
    assert diff(db, dn) == []
    assert dn["remappings"] == [] and dn["env"] == []
    merged = flat_params(dn)
    for key in SENSOR_KEYS:
        assert not any(k == key or k.startswith(key + ".") for k in merged), key


def test_T3_comparator_positive_controls(baseline):
    nb, cb = move_group_node(baseline)
    d = describe(nb, cb)
    changed = copy.deepcopy(d)
    changed["parameters"][-1]["use_sim_time"] = not changed["parameters"][-1]["use_sim_time"]
    assert diff(d, changed) != []                                # a changed parameter is seen
    remap = copy.deepcopy(d)
    remap["remappings"].append(["/a", "/b"])
    assert diff(d, remap) != []                                  # an added remap is seen
    env = copy.deepcopy(d)
    env["env"].append(["LIBGL_ALWAYS_SOFTWARE", "1"])
    assert diff(d, env) != []                                    # an added environment variable is seen
    assert diff(d, copy.deepcopy(d)) == []


# ----------------------------------------------------------------------------------------------------------------- T4, T5, T6
@pytest.fixture(scope="module")
def on_off(new):
    n_off, c_off = move_group_node(new)
    n_on, c_on = move_group_node(new, octomap="true")
    return describe(n_off, c_off), describe(n_on, c_on)


def test_T4_octomap_true_adds_only_the_sensor_block(on_off, sensors):
    off, on = on_off
    p_off, p_on = flat_params(off), flat_params(on)
    added = {k: v for k, v in p_on.items() if k not in p_off}
    assert set(p_off) <= set(p_on)
    assert diff({k: p_on[k] for k in p_off}, p_off) == []                      # nothing existing changed
    expected = {"sensors": sensors["sensors"], "octomap_resolution": sensors["octomap_resolution"]}
    expected.update({"d405_depth." + k: v for k, v in sensors["d405_depth"].items()})
    flat_added = {}
    for k, v in added.items():
        if k == "d405_depth" and isinstance(v, dict):
            flat_added.update({"d405_depth." + kk: vv for kk, vv in v.items()})
        else:
            flat_added[k] = v
    assert diff(json.loads(json.dumps(flat_added, sort_keys=True)), json.loads(json.dumps(expected, sort_keys=True))) == []


def test_T4_comparator_positive_control(on_off):
    off, on = on_off
    p_off = flat_params(off)
    broken = dict(p_off)
    k = next(iter(p_off))
    broken[k] = "changed"
    assert diff({k: p_off[k]}, {k: broken[k]}) != []


def test_T5_remap_and_resolution_override(new):
    n, c = move_group_node(new, octomap="true")
    d = describe(n, c)
    assert d["remappings"] == [["/camera/aligned_depth_to_color/camera_info", "/camera/color/camera_info"]]
    n, c = move_group_node(new, octomap="true", depth_info_topic="")
    assert describe(n, c)["remappings"] == []
    n, c = move_group_node(new, octomap="true", depth_info_topic="/other/camera_info")
    assert describe(n, c)["remappings"] == [["/camera/aligned_depth_to_color/camera_info", "/other/camera_info"]]
    n, c = move_group_node(new, octomap="true", octomap_resolution="0.02")
    d = describe(n, c)
    assert d["parameters"][-1] == {"octomap_resolution": 0.02} and type(d["parameters"][-1]["octomap_resolution"]) is float
    assert flat_params(d)["octomap_resolution"] == 0.02                    # the override wins over the file value 0.01
    n, c = move_group_node(new, octomap="true", octomap_resolution="")
    assert flat_params(describe(n, c))["octomap_resolution"] == 0.01


NVIDIA_ENV = [["__GLX_VENDOR_LIBRARY_NAME", "nvidia"], ["__NV_PRIME_RENDER_OFFLOAD", "1"]]


@pytest.mark.parametrize("mode,expected", [(None, NVIDIA_ENV), ("nvidia", NVIDIA_ENV), ("software", [["LIBGL_ALWAYS_SOFTWARE", "1"]]), ("none", [])])
def test_T6_rendering_environment(new, mode, expected):
    kw = {"octomap": "true"}
    if mode is not None:
        kw["octomap_gl"] = mode
    n, c = move_group_node(new, **kw)
    env = describe(n, c)["env"]
    assert env == expected
    names = {k for k, _ in env}
    assert not names & {"DRI_PRIME", "MESA_LOADER_DRIVER_OVERRIDE"}          # nothing selects the AMD iGPU
    if mode in (None, "nvidia"):
        assert "LIBGL_ALWAYS_SOFTWARE" not in names                           # NVIDIA path never silently falls back to the CPU renderer
    if mode == "software":
        assert not any(k.startswith("__NV") or k.startswith("__GLX") for k in names)


def test_T6_invalid_gl_mode_and_octomap_false_env(new):
    with pytest.raises(RuntimeError):
        move_group_node(new, octomap="true", octomap_gl="amd")
    for mode in ("nvidia", "software", "none"):
        n, c = move_group_node(new, octomap="false", octomap_gl=mode)
        assert describe(n, c)["env"] == []


# ----------------------------------------------------------------------------------------------------------------- T7
def test_T7_remap_targets_exist_in_the_sim_camera_source(new, sensors):
    assert os.path.isfile(SIM_CAMERA), "sim camera source not found at %s" % SIM_CAMERA
    pub = published(SIM_CAMERA)
    image_topic = sensors["d405_depth"]["image_topic"]
    n, c = move_group_node(new, octomap="true")
    (src, dst), = describe(n, c)["remappings"]
    assert src == image_transport_info_topic(image_topic)                      # the name the updater really subscribes to
    assert pub.get(image_topic) == "Image"
    assert pub.get(dst) == "CameraInfo"
    assert src not in pub                                                      # not published by the sim camera: the remap is needed ...
    assert src.rsplit("/", 1)[0] == image_topic.rsplit("/", 1)[0]              # ... and decision 13 (a publisher line) is NOT needed
    assert publisher_qos(SIM_CAMERA, image_topic) == "qos_profile_sensor_data"  # BEST_EFFORT, matches the updater's sensor_data profile
    # positive controls of the static parser
    assert pub.get("/camera/color/image_raw") == "Image"
    assert "/camera/made_up_topic" not in pub
    assert image_transport_info_topic("/a/b/image_raw") == "/a/b/camera_info"


# ----------------------------------------------------------------------------------------------------------------- T8, T9
OLD_DEFAULTS = {"use_sim_time": "false", "sim_mode": "mock", "rviz": "false", "kinematics": "kinematics_analytic_plugin.yaml", "pipelines": "ompl"}


def test_T8_launch_arguments_and_defaults(baseline, new):
    b, n = declared_args(baseline), declared_args(new)
    assert {k: n[k] for k in b} == b == OLD_DEFAULTS
    assert set(n) - set(b) == {"octomap", "octomap_resolution", "depth_info_topic", "octomap_gl"}
    assert n["octomap"] == "false" and n["octomap_resolution"] in (None, "")
    assert n["depth_info_topic"] == "/camera/color/camera_info" and n["octomap_gl"] == "nvidia"


def test_T9_octomap_parameters_survive_launch_ros_normalisation(new):
    n, c = move_group_node(new, octomap="true")
    evaluated = evaluate_parameters(c, n._Node__parameters)
    merged = {}
    for p in evaluated:
        assert isinstance(p, dict)
        merged.update(p)
    sensor = merged["d405_depth"] if isinstance(merged.get("d405_depth"), dict) else {k[len("d405_depth."):]: v for k, v in merged.items() if k.startswith("d405_depth.")}
    assert sensor["near_clipping_plane_distance"] == 0.08 and sensor["padding_offset"] == 0.01
    assert merged["octomap_resolution"] == 0.01 and list(merged["sensors"]) == ["d405_depth"]


# ----------------------------------------------------------------------------------------------------------------- T10
def test_T10_self_filter_leak_script_selftest():
    script = os.path.join(os.path.dirname(WS_SRC), "tools", "a5_octomap", "self_filter_leak_test.py")
    assert os.path.isfile(script)
    r = subprocess.run([sys.executable, "-I", script, "--selftest"], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    assert json.loads(r.stdout.strip().splitlines()[-1]) == {"decoder": True, "geometry": True, "rule_o1": True}

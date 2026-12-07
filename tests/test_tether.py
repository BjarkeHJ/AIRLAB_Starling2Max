# tests/test_tether.py
""" attach layouts (ring | points), cable pairing and tether validation """

import copy
import math

import pytest

from starling2max import generate, tether
from starling2max.params import REPO_ROOT, load_params, model_names

TETHER_VARIANTS = [n for n in model_names() if "tether" in load_params(n)]


def _resolve(spec, **kw):
    return tether.resolve_attach(spec, "x", **kw)


# layouts...
def test_ring_points_counter_clockwise_from_phase():
    pts = _resolve({"ring": {"count": 4, "radius": 1.0, "z": -0.5, "phase_deg": 0}})
    assert pts == [(1.0, 0.0, -0.5), (0.0, 1.0, -0.5), (-1.0, 0.0, -0.5), (0.0, -1.0, -0.5)]


def test_ring_radius_frac_and_defaults_from_caller():
    pts = _resolve({"ring": {"radius_frac": 0.5}}, count=2, ref_radius=2.0, z_default=0.1)
    assert pts == [(1.0, 0.0, 0.1), (-1.0, 0.0, 0.1)]


def test_points_shared_z_and_override():
    pts = _resolve({"points": {"z": -0.02, "xyz": [[0.1, 0.1], [0.2, 0.2, -0.03]]}})
    assert pts == [(0.1, 0.1, -0.02), (0.2, 0.2, -0.03)]


def test_points_z_default_from_caller():
    assert _resolve({"points": {"xyz": [[0.1, 0.0]]}}, count=1, z_default=0.025) == [(0.1, 0.0, 0.025)]


@pytest.mark.parametrize("spec, kw, msg", [
    ({}, {}, "exactly one of"),
    ({"ring": {"count": 1, "radius": 1, "z": 0}, "points": {"xyz": [[0, 0, 0]]}}, {}, "exactly one of"),
    ({"points": [[0, 0, 0]]}, {}, "must be a mapping"),
    ({"points": {"xyz": []}}, {}, "no attach points"),
    ({"points": {"xyz": [[0, 0]]}}, {}, "needs a shared"),
    ({"points": {"xyz": [[0, 0, 0], [0, 0, 0]]}}, {}, "duplicate"),
    ({"points": {"xyz": [[0, 0, 0]]}}, {"count": 2}, "but 2 cables"),
    ({"ring": {"radius": 1, "z": 0}}, {}, "count"),
    ({"ring": {"count": 3, "radius": 1, "z": 0}}, {"count": 4}, "but 4 cables"),
    ({"ring": {"count": 3, "z": 0}}, {}, "exactly one of 'radius'"),
    ({"ring": {"count": 3, "radius_frac": 0.5, "z": 0}}, {}, "exactly one of 'radius'"),
    ({"ring": {"count": 3, "radius_frac": 1.5}}, {"ref_radius": 1, "z_default": 0}, "(0, 1]"),
    ({"ring": {"count": 3, "radius": 0, "z": 0}}, {}, "positive"),
    ({"ring": {"count": 3, "radius": 1}}, {}, "needs 'z'"),
    ({"ring": {"count": 3, "radius": "0.9,", "z": 0}}, {}, "expected a number"),
])
def test_bad_specs_raise(spec, kw, msg):
    with pytest.raises(ValueError, match=msg.replace("(", r"\(").replace("]", r"\]")):
        _resolve(spec, **kw)


# variants...
@pytest.mark.parametrize("name", TETHER_VARIANTS)
def test_variant_cables_match_and_summary_runs(name, capsys):
    p = load_params(name)
    t = tether.derive(p)["tether"]
    assert t["count"] == len(t["cables"]) == len(t["payload"]["attach"]) >= 1
    generate.summary(p)
    assert f"{t['count']} cables" in capsys.readouterr().out


def test_payload_phase_mismatch_warns():
    p = copy.deepcopy(load_params("starling2max_tether4x"))
    p["payload"]["attach"]["ring"]["phase_deg"] = 0
    with pytest.warns(UserWarning, match="directions differ"):
        tether.validate(p)


@pytest.mark.parametrize("name", TETHER_VARIANTS)
def test_bracket_meshes_exist(name):
    base_meshes = REPO_ROOT / "models" / f"{load_params()['name']}_base" / "meshes"
    for b in tether.brackets(load_params(name)):
        assert (base_meshes / b["mesh"]).is_file(), f"{name}: bracket mesh {b['mesh']} not in {base_meshes}"


def test_attach_frames_radial_yaw_and_brackets():
    p = copy.deepcopy(load_params("starling2max_tether4x"))
    p["tether"]["drone_attach"]["bracket"] = {"mesh": "m.obj"}
    frames = tether.attach_frames(p)
    assert [round(math.degrees(f["rpy"][2])) for f in frames.values()] == [50, 130, -130, -50]
    br = tether.brackets(p)
    assert [b["frame"] for b in br] == list(frames)
    assert br[0] == {"name": "attach0_bracket", "frame": "attach0", "mesh": "m.obj",
                     "yaw": "radial", "pose": (0.0,) * 6, "color": "grey"}

    p["tether"]["drone_attach"]["bracket"]["yaw"] = 90
    assert {round(math.degrees(f["rpy"][2])) for f in tether.attach_frames(p).values()} == {90}

    p["tether"]["drone_attach"]["bracket"]["yaw"] = [10, 20, -30, 40.5]
    assert [round(math.degrees(f["rpy"][2]), 6) for f in tether.attach_frames(p).values()] == [10, 20, -30, 40.5]


@pytest.mark.parametrize("bracket, msg", [
    ([], "must be a mapping"),
    ({}, "mesh"),
    ({"mesh": "m.obj", "yaw": "Radial"}, "yaw"),
    ({"mesh": "m.obj", "yaw": [1, 2, 3]}, "3 angles, but 4 attach points"),
    ({"mesh": "m.obj", "yaw": [1, 2, 3, "x"]}, r"yaw\[3\]"),
    ({"mesh": "m.obj", "pose": [0, 0, 0]}, "pose"),
    ({"mesh": "m.obj", "color": "pink"}, "color"),
    ({"mesh": "m.obj", "scale": 2}, "unknown keys"),
])
def test_bad_bracket_raises(bracket, msg):
    p = copy.deepcopy(load_params("starling2max_tether4x"))
    p["tether"]["drone_attach"]["bracket"] = bracket
    with pytest.raises(ValueError, match=msg):
        tether.validate(p)


def test_drone_point_outside_body_raises():
    p = copy.deepcopy(load_params("starling2max_tether4x"))
    p["tether"]["drone_attach"]["points"]["xyz"][3] = [0.1, -1.0]
    with pytest.raises(ValueError, match="outside the body bbox"):
        tether.validate(p)

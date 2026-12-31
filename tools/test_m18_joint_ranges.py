# SPDX-License-Identifier: Apache-2.0
"""Position-only offline IF-12 boundary and published handoff checks."""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

import m18_joint_ranges as ranges


PUBLISHED = ranges.ROOT / "docs/architecture/m18-joint-ranges.json"
REPORT = json.loads(PUBLISHED.read_bytes(), object_pairs_hook=ranges.unique)
AXES = REPORT["axes"]
BASE = REPORT["nominal_pose_mrad"]


def test_snapshot_is_a_joint_envelope_with_no_physical_calibration():
    config = ranges.profile()
    assert REPORT["sha256"] == ranges.SHA256
    assert REPORT["scope"] == "SIM_JOINT_OUTPUT_ONLY"
    assert not REPORT["hardware_approved"] and not REPORT["motor_limits_verified"]
    assert REPORT["calibrated_axes"] == 0
    assert [row["slot"] for row in AXES] == list(range(12))
    assert [row["policy_index"] for row in AXES] == [0, 4, 8, 1, 5, 9, 2, 6, 10, 3, 7, 11]
    for row in AXES:
        j = config["joints"][row["joint"]]
        assert row["model_rad"] == j["upstream_model_rad"]
        assert row["nominal_mrad"] == BASE[row["joint"]] == j["nominal_rad"]*1000
        for key in ("command", "soft"):
            assert row[key+"_mrad"] == [v*1000 for v in j[key+"_rad"]]
        assert row["absolute_rotor_rad"] is row["physical_joint_rad"] is None
        assert row["calibration"] == dict(direction=None, zero_rad=None, effective_ratio=None)


@pytest.mark.parametrize("row", AXES, ids=lambda r: r["joint"])
def test_named_boundary_and_one_mrad_beyond(row):
    name = row["joint"]
    lo, hi = row["command_mrad"]
    pose = dict(reversed(list(BASE.items())))
    for x in [lo, lo+1, hi-1, hi]:
        assert not ranges.outside(AXES, dict(pose, **{name: x}))
    for x in [lo-1, hi+1]:
        assert ranges.outside(AXES, dict(pose, **{name: x})) == [name]


@pytest.mark.parametrize("leg,sign", [("FL", 1), ("FR", -1)])
def test_front_coupling_includes_the_boundary_and_rejects_the_group(leg, sign):
    pose = BASE.copy()
    pose[leg+"_hip_joint"] = sign*300
    pose[leg+"_thigh_joint"] = 905
    assert not ranges.outside(AXES, pose)
    pose[leg+"_thigh_joint"] = 906
    assert ranges.outside(AXES, pose) == [leg+"_coupled"]
    pose[leg+"_hip_joint"] = -sign*150
    pose[leg+"_thigh_joint"] = 1200
    assert not ranges.outside(AXES, pose)


def test_full_grid_and_wire_crossing_do_not_silently_relax_the_gate():
    checks = ranges.sweep(ranges.profile(), AXES)
    assert checks == REPORT["checks"]
    assert checks["scalar_boundary_cases"] == 72
    for leg in ("FL", "FR"):
        assert checks["grids"][leg] == dict(pairs=428901, accepted=402297, rejected=26604)
    assert checks["integer_profile_mismatches"] == 0
    edges = checks["legacy_nonfused_float32_false_rejects"]
    assert len(edges) == 6
    for edge in edges:
        leg = edge["leg"]
        pose = dict(BASE, **{leg+"_hip_joint": edge["hip_mrad"], leg+"_thigh_joint": edge["thigh_mrad"]})
        assert not ranges.outside(AXES, pose)
    assert checks["rounding_counterexample"]["rounded_mrad"] == [201, 1069]
    assert ranges._round_wire(-.0625) == -63
    assert ranges._round_wire(.0625) == 63


@pytest.mark.parametrize("v", [True, False, -32769, 32768, .1, float("nan"), "100", None])
def test_invalid_wire_value(v):
    with pytest.raises(ValueError):
        ranges.outside(AXES, dict(BASE, FL_hip_joint=v))


def test_missing_duplicate_and_unknown_axes():
    with pytest.raises(ValueError):
        ranges.outside(AXES[:-1], BASE)
    with pytest.raises(ValueError):
        ranges.outside(AXES, dict(BASE, extra_joint=0))
    with pytest.raises(ValueError):
        ranges.outside(AXES, dict(list(BASE.items())[1:]))
    with pytest.raises(ValueError, match="duplicate"):
        json.loads('{"FL_hip_joint":1,"FL_hip_joint":100}', object_pairs_hook=ranges.unique)


def test_changed_asset_is_rejected_before_parsing(tmp_path):
    fake = tmp_path/ranges.URDF
    fake.parent.mkdir(parents=True)
    fake.write_text("<robot/>")
    with pytest.raises(ValueError, match="digest"):
        ranges.handoff(tmp_path)


@pytest.mark.skipif(not os.getenv("HN_M18_ROOT"), reason="requires pinned URDF and policy_io.yaml")
def test_real_inputs_and_cli_exit_codes(tmp_path, capsys):
    import yaml

    root = Path(os.environ["HN_M18_ROOT"])
    robot = ET.fromstring(ranges.pinned(root, ranges.URDF))
    policy = yaml.safe_load(ranges.pinned(root, ranges.POLICY))
    assert ranges.axes(ranges.profile(), robot, policy) == AXES
    robot.find("joint[@name='FL_hip_joint']/axis").set("xyz", "-1 0 0")
    with pytest.raises(ValueError, match="frame"):
        ranges.axes(ranges.profile(), robot, policy)
    base = ["--root", str(root)]
    assert ranges.main(base+["--verify", str(PUBLISHED)]) == 0
    assert json.loads(capsys.readouterr().out)["match"]
    sample = tmp_path/"input.json"
    sample.write_text(json.dumps(dict(REPORT, hardware_approved=True)))
    assert ranges.main(base+["--verify", str(sample)]) == 2
    assert not json.loads(capsys.readouterr().err)["hardware_approved"]
    sample.write_text(json.dumps(dict(BASE, FR_hip_joint=-300, FR_thigh_joint=906)))
    assert ranges.main(base+["--pose-mrad", str(sample)]) == 1
    assert json.loads(capsys.readouterr().out)["outside"] == ["FR_coupled"]

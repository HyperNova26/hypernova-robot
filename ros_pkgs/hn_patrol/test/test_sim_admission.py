# SPDX-License-Identifier: Apache-2.0
"""Validate simulation assets, isolated builds and launch guards before motion."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
from types import SimpleNamespace

import numpy as np
import pytest

import gait_assets as gait
from hn_patrol.localization import ANGLES, MOUNT_X
from hn_patrol.obstacle import CorridorGuard
import sim_bundle as m


MESH = "collision/hip.stl"


def write(path, raw):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


@pytest.fixture
def bundle(tmp_path, monkeypatch):
    root, data = tmp_path / "archive", tmp_path / "data"
    mesh = write(root / gait.ROBOT / "meshes" / MESH, b"mesh")
    files = {}
    for name in gait.SCENE_FILES:
        raw = name.encode()
        files[name] = dict(bytes=len(raw), sha256=write(data / gait.TERRAIN / name, raw))
    manifests = {
        gait.MESHES: {"assets": {MESH: mesh}},
        gait.CHECKSUMS: {"source_files": files},
    }
    for name in gait.PINNED:
        raw = json.dumps(manifests[name]).encode() if name in manifests else name.encode()
        monkeypatch.setitem(gait.PINNED, name, write(root / name, raw))
    return root, data


def test_evidence_uses_relative_paths(bundle):
    result = gait.validate_assets(*bundle)
    assert json.loads(json.dumps(result)) == result
    assert result["mesh_count"] == 1
    assert result["actor_sha256"] == gait.PINNED["actor.npz"]
    assert result["urdf_sha256"] == gait.PINNED[gait.URDF]
    assert result["scene_sha256"] == result["sha256"][str(gait.SCENE)]
    assert set(result["sha256"]) == (set(gait.PINNED) | {f"{gait.ROBOT}/meshes/{MESH}"}
                                     | {str(gait.TERRAIN / n) for n in gait.SCENE_FILES})


@pytest.mark.parametrize("name", [
    "actor.npz", gait.URDF, "policies/urdf_v1/policy_io.yaml", "policies/route_walk/runner.py",
    gait.MESHES, f"{gait.ROBOT}/meshes/{MESH}", *[str(gait.TERRAIN / n) for n in gait.SCENE_FILES],
])
def test_same_size_change_rejected(bundle, name):
    root, data = bundle
    path = (data if Path(name).is_relative_to(gait.TERRAIN) else root) / name
    path.write_bytes(b"!" + path.read_bytes()[1:])
    with pytest.raises(ValueError, match="GAIT_ASSET_MISMATCH") as exc:
        gait.validate_assets(root, data)
    assert name in str(exc.value)


def test_scene_cannot_repin_itself(bundle):
    root, data = bundle
    manifest = root / gait.CHECKSUMS
    metadata = json.loads(manifest.read_bytes())
    metadata["source_files"]["scene/scene.xml"] = dict(
        bytes=3, sha256=write(data / gait.SCENE, b"bad"))
    manifest.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="GAIT_ASSET_MISMATCH: .*checksums.json"):
        gait.validate_assets(root, data)


def test_missing_hfield_rejected(bundle):
    root, data = bundle
    (data / gait.TERRAIN / "scene/hfields/pair360_nogo_000.bin").unlink()
    with pytest.raises(ValueError, match="GAIT_ASSET_UNAVAILABLE: .*pair360_nogo_000.bin"):
        gait.validate_assets(root, data)


@pytest.fixture
def rig(tmp_path, monkeypatch):
    root = tmp_path/"archive"
    repo = tmp_path/"repo"
    build = tmp_path/"fw"
    trial = tmp_path/"trial"
    trial.mkdir()
    for base, paths in ((root, (m.NAV, "ros_pkgs/hn_interfaces/msg/state.msg")),
                        (repo, ("policy.py",)),
                        (build, (*m.GO, "hn_sim_limits.h", "native/loop_bridge", "sanitized/loop_bridge"))):
        for rel in paths:
            path = base/rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(rel)
    monkeypatch.setattr(m, "ROOT", repo)
    monkeypatch.setattr(m, "SOURCES", ("policy.py",))
    monkeypatch.setattr(m, "REFERENCE", m.digest(m.files(root, m.EXTRACT)))
    monkeypatch.setattr(m, "MOTOR", m.digest(m.files(build, m.GO)))
    for k, v in m.DDS.items():
        monkeypatch.setenv(k, v)
    (root/"m32-inputs.json").write_text(json.dumps(m.inputs(root)))
    (root/"m32-build.json").write_text(json.dumps(m.bundle(root, build)))
    return SimpleNamespace(root=root, repo=repo, build=build, trial=trial, nav=root/m.NAV,
                           native=build/"native/loop_bridge", replay=build/"sanitized/loop_bridge")


@pytest.mark.parametrize("base,name", [("repo", "policy.py"), ("root", m.NAV),
                                      ("root", "ros_pkgs/hn_interfaces/msg/state.msg"),
                                      ("build", "hn_sim_limits.h"), ("build", m.GO[0]),
                                      ("build", "native/loop_bridge"), ("build", "sanitized/loop_bridge")])
def test_mixed_build_rejected(rig, base, name):
    (getattr(rig, base)/name).write_text("different")
    with pytest.raises(ValueError, match="M32_"):
        m.admit(rig.root, rig.nav, rig.native, rig.trial)
    assert not (rig.trial/"bundle.json").exists()


def test_replay_requires_matching_build_and_instrumented_bridge(rig):
    m.admit(rig.root, rig.nav, rig.native, rig.trial)
    m.replay_bundle(rig.root, rig.replay, rig.trial)
    with pytest.raises(ValueError, match="M32_REPLAY"):
        m.replay_bundle(rig.root, rig.native, rig.trial)
    rig.native.write_text("changed after run")
    with pytest.raises(ValueError, match="M32_REPLAY"):
        m.replay_bundle(rig.root, rig.replay, rig.trial)


@pytest.mark.parametrize("key", m.DDS)
def test_unapproved_transport_rejected(rig, key, monkeypatch):
    monkeypatch.delenv(key)
    with pytest.raises(ValueError, match="M32_SIM_CONFIGURATION"):
        m.admit(rig.root, rig.nav, rig.native, rig.trial)


@pytest.mark.parametrize("angle", [0., math.pi])
@pytest.mark.parametrize("distance,scale", [(.94, 0.), (1.55, .7), (2.06, 1.)])
def test_both_directions_use_body_coordinates(angle, distance, scale):
    ranges = np.full_like(ANGLES, 3.)
    ranges[0 if angle else len(ANGLES)//2] = distance - MOUNT_X*math.cos(angle)
    guard = CorridorGuard(ANGLES, mount_x=MOUNT_X, bidirectional=True)
    assert guard.observe(.1, ranges)
    status = guard.status(.1)
    assert status["speed_scale"] == scale
    assert status["latched"] == (scale == 0.)
    if angle:
        previous = CorridorGuard(ANGLES, mount_x=MOUNT_X)
        assert previous.observe(.1, ranges) and previous.status(.1)["speed_scale"] == 1.


@pytest.mark.parametrize("args", [("teleop",), ("crc", "patrol"), ("--serve", "scan"),
                                  ("--serve", "--port", "70000"), ("--m25",), ("--m24",)])
def test_patrol_bad_options_exit_before_build(args, tmp_path):
    script = Path(__file__).with_name("verify_sim.sh")
    outcome = subprocess.run(["/bin/bash", str(script), "--m36", *args],
                             env={"PATH": str(tmp_path)}, capture_output=True, timeout=3)
    assert outcome.returncode == 2 and b"Usage:" in outcome.stderr

# SPDX-License-Identifier: Apache-2.0
"""Exercise M10 input admission with tiny stand-ins and no ROS or MuJoCo."""
import hashlib
import json
from pathlib import Path

import pytest

import gait_assets as gait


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

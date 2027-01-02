# SPDX-License-Identifier: Apache-2.0
"""Campus input admission using temporary grids, without ROS or external assets."""
import hashlib

import numpy as np
import pytest
import yaml

import campus_runtime as runtime
from hn_patrol.route import CampusMap
from test_route import layer, terrain_layer


@pytest.fixture
def sources(tmp_path, monkeypatch):
    base, derived = tmp_path / "base", tmp_path / "derived"
    base.mkdir()
    (base / "SOURCE_COMMIT").write_text(runtime.SOURCE + "\n")
    # Cover both demo routes so preparation exercises the real route planner.
    origin = [-51.05, 116.05, 0.]
    pixels = np.full((720, 760), 254, np.uint8)
    layer(base, "map", pixels, origin=origin)
    pixels[10, 10] = 0
    layer(base, "keepout_mask", pixels, origin=origin)
    pixels.fill(205)
    pixels[20, 20] = 0
    terrain = terrain_layer(derived, pixels, origin)
    files = [base / name for name in ("map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png")]
    files.append(terrain.with_suffix(".pgm"))
    # Only the input fingerprints are fixture-specific. Hashing, copying and
    # parsing run unchanged. Capture the reference before introducing faults.
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    assert hashes.keys() == runtime.HASHES.keys()
    monkeypatch.setattr(runtime, "HASHES", hashes)
    return base, terrain, tmp_path


@pytest.mark.parametrize("name", sorted(runtime.HASHES))
def test_changed_bytes_rejected_even_with_matching_source(sources, name):
    base, terrain, _ = sources
    path = (terrain.parent if name == "sim_nogo.pgm" else base) / name
    path.write_bytes(path.read_bytes() + b"\n")
    with pytest.raises(ValueError, match=f"CAMPUS_FILE_MISMATCH: {name}"):
        runtime.CampusInputs.prepare(*sources)


def test_marker_cannot_contradict_the_files(sources):
    base, _, work = sources
    (base / "SOURCE_COMMIT").write_text("0" * 40 + "\n")
    with pytest.raises(ValueError, match="CAMPUS_SOURCE_MISMATCH"):
        runtime.CampusInputs.prepare(*sources)
    assert not (work / "campus_v3").exists()


@pytest.mark.parametrize("name", ["keepout_mask.yaml", "keepout_mask.png", "sim_nogo.pgm", "sim_nogo.yaml"])
def test_missing_layers_never_fall_back_to_2d(sources, name):
    base, terrain, _ = sources
    (terrain.parent if name.startswith("sim_") else base).joinpath(name).unlink()
    with pytest.raises(FileNotFoundError) as exc:
        runtime.CampusInputs.prepare(*sources)
    assert exc.value.filename.endswith(name)


@pytest.mark.parametrize("change", [{"origin": [-51., 116.05, 0.]}, {"image": "../derived/sim_nogo.pgm"}])
def test_terrain_metadata_must_match_even_for_a_pinned_pgm(sources, change):
    _, terrain, _ = sources
    meta = yaml.safe_load(terrain.read_bytes())
    terrain.write_text(yaml.safe_dump(dict(meta, **change)))
    with pytest.raises(ValueError, match="mismatched|image reference"):
        runtime.CampusInputs.prepare(*sources)


def test_normal_run_uses_detached_snapshot_and_ignores_freeze_file(sources):
    base, terrain, work = sources
    (work / "freeze_costmap").touch()
    terrain.write_text("# generated from another grid filename\n" + terrain.read_text())
    originals = {p.name: p.read_bytes() for folder in (base, terrain.parent) for p in folder.iterdir()}
    prepared = runtime.CampusInputs.prepare(*sources)
    assert prepared.freeze is None
    assert prepared.directory == work / "campus_v3"
    version = prepared.campus.version
    for folder in (base, terrain.parent):
        for path in folder.iterdir():
            path.write_bytes(b"changed after preparation")
    assert {p.name: p.read_bytes() for p in prepared.directory.iterdir()} == originals
    reloaded = CampusMap.load(prepared.directory)
    assert reloaded.version == version == prepared.campus.version
    assert reloaded.sim_nogo and reloaded.png() == prepared.campus.png()
    for points in reloaded.demo_points():
        assert reloaded.route(points) == prepared.campus.route(points)


def test_fault_trial_alone_exposes_freeze_marker(sources):
    base, _, work = sources
    (base / "SOURCE_COMMIT").unlink()  # optional marker, all fingerprints still checked
    prepared = runtime.CampusInputs.prepare(*sources, fault_trial=True)
    assert prepared.freeze == work / "freeze_costmap" and not prepared.freeze.exists()
    assert (prepared.directory / "SOURCE_COMMIT").read_text().strip() == runtime.SOURCE
    with pytest.raises(FileExistsError):
        runtime.CampusInputs.prepare(*sources)

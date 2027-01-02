# SPDX-License-Identifier: Apache-2.0
"""Check simulated collision surfaces without depending on the walking controller."""
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest

from m31_terrain import STRESS_TERRAIN, audit_terrain, terrain_scene


@pytest.fixture
def source(tmp_path):
    root = tmp_path/"source"
    folder = root/"flat/scene"
    folder.mkdir(parents=True)
    # A minimal two-layer input has the same names and group IDs as M23.
    (folder/"scene.xml").write_text("""
<mujoco>
  <asset>
    <hfield name="pair360_ground_000"/>
    <hfield name="pair360_nogo_000"/>
  </asset>
  <worldbody>
    <geom name="pair360_ground_000" type="hfield" hfield="pair360_ground_000" group="0"/>
    <geom name="pair360_nogo_000" type="hfield" hfield="pair360_nogo_000" group="4"/>
  </worldbody>
</mujoco>
""")
    return root


def load(path):
    model = mj.MjModel.from_xml_path(str(path))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return SimpleNamespace(model=model, data=data)


@pytest.mark.parametrize("name,grade", [("uphill", 2), ("downhill", -2), (STRESS_TERRAIN, -3)])
def test_slope_is_real_collision_geometry(source, tmp_path, name, grade):
    scene = terrain_scene(source, tmp_path, name)
    assert scene == terrain_scene(source, tmp_path, name)
    report = audit_terrain(load(scene), name)
    x, _, z = np.array(report["probe_xyz_m"]).T
    assert np.allclose(x*np.tan(np.deg2rad(grade)), z, atol=1e-7, rtol=0)
    assert report["stress_case"] == (name == STRESS_TERRAIN)


def test_uneven_surface_is_bounded_and_not_a_plane(source, tmp_path):
    scene = terrain_scene(source, tmp_path, "uneven")
    world = load(scene)
    report = audit_terrain(world, "uneven")
    assert .023 < report["height_range_m"] <= .024
    probes = np.array(report["probe_xyz_m"])
    assert np.linalg.matrix_rank(probes) == 3
    world.model.hfield_data[0] += .01
    with pytest.raises(ValueError, match="height samples"):
        audit_terrain(world, "uneven")


@pytest.mark.parametrize("file", ["scene.xml", "ground.bin"])
def test_modified_scene_cannot_be_reused(source, tmp_path, file):
    scene = terrain_scene(source, tmp_path, "uphill")
    (scene.parent/file).write_bytes(b"stale")
    with pytest.raises(ValueError, match="modified"):
        terrain_scene(source, tmp_path, "uphill")


def test_unknown_terrain_cannot_become_flat(source, tmp_path):
    assert terrain_scene(source, tmp_path, "flat") is None
    with pytest.raises(ValueError, match="unknown"):
        terrain_scene(source, tmp_path, "unknown")

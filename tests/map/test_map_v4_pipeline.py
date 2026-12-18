# SPDX-License-Identifier: Apache-2.0
"""map_v4 (pc_v2 alone) through the PAIR360 map pipeline and tools/map/1218_map_v4/build_map_v4.py on a synthetic cloud.

The fake pc_v2 is a 40 x 40 m patch around the demo start in pair360_map (straight road with a curb on its west side,
a box, a tree, an unscanned 8 x 8 m hole), written in the pc_v2 native frame by inverting the recorded map_v3 transform.
Synthetic data only: this does not show that the real capture gives a usable map.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
PIPELINE = ROOT/"tools/map/1124_pair360_v3"
WRAPPER = ROOT/"tools/map/1218_map_v4/build_map_v4.py"
DECISIONS = ROOT/"sim_scenes/map_v4/decisions"
HOLE = (-6.0, 2.0, 135.0, 143.0)          # x0, x1, y0, y1 without returns (east of the road, off road)
BOX, TREE = (-30.0, 130.0), (-9.0, 118.0)


def pc_v2_to_map():
    return np.asarray(json.loads((DECISIONS/"pc_v2_to_map.json").read_text())["pc_v2_to_map"], float)


def synthetic_map_points(seed=0):
    """(N, 3) points in pair360_map: ground with a 0.15 m curb at x -19.2, a 1 m box, a tree (trunk + crown)."""
    rng = np.random.default_rng(seed)
    n = 160_000
    xy = np.column_stack([rng.uniform(-36, 4, n), rng.uniform(105, 145, n)])
    z = 10.0 + 0.01*(xy[:, 0]+16) + np.where(xy[:, 0] < -19.2, 0.15, 0.0)
    parts = [np.column_stack([xy, z])]
    # curb face
    m = 3000
    parts.append(np.column_stack([np.full(m, -19.2), rng.uniform(105, 145, m),
                                  10.0 + 0.01*(-19.2+16) + rng.uniform(0, .15, m)]))
    # 1 m box on the parking lot side: four walls and the top
    k = 4000
    u = rng.uniform(-.5, .5, k)
    h = rng.uniform(0, 1, k)
    side = rng.integers(0, 5, k)
    bx = np.where(side == 0, -.5, np.where(side == 1, .5, u))
    by = np.where(side == 2, -.5, np.where(side == 3, .5, np.where(side < 2, u, rng.uniform(-.5, .5, k))))
    bz = np.where(side == 4, 1.0, h)
    base = 10.0 + 0.01*(BOX[0]+16) + .15
    parts.append(np.column_stack([BOX[0]+bx, BOX[1]+by, base+bz]))
    # tree: trunk r 0.2 m 0-4 m, crown sphere r 2.5 m around 5.5 m
    t = 3000
    a = rng.uniform(0, 2*np.pi, t)
    base = 10.0 + 0.01*(TREE[0]+16)
    parts.append(np.column_stack([TREE[0]+.2*np.cos(a), TREE[1]+.2*np.sin(a), base+rng.uniform(0, 4, t)]))
    c = 8000
    v = rng.normal(size=(c, 3))
    v = 2.5*v/np.linalg.norm(v, axis=1, keepdims=True)
    parts.append(np.column_stack([TREE[0]+v[:, 0], TREE[1]+v[:, 1], base+5.5+.6*v[:, 2]]))
    p = np.vstack(parts)
    p[:, 2] += rng.normal(0, .01, len(p))
    hole = (p[:, 0] > HOLE[0]) & (p[:, 0] < HOLE[1]) & (p[:, 1] > HOLE[2]) & (p[:, 1] < HOLE[3])
    return p[~hole]


def write_pcd(path: Path, xyz_map: np.ndarray):
    m = pc_v2_to_map()
    native = (xyz_map - m[:3, 3]) @ m[:3, :3]          # inverse of p_map = R p + t
    data = np.column_stack([native, np.random.default_rng(1).uniform(0, 100, len(native))]).astype("<f4")
    header = ("# .PCD v0.7 - synthetic test cloud\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
              f"COUNT 1 1 1 1\nWIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(data)}\nDATA binary\n")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header.encode("ascii") + data.tobytes())


@pytest.fixture(scope="module")
def inputs(tmp_path_factory):
    """Data folder with the fake pc_v2, and a decisions copy whose hash and route fit it."""
    import hashlib
    base = tmp_path_factory.mktemp("map_v4")
    data = base/"data_root/map_inputs"
    write_pcd(data/"raw/pc_v2_20261115.pcd", synthetic_map_points())
    scene = base/"scene"
    shutil.copytree(DECISIONS, scene/"decisions")
    rec = json.loads((scene/"decisions/pc_v2_to_map.json").read_text())
    rec["pc_v2_sha256"] = hashlib.sha256((data/"raw/pc_v2_20261115.pcd").read_bytes()).hexdigest()
    (scene/"decisions/pc_v2_to_map.json").write_text(json.dumps(rec))
    route = json.loads((scene/"decisions/demo_route.json").read_text())
    route["start"]["xy"], route["via"], route["goal"]["xy"] = [-16.5, 110.0], [[-16.0, 125.0]], [-16.5, 140.0]
    (scene/"decisions/demo_route.json").write_text(json.dumps(route))
    return base, scene


def run_wrapper(*args, env=None):
    return subprocess.run([sys.executable, str(WRAPPER), *map(str, args)], capture_output=True, text=True,
                          env={**os.environ, **(env or {})}, timeout=900)


@pytest.fixture(scope="module")
def built(inputs):
    base, scene = inputs
    r = run_wrapper("--data-root", base/"data_root", "--scene-dir", scene, "--skip-verify")
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    return base, scene, r


def read_map(yaml_path: Path):
    import yaml
    info = yaml.safe_load(yaml_path.read_text())
    img = np.flipud(np.asarray(Image.open(yaml_path.parent/info["image"])))     # rows from min y
    return img, float(info["resolution"]), info["origin"][:2]


def cell(img, res, origin, x, y):
    return img[int((y-origin[1])//res), int((x-origin[0])//res)]


def test_v3_defaults_unchanged():
    code = ("import config as c, json; print(json.dumps([c.MAP_VERSION, c.MESH_VERSION, c.SOURCES, c.MERGED, "
            "c.MAP_DIR.name, c.MESH_DIR.name, c.NAV2_DIR.name, str(c.DECISIONS.relative_to(c.REPO)), "
            "str(c.ROAD_MASK.relative_to(c.REPO))]))")
    env = {k: v for k, v in os.environ.items() if not k.startswith("HN_PAIR360_")}
    out = subprocess.run([sys.executable, "-c", code], cwd=PIPELINE, env=env, capture_output=True, text=True, check=True).stdout
    assert json.loads(out) == ["map_v3", "mesh_v3", ["pc_v1", "pc_v2"], True, "map_v3", "mesh_v3", "nav2_v3",
                               "sim_scenes/pair360_v3/decisions", "sim_scenes/pair360_v3/nav2/road_s009.png"]


def test_pc_v1_only_is_refused():
    env = {**os.environ, "HN_PAIR360_SOURCES": "pc_v1"}
    r = subprocess.run([sys.executable, "-c", "import config"], cwd=PIPELINE, env=env, capture_output=True, text=True)
    assert r.returncode != 0 and "HN_PAIR360_SOURCES" in r.stderr


def test_fixed_transform_refuses_other_capture(inputs, tmp_path):
    base, scene = inputs
    env = {**os.environ, "HN_PAIR360_DATA": str(base/"data_root/map_inputs"), "HN_PAIR360_DECISIONS": str(DECISIONS),
           "HN_PAIR360_OUT": str(tmp_path), "HN_PAIR360_MAP_VERSION": "map_v4", "HN_PAIR360_SOURCES": "pc_v2"}
    r = subprocess.run([sys.executable, "-c", "import s03_register; s03_register.main()"], cwd=PIPELINE, env=env,
                       capture_output=True, text=True)
    assert r.returncode != 0 and "sha256" in r.stderr


def test_wrapper_refuses_existing_outputs(built):
    base, scene, _ = built
    r = run_wrapper("--data-root", base/"data_root", "--scene-dir", scene, "--skip-verify")
    assert r.returncode == 2 and "Refusing existing output paths" in r.stderr


def test_v4_pipeline_places_pc_v2_with_recorded_transform(built):
    base, _, _ = built
    work = base/"data_root/map_v4_build/map_v4/work"
    reg = json.loads((work/"03_register.json").read_text())
    assert np.allclose(reg["pc_v2_to_map"], pc_v2_to_map()) and reg["mode"].startswith("fixed")
    assert not (work/"04_local_fit.npz").exists()
    assert json.loads((work/"01_inputs.json").read_text()).keys() == {"pc_v2"}
    manifest = json.loads((base/"data_root/map_v4/cloud/manifest.json").read_text())
    assert manifest["map"] == "map_v4" and set(manifest["sources"]) == {"pc_v2"}
    import importlib.util
    spec = importlib.util.spec_from_file_location("pcio_t", PIPELINE/"pcio.py")
    sys.path.insert(0, str(PIPELINE))
    try:
        pcio = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pcio)
        cloud = pcio.read_labelled(base/"data_root/map_v4/cloud/map_v4.pcd")
    finally:
        sys.path.remove(str(PIPELINE))
    xyz = np.asarray(cloud["xyzi"][:, :3], float)
    assert set(np.unique(cloud["source"])) == {2}
    # every map row is a synthetic map-frame point (rigid placement only, float32 precision)
    assert xyz[:, 0].min() > -36.1 and xyz[:, 0].max() < 4.1 and xyz[:, 1].min() > 104.9 and xyz[:, 1].max() < 145.1


def test_v4_layout_and_nav2(built):
    base, scene, _ = built
    out = base/"data_root/map_v4"
    for rel in ("cloud/map_v4.pcd", "cloud/map_v4_ground.pcd", "cloud/map_v4_obstacle.pcd", "cloud/map_v4_removed_dynamic.pcd",
                "cloud/manifest.json", "mujoco/scene.xml", "mujoco/hfields/pair360_ground_000.bin", "mujoco/manifest.json",
                "derived/ground_grid.npz", "derived/isaac/terrain_ground.usdc", "derived/report.json",
                "derived_full/ground_grid.npz", "derived_full/report.json",
                "derived/nav2_sim_nogo/sim_nogo.yaml", "derived/nav2_sim_nogo/sim_nogo.pgm"):
        assert (out/rel).is_file(), rel
    assert "--margin" in json.loads((out/"derived_full/report.json").read_text())["argv"]
    for f in ("map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png", "nav2_params.example.yaml"):
        assert (scene/"nav2"/f).is_file(), f
    assert "image: map.png" in (scene/"nav2/map.yaml").read_text()
    assert "mesh_v4" in (scene/"routes.yaml").read_text()
    checks = json.loads((scene/"checksums.json").read_text())
    assert "cloud/map_v4.pcd" in checks["data"] and "nav2/map.png" in checks["repository"]
    assert str(base) not in (scene/"checksums.json").read_text()

    occ, res, origin = read_map(scene/"nav2/map.yaml")
    keep, kres, korigin = read_map(scene/"nav2/keepout_mask.yaml")
    assert occ.shape == keep.shape and res == kres == 0.1 and origin == korigin
    # unscanned hole: unknown in the static map, keep-out in the mask (never free)
    assert cell(occ, res, origin, -2.0, 139.0) == 205 and cell(keep, res, origin, -2.0, 139.0) == 0
    # outside the patch: unknown / keep-out
    assert (occ == 205).any() and np.all(keep[occ == 205] == 0)
    # box is an obstacle in the static map, the open straight road is free and on the S-009 road
    assert cell(occ, res, origin, *BOX) == 0
    assert cell(occ, res, origin, -16.0, 125.0) == 254 and cell(keep, res, origin, -16.0, 125.0) == 254
    # parking lot west of the planting strip is off the S-009 road
    assert cell(keep, res, origin, -32.0, 110.0) == 0

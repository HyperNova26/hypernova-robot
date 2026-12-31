# SPDX-License-Identifier: Apache-2.0
"""Static synthetic M31 ground. No pose feedback, moving geometry or solver changes."""
import hashlib
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from m23_world import require


TERRAINS = ("flat", "uphill", "downhill", "uneven")
STRESS_TERRAIN = "steep_downhill"
PITCH_DEG = {"flat": 0, "uphill": 2, "downhill": -2, "uneven": 0, STRESS_TERRAIN: -3}


def terrain_info(terrain):
    """Positive grade rises in the robot's initial +X direction."""
    require(terrain in PITCH_DEG, "unknown stop terrain")
    return dict(name=terrain, synthetic=True, slope_deg=PITCH_DEG[terrain],
                amplitude_m=.012 if terrain == "uneven" else 0.,
                grid_m=.05 if terrain == "uneven" else .1,
                stress_case=terrain == STRESS_TERRAIN)


def _grid(terrain):
    spec = terrain_info(terrain)
    dx = spec["grid_m"]
    x = np.linspace(-3, 3, round(6/dx)+1)[None, :]
    y = np.linspace(-2, 2, round(4/dx)+1)[:, None]
    if terrain == "uneven":
        # Two oblique waves with different spatial periods. Surface samples
        # are fixed in metres before starting MuJoCo, independent of the gait.
        return spec["amplitude_m"] * (np.sin(2*np.pi*(x+.32*y)/.43)
                                      + .4*np.sin(2*np.pi*(y-.30*x)/.29)) / 1.4
    return np.tan(np.deg2rad(spec["slope_deg"]))*x + np.zeros_like(y)


def terrain_scene(root, folder, terrain):
    """Return a generated scene or None to preserve the original flat fixture."""
    if terrain == "flat":
        return None
    height = _grid(terrain)
    scene = ET.parse(Path(root)/"flat/scene/scene.xml")
    scene.getroot().set("model", f"M31 synthetic {terrain}")
    fields, geoms = scene.findall(".//hfield"), scene.findall(".//geom")
    require(len(fields) == len(geoms) == 2 and [g.get("group") for g in geoms] == ["0", "4"],
            "unexpected flat reference layout")
    for field, geom in zip(fields, geoms):
        # Move both original layers together. The secondary layer stays 5 cm
        # below the ground and cannot introduce a level floor on the downhill.
        field.set("file", "ground.bin")
        field.set("size", f"3 2 {np.ptp(height)} .1")
        z = height.min() - (.05 if geom.get("group") == "4" else 0.)
        geom.set("pos", f"0 0 {z}")
    directory = Path(folder)/terrain
    directory.mkdir(exist_ok=True, parents=True)
    raw = struct.pack("<ii", *height.shape) + height.astype("<f4").tobytes()
    for name, expected in (("ground.bin", raw), ("scene.xml", ET.tostring(scene.getroot()))):
        path = directory/name
        if not path.exists():
            with path.open("xb") as f:
                f.write(expected)
        require(path.read_bytes() == expected, "modified M31 terrain asset")
    return directory/"scene.xml"


def audit_terrain(world, terrain):
    """Validate the loaded collision heightfields and sample the walking strip."""
    info = terrain_info(terrain)
    m, d = world.model, world.data
    flat = terrain == "flat"
    expected = np.zeros((401, 601)) if flat else _grid(terrain)
    require(m.nhfield == 2 and np.array_equal(m.opt.gravity, [0, 0, -9.81]), "unexpected world")
    for i, name in enumerate(("pair360_ground_000", "pair360_nogo_000")):
        geom = m.geom(name)
        field = int(geom.dataid[0])
        start = int(m.hfield_adr[field])
        sx, sy, span, _ = m.hfield_size[field]
        require(geom.type[0] == mj.mjtGeom.mjGEOM_HFIELD and geom.bodyid[0] == 0
                and geom.group[0] == (4 if i else 0) and geom.contype[0] and geom.conaffinity[0]
                and np.array_equal(geom.quat, [1, 0, 0, 0])
                and np.array_equal(geom.pos[:2], [20 if flat else 0, 0])
                and (sx, sy) == ((30, 20) if flat else (3, 2))
                and (m.hfield_nrow[field], m.hfield_ncol[field]) == expected.shape,
                "unexpected terrain placement")
        heights = m.hfield_data[start:start+expected.size].astype(float)*span + geom.pos[2]
        require(np.allclose(heights.reshape(expected.shape), expected-.05*i, atol=1e-7, rtol=0.),
                "incorrect terrain height samples")

    probes = []
    for x, y in ((-.2, -.1), (0., 0.), (.2, .1), (.4, -.1), (.6, .1)):
        hit = np.full(1, -1, np.int32)
        distance = mj.mj_ray(m, d, np.array([x, y, 1.]), np.array([0., 0., -1.]),
                             np.array([1, 0, 0, 0, 0, 0], np.uint8), 1, -1, hit)
        r, c = (size//2 + round(coord/info["grid_m"]) for size, coord in zip(expected.shape, (y, x)))
        require(hit[0] == m.geom("pair360_ground_000").id and
                abs(1.-distance - expected[r, c]) < 1e-7, "terrain ray mismatch")
        probes.append([x, y, 1.-distance])
    return dict(info, probe_xyz_m=probes, height_range_m=float(np.ptp(expected)),
                grid_sha256=hashlib.sha256(expected.astype("<f4").tobytes()).hexdigest())

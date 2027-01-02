# SPDX-License-Identifier: Apache-2.0
"""M17 SIM only. Cover each clipped collision solid by its convex hull."""
import struct

import numpy as np


GEOMETRY = dict(profile="hn-v1-collision-slabs-v1", axis="mesh_z_mm",
                trunk_c05=[-60, -30, 0, 30, 60], thigh_c03=[-100, -50, 0, 50, 100])


def read_faces(path):
    raw = path.read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0] if len(raw) >= 84 else 0
    if not count or len(raw) != 84 + 50*count:
        raise ValueError("invalid binary collision STL")
    faces = np.frombuffer(raw, offset=84, dtype=[("normal", "<3f4"), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    return faces["v"].astype(float)


def sections(faces, cuts):
    """Vertices of all clipped triangles, including edges spanning multiple cuts.

    Between parallel planes every clipped triangle is the convex combination
    of its retained vertices and edge cuts. Include each cut on BOTH sides.
    Thus the hull also covers the bounded interior of each closed cross-section.
    Coordinates are in the original STL frame, in mm.
    """
    if (faces.shape[1:] != (3, 3) or not len(faces) or not np.isfinite(faces).all()
            or not np.isfinite(cuts).all() or not np.all(np.diff(cuts) > 0)):
        raise ValueError("invalid collision sections")
    a = faces.reshape(-1, 3)
    b = np.roll(faces, -1, axis=1).reshape(-1, 3)
    left = np.empty((0, 3))
    low = -np.inf
    for high in [*cuts, np.inf]:
        i = ((a[:, 2] < high) & (high < b[:, 2])) | ((b[:, 2] < high) & (high < a[:, 2]))
        start, delta = a[i], b[i] - a[i]
        right = start + delta * ((high - start[:, 2])/delta[:, 2])[:, None]
        right[:, 2] = high
        inside = a[(low <= a[:, 2]) & (a[:, 2] <= high)]
        points = np.unique(np.vstack((left, inside, right)), axis=0)
        if len(points) < 4 or np.linalg.matrix_rank(points - points[0]) != 3:
            raise ValueError("empty or flat collision section")
        yield points
        left, low = right, high


def refine_collisions(robot, urdf):
    """Replace five collision instances in memory before normal SIM configuration."""
    import mujoco as mj
    from scipy.spatial import ConvexHull

    targets = {"base_trunk_c05": "trunk_c05"}
    targets.update({f"{leg}_thigh_thigh_c03": "thigh_c03" + ("_mirror" if leg.endswith("R") else "")
                    for leg in ("FL", "FR", "RL", "RR")})
    meshes = {}
    for name, source in targets.items():
        geom = robot.geom(name)
        mesh = robot.mesh(source)
        filename = f"meshes/collision/{source}.stl"
        if (geom is None or mesh is None or geom.meshname != source or mesh.file != filename
                or not np.array_equal(mesh.scale, [.001]*3) or geom.contype != 1 or geom.conaffinity != 1):
            raise ValueError("unexpected HYPER collision asset")
        if source not in meshes:
            meshes[source] = []
            faces = read_faces(urdf.parent / filename)
            for i, points in enumerate(sections(faces, GEOMETRY[source.removesuffix("_mirror")])):
                piece = f"{source}_slab{i}"
                hull = points[ConvexHull(points).vertices] * mesh.scale
                robot.add_mesh(name=piece, uservert=hull.astype(np.float32).ravel().tolist())
                meshes[source].append(piece)
        for i, piece in enumerate(meshes[source]):
            geom.parent.add_geom(name=f"{name}_slab{i}", type=mj.mjtGeom.mjGEOM_MESH,
                                 meshname=piece, pos=geom.pos, quat=geom.quat,
                                 contype=geom.contype, conaffinity=geom.conaffinity)
        robot.delete(geom)

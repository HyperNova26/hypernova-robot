# SPDX-License-Identifier: Apache-2.0
"""Offline, unsigned surface distances for a pre-integration HYPER contact.

This compares two exported URDF collision parts, not visual meshes or CAD
solids. An enclosed shell can have positive surface separation. No test of
continuous motion, material deformation or hardware clearance is implied.
"""
import hashlib
import math
from numbers import Integral
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, cKDTree
from scipy.spatial.transform import Rotation


EPS_M = 1e-12  # Treat touching within this floating-point tolerance as intersection.
MAX_FRAME_ERROR_M = 1e-7  # Compiled mesh vertices are centred and stored as float32.


def _dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def _divide(a, b):
    return np.divide(a, b, out=np.zeros_like(a), where=b != 0)


def _vertex_face(a, b):
    """Vertices and piercing edges of A vs B. Retain degenerate edges and points."""
    edges = np.roll(b, -1, axis=1) - b
    delta = a[:, :, None] - b[:, None]
    squared = _dot(edges, edges)
    t = np.clip(_divide(_dot(delta, edges[:, None]), squared[:, None]), 0., 1.)
    offset = delta - t[..., None] * edges[:, None]
    best = np.sqrt(_dot(offset, offset).min(axis=(1, 2)))

    normal = np.cross(edges[:, 0], -edges[:, 2])
    area2 = np.linalg.norm(normal, axis=1)
    # Do not amplify cancellation on a collinear face after a rigid transform.
    area2[area2 <= np.finfo(float).eps * 8 * squared.max(axis=1)] = 0.
    normal = _divide(normal, area2[:, None])
    heights = _dot(a - b[:, :1], normal[:, None])
    # The same three inward half-spaces test a projected vertex and a point
    # where an edge crosses the supporting plane of B.
    inward = np.cross(normal[:, None], edges)
    sides = _dot(delta, inward[:, None])
    tol = -EPS_M * np.sqrt(squared[:, None])
    inside = (sides >= tol).all(axis=2) & (area2[:, None] > 0)
    face = np.where(inside, np.abs(heights), np.inf).min(axis=1)
    denom = heights - np.roll(heights, -1, axis=1)
    s = _divide(heights, denom)
    cut = sides + s[..., None] * (np.roll(sides, -1, axis=1) - sides)
    pierces = (denom != 0) & (s >= 0) & (s <= 1) & (cut >= tol).all(axis=2)
    return np.where(pierces.any(axis=1), 0., np.minimum(best, face))


def _pair_distances(a, b):
    best = np.minimum(_vertex_face(a, b), _vertex_face(b, a))
    # Skew edges can be closer than every vertex-to-face pair. For parallel
    # edges or a minimum at an endpoint the vertex/edge checks already suffice.
    u = (np.roll(a, -1, axis=1) - a)[:, :, None]
    v = (np.roll(b, -1, axis=1) - b)[:, None]
    w = b[:, None] - a[:, :, None]
    n = np.cross(u, v)
    n2 = _dot(n, n)
    s = _divide(_dot(np.cross(w, v), n), n2)
    t = _divide(_dot(np.cross(w, u), n), n2)
    valid = (n2 > 0) & (s >= 0) & (s <= 1) & (t >= 0) & (t <= 1)
    gap = np.linalg.norm(w + t[..., None] * v - s[..., None] * u, axis=3)
    return np.minimum(best, np.where(valid, gap, np.inf).min(axis=(1, 2)))


def surface_distance(first, second):
    """Minimum over all triangle pairs, including coplanar touches and crossings."""
    a, b = (np.asarray(mesh, dtype=np.float64) for mesh in (first, second))
    for mesh in (a, b):
        if mesh.shape[1:] != (3, 3) or not len(mesh) or not np.isfinite(mesh).all():
            raise ValueError("expected a nonempty array of finite triangles")
    # The nearest pair of vertices supplies only an upper bound. Prune AABBs
    # if a single axis proves a larger gap, then evaluate every remaining pair.
    bound = cKDTree(a.reshape(-1, 3)).query(b.reshape(-1, 3))[0].min() + EPS_M
    lo, hi, low, high = a.min(axis=1), a.max(axis=1), b.min(axis=1), b.max(axis=1)

    def candidates(start, stop, other_start, other_stop):
        return np.flatnonzero(((start <= other_stop.max(0) + bound) &
                               (stop >= other_start.min(0) - bound)).all(axis=1))

    ia, ib = candidates(lo, hi, low, high), candidates(low, high, lo, hi)
    best, pair = math.inf, None
    rows = max(1, 65536 // len(ib))
    for i in range(0, len(ia), rows):
        ids = ia[i:i+rows]
        x, y = np.nonzero(((lo[ids, None] <= high[ib] + bound) &
                           (hi[ids, None] >= low[ib] - bound)).all(axis=2))
        for k in range(0, len(x), 2048):
            first_ids, second_ids = ids[x[k:k+2048]], ib[y[k:k+2048]]
            gaps = _pair_distances(a[first_ids], b[second_ids])
            j = int(gaps.argmin())
            if gaps[j] < best:
                best, pair = float(gaps[j]), [int(first_ids[j]), int(second_ids[j])]
    if pair is None or best > bound + EPS_M:
        raise ValueError("invalid triangle distance")
    return dict(surface_distance_m=0. if best <= EPS_M else best, triangles_intersect=best <= EPS_M,
                triangle_indices=pair)


def _part(urdf, xml, model, data, gid):
    body = model.geom_bodyid[gid]
    link = model.body(body).name.removeprefix("hn_")
    name = model.geom(gid).name.removeprefix("hn_")
    part = xml.find(f"./link[@name='{link}']/collision[@name='{name}']")
    if part is None or part.find("geometry/mesh") is None:
        raise ValueError("expected named URDF collision mesh")
    source, origin = part.find("geometry/mesh"), part.find("origin")
    filename = Path(source.attrib["filename"])
    mid = model.geom_dataid[gid]
    if (filename.parent != Path("meshes/collision") or mid < 0 or
            filename.stem != model.mesh(mid).name.removeprefix("hn_")):
        raise ValueError("collision mesh identity mismatch")
    raw = (urdf.parent / filename).read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0] if len(raw) >= 84 else 0
    if not count or len(raw) != 84 + 50 * count or count != model.mesh_facenum[mid]:
        raise ValueError("invalid binary STL or mismatched face count")
    stl = np.frombuffer(raw, offset=84, dtype=[("normal", "<3f4"), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    vertices = stl["v"].astype(float) * np.array(source.attrib["scale"].split(), dtype=float)
    xyz = np.array(origin.attrib["xyz"].split(), dtype=float)
    rotation = Rotation.from_euler("xyz", np.array(origin.attrib["rpy"].split(), dtype=float)).as_matrix()
    local = vertices @ rotation.T + xyz

    def transform(points, prefix, index):
        def field(key):
            value = getattr(data, key) if hasattr(data, key) else data[key]
            return np.asarray(value[index], dtype=float)
        r, p = field(prefix + "xmat").reshape(3, 3), field(prefix + "xpos")
        if (p.shape != (3,) or not np.isfinite(p).all() or not np.isfinite(r).all() or
                not np.allclose(r.T @ r, np.eye(3), atol=1e-9, rtol=0) or np.linalg.det(r) <= 0):
            raise ValueError("invalid rigid transform")
        return points @ r.T + p

    # Source STL uses the link frame. Compiled vertices use MuJoCo's separate
    # centred mesh frame. Compare corresponding faces before taking distances.
    world = transform(local, "", body)
    v, f = model.mesh_vertadr[mid], model.mesh_faceadr[mid]
    compiled = transform(model.mesh_vert[v + model.mesh_face[f:f+count]].astype(float), "geom_", gid)
    error = float(np.linalg.norm(compiled - world, axis=2).max())
    if not math.isfinite(error) or error > MAX_FRAME_ERROR_M:
        raise ValueError("source and compiled collision mesh poses disagree")
    zero = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
    return world, dict(link=link, file=str(filename), sha256=hashlib.sha256(raw).hexdigest(),
                       triangles=count, degenerate_triangles=int(np.count_nonzero(~zero.any(axis=1))),
                       max_vertex_error_m=error)


def audit_pair(urdf, model, data, geom1, geom2, convex_distance_m):
    """Use matching pre-step link and geom transforms, never post-step joint positions."""
    urdf = Path(urdf)
    if not math.isfinite(convex_distance_m) or not all(
            isinstance(g, Integral) and not isinstance(g, bool) and 0 <= g < model.ngeom for g in (geom1, geom2)):
        raise ValueError("invalid contact pair")
    gids = [int(geom1), int(geom2)]
    xml = ET.parse(urdf)
    parts = [_part(urdf, xml, model, data, g) for g in gids]
    info = [details for _, details in parts]
    if {d["link"] for d in info} not in ({"trunk", "FL_thigh"}, {"trunk", "FR_thigh"}):
        raise ValueError("expected trunk and front thigh")
    centre = parts[0][0][0, 0]
    meshes = [faces - centre for faces, _ in parts]
    hulls = []
    for faces in meshes:
        points = np.unique(faces.reshape(-1, 3), axis=0)
        hulls.append(points[ConvexHull(points).simplices])
    hull = surface_distance(*hulls)
    return dict(geoms=gids, parts=info, mesh_files=[d["file"] for d in info],
                triangle_counts=[d["triangles"] for d in info],
                max_vertex_error_m=max(d["max_vertex_error_m"] for d in info),
                convex_distance_m=float(convex_distance_m), hull_surface_distance_m=hull["surface_distance_m"],
                hull_triangles_intersect=hull["triangles_intersect"], tolerance_m=EPS_M,
                hardware_approved=False, **surface_distance(*meshes))

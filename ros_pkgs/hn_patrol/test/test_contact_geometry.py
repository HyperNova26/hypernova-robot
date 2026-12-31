# SPDX-License-Identifier: Apache-2.0
"""Geometric regression cases, independent of ROS, MuJoCo and campus assets."""
import json
import math
import struct
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_geometry import audit_pair, surface_distance


A = np.array([[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]])


@pytest.mark.parametrize("a,b,distance", [
    # Vertex to the *interior* of a face.
    (A, [[.2, .2, .3], [.3, .2, .4], [.2, .3, .4]], .3),
    # Interior of one edge to interior of a skew edge.
    ([[-1, 0, 0], [1, 0, 0], [0, -.2, 0]], [[.3, -1, .2], [.3, 1, .2], [.35, 0, .35]], .2),
    # One edge pierces a face without touching the three perimeter edges.
    (A, [[.2, .2, -1], [.2, .2, 1], [.4, .2, 1]], 0.),
    # Coplanar overlap with no vertex in the opposite triangle.
    ([[-1, -.5, 0], [1, -.5, 0], [0, 1, 0]], [[-1, .5, 0], [1, .5, 0], [0, -1, 0]], 0.),
    (A, A + [2., 0., 0.], 0.),
    (A, A + [0., 0., 6.7e-7], 6.7e-7),
    (A, A + [2.4, 0., 0.], .4),
    # Degenerate STL faces remain as segments or points.
    (A, [[.3, .3, 1], [.3, .3, -1], [.3, .3, -1]], 0.),
    (A, [[.2, .2, .4]] * 3, .4),
    ([[0., 0., 0.]] * 3, [[.3, .4, 0.]] * 3, .5),
])
def test_distance_and_intersection_are_rigid_and_symmetric(a, b, distance):
    rot = Rotation.from_rotvec([.8, -.4, 1.1]).as_matrix()
    a, b = np.asarray(a), np.asarray(b)
    for x, y in ((a, b), (b[::-1] @ rot + 120, a @ rot + 120)):
        result = surface_distance([x], [y])
        assert result["surface_distance_m"] == pytest.approx(distance, abs=1e-12)
        assert result["triangles_intersect"] == (distance == 0)


def test_search_does_not_use_only_nearest_vertices_or_first_faces():
    # The vertex pair at distance .2 is not the winning pair of surfaces.
    b = np.array([A + [2.2, 0., 0.], [[.6, .6, .01], [.7, .6, .02], [.6, .7, .02]]])
    result = surface_distance([A + 5, A], b)
    assert result["surface_distance_m"] == pytest.approx(.01)
    assert result["triangle_indices"] == [1, 1]


@pytest.mark.parametrize("bad", [[], np.ones((1, 4, 3)), [A * np.nan]])
def test_invalid_surface_rejected(bad):
    with pytest.raises(ValueError):
        surface_distance(bad, [A])


def fixture_pair(root):
    """Two separate tetrahedra vs one in the gap, crossing only their convex hull."""
    folder = root / "meshes/collision"
    folder.mkdir(parents=True)
    vertices = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    tetra = vertices[[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]]
    meshes = (np.concatenate([tetra, tetra + [4, 0, 0]]), tetra)
    links = ["trunk", "FL_thigh"]
    parts = []
    for link, triangles in zip(links, meshes):
        records = [struct.pack("<12fH", 0., 0., 0., *tri.ravel(), 0) for tri in triangles]
        (folder / f"{link}.stl").write_bytes(bytes(80) + struct.pack("<I", len(records)) + b"".join(records))
        parts.append(f"""<link name="{link}"><collision name="{link}">
            <origin xyz=".01 -.02 .03" rpy="0 0 {math.pi / 2}"/>
            <geometry><mesh filename="meshes/collision/{link}.stl" scale=".001 .001 .001"/></geometry>
            </collision></link>""")
    urdf = root / "test.urdf"
    urdf.write_text("<robot>" + "".join(parts) + "</robot>")
    faces = np.concatenate([t.reshape(-1, 3) for t in meshes]) * .001
    compiled_faces = np.vstack([np.arange(t.size // 3).reshape(-1, 3) for t in meshes])
    names = [SimpleNamespace(name="hn_" + name) for name in links]
    model = SimpleNamespace(ngeom=2, body=names.__getitem__, geom=names.__getitem__, mesh=names.__getitem__,
                            geom_bodyid=[0, 1], geom_dataid=[0, 1], mesh_vert=faces, mesh_face=compiled_faces,
                            mesh_vertadr=[0, 24], mesh_faceadr=[0, 8], mesh_facenum=[8, 4])
    rot = Rotation.from_euler("x", .53).as_matrix()
    local = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    pos = np.array([[4., 8., 2.], [4., 8., 2.] + rot @ local @ [.002, 0., 0.]])
    data = dict(xpos=pos, xmat=[rot, rot], geom_xpos=pos + rot @ [.01, -.02, .03],
                geom_xmat=[rot @ local, rot @ local])
    return urdf, model, data


def test_source_triangles_and_hull_can_disagree(tmp_path):
    urdf, model, snapshot = fixture_pair(tmp_path)
    result = audit_pair(urdf, model, snapshot, 0, 1, -.00001)
    assert result["surface_distance_m"] == pytest.approx(.001)
    assert not result["triangles_intersect"] and result["hull_triangles_intersect"]
    assert result["triangle_counts"] == [8, 4] and result["max_vertex_error_m"] < 1e-12
    assert not result["hardware_approved"]
    json.dumps(result, allow_nan=False)


def test_mismatched_pose_or_stl_is_rejected(tmp_path):
    urdf, model, snapshot = fixture_pair(tmp_path)
    snapshot["geom_xpos"][1, 0] += .0005
    with pytest.raises(ValueError, match="poses disagree"):
        audit_pair(urdf, model, snapshot, 0, 1, -.00001)
    (tmp_path / "meshes/collision/trunk.stl").write_bytes(b"incomplete")
    with pytest.raises(ValueError, match="binary STL"):
        audit_pair(urdf, model, snapshot, 0, 1, -.00001)


def test_bad_transform_or_contact_identity_rejected(tmp_path):
    urdf, model, snapshot = fixture_pair(tmp_path)
    for geom, dist in ((-1, 0.), (.2, 0.), (0, math.nan)):
        with pytest.raises(ValueError, match="contact pair"):
            audit_pair(urdf, model, snapshot, geom, 1, dist)
    snapshot["xmat"][0] = np.diag([1., -1., 1.])
    with pytest.raises(ValueError, match="rigid transform"):
        audit_pair(urdf, model, snapshot, 0, 1, -.00001)

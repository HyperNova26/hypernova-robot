# SPDX-License-Identifier: Apache-2.0
"""Check contact geometry and associate solver events with pre-step poses."""
import json
import math
import os
from pathlib import Path
import struct
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from contact_geometry import audit_pair, surface_distance
from contact_probe import reconcile
from refine_comparison import windows
from refine_coverage import exterior_error, witnesses
from refine_geometry import read_faces, sections
import refine_probe as probe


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


@pytest.mark.parametrize("defect", ["omission", "timing", "geom", "distance", "inactive", "passed", None])
def test_diagnosis_cannot_replace_or_relabel_failed_solver_evidence(defect):
    row = dict(physics_step=342859, geoms=[312, 336], active=True)
    report = dict(replay_match=True, self_contact_steps=1, warmup_steps=179, recorded_passed=False,
                  contact_examples=[dict(row, separation_m=-.000001)])
    row["geometry"] = dict(convex_distance_m=-.000001)
    if defect == "omission":
        report["self_contact_steps"] += 1
    elif defect == "timing":
        row["physics_step"] += 1
    elif defect == "geom":
        row["geoms"] = [312, 323]
    elif defect == "distance":
        row["geometry"]["convex_distance_m"] *= -1
    elif defect == "inactive":
        row["active"] = False
    elif defect == "passed":
        report["recorded_passed"] = True
    if defect:
        with pytest.raises(ValueError):
            reconcile(report, [row])
    else:
        diagnosis = reconcile(report, [row])
        assert row["mission_time_s"] == 424.99375
        assert (row["mission_tick"], row["substep"]) == (21249, 11)
        assert not diagnosis["hardware_approved"] and not diagnosis["policy_approved"]
        assert not diagnosis["replay"]["recorded_passed"]


def pyramid():
    # The four slanted edges span two cuts. No original vertex lies in the middle slab.
    v = np.array([[-1., -1., -2.], [1., -1., -2.], [1., 1., -2.], [-1., 1., -2.], [0., 0., 2.]])
    return v[ConvexHull(v).simplices]


@pytest.mark.parametrize("cuts", [[-1., 1.], [-1., 0., .5, 1.], [0.]])
def test_every_clipped_triangle_is_covered_on_both_sides(cuts):
    source = pyramid()
    parts = list(sections(source, cuts))
    assert len(parts) == len(cuts)+1
    volume = 0.
    for pts, lo, hi in zip(parts, [-np.inf, *cuts], [*cuts, np.inf], strict=True):
        assert (pts[:, 2] >= lo).all() and (pts[:, 2] <= hi).all()
        assert exterior_error(pts, witnesses(source, lo, hi)) < 1e-12
        volume += ConvexHull(pts).volume
    assert volume == pytest.approx(16/3)
    for j, cut in enumerate(cuts):
        left, right = parts[j:j+2]
        assert np.array_equal(left[left[:, 2] == cut], right[right[:, 2] == cut])


def test_vertex_exactly_on_plane_and_zero_area_faces_survive():
    source = np.concatenate((pyramid(), np.zeros((1, 3, 3))))
    for part in sections(source, [0.]):
        assert np.any((part == 0).all(axis=1))


def test_removing_an_outer_vertex_fails_coverage():
    pts = pyramid().reshape(-1, 3)
    with pytest.raises(ValueError, match="uncovered"):
        exterior_error(pts * .999, pts)


@pytest.mark.parametrize("cuts", [[.1, .1], [1., 0.], [np.nan], [-2.], [2.], [3.]])
def test_invalid_or_flat_sections_fail(cuts):
    with pytest.raises(ValueError):
        list(sections(pyramid(), cuts))


@pytest.mark.parametrize("raw", [b"", b"a"*84, bytes(80)+bytes([2, 0, 0, 0])+bytes(50)])
def test_invalid_stl_rejected(tmp_path, raw):
    p = tmp_path / "bad.stl"
    p.write_bytes(raw)
    with pytest.raises(ValueError):
        read_faces(p)


@pytest.mark.parametrize("bad", [None, "truncated", "new", "warmup", "short", "wrong_case"])
def test_windows_never_drop_or_double_count_events(bad):
    r = dict(case="library", robustness=dict(name="library"), turn={}, self_contacts=4,
             applied_v01_checked=240, step_count=200,
             contact_examples=[dict(physics_step=t*16+1) for t in (60, 62, 80, 150)])
    if bad == "truncated":
        r["contact_examples"].pop()
    if bad == "new":
        r["refine"] = {}
    if bad == "warmup":
        r["contact_examples"][0]["physics_step"] = 16
    if bad == "short":
        r["contact_examples"][-1]["physics_step"] = 235*16
    if bad == "wrong_case":
        r["case"] = "patrol"
    if not bad:
        assert windows(r) == {15: 90, 105: 160}
    else:
        with pytest.raises(ValueError):
            windows(r)


def evidence():
    event = dict(physics_step=17, active=True, geoms=[10, 20], separation_m=-.00001)
    row = dict(physics_step=17, active=True, geoms=[10, 20], leg="FR", mission_tick=0,
               mission_time_s=1/800, substep=1, qpos=[0., 0., .3, 1.] + [0.]*15,
               geometry=dict(geoms=[10, 20], convex_distance_m=-.00001))
    replay = dict(replay_match=True, recorded_passed=False, self_contact_steps=1,
                  warmup_steps=1, physics_steps=32, contact_examples=[event])
    return dict(contacts=[row], replay=replay, hardware_approved=False, policy_approved=False)


@pytest.mark.parametrize("bad", ["omitted", "wrong_step", "inactive", "pose", "nan", "quat",
                                 "wrong_geom", "time", "bogus_approval"])
def test_pre_step_evidence_is_bound_to_the_recording(bad):
    report = evidence()
    row, event = next(probe._records(report))
    if bad == "omitted":
        report["contacts"].clear()
    elif bad == "wrong_step":
        event["physics_step"] += 1
    elif bad == "inactive":
        event["active"] = False
    elif bad == "pose":
        row["qpos"].pop()
    elif bad == "nan":
        row["qpos"][8] = np.nan
    elif bad == "quat":
        row["qpos"][3] = .99
    elif bad == "wrong_geom":
        row["geometry"]["geoms"][0] += 1
    elif bad == "time":
        row["substep"] = 2
    else:
        report["hardware_approved"] = True
    with pytest.raises(ValueError):
        list(probe._records(report))


def test_minimum_includes_unmodified_parts_and_filters_only_world_contacts(monkeypatch):
    groups = dict(thigh=[2, 3], calf=[4], foot=[5], parent_child_hip=[6])
    monkeypatch.setattr(probe, "_parts", lambda model, leg: ([0, 1], groups))
    m = SimpleNamespace(geom=lambda i: SimpleNamespace(name=f"geom{i}"),
                        geom_bodyid=np.array([1, 1, 2, 2, 3, 4, 5, 0]))
    state = SimpleNamespace(contact=[
        SimpleNamespace(geom=np.array([5, 7]), dist=-.001, efc_address=0),
        SimpleNamespace(geom=np.array([1, 3]), dist=-.002, efc_address=1)])
    mj = SimpleNamespace(mj_geomDistance=lambda m, d, a, b, *args: -.002 if (a, b) == (1, 3) else .1)
    measured = probe._measure(mj, m, state, "FR")
    assert measured["trunk_distances"]["thigh"] == dict(
        distance_m=-.002, pair=["geom1", "geom3"], pairs=4)
    assert measured["self_contacts"] == [dict(pair=["geom1", "geom3"], active=True, distance_m=-.002)]


def test_filtered_parent_child_overlap_does_not_hide_other_geometry():
    gaps = {k: dict(distance_m=.004) for k in ("thigh", "calf", "foot", "parent_child_hip")}
    gaps["parent_child_hip"]["distance_m"] = -.0017
    measured = dict(self_contacts=[], trunk_distances=gaps)
    assert probe._passes("FR", False, False, measured)
    assert not probe._passes("FR", False, True, measured)
    for key in ("thigh", "calf", "foot"):
        gaps[key]["distance_m"] = 0.
        assert not probe._passes("FR", False, False, measured)
        gaps[key]["distance_m"] = .004
    measured["self_contacts"].append(dict(active=False))
    assert not probe._passes("FR", False, False, measured)


def test_positive_control_requires_active_matching_slab_contact_and_source_crossing():
    pair = ["hn_FR_thigh_thigh_c03_slab3", "hn_base_trunk_c05_slab4"]
    event = dict(pair=pair, distance_m=-.001, active=True)
    measured = dict(self_contacts=[event], trunk_distances=dict(thigh=dict(distance_m=-.001)))
    assert probe._passes("FR", True, True, measured)
    assert not probe._passes("FL", True, True, measured)
    assert not probe._passes("FR", True, False, measured)
    event["active"] = False
    assert not probe._passes("FR", True, True, measured)
    event["active"] = True
    event["distance_m"] = 0.
    assert not probe._passes("FR", True, True, measured)


@pytest.mark.skipif(not os.getenv("HN_REFINE_PROBE_ROOT"), reason="requires pinned SIM assets and M13/M16 logs")
def test_recorded_front_legs_and_static_positive_controls():
    default = Path(__file__).resolve().parents[3] / "artifacts"
    artifacts = Path(os.getenv("HN_REFINE_ARTIFACTS", default)).expanduser()
    paths = [artifacts/"m14-contact-timing-6c283d9"/"contacts.json"]
    paths.extend(artifacts/"m16-turn-d0357c5"/"probes"/f"contacts-{i}.json" for i in (1, 2))
    result = probe.compare(Path(os.environ["HN_REFINE_PROBE_ROOT"]),
                           Path(os.getenv("HN_DATA_DIR", "~/hypernova-data")).expanduser(), paths)
    assert result["passed"] and result["samples"] == 13
    assert set(result["positive_controls"]) == {"FR", "FL"}
    assert not result["dynamic_replay"] and not result["hardware_approved"] and not result["policy_approved"]
    for source in result["sources"]:
        for sample in source["samples"]:
            gap = sample["refined"]["trunk_distances"]["thigh"]
            assert gap["pairs"] == 180 and 0 < gap["distance_m"] < sample["source_gap_m"]
            assert not sample["refined"]["self_contacts"]
    json.dumps(result, allow_nan=False)

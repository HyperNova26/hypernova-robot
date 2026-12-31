# SPDX-License-Identifier: Apache-2.0
"""No robot assets or MuJoCo are required for the section and window checks."""
import numpy as np
import pytest
from scipy.spatial import ConvexHull

from refine_comparison import windows
from refine_coverage import exterior_error, witnesses
from refine_geometry import read_faces, sections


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

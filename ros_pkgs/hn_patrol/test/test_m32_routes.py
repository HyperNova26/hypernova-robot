# SPDX-License-Identifier: Apache-2.0
"""Rejoin and temporary approach exclusion regressions on an offline grid."""
import pytest

from hn_patrol.route import CampusMap
from m32_routes import closed_approach, route, strip_path


@pytest.fixture
def campus():
    return CampusMap.synthetic()


def test_braking_and_rejoining_twice_do_not_introduce_a_reversal(campus):
    # Two short lateral connectors can look like a direction change to RPP.
    p = [.35, .025]
    path = [p, [.36, .023], [.36, .036], [0., 0.]]
    goal = dict(kind="CHARGE", map_version=campus.version, path=path)
    result = strip_path(campus, goal)
    projection, home = result["path"]
    assert home == campus.station and 0 < projection[0] < .36
    assert projection[1] == pytest.approx(.1*projection[0])
    assert goal["path"] == path and len(path) == 4


@pytest.mark.parametrize("index", [0, 1])
def test_rejoin_keeps_exact_inspection_waypoint(campus, index):
    point, = route(campus, index)
    end = [point["x"], point["y"]]
    goal = dict(kind="PATROL", map_version=campus.version, path=[[.05, -.02], [0., 0.], end])
    assert strip_path(campus, goal)["path"][-1] == end


@pytest.mark.parametrize("extra", [
    [[.35, .035], [.3, .03]], [[.36, .04]], [[1.2, .12]], [[.65, .065]]
])
def test_never_shorten_a_corner_wrong_strip_or_long_rejoin(campus, extra):
    goal = dict(kind="PATROL", map_version=campus.version, path=[[.35, .01], *extra, [0., 0.]])
    with pytest.raises(ValueError, match="invalid inspection"):
        strip_path(campus, goal)


def test_closure_blocks_return_corridor_only(campus):
    allowed, (u, v) = closed_approach(campus)
    assert not allowed[v, u]
    for y in (-.45, 0., .45):
        start = (.35, y)
        assert campus._clear(start, campus.station) and campus._clear(start, (.8, y), allowed)
        assert not campus._clear(start, campus.station, allowed)

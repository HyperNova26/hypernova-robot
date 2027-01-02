# SPDX-License-Identifier: Apache-2.0
"""Observed progress on approved polylines, without ROS or a motion simulator."""
from contextlib import closing
import math
import os
from pathlib import Path

import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


@pytest.fixture
def patrol():
    p = Patrol(":memory:", CampusMap.synthetic(), clock=lambda: 1800000000.)
    yield p
    p.close()


def start(p, *vertices):
    x, y = vertices[-1]
    point = dict(name="W1", x=x, y=y, original=list(vertices), inspect=True)
    saved = p.command("new", "save", name="polyline", points=[point])
    p.command("approved", "approve", **saved)
    p.command("queued", "enqueue", route_id=saved["route_id"])
    p.command("armed", "arm")
    return p.tick(Observation(0., 0.))


def test_rounded_turns_keep_the_approved_goal_and_require_inspection(patrol):
    first = start(patrol, [1, 0], [1, 1], [2, 1])
    for x, y, cursor in [(.9, .15, 2), (1., .8, 2), (1.1, .96, 3), (1.6, 1., 3), (2., 1., 3)]:
        goal = patrol.tick(Observation(x, y, speed=.3, stopped=False))
        assert goal == dict(first, cursor=cursor)
        assert patrol.state["idx"] == 0
        if x == .9:
            # Lateral correction, remaining approved edges and the HOME leg.
            assert patrol.state["remaining_m"] == pytest.approx(.1 + .85 + 1 + math.sqrt(5))
    assert patrol.arrive(first["id"], first["run_id"], first["attempt"])
    patrol.tick(Observation(2., 1.))
    assert patrol.state["phase"] == "INSPECT" and patrol.state["idx"] == 0


@pytest.mark.parametrize("direction", [1, -1])
def test_straight_pass_does_not_widen_the_corridor(patrol, direction):
    start(patrol, [direction, 0], [2 * direction, 0])
    assert patrol.tick(Observation(1.1 * direction, .07))["cursor"] == 2
    assert patrol.tick(Observation(1.3 * direction, .5))["cursor"] == 2
    assert patrol.tick(Observation(1.4 * direction, .5001)) is None
    assert patrol.state["reason"] == "OFF_ROUTE"


def test_one_observation_cannot_skip_two_close_vertices(patrol):
    start(patrol, [1, 0], [1.01, 0], [2, 0])
    assert patrol.tick(Observation(1., 0.))["cursor"] == 2
    assert patrol.tick(Observation(1.1, .05))["cursor"] == 3


def test_self_crossing_keeps_the_earlier_traversal(patrol):
    first = start(patrol, [2, 2], [0, 2], [2, 0])
    for x, y in [(1., 1.), (1.1, .9)]:
        assert patrol.tick(Observation(x, y)) == first
    # The third edge is now the only nearby one, still outside the live pair.
    assert patrol.tick(Observation(1.8, .2)) is None
    assert patrol.state["reason"] == "OFF_ROUTE"


def test_return_branch_outside_the_corner_is_not_a_shortcut(patrol):
    first = start(patrol, [2, 0], [0, .4], [0, 1])
    assert patrol.tick(Observation(.5, .3)) == first  # Exactly on the return line.


def test_retraced_segment_changes_direction_only_at_the_turn(patrol):
    first = start(patrol, [2, 0], [0, 0], [0, 1])
    assert patrol.tick(Observation(1.8, .05)) == first
    assert patrol.tick(Observation(1.99, 0.))["cursor"] == 2
    assert patrol.tick(Observation(.8, .05))["cursor"] == 2
    assert patrol.tick(Observation(.05, .15))["cursor"] == 3


def test_low_soc_after_a_rounded_turn_preserves_the_charge_detour(patrol):
    first = start(patrol, [1, 0], [1, 1], [2, 1])
    assert patrol.tick(Observation(.9, .15, soc=.105)) is None
    assert patrol.state["charge_id"] and patrol.state["idx"] == 0
    charger = patrol.tick(Observation(.9, .15, soc=.105))
    assert charger["kind"] == "CHARGE" and charger["run_id"] == first["run_id"]
    assert charger["path"][-2:] == [[1, 0], [0, 0]]
    assert not patrol.arrive(first["id"], first["run_id"], first["attempt"])


def _sample_edges(path):
    """Leave a 5.5 cm gap on each side of turns and sample edges every <= 15 cm."""
    for i, (a, b) in enumerate(zip(path, path[1:]), 1):
        distance = math.dist(a, b)
        gap = min(.055, distance / 3)
        start = gap if i > 1 else 0.
        end = distance - gap if i < len(path) - 1 else distance
        steps = math.ceil((end - start) / .15)
        for k in range(steps + 1):
            t = (start + (end - start) * k / steps) / distance
            yield i, [x + (y - x) * t for x, y in zip(a, b)]


def test_v3_library_offline_synthetic_observations():
    """Real v3 masks, synthetic poses and arrivals. No ROS, Nav2 or vehicle dynamics."""
    root = Path(os.environ.get("HN_DATA_DIR", Path.home() / "hypernova-data"))
    base = root / "nav2_v3"
    terrain = root / "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
    layers = ["map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png"]
    if (not all((base / name).is_file() for name in layers) or not terrain.is_file() or
            not any(terrain.with_suffix(ext).is_file() for ext in (".pgm", ".png"))):
        pytest.skip("optional campus v3 map and sim_nogo data are required")
    campus = CampusMap.load(base, sim_nogo_yaml=terrain)
    with closing(Patrol(":memory:", campus, clock=lambda: 1800000000.)) as p:
        saved = p.command("save", "save", name="library", points=campus.demo_points()[1])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        xy, counts = campus.station, []
        for name in ("W1", "W2", "HOME"):
            goal = p.tick(Observation(*xy))
            assert goal and goal["name"] == name
            # A shortest-path corner at (-17.97, 122.65) left no room for
            # the RPP arc. Simplification must preserve the detour buffer.
            assert all(campus._clear(a, b, campus._preferred)
                       for a, b in zip(goal["path"], goal["path"][1:]))
            # This campus route has room for the full rotating stop zone.
            # Check the actual dispatched chords, including the return leg.
            assert all(campus._clear(a, b, campus._guard_clear)
                       for a, b in zip(goal["path"], goal["path"][1:]))
            counts.append(0)
            for cursor, xy in _sample_edges(goal["path"]):
                current = p.tick(Observation(*xy, speed=.3, stopped=False))
                assert current and current["id"] == goal["id"], (name, xy, p.state["reason"])
                assert current["cursor"] == cursor, (name, xy)
                counts[-1] += 1
            assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
            p.tick(Observation(*xy))
            if name != "HOME":
                assert p.inspect("NORMAL", "offline", run_id=goal["run_id"], goal_id=goal["id"],
                                 attempt=goal["attempt"], captured_at=p.clock())
        assert counts == [41, 879, 922]
        report = p.report(goal["run_id"])
        assert report["run"]["status"] == "SUCCEEDED"
        assert [visit["name"] for visit in report["visits"]] == ["W1", "W2", "HOME"]

# SPDX-License-Identifier: Apache-2.0
"""Rejoining the route, bypass approval and final approach constraints."""
from dataclasses import replace
import math

import numpy as np
import pytest

from hn_patrol.approach import CAMPUS_CHECKER, SETTLING_MARGIN_M, TRACKING_RADIUS_M, goal_checker
from hn_patrol.corridor import CorridorPatrol, bypass, clear, covered
from hn_patrol.engine import Observation
from hn_patrol.route import CampusMap
from sim_scenarios.mission_routes import closed_approach, route, strip_path
from sim_scenarios.pilot_corridor import Trial, intrusion


@pytest.fixture
def strip_map():
    return CampusMap.synthetic()


def test_braking_and_rejoining_twice_do_not_introduce_a_reversal(strip_map):
    # Two short lateral connectors can look like a direction change to RPP.
    p = [.35, .025]
    path = [p, [.36, .023], [.36, .036], [0., 0.]]
    goal = dict(kind="CHARGE", map_version=strip_map.version, path=path)
    result = strip_path(strip_map, goal)
    projection, home = result["path"]
    assert home == strip_map.station and 0 < projection[0] < .36
    assert projection[1] == pytest.approx(.1*projection[0])
    assert goal["path"] == path and len(path) == 4


@pytest.mark.parametrize("index", [0, 1])
def test_rejoin_keeps_exact_inspection_waypoint(strip_map, index):
    point, = route(strip_map, index)
    end = [point["x"], point["y"]]
    goal = dict(kind="PATROL", map_version=strip_map.version, path=[[.05, -.02], [0., 0.], end])
    assert strip_path(strip_map, goal)["path"][-1] == end


@pytest.mark.parametrize("extra", [
    [[.35, .035], [.3, .03]], [[.36, .04]], [[1.2, .12]], [[.65, .065]]
])
def test_never_shorten_a_corner_wrong_strip_or_long_rejoin(strip_map, extra):
    goal = dict(kind="PATROL", map_version=strip_map.version, path=[[.35, .01], *extra, [0., 0.]])
    with pytest.raises(ValueError, match="invalid inspection"):
        strip_path(strip_map, goal)


def test_closure_blocks_return_corridor_only(strip_map):
    allowed, (u, v) = closed_approach(strip_map)
    assert not allowed[v, u]
    for y in (-.45, 0., .45):
        start = (.35, y)
        assert strip_map._clear(start, strip_map.station) and strip_map._clear(start, (.8, y), allowed)
        assert not strip_map._clear(start, strip_map.station, allowed)


@pytest.fixture
def campus():
    grid = np.full((121, 121), 254, np.uint8)
    grid[36, 45:75] = 0  # Occupancy features for 3 m scan registration
    grid[33, 76:94] = 0
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-6.05, -6.05, 0.], (0., 0.), {"synthetic": "m33"})


@pytest.fixture
def trial(campus):
    sim = Trial(campus, None)
    try:
        yield sim
    finally:
        sim.p.close()


def proposal(trial):
    p = trial.p
    goal = p.state["goal"]
    p.set_exclusions([intrusion(p.map)])
    assert p.state["goal"] is None and not p.arrive(goal["id"], trial.run, 1)
    trial.now += 2.9
    trial.tick()
    assert p.state["phase"] == "WAIT_CLEAR" and not p.snapshot()["detour"]
    trial.tick()
    assert p.state["phase"] == "HELD" and p.state["reason"] == "DETOUR_REVIEW"
    return p.snapshot()["detour"]


@pytest.mark.parametrize("case", ["temporary", "persistent", "blocked", "localization"])
def test_end_to_end_preserves_waypoints_and_original_approval(trial, case):
    result = trial.execute(case)
    evidence = result["report"]
    assert evidence["route_evidence"] == "SNAPSHOT"
    assert evidence["revision"] == 1
    if case == "blocked":
        assert evidence["run"]["attempt"] == 1
    else:
        assert evidence["run"]["attempt"] == 2
        assert [v["attempt"] for v in evidence["visits"]] == [1, 2, 2]
        approved, = [e["detail"] for e in evidence["events"] if e["kind"] == "PATH_APPROVED"]
        assert approved["token"] == result["summary"]["review"]["token"]


def test_closed_disk_and_corner_sweep(campus):
    assert not clear([[1., 0.], [4., 0.]], [[2.5, .65, .1]])  # Tangency
    assert not covered([0., 0.], [3., 3.], [[0., 0.], [0., 3.], [3., 3.]])
    line = [[1., 0.], [4., 0.]]
    assert not covered([1., 0.], [2., .501], line)
    assert not covered([1., -.499], [2., -.501], line)
    for sign in (-1, 1):
        obstacles = [[2.5, sign*.52, .1]]
        result = bypass(campus, line, line, obstacles)
        assert result[0] == line[0] and result[-1] == line[-1]
        assert len(result) == 4 and clear(result, obstacles)
        assert all(-.5 <= sign*y < 0 for _, y in result[1:-1])
    with pytest.raises(ValueError, match="INTERVENTION"):
        bypass(campus, line, line, [[2.5, .52, .1], [2.5, -.52, .1]])


@pytest.mark.parametrize("obstacles", [None, [["x", 1., 1.]], [[1., 0., 0.]], [[1., 0., True]],
                                        [[1., 0., float("nan")]], [[1., 1.]], [[100., 0., .1]]])
def test_invalid_closure_does_not_clear_an_existing_one(trial, obstacles):
    old = proposal(trial)
    with pytest.raises(ValueError):
        trial.p.set_exclusions(obstacles)
    assert trial.p.snapshot()["detour"] == old


@pytest.mark.parametrize("change", ["obstacle", "map", "token", "waypoint", "low", "stale", "motion", "reroute"])
def test_proof_cannot_outlive_its_inputs(trial, change):
    p = trial.p
    pending = proposal(trial)
    if change == "obstacle":
        p.set_exclusions([intrusion(p.map, blocked=True)])
        trial.tick()
        assert p.state["reason"] == "INTERVENTION"
    elif change == "map":
        p.map.version = "changed"
    elif change == "token":
        p.write("UPDATE routes SET approved=0")
    elif change == "waypoint":
        p.state["detour"]["path"][-1][0] -= .2
    elif change == "low":
        trial.soc = .105
        trial.tick()
    elif change == "stale":
        trial.now += .25
    elif change == "motion":
        trial.tick(control="TELEOP")
    elif change == "reroute":
        # A new disk blocks a future HOME edge but not the W2 detour.
        p.set_exclusions([intrusion(p.map), [2.5, -.85, .10]])
        trial.tick()
        assert p.state["reason"] == "INTERVENTION" and not p.snapshot()["detour"]
    with pytest.raises(ValueError):
        p.command("late", "resume", detour_token=pending["token"])
    assert not p.state["goal"] and p.state["attempt"] == 1 and not p.state.get("amendment")


def test_confirmed_pose_drift_requires_new_review_and_no_second_corridor(trial):
    p = trial.p
    first = proposal(trial)
    trial.xy[0] += .015
    trial.tick()
    assert p.snapshot()["detour"] == first
    trial.xy[0] += .10
    trial.tick()
    second = p.snapshot()["detour"]
    assert second["token"] != first["token"]
    trial.reject("DETOUR_APPROVAL_REQUIRED", detour_token=first["token"])
    p.command("resume", "resume", detour_token=second["token"])
    trial.tick()
    assert p.state["attempt"] == 2
    assert not p.step_allowed((2.4, -.497), (2.5, -.505))
    assert p.step_allowed((2.4, -.34), (2.5, -.36))
    assert not p.step_allowed((2., 0.), (3., 0.))


def test_successive_manual_grants_invalidate_review_even_with_no_motion(trial):
    p = trial.p
    p.command("pause", "pause")
    p.require_rejoin()
    trial.tick(control="TELEOP")
    assert p.snapshot()["detour"] is None
    trial.tick(control="NONE")
    first = p.snapshot()["detour"]
    assert first["kind"] == "REJOIN"
    p.require_rejoin()
    trial.tick(control="NONE")
    second = p.snapshot()["detour"]
    assert first["token"] != second["token"]
    trial.reject("DETOUR_APPROVAL_REQUIRED", detour_token=first["token"])
    trial.xy[1] += .6
    trial.tick(control="NONE")
    assert not p.snapshot()["detour"] and p.state["reason"] == "INTERVENTION"
    trial.reject("DETOUR_APPROVAL_REQUIRED", detour_token=second["token"])


def test_wait_interrupted_by_link_loss_still_requires_the_same_dwell_and_approval(trial):
    p = trial.p
    p.set_exclusions([intrusion(p.map)])
    trial.tick(connected=False)
    trial.tick()
    assert p.state["phase"] == "HELD" and not p.snapshot()["detour"]
    trial.reject("DETOUR_APPROVAL_REQUIRED")
    trial.now += 3.
    trial.tick()
    assert p.snapshot()["detour"]["kind"] == "DETOUR"


def test_loss_requires_a_fresh_match_and_subsequent_stationary_observation(trial):
    from sim_models.sensor_plant import SensorPlant
    p = trial.p
    trial.tick(nav_fault="LOCALIZATION_LOST")
    trial.tick()
    for stamp, scan, reason in ((trial.now-4, [1.]*180, "SCAN_STALE"),
                                (trial.now+1, [1.]*180, "SCAN_STALE"),
                                (trial.now, [True]*180, "SCAN_INVALID"),
                                (trial.now, [3.]*180, "REGISTRATION_FAILED")):
        with pytest.raises(ValueError, match=reason):
            p.relocalize(stamp, scan)
    plant = SensorPlant(p.map, "patrol")
    plant.pose[:] = [*trial.xy, trial.yaw]
    scan = plant._scan(0.)
    fix = p.relocalize(trial.now, scan)
    trial.reject("LOCALIZATION_LOST")
    with pytest.raises(ValueError, match="SCAN_STALE"):
        p.relocalize(trial.now, scan)
    trial.xy, trial.yaw = fix[:2], fix[2]
    trial.tick()
    assert p.snapshot()["detour"]["kind"] == "RELOCALIZED"
    p.tick(replace(p.obs, stopped=False, speed=.2))
    assert not p.snapshot()["detour"]


def test_reopen_a_held_run_requires_new_evidence(campus, tmp_path):
    path = tmp_path/"m33.sqlite"
    now = [33.]
    p = CorridorPatrol(path, campus, clock=lambda: now[0])
    r = p.command("route", "save", name="test", points=[[2., 0.]])
    p.command("approve", "approve", **r)
    p.command("queue", "enqueue", route_id=r["route_id"])
    p.command("start", "arm")
    p.tick(Observation(0., 0.))
    p.command("pause", "pause")
    p.require_rejoin()
    p.tick(Observation(.35, 0.))
    old = p.snapshot()["detour"]
    p.close()
    p = CorridorPatrol(path, campus, clock=lambda: now[0])
    try:
        assert not p.snapshot()["detour"]
        p.tick(Observation(.35, 0.))
        assert p.snapshot()["detour"]["token"] != old["token"]
        with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
            p.command("late", "resume", detour_token=old["token"])
    finally:
        p.close()


@pytest.mark.parametrize("mode", ["REAL", "BENCH", "MOCK"])
def test_only_sim(mode, campus):
    with pytest.raises(ValueError, match="SIM_ONLY"):
        CorridorPatrol(":memory:", campus, mode=mode)


@pytest.mark.parametrize("measured,drawn,radius,yaw,expected", [
    (True, True, .20, None, CAMPUS_CHECKER),
    (True, True, .50, None, CAMPUS_CHECKER),
    (True, False, .20, None, "gait_position_checker"),
    (False, True, .20, None, "general_goal_checker"),
    (True, True, .20, 0., "general_goal_checker"),
    (True, True, .25, 1., "general_goal_checker"),
    (True, True, math.nextafter(.20, 0.), None, "general_goal_checker"),
    (True, True, float("nan"), None, "general_goal_checker"),
    (True, True, True, None, "general_goal_checker"),
])
def test_checker_scope(measured, drawn, radius, yaw, expected):
    goal = dict(radius=radius, yaw=yaw)
    assert goal_checker(goal, measured_joints=measured, drawn_route=drawn) == expected
    assert goal == dict(radius=radius, yaw=yaw)


@pytest.mark.parametrize("goal,estimate", [
    ((-47.21, 119.51), (-47.1777003548, 119.412546841)),  # W3, M39 step 4192
    ((-48.46, 119.61), (-48.5212297434, 119.519828953)),  # HOME, M39 step 4710
])
def test_old_reversal_poses_fall_inside_tracking_window(goal, estimate):
    assert .095 < math.dist(goal, estimate) < TRACKING_RADIUS_M
    assert SETTLING_MARGIN_M >= .08 and TRACKING_RADIUS_M + SETTLING_MARGIN_M <= .20

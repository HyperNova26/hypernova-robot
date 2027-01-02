# SPDX-License-Identifier: Apache-2.0
"""SIM profile selection, independent position input and scan-based route approval."""
from contextlib import closing
from dataclasses import replace
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from hn_patrol.corridor import DrawnPatrol, PLANNING_MARGIN, clear, valid_path
from hn_patrol.engine import Observation, length
from hn_patrol.localization import ANGLES, BEAMS, MOUNT_X, PositionFix, RANGE_M
from hn_patrol.obstacle import MAX_RANGE_M
from hn_patrol.patrol_scan import ScanClosures, detect, detour
from hn_patrol.perception import Perception
from hn_patrol.route import CampusMap, FRAME
from hn_patrol.sim_mission import drawn_patrol
from patrol_profile import Profile
from sim_scenarios.patrol_routes import first, intrusion
from sim_models.sensor_plant import SensorPlant


def test_bridge_and_actor_are_explicit_sim_choices(tmp_path):
    assert Profile().bridge == "loop_bridge"
    for policy in ("CampusTrot", "OmniTrot", "HYPER4999"):
        (tmp_path/"m32-inputs.json").write_text(json.dumps(dict(profile="M36", board="L3_SIM", policy=policy)))
        assert Profile.read(tmp_path) == Profile("L3_SIM", policy)
        assert Profile.read(tmp_path).bridge == "loop_bridge_l3"


@pytest.mark.parametrize("board,policy", [("REAL", "CampusTrot"), ("L3", "OmniTrot"),
                                           ("L3_SIM", "unknown"), ("R7", "../model.py")])
def test_refuse_unbound_profile(board, policy):
    with pytest.raises(ValueError):
        Profile(board, policy)


@pytest.fixture
def campus():
    grid = np.full((161, 161), 254, np.uint8)
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-8.05, -8.05, 0.],
                     (0., 0.), {"synthetic": "m36"})


@pytest.fixture
def legs(campus):
    route = first(campus)
    return campus.route(route["points"], route["home"])


def scan(campus, pose, center):
    # Use the range fixture's ray intersections, including quantization and noise.
    plant = SensorPlant(campus, "patrol")
    plant.pose[:] = pose
    plant.actor = center[:2]
    return plant._scan(0.)


@pytest.mark.parametrize("pose", [(1.1, .03, 0.), (1.17, .08, .21), (.96, .02, -.4),
                                  (1.24, -.02, 1.64), (1.21, .01, 2.2), (1.1, .03, -1.8)])
@pytest.mark.parametrize("case", ["patrol", "blocked"])
def test_post_in_map_coordinates_bounds_true_surface(campus, legs, pose, case):
    post = intrusion(campus, case)
    path = legs[1]["path"]
    ranges = scan(campus, pose, post)
    result = detect(campus, pose, ranges, path)
    disk, beams = result["disk"], result["beams"]
    assert disk[2] == pytest.approx(.31) and math.dist(post[:2], disk[:2]) + .22 <= disk[2]
    assert len(beams) >= 4 and np.all(ranges[beams] < RANGE_M) and result["error_m"] < .07
    assert not clear(path, [disk])
    if case == "blocked":
        with pytest.raises(ValueError, match="INTERVENTION"):
            detour(campus, path, path, [disk])
    else:
        changed = detour(campus, path, path, [disk])
        assert changed != path and changed[0] == path[0] and changed[-1] == path[-1]
        assert clear(changed, [disk], PLANNING_MARGIN)
        assert valid_path(campus, changed, path, [disk])
        assert clear(legs[-1]["path"], [disk])


@pytest.mark.parametrize("malformed", [None, [], np.ones((90, 2)), np.ones(180, bool), np.ones(180, int),
                                       np.ones(179), np.full(180, "1.0"), *[
                                           np.r_[np.ones(179), value] for value in (
                                               0., -.01, RANGE_M+.01, np.inf, np.nan)]])
def test_malformed_scan_is_not_clearance(campus, legs, malformed):
    with pytest.raises(ValueError, match="SCAN_INVALID"):
        detect(campus, (1., 0., 0.), malformed, legs[1]["path"])


@pytest.mark.parametrize("pose", [(1., 2.), (np.inf, 0., 0.), (0., 1., np.nan)])
def test_missing_or_nonfinite_pose(campus, legs, pose):
    with pytest.raises(ValueError, match="SCAN_INVALID"):
        detect(campus, pose, np.full_like(ANGLES, RANGE_M), legs[1]["path"])


def test_absent_sparse_unrelated_or_non_circular_returns(campus, legs):
    pose, path = (1.1, .03, 0.), legs[1]["path"]
    empty = np.full_like(ANGLES, RANGE_M)
    assert detect(campus, pose, empty, path) is None
    post = scan(campus, pose, intrusion(campus, "patrol"))
    assert detect(campus, pose, post, legs[0]["path"]) is None
    hits = np.flatnonzero(post < RANGE_M)
    sparse = empty.copy()
    sparse[hits[:3]] = post[hits[:3]]
    assert detect(campus, pose, sparse, path) is None
    # An unmapped plane at x=2.45 is not evidence of a round post.
    wall = empty.copy()
    ahead = np.cos(ANGLES) > .5
    wall[ahead] = (2.45-pose[0]-MOUNT_X)/np.cos(ANGLES[ahead])
    assert detect(campus, pose, wall, path) is None


def test_mapped_surface_is_not_a_new_closure(campus, legs):
    pose, path = (1.1, .03, 0.), legs[1]["path"]
    ranges = scan(campus, pose, intrusion(campus, "patrol"))
    assert detect(campus, pose, ranges, path)
    for r, angle in zip(ranges, ANGLES):
        if r < RANGE_M:
            u, v = campus.world_to_pixel((pose[0]+MOUNT_X+float(r)*math.cos(angle),
                                          pose[1]+float(r)*math.sin(angle)))
            campus._grid[v, u] = 0
    assert detect(campus, pose, ranges, path) is None


def test_two_posts_in_a_single_scan_include_the_rear_seam(campus):
    scanner = ScanClosures(campus)
    path = [[-2., 0.], [2., 0.]]
    pose = [0., 0., 0.]
    posts = [(-1.4, 0.), (1.7, .2)]
    raw = np.minimum(*(scan(campus, pose, post) for post in posts))
    estimator = SimpleNamespace(last_scan=.1, localizer=SimpleNamespace(
        pose=pose, mode="TRACKING", last_ns=100_000_000))
    change = scanner.observe(.1, estimator, raw, path, [])
    assert len(change["added"]) == 2
    assert any({0, 179} <= set(hit["beams"]) for hit in change["added"])
    assert all(math.dist(post, disk[:2]) <= .09
               for post, disk in zip(posts, change["disks"], strict=True))
    # A small change in pose must not create another disk or approval request.
    estimator.last_scan = .2
    estimator.localizer.last_ns += 100_000_000
    estimator.localizer.pose = [.01, -.01, .01]
    assert scanner.observe(.2, estimator, raw, path, change["disks"]) is None


@pytest.mark.parametrize("interruption", ["occluded", "edge", "sparse", "lost", "unsynced",
                                          "missing", "stale", "repeat", "pose_gap"])
def test_clearance_requires_continuous_localized_free_rays(campus, interruption):
    scanner = ScanClosures(campus)
    disks = [[1.8, 0., .31]]
    free = np.full_like(ANGLES, RANGE_M)

    def measured(step, bad=None):
        pos = SimpleNamespace(last_ns=step*100_000_000, mode="TRACKING", pose=[0., 0., 0.])
        estimator = SimpleNamespace(last_scan=step/10, localizer=pos)
        ranges = free.copy()
        if bad == "occluded":
            ranges = scan(campus, pos.pose, [.9, 0.])
        elif bad == "edge":
            # Centre visible but the far side is beyond the 3 m scanner.
            pos.pose = [-1.2, 0., 0.]
        elif bad == "sparse":
            ranges[len(ANGLES)//2] = 1.7  # Too few hits to classify, still occupied.
        elif bad == "lost":
            pos.mode = "LOST"
        elif bad == "unsynced":
            estimator.last_scan -= .1
        elif bad == "pose_gap":
            pos.last_ns -= 100_000_000
        elif bad == "missing":
            ranges = None
        elif bad == "stale":
            pos.last_ns = None
        return scanner.observe(step/10, estimator, ranges, None, disks)

    for step in range(1, 6):
        assert measured(step) is None
    assert measured(5 if interruption == "repeat" else 6, interruption) is None
    for step in range(7, 12):
        assert measured(step) is None
    assert measured(12) == dict(added=[], cleared=disks, disks=[])


def test_clear_suffix_never_rewinds_or_skips_destination(campus, legs):
    path = legs[1]["path"]
    remaining = path[1:]
    assert detour(campus, path, remaining, [[1., 0., .22]]) == remaining
    with pytest.raises(ValueError, match="INTERVENTION"):
        detour(campus, path, remaining, [[*path[-1], .22]])
    with pytest.raises(ValueError, match="INTERVENTION"):
        detour(campus, path, [[2., -1.], path[-1]], [])


@pytest.mark.parametrize("change", ["manual", "reserve", "blocked_home", "misaligned"])
def test_review_covers_remaining_route_and_needs_fresh_approval(campus, legs, change):
    now = 100.
    patrol = drawn_patrol(":memory:", campus, clock=lambda: now)
    try:
        patrol.tick(Observation(*campus.station))
        saved = patrol.command("save", "save", **first(campus))
        patrol.command("approve", "approve", **saved)
        patrol.command("queue", "enqueue", route_id=saved["route_id"])
        patrol.command("start", "arm")
        w1 = patrol.tick(Observation(*campus.station))
        obs = Observation(w1["x"], w1["y"])
        assert patrol.arrive(w1["id"], w1["run_id"], w1["attempt"])
        patrol.tick(obs)
        assert patrol.inspect("NORMAL", "sim://scan-fixture", run_id=w1["run_id"], attempt=1,
                              goal_id=w1["id"], captured_at=now)
        w2 = patrol.tick(obs)
        pose = [*obs.xy, obs.yaw]
        hit = detect(campus, pose, scan(campus, pose, intrusion(campus, "patrol")), w2["path"])
        patrol.set_exclusions([hit["disk"]])
        assert not patrol.arrive(w2["id"], w2["run_id"], w2["attempt"])
        assert not patrol.tick(obs) and patrol.state["phase"] == "WAIT_CLEAR"
        if change == "misaligned":
            obs = replace(obs, yaw=1.5)
        now += 3.05
        assert not patrol.tick(obs)
        proposal = patrol.snapshot()["detour"]
        assert proposal["remaining_m"] == pytest.approx(length(proposal["path"]) + length(legs[-1]["path"]))
        assert proposal["route_token"] == saved["token"] and proposal["name"] == "W2"
        if change == "misaligned":
            with pytest.raises(ValueError, match="REJOIN_ALIGNMENT"):
                patrol.command("turned", "resume", detour_token=proposal["token"])
        elif change == "reserve":
            patrol.tick(replace(obs, soc=.101))
            with pytest.raises(ValueError, match="INSUFFICIENT_RESERVE"):
                patrol.command("low", "resume", detour_token=proposal["token"])
        elif change == "blocked_home":
            patrol.set_exclusions([hit["disk"], [*campus.station, .22]])
            assert not patrol.tick(obs) and patrol.state["reason"] == "INTERVENTION"
            assert not patrol.snapshot()["detour"]
        else:
            patrol.require_rejoin()
            moved = replace(obs, x=obs.x+.09)
            assert not patrol.tick(moved)
            updated = patrol.snapshot()["detour"]
            assert updated["sequence"] > proposal["sequence"] and updated["token"] != proposal["token"]
            with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
                patrol.command("old", "resume", detour_token=proposal["token"])
            patrol.command("current", "resume", detour_token=updated["token"])
            new = patrol.tick(moved)
            assert new["attempt"] == 2 and new["id"] != w2["id"] and new["run_id"] == w2["run_id"]
            assert new["name"] == "W2" and new["path"][-1] == w2["path"][-1]
            assert patrol.report(w2["run_id"])["segments"] == legs
            return
        assert not patrol.state["goal"] and patrol.state["attempt"] == 1 and not patrol.state.get("amendment")
    finally:
        patrol.close()


@pytest.mark.parametrize("change", ["empty", "nonfinite", "skip", "erase"])
def test_replacement_planner_cannot_rewrite_approval_or_clear_an_obstacle(campus, change):
    called = []

    def invalid_plan(campus_map, original, remaining, obstacles):
        called.append(campus_map)
        original[-1][0] += 1.
        obstacles.clear()
        if change == "empty":
            return []
        if change == "nonfinite":
            return [remaining[0], [float("nan"), 0.], remaining[-1]]
        if change == "skip":
            return [remaining[-1]]
        return remaining

    now = 100.
    with closing(DrawnPatrol(":memory:", campus, plan_detour=invalid_plan, clock=lambda: now)) as patrol:
        obs = Observation(*campus.station)
        patrol.tick(obs)
        saved = patrol.command("save", "save", name="test", points=[[2., 0.]])
        patrol.command("approve", "approve", **saved)
        patrol.command("queue", "enqueue", route_id=saved["route_id"])
        patrol.command("start", "arm")
        goal = patrol.tick(obs)
        disk = [1., .1, .2]
        patrol.set_exclusions([disk])
        assert not patrol.tick(obs)
        now += 3.05
        assert not patrol.tick(obs)
        assert called == [campus]
        assert patrol.state["reason"] == "INTERVENTION" and not patrol.snapshot()["detour"]
        assert patrol.state["exclusions"] == [disk]
        assert patrol.report(goal["run_id"])["segments"][0]["path"] == goal["path"]


ZERO = (0., 0., 0.)
CLEAR = np.full(BEAMS, 3.)


@pytest.fixture
def rig():
    campus = CampusMap.synthetic()
    p = Perception(campus, ZERO, independent_position=True, bidirectional=True)
    fix = PositionFix(20_000_000, campus.version, FRAME, "trunk", "TRACKING", ZERO)
    return p, fix


def test_position_required_even_with_clear_scan(rig):
    p, _ = rig
    p.measure(.02, ZERO, CLEAR)
    assert p.status(.02)["reason"] == "LOCALIZATION_ACQUIRING"
    assert not p.status(.02)["ready"]


@pytest.mark.parametrize("override", [
    {"status": "LOST"}, {"status": "DEGRADED"}, {"map_version": "previous"},
    {"frame": "odom"}, {"child": "mlx_lidar"}, {"stamp_ns": 20_000_000},
    {"stamp_ns": 60_000_000}, {"pose": (0., float("nan"), 0.)},
    {"pose": (.5, 0., 0.)}, {"pose": (0., 0., 1.)}, {"pose": (True, 0., 0.)},
])
def test_invalid_position_cannot_be_renewed_by_a_good_scan_or_fix(rig, override):
    p, fix = rig
    p.measure(.02, ZERO, CLEAR, position=fix)
    assert p.status(.02)["ready"]
    bad = replace(replace(fix, stamp_ns=40_000_000), **override)
    p.measure(.04, ZERO, CLEAR, position=bad)
    assert p.status(.04)["reason"] == "LOCALIZATION_LOST"
    p.measure(.06, ZERO, CLEAR, position=replace(fix, stamp_ns=60_000_000))
    assert not p.resume(.06, stopped=True)
    assert p.status(.06)["speed_scale"] == 0


@pytest.mark.parametrize("late", [True, False])
def test_position_outage_with_live_near_scans(rig, late):
    p, fix = rig
    p.measure(.02, ZERO, CLEAR, position=fix)
    for step in range(2, 16):
        p.measure(step/50, ZERO, CLEAR)
        assert p.status(step/50)["ready"]
    # A sample exactly on the timeout boundary must not hide the gap.
    p.measure(.32, ZERO, CLEAR, position=replace(fix, stamp_ns=320_000_000) if late else None)
    assert p.status(.32)["reason"] == "LOCALIZATION_LOST"
    assert p.status(.32)["scan_age_ms"] == 0


def test_fresh_position_never_bypasses_obstacle_or_scan_timeout(rig):
    p, fix = rig
    assert MAX_RANGE_M == 3.
    p.measure(.02, ZERO, CLEAR, position=fix)
    for step in range(2, 10):
        p.measure(step/50, ZERO, None, position=replace(fix, stamp_ns=step*20_000_000))
    assert p.status(.18)["reason"] == "SCAN_STALE"
    assert p.status(.18)["position_age_ms"] == 0


@pytest.mark.parametrize("distance,reason", [(.5, "OBSTACLE_BLOCKED"), (3.5, "SCAN_INVALID")])
def test_near_measurements_keep_their_original_contract(rig, distance, reason):
    p, fix = rig
    scan = CLEAR.copy()
    scan[BEAMS//2] = distance
    p.measure(.02, ZERO, scan, position=fix)
    assert p.status(.02)["reason"] == reason
    assert not p.status(.02)["ready"]


def test_long_corridor_localization_does_not_depend_on_near_hits():
    # No near hits for more than the local dead-reckoning distance and time.
    campus = CampusMap(np.full((151, 301), 254, np.uint8), np.ones((151, 301), bool),
                       [-10.05, -7.55, 0.], (0., 0.), {"synthetic": "empty"})
    p = Perception(campus, ZERO, independent_position=True)
    for step in range(1, 1001):
        t = step/50
        fix = (PositionFix(step*20_000_000, campus.version, FRAME, "trunk", "TRACKING", (.4*t, 0., 0.))
               if step % 5 == 1 else None)
        p.measure(t, (.4, 0., 0.), CLEAR if fix else None, position=fix)
        assert p.status(t)["ready"]
    assert p.localizer.pose[0] == pytest.approx(8.)

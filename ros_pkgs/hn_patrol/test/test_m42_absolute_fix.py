# SPDX-License-Identifier: Apache-2.0
"""SIM-only recovery using body-relative reference points and fresh wall ranges."""
import math

import numpy as np
import pytest

from hn_patrol.absolute_fix import solve
from hn_patrol.route import CampusMap
from sensor_plant import SensorPlant


ANCHORS = {"north": (-.7, 1.3), "east": (1.4, -.3), "west": (-1.1, -.9)}
POSE = (.07, -.03, .113)
STAMP = 77.12


def campus(*, walls=True):
    grid = np.full((121, 121), 254, np.uint8)
    if walls:
        grid[36, 45:75] = 0
        grid[33, 76:94] = 0
        grid[50:84, 36] = 0
    road = np.ones_like(grid, dtype=bool)
    road[65:71, 85:95] = False
    return CampusMap(grid, road, [-6.05, -6.05, 0.], (0., 0.), {"synthetic": "m42"})


def observations(anchors=ANCHORS, pose=POSE):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [[name, (px-x)*c + (py-y)*s, (py-y)*c - (px-x)*s] for name, (px, py) in anchors.items()]


def ranges(grid, pose=POSE):
    sensor = SensorPlant(grid, "reference", seed=42)
    sensor.pose[:] = pose
    return sensor._scan(0.)


@pytest.mark.parametrize("yaw", [.113, -.11, 3.124, -3.12])
def test_absolute_pose_has_no_dock_or_history_dependency(yaw):
    grid = campus()
    pose = (*POSE[:2], yaw)
    obs = observations(pose=pose)
    obs[0][1] += .001
    obs[1][2] -= .001
    obs.reverse()
    result = solve(grid, ANCHORS, obs, ranges(grid, pose), STAMP)
    assert result.mode == "TRACKING" and result.matches >= 8
    assert result.time == result.fix == result.scan_time == STAMP
    assert math.dist(result.pose[:2], pose[:2]) <= .04
    assert abs(math.remainder(result.pose[2]-yaw, math.tau)) < .02
    result.predict(STAMP+.02, (0., 0., 0.))
    assert result.mode == "TRACKING" and result.time > STAMP


@pytest.mark.parametrize("bad", [0., -1, True, "1", None, float("inf"), float("nan"), 10**500])
def test_invalid_sensor_epoch(bad):
    grid = campus()
    with pytest.raises(ValueError, match="FIX_STAMP"):
        solve(grid, ANCHORS, observations(), ranges(grid), bad)


@pytest.mark.parametrize("damage", [
    lambda obs: obs.pop(),
    lambda obs: obs[0].pop(),
    lambda obs: obs[0].__setitem__(0, "unregistered"),
    lambda obs: obs[0].__setitem__(0, "east"),
    lambda obs: obs[0].__setitem__(0, []),
    lambda obs: obs[0].__setitem__(1, float("nan")),
    lambda obs: obs[0].__setitem__(1, True),
    lambda obs: obs[0].__setitem__(2, "0.3"),
    lambda obs: obs[0].__setitem__(2, 3.1),
    lambda obs: obs[0].__setitem__(2, obs[0][2]+.03),
    lambda obs: obs[0].__setitem__(2, -obs[0][2]),
])
def test_invalid_observation_is_not_discarded_to_fit_a_subset(damage):
    grid, obs = campus(), observations()
    damage(obs)
    with pytest.raises(ValueError, match="ANCHOR_"):
        solve(grid, ANCHORS, obs, ranges(grid), STAMP)


@pytest.mark.parametrize("anchors", [
    {"a": (1., 1.), "b": (1., 1.), "c": (-1., -1.)},
    {"a": (1., 1.), "b": (.1, .101), "c": (-1., -1.)},
    {"a": (1., 1.), "b": (1., 1.01), "c": (1.01, 1.)},
])
def test_ambiguous_reference_geometry(anchors):
    grid = campus()
    with pytest.raises(ValueError, match="ANCHOR_"):
        solve(grid, anchors, observations(anchors), ranges(grid), STAMP)


@pytest.mark.parametrize("bias", [.04, .11, 1.5, math.pi])
def test_internally_consistent_wrong_heading_is_vetoed_by_scan(bias):
    grid = campus()
    obs = observations(pose=(*POSE[:2], POSE[2]+bias))
    with pytest.raises(ValueError, match="SCAN_MAP_CONFLICT"):
        solve(grid, ANCHORS, obs, ranges(grid), STAMP)


@pytest.mark.parametrize("damage", ["missing", "invalid", "encoder", "deleted", "phantom", "obstacle"])
def test_scan_is_required_in_both_directions(damage):
    grid = campus()
    scan = ranges(grid)
    if damage == "missing":
        scan = scan[:-1]
    elif damage == "invalid":
        scan = scan.tolist()
        scan[13] = True
    elif damage == "encoder":
        scan = np.roll(scan, 90)
    elif damage == "deleted":
        scan[scan.argmin()] = 3.
    elif damage == "phantom":
        scan[90] = 2.5
    elif damage == "obstacle":
        scan[0] = .6
    with pytest.raises(ValueError, match="SCAN_|OBSTACLE_BLOCKED"):
        solve(grid, ANCHORS, observations(), scan, STAMP)


def test_unmapped_road_mask_is_not_a_landmark():
    grid = campus(walls=False)
    with pytest.raises(ValueError, match="SCAN_INSUFFICIENT"):
        solve(grid, ANCHORS, observations(), ranges(grid), STAMP)


def test_landmarks_on_the_wrong_side_of_a_keepout_do_not_authorize_a_fix():
    grid = campus()
    pose = (2.8, -.8, 0.)
    anchors = {key: (x+pose[0], y+pose[1]) for key, (x, y) in ANCHORS.items()}
    with pytest.raises(ValueError, match="ANCHOR_POSITION"):
        solve(grid, anchors, observations(anchors, pose), ranges(grid, pose), STAMP)

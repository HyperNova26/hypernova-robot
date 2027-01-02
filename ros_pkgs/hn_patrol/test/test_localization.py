# SPDX-License-Identifier: Apache-2.0
"""Sensor-only positioning, lost scans and fixed map landmarks."""

import numpy as np
import pytest

from hn_patrol.inspection import classify_panel
from hn_patrol.localization import ANGLES, BEAMS, RANGE_M, ScanLocalizer
from hn_patrol.perception import Perception
from hn_patrol.route import CampusMap
from sim_models.sensor_plant import SensorRig, dock_prior


@pytest.fixture
def walls():
    grid = np.full((201, 241), 254, np.uint8)
    grid[120:123, 63:170] = 0
    grid[90:146, 76:80] = 0
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-10.05, -10.05, 0.], [0., 0.], {})


def test_prior_cannot_authorize_motion_before_first_fix():
    p = Perception(CampusMap.synthetic(), [0., 0., 0.])
    p.measure(.02, (0., 0., 0.), [RANGE_M]*BEAMS)
    status = p.status(.02)
    assert not status["ready"] and status["speed_scale"] == 0.
    assert status["reason"] == "LOCALIZATION_ACQUIRING"


def test_unmapped_actor_alone_is_not_static_map_loss():
    p = Perception(CampusMap.synthetic(), [0., 0., 0.])
    ranges = np.where(abs(ANGLES) < .25, .65, RANGE_M)
    for step in range(1, 40):
        p.measure(step/50, (0., 0., 0.), ranges if step % 5 == 1 else None)
        assert p.status(step/50)["reason"] == "OBSTACLE_BLOCKED"
    assert p.localizer.mismatches == 0


def test_clear_rays_through_visible_wall_are_not_a_missing_scan(walls):
    rig = SensorRig(walls, "patrol", None)
    p = rig.estimator
    rig.measure(1, (0., 0., 0.))
    assert p.status(.02)["mode"] == "TRACKING"
    for k in range(2, 17):
        p.measure(k/50, (0., 0., 0.), [RANGE_M]*BEAMS if k % 5 == 1 else None)
    assert p.status(.32)["reason"] == "LOCALIZATION_LOST"
    assert not p.resume(.32, stopped=True)


@pytest.mark.parametrize("twist", [None, (0, 0), (None, 0, 0), (True, 0, 0), (float("nan"), 0, 0),
                                   (0., float("inf"), 0.), (0., 0., 5.), (1.2, 1.2, 0.), [[0], 0, 0]])
def test_bad_motion_measurement_cannot_recover_silently(walls, twist):
    loc = ScanLocalizer(walls, dock_prior(walls))
    loc.predict(.02, twist)
    loc.predict(.04, (0., 0., 0.))
    assert loc.mode == "LOST"


@pytest.mark.parametrize("t", [.02, .01, .10, float("nan")])
def test_clock_stall_rewind_and_gap(walls, t):
    loc = ScanLocalizer(walls, dock_prior(walls))
    loc.predict(.02, (0., 0., 0.))
    loc.predict(t, (0., 0., 0.))
    assert loc.mode == "LOST"


@pytest.mark.parametrize("speed,step", [(0., 900), (1., 251)])
def test_dead_reckoning_budget_is_bounded_by_time_and_distance(walls, speed, step):
    loc = ScanLocalizer(walls, dock_prior(walls))
    for k in range(1, step+1):
        loc.predict(k/50, (speed, 0., 0.))
    assert loc.mode == "LOST"


def test_sim_targets_are_fixed_to_the_map_and_unmodelled_targets_are_unknown(walls):
    rig = SensorRig(walls, "patrol", None)
    a, b = walls.demo_points()[0]
    assert classify_panel(rig.capture(a["x"], a["y"]))["result"] == "NORMAL"
    assert classify_panel(rig.capture(b["x"], b["y"]))["result"] == "INCIDENT"
    assert classify_panel(rig.capture(1., 1.))["reason"] == "MISSING"

# SPDX-License-Identifier: Apache-2.0
"""The SIM position producer cannot clear or refresh the independent obstacle veto."""
from dataclasses import replace

import numpy as np
import pytest

from hn_patrol.localization import BEAMS, PositionFix
from hn_patrol.obstacle import MAX_RANGE_M
from hn_patrol.perception import Perception
from hn_patrol.route import CampusMap, FRAME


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

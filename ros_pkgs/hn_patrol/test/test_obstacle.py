# SPDX-License-Identifier: Apache-2.0
"""M25 body-frame range veto. No ROS graph, device, pose or object labels."""
import json
import math

import numpy as np
import pytest

from hn_patrol.obstacle import CorridorGuard


ANGLES = np.linspace(-math.pi, math.pi, 180, endpoint=False)
FREE = np.full(180, 3.)


def hit(degrees, distance):
    ranges = FREE.copy()
    ranges[(degrees + 180) // 2] = distance
    return ranges


def test_first_scan_and_deadline():
    guard = CorridorGuard(ANGLES)
    status = guard.status(0.)
    assert status["reason"] == "SCAN_MISSING" and not status["latched"]
    assert not status["ready"] and status["speed_scale"] == 0.
    assert guard.observe(.02, FREE)
    assert guard.status(.02)["ready"] and guard.status(.169999)["speed_scale"] == 1.
    status = guard.status(.17)
    assert status["reason"] == "SCAN_STALE" and status["latched"]
    assert not status["ready"] and status["speed_scale"] == 0.


@pytest.mark.parametrize("degrees, distance, scale", [
    (0, 1.05, 0.), (0, 1.06, .7), (0, 1.8, .7), (0, 1.81, 1.),
    (-30, 1.20, 0.), (30, 1.20, 0.), (90, .65, 0.), (-180, .65, 0.),
    (-180, .80, 1.), (90, 1.3, 1.),
])
def test_swept_corridor_and_body_disk(degrees, distance, scale):
    guard = CorridorGuard(ANGLES)
    ranges = hit(degrees, distance)
    assert guard.observe(0., ranges)
    ranges.fill(3.)  # A subsequent driver write must not change the decision.
    status = guard.status(.02)
    assert status["speed_scale"] == scale and status["nearest_m"] == distance
    assert status["latched"] == (scale == 0.)
    assert status["ready"] == (scale > 0.)
    json.dumps(status, allow_nan=False)


@pytest.mark.parametrize("degrees, distance, scale", [
    (0, .85, 0.), (0, .90, .7), (0, 1.65, 1.),
    (-180, .84, 0.), (-180, .86, 1.),
])
def test_forward_mount_checks_body_clearance_and_reports_raw_range(degrees, distance, scale):
    guard = CorridorGuard(ANGLES, mount_x=.20)
    assert guard.observe(0., hit(degrees, distance))
    status = guard.status(0.)
    assert status["speed_scale"] == scale and status["nearest_m"] == distance


@pytest.mark.parametrize("mount", [None, True, math.nan, math.inf, -.60, .60])
def test_invalid_mount(mount):
    with pytest.raises(ValueError):
        CorridorGuard(ANGLES, mount_x=mount)


def test_crossing_with_unlabelled_rays_stays_held_until_explicit_resume():
    guard = CorridorGuard(ANGLES)
    rays = np.stack((np.cos(ANGLES), np.sin(ANGLES)), axis=1)
    scales = []
    for i in range(51):
        # First intersection of each simulated ray with a crossing cylinder.
        centre = np.array([1.1, -1.8 + .075 * i])
        along = rays @ centre
        disc = along**2 - (centre @ centre - .26**2)
        ranges = np.where((along > 0) & (disc >= 0.), along - np.sqrt(np.maximum(disc, 0.)), 3.)
        assert guard.observe(i / 10, ranges)
        status = guard.status(i / 10)
        if not scales or status["speed_scale"] != scales[-1]:
            scales.append(status["speed_scale"])
    assert scales == [1., .7, 0.]
    assert status["latched"] and status["ready"] and not status["current"]
    assert status["reason"] == "OBSTACLE_BLOCKED"
    assert not guard.resume(5., stopped=False)
    assert guard.status(5.)["speed_scale"] == 0.
    assert guard.resume(5., stopped=True)
    assert not guard.resume(5., stopped=True)
    assert guard.status(5.)["speed_scale"] == 1.


def test_clearance_requires_continuous_distinct_frames_and_fresh_resume():
    guard = CorridorGuard(ANGLES)
    guard.observe(0., hit(0, .9))
    for i in range(1, 6):
        guard.observe(i / 10, FREE)
    # Polling at 50 Hz is not new 10 Hz evidence.
    for t in (.52, .54, .56, .58, .60):
        status = guard.status(t)
        assert status["clear_frames"] == 5 and not status["ready"]
    guard.observe(.6, hit(0, 1.5))
    assert guard.status(.6)["clear_frames"] == 0
    for i in range(7, 13):
        guard.observe(i / 10, FREE)
    assert guard.status(1.2)["ready"]
    assert not guard.resume(1.35, stopped=True)
    assert guard.status(1.35)["reason"] == "SCAN_STALE"
    assert guard.observe(1.4, FREE)
    assert not guard.resume(1.4, stopped=True)


def test_unpolled_gap_and_duplicate_are_not_clearance():
    guard = CorridorGuard(ANGLES)
    guard.observe(.1, FREE)
    guard.observe(.25, FREE)
    assert guard.status(.25)["reason"] == "SCAN_STALE"
    assert guard.status(.25)["clear_frames"] == 1
    guard.observe(.35, FREE)
    assert not guard.observe(.35, FREE)
    assert guard.status(.35)["reason"] == "SCAN_INVALID"
    assert guard.status(.35)["clear_frames"] == 0
    assert not guard.observe(.3, FREE)
    for i in range(4, 10):
        guard.observe(i / 10, FREE)
    assert guard.status(.9)["ready"]
    guard.observe(1., hit(0, .9))
    assert not guard.resume(1., stopped=True)


@pytest.mark.parametrize("sample", [None, [], FREE[:-1], FREE[None], np.full(180, True),
                                    [True, *FREE[1:]], ["1", *FREE[1:]], hit(0, math.nan),
                                    hit(0, math.inf), hit(0, -1.), hit(0, 0.), hit(0, 3.01)])
def test_missing_or_invalid_beams_latch(sample):
    guard = CorridorGuard(ANGLES)
    guard.observe(0., FREE)
    assert not guard.observe(.1, sample)
    status = guard.status(.1)
    assert status["reason"] == ("SCAN_MISSING" if sample is None else "SCAN_INVALID")
    assert status["latched"] and not status["ready"] and status["speed_scale"] == 0.
    guard.observe(.2, FREE)
    assert not guard.resume(.2, stopped=True)


@pytest.mark.parametrize("t", [math.nan, math.inf, True, None, -1., .099])
def test_reject_future_or_invalid_clock(t):
    guard = CorridorGuard(ANGLES)
    guard.observe(.1, FREE)
    assert guard.status(t)["reason"] == "SCAN_INVALID"
    assert not guard.resume(.1, stopped=True)
    assert not guard.observe(t, FREE)


@pytest.mark.parametrize("angles", [ANGLES[:120], np.zeros(180), ANGLES[::3], [math.nan] * 180])
def test_require_full_coverage(angles):
    with pytest.raises(ValueError):
        CorridorGuard(angles)

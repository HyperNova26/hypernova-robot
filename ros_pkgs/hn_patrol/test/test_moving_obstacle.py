# SPDX-License-Identifier: Apache-2.0
"""Deterministic ray and SIM-only safety checks, without ROS or MuJoCo."""
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from hn_patrol.route import STATION
from moving_obstacle import MovingObstacle, cylinder_ranges, HEIGHT, RADIUS


def attitude(yaw, pitch=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    a, b = math.cos(pitch), math.sin(pitch)
    return np.array([[c*a, -s, c*b], [s*a, c, s*b], [-b, 0., a]])


class FlatScanner:
    """M10 field of view and scan order, with an analytic floor as the static scene."""
    max_dist = 3.
    ground = SimpleNamespace(fields=[SimpleNamespace(vx0=0., vy0=0., res=.1,
                                                    surface=lambda x, y: np.zeros_like(x))])

    def __init__(self):
        v, h = np.meshgrid(np.deg2rad(np.linspace(-17.5, 17.5, 15)),
                           np.deg2rad(np.linspace(-60, 60, 61)), indexing="ij")
        self.dirs = np.stack([np.cos(v)*np.cos(h), np.cos(v)*np.sin(h), np.sin(v)], -1).reshape(-1, 3)

    def pose(self, pos, rot):
        return pos + rot @ [.16, 0, .10], rot @ attitude(0., math.radians(15))

    def scan(self, pos, rot):
        origin, rotation = self.pose(pos, rot)
        z = (self.dirs @ rotation.T)[:, 2]
        mask = z < -origin[2] / self.max_dist
        cloud = self.dirs[mask] * (-origin[2] / z[mask, None])
        return cloud.astype(np.float32), np.zeros(len(cloud), bool)


def test_range_closed_caps_and_misses():
    origin = np.array([0., 0., .5])
    x = np.eye(3)
    assert cylinder_ranges(origin, x, np.array([2., 0., 0.]))[0] == pytest.approx(2.-RADIUS)
    assert np.isinf(cylinder_ranges(origin, x, np.array([3.27, 0., 0.]))).all()
    assert np.isinf(cylinder_ranges(origin, x, np.array([2., 0., .6]))).all()
    above = np.array([0., 0., HEIGHT+.35])
    assert cylinder_ranges(above, -x, np.zeros(3))[2] == pytest.approx(.35)
    assert cylinder_ranges(-origin, x, np.zeros(3))[2] == pytest.approx(.5)


def test_static_occlusion_and_missing_rays():
    o, lidar = MovingObstacle(STATION), FlatScanner()
    rot = attitude(math.atan2(1., 4.9))
    pos = np.r_[o.crossing - 2.*o.forward, .30]
    o.start(0.)
    # Entire FOV masked by a nearer wall. Existing labels and ranges survive.
    wall = (.48*lidar.dirs).astype(np.float32)
    mask = np.arange(len(wall)) % 2 == 1
    points, flags = o.scan(3.32, lidar, pos, rot, wall, mask)
    assert np.array_equal(points, wall) and np.array_equal(flags, mask)
    assert not o.visible and o.speed_scale == 1 and not o.blocked
    # Rays that missed the floor may now hit the cylinder. A far static
    # return on that same ray must be replaced, never duplicated.
    empty = np.empty((0, 3), np.float32)
    near, detected = o.scan(3.33, lidar, pos, rot, empty, np.empty(0, bool))
    assert detected.all() and o.visible == len(near) > 0 and o.blocked
    far = (2.95*lidar.dirs).astype(np.float32)
    merged, tagged = o.scan(3.34, lidar, pos, rot, far, np.zeros(len(far), bool))
    assert len(merged) == len(far) and tagged.sum() == o.visible
    assert np.array_equal(merged[~tagged], far[~tagged])
    assert np.all(np.linalg.norm(merged[tagged], axis=1) < 2.95)


def run_crossing(*, blind=False):
    o, lidar = MovingObstacle(STATION), FlatScanner()
    rot = attitude(math.atan2(1., 4.9))
    distance = .65
    o.start(0.)
    for i in range(171):
        t = i / 20
        pos = np.r_[np.array(STATION) + o.forward * distance, .30]
        if blind and o.blocked:
            rot = attitude(math.atan2(1., 4.9) + math.pi)
        points, mask = lidar.scan(pos, rot)
        merged, flags = o.scan(t, lidar, pos, rot, points, mask)
        assert merged.dtype == np.float32 and flags.dtype == np.bool_
        assert flags.sum() == o.visible and np.max(np.linalg.norm(merged, axis=1)) <= 3.000001
        if o.blocked:
            assert not o.can_resume(t, True) and o.speed_scale == 0
        if o.cleared:
            # No autonomous resumption. The external mission is still HELD.
            assert o.blocked_s is not None and not o.can_resume(t, False)
        if o.blocked_s is None:
            distance += .45 * o.speed_scale / 20
    return o, distance


def test_crossing_slow_then_hold_then_explicit_eligibility():
    o, distance = run_crossing()
    assert 0 < o.first_seen_s <= o.slowed_s < o.blocked_s < o.cleared_s
    assert o.blocked_s - o.slowed_s >= .75
    assert o.cleared_s > 2.5/.75 + .5 and o.min_clearance_m > .55
    assert 1.1 <= 3.-distance-RADIUS <= 1.6
    assert o.center(8.5) is None and not o.blocked and o.cleared
    assert o.can_resume(8.5, True)
    assert not o.can_resume(8.49, True) and not o.can_resume(8.66, True)
    json.dumps(o.snapshot(8.5), allow_nan=False)
    with pytest.raises(ValueError):
        o.start(9.)


def test_loss_of_visibility_cannot_clear_a_hold():
    o, _ = run_crossing(blind=True)
    assert o.center(8.5) is None and o.visible == 0
    assert o.blocked and not o.cleared and not o.can_resume(8.5, True)


def test_no_clearance_on_a_fresh_empty_or_occluded_scan():
    o, distance = run_crossing()
    lidar = FlatScanner()
    pos = np.r_[np.array(STATION) + o.forward * distance, .30]
    rot = attitude(math.atan2(1., 4.9))
    assert o.can_resume(8.5, True)
    o.scan(8.55, lidar, pos, rot, np.empty((0, 3), np.float32), np.empty(0, bool))
    assert not o.can_resume(8.55, True)
    o.scan(8.6, lidar, pos, rot, lidar.dirs.astype(np.float32), np.ones(len(lidar.dirs), bool))
    assert not o.can_resume(8.6, True)
    for k in range(11):
        t = 8.65 + k / 20
        o.scan(t, lidar, pos, rot, *lidar.scan(pos, rot))
        assert o.can_resume(t, True) == (k == 10)


def test_overlap_with_body_disk_keeps_resume_ineligible_after_passage():
    o, lidar = MovingObstacle(STATION), FlatScanner()
    o.start(0.)
    rot = attitude(math.atan2(1., 4.9))
    # Deliberately unsafe negative reference. A later clear view cannot undo contact.
    for i in range(64, 141):
        pos = np.r_[o.crossing - (.60 if i == 64 else 1.7)*o.forward, .30]
        o.scan(i/20, lidar, pos, rot, *lidar.scan(pos, rot))
    assert o.min_clearance_m < 0 and o.cleared
    assert not o.can_resume(7., True)


def test_clock_and_frame_validation():
    o, lidar = MovingObstacle(STATION), FlatScanner()
    pos, rot = np.r_[STATION, .30], np.eye(3)
    points, mask = lidar.scan(pos, rot)
    o.scan(1., lidar, pos, rot, points, mask)
    o.start(1.)
    for t in [1., .99, math.nan]:
        with pytest.raises(ValueError):
            o.scan(t, lidar, pos, rot, points, mask)
    with pytest.raises(ValueError):
        o.scan(1.1, lidar, pos, rot, points, mask[:-1])
    with pytest.raises(ValueError):
        o.scan(1.1, lidar, pos, rot, points * np.nan, mask)

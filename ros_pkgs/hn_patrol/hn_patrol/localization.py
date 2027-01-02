# SPDX-License-Identifier: Apache-2.0
"""Local 2-D registration on the campus occupancy grid, seeded at a known dock."""
from dataclasses import dataclass
from itertools import product
import math
from numbers import Real

import numpy as np

from .route import FRAME


BEAMS = 180
RANGE_M = 3.
ANGLES = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
MOUNT_X = .20
OFFSETS = np.asarray(list(product((0., -1., 1.), repeat=3)))
POSITION_TTL_NS = 300_000_000  # hn_interfaces/RobotState.pose_validity


@dataclass(frozen=True)
class PositionFix:
    """Time-aligned trunk pose in metres/radians. The producer owns registration."""
    stamp_ns: int
    map_version: str
    frame: str
    child: str
    status: str
    pose: tuple[float, float, float]
    matched_beams: int | None = None


class _Odometry:
    """Bounded body-frame velocity and gyro integration between observations."""

    def __init__(self, campus, prior):
        self.pose = np.array(prior, dtype=float, copy=True)
        if self.pose.shape != (3,) or not np.isfinite(self.pose).all() or not campus.free(*self.pose[:2].tolist()):
            raise ValueError("invalid dock prior")
        self.time = self.fix = self.distance = 0.
        self.matches = 0
        self.mode = "ODOMETRY"

    def predict(self, t, twist):
        if self.mode == "LOST":
            return
        if (not isinstance(t, Real) or isinstance(t, bool) or not isinstance(twist, (tuple, list, np.ndarray))
                or (isinstance(twist, np.ndarray) and twist.ndim != 1) or len(twist) != 3 or
                not all(isinstance(v, Real) and not isinstance(v, bool) and math.isfinite(v) for v in twist)):
            self.mode = "LOST"
            return
        dt = t - self.time
        if not 0. < dt <= .06 or math.hypot(*twist[:2]) > 1.5 or abs(twist[2]) > 4.:
            self.mode = "LOST"
            return
        self.time = t
        vx, vy, wz = twist
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose += np.array((vx*c - vy*s, vx*s + vy*c, wz)) * dt
        self.distance += math.hypot(vx, vy) * dt
        if t - self.fix >= 18. or self.distance >= 5.:
            self.mode = "LOST"


class ScanLocalizer(_Odometry):
    """Bounded endpoint registration without simulator state, route or future pose."""

    def __init__(self, campus, prior, *, range_m=RANGE_M):
        super().__init__(campus, prior)
        if type(range_m) not in (float, int) or not math.isfinite(range_m) or range_m <= 0:
            raise ValueError("invalid registration range")
        self.range_m = range_m
        self.occupied = (campus._grid < 90)[::-1]
        self.origin = np.asarray(campus.origin[:2])
        self.cell = campus.resolution
        self.scan_time = 0.
        self.mismatches = 0

    def _score(self, poses, hits, ranges):
        # A return should enter an occupied cell. Score the free side as well as
        # the occupied side, with a tolerance band for quantization and noise.
        yaw = poses[:, 2, None]
        a = yaw + ANGLES[hits]
        r = ranges[hits] + np.array([-.045, -.012, .012, .045])[:, None, None]
        x = poses[:, 0, None] + MOUNT_X*np.cos(yaw) + r*np.cos(a)
        y = poses[:, 1, None] + MOUNT_X*np.sin(yaw) + r*np.sin(a)
        u = np.floor((x-self.origin[0])/self.cell).astype(int)
        v = np.floor((y-self.origin[1])/self.cell).astype(int)
        height, width = self.occupied.shape
        valid = (u >= 0) & (v >= 0) & (u < width) & (v < height)
        cells = self.occupied[v.clip(0, height-1), u.clip(0, width-1)]
        support = valid.all(axis=0) & ~cells[0] & (cells[2] | cells[3])
        exact = support & ~cells[1] & cells[2]
        return support.sum(axis=1), exact.sum(axis=1)

    def _contradicts_map(self, ranges):
        # An uncharted return in open space may be a pedestrian. Only free
        # rays passing through mapped walls contradict a position estimate.
        x, y, yaw = self.pose
        r = np.arange(.05, self.range_m, .05)[:, None]
        u = (x + MOUNT_X*math.cos(yaw) + r*np.cos(ANGLES+yaw) - self.origin[0]) / self.cell
        v = (y + MOUNT_X*math.sin(yaw) + r*np.sin(ANGLES+yaw) - self.origin[1]) / self.cell
        h, w = self.occupied.shape
        valid = (u >= 0) & (v >= 0) & (u < w) & (v < h) & (r < ranges-.15)
        wall = self.occupied[v.astype(int).clip(0, h-1), u.astype(int).clip(0, w-1)]
        return np.count_nonzero(np.any(wall & valid, axis=0)) >= 8

    def _unmatched(self, ranges):
        self.mismatches = self.mismatches + 1 if self._contradicts_map(ranges) else 0
        if self.mismatches >= 3:
            self.mode = "LOST"

    def correct(self, t, ranges):
        if self.mode == "LOST":
            return
        r = np.asarray(ranges, dtype=float)
        if (not self.scan_time < t == self.time or r.shape != (BEAMS,)
                or not np.all((r > 0.) & (r <= self.range_m))):
            self.mode = "LOST"
            return
        self.scan_time = t
        hits = r < self.range_m
        self.matches = 0
        self.mode = "ODOMETRY"
        if hits.sum() < 8:
            return self._unmatched(r)
        pose = self.pose.copy()
        for unit in (.025, .01):
            candidates = pose + OFFSETS * (unit, unit, unit / 2.5)
            support, exact = self._score(candidates, hits, r)
            # Equal scores keep the prediction. Isolated moving returns may not
            # pull a pose away from the static map.
            best = int(np.argmax(support + exact - .65*np.sum(OFFSETS**2, axis=1)))
            pose = candidates[best]
            self.matches = int(support[best])
        if self.matches < max(6, .35 * hits.sum()):
            return self._unmatched(r)
        self.mode = "TRACKING"
        self.mismatches = 0
        self.pose = pose
        self.fix, self.distance = t, 0.


class PositionTracker(_Odometry):
    """Predict between independent position samples. A near scan never renews a fix."""

    def __init__(self, campus, prior):
        super().__init__(campus, prior)
        self.campus = campus
        self.last_ns = None

    def expired(self, now):
        return self.last_ns is not None and not 0 <= round(now * 1e9) - self.last_ns < POSITION_TTL_NS

    def receive(self, t, fix):
        if self.mode == "LOST":
            return
        # A late fix cannot conceal an outage or revive a lost generation.
        if self.expired(t):
            self.mode = "LOST"
            return
        if fix is None:
            return
        # Only synchronous poses enter the integrator. An asynchronous source must
        # first align its observation to this odometry tick, never just restamp it.
        if not (isinstance(fix, PositionFix) and type(fix.stamp_ns) is int
                and fix.stamp_ns == round(t * 1e9) and (self.last_ns is None or fix.stamp_ns > self.last_ns)
                and all(type(v) is str for v in (fix.frame, fix.child, fix.status, fix.map_version))
                and fix.frame == FRAME and fix.child == "trunk" and fix.map_version == self.campus.version
                and (fix.matched_beams is None or type(fix.matched_beams) is int and fix.matched_beams >= 0)
                and fix.status == "TRACKING" and type(fix.pose) is tuple and len(fix.pose) == 3
                and all(type(v) in (float, int) and math.isfinite(v) for v in fix.pose)
                and math.dist(fix.pose[:2], self.pose[:2]) <= .2
                and abs(math.remainder(fix.pose[2] - self.pose[2], math.tau)) <= .2
                and self.campus.free(*fix.pose[:2])):
            self.mode = "LOST"
            return
        self.last_ns = fix.stamp_ns
        self.pose[:] = fix.pose
        self.matches = fix.matched_beams
        self.mode = "TRACKING"
        self.fix, self.distance = t, 0.

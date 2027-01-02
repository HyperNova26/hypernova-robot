# SPDX-License-Identifier: Apache-2.0
"""Local SIM only. Composite a crossing cylinder into the M10 navigation scan.

The second, static scan is available only in simulation. It lets us separate
new returns from terrain without treating every keepout return as a pedestrian.
No robot pose, gait, physics contact or ROS topic is modified here.
"""
import math

import numpy as np
from scipy.spatial import cKDTree

from hn_patrol.route import BODY_RADIUS


RADIUS, HEIGHT, RANGE = .26, 1.60, 3.
SPEED, START, END = .75, -2.5, 3.5
SCAN_TTL, CLEAR_DWELL = .15, .5


def cylinder_ranges(origin, directions, base):
    """First positive intersection of unit world rays with the closed upright cylinder."""
    dx, dy, z = origin - base
    u, v, w = directions.T
    a = u*u + v*v
    b = dx*u + dy*v
    c = dx*dx + dy*dy - RADIUS**2
    disc = b*b - a*c
    # Intersect the infinite barrel and vertical slab, including both caps.
    with np.errstate(divide="ignore", invalid="ignore"):
        root = np.sqrt(np.maximum(0., disc))
        lo = np.where(a > 0, (-b-root) / a, -np.inf)
        hi = np.where(a > 0, (-b+root) / a, np.inf)
        near, far = -z / w, (HEIGHT-z) / w
    lo = np.maximum(lo, np.where(w != 0, np.minimum(near, far), -np.inf))
    hi = np.minimum(hi, np.where(w != 0, np.maximum(near, far), np.inf))
    hit = np.where(lo > 0, lo, hi)
    valid = ((disc >= 0) & ((a > 0) | (c <= 0)) & ((w != 0) | (0 <= z <= HEIGHT))
             & (lo <= hi) & (hit > 0) & (hit <= RANGE))
    return np.where(valid, hit, np.inf)


class MovingObstacle:
    """One right-to-left crossing on the station → W1 leg of the v3 demo.

    All times use the advancing SIM clock. 'blocked' is a current hazard, not
    the Patrol latch. Its release never sends a resume or a velocity command.
    """

    def __init__(self, station):
        self.forward = np.array([4.9, 1.]) / math.hypot(4.9, 1.)
        self.left = np.array([-self.forward[1], self.forward[0]])
        self.crossing = np.asarray(station, float) + 3.*self.forward
        self.started = self.last_scan_s = self.first_seen_s = self.slowed_s = None
        self.blocked_s = self.cleared_s = self._clear_since = None
        self.blocked = self.cleared = self._passed = False
        self.speed_scale = 1.
        self.nearest_m = self.clearance_m = self.min_clearance_m = None
        self.scans = self.visible = self.max_visible = 0
        self._rays = None

    def start(self, t):
        if (self.started is not None or not math.isfinite(t) or t < 0 or
                (self.last_scan_s is not None and t < self.last_scan_s)):
            raise ValueError("expected one crossing on the current SIM clock")
        self.started = t

    def center(self, t):
        if self.started is None or t < self.started:
            return None
        offset = START + SPEED*(t-self.started)
        return (self.crossing + offset*self.left).tolist() if offset <= END else None

    def _overlay(self, lidar, origin, rotation, points, mask, center):
        # MujocoNavLidar drops misses. Reassociate the compact cloud with the
        # actual sensor rays so a new return can also occupy a previously empty ray.
        if self._rays is None:
            self._rays = cKDTree(lidar.dirs)
        dirs = self._rays.data
        static = np.full(len(dirs), np.inf)
        labels = np.zeros(len(dirs), bool)
        distance = np.linalg.norm(points, axis=1)
        if not np.all((distance > 0) & (distance <= RANGE + 1e-6)):
            raise ValueError("invalid static range")
        error, idx = self._rays.query(points / distance[:, None])
        if np.any(error > 1e-5) or len(np.unique(idx)) != len(idx):
            raise ValueError("unmatched or duplicate static ray")
        static[idx], labels[idx] = distance, mask
        ground, = lidar.ground.fields
        x, y = center
        z = ground.surface(np.array([(x-ground.vx0)/ground.res]), np.array([(y-ground.vy0)/ground.res]))[0]
        if not math.isfinite(z):
            raise ValueError("crossing outside terrain")
        dynamic = cylinder_ranges(origin, dirs @ rotation.T, np.array([x, y, z]))
        nearer = dynamic + 1e-6 < static
        visible = nearer | np.isfinite(static)
        cloud = np.empty((len(dirs), 3), np.float32)
        cloud[idx] = points
        cloud[nearer] = dirs[nearer] * dynamic[nearer, None]
        labels[nearer] = True
        return cloud[visible], labels[visible], nearer[visible]

    def scan(self, t, lidar, pos, rotation, points, mask):
        """At each real scan time return (XYZ float32 sensor frame, obstacle mask)."""
        if not math.isfinite(t) or t < 0 or (self.last_scan_s is not None and t <= self.last_scan_s):
            raise ValueError("expected a fresh SIM scan")
        if self.last_scan_s is not None and t - self.last_scan_s >= SCAN_TTL:
            self._clear_since = None
        points, mask = np.asarray(points), np.asarray(mask)
        if (points.shape != (len(mask), 3) or mask.shape != (len(points),) or
                mask.dtype != np.bool_ or not np.isfinite(points).all() or lidar.max_dist != RANGE):
            raise ValueError("expected M10's 3 m navigation scan")
        origin, rot = lidar.pose(pos, rotation)
        center = self.center(t)
        self.clearance_m = None
        if center is not None:
            gap = math.dist(center, pos[:2]) - BODY_RADIUS - RADIUS
            self.clearance_m = gap
            if self.min_clearance_m is None or gap < self.min_clearance_m:
                self.min_clearance_m = gap
            points, mask, new = self._overlay(lidar, origin, rot, points, mask, center)
        else:
            new = np.zeros(len(points), bool)
        self.last_scan_s = t
        self.scans += 1
        self.visible = int(new.sum())
        self.max_visible = max(self.max_visible, self.visible)
        self.nearest_m = float(np.linalg.norm(points[new], axis=1).min()) if self.visible else None
        if self.started is None:
            return points, mask
        world = points @ rot.T + origin
        if self.visible and not self.cleared:
            if self.first_seen_s is None:
                self.first_seen_s = t
            front = (world[new, :2] - pos[:2]) @ self.forward
            side = (world[new, :2] - self.crossing) @ self.left
            ahead = (front > 0) & (front <= RANGE)
            if self.slowed_s is None and np.any(ahead & (abs(side) <= 1.65)):
                self.slowed_s = t
                self.speed_scale = .7
            if not self.blocked and np.any(ahead & (abs(side) <= .95)):
                self.blocked, self.blocked_s, self.speed_scale = True, t, 0.
            if self.blocked:
                # A disappearing or occluded obstacle alone cannot prove passage.
                self._passed = bool(np.min(side) > 1.1)
        if self._passed:
            # Require new ground returns beyond the vacated crossing, covering
            # both sides of the path as well as its centre, for a full dwell.
            delta = world[~mask, :2] - self.crossing
            lateral = delta[delta @ self.forward > 0] @ self.left
            clear = all(np.any(abs(lateral-offset) < .16) for offset in (-.35, 0., .35))
            if not clear:
                self._clear_since = None
            elif self._clear_since is None:
                self._clear_since = t
            elif self.blocked and t - self._clear_since >= CLEAR_DWELL:
                self.blocked, self.cleared, self.cleared_s, self.speed_scale = False, True, t, 1.
        else:
            self._clear_since = None
        return points, mask

    def can_resume(self, t, stopped):
        """Eligibility only. The caller must still require an explicit operator request."""
        return bool(self.cleared and stopped and 0 <= t - self.last_scan_s < SCAN_TTL
                    and self._clear_since is not None and self.last_scan_s - self._clear_since >= CLEAR_DWELL
                    and self.min_clearance_m is not None and self.min_clearance_m > 0)

    def snapshot(self, t):
        return dict(center=self.center(t), blocked=self.blocked, cleared=self.cleared,
                    speed_scale=self.speed_scale, visible=self.visible, nearest_m=self.nearest_m,
                    clearance_m=self.clearance_m, min_clearance_m=self.min_clearance_m,
                    first_seen_s=self.first_seen_s, slowed_s=self.slowed_s, blocked_s=self.blocked_s,
                    cleared_s=self.cleared_s, max_visible=self.max_visible, scans=self.scans,
                    last_scan_s=self.last_scan_s)

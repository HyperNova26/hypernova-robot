# SPDX-License-Identifier: Apache-2.0
"""M25 forward patrol veto using only body-frame ranges and the SIM clock."""
from numbers import Real

import numpy as np

from .route import BODY_RADIUS, STOP_FORWARD_M, STOP_SIDE_M


MAX_RANGE_M = 3.
SCAN_TTL_NS = 150_000_000
CLEAR_NS = 500_000_000


def _ns(seconds):
    if isinstance(seconds, Real) and not isinstance(seconds, bool) and 0 <= seconds < 2**33:
        return round(float(seconds) * 1e9)
    return None


def _vector(values):
    # Do not let a missing beam, a numeric string or a boolean become free space.
    if not isinstance(values, np.ndarray):
        if not isinstance(values, (tuple, list)) or not all(
                isinstance(v, Real) and not isinstance(v, bool) for v in values):
            return None
    a = np.asarray(values)
    if a.ndim == 1 and a.dtype.kind in "iuf" and np.isfinite(a).all():
        return a
    return None


class CorridorGuard:
    """One 360° scan on the body centreline, +x forward, angles in radians.

    Exactly 3 m denotes a measured ray with no closer return. A missing
    message never counts as a clear scan. No ray has an obstacle class or
    ground-truth label. A stationary object gets the same veto as a crossing.
    """

    def __init__(self, angles, *, mount_x=0., bidirectional=False):
        if (not isinstance(mount_x, Real) or isinstance(mount_x, bool)
                or not -BODY_RADIUS <= mount_x <= BODY_RADIUS):
            raise ValueError("expected a centreline sensor mount inside the body disk")
        self._mount_x = float(mount_x)
        self.bidirectional = bidirectional
        a = _vector(angles)
        if a is None or len(a) < 90:
            raise ValueError("expected full-circle planar bearings")
        a = a.astype(float, copy=False)
        bearings = np.sort(a % (2 * np.pi))
        gaps = np.diff(bearings, append=bearings[0] + 2 * np.pi)
        if gaps.min() < 1e-6 or gaps.max() > np.deg2rad(4.) + 1e-6:
            raise ValueError("duplicate bearings or incomplete coverage")
        self._forward, self._side = np.cos(a), np.abs(np.sin(a))
        self._last_now = self._stamp = self._clear_since = None
        self._reason = ""
        self._current = "SCAN_MISSING"
        self._nearest = None
        self._slow = False
        self._clear_frames = 0

    def _hold(self, reason):
        self._current = self._reason = reason
        self._clear_since = None
        self._clear_frames = 0

    def observe(self, stamp_s, ranges_m):
        """Accept each source frame once. A valid frame may itself demand a stop."""
        stamp = _ns(stamp_s)
        if stamp is None or (self._stamp is not None and stamp <= self._stamp):
            self._hold("SCAN_INVALID")
            return False
        if self._stamp is not None and stamp - self._stamp >= SCAN_TTL_NS:
            # A gap can fall between two control polls.
            self._hold("SCAN_STALE")
        self._stamp = stamp
        ranges = _vector(ranges_m)
        self._nearest = None
        if ranges is None or ranges.shape != self._forward.shape or np.any(
                (ranges <= 0) | (ranges > MAX_RANGE_M)):
            self._hold("SCAN_MISSING" if ranges_m is None else "SCAN_INVALID")
            return False

        x, side = self._mount_x + ranges * self._forward, ranges * self._side
        nearest = float(ranges.min())
        self._nearest = nearest if nearest < MAX_RANGE_M else None
        hit = ranges < MAX_RANGE_M
        if self.bidirectional:
            x = np.abs(x)  # Include the rear corridor on reversible SIM routes.
        ahead = hit & (x >= 0)
        # Contact margin in all directions, then two forward approach zones.
        self._slow = bool(np.any(ahead & (x <= 1.80) & (side <= 1.05)))
        near_body = hit & (np.hypot(x, side) <= BODY_RADIUS + .10)
        if np.any(near_body | (ahead & (x <= STOP_FORWARD_M) & (side <= STOP_SIDE_M))):
            self._hold("OBSTACLE_BLOCKED")
        else:
            self._current = ""
            if self._slow:
                self._clear_since = None
                self._clear_frames = 0
            else:
                if self._clear_since is None:
                    self._clear_since = stamp
                self._clear_frames += 1
        return True

    def status(self, now_s):
        """Poll before each integration. Only fresh observations advance clearance."""
        now = _ns(now_s)
        if now is None or (self._last_now is not None and now < self._last_now):
            self._hold("SCAN_INVALID")
        else:
            self._last_now = now
            if self._stamp is not None:
                if now < self._stamp:
                    self._hold("SCAN_INVALID")
                elif now - self._stamp >= SCAN_TTL_NS:
                    self._hold("SCAN_STALE")
        clear_ns = 0 if self._clear_since is None else self._stamp - self._clear_since
        ready = not self._current and (not self._reason or clear_ns >= CLEAR_NS)
        reason = self._reason or self._current
        return dict(reason=reason, current=self._current, latched=bool(self._reason), ready=ready,
                    speed_scale=0. if reason else .7 if self._slow else 1.,
                    nearest_m=self._nearest, clear_frames=self._clear_frames, clear_s=clear_ns / 1e9)

    def resume(self, now_s, *, stopped):
        """Call only for an explicit resume request after the measured stop."""
        status = self.status(now_s)
        if stopped is not True or not status["latched"] or not status["ready"]:
            return False
        self._reason = ""
        return True

# SPDX-License-Identifier: Apache-2.0
"""SIM-only scan evidence for a newly occupied part of an approved corridor."""
import math

import numpy as np

from .corridor_geometry import PLANNING_MARGIN, bypass, clear, valid_path
from .localization import ANGLES, MOUNT_X, RANGE_M
from .obstacle import CLEAR_NS, SCAN_TTL_NS
from .route import BODY_RADIUS


POST_RADIUS = .22
UNCERTAINTY = .09


def _rays(pose, scan):
    r = np.asarray(scan)
    if (r.shape != ANGLES.shape or r.dtype.kind != "f" or not np.all((r > 0) & (r <= RANGE_M))
            or len(pose) != 3 or not all(math.isfinite(v) for v in pose)):
        raise ValueError("SCAN_INVALID")
    x, y, yaw = pose
    origin = np.array([x+MOUNT_X*math.cos(yaw), y+MOUNT_X*math.sin(yaw)])
    headings = ANGLES + yaw
    rays = np.column_stack((np.cos(headings), np.sin(headings)))
    return origin, rays, r


def _returns(campus, path, origin, rays, r, retreat=None):
    """Fit each uncharted SIM post independently, including across the rear seam."""
    hits = origin + r[:, None]*rays
    # Exclude static-map returns and cells beside a mapped wall.
    u, v = np.floor((hits-np.array(campus.origin[:2]))/campus.resolution).astype(int).T
    grid = campus._grid[::-1]
    h, w = grid.shape
    candidate = (r < RANGE_M) & (u > 0) & (v > 0) & (u < w-1) & (v < h-1)
    for i in np.flatnonzero(candidate):
        if (grid[v[i]-1:v[i]+2, u[i]-1:u[i]+2] < 90).any():
            candidate[i] = False
    indices = np.flatnonzero(candidate)
    if len(indices) < 4:
        return
    cuts = np.flatnonzero((np.diff(indices) != 1) | (np.abs(np.diff(r[indices])) > .15)) + 1
    groups = np.split(indices, cuts)
    if len(groups) > 1 and candidate[0] and candidate[-1] and abs(r[-1]-r[0]) <= .15:
        groups[0] = np.concatenate((groups.pop(), groups[0]))
    for cluster in groups:
        if len(cluster) < 4:
            continue
        axis = rays[cluster].mean(axis=0)
        size = np.linalg.norm(axis)
        if size < 1.e-8:
            continue
        axis /= size
        center = origin + (float(min(r[cluster])) + POST_RADIUS)*axis
        error = abs(np.linalg.norm(hits[cluster]-center, axis=1) - POST_RADIUS)
        disk = [*center.tolist(), POST_RADIUS + UNCERTAINTY]
        # Two independent alternatives start at the robot. Joining them
        # would invent an unapproved segment between their far endpoints.
        if max(error) < .07 and any(p and not clear(p, [disk]) for p in (path, retreat)):
            yield dict(disk=disk, beams=cluster.tolist(), error_m=float(max(error)))


def detect(campus, pose, scan, path):
    """First occupied cluster for single-obstacle callers. Absence never proves clearance."""
    return next(_returns(campus, path, *_rays(pose, scan)), None)


def _visible_empty(disk, origin, rays, ranges):
    """Every intersecting beam must see beyond the far edge of the whole disk."""
    delta = disk[:2] - origin
    distance, radius = np.linalg.norm(delta), disk[2]
    if distance <= radius or distance + radius >= RANGE_M:
        return False
    along = rays @ delta
    half_chord_sq = radius**2 - (distance**2 - along**2)
    mask = (along > 0) & (half_chord_sq >= 0)
    return np.count_nonzero(mask) >= 4 and np.all(ranges[mask] > along[mask] + np.sqrt(half_chord_sq[mask]))


class ScanClosures:
    """Track independent clearance intervals, never motion authority.

    The patrol owns the persisted disks. Only consecutive, localized beams
    crossing a disk can retract it. An unobserved disk stays closed.
    """
    def __init__(self, campus):
        self.campus = campus
        self.last_ns = None
        self.clear_since = {}

    def observe(self, t, estimator, scan, path, disks, *, retreat=None):
        if scan is None:
            return None  # 50 Hz control, 10 Hz scans. Detect missing scans by age.
        now = round(t * 1e9)
        pos = estimator.localizer
        if (estimator.last_scan != t or pos.mode != "TRACKING" or pos.last_ns != now
                or (self.last_ns is not None and now <= self.last_ns)):
            self.clear_since.clear()
            return None
        if self.last_ns is not None and now - self.last_ns >= SCAN_TTL_NS:
            self.clear_since.clear()
        self.last_ns = now
        if not path and not retreat and not disks:
            self.clear_since.clear()
            return None
        rays = _rays(pos.pose, scan)
        known = set(map(tuple, disks))
        pending, cleared, added = {}, [], []
        for disk in sorted(known):
            if _visible_empty(disk, *rays):
                since = self.clear_since.get(disk, now)
                if now - since >= CLEAR_NS:
                    cleared.append(list(disk))
                    known.remove(disk)
                else:
                    pending[disk] = since
        self.clear_since = pending
        if path or retreat:
            for hit in _returns(self.campus, path, *rays, retreat=retreat):
                disk = hit["disk"]
                # Two centre estimates of the same post can differ by twice
                # the fit uncertainty. Do not churn approvals on scan noise.
                if any(math.dist(disk[:2], old[:2]) <= 2*UNCERTAINTY for old in known):
                    continue
                known.add(tuple(disk))
                added.append(hit)
        if added or cleared:
            return dict(added=added, cleared=cleared, disks=sorted(map(list, known)))
        return None


def detour(campus, original, remaining, obstacles):
    """Try a shallow two-edge deviation inside the approved swept corridor.

    Replacing a bend here is permitted only after approval of the changed
    leg. No waypoints on subsequent legs may be removed or reordered.
    """
    if clear(remaining, obstacles):
        return bypass(campus, original, remaining, obstacles)
    a, b = remaining[0], remaining[-1]
    size = math.dist(a, b)
    if size > 0:
        u, v = (b[0]-a[0])/size, (b[1]-a[1])/size
        for x, y, radius in obstacles:
            along, lateral = (x-a[0])*u + (y-a[1])*v, (y-a[1])*u - (x-a[0])*v
            if not 0 < along < size:
                continue
            for sign in (-1, 1):
                shift = lateral + sign*(BODY_RADIUS + radius + PLANNING_MARGIN + .18)
                mid = [a[0]+along*u-shift*v, a[1]+along*v+shift*u]
                path = [a, mid, b]
                if clear(path, obstacles, PLANNING_MARGIN) and valid_path(campus, path, original, obstacles):
                    return path
    return bypass(campus, original, remaining, obstacles)

# SPDX-License-Identifier: Apache-2.0
"""SIM-only scan evidence for a newly occupied part of an approved corridor."""
import math

import numpy as np

from .corridor import PLANNING_MARGIN, bypass, clear, valid_path
from .localization import ANGLES, MOUNT_X, RANGE_M
from .route import BODY_RADIUS


def detect(campus, pose, scan, path):
    """Locate a cluster of uncharted returns; never declare free space.

    The M36 test post has a known 22 cm radius. Estimate its centre behind
    the closest beam, and retain 9 cm for beam quantization and pose error.
    The independent near-body veto still processes the complete raw scan.
    """
    r = np.asarray(scan)
    if (r.shape != ANGLES.shape or r.dtype.kind != "f" or not np.all((r > 0) & (r <= RANGE_M))
            or len(pose) != 3 or not all(math.isfinite(v) for v in pose)):
        raise ValueError("SCAN_INVALID")
    x, y, yaw = pose
    origin = np.array([x+MOUNT_X*math.cos(yaw), y+MOUNT_X*math.sin(yaw)])
    headings = ANGLES + yaw
    rays = np.column_stack((np.cos(headings), np.sin(headings)))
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
        return None
    cuts = np.flatnonzero((np.diff(indices) != 1) | (np.abs(np.diff(r[indices])) > .15)) + 1
    for cluster in np.split(indices, cuts):
        if len(cluster) < 4:
            continue
        axis = rays[cluster].mean(axis=0)
        axis /= np.linalg.norm(axis)
        center = origin + (float(min(r[cluster])) + .22)*axis
        error = abs(np.linalg.norm(hits[cluster]-center, axis=1) - .22)
        disk = [*center.tolist(), .31]
        if max(error) < .07 and not clear(path, [disk]):
            return dict(disk=disk, beams=cluster.tolist(), error_m=float(max(error)))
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

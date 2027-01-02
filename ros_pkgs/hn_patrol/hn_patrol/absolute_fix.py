# SPDX-License-Identifier: Apache-2.0
"""Independent SIM landmark registration with a static-wall scan veto. No motion grant."""
import math

import numpy as np

from .localization import ANGLES, MOUNT_X, RANGE_M, ScanLocalizer
from .obstacle import CorridorGuard

# The simulated landmark sensor reports body-frame x/y to within 1 mm per axis.
# Require a non-collinear layout and reject outliers instead of selecting a subset.
MIN_SPREAD_M = .25
MAX_RESIDUAL_M = .005
RAY_PAD_M = .006
SCAN_NOISE_M = .025
RAYS = np.arange(.01, RANGE_M, .015)[:, None]


def _check(valid, reason):
    if not valid:
        raise ValueError(reason)


def _number(value):
    return type(value) in (float, int) and -2**33 < value < 2**33


def _landmarks(campus, anchors, observations):
    _check(isinstance(anchors, dict) and isinstance(observations, (list, tuple))
           and 3 <= len(observations) <= len(anchors), "ANCHOR_COUNT")
    positions = set()
    for name, xy in anchors.items():
        _check(type(name) is str and name and name == name.strip() and name.isprintable()
               and isinstance(xy, (list, tuple)) and len(xy) == 2 and all(map(_number, xy))
               and tuple(xy) not in positions, "ANCHOR_MAP")
        campus.world_to_pixel(xy)
        positions.add(tuple(xy))

    pairs = {}
    for row in observations:
        _check(isinstance(row, (list, tuple)) and len(row) == 3 and type(row[0]) is str
               and row[0] in anchors and row[0] not in pairs and all(map(_number, row[1:]))
               and 0 < math.hypot(*row[1:]) <= RANGE_M, "ANCHOR_OBSERVATION")
        pairs[row[0]] = row[1:]
    world = np.array([anchors[name] for name in pairs], dtype=float)
    body = np.array(list(pairs.values()), dtype=float)
    w = world - world.mean(axis=0)
    b = body - body.mean(axis=0)
    _check(np.linalg.eigvalsh(w.T @ w / len(w))[0] >= MIN_SPREAD_M**2, "ANCHOR_GEOMETRY")
    # Least-squares rigid transform in SE(2). A reflection is never a valid heading.
    yaw = math.atan2(b[:, 0] @ w[:, 1] - b[:, 1] @ w[:, 0], np.sum(b*w))
    c, s = math.cos(yaw), math.sin(yaw)
    origins = world - body @ np.array([[c, s], [-s, c]])
    xy = origins.mean(axis=0)
    _check(np.linalg.norm(origins-xy, axis=1).max() <= MAX_RESIDUAL_M, "ANCHOR_RESIDUAL")
    _check(campus.free(*xy.tolist()), "ANCHOR_POSITION")
    return [*xy.tolist(), yaw]


def _walls(local, scan):
    # The physical reflector is occupancy alone. Keepout and terrain affect
    # free(), but must not manufacture evidence for a pose.
    x, y, yaw = local.pose
    u = x + MOUNT_X*math.cos(yaw) + RAYS*np.cos(yaw+ANGLES) - local.origin[0]
    v = y + MOUNT_X*math.sin(yaw) + RAYS*np.sin(yaw+ANGLES) - local.origin[1]
    h, w = local.occupied.shape
    possible = np.zeros(u.shape, dtype=bool)
    certain = np.ones(u.shape, dtype=bool)
    for dx in (-RAY_PAD_M, RAY_PAD_M):
        i = np.floor((u+dx)/local.cell).astype(int)
        for dy in (-RAY_PAD_M, RAY_PAD_M):
            j = np.floor((v+dy)/local.cell).astype(int)
            valid = (i >= 0) & (i < w) & (j >= 0) & (j < h)
            hit = valid & local.occupied[j.clip(0, h-1), i.clip(0, w-1)]
            possible |= hit
            certain &= hit

    # Every measured return must be explainable at that distance, and even
    # a no-return ray must not pass through a nearer, unambiguous wall.
    measured = scan < RANGE_M
    band = np.abs(RAYS-scan) <= SCAN_NOISE_M
    _check(np.all(~measured | (possible & band).any(axis=0))
           and not (certain & (~measured | (RAYS < scan-SCAN_NOISE_M))).any(), "SCAN_MAP_CONFLICT")
    _check(np.count_nonzero(measured & (certain & band).any(axis=0)) >= 8, "SCAN_INSUFFICIENT")


def solve(campus, anchors, observations, ranges, stamp):
    """Produce a detached, time-aligned candidate. The caller owns loss and stop state."""
    _check(_number(stamp) and stamp > 0, "FIX_STAMP")
    pose = _landmarks(campus, anchors, observations)
    guard = CorridorGuard(ANGLES, mount_x=MOUNT_X, bidirectional=True)
    _check(guard.observe(stamp, ranges), "SCAN_INVALID")
    _check(guard.status(stamp)["ready"], "OBSTACLE_BLOCKED")
    local = ScanLocalizer(campus, pose)
    scan = np.asarray(ranges, dtype=float)
    _walls(local, scan)
    # This stationary sample belongs to the current SIM epoch. Integrating
    # from t=0 would either invent displacement or immediately lose the fix.
    local.time = stamp
    local.correct(stamp, scan)
    _check(local.mode == "TRACKING" and local.matches >= 8 and campus.free(*local.pose[:2].tolist()),
           "REGISTRATION_FAILED")
    return local

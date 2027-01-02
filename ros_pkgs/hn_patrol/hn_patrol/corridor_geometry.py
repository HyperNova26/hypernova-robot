# SPDX-License-Identifier: Apache-2.0
"""Swept paths and re-entry geometry for the SIM planner and scan processor."""
import math

from .route import BODY_RADIUS, CORRIDOR


DRIFT_M = .04
DRIFT_RAD = .07
PLANNING_MARGIN = .10


def distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    u = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / (dx*dx+dy*dy) if dx or dy else 0.
    t = min(1., max(0., u))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)


def clear(path, obstacles, margin=0.):
    """Continuous swept disk, including the endpoint when already at the destination."""
    return bool(path) and all(distance(center, a, b) > BODY_RADIUS + center[2] + margin
                              for a, b in zip(path, path[1:] or path) for center in obstacles)


def covered(a, b, original, depth=0):
    """The capsule around one edge is convex. Subdivide chords spanning corners.

    At the subdivision limit reject uncertain chords, even if both endpoints
    are safe. Sampling just the vertices could authorize a corner shortcut.
    """
    for x, y in zip(original, original[1:] or original):
        if distance(a, x, y) <= CORRIDOR and distance(b, x, y) <= CORRIDOR:
            return True
    if depth >= 10 or a == b:
        return False
    mid = [(x+y)*.5 for x, y in zip(a, b)]
    return covered(a, mid, original, depth+1) and covered(mid, b, original, depth+1)


def valid_path(campus, path, original, obstacles):
    return (clear(path, obstacles) and all(campus.free(*p) for p in path)
            and all(covered(a, b, original) and campus._clear(a, b)
                    for a, b in zip(path, path[1:] or path)))


def bypass(campus, original, remaining, obstacles):
    """Search bounded left/right offsets only on obstructed edges. No free-space fallback."""
    route = [remaining[0]]
    for a, b in zip(remaining, remaining[1:]):
        if clear([a, b], obstacles):
            route.append(b)
            continue
        size = math.dist(a, b)
        if not (size > 0 and clear([a], obstacles) and clear([b], obstacles)):
            raise ValueError("INTERVENTION")
        ux, uy = (b[0]-a[0])/size, (b[1]-a[1])/size
        hits = [(x-a[0])*ux + (y-a[1])*uy for x, y, r in obstacles
                if distance((x, y), a, b) <= BODY_RADIUS+r]
        # Keep a straight portion beside the obstruction so smoothing by a
        # tracking controller does not need to pass through a single apex.
        lo = max(.1*size, min(hits)-.5)
        hi = min(.9*size, max(hits)+.5)
        if lo > hi:
            raise ValueError("INTERVENTION")
        for offset in (.36, -.36, .43, -.43, .28, -.28, .47, -.47, .20, -.20):
            middle = [[a[0]+t*ux-offset*uy, a[1]+t*uy+offset*ux] for t in (lo, hi)]
            candidate = [a, *middle, b]
            if (clear(candidate, obstacles, PLANNING_MARGIN)
                    and valid_path(campus, candidate, original, obstacles)):
                route.extend(candidate[1:])
                break
        else:
            raise ValueError("INTERVENTION")
    if not valid_path(campus, route, original, obstacles):
        raise ValueError("INTERVENTION")
    return route


def near(pose, obs):
    return (math.dist(pose[:2], obs.xy) <= DRIFT_M
            and abs(math.remainder(pose[2]-obs.yaw, math.tau)) <= DRIFT_RAD)


def strip_aligned(campus, proposal, pose):
    """Fixed SIM strips permit only short, nearly aligned re-entry.

    Nav2 following a short strip backwards cannot correct arbitrary lateral
    error or heading before it encounters the opposite endpoint.
    """
    a, b = proposal["original"][0], proposal["original"][-1]
    if b[0] < a[0]:  # keep a forward body heading when backing home
        a, b = b, a
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    if abs(math.remainder(pose[2] - yaw, math.tau)) > .16:
        return False
    try:
        campus.rejoin(pose[:2], dict(path=[a, b], map_version=proposal["map_version"]), corridor=.08)
    except ValueError:
        return False
    return campus._clear(pose[:2], proposal["original"][-1])


def drawn_aligned(campus, proposal, pose):
    path = proposal["path"]
    if not valid_path(campus, [pose[:2], *path], proposal["original"], proposal["obstacles"]):
        return False
    target = next((p for p in path if math.dist(p, pose[:2]) > .20), None)
    if target is None:
        return False
    heading = math.atan2(target[1]-pose[1], target[0]-pose[0])
    return abs(math.remainder(heading-pose[2], math.pi)) <= .30

# SPDX-License-Identifier: Apache-2.0
"""Two short SIM-only inspection strips in the v3 station frame."""

import math

OFFSETS = ((1., .10), (1.10, -.05))


def route(campus, index=0):
    x, y = campus.station
    dx, dy = OFFSETS[index]
    return [dict(name=f"W{index+1}", x=x+dx, y=y+dy, required=True, inspect=True)]


def strip_path(campus, goal):
    """Ignore only short connectors on rejoining one approved straight edge."""
    path = goal["path"]
    if len(path) <= 2:
        return goal
    # An interrupted patrol projects twice, once at the charge decision,
    # then again after braking. Feeding either tiny transverse segment to
    # RPP as a reversing cusp can flip vx under the same grant.
    p, anchor, end = path[0], path[-2], path[-1]
    station = tuple(campus.station)
    targets = [(station[0]+dx, station[1]+dy) for dx, dy in OFFSETS]

    def on_strip(target):
        return (tuple(end) in (station, target) and
                abs(math.dist(station, anchor) + math.dist(anchor, target) - math.dist(station, target)) < 1.e-8)

    returning = goal["kind"] in ("CHARGE", "RETURN") and tuple(end) == station
    if (len(path) > (4 if returning else 3) or not any(map(on_strip, targets))
            or sum(math.dist(a, b) for a, b in zip(path[:-2], path[1:-1])) > .2
            or not campus._clear(p, end)):
        raise ValueError("invalid inspection strip rejoin")
    # Project the stopped pose onto the final approved edge, never extend it.
    # Keep the mandatory end point even when the projection coincides with it.
    checked = campus.rejoin(p, dict(path=[anchor, end], map_version=goal["map_version"]))
    return dict(goal, path=checked[-2:])


def closed_approach(campus):
    """Temporary exclusion for robot centres at the station entrance (SIM only)."""
    x, y = campus.station
    u, v = campus.world_to_pixel((x+.15, y))
    allowed = campus._safe.copy()
    # A 1.3 m barrier spans the 0.5 m approved corridor on both sides.
    allowed[v-6:v+7, u] = False
    return allowed, (u, v)

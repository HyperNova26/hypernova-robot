# SPDX-License-Identifier: Apache-2.0
"""Offline SIM measurements for the first in-place turn on the way home."""
import math

import numpy as np

from gait_audit import POLICY_HZ


LOOKAHEAD_M = .65  # Fixed RPP lookahead in nav2_sim.py.


def _carrot(path, origin):
    """First outward circle crossing along the recorded polyline, or its end."""
    points = np.asarray(path, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or not len(points)
            or not np.isfinite(points).all()):
        raise ValueError("invalid HOME path")
    outside = np.flatnonzero(np.linalg.norm(points-origin, axis=1) >= LOOKAHEAD_M)
    if not len(outside):
        return points[-1]
    i = int(outside[0])
    if not i:
        return points[0]
    delta = points[i-1] - origin
    direction = points[i] - points[i-1]
    direction /= np.linalg.norm(direction)
    along = float(delta @ direction)
    distance = math.sqrt(max(0., along**2 + LOOKAHEAD_M**2 - float(delta @ delta))) - along
    return points[i-1] + direction*distance


def _window(result, cmd):
    """Phases are stamped after integration, so the HELD tick is still included."""
    previous, nav = -1, None
    for phase in result["phases"]:
        k = phase["step"]
        if type(k) is not int or not previous < k < len(cmd):
            raise ValueError("invalid phase step")
        previous = k
        if phase["phase"] == "NAV" and phase["goal"] == "HOME":
            if nav is None:
                nav = k
        elif nav is not None:
            return nav, k, phase["phase"]
    return nav, len(cmd)-1, "INCOMPLETE"


def describe(result, trace, mission):
    """Describe the initial HOME spin, including idle gaps before the first translation.

    A missing HOME attempt, idle-only leg or departure straight into translation
    has no initial in-place turn. The geometry is an estimate using the pose
    immediately before motion. Nav2's internal TF and pruned path are not logged.
    Start is the first applied yaw input, even if the stand blend is still 1.
    Durations use simulation ticks, not host time. Contact counts are active
    foot/world constraints per observation, not identities of individual feet.
    """
    cmd = trace["command"]
    if cmd.shape != (result["step_count"], 3) or not np.isfinite(cmd).all():
        raise ValueError("invalid motion commands")
    nav, last, outcome = _window(result, cmd)
    if nav is None:
        return None
    moving = np.flatnonzero(cmd[nav+1:last+1].any(axis=1))
    if not len(moving):
        return None
    start = nav + 1 + int(moving[0])
    if cmd[start, :2].any():
        return None
    translation = np.flatnonzero(cmd[start:last+1, :2].any(axis=1))
    handoff = start + int(translation[0]) if len(translation) else None
    end = last if handoff is None else handoff-1
    forward = handoff is not None and bool(cmd[handoff, 0] > 0)
    if handoff is not None:
        outcome = "FORWARD" if forward else "TRANSLATION"

    # A sample at k is the pose AFTER command k. Keep the start-1 baseline.
    n = end-start+1
    xy = trace["xyz"][start-1:end+1, :2]
    q = trace["quat"][start-1:end+1]
    if (xy.shape != (n+1, 2) or not np.isfinite(xy).all() or q.shape != (n+1, 4)
            or not np.allclose(np.linalg.norm(q, axis=1), 1., rtol=0., atol=1e-6)):
        raise ValueError("invalid turn poses")
    w, x, y, z = q.T
    yaw = np.unwrap(np.arctan2(2*(w*z + x*y), 1-2*(y*y + z*z)))
    drift = np.linalg.norm(xy-xy[0], axis=1)
    goal = next((e["detail"]["goal"] for e in mission["events"]
                 if e["kind"] == "GOAL" and e["detail"]["goal"]["name"] == "HOME"), None)
    if goal is None:
        raise ValueError("missing HOME goal event")
    carrot = _carrot(goal["path"], xy[0])
    dx, dy = carrot-xy[0]
    if math.hypot(dx, dy) < 1e-9:
        raise ValueError("undefined HOME bearing")
    bearing = math.atan2(dy, dx)
    error = math.remainder(bearing - float(yaw[0]), 2*math.pi)
    rates = cmd[start:end+1, 2]
    request = trace["turn_request"] if "turn_request" in trace else cmd
    if request.shape != cmd.shape or not np.isfinite(request[start, 2]):
        raise ValueError("invalid turn request")
    contacts = np.diff(trace["foot_contacts"][start-1:end+1].astype(float))
    if contacts.shape != (n,) or not np.isfinite(contacts).all() or (contacts < 0).any():
        raise ValueError("invalid cumulative foot contacts")
    first = min(n, POLICY_HZ//2)
    return dict(nav_step=nav, start_step=start, end_step=end, translation_step=handoff,
                outcome=outcome, forward_handoff=forward, duration_s=n/POLICY_HZ,
                stationary_ticks=int(np.count_nonzero(rates == 0)),
                opposite_ticks=int(np.count_nonzero(np.sign(rates) == -np.sign(rates[0]))),
                direction="CCW" if rates[0] > 0 else "CW", command_rad_s=float(rates[0]),
                requested_rad_s=float(request[start, 2]),
                initial_xy=xy[0].tolist(), initial_yaw_rad=float(yaw[0]),
                lookahead_m=LOOKAHEAD_M, lookahead_xy=carrot.tolist(), estimated_bearing_rad=bearing,
                estimated_bearing_error_rad=error, distance_to_pi_rad=math.pi-abs(error),
                yaw_change_rad=float(yaw[-1]-yaw[0]), max_drift_m=float(drift.max()),
                net_drift_m=float(drift[-1]), mean_foot_contacts=float(contacts.mean()),
                first_half_s=dict(duration_s=first/POLICY_HZ, yaw_change_rad=float(yaw[first]-yaw[0]),
                                  mean_foot_contacts=float(contacts[:first].mean())))

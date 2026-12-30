# SPDX-License-Identifier: Apache-2.0
"""Offline geometry of one M10/M11 station-to-station SIM attempt.

The 50 Hz integrated trunk poses are the measurement. M1 estimates and the
lower-rate mission log are separate distance references. This checks sampled
positions, not the grid sweep, physics substeps, control leases or policy safety.
"""
import hashlib
import json
import math

import numpy as np


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _numeric(values, shape):
    a = np.asarray(values)
    _require(a.shape == shape and a.dtype.kind in "fiu" and np.isfinite(a).all(), "invalid trace or geometry")
    return a.astype(float, copy=False)


def _approved(result, mission):
    run, legs = mission["run"], mission["segments"]
    _require(run == result["mission"] and run["attempt"] == 1, "inconsistent or repeated run")
    station = result["station"]
    _numeric(station, (2,))
    version = run["provenance"]["map_version"]
    # Queue._save plans [station, station] as the access leg for this fixture.
    token_input = [run["route_id"], mission["revision"], version, legs, [station, station]]
    encoded = json.dumps(token_input, allow_nan=False, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    selected = [e for e in mission["events"] if e["kind"] == "SELECTED"]
    _require(len(selected) == 1 and selected[0]["run_id"] == run["id"] and
             selected[0]["detail"]["token"] == hashlib.sha256(encoded.encode()).hexdigest(), "route token mismatch")
    _require([s["name"] for s in legs] == ["W1", "W2", "HOME"], "expected W1, W2, HOME")
    if result.get("case") == "library":
        _require(all(leg["radius"] == .2 for leg in legs)
                 and [leg["inspect"] for leg in legs] == [True, True, False], "wrong library visit criteria")
        _require(list(station) == [-48.46, 119.61] and
                 [[leg["x"], leg["y"]] for leg in legs[:2]] == [[-42.46, 119.61], [21.9, 184.4]],
                 "expected the v3 library itinerary")
    start = station
    for s in legs:
        path = s["path"]
        _numeric(path, (len(path), 2))
        _require(len(path) >= 2 and path[0] == start and path[-1] == [s["x"], s["y"]] and
                 s["map_version"] == version and s["yaw"] is None and s["required"] and
                 s["corridor"] == .5 and 0 < s["radius"] <= .5, "invalid approved leg")
        start = path[-1]
    _require(start == station, "HOME is not the station")
    return legs


def _project(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    dot = (p[0] - a[0]) * dx + (p[1] - a[1]) * dy
    t = max(0., min(1., dot / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy), t


def _deviations(path, points):
    """Shortest Euclidean distance to this leg, independently of traversal order."""
    best = np.full(len(points), np.inf)
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        x, y = points[:, 0] - a[0], points[:, 1] - a[1]
        t = np.clip((x * dx + y * dy) / (dx * dx + dy * dy), 0., 1.)
        np.minimum(best, np.hypot(x - t * dx, y - t * dy), out=best)
    return best


def _track(path, xy, start, end, limit):
    """Only the adjacent outgoing edge can displace the incoming edge.

    A self-crossing, a close return lane or a held vehicle drifting onto some
    later part of the itinerary must not jump the cursor across unvisited turns.
    """
    sizes = [math.dist(a, b) for a, b in zip(path, path[1:])]
    _require(all(0 < d * d < math.inf for d in sizes), "invalid edge length")
    edge, prefix, peak, progress = 0, 0., -1., -1.
    furthest = None
    for step in range(start, end + 1):
        p = xy[step]
        corner = path[edge + 1]
        deviation, t = _project(p, path[edge], corner)
        if edge + 1 < len(sizes) and math.dist(p, corner) <= limit:
            other, u = _project(p, corner, path[edge + 2])
            if other < deviation - 1e-9 or math.dist(p, corner) < .035:
                deviation, t = other, u
                prefix += sizes[edge]
                edge += 1
        peak = max(peak, deviation)
        along = prefix + t * sizes[edge]
        if deviation <= limit and along > progress:
            progress = along
            furthest = dict(step=step, xy=p, edge=edge + 1, progress_m=progress)
    return dict(max_ordered_deviation_m=peak, order_ok=peak <= limit, progress_m=max(0., progress),
                furthest_edge=furthest["edge"] if furthest else None, furthest=furthest)


def _distance(xy):
    delta = np.diff(xy, axis=0)
    return float(np.hypot(delta[:, 0], delta[:, 1]).sum())


def audit_route(result, trace, mission):
    """Accept result.json, trace.npz (or its array dict), mission.json, in that order.

    A partial mission returns measurements with geometry_ok=False. Inconsistent
    evidence raises ValueError. Steps are zero-based, edges are one-based.
    """
    try:
        return _audit(result, trace, mission)
    except (KeyError, IndexError, TypeError, OverflowError) as exc:
        raise ValueError(f"incomplete M10/M11 evidence: {exc}") from exc


def _audit(result, trace, mission):
    segments = _approved(result, mission)
    n = result["step_count"]
    _require(type(n) is int and n > 0, "empty trace")
    times = _numeric(trace["t"], (n,))
    _require(np.allclose(np.diff(times), .02, rtol=0, atol=1e-8), "missing or unordered 50 Hz sample")
    actual = _numeric(trace["xyz"], (n, 3))[:, :2]
    estimate = _numeric(trace["nav_observed_xy"], (n, 2))
    recorded = mission.get("trajectory", [])
    logged_m = _distance(_numeric(recorded, (len(recorded), 2))) if recorded else None
    if logged_m is not None:
        _require(math.isclose(logged_m, mission["distance_m"], abs_tol=1e-8), "mission distance mismatch")
    stopped, quiet = np.asarray(trace["stopped"]), np.asarray(trace["joint_dwell"])
    _require(all(a.shape == (n,) and a.dtype.kind == "b" for a in (stopped, quiet)), "invalid stop evidence")
    xy = actual.tolist()
    phases = result["phases"]
    _require(phases and phases[0]["step"] == 0, "missing initial phase")
    previous, starts = -1, []
    for i, phase in enumerate(phases):
        k = phase["step"]
        _require(type(k) is int and previous < k < n and math.dist(phase["xy"], xy[k]) <= 1e-6
                 and phase["body_and_joints_still"] == quiet[k], "phase and trace disagree")
        previous = k
        if phase["phase"] == "NAV":
            starts.append(i)
    visits = mission["visits"]
    goals = [e["detail"]["goal"] for e in mission["events"] if e["kind"] == "GOAL"]
    _require(len(visits) <= len(starts) == len(goals), "goal or visit count mismatch")
    records, furthest, prefix = [], None, 0.
    for i, s in enumerate(segments):
        path = s["path"]
        planned = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        leg = dict(name=s["name"], planned_m=planned, radius_m=s["radius"], started=False,
                   trajectory_m=0., nav_trajectory_m=0., progress_m=0., furthest_edge=None,
                   max_deviation_m=None, arrival_error_m=None, arrival_ok=False)
        records.append(leg)
        if i >= len(starts) or goals[i]["kind"] != "PATROL":
            continue  # E.g. an interrupted patrol returning to the charger.
        _require(i <= len(visits), "navigation skipped a mandatory visit")
        begin, goal = phases[starts[i]], goals[i]
        _require(goal["name"] == begin["goal"] == s["name"] and goal["run_id"] == mission["run"]["id"]
                 and goal["attempt"] == 1 and [goal["x"], goal["y"]] == path[-1], "wrong goal order or ID")
        following = phases[starts[i]+1:starts[i+1] if i+1 < len(starts) else len(phases)]
        start = begin["step"]
        end = phases[starts[i+1]]["step"] - 1 if i+1 < len(starts) else n - 1
        leg.update(_track(path, xy, start, end, s["corridor"]))
        offsets = _deviations(path, actual[start:end+1])
        peak = int(offsets.argmax())
        distances = np.linalg.norm(actual[start:end+1] - path[-1], axis=1)
        nearest = int(distances.argmin())
        leg.update(started=True, start_step=start, end_step=end,
                   closest_m=float(distances[nearest]), closest_step=start + nearest,
                   max_deviation_m=float(offsets[peak]), max_deviation_step=start + peak,
                   max_deviation_xy=xy[start + peak], within_corridor=bool(offsets[peak] <= s["corridor"]),
                   trajectory_m=_distance(actual[start:end+1]), nav_trajectory_m=_distance(estimate[start:end+1]))
        if leg["furthest"]:
            furthest = dict(leg["furthest"], name=s["name"], route_progress_m=prefix + leg["progress_m"])
        prefix += planned
        if i < len(visits):
            v = visits[i]
            _require(v["idx"] == i and v["name"] == s["name"] and v["goal_id"] == goal["id"] and
                     v["run_id"] == goal["run_id"] and v["attempt"] == goal["attempt"], "wrong visit identity")
            # Nav2 success starts VERIFY. The visit is committed only when
            # INSPECT finishes (or HOME enters IDLE), after measured settling.
            expected = ["VERIFY", "INSPECT", "PREPARE"] if s["inspect"] else ["VERIFY", "IDLE"]
            _require([p["phase"] for p in following[:len(expected)]] == expected and
                     all(p["goal"] == s["name"] for p in following[:len(expected)-1]), "missing visit phases")
            k = following[len(expected)-1]["step"]
            error = math.dist(xy[k], path[-1])
            valid = (v["result"] == ("NORMAL" if s["inspect"] else "ARRIVED") and
                     all(stopped[p["step"]] and quiet[p["step"]] for p in following[1:len(expected)]) and
                     error <= s["radius"] and
                     leg["furthest_edge"] == len(path)-1 and leg["progress_m"] >= planned - s["radius"])
            leg.update(arrival_step=k, arrival_xy=xy[k], arrival_error_m=error, arrival_ok=bool(valid))

    deviations = [leg["max_deviation_m"] for leg in records if leg["started"]]
    within = bool(deviations) and all(leg["within_corridor"] for leg in records if leg["started"])
    ordered = bool(deviations) and all(leg["order_ok"] for leg in records if leg["started"])
    completed = (mission["run"]["status"] == "SUCCEEDED" and not mission["missed"]
                 and len(visits) == len(starts) == len(segments))
    arrivals = all(leg["arrival_ok"] for leg in records)
    return dict(completed=completed, within_corridor=within, order_ok=ordered, arrivals_ok=arrivals,
                geometry_ok=completed and within and ordered and arrivals, hardware_approved=False,
                planned_m=sum(leg["planned_m"] for leg in records), trajectory_m=_distance(actual),
                nav_trajectory_m=_distance(estimate), mission_trajectory_m=logged_m,
                max_deviation_m=max(deviations, default=None),
                peak_nav_delta_m=float(np.linalg.norm(actual - estimate, axis=1).max()),
                furthest=furthest, legs=records)

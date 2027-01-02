# SPDX-License-Identifier: Apache-2.0
"""Reconcile the live M33 planar Nav2 detour with its immutable route and measured trace."""
from copy import deepcopy
from itertools import groupby, pairwise
import math

from campus_runtime import HASHES, SOURCE
from hn_patrol.corridor import WAIT_S, bypass, clear, distance, token, valid_path
from hn_patrol.engine import length
from hn_patrol.queue import route_token
from hn_patrol.route import BODY_RADIUS, CORRIDOR
from sim_scenarios.pilot_corridor import home, intrusion, points


def check(ok, reason):
    if not ok:
        raise ValueError("M33 corridor: " + reason)


def _label(e):
    return "nav."+e["detail"]["event"] if e["kind"] == "NAV2" else e["kind"]


def _timeline(events, run_id):
    # This case requires a terminal cancellation, not just an accepted request.
    expected = """SELECTED GOAL nav.acquire nav.FollowPath nav.succeeded VERIFY INSPECT NORMAL
        GOAL nav.acquire nav.FollowPath EXCLUSIONS REVOKE WAIT_CLEAR nav.revoke nav.canceled
        HELD PATH_PROPOSED HELD PATH_APPROVED REACTIVATED REQUEST
        GOAL nav.acquire nav.FollowPath nav.succeeded VERIFY INSPECT NORMAL
        GOAL nav.acquire nav.FollowPath nav.succeeded VERIFY ARRIVED FINISHED""".split()
    check([_label(e) for e in events] == expected
          and all(e["run_id"] == run_id for e in events)
          and all(a["id"] < b["id"] and a["at"] <= b["at"] for a, b in pairwise(events)), "event order")
    labels = {_label(e): e for e in events}
    check([e["detail"] for e in events if e["kind"] == "HELD"] == [
        dict(next_index=1, reason="OBSTACLE"), dict(next_index=1, reason="DETOUR_REVIEW")], "missing review hold")
    check(labels["REACTIVATED"]["detail"] == dict(attempt=2, early=False)
          and labels["REQUEST"]["detail"]["action"] == "resume"
          and labels["REQUEST"]["detail"]["result"] == {"ok": True}, "unconfirmed resume")
    wait_s = labels["PATH_PROPOSED"]["at"] - labels["EXCLUSIONS"]["at"]
    check(wait_s >= WAIT_S, "premature diversion")
    goals = [e["detail"]["goal"] for e in events if e["kind"] == "GOAL"]
    check(len({g["id"] for g in goals}) == 4 and all(g["id"] for g in goals), "reused goal")
    generation = 0
    for event in events:
        if event["kind"] == "GOAL":
            generation += 1
        if event["kind"] == "NAV2":
            nav, g = event["detail"], goals[generation-1]
            check(nav["generation"] == generation and nav["identity"] == [g["id"], run_id, g["attempt"]]
                  and nav["name"] == g["name"], "wrong control generation")
    check(labels["REVOKE"]["detail"] == dict(goal_id=goals[1]["id"], reason="OBSTACLE"), "wrong goal canceled")
    return labels, goals, wait_s


def verify_path(trial, campus):
    try:
        return _verify_path(trial, campus)
    except (IndexError, KeyError, TypeError, AttributeError, OverflowError) as exc:
        raise ValueError("M33 corridor: incomplete recording") from exc


def _verify_path(trial, campus):
    r, last = trial["report"], trial["last"]
    run, review = r["run"], trial["approved"]
    proof, run_id = run["provenance"], run["id"]
    grid = proof["campus"]
    check(trial["passed"] is True and trial["case"] == "corridor" and trial["mode"] == proof["mode"] == "SIM"
          and proof["robot"] == "HYPER-v1" and proof["control"] == "M33-Corridor-Campus-v3"
          and proof["firmware"] is proof["joint_feedback"] is None and trial["station"] == campus.station
          and grid["ready"] and not grid["latched"] and grid["source_commit"] == SOURCE
          and grid["terrain_sha256"] == HASHES["sim_nogo.pgm"] and not campus._synthetic and campus.sim_nogo
          and proof["map_version"] == grid["map_version"] == campus.version, "SIM or map provenance")
    check(run_id and run["attempt"] == 2 and run["status"] == "SUCCEEDED" and not run["reason"]
          and r["route_evidence"] == "SNAPSHOT" and r["revision"] == 1 and not r["charges"]
          and r["missed"] == r["unfinished"] == [], "run outcome")
    labels, goals, wait_s = _timeline(r["events"], run_id)
    legs = campus.route(points(campus), home(campus))
    check(r["segments"] == legs, "original route changed")
    access = campus.plan(campus.station, campus.station)
    approved = route_token(run["route_id"], r["revision"], campus.version, legs, access)
    check(labels["SELECTED"]["detail"] == dict(item_id=run["item_id"], route_id=run["route_id"],
                                               snapshot=True, token=approved), "selected revision")
    check(labels["PATH_PROPOSED"]["detail"]["proposal"] == review
          and labels["PATH_APPROVED"]["detail"] == dict(index=1, kind_of_path="DETOUR", token=review["token"])
          and token({k: v for k, v in review.items() if k != "token"}) == review["token"]
          and review["route_token"] == approved and review["map_version"] == campus.version
          and review["kind"] == "DETOUR" and review["run_id"] == run_id and review["attempt"] == 1
          and review["index"] == 1 and review["name"] == "W2", "unbound approval")
    obstacles = [intrusion(campus)]
    leg, pivot = legs[1], review["pose"][:2]
    check(review["obstacles"] == labels["EXCLUSIONS"]["detail"]["obstacles"] == obstacles
          and review["original"] == leg["path"] and not clear(leg["path"], obstacles)
          and not clear(goals[1]["path"], obstacles), "original route was not obstructed")
    remaining = campus.rejoin(pivot, leg)
    path = bypass(campus, leg["path"], remaining, obstacles)
    check(path != remaining and path == review["path"] and clear(legs[2]["path"], obstacles)
          and clear(access, obstacles) and abs(review["remaining_m"]-length(path)-length(legs[2]["path"])) < 1e-8,
          "unreviewed path or invalid return")
    polls = trial["polls"]
    waits = [p for p in polls if p["phase"] == "WAIT_CLEAR"]
    holds = [p for p in polls if p["phase"] == "HELD"]
    check(waits and holds and waits[-1]["step"] < holds[0]["step"]
          and all(p["run"] == run_id and not any(p["command"]) for p in waits+holds)
          and all(math.dist(p["pose"][:2], pivot) < .04 for p in holds), "missing stationary web review")
    samples = r["samples"]
    trace = [[s["x"], s["y"]] for s in samples]
    check(trace == r["trajectory"] and abs(length(trace)-r["distance_m"]) < 1e-8
          and all(s["run_id"] == run_id and s["control"] in ("AUTO", "NONE") and s["soc"] >= .1
                  and all(math.isfinite(x) for x in (s["x"], s["y"], s["yaw"], s["speed"], *s["command"]))
                  for s in samples)
          and all(b["id"] == a["id"]+1 and 0 < b["at"]-a["at"] < .3 for a, b in pairwise(samples))
          and all(math.dist(a, b) < .15 for a, b in pairwise(trace)), "invalid or incomplete telemetry")
    groups = [(key, list(rows)) for key, rows in groupby(samples, lambda s: s["goal_id"])]
    check([pair[0] for pair in groups] == [g["id"] for g in goals], "missing or reordered telemetry")
    confirmations = [e["detail"] for e in r["events"] if e["kind"] in ("NORMAL", "ARRIVED")]
    for i, (g, idx) in enumerate(zip(goals, (0, 1, 1, 2), strict=True)):
        spec = legs[idx]
        rows = groups[i][1]
        check(g["run_id"] == run_id and g["attempt"] == (1 if i < 2 else 2) and g["kind"] == "PATROL"
              and all(g[k] == spec[k] for k in ("name", "map_version", "x", "y", "radius", "yaw"))
              and all(s["attempt"] == g["attempt"] for s in rows), "changed waypoint or attempt")
        expected = campus.rejoin(g["path"][0], review if i == 2 else spec)
        check(g["path"] == expected and (i != 2 or g["path"][0] == pivot)
              and valid_path(campus, expected, spec["path"], [] if i == 1 else obstacles), "changed FollowPath")
        track = [[s["x"], s["y"]] for s in rows]
        check(valid_path(campus, track, spec["path"], obstacles)
              and valid_path(campus, track, expected, obstacles)
              and math.dist(track[0], expected[0]) < .10, "measured trace left corridor")
        if i == 1:
            stationary = [s for s in rows if s["at"] >= labels["nav.canceled"]["at"]+.2]
            check(stationary and all(not any(s["command"]) and s["speed"] < .02
                                     and math.dist([s["x"], s["y"]], pivot) <= .04 for s in stationary)
                  and rows[-1]["at"] <= labels["PATH_APPROVED"]["at"], "motion during review")
        else:
            visit = r["visits"][idx]
            receipt = confirmations[idx]
            check(visit["run_id"] == run_id and visit["goal_id"] == g["id"] and visit["idx"] == idx
                  and visit["name"] == g["name"] and visit["attempt"] == g["attempt"]
                  and visit["result"] == ("NORMAL" if idx < 2 else "ARRIVED")
                  and all(visit[k] == receipt[k] for k in ("attempt", "goal_id", "name", "evidence"))
                  and math.dist(receipt["xy"], track[-1]) < .02
                  and math.dist(track[-1], spec["path"][-1]) <= spec["radius"], "visit not confirmed")
        if i == 2:
            check(rows[0]["at"] >= labels["PATH_APPROVED"]["at"], "moved before approval")
            max_deviation = max(distance(p, *spec["path"]) for p in track)
            gap = min(distance(obstacles[0], a, b) for a, b in pairwise(track))-BODY_RADIUS-obstacles[0][2]
            check(gap > 0 and 0 < max_deviation <= CORRIDOR, "unsafe sweep")
    nav = last["nav"]
    check(len(r["visits"]) == 3 and last["phase"] == "IDLE" and last["run_id"] is None
          and nav["actions"] == 4 and nav["canceled"] == 1 and nav["stopped"] and not nav["active"]
          and not any(last["command"]) and last["xy"] == trace[-1]
          and labels["FINISHED"]["detail"] == dict(measured_stop=True, status="SUCCEEDED", reason="", xy=last["xy"]),
          "missing measured return")
    return dict(run_id=run_id, simulation_only=True, hardware_approved=False, samples=len(samples), polls=len(polls),
                goals=4, attempts=2, visits=[v["name"] for v in r["visits"]], canceled=1, wait_s=wait_s,
                token=review["token"], min_gap_m=gap, max_deviation_m=max_deviation,
                endpoint_m=math.dist(last["xy"], campus.station), distance_m=r["distance_m"])


def mutation_checks(trial, campus):
    """Negative controls over a verified, actual HTTP recording. Keep the source untouched."""
    verify_path(trial, campus)
    rejected = []
    for case in ("required", "token", "obstacle", "cancel", "generation", "resume", "motion", "trace", "report"):
        record = deepcopy(trial)
        r = record["report"]
        events = {_label(e): e for e in r["events"]}
        if case == "required":
            r["segments"][1]["required"] = False
        elif case == "token":
            events["PATH_APPROVED"]["detail"]["token"] = "old"
        elif case == "obstacle":
            events["EXCLUSIONS"]["detail"]["obstacles"] = []
        elif case == "cancel":
            r["events"].remove(events["nav.canceled"])
        elif case == "generation":
            events["nav.canceled"]["detail"]["generation"] += 1
        elif case == "resume":
            events["REQUEST"]["detail"]["action"] = "arm"
        elif case == "motion":
            next(p for p in record["polls"] if p["phase"] == "HELD")["command"][0] = .2
        elif case == "trace":
            # Keep all redundant fields consistent while shifting the track
            # toward the center of the disk. Endpoints are still unchanged.
            x, y, _ = intrusion(campus)
            for s, xy in zip(r["samples"], r["trajectory"]):
                if s["goal_id"] == r["visits"][1]["goal_id"]:
                    w = max(0., 1.-abs(s["x"]-x))
                    xy[1] = s["y"] = s["y"]*(1.-w) + (y-.5)*w
            r["distance_m"] = length(r["trajectory"])
        else:
            r["visits"][1]["idx"] = 0
        try:
            verify_path(record, campus)
        except ValueError:
            rejected.append(case)
        else:
            raise AssertionError(f"accepted corrupted {case} evidence")
    return rejected

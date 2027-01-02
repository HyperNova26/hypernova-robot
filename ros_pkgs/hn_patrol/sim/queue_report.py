# SPDX-License-Identifier: Apache-2.0
"""M20. Cross-check two persisted SIM runs and the full queue without ROS or a live database."""
import hashlib
import json
import math


STATION = [-48.46, 119.61]
POINTS = [[-43.56, 120.61], [-43.56, 118.61], STATION]
NAMES = ["W1", "W2", "HOME"]
RESERVE = .10


def require(ok, message):
    if not ok:
        raise ValueError(message)


def _ordered(values):
    return all(type(x) in (int, float) and math.isfinite(x) and x >= 0 for x in values) and all(
        a <= b for a, b in zip(values, values[1:]))


def _rejoin(path, i):
    """The only permitted detour is from the measured pose to the first approved edge."""
    start, end = POINTS[i-1], POINTS[i]
    p = path[0]
    if math.dist(p, start) > .2:
        return False
    v = [b-a for a, b in zip(start, end)]
    t = max(0., min(1., sum((x-a)*d for x, a, d in zip(p, start, v)) / sum(d*d for d in v)))
    projection = [a+t*d for a, d in zip(start, v)]
    expected = [p, end] if math.dist(p, projection) <= 1e-7 else [p, projection, end]
    return len(path) == len(expected) and all(math.dist(a, b) < 1e-8 for a, b in zip(path, expected))


def _selection(report, item):
    run, legs = report["run"], report["segments"]
    p = run["provenance"]
    require(p["mode"] == "SIM" and p["robot"] == "HYPER-v1" and p["firmware"] is None
            and p["pack"] == "sim-6s" and p["control"] == "M10-MuJoCo-Campus-v3"
            and p["campus"]["ready"] is True and p["campus"]["map_version"] == p["map_version"]
            and p["energy"] == "sim-distance-v1"
            and p["parameters"] == dict(per_m=.002, per_inspection=.002, version=p["energy"]),
            "unexpected SIM or energy profile")
    require(run["id"] and run["id"] == item["run_id"] and run["name"] == item["name"]
            and run["route_id"] == item["route_id"] and run["item_id"] == item["id"]
            and run["attempt"] == report["revision"] == 1 and run["started_at"] >= item["scheduled_at"],
            "wrong run selection")
    # This fixture ends at the station. Its approved access leg is the zero-length return to itself.
    content = [run["route_id"], report["revision"], p["map_version"], legs, [STATION, STATION]]
    token = hashlib.sha256(json.dumps(content, allow_nan=False, ensure_ascii=False, sort_keys=True,
                                     separators=(",", ":")).encode()).hexdigest()
    event = report["events"][0]
    selection = dict(route_id=item["route_id"], item_id=item["id"], token=token)
    if report.get("route_evidence") == "SNAPSHOT":
        selection["snapshot"] = True
    else:
        require(report.get("route_evidence", "LEGACY") == "LEGACY", "missing approved revision")
    require(event["kind"] == "SELECTED" and event["at"] >= run["started_at"]
            and event["detail"] == selection,
            "wrong approved route")
    require([leg["name"] for leg in legs] == NAMES, "wrong itinerary")
    for i, leg in enumerate(legs):
        require(leg["path"] == [POINTS[i-1], POINTS[i]] and [leg["x"], leg["y"]] == POINTS[i]
                and leg["inspect"] is (i != 2) and leg["required"] is True and leg["radius"] == .2
                and leg["corridor"] == .5 and leg["yaw"] is None and leg["map_version"] == p["map_version"],
                "wrong short campus leg")
    samples = report["samples"]
    require(samples and all(s["run_id"] == run["id"] and s["attempt"] == 1
                            and RESERVE <= s["soc"] <= 1 for s in samples)
            and _ordered([s["at"] for s in samples]) and samples[0]["soc"] == run["initial_soc"]
            and [[s["x"], s["y"]] for s in samples] == report["trajectory"], "wrong run samples")


def _completed(report, start, goals, nav_times):
    run, visits = report["run"], report["visits"]
    events = iter(report["events"][start:])

    def take(kind):
        e = next(events)
        require(e["kind"] == kind, "out-of-order patrol event")
        return e

    require(run["status"] == "SUCCEEDED" and run["reason"] == "" and RESERVE <= run["final_soc"] <= 1
            and len(visits) == 3 and not report["missed"], "incomplete patrol")
    for i, leg in enumerate(report["segments"]):
        goal = take("GOAL")["detail"]["goal"]
        gid = goal["id"]
        require(gid and gid not in goals and goal["kind"] == "PATROL" and goal["run_id"] == run["id"]
                and goal["attempt"] == 1 and _rejoin(goal["path"], i)
                and all(goal[k] == leg[k] for k in ("name", "x", "y", "yaw", "radius", "map_version")),
                "wrong goal or reused identity")
        goals.append(gid)
        for action in ("acquire", "FollowPath", "succeeded"):
            entry = take("NAV2")["detail"]
            require(entry["event"] == action and entry["identity"] == [gid, run["id"], 1]
                    and entry["generation"] == len(goals) and entry["name"] == leg["name"],
                    "wrong Nav2 ownership or result")
            nav_times.append(entry["sim_time_s"])
        verified = take("VERIFY")
        visit = visits[i]
        inspection = leg["inspect"]
        ready = take("INSPECT") if inspection else verified
        result = "NORMAL" if inspection else "ARRIVED"
        event = take(result)
        evidence = f"sim://synthetic/{run['id']}/{gid}" if inspection else None
        detail = event["detail"]
        require(visit["idx"] == i and visit["run_id"] == run["id"] and visit["result"] == result
                and visit["goal_id"] == detail["goal_id"] == gid and visit["attempt"] == detail["attempt"] == 1
                and visit["name"] == detail["name"] == leg["name"] and detail["source"] == "SIM"
                and visit["evidence"] == detail["evidence"] == evidence
                and math.dist(detail["xy"], POINTS[i]) <= .2 and ready["at"] <= visit["at"] <= event["at"],
                "visit and goal disagree")
        if inspection:
            require(ready["at"] <= detail["captured_at"] <= visit["at"] < ready["at"] + 10,
                    "capture outside inspection")
    end = take("FINISHED")
    require(end["detail"] == dict(status="SUCCEEDED", reason="", measured_stop=True, xy=detail["xy"])
            and event["at"] <= run["ended_at"] <= end["at"] and next(events, None) is None,
            "missing measured terminal stop")


def _charge(report, parent, item, stall):
    run, events = report["run"], report["events"]
    require(len(report["charges"]) == 1, "expected one precharge")
    c = report["charges"][0]
    cid = c["item_id"]
    require(item["id"] == cid and item["parent_id"] == parent["id"] and item["route_id"] == parent["route_id"]
            and item["run_id"] == c["run_id"] == run["id"] and c["kind"] == "PRE"
            and c["pack"] == run["provenance"]["pack"], "wrong charge owner")
    # Both runs use the same three approved legs. Recompute the station target from that geometry.
    distance = sum(math.dist(*s["path"]) for s in report["segments"])
    inspections = sum(s["inspect"] for s in report["segments"])
    required = RESERVE + .002 * distance + .002 * inspections
    inserted, dock, charging = events[1:4]
    initial = c["initial_soc"]
    require([e["kind"] for e in events[1:4]] == ["CHARGE_INSERTED", "DOCK", "CHARGING"]
            and inserted["detail"] == dict(kind_of_charge="PRE", next_index=0, soc=initial, target=c["required_soc"])
            and RESERVE <= initial == run["initial_soc"] < required
            and abs(required - c["required_soc"]) < 1e-12, "wrong precharge target")
    require(_ordered([events[0]["at"], item["scheduled_at"], c["created_at"], inserted["at"], dock["at"],
                      c["docked_at"], charging["at"], c["started_at"], c["ended_at"]]), "wrong charger clock")
    if stall:
        request, held, ended, released = events[4:]
        require(request["kind"] == "CHARGE_END_REQUESTED"
                and request["detail"] == dict(charge_id=cid, reason="CHARGE_STALLED")
                and held["kind"] == "HELD" and held["detail"] == dict(reason="CHARGE_STALLED", next_index=0)
                and held["at"] - c["docked_at"] > 5 and c["started_at"] <= held["at"] <= c["ended_at"]
                and run["status"] == "HELD" and run["reason"] == "CHARGE_STALLED"
                and run["ended_at"] is run["final_soc"] is None and released["kind"] == "CHARGE_RELEASED_HELD"
                and released["detail"]["charge_id"] == cid
                and ended["at"] <= c["separated_at"] <= released["at"]
                and RESERVE <= c["final_soc"] == released["detail"]["soc"] <= initial + 1e-6
                and not report["visits"] and report["missed"] == NAMES
                and (parent["status"], parent["reason"]) == ("HELD", "NEEDS_CHARGE")
                and (item["status"], item["reason"]) == ("HELD", "CHARGE_STALLED")
                and all(s["soc"] <= initial + 1e-6 for s in report["samples"]), "unproven stalled charge")
    else:
        target, request, undock, ended, separated = events[4:9]
        require([e["kind"] for e in events[4:9]] == ["CHARGE_TARGET_REACHED", "CHARGE_END_REQUESTED",
                                                     "UNDOCK", "CHARGE_ENDED", "SEPARATED"]
                and all(e["detail"]["charge_id"] == cid for e in (target, request, separated))
                and c["started_at"] <= target["at"] and request["at"] <= c["ended_at"]
                and ended["at"] <= c["separated_at"] <= separated["at"] < events[9]["at"]
                and required <= target["detail"]["soc"] <= 1
                and required <= c["final_soc"] == separated["detail"]["soc"] <= 1
                and item["status"] == parent["status"] == "SUCCEEDED" and not item["reason"] and not parent["reason"],
                "incomplete charge or premature second goal")
    require(ended["kind"] == "CHARGE_ENDED" and ended["detail"]["charge_id"] == cid
            and c["ended_at"] <= ended["at"], "missing current-off feedback")
    require(all(not any(s["command"]) and s["goal_id"] is None and abs(s["speed"]) < .02
                and math.dist([s["x"], s["y"]], STATION) <= .2 for s in report["samples"]
                if stall or s["at"] < c["separated_at"]), "motion while charging")
    return c


def _verify(reports, queue, case):
    first, second = reports
    a, b = first["run"], second["run"]
    stall = case == "stall"
    require(case in ("complete", "stall") and [q["kind"] for q in queue] == ["PATROL"]*(2+stall)+["CHARGE"]
            and all(type(q["id"]) is int and q["id"] > 0 for q in queue)
            and [q["id"] for q in queue] == sorted({q["id"] for q in queue})
            and all(q["schedule_id"] is None and q["rank"] is None for q in queue)
            and len({q["route_id"] for q in queue[:-1]}) == len(queue)-1
            and all(q["parent_id"] is None for q in queue[:-1]), "wrong queue layout")
    one, two = queue[:2]
    require(one["route_id"] != two["route_id"] and one["name"] != two["name"] and a["id"] != b["id"]
            and one["status"] == "SUCCEEDED" and one["reason"] == "" and first["charges"] == []
            and a["started_at"] < two["scheduled_at"] < a["ended_at"]
            and first["events"][-1]["at"] <= b["started_at"]
            and abs(a["final_soc"] - b["initial_soc"]) < .0001, "invalid patrol handoff")
    if stall:
        waiting = queue[2]
        require(two["scheduled_at"] < waiting["scheduled_at"] < a["ended_at"]
                and waiting["status"] == "PENDING" and waiting["run_id"] is None and not waiting["reason"],
                "third job not due and pending")
    events = first["events"] + second["events"]
    require(_ordered([e["at"] for e in events]) and all(l["id"] < r["id"] for l, r in zip(events, events[1:]))
            and all(e["run_id"] == m["run"]["id"] for m in reports for e in m["events"]),
            "events cross run or time boundaries")
    _selection(first, one)
    _selection(second, two)
    require(first["segments"] == second["segments"]
            and a["provenance"]["code_sha256"] == b["provenance"]["code_sha256"], "changed patrol profile")
    goals, nav_times = [], []
    _completed(first, 1, goals, nav_times)
    c = _charge(second, two, queue[-1], stall)
    require(a["initial_soc"] >= c["required_soc"] and a["final_soc"] < c["required_soc"],
            "first trip did not cross the next trip's precharge threshold")
    if not stall:
        _completed(second, 9, goals, nav_times)
    require(_ordered(nav_times) and all(l < r for l, r in zip(nav_times, nav_times[1:])), "Nav2 clock reset")
    return dict(run_ids=[a["id"], b["id"]], item_ids=[one["id"], two["id"]], charge_id=c["item_id"],
                required_soc=c["required_soc"], handoff_soc=b["initial_soc"],
                selected_delay_s=b["started_at"]-two["scheduled_at"], charge_duration_s=c["ended_at"]-c["started_at"],
                visits=[len(m["visits"]) for m in reports], generations=list(range(1, len(goals)+1)),
                pending=[q["id"] for q in queue if q["status"] == "PENDING"], status=b["status"])


def verify_reports(reports, queue, case):
    """Verify the original Patrol.report values and SELECT * FROM queue_items ORDER BY id."""
    try:
        return _verify(reports, queue, case)
    except (TypeError, IndexError, KeyError, StopIteration, AttributeError, OverflowError) as exc:
        raise ValueError("incomplete M20 queue evidence") from exc

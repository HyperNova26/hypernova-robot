# SPDX-License-Identifier: Apache-2.0
"""Cross-check M36 HTTP evidence against the closed SIM database and original campus routes."""
from contextlib import closing
from itertools import pairwise
import json
import math
import sqlite3

from campus_runtime import HASHES, SOURCE
from hn_patrol.corridor import WAIT_S, clear, token, valid_path
from hn_patrol.engine import join, length
from hn_patrol.handoff import unfinished
from hn_patrol.inspection import classify_panel, panel_frame, verify_inspection
from hn_patrol.queue import route_token
from audits.mission_audit import check_charge, check_estimates
from sim_records.sensor_replay import check


HOLDS = {"blocked": "INTERVENTION", "return": "INTERVENTION",
         "missing": "INSPECTION_UNKNOWN", "stall": "CHARGE_STALLED"}
CLOSURE_LEG = {"patrol": 1, "blocked": 1, "return": 2}
PANELS = {"W1": 220, "W2": 40, "W3": 220}


def events(report, kind):
    return [e for e in report["events"] if e["kind"] == kind]


def _database(folder):
    uri = (folder/"patrol.db").resolve().as_uri() + "?mode=ro&immutable=1"
    return closing(sqlite3.connect(uri, uri=True))


def _ledger(trial, folder):
    """A report may precede the last idle sample on hold. All mission decisions must be final."""
    with _database(folder) as db:
        db.row_factory = sqlite3.Row
        for table, column in (("runs", "provenance"), ("events", "detail"), ("visits", None), ("charges", None)):
            where = " WHERE run_id IS NOT NULL" if table == "events" else ""
            rows = [dict(r) for r in db.execute(f"SELECT * FROM {table}{where} ORDER BY rowid")]
            if column:
                for r in rows:
                    r[column] = json.loads(r[column])
            expected = [r["run"] for r in trial["reports"]] if table == "runs" else [
                row for report in trial["reports"] for row in report[table]]
            check(rows == expected, f"report differs from persistent {table}")


def _requests(trial, folder, operator="M36 SIM"):
    """Check the locally committed HTTP requests. A denied or replayed request adds no receipt."""
    with _database(folder) as db:
        receipts = list(db.execute("SELECT id,body,result FROM requests ORDER BY rowid"))
    requests = trial["requests"]
    check(len(requests) == len(receipts), "missing command receipt")
    actions = []
    for request, (rid, body, reply) in zip(requests, receipts):
        action, params = json.loads(body)
        expected = dict(request["params"])
        if action == "ack":
            expected["operator"] = operator
        check(rid == request["request_id"] and action == request["action"] and params == expected,
              "request differs from persistent receipt")
        actions.append((action, params, json.loads(reply)))
    incident_ids = [e["id"] for report in trial["reports"] for e in events(report, "INCIDENT")]
    check([a for a, _, _ in actions] ==
          ["save", "approve", "save", "approve", "enqueue", "enqueue", "arm"] +
          (["resume"] if trial["case"] == "patrol" else []) + ["ack"]*len(incident_ids)
          and actions[6] == ("arm", dict(expected_queue_version=2, run_id=None), {"ok": True}),
          "wrong command sequence")
    for i, (spec, saved, job) in enumerate(zip(trial["routes"], trial["saved"], trial["queue"], strict=True)):
        check(actions[i*2] == ("save", spec, saved) and actions[i*2+1] == ("approve", saved, {"ok": True})
              and actions[4+i] == ("enqueue", dict(route_id=job["route_id"], scheduled_at=job["scheduled_at"],
                                                     expected_queue_version=i), dict(item_id=job["id"])),
              "changed save, route approval or schedule")
    if trial["case"] == "patrol":
        (_, params, reply), = [a for a in actions if a[0] == "resume"]
        check(params["run_id"] == trial["reports"][0]["run"]["id"] and
              params["detour_token"] == trial["approved"]["token"] and reply == {"ok": True},
              "restarted without current operator approval")
    check([a for a in actions if a[0] == "ack"] ==
          [("ack", dict(event_id=i, operator=operator, note="모의 점검 확인"), {"ok": True}) for i in incident_ids],
          "missing incident acknowledgment")


def _review(review, route, obstacles, run, campus, approved):
    """Recompute remaining distance and sweep the proposed edges independently of the planner."""
    leg, home = route[1:]
    path = review["path"]
    pivot = review["pose"][:2]
    check(token({k: v for k, v in review.items() if k != "token"}) == review["token"]
          and review["route_token"] == approved and review["run_id"] == run
          and review["map_version"] == campus.version and review["attempt"] == review["index"] == 1
          and review["kind"] == "DETOUR" and review["name"] == "W2" and review["original"] == leg["path"]
          and review["obstacles"] == obstacles, "unbound detour")
    check(path[0] == pivot and path[-1] == leg["path"][-1] and path != campus.rejoin(pivot, leg)
          and valid_path(campus, path, leg["path"], obstacles) and clear(home["path"], obstacles)
          and abs(review["remaining_m"] - length(path) - length(home["path"])) < 1.e-8,
          "unsafe detour or changed destination")


def _closure(trial, report, campus, approved):
    case = trial["case"]
    closure = events(report, "EXCLUSIONS")
    passed = events(report, "PATH_APPROVED")
    proposals = events(report, "PATH_PROPOSED")
    if case not in CLOSURE_LEG:
        check(not closure and not passed and not proposals, "unexpected detour")
        return []
    event, = closure
    obstacles = event["detail"]["obstacles"]
    goal = events(report, "GOAL")[CLOSURE_LEG[case]]["detail"]["goal"]
    cancel, = events(report, "REVOKE")
    wait, = events(report, "WAIT_CLEAR")
    canceled, = [e for e in events(report, "NAV2") if e["detail"]["event"] == "canceled"]
    sample, = [s for s in trial["samples"] if s["name"] == "wait-clear"]
    check(len(obstacles) == 1 and 0 < obstacles[0][2] <= 3. and not clear(goal["path"], obstacles)
          and cancel["detail"] == dict(goal_id=goal["id"], reason="OBSTACLE")
          and event["id"] < cancel["id"] < wait["id"] < canceled["id"]
          and sample["phase"] == "WAIT_CLEAR" and sample["run_id"] == report["run"]["id"]
          and sample["idx"] == CLOSURE_LEG[case]
          and any(p["phase"] == "WAIT_CLEAR" for p in trial["polls"]), "missing closure or cancellation")
    if case in ("blocked", "return"):
        check(not proposals and not passed and not events(report, "REACTIVATED")
              and events(report, "HELD")[-1]["at"] >= event["at"] + WAIT_S,
              "blocked leg was skipped or resumed")
        return obstacles
    initial, current = trial["initial_review"], trial["approved"]
    older, newer = proposals[0], proposals[-1]
    approval, = passed
    manual, = events(report, "REJOIN_REQUIRED")
    restart, = events(report, "REACTIVATED")
    key, = trial["keys"]
    check(older["at"] - event["at"] >= WAIT_S and
          canceled["id"] < older["id"] < manual["id"] < newer["id"] < approval["id"] < restart["id"]
          < events(report, "GOAL")[2]["id"]
          and older["detail"]["proposal"] == initial and newer["detail"]["proposal"] == current
          and current["sequence"] > initial["sequence"] and current["token"] != initial["token"]
          and approval["detail"] == dict(index=1, kind_of_path="DETOUR", token=current["token"])
          and restart["detail"] == dict(attempt=2, early=False)
          and trial["denied"] == trial["stale_review"] == "DETOUR_APPROVAL_REQUIRED"
          and key["key"] == "KeyW" and key["stale"] == trial["stale_press"] == "TELEOP_GENERATION",
          "manual intervention did not invalidate old approval")
    for proposal in proposals:
        _review(proposal["detail"]["proposal"], report["segments"], obstacles, report["run"]["id"], campus, approved)
    for name, review in (("review", initial), ("released", current)):
        sample, = [s for s in trial["samples"] if s["name"] == name]
        check(sample["run_id"] == review["run_id"] and sample["phase"] == sample["queue"] == "HELD"
              and sample["motion_stopped"] and not any(sample["command"]) and sample["attempt"] == 1
              and sample["idx"] == 1 and math.dist(sample["xy"], review["pose"][:2]) < .05
              and sample["soc"] >= .10 + .002*(review["remaining_m"]+1), "unready detour review")
    return obstacles


def _goals(trial, report, i, campus, owners, obstacles):
    case = trial["case"]
    run, legs = report["run"], report["segments"]
    # Each pair is (saved leg, attempt). A canceled leg has a real goal and no visit.
    expected = [(0, 1), (1, 1)] if i else [(0, 1), (1, 1), (2, 1)]
    if case == "patrol" and not i:
        expected = [(0, 1), (1, 1), (1, 2), (2, 2)]
    if run["status"] == "HELD":
        expected = expected[:{"missing": 1, "blocked": 2, "return": 3, "stall": 0}[case]]
    goals = [e["detail"]["goal"] for e in events(report, "GOAL")]
    nav = [e["detail"] for e in events(report, "NAV2")]
    check(len(goals) == len(expected), "missing or extra goal")
    arrivals = []
    for (index, attempt), goal in zip(expected, goals):
        leg = legs[index]
        canceled = bool(obstacles and index == CLOSURE_LEG[case] and attempt == 1)
        plan = trial["approved"] if index == 1 and attempt == 2 else leg
        path = goal["path"]
        check(goal["id"] and goal["kind"] == "PATROL" and goal["run_id"] == run["id"]
              and goal["attempt"] == attempt and all(goal[k] == leg[k] for k in ("name", "map_version", "x", "y", "radius", "yaw"))
              and path == join(campus.rejoin(path[0], plan))
              and valid_path(campus, path, leg["path"], obstacles if attempt == 2 else []),
              "changed active leg or unapproved path")
        sequence = ["acquire", "FollowPath"] + (["revoke", "canceled"] if canceled else ["succeeded"])
        group, nav = nav[:len(sequence)], nav[len(sequence):]
        check([e["event"] for e in group] == sequence, "incomplete Nav2 lifecycle")
        gen = group[1]["generation"]
        check(type(gen) is int and gen > max(owners, default=0) and
              all(e["identity"] == [goal["id"], run["id"], attempt] and e["name"] == goal["name"]
                  and e["generation"] == gen for e in group) and
              all(o["goal"] != goal["id"] for o in owners.values()), "reused or foreign owner")
        owners[gen] = dict(run=run["id"], goal=goal["id"], name=goal["name"], attempt=attempt, path=path)
        if not canceled:
            arrivals.append(goal)
    check(not nav, "unassigned navigation event")
    return arrivals


def _visits(report, goals, missing, operator="M36 SIM"):
    receipts = [e for e in report["events"] if e["kind"] in ("INCIDENT", "NORMAL", "UNKNOWN", "ARRIVED")]
    check(len(goals) == len(report["visits"]) == len(receipts), "required checkpoint missing")
    completed = set()
    for idx, (v, g, e) in enumerate(zip(report["visits"], goals, receipts)):
        point = report["segments"][idx]
        check(v["name"] == point["name"] == g["name"] and v["idx"] == idx
              and v["goal_id"] == g["id"] and v["attempt"] == g["attempt"]
              and all(e["detail"][k] == v[k] for k in ("name", "attempt", "goal_id", "evidence"))
              and math.dist(e["detail"]["xy"], point["path"][-1]) <= point["radius"],
              "wrong checkpoint or visit owner")
        if point["inspect"]:
            record = verify_inspection(e, v)
            expected = classify_panel(None if missing else panel_frame(PANELS[v["name"]]))
            check(all(record[k] == value for k, value in expected.items()), "wrong inspection panel")
            if v["result"] == "INCIDENT":
                check(e["ack_by"] == operator and e["note"] == "모의 점검 확인" and e["ack_at"] >= e["at"],
                      "unacknowledged incident")
        else:
            check(v["name"] == "HOME" and v["result"] == e["kind"] == "ARRIVED", "invalid return")
        if v["result"] != "UNKNOWN":
            completed.add(idx)
    check(report["missed"] == [s["name"] for i, s in enumerate(report["segments"]) if s["required"] and i not in completed],
          "wrong missing waypoint list")


def _terminal(trial):
    case, jobs, final = trial["case"], trial["queue"], trial["final"]
    run = trial["reports"][-1]["run"]["id"]
    pending = trial["pending"]
    check(final == trial["samples"][-1] and final["motion_stopped"] and not any(final["command"])
          and not final["docked"] and not final["charging"] and not final["nav"]["active"]
          and final["reason"] == HOLDS.get(case, "") and final["phase"] == ("IDLE" if case == "patrol" else "HELD")
          and final["run_id"] == (None if case == "patrol" else run), "invalid terminal state")
    if case == "patrol":
        check(not pending and final["charge_id"] is None, "completed patrol still queued")
    elif case == "stall":
        charger, job = pending
        check(charger["id"] == final["charge_id"] == trial["reports"][-1]["charges"][0]["item_id"]
              and charger["kind"] == "CHARGE" and charger["parent_id"] == job["id"] and charger["run_id"] == run
              and charger["status"] == "HELD" and charger["reason"] == "CHARGE_STALLED"
              and job == dict(jobs[1], status="HELD", reason="NEEDS_CHARGE", run_id=run),
              "stalled charger lost its scheduled patrol")
    else:
        check(pending == [dict(jobs[0], status="HELD", reason=HOLDS[case], run_id=run), jobs[1]]
              and final["charge_id"] is None, "intervention must hold the current job and retain the next")


def _validate(trial, campus, folder, board):
    from sim_scenarios.patrol_routes import first, second
    case, reports, jobs = trial["case"], trial["reports"], trial["queue"]
    expected = [first(campus), second(campus)]
    check(case in ("patrol", *HOLDS) and trial["mode"] == "SIM" and trial["passed"] is True and
          trial["routes"] == expected and trial["station"] == campus.station and
          len(jobs) == 2 and jobs[0]["id"] != jobs[1]["id"] and jobs[0]["route_id"] != jobs[1]["route_id"]
          and jobs[1]["scheduled_at"] - jobs[0]["scheduled_at"] == 5 and
          len(reports) == (2 if case in ("patrol", "stall") else 1), "wrong scenario or schedule")
    # HTTP uses the scripted display name. WSS overwrites it with the
    # authenticated account. Neither is supplied by the acknowledgment.
    operator = "M36 SIM"
    if (folder/"remote.json").exists():
        remote = json.loads((folder/"remote.json").read_text())
        check(remote["transport"] == "WSS" and remote["mode"] == "SIM"
              and remote["passed"] is True and remote["case"] == case
              and remote["runs"] == [r["run"]["id"] for r in reports], "foreign remote session")
        operator = "operator"
    _requests(trial, folder, operator)
    _ledger(trial, folder)
    owners = {}
    for i, spec in enumerate(expected):
        job, saved = jobs[i], trial["saved"][i]
        legs = campus.route(spec["points"], spec.get("home"))
        access = campus.plan(legs[-1]["path"][-1], campus.station)
        approved = route_token(job["route_id"], 1, campus.version, legs, access)
        check(job["kind"] == "PATROL" and job["status"] == "PENDING" and job["run_id"] is None
              and job["name"] == spec["name"] and saved == dict(route_id=job["route_id"], token=approved),
              "queue item differs from approved route")
        if i >= len(reports):
            continue
        report = reports[i]
        run, history = report["run"], report["events"]
        proof = run["provenance"]
        grid = proof["campus"]
        check(proof["mode"] == "SIM" and proof["control"] == "M36-MuJoCo-Campus-v3"
              and proof["robot"] == "HYPER-v1" and proof["firmware"] == f"hn_control-{board}-SIM"
              and proof["joint_feedback"] == "IF12_GO_SIM_12" and proof["inspection"] == "SIM_PANEL"
              and proof["parameters"] == dict(per_inspection=.002, per_m=.002, version="sim-distance-v1")
              and proof["pack"] == "sim-6s" and grid["ready"] and not grid["latched"]
              and grid["source_commit"] == SOURCE and grid["terrain_sha256"] == HASHES["sim_nogo.pgm"]
              and grid["map_version"] == proof["map_version"] == campus.version, "wrong configuration")
        reason = HOLDS.get(case, "") if i == len(reports)-1 else ""
        check(run["id"] and (run["item_id"], run["route_id"], run["name"]) ==
              (job["id"], job["route_id"], job["name"]) and run["started_at"] >= job["scheduled_at"]
              and run["status"] == ("HELD" if reason else "SUCCEEDED") and run["reason"] == reason
              and run["attempt"] == 1 + (not i and case == "patrol") and report["segments"] == legs
              and report["revision"] == 1 and report["route_evidence"] == "SNAPSHOT"
              and history[0]["kind"] == "SELECTED" and history[0]["detail"] ==
              dict(item_id=job["id"], route_id=job["route_id"], token=approved, snapshot=True)
              and all(a["id"] < b["id"] and a["at"] <= b["at"] for a, b in pairwise(history))
              and all(r["run_id"] == run["id"] for r in (*history, *report["visits"], *report["samples"], *report["charges"])),
              "foreign report or unexpected execution")
        if not reason:
            check(history[-1]["kind"] == "FINISHED" and history[-1]["detail"]["measured_stop"] is True,
                  "unconfirmed return")
        check_estimates(folder, report)
        check(abs(length(report["trajectory"])-report["distance_m"]) < 1e-8 and
              all(.1 <= s["soc"] <= 1. for s in report["samples"]), "trajectory or reserve mismatch")
        obstacles = _closure(trial, report, campus, approved) if not i else []
        goals = _goals(trial, report, i, campus, owners, obstacles)
        _visits(report, goals, case == "missing", operator)
        check(report["unfinished"] == unfinished(report), "wrong operator handoff")
        if not i:
            check(not report["charges"], "unexpected charge on first job")
        else:
            first_run = reports[0]["run"]
            check(first_run["id"] != run["id"] and first_run["ended_at"] <= run["started_at"] and
                  abs(first_run["final_soc"]-run["initial_soc"]) < 1.e-5, "overlap or reset between jobs")
            check_charge(report, case == "stall")
    _terminal(trial)
    if case == "patrol":
        manual = trial["keys"][0]["generation"]
        check(list(owners)[1] < manual < list(owners)[2], "manual owner must intervene between W2 attempts")
    else:
        check(not trial["keys"], "unexpected manual input")
    return owners


def validate(trial, campus, folder, *, board="R7"):
    try:
        return _validate(trial, campus, folder, board)
    except (KeyError, IndexError, TypeError, AttributeError, OverflowError, sqlite3.Error) as exc:
        raise ValueError("incomplete M36 evidence") from exc

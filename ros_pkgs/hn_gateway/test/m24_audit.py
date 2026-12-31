#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify M24 from the saved HTTP reports and the applied, per-step commands."""
import argparse
import json
import math
from pathlib import Path

from hn_patrol.engine import length
from hn_patrol.route import CampusMap


def check(value, why):
    if not value:
        raise ValueError(why)


def check_run(report, campus, job, index, status):
    run, visits, events = report["run"], report["visits"], report["events"]
    proof = run["provenance"]
    check(proof["mode"] == "SIM" and proof["robot"] == "HYPER-v1" and proof["firmware"] is None
          and proof["control"] == "M24-Web-Campus-v3" and proof["campus"]["ready"]
          and proof["map_version"] == campus.version and proof["pack"] == "sim-6s"
          and proof["parameters"] == dict(per_m=.002, per_inspection=.002, version="sim-distance-v1"),
          "unexpected robot, map or battery profile")
    check(job["kind"] == "PATROL" and job["status"] == "PENDING"
          and (job["id"], job["route_id"], job["name"]) == (run["item_id"], run["route_id"], run["name"])
          and run["started_at"] >= job["scheduled_at"] and run["status"] == status, "job mismatch")
    check(report["segments"] == campus.route(campus.demo_points()[index]), "changed approved route")
    check(events[0]["kind"] == "SELECTED" and all(row["run_id"] == run["id"]
          for row in (*visits, *events, *report["samples"], *report["charges"])), "mixed runs")
    check(report["trajectory"] == [[s["x"], s["y"]] for s in report["samples"]]
          and math.isclose(length(report["trajectory"]), report["distance_m"], abs_tol=1e-8)
          and all(.10 <= s["soc"] <= 1. for s in report["samples"]), "trajectory or reserve mismatch")
    if status == "SUCCEEDED":
        check([(v["name"], v["result"]) for v in visits] ==
              [("W1", "NORMAL"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]
              and not report["missed"] and all(v["evidence"] for v in visits[:2]), "missed inspection")
        nav = [e["detail"] for e in events if e["kind"] == "NAV2"]
        check([e["name"] for e in nav if e["event"] == "succeeded"] == ["W1", "W2", "HOME"]
              and all(e["identity"][1] == run["id"] for e in nav), "Nav2 arrival evidence missing")
    if status != "HELD":
        check(events[-1]["kind"] == "FINISHED" and events[-1]["detail"]["measured_stop"]
              and .10 <= run["final_soc"] <= 1., "terminal stop not measured")


def check_charge(report, stall):
    charge, = report["charges"]
    run, events = report["run"], report["events"]
    planned = sum(length(leg["path"]) for leg in report["segments"])
    required = .10 + .002 * planned + .002 * sum(int(leg["inspect"]) for leg in report["segments"])
    check(charge["kind"] == "PRE" and charge["pack"] == "sim-6s"
          and charge["initial_soc"] < required and abs(required - charge["required_soc"]) < 1e-9
          and sum(e["kind"] == "CHARGE_INSERTED" for e in events) == 1, "invalid charge plan")
    check(run["started_at"] <= charge["created_at"] <= charge["docked_at"] <= charge["started_at"]
          <= charge["ended_at"] <= charge["separated_at"], "charge timeline")
    goals = [e["at"] for e in events if e["kind"] == "GOAL"]
    if stall:
        check(not goals and not report["visits"] and run["reason"] == "CHARGE_STALLED"
              and charge["final_soc"] <= charge["initial_soc"] + 1e-6
              and charge["ended_at"] - charge["started_at"] >= 5.
              and events[-1]["kind"] == "CHARGE_RELEASED_HELD", "stalled charger advanced mission")
    else:
        check(len(goals) == 3 and goals[0] > charge["separated_at"] and charge["final_soc"] >= required,
              "left before charge and detachment")
    return charge


def check_handoff(result):
    first = result["reports"][0]
    run = first["run"]
    nav = [e["detail"] for e in first["events"] if e["kind"] == "NAV2"]
    attempts = [e["identity"][2] for e in nav if e["event"] == "FollowPath"]
    manual = result["interruptions"]
    check(run["attempt"] == 1 + bool(manual) and attempts[0] == 1
          and attempts[-1] == run["attempt"]
          and sum(e["kind"] == "REACTIVATED" for e in first["events"]) == bool(manual),
          "resume did not preserve the first run")
    for event in manual:
        moving, still = event["moving"], event["still"]
        check(event["reason"] == ("DEADMAN_RELEASED" if event["action"] == "release" else "TELEOP_EXPIRED"),
              "unexpected manual stop reason")
        check(all(s["queue"] == s["phase"] == "HELD" and s["run_id"] == run["id"]
                  and s["nav"]["phase"] == "IDLE" and s["nav"]["canceled"] == 1
                  and s["nav"]["generation"] == event["generation"] for s in (moving, still))
              and moving["nav"]["active"] and moving["command"][0] > .4
              and not still["nav"]["active"] and still["nav"]["stopped"]
              and not any(still["command"]) and still["speed"] < .02, "unsafe manual handoff")
    final = result["final"]
    check(final["nav"]["stopped"] and not final["nav"]["active"] and not any(final["command"])
          and final["speed"] < .02, "missing final stop")


def check_ticks(rows, campus, result):
    case, reports = result["case"], result["reports"]
    check(rows, "missing trace")
    xy, yaw, soc = campus.station, 0., .55
    graph, step = rows[0]["graph"], rows[0]["step"]
    manual, runs = {}, []
    owners = {e["detail"]["generation"]: (r["run"]["id"], e["detail"]["identity"][0])
              for r in reports for e in r["events"]
              if e["kind"] == "NAV2" and e["detail"]["event"] == "FollowPath"}
    last_time, last_gen = -1, 0
    inspected = charging = separated = 0
    distance = 0.
    for t in rows:
        check(graph > 0 and t["graph"] == graph and t["step"] == step and not t["blocked"],
              "graph reset, step gap or blocked input")
        now, issued, expires = t["lease"]
        check(now > last_time and t["generation"] >= last_gen, "clock or generation rollback")
        last_time, last_gen = now, t["generation"]
        step += 1
        if t["run_id"] and (not runs or runs[-1] != t["run_id"]):
            runs.append(t["run_id"])
        vx, vy, wz = t["velocity"]
        previous = xy
        if any((vx, vy, wz)):
            gen = t["applied"]
            check(t["owner"] and not t["canceling"] and not t["docked"] and not t["charging"]
                  and t["run_id"] and not t["charge_id"] and 0 < gen == t["generation"]
                  and issued <= now < min(expires, t["deadline_ms"]) and 0 < expires - issued <= 80,
                  "unleased motion")
            if t["manual"]:
                check(t["queue_state"] == t["phase"] == "HELD" and t["manual"] == gen and gen not in owners
                      and t["run_id"] == reports[0]["run"]["id"]
                      and not t["goal"] and now < t["manual_until_ms"]
                      and abs(vx - .45) < 1e-6 and vy == wz == 0., "unapproved manual input")
                manual[gen] = manual.get(gen, 0) + 1
            else:
                check(t["queue_state"] == "ARMED" and t["phase"] == "NAV" and t["goal"]
                      and owners.get(gen) == (t["run_id"], t["goal"]),
                      "motion outside approved goal")
            if len(runs) == 2:
                check(case == "complete" and separated, "second departure without release")
            c, s = math.cos(yaw), math.sin(yaw)
            xy = (xy[0] + (c*vx - s*vy)/50, xy[1] + (s*vx + c*vy)/50)
            yaw += wz/50
            check(campus.free(*xy) and campus._clear(previous, xy), "map exclusion crossed")
        check(math.dist(xy, t["xy"]) < 1.e-7 and abs(yaw - t["yaw"]) < 1.e-7, "pose discontinuity")
        moved = math.dist(previous, xy)
        distance += moved
        soc -= .002 * moved
        if t["charging"]:
            check(t["phase"] == "CHARGING" and t["docked"] and len(runs) == 2 and not separated
                  and math.dist(xy, campus.station) <= .2, "unexpected charger state")
            charging += 1
            if case != "stall":
                soc = min(1., soc + .01)
        elif charging and not t["docked"]:
            separated += 1
        if t["phase"] == "INSPECT" and soc - t["soc"] > .001:
            inspected += 1
            soc -= .002
        check(.10 <= t["soc"] <= 1 and abs(soc - t["soc"]) < 1.e-6, "pack discontinuity or reserve")
    check(inspected == sum(v["result"] == "NORMAL" for r in reports for v in r["visits"]),
          "inspection energy mismatch")
    check(runs == [r["run"]["id"] for r in reports] and len(set(runs)) == len(runs), "run continuity")
    check(list(manual) == [x["generation"] for x in result["interruptions"]], "manual generation mismatch")
    check(not any(rows[-1]["velocity"]) and rows[-1]["stopped"]
          and not rows[-1]["docked"] and not rows[-1]["charging"],
          "incomplete stop or undock")
    if case != "handoff":
        check(separated and charging and math.dist(xy, campus.station) <= .2, "missing return or charge")
    return dict(graph=graph, steps=len(rows), manual_steps=manual, charged_steps=charging,
                distance_m=distance, final_soc=soc, endpoint_m=math.dist(xy, campus.station))


def verify(folder):
    directory = folder / "campus_v3"
    campus = CampusMap.load(directory, sim_nogo_yaml=directory / "sim_nogo.yaml")
    result = json.loads((folder / "m24.json").read_text())
    case, reports, jobs = result["case"], result["reports"], result["queue"]
    expected = {"complete": ["release"], "handoff": ["release", "deadman", "disconnect"], "stall": []}
    check(result["passed"] and result["mode"] == "SIM" and case in expected, "not a completed SIM trial")
    check([x["action"] for x in result["interruptions"]] == expected[case], "missing handoff")
    check(len(jobs) == 2 and jobs[1]["scheduled_at"] - jobs[0]["scheduled_at"] == 5
          and [j["name"] for j in jobs] == ["전정대 한 바퀴", "도서관 왕복"], "wrong schedule")
    check(not reports[0]["charges"] and len(reports) == (1 if case == "handoff" else 2), "wrong job count")
    check_run(reports[0], campus, jobs[0], 0, "CANCELED" if case == "handoff" else "SUCCEEDED")
    check_handoff(result)
    if case == "handoff":
        check(result["pending"] == jobs[1:] and result["final"]["queue"] == "HELD", "next job started")
    else:
        check_run(reports[1], campus, jobs[1], 1, "HELD" if case == "stall" else "SUCCEEDED")
        a, b = (r["run"] for r in reports)
        check(b["attempt"] == 1 and jobs[1]["scheduled_at"] < a["ended_at"] <= b["started_at"]
              and abs(a["final_soc"] - b["initial_soc"]) < 1.e-5, "jobs overlap or pack changed")
        check_charge(reports[1], case == "stall")
    rows = [json.loads(line) for line in (folder / "ticks.jsonl").read_text().splitlines()]
    return dict(case=case, simulation_only=True, hardware_approved=False, robots=1,
                **check_ticks(rows, campus, result))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    directory = cli.parse_args().folder
    audit = verify(directory)
    (directory / "audit.json").write_text(json.dumps(audit, indent=2, allow_nan=False) + "\n")
    print("PASS M24", audit)

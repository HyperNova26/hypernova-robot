#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Join measured motion, navigation and inspection evidence for one M25 SIM run."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

from campus_runtime import HASHES, SOURCE
from hn_patrol.inspection import verify_inspection
from hn_patrol.route import CampusMap
from sensor_replay import check, replay


def check_estimates(folder, report):
    """M1 poses must be traceable to sensor estimates in acquisition order."""
    index = {}
    with (folder / "ticks.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            index[tuple(row["estimated"][:2])] = row
    last = 0
    samples = report["samples"]
    check(samples and report["trajectory"] == [[s["x"], s["y"]] for s in samples], "missing estimated path")
    for s in samples:
        row = index.get((s["x"], s["y"]))
        check(row and row["step"] > last and
              abs(math.remainder(s["yaw"] - row["estimated"][2], math.tau)) < 1.e-7,
              "reported pose differs from estimator")
        last = row["step"]
    for e in report["events"]:
        record = e["detail"].get("inspection")
        if record:
            x, y, yaw = record["pose"]
            row = index.get((x, y))
            point = report["segments"][record["waypoint_index"]]
            check(row and row["stopped"] and not any(row["applied"]) and row["intent"]["phase"] == "INSPECT"
                  and row["intent"]["run"] == record["run_id"] and row["intent"]["attempt"] == record["attempt"]
                  and abs(math.remainder(yaw-row["estimated"][2], math.tau)) < 1.e-7
                  and math.dist(row["truth"][:2], [point["x"], point["y"]]) <= point["radius"],
                  "capture not tied to a stopped pose at the physical target")
    return len(samples)


def check_report(result, campus, trace):
    case, report = result["case"], result["report"]
    run, visits, events = report["run"], report["visits"], report["events"]
    proof, samples = run["provenance"], result["samples"]
    check(result["passed"] and result["mode"] == proof["mode"] == "SIM"
          and run["id"] == trace["run_id"] and proof["robot"] == "HYPER-v1"
          and proof["firmware"] is None and proof["inspection"] == "SIM_PANEL"
          and proof["control"] == "M25-Sensor-Campus-v3" and proof["campus"]["ready"]
          and proof["map_version"] == campus.version, "wrong run or source")
    check(events[0]["kind"] == "SELECTED" and all(row["run_id"] == run["id"]
          for row in (*events, *visits, *report["samples"])), "mixed run ids")
    check(report["segments"] == campus.route(campus.demo_points()[0]), "unexpected patrol route")
    complete = case in ("patrol", "crossing")
    check(run["status"] == ("SUCCEEDED" if complete else "HELD")
          and run["reason"] == ("" if complete else trace["fault"])
          and run["attempt"] == (2 if case == "crossing" else 1), "unexpected run outcome")
    nav = [row["detail"] for row in events if row["kind"] == "NAV2"]
    goals = [[e["generation"], e["identity"][0], e["identity"][2]]
             for e in nav if e["event"] == "FollowPath"]
    check(goals == trace["generations"] and all(e["identity"][1] == run["id"] for e in nav),
          "applied motion does not match goal grants")
    check([e["name"] for e in nav if e["event"] == "succeeded"] == [v["name"] for v in visits],
          "missing or out-of-order arrivals")
    expected = [("W1", "NORMAL"), ("W2", "INCIDENT"), ("HOME", "ARRIVED")] if complete else (
        [("W1", "UNKNOWN")] if case == "frame" else [])
    check([(v["name"], v["result"]) for v in visits] == expected
          and (not report["missed"]) == complete, "unexpected inspection or missing waypoint")
    check([s["name"] for s in samples] == (["ready", "moving"] +
          (["held", "stopped"] + (["cleared"] if case == "crossing" else []) + ["held-still"]
           if trace["fault"] else []) + (["resumed"] if case == "crossing" else []) +
          (["end"] if complete else [])), "missing operator observations")
    for s in samples:
        if s["name"] in ("held", "stopped", "cleared", "held-still"):
            check(s["run_id"] == run["id"] and s["queue"] == s["phase"] == "HELD"
                  and s["reason"] == trace["fault"], "hold changed without resume")
        if s["name"] in ("stopped", "cleared", "held-still", "end"):
            check(s["motion_stopped"] and not any(s["command"]) and not s["nav"]["active"],
                  "missing stop verification")
    if trace["fault"]:
        check([e["detail"]["reason"] for e in events if e["kind"] == "HELD"] == [trace["fault"]],
              "wrong hold history")
        if case != "frame":
            check(result["denied"] == trace["fault"] and any(e["event"] == "canceled" for e in nav),
                  "early resume accepted or goal not canceled")
    if case == "crossing":
        clear = next(s for s in samples if s["name"] == "cleared")["sensors"]
        check(clear["ready"] and clear["latched"] and clear["clear_s"] >= .5
              and sum(e["kind"] == "REACTIVATED" for e in events) == 1, "unsafe restart")
    evidence = []
    inspections = [e for e in events if e["kind"] in ("NORMAL", "INCIDENT", "UNKNOWN")]
    targets = [v for v in visits if v["result"] != "ARRIVED"]
    for e, v in zip(inspections, targets, strict=True):
        record = verify_inspection(e, v)
        point = report["segments"][v["idx"]]
        check(record["attempt"] == run["attempt"] and
              math.dist(record["pose"][:2], [point["x"], point["y"]]) <= point["radius"],
              "inspection outside approved visit")
        if e["kind"] != "NORMAL":
            check(e["detail"]["severity"] == "WARNING" and e["ack_by"] == "M25 SIM"
                  and e["note"] == "모의 점검 확인" and e["ack_at"] >= e["at"], "alert not acknowledged")
        evidence.append(dict(waypoint=v["name"], result=v["result"], reason=record["reason"],
                             sha256=record["sha256"], acknowledged=bool(e["ack_by"])))
    check([row["reason"] for row in evidence] == (["DARK", "LIT"] if complete else
          ["MISSING"] if case == "frame" else []), "incorrect panel evidence")
    return dict(trace, simulation_only=True, robots=1, inspections=evidence, outcome=run["status"])


def verify(folder):
    directory = folder / "campus_v3"
    check((directory / "SOURCE_COMMIT").read_text().strip() == SOURCE and all(
        sha256((directory / name).read_bytes()).hexdigest() == digest for name, digest in HASHES.items()),
        "unexpected campus data")
    campus = CampusMap.load(directory, sim_nogo_yaml=directory / "sim_nogo.yaml")
    result = json.loads((folder / "m25.json").read_text())
    stats = check_report(result, campus, replay(folder, campus, result["case"]))
    stats["matched_poses"] = check_estimates(folder, result["report"])
    return stats


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    folder = cli.parse_args().folder
    stats = verify(folder)
    (folder / "audit.json").write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
    print("PASS M25", stats["case"], stats["steps"], stats["outcome"], stats["fault"])

# SPDX-License-Identifier: Apache-2.0
"""Verify repeated M36 patrols after independent physical replay and restart checks."""
import argparse
from itertools import groupby
import json
import math
from pathlib import Path

import yaml


def require(condition, why):
    if not condition:
        raise ValueError(why)


def load(path):
    return json.loads(path.read_text())


def arrivals(rows):
    """Measure every completed leg. Wait for the stopped sample, not Nav2 success alone."""
    stops = []
    previous = None
    for phase, group in groupby(rows, key=lambda row: (row["intent"] or {}).get("phase")):
        samples = list(group)
        if phase == "VERIFY":
            require(previous and previous["goal_name"] and previous["dispatched"], "missing terminal goal")
            target = previous["dispatched"][-1]
            require(all(not any(row["applied"]) and not row["physics"]["fault"] for row in samples),
                    "motion or fault during verification")
            held = samples[-1]
            require(held["stopped"] and held["physics"]["stopped"] and held["physics"]["feedback_axes"] == 12,
                    "visit without measured stop")
            estimate = math.dist(target, held["estimated"][:2])
            physical = math.dist(target, held["truth"][:2])
            drift = max(math.dist(previous["truth"][:2], s["truth"][:2]) for s in samples)
            require(estimate <= .20 and physical <= .20 and drift <= .08, "settling outside visit budget")
            stops.append(dict(name=previous["goal_name"], generation=previous["generation"],
                              verify_step=samples[0]["step"], held_step=held["step"],
                              estimated_m=estimate, physical_m=physical, max_drift_m=drift))
        previous = samples[-1]
    return stops


def patrol(folder):
    audit, restart = load(folder/"audit.json"), load(folder/"restart.json")
    require(audit["simulation_only"] and audit["case"] == "patrol" and audit["outcome"] == "SUCCEEDED"
            and audit["observer"]["state"] == "SUPPORTED" and audit["wire"]["crc_errors"] == 0
            and audit["wire"]["completed"] == audit["steps"]
            and audit["wire"]["go_active"] == audit["wire"]["go_replies"] == 12*audit["steps"]
            and audit["policy"]["min_remaining_ms"] >= 23 and audit["manual_steps"] > 0
            and audit["charged_steps"] > 0 and audit["final_soc"] >= .10, "incomplete patrol")
    require(len(restart["restarts"]) == 2 and all(not r["drive_enabled"] and not r["active_goals"]
            and r["stale_denied"] for r in restart["restarts"]), "restored motion")
    cfg = yaml.safe_load((folder/"nav2_m11_crossing.yaml").read_text())["controller_server"]["ros__parameters"]
    require(cfg["campus_position_checker"]["xy_goal_tolerance"] == .12
            and cfg["gait_position_checker"]["xy_goal_tolerance"] == .095
            and cfg["general_goal_checker"]["xy_goal_tolerance"] == .065
            and cfg["FollowPath"]["use_collision_detection"], "unexpected Nav2 configuration")
    reports = load(folder/"m36.json")["reports"]
    nav = [e["detail"] for report in reports for e in report["events"] if e["kind"] == "NAV2"]
    follow = [e for e in nav if e["event"] == "FollowPath"]
    require(len(follow) == 6 and all(e["goal_checker"] == "campus_position_checker" for e in follow)
            and [r["run"]["id"] for r in reports] == audit["run_ids"]
            and all(r["run"]["status"] == "SUCCEEDED" for r in reports), "wrong dispatch or run")
    with (folder/"ticks.jsonl").open() as stream:
        stops = arrivals(map(json.loads, stream))
    require([s["name"] for s in stops] == ["W1", "W2", "HOME", "W3", "HOME"]
            and [(s["name"], s["generation"]) for s in stops] ==
            [(e["name"], e["generation"]) for e in nav if e["event"] == "succeeded"], "missing or mixed visits")
    return dict(folder=folder.name, guard=audit["policy"]["guard_run_id"], runs=audit["run_ids"],
                steps=audit["steps"], replies=audit["wire"]["go_replies"], manual_steps=audit["manual_steps"],
                min_ttl_ms=audit["policy"]["min_remaining_ms"], final_soc=audit["final_soc"], stops=stops)


def verify(work):
    folders = [work/f"patrol-{n}" for n in range(1, 4)]
    require(len({(p/"bundle.json").read_bytes() for p in folders}) == 1, "build changed")
    results = [patrol(p) for p in folders]
    require(len({r["guard"] for r in results}) == 3 and
            len({run for r in results for run in r["runs"]}) == 6, "reused run identity")
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, trials=results)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("work", type=Path)
    root = cli.parse_args().work
    summary = verify(root)
    (root/"m40.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print("PASS M40 three independent patrols, 15 measured stops and six safe restarts")

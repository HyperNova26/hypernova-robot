#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Audit receipt times, optical exposures, route authorizations and firmware separately."""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
from statistics import median

from hn_patrol.corridor import token
from hn_patrol.route import CampusMap
from audits.mission_audit import check_estimates
from sim_models.pilot_camera import render, LIFETIME_MS, PERIOD
from sim_records.sensor_replay import check


def telemetry(polls, rows=None):
    elapsed, ages = [], []
    last = 0
    for p in polls:
        state, step = p["observation"], p["step"]
        start, end = p["start"], p["end"]
        stamp, age = state["snapshot_ms"], state["age_ms"]
        check(last <= start <= end and start//10**6 <= stamp <= end//10**6, "operator clock mismatch")
        check(state["frame"] == "pair360_map" and 0 <= step*20_000_000 - state["sim_ns"] < 120_000_000
              and age == stamp - state["received_ms"] and 0 <= age < 120, "incorrect or stale M1 sample")
        if rows is not None:
            check(1 <= step <= len(rows), "unknown observation step")
            r = rows[step-1]
            check(r["step"] == step and r["m1"] == dict(pose=p["pose"], sim_ns=state["sim_ns"],
                  received_ms=state["received_ms"]) and p["command"] == r["applied"], "wrong pose or command")
            check(p["camera"] == r["camera_step"] and p["digest"] == r["camera_hash"]
                  and stamp >= r["camera_ms"], "operator saw the wrong image")
        elapsed.append((end-start)/1.e6)
        ages.append(age)
        last = end
    check(bool(elapsed), "no operator feedback")
    return dict(polls=len(polls), max_sample_age_ms=max(ages), http_median_ms=median(elapsed),
                http_p95_ms=sorted(elapsed)[math.ceil(.95*len(elapsed))-1], http_max_ms=max(elapsed))


def optics(rows, trial, station):
    # Regenerate each exposure from the measured free body, including the
    # optical disconnection. Newly timestamped copies would fail this test.
    frame = start = last = None
    count = expired = 0
    signatures = set()
    for step, row in enumerate(rows, 1):
        if start is None and row["manual"] and any(row["applied"]):
            start = step
        freeze = trial["case"] == "freeze" and start is not None and 28 <= step-start < 88
        if not freeze and step % PERIOD == 0:
            raw = render(row["truth"], station)
            check(row["camera_ms"] >= row["window_ns"]//10**6 and (not frame or row["camera_ms"] > frame[1]),
                  "invalid capture clock")
            frame = (step, row["camera_ms"], hashlib.sha256(raw).hexdigest())
            signatures.add(frame[2])
            count += 1
        check((row["camera_step"], row["camera_ms"], row["camera_hash"]) == (frame or (None, 0, None)),
              "wrong exposure or relabelled freeze")
        if freeze and row["window_ns"]//10**6 - frame[1] >= LIFETIME_MS:
            check(not row["manual"] and not any(row["applied"]) and trial["expired_step"] == frame[0],
                  "expired image retained motion")
            expired += 1
            last = step
    check(len(signatures) > 10 and (expired > 0) == (trial["case"] == "freeze"), "missing scene change or freeze")
    if last:
        check(all(not r["manual"] for r in rows[last:]), "manual input resurrected")
    return dict(exposures=count, distinct_images=len(signatures), frozen_expired_steps=expired)


def approvals(trial, campus):
    report = trial["report"]
    run, events = report["run"], report["events"]
    case = trial["case"]
    physical = case != "corridor"
    program = "M33-MuJoCo-Campus-v3" if physical else "M33-Corridor-Campus-v3"
    proof = run["provenance"]
    check(trial["mode"] == proof["mode"] == "SIM" and trial["passed"] is True
          and proof["control"] == program and proof["map_version"] == campus.version
          and trial["station"] == list(campus.station) and proof["robot"] == "HYPER-v1"
          and proof["joint_feedback"] == ("IF12_GO_SIM_12" if physical else None)
          and all(e["run_id"] == run["id"] for e in events), "identity or data source mismatch")
    check(all(p["run"] in (None, run["id"]) for p in trial["polls"]), "foreign mission")
    by_kind = defaultdict(list)
    for i, e in enumerate(events):
        by_kind[e["kind"]].append(i)
    approvals = by_kind["PATH_APPROVED"]
    if case == "disconnect":
        check(not approvals and not by_kind["REACTIVATED"] and not report["visits"] and run["status"] == "HELD"
              and trial["denied"] == "SIM_RESTART_REQUIRED", "disconnect allowed resumption")
    else:
        approval, = approvals
        resume, = by_kind["REACTIVATED"]
        p = trial["approved"]
        check(run["status"] == "SUCCEEDED" and run["attempt"] == 2 and p["run_id"] == run["id"]
              and p["kind"] == ("REJOIN" if physical else "DETOUR")
              and p["token"] == token({k:v for k,v in p.items() if k != "token"})
              and p["token"] == events[approval]["detail"]["token"] and approval < resume
              and by_kind["PATH_PROPOSED"][-1] < approval
              and events[by_kind["PATH_PROPOSED"][-1]]["detail"]["proposal"] == p,
              "approval not bound to last proposed path")
        if physical:
            from hn_patrol.corridor import strip_aligned as aligned
            check(aligned(campus, p, p["pose"]) and not report["missed"] and
                  [(v["name"], v["result"]) for v in report["visits"]] == [("W1","INCIDENT"),("HOME","ARRIVED")],
                  "unsupported re-entry or skipped inspection")
    if physical:
        keys = "WSADZX" if case == "pilot" else "W"
        check([e["key"] for e in trial["keys"]] == ["Key"+k for k in keys]
              and len(by_kind["REJOIN_REQUIRED"]) == len(keys)
              and all(e["stale"] == "TELEOP_GENERATION" for e in trial["keys"]), "missing control transition")
    return dict(run_id=run["id"], outcome=run["status"], approvals=len(approvals))


def verify(folder, root, data, binary):
    from campus_runtime import HASHES, SOURCE
    from sim_bundle import replay_bundle
    replay_bundle(root, binary, folder, m33=True)
    directory = folder/"campus_v3"
    check((directory/"SOURCE_COMMIT").read_text().strip() == SOURCE and all(
        hashlib.sha256((directory/k).read_bytes()).hexdigest() == v for k, v in HASHES.items()), "campus mismatch")
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    trial = json.loads((folder/"m33.json").read_text())
    case = trial["case"]
    check(case in ("pilot", "freeze", "disconnect", "corridor") and case == folder.name, "wrong scenario")
    result = approvals(trial, campus)
    if case == "corridor":
        from audits.pilot_path_audit import mutation_checks, verify_path
        result.update(verify_path(trial, campus))
        result["rejected_mutations"] = mutation_checks(trial, campus)
        result["telemetry"] = telemetry(trial["polls"])
    else:
        from audits.pilot_physics import verify_physics
        with (folder/"ticks.jsonl").open() as stream:
            rows = [json.loads(row) for row in stream]
        result["telemetry"] = telemetry(trial["polls"], rows)
        result["optics"] = optics(rows, trial, campus.station)
        result["matched_poses"] = check_estimates(folder, trial["report"])
        result.update(verify_physics(folder, root, data, binary, trial, campus))
    result.update(case=case, simulation_only=True, policy_approved=False, hardware_approved=False,
                  robot_count=1, physical_sim=case != "corridor", map_version=campus.version)
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    for arg in ("root", "data", "bridge"):
        cli.add_argument("--"+arg, type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    result = verify(args.folder, args.root, args.data, args.bridge)
    (args.folder/"audit.json").write_text(json.dumps(result, allow_nan=False, indent=2)+"\n")
    print("PASS M33", result["case"], result["outcome"], result["telemetry"]["polls"], "observations")

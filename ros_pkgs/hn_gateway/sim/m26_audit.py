#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify a recorded M26 trial with another firmware build, without starting ROS."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from campus_runtime import HASHES, SOURCE
from gait_assets import SCENE
from hn_patrol.control import state_window
from hn_patrol.inspection import verify_inspection
from hn_patrol.perception import Perception
from hn_patrol.route import BODY_RADIUS, CampusMap
from integrated_plant import PhysicalSensors, route, source
from m23_audit import metrics, outside_limits
from m23_loop import bridge
from m23_wire_audit import audit
from m23_world import STEP
from m231_stop import Scenario, observer_input
from m25_audit import check_estimates
from m26_http_trial import CASES
from m26_loop import BOARD, Drive
from m271_support import Catch, audit_catch
from sensor_plant import dock_prior
from sensor_replay import _motion, check


def observes_stop(trial):
    # Archived M26 and M27 trials predate the independent operator observation.
    return (trial["case"] == "crc_support" or "denied_after_observation" in trial or
            any("stop_observation" in s for s in trial["samples"]))


def check_web(data, campus, folder, owners):
    case = data["case"]
    report, polls = data["report"], data["samples"]
    run, events = report["run"], report["events"]
    meta = run["provenance"]
    normal = case == "patrol"
    check(data["passed"] and data["mode"] == meta["mode"] == "SIM"
          and meta["firmware"] == "hn_control-R7-SIM" and meta["joint_feedback"] == "IF12_GO_SIM_12"
          and meta["control"] == "M26-MuJoCo-Campus-v3" + ("+M27.1-Catch" if case == "crc_support" else "")
          and meta["robot"] == "HYPER-v1"
          and meta["map_version"] == campus.version and meta["campus"]["ready"]
          and meta["inspection"] == "SIM_PANEL", "wrong experiment")
    check(run["attempt"] == 1 and run["reason"] == CASES[case]
          and run["status"] == ("SUCCEEDED" if normal else "HELD")
          and report["segments"] == campus.route(route(campus)), "wrong route or outcome")
    check(all(item["run_id"] == run["id"] for item in (*events, *report["visits"], *report["samples"])),
          "foreign evidence")
    nav = [e["detail"] for e in events if e["kind"] == "NAV2"]
    check([[e["generation"], e["identity"][0], e["identity"][2]] for e in nav if e["event"] == "FollowPath"]
          == [[g, *key] for g, key in owners.items()] and all(e["identity"][1] == run["id"] for e in nav),
          "missing motion or generation mismatch")
    check([s["name"] for s in polls] == ["ready", "moving"] +
          (["inspection", "reverse", "end"] if normal else ["held", "blocked", "held-final"]),
          "operator sample missing")
    check(all(s["run_id"] == (None if s["name"] in ("ready", "end") else run["id"]) for s in polls),
          "foreign operator sample")
    check(polls[0]["motion_stopped"] and polls[1]["physics"]["state"] == "WALKING" and
          polls[1]["physics"]["feedback_axes"] == 12, "incomplete live feedback")
    if normal:
        check([(v["name"], v["result"]) for v in report["visits"]] == [("W1", "INCIDENT"), ("HOME", "ARRIVED")]
              and not report["missed"] and [e["name"] for e in nav if e["event"] == "succeeded"] == ["W1", "HOME"]
              and polls[2]["motion_stopped"] and polls[3]["command"][0] < 0
              and polls[4]["motion_stopped"], "unfinished physical patrol")
        event, = [e for e in events if e["kind"] == "INCIDENT"]
        record = verify_inspection(event, report["visits"][0])
        check(record["reason"] == "LIT" and event["ack_by"] == "M26 SIM"
              and event["note"] == "모의 경고등 확인" and event["ack_at"] >= event["at"], "missing alert")
    else:
        check(data["denied"] == "SIM_RESTART_REQUIRED" and not report["visits"]
              and any(e["event"] == "canceled" for e in nav)
              and all(s["queue"] == s["phase"] == "HELD" and not any(s["command"])
                      and s["reason"] == CASES[case] and s["motion_stopped"] == (CASES[case] != "MOTOR_CRC")
                      for s in polls[-2:]), "guarded stop or restart mismatch")
        if CASES[case] == "MOTOR_CRC" and observes_stop(data):
            obs = polls[-1].get("stop_observation")
            check(obs and data.get("denied_after_observation") == "SIM_RESTART_REQUIRED" and
                  obs["state"] == ("SUPPORTED" if case == "crc_support" else "UNSAFE") and
                  not obs["restart_allowed"] and polls[-1]["physics"]["feedback_axes"] == 0,
                  "observer treated as motion authority")
    return check_estimates(folder, report)


def verify(folder, root, data, binary):
    directory = folder / "campus_v3"
    check((directory/"SOURCE_COMMIT").read_text().strip() == SOURCE and all(
        hashlib.sha256((directory/name).read_bytes()).hexdigest() == digest for name, digest in HASHES.items()),
        "unexpected campus map")
    check(json.loads((folder/"source.json").read_text()) == source(root, data), "model or simulation version")
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    trial = json.loads((folder/"m26.json").read_text())
    case, run = trial["case"], trial["report"]["run"]
    check(case in CASES, "unknown trial")
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        wire = [json.loads(line) for line in f]
    crc = CASES[case] == "MOTOR_CRC"
    observe = observes_stop(trial)
    catch = Catch() if case == "crc_support" else None
    counts = audit(wire, BOARD, "crc" if crc else case)
    instrumented, owners, errors = [], {}, []
    estimator = Perception(campus, dock_prior(campus), bidirectional=True)
    sensor = PhysicalSensors(campus, case)
    previous = campus.station
    gap = None
    observed = stop = None
    moved = slower = reverse = scans = 0
    with bridge(binary, BOARD, instrumented) as call, (folder/"ticks.jsonl").open() as f:
        drive = Drive(root, data/SCENE, campus.station, call, crc=crc, catch=catch)
        for step, line in enumerate(f, 1):
            row = json.loads(line)
            intent, cmd, t = row["intent"], row["applied"], step/50
            before = estimator.status(t)
            check(row["step"] == step and before == row["before"], "missing tick or changed decision")
            _motion(row, before, owners, 1)
            if any(cmd):
                now, _, expires = row["lease"]
                use = row["window_ns"]
                limit = row["limit_ms"]
                check(not observed and not stop and intent["run"] == run["id"] and now <= use/1e6
                      and state_window(row["source_ms"], use) and limit <= min(expires, intent["deadline_ms"])
                      and row["ttl_ms"] == min(40, limit - math.ceil(use/1e6)), "invalid handoff")
                check((cmd[0] > 0 and not reverse and len(owners) == 1)
                      or (cmd[0] < 0 and len(owners) == 2 and case == "patrol"), "wrong direction")
                moved += 1
                slower += int(before["speed_scale"] < 1.)
                reverse += int(cmd[0] < 0)
            drive.step(tuple(cmd), row["generation"], row["terminal"], row["ttl_ms"], before["speed_scale"])
            check(drive.status() == row["physics"] and list(drive.command) == cmd, "changed firmware or support")
            if observe or "stop_observation" in row:
                check(row.get("stop_observation") == drive.stop_observation(), "changed stop observation")
            check(not row["stopped"] or (drive.still and row["guard_stopped"]), "false stop report")
            if drive.event and stop is None:
                stop = step
            twist, scan = sensor.read(drive)
            check(row["twist"] == list(twist) and row["scan"] == (None if scan is None else scan.tolist())
                  and row["truth"] == sensor.pose.tolist()
                  and row["pedestrian"] == (None if sensor.actor is None else sensor.actor.tolist()),
                  "mismatched body or sensor data")
            scans += int(scan is not None)
            pose = estimator.measure(t, twist, scan)
            status = estimator.status(t)
            check(row["estimated"] == pose and row["sensors"] == status, "sensor localization mismatch")
            if status["latched"]:
                check(status["reason"] == CASES[case], "wrong sensor fault")
                observed = observed or step
            xy = sensor.pose[:2].tolist()
            check(campus.free(*xy) and campus._clear(previous, xy) and campus.free(*pose[:2]), "outside road")
            previous = xy
            if sensor.actor is not None:
                current = math.dist(xy, sensor.actor)-BODY_RADIUS-.22
                gap = min(current, gap) if gap is not None else current
                check(gap >= .10, "unsafe pedestrian clearance")
            errors.append(math.dist(pose[:2], xy))
        check(moved and scans and stop and drive.now-drive.event == 5_000_000, "incomplete 5 s stop trace")
        check(instrumented == wire, "firmware replay mismatch")
        trace = drive.world.trace()
        with np.load(folder/"physics.npz", allow_pickle=False) as recorded:
            check(set(recorded.files) == set(trace) and all(np.array_equal(recorded[k], v)
                  for k, v in trace.items()), "physics replay mismatch")
        check(call("tick", drive.now)["ok"], "end tick")
        outcome = call("assess", drive.now, observer_input(trace, drive.event, drive.halt, Scenario()))
    stats = metrics(trace, drive.event, drive.world.targets)
    supported = case != "crc"
    # The C monitor latches UNSAFE on the first hazardous grid interval.
    # The independent trace still contains all five seconds after that fault.
    hazard = outside_limits(trace) | trace["trunk_contact"] | trace["internal"]
    samples = 4001
    if hazard.any():
        first = int(trace["us"][np.flatnonzero(hazard)[0]])
        samples = 1 + max(0, (first - drive.event + STEP-1)//STEP)
    check(outcome["ok"] and outcome["samples"] == samples and
          outcome["state"] == ("SUPPORTED" if supported else "UNSAFE") and
          stats["supported_stop"] == supported and stats["trunk_contact"] != supported and
          row["stopped"] == (not crc) and outcome["fault_latched"] == crc, "physical verdict mismatch")
    if crc:
        check(drive.halt and drive.halt["stop"] == 12 and counts["go_brake"] == 12
              and counts["crc_errors"] == 1 and not outcome["eligible"] and not outcome["rebound"]
              and outcome["state"] == drive.stop_observation()["state"], "CRC failure not contained")
        if observe:
            check(trial["samples"][-1].get("stop_observation") == drive.stop_observation(),
                  "operator evidence disagrees with independent observation")
        if catch:
            stats["passive_model"] = audit_catch(trace, drive.halt["us"], catch)
    if case in ("crossing", "scan"):
        check(observed and stop in (observed, observed+1), "late sensor response")
    if case == "crossing":
        check(slower and gap is not None, "crossing missing")
    endpoint = math.dist(campus.station, previous)
    check(case != "patrol" or (reverse and endpoint <= .2), "failed physical return")
    rms = math.sqrt(sum(x*x for x in errors)/step)
    check(rms <= .10 and max(errors) <= .15, "excessive localization error")
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, robots=1, case=case,
                board=BOARD, run_id=run["id"], outcome=run["status"], fault=run["reason"], steps=step,
                scans=scans, moving_steps=moved, stride_reduced_steps=slower, reverse_steps=reverse,
                stop_step=stop, detected_step=observed, min_gap_m=gap, endpoint_m=endpoint,
                rms_position_m=rms, max_position_m=max(errors), wire=counts, metrics=stats, observer=outcome,
                matched_poses=check_web(trial, campus, folder, owners))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--data", type=Path, default=Path.home()/"hypernova-data")
    cli.add_argument("--bridge", type=Path, required=True)
    args = cli.parse_args()
    result = verify(args.folder, args.root, args.data, args.bridge)
    (args.folder/"audit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PASS M26 record/replay", result["case"], result["outcome"], result["observer"]["state"])

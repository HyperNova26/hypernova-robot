#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay a complete M32 SIM session using one independent firmware process."""
import argparse
from collections import deque
import gzip
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from hn_patrol.control import CONTROL_MS, STATE_VALID_MS, state_window
from hn_patrol.engine import length
from hn_patrol.inspection import verify_inspection
from hn_patrol.perception import Perception
from hn_patrol.route import BODY_RADIUS, CampusMap
from trials.exception_http_trial import EXCEPTIONS, HOLDS
from sim_models.sensor_plant import dock_prior
from sim_records.sensor_replay import _motion, _resume, check

FAULTS = {"mid": "RESUME_REQUIRED", "blocked": "INTERVENTION", "crc": "MOTOR_CRC"}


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


def check_charge(report, stall, *, mid=False):
    charge, = report["charges"]
    events = report["events"]
    required = .10 + .002 * sum(length(s["path"]) + int(s["inspect"]) for s in report["segments"])
    check(charge["kind"] == ("MID" if mid else "PRE") and charge["pack"] == "sim-6s"
          and charge["initial_soc"] < required and abs(charge["required_soc"] - required) < 1.e-9
          and sum(e["kind"] == "CHARGE_INSERTED" for e in events) == 1, "invalid charge plan")
    check(report["run"]["started_at"] <= charge["created_at"] <= charge["docked_at"] <= charge["started_at"]
          <= charge["ended_at"] <= charge["separated_at"], "charge timeline")
    goals = [e["at"] for e in events if e["kind"] == "GOAL"]
    if mid:
        check(len(goals) == 2 and goals[0] < charge["created_at"] <= goals[1] < charge["docked_at"]
              and .10 < charge["initial_soc"] <= .103001 and charge["final_soc"] >= required
              and events[-1]["kind"] == "HELD", "missing mid-run detour or approval hold")
    elif stall:
        check(not goals and not report["visits"] and charge["final_soc"] <= charge["initial_soc"] + 1.e-6
              and charge["ended_at"] - charge["started_at"] >= 5.
              and events[-1]["kind"] == "CHARGE_RELEASED_HELD", "stalled charger advanced mission")
    else:
        check(len(goals) == 2 and goals[0] > charge["separated_at"] and charge["final_soc"] >= required,
              "left before charge and detachment")
    return charge["item_id"]


class Pack:
    """Recompute the meter from odometry, completed inspections and dock current."""

    def __init__(self, case, runs, charge_id):
        self.case, self.runs, self.charge_id = case, runs, charge_id
        self.soc = .109 if case in ("complete", "stall") else .55
        self.charged = 0
        self.separated = False
        self.inspections = []
        self.first = self.injected = None
        self.published = set()

    def tick(self, row, previous, distance):
        intent = row["intent"]
        if any(row["applied"]) and self.first is None:
            self.first = row["step"]
        # Model the single scripted pack loss, then continue the distance meter.
        drop = self.case in ("blocked", "mid") and self.first is not None and row["step"] == self.first + 75
        check(row.get("injected_soc") == (.103 if drop else None), "unexpected SOC injection")
        if drop:
            self.injected, self.soc = row["step"], .103
        check(row.get("station_available", True) == (self.case != "blocked" or self.injected is None),
              "wrong station availability")
        if not intent:
            check(not row["docked"] and not row["charging"], "contact before admission")
            return
        run = intent["run"]
        if row["charge_id"] or row["docked"] or row["charging"]:
            check(self.charge_id and self.charge_id == row["charge_id"] and run == self.runs[-1]
                  and (not any(row["applied"]) or (self.case == "mid" and self.injected and not self.charged))
                  and (not self.separated or (self.case == "stall" and intent["phase"] == "HELD"
                       and not row["charging"] and not row["docked"])), "unexpected charge or motion")
        if row["docked"]:
            check(row["physics"]["stopped"] and distance <= .2, "docked outside station or in motion")
        self.soc -= .002 * math.hypot(*row["twist"][:2]) / 50
        if row["charging"]:
            check(row["docked"] and intent["phase"] == "CHARGING", "charging without contact")
            self.charged += 1
            if self.case != "stall":
                self.soc = min(1., self.soc + .01)
        elif self.charged and not row["docked"]:
            self.separated = True
        if len(self.runs) > 1 and run == self.runs[1] and any(row["applied"]):
            check(self.case == "complete" and self.separated, "second departure before release")
        # The gateway debits a completed inspection between two simulation ticks.
        if self.soc - row["soc"] > .001:
            check(previous and previous["intent"]["phase"] == "INSPECT" and previous["stopped"]
                  and previous["intent"]["run"] == run, "inspection debit without a stop")
            self.inspections.append(run)
            self.soc -= .002
        check(.10 <= row["soc"] <= 1. and abs(self.soc - row["soc"]) < 1.e-7, "pack discontinuity or reserve")
        # World publishes BatteryState.percentage as float32 every third tick.
        if row["step"] % 3 == 1:
            self.published.add(float(np.float32(row["soc"])))

    def check_reports(self, reports, *, inspection_runs=None):
        if inspection_runs is None:
            inspection_runs = [r["run"]["id"] for r in reports if r["visits"]]
        check(self.inspections == inspection_runs
              and self.separated == bool(self.charge_id) and bool(self.injected) == (self.case in ("mid", "blocked")),
              "missing inspection, injection or undock")
        for report in reports:
            run = report["run"]
            check(all(s["soc"] in self.published for s in report["samples"])
                  and run["initial_soc"] in self.published
                  and (run["final_soc"] is None if run["status"] == "HELD" else run["final_soc"] in self.published)
                  and all(c["initial_soc"] in self.published and c["final_soc"] in self.published
                          for c in report["charges"]), "unpublished report SOC")


def check_reports(trial, campus, folder):
    from sim_scenarios.mission_routes import route

    case, reports, jobs = trial["case"], trial["reports"], trial["queue"]
    multi = case in ("complete", "stall")
    check(trial["passed"] and trial["mode"] == "SIM" and case in ("complete", "stall", "crossing", "handoff", *FAULTS)
          and len(jobs) == (1 if case in ("crossing", "handoff") else 2)
          and len(reports) == 1 + multi and bool(reports[0]["charges"]) == (case == "mid"),
          "wrong scenario or job count")
    if len(jobs) == 2:
        check(jobs[0]["id"] != jobs[1]["id"] and jobs[0]["route_id"] != jobs[1]["route_id"]
              and jobs[1]["scheduled_at"] - jobs[0]["scheduled_at"] == 5, "wrong job schedule")
    runs, owners, poses = [], {}, 0
    for i, report in enumerate(reports):
        run, events, visits = report["run"], report["events"], report["visits"]
        proof, job = run["provenance"], jobs[i]
        check(proof["mode"] == "SIM" and proof["firmware"] == "hn_control-R7-SIM"
              and proof["control"] == "M32-MuJoCo-Campus-v3" and proof["joint_feedback"] == "IF12_GO_SIM_12"
              and proof["robot"] == "HYPER-v1" and proof["map_version"] == campus.version and proof["campus"]["ready"]
              and proof["pack"] == "sim-6s" and proof["inspection"] == "SIM_PANEL"
              and proof["parameters"] == dict(per_m=.002, per_inspection=.002, version="sim-distance-v1"),
              "wrong experiment")
        reason = "CHARGE_STALLED" if i and case == "stall" else FAULTS.get(case, "")
        check(job["kind"] == "PATROL" and job["status"] == "PENDING"
              and (job["id"], job["route_id"], job["name"]) == (run["item_id"], run["route_id"], run["name"])
              and run["id"] not in runs and run["started_at"] >= job["scheduled_at"]
              and run["reason"] == reason and run["status"] == ("HELD" if reason else "SUCCEEDED")
              and run["attempt"] == 1 + (case in ("crossing", "handoff"))
              and report["segments"] == campus.route(route(campus, i)), "wrong route, owner or outcome")
        runs.append(run["id"])
        check(events[0]["kind"] == "SELECTED" and all(x["run_id"] == run["id"]
              for x in (*events, *visits, *report["samples"], *report["charges"])), "foreign evidence")
        poses += check_estimates(folder, report)
        check(math.isclose(length(report["trajectory"]), report["distance_m"], abs_tol=1.e-8)
              and all(.10 <= s["soc"] <= 1. for s in report["samples"]), "trajectory or reserve mismatch")
        nav = [e["detail"] for e in events if e["kind"] == "NAV2"]
        arrivals = ["CHARGER"] if case == "mid" else [v["name"] for v in visits]
        goals = [e["detail"]["goal"] for e in events if e["kind"] == "GOAL"]
        expected = [f"W{i+1}"] * run["attempt"] + ["HOME"]
        if reason:
            expected = [] if case == "stall" else ["W1", *arrivals]
        check([g["name"] for g in goals] == expected and
              [(e["identity"], e["name"]) for e in nav if e["event"] == "FollowPath"] ==
              [([g["id"], run["id"], g["attempt"]], g["name"]) for g in goals],
              "unexpected or unassigned Nav2 goal")
        check(all(e["identity"][1] == run["id"] for e in nav) and
              [e["name"] for e in nav if e["event"] == "succeeded"] == arrivals,
              "Nav2 arrival mismatch")
        for e in nav:
            if e["event"] == "FollowPath":
                g = e["generation"]
                check(g not in owners, "generation reused")
                owners[g] = (e["identity"], e["name"])
        check(sum(e["kind"] == "REACTIVATED" for e in events) == run["attempt"]-1, "unexpected reactivation")
        hold = {"crossing": "OBSTACLE_BLOCKED", "handoff": "PAUSED"}.get(case, reason)
        check([e["detail"]["reason"] for e in events if e["kind"] == "HELD"] == ([hold] if hold else []),
              "wrong hold history")
        if case in ("crossing", "handoff", *FAULTS):
            check(any(e["event"] == "canceled" for e in nav), "missing Nav2 cancellation")
        if reason:
            check(not visits, "advanced after fault")
            continue
        result, expected = ("NORMAL", "DARK") if i else ("INCIDENT", "LIT")
        check([(v["name"], v["result"]) for v in visits] == [(f"W{i+1}", result), ("HOME", "ARRIVED")]
              and not report["missed"] and events[-1]["kind"] == "FINISHED"
              and events[-1]["detail"]["measured_stop"], "incomplete patrol")
        event, = [e for e in events if e["kind"] in ("NORMAL", "INCIDENT", "UNKNOWN")]
        record = verify_inspection(event, visits[0])
        check(record["attempt"] == run["attempt"] and record["reason"] == expected, "incorrect panel evidence")
        if not i:
            check(event["ack_by"] == "M32 SIM" and event["note"] == "모의 점검 확인"
                  and event["ack_at"] >= event["at"], "unacknowledged incident")
    charge_id = check_charge(reports[0], False, mid=True) if case == "mid" else None
    if multi:
        a, b = (r["run"] for r in reports)
        check(a["ended_at"] <= b["started_at"] and abs(a["final_soc"]-b["initial_soc"]) < 1.e-5,
              "jobs overlap or battery changed")
        charge_id = check_charge(reports[1], case == "stall")
    return runs, owners, poses, Pack(case, runs, charge_id)


def check_web(trial, runs):
    case, samples = trial["case"], trial["samples"]
    names = ["ready", "moving"]
    if case == "early":
        names += ["paused", "reverse", "end"]
    elif case in HOLDS:
        names += ["held", "held-still", "held-final"]
    elif case in ("mid", "blocked"):
        if case == "mid":
            names += ["brake", "charger"]
        names += ["held", "held-final"]
    elif case == "crc":
        names += ["held", "blocked", "held-final"]
    else:
        if case == "crossing":
            names += ["held", "cleared", "held-still", "resumed"]
        if case == "handoff":
            names += ["paused", "manual", "released", "resumed"]
        names += ["inspection", "reverse"]
        if case == "complete":
            names += ["second", "inspection-2", "reverse-2"]
        if case == "stall":
            names += ["stalled"]
        names += ["end"]
    check([s["name"] for s in samples] == names and trial["final"] == samples[-1], "operator sample missing")
    polls, clocks = {}, []
    for s in samples:
        name, clock = s["name"], s["nav"]["clock_s"]
        clocks.append(clock)
        polls.setdefault(round(clock*50), []).append(s)
        owner = (None if name == "ready" or (name == "end" and case != "stall") else
                 runs[-1] if name in ("second", "inspection-2", "reverse-2", "stalled", "end") else runs[0])
        check(s["run_id"] == owner and not s["docked"] and not s["charging"], "wrong operator state")
        if name in ("moving", "resumed", "second"):
            check(s["phase"] == "NAV" and s["physics"]["state"] == "WALKING" and s["physics"]["feedback_axes"] == 12,
                  "incomplete live feedback")
        if name in ("ready", "cleared", "held-still", "paused", "released", "stalled", "end") or name.startswith("inspection"):
            check(s["motion_stopped"] and not any(s["command"]), "missing operator stop confirmation")
        if name.startswith("reverse"):
            check(s["command"][0] < 0, "missing return motion")
        if name in ("held", "cleared", "held-still", "blocked", "held-final", "stalled", "paused", "manual", "released"):
            check(s["queue"] == s["phase"] == "HELD", "unexpected restart")
    check(clocks == sorted(clocks), "operator clock rollback")
    final, pending = trial["final"], trial["pending"]
    if case in EXCEPTIONS:
        check(final["phase"] == final["queue"] == "HELD" and not any(final["command"])
              and final["motion_stopped"] and not final["nav"]["active"]
              and final["reason"] == trial["reports"][0]["run"]["reason"], "invalid final hold")
    elif case in FAULTS:
        check([j["status"] for j in pending] == ["HELD", "PENDING"] and final["reason"] == FAULTS[case]
              and pending[1] == trial["queue"][1] and pending[0]["id"] == trial["queue"][0]["id"]
              and final["now"] >= pending[1]["scheduled_at"] and not any(final["command"]),
              "queued job started or hold ended before scheduled start")
        if case == "crc":
            check(trial["denied"] == trial["denied_after_observation"] == "SIM_RESTART_REQUIRED"
                  and all(s["reason"] == "MOTOR_CRC" and not s["motion_stopped"] and not s["physics"]["feedback_axes"]
                          and not any(s["command"]) and not s["stop_observation"]["restart_allowed"]
                          and s["stop_observation"]["state"] == "UNSAFE" for s in samples[-2:]),
                  "observer treated as motion authority")
        else:
            check(final["motion_stopped"] and not final["nav"]["active"]
                  and final["station_available"] == (case == "mid"), "unexpected station or stop state")
            if case == "mid":
                check(samples[2]["phase"] == "BRAKE" and samples[3]["nav"]["goal"] == "CHARGER"
                      and samples[3]["command"][0] < 0, "missing charger return")
    elif case == "stall":
        check(final["reason"] == "CHARGE_STALLED" and final["phase"] == final["queue"] == "HELD"
              and any(j["id"] == trial["queue"][1]["id"] and j["status"] == "HELD" for j in pending),
              "stalled job not held")
    else:
        check(not pending and final["phase"] == "IDLE", "unfinished queue")
    if case == "crossing":
        check(trial["denied"] == "OBSTACLE_BLOCKED" and
              all(s["reason"] == trial["denied"] and s["sensors"]["latched"] and s["sensors"]["ready"]
                  and s["sensors"]["clear_s"] >= .5 for s in samples[3:5]), "early obstacle release")
    if case == "handoff":
        check(trial["denied"] == "MANUAL_NOT_HELD" and trial["stale_press"] == "TELEOP_GENERATION"
              and samples[3]["command"][0] > .4 and samples[3]["teleop"]["active"]
              and not samples[4]["teleop"]["active"], "manual interlock bypass")
    return polls


def handoff(row, before, owners, seen, attempt, manual_generation, *, m35=False, manual_scale=1.):
    """Check command ownership, source timestamps and the original application lease."""
    intent, cmd, gen = row["intent"], row["applied"], row["generation"]
    if row["manual"] and any(cmd):
        now, issued, expires = row["lease"]
        check(before["ready"] and not before["latched"] and not before["reason"] and before["speed_scale"] == manual_scale
              and intent["connected"] and not intent["canceling"] and intent["phase"] == intent["queue"] == "HELD"
              and not intent["goal"] and not intent["selected"] and intent["attempt"] == attempt == 1
              and 0 < gen == manual_generation == row["manual"] == intent["generation"] and gen not in owners
              and 0 < issued <= now < expires and 0 < expires-issued <= 80
              and row["limit_ms"] <= row["manual_until_ms"] and row["manual_candidate"] == [.45, 0., 0.]
              and 0 < manual_scale <= 1. and cmd == [v*manual_scale for v in row["authorized"]]
              and abs(row["authorized"][0]-.45) < 1.e-6 and cmd[1:] == [0., 0.],
              "unauthorized teleoperation")
    else:
        _motion(row, before, seen, attempt)
        if any(cmd):
            check(gen in owners and owners[gen][0] == [intent["goal"], intent["run"], attempt]
                  and bool(row["charge_id"]) == (owners[gen][1] == "CHARGER")
                  and (not cmd[0] or (cmd[0] < 0) == (owners[gen][1] in ("HOME", "CHARGER", "EARLY_RETURN"))),
                  "unapproved goal or direction")
    if any(cmd):
        now, _, expires = row["lease"]
        use, limit = row["window_ns"], row["limit_ms"]
        if m35:
            from audits.policy_replay import budget
            ttl = budget(row)
        else:
            ttl = min(40, limit - math.ceil(use/1.e6))
        check(not row["terminal"] and not row["charging"] and not row["docked"] and not (row["manual"] and row["charge_id"])
              and now <= use/1.e6 and state_window(row["source_ms"], use)
              and limit <= min(expires, intent["deadline_ms"])
              and 23 <= row["ttl_ms"] == ttl, "invalid handoff")


def verify(folder, root, data, binary, *, m35=False):
    from campus_runtime import HASHES, SOURCE
    from gait_assets import SCENE
    from sim_models.integrated_plant import PhysicalSensors, source
    from motor_audit import metrics, outside_limits
    from motor_loop import bridge
    from wire_audit import audit
    from robot_world import STEP
    from stop_scenario import Scenario, observer_input
    from drive_loop import BOARD, Drive
    from steering_gait import SteeringTrot

    directory = folder / "campus_v3"
    check((directory/"SOURCE_COMMIT").read_text().strip() == SOURCE and all(
        hashlib.sha256((directory/name).read_bytes()).hexdigest() == digest for name, digest in HASHES.items()),
        "unexpected campus map")
    recorded_source = json.loads((folder/"source.json").read_text())
    if m35:
        from audits.policy_replay import PolicyReplay
        from policy_drive import PolicyDrive
        replay = PolicyReplay(recorded_source.pop("guard_run_id"))
    check(recorded_source == source(root, data), "model or simulation version")
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    x, y = campus.station
    entry_u, entry_v = campus.world_to_pixel((x+.15, y))
    trial = json.loads((folder/"m32.json").read_text())
    case = trial["case"]
    if case in EXCEPTIONS:
        from audits.exception_checks import evidence
        runs, owners, poses = evidence(trial, campus, folder)
        pack = Pack(case, runs, None)
    else:
        runs, owners, poses, pack = check_reports(trial, campus, folder)
    polls = check_web(trial, runs)
    crc = case == "crc"
    manual_gen = trial["samples"][3]["nav"]["generation"] if case == "handoff" else None
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        wire = [json.loads(line) for line in f]
    counts = audit(wire, BOARD, "crc" if crc else "nominal")
    instrumented, seen, errors, active = [], {}, [], []
    estimator = Perception(campus, dock_prior(campus), bidirectional=True)
    sensor = PhysicalSensors(campus, case)
    previous = campus.station
    prior = gap = observed = stop = resumed = None
    frozen = lost = reconnected = short_lease = None
    moved = slower = reverse = scans = last_time = last_gen = manual = 0
    max_yaw = max_wz = 0.
    recent = deque(maxlen=STATE_VALID_MS//CONTROL_MS)
    with bridge(binary, BOARD, instrumented) as call, (folder/"ticks.jsonl").open() as f:
        if m35:
            drive = PolicyDrive(root, data/SCENE, campus.station, call, crc=crc)
        else:
            drive = Drive(root, data/SCENE, campus.station, call, crc=crc, policy=SteeringTrot())
        for step, line in enumerate(f, 1):
            row = json.loads(line)
            intent, cmd, t = row["intent"], row["applied"], step/50
            if intent:
                now = row["lease"][0]
                check(now > last_time and intent["generation"] >= last_gen, "clock or generation rollback")
                last_time, last_gen = now, intent["generation"]
                if intent["run"]:
                    if not active or active[-1] != intent["run"]:
                        active.append(intent["run"])
                    check(runs[:len(active)] == active and row["item"] == trial["queue"][len(active)-1]["id"],
                          "out of order or foreign job")
            else:
                check(not last_time, "driver disappeared")
            if case == "blocked" and (pack.injected or row["injected_soc"] is not None):
                # Independent evidence that the exclusion lies between the
                # estimated centre and the station, before any return grant.
                u, v = campus.world_to_pixel(prior["estimated"][:2])
                check(row["closed_cell"] == [entry_u, entry_v] and u > entry_u
                      and abs(v-entry_v) <= 6 and campus.world_to_pixel(campus.station)[0] < entry_u
                      and trial["denied"] == "INTERVENTION", "unproven return obstruction")
            else:
                check(row["closed_cell"] is None, "unexpected return obstruction")
            if prior and prior["sensors"]["latched"] and not row["before"]["reason"]:
                check(case == "crossing" and not resumed, "unexpected sensor release")
                _resume(prior, row, estimator, (step-1)/50)
                resumed = step
            if case == "handoff" and intent and intent["attempt"] == 2 and not resumed:
                check(manual and prior["stopped"] and prior["intent"]["phase"] == "HELD"
                      and not prior["manual"] and intent["queue"] == "ARMED", "unsafe manual release")
                resumed = step
            if case == "early" and intent and intent["attempt"] == 2 and not resumed:
                check(prior["stopped"] and prior["intent"]["phase"] == "HELD" and
                      prior["reason"] == "PAUSED" and intent["queue"] == "ARMED", "moving reversal")
                resumed = step
            if case == "disconnect" and intent and intent["run"]:
                if not intent["connected"] and not lost:
                    lost = step
                elif lost and intent["connected"] and not reconnected:
                    reconnected = step
                if row["limit_ms"] and not any(cmd):
                    check(not short_lease and row["terminal"] and any(row["authorized"])
                          and row["limit_ms"] <= min(row["lease"][2], intent["deadline_ms"])
                          and intent["deadline_ms"]-math.ceil(row["window_ns"]/1e6) < 23,
                          "spurious expiry before owner loss")
                    short_lease = step
            before = estimator.status(t)
            check(row["step"] == step and before == row["before"], "missing tick or changed decision")
            handoff(row, before, owners, seen, 2 if resumed else 1, manual_gen, m35=m35)
            if any(cmd):
                check(not stop and (not observed or resumed), "motion during hold")
                moved += 1
                slower += int(before["speed_scale"] < 1.)
                reverse += int(cmd[0] < 0)
                manual += int(bool(row["manual"]))
                max_wz = max(max_wz, abs(cmd[2]))
            if m35:
                replay.cycle(drive, row, before)
            else:
                drive.step(tuple(cmd), row["generation"], row["terminal"], row["ttl_ms"], before["speed_scale"])
            check(drive.status() == row["physics"] and list(drive.command) == cmd, "changed firmware or support")
            check(row.get("stop_observation") == drive.stop_observation(), "changed stop observation")
            check(not row["stopped"] or (drive.still and row["guard_stopped"]), "false stop report")
            # HTTP gets M1 pose via DDS, up to one state validity window behind the local plant.
            recent.append(row)
            if case == "scan" and runs[0] in active:
                from audits.exception_checks import scan_pose
                frozen = scan_pose(row, recent, frozen)
            for s in polls.pop(step, ()):
                if case == "scan":
                    check(row["m1_pose"] == dict(xy=s["xy"], validity=s["pose_validity"])
                          and (frozen is None or (s["sensor_fresh"] is False and not s["nav"]["active"]
                               and not s["teleop"]["ready"] and s["phase"] == "HELD")),
                          "invalid pose displayed as usable")
                check(s["nav"]["clock_s"] == t and s["physics"] == row["physics"] and s["sensors"] == row["sensors"]
                      and s["stop_observation"] == drive.stop_observation()
                      and s.get("station_available", True) == row.get("station_available", True),
                      "operator feedback not from this trial")
                check(((frozen is not None and s["xy"] == frozen) or any(s["xy"] == a["estimated"][:2] for a in recent))
                      and any(abs(s["soc"]-a["soc"]) < 1.e-7 for a in recent)
                      and s["command"] == cmd and (not s["motion_stopped"] or drive.still),
                      "operator observation not from this trial")
            if drive.event and stop is None:
                stop = step
                exception_stop = ((case == "frame" and intent["phase"] == "HELD" and not intent["connected"])
                                  or (case == "scan" and before["reason"] == "SCAN_STALE" and before["latched"])
                                  or (case == "disconnect" and step in (short_lease, lost)))
                check(crc or (not any(cmd) and active == runs and (not intent["run"] or exception_stop or
                      (case in ("stall", "blocked", "mid") and intent["phase"] == "HELD"
                       and (case == "blocked" or pack.separated)))), "premature terminal stop")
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
                check(not resumed and ((case == "crossing" and status["reason"] == "OBSTACLE_BLOCKED")
                                       or (case == "scan" and status["reason"] == "SCAN_STALE")),
                      "wrong sensor fault")
                observed = observed or step
            pack.tick(row, prior, math.dist(campus.station, sensor.pose[:2]))
            prior = row
            max_yaw = max(max_yaw, abs(float(sensor.pose[2])))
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
        check(not polls and active == runs and list(seen) == list(owners)
              and counts["completed"] == drive.seq - int(crc) and counts["reports"] == drive.seq + 1,
              "incomplete owner or feedback trace")
        pack.check_reports(trial["reports"])
        check(not row["docked"] and not row["charging"], "charger still connected")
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
        check(trial["final"]["stop_observation"] == drive.stop_observation(), "operator verdict mismatch")
    if case == "crossing":
        check(slower and observed and resumed and gap is not None, "missing crossing or recovery")
    if case == "handoff":
        check(manual and resumed, "missing manual interruption")
    if case == "scan":
        check(observed and stop in (observed, observed+1) and not reverse, "unconfirmed scan expiry")
    if case == "disconnect":
        check(lost and reconnected and stop <= lost < reconnected and not reverse
              and bool(short_lease) == (trial["final"]["reason"] == "MOTION_LEASE_EXPIRED"),
              "operator link did not lapse or restart was not exercised")
    if case == "early":
        check(resumed and reverse, "no controlled change of direction")
    endpoint = math.dist(campus.station, previous)
    check(case in ("crc", "blocked", *HOLDS) or (reverse and endpoint <= .2), "failed physical return")
    check(case in (*FAULTS, *HOLDS) or (max_wz >= .05 and max_yaw >= .04), "no physical yaw response")
    rms = math.sqrt(sum(x*x for x in errors)/step)
    check(rms <= .10 and max(errors) <= .15, "excessive localization error")
    run = trial["reports"][-1]["run"]
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, robots=1, case=case,
                **(dict(policy=replay.summary(case, moved)) if m35 else {}),
                board=BOARD, run_ids=runs, outcome=run["status"], fault=run["reason"], steps=step,
                scans=scans, moving_steps=moved, stride_reduced_steps=slower, reverse_steps=reverse,
                manual_steps=manual, charged_steps=pack.charged, final_soc=pack.soc, resumed_step=resumed,
                injected_step=pack.injected,
                **(dict(disconnected_step=lost, reconnected_step=reconnected, expired_step=short_lease)
                   if case == "disconnect" else {}),
                max_yaw_rad=max_yaw, max_command_wz=max_wz, stop_step=stop, detected_step=observed,
                min_gap_m=gap, endpoint_m=endpoint, rms_position_m=rms, max_position_m=max(errors),
                wire=counts, metrics=stats, observer=outcome, matched_poses=poses)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--data", type=Path, default=Path.home()/"hypernova-data")
    cli.add_argument("--bridge", type=Path, required=True)
    cli.add_argument("--m35", action="store_true")
    args = cli.parse_args()
    from sim_bundle import replay_bundle
    replay_bundle(args.root, args.bridge, args.folder, m35=args.m35)
    result = verify(args.folder, args.root, args.data, args.bridge, m35=args.m35)
    (args.folder/"audit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PASS", "M35" if args.m35 else "M32", "record/replay", result["case"], result["outcome"], result["observer"]["state"])

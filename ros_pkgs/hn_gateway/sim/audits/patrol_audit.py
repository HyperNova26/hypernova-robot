#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Reconstruct the complete M36 patrol from the recorded draws and live receiver windows."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from hn_patrol.corridor import covered, distance
from hn_patrol.patrol_scan import ScanClosures
from hn_patrol.perception import Perception
from hn_patrol.route import BODY_RADIUS, CampusMap
from audits.mission_audit import Pack, handoff
from audits.pilot_audit import optics, telemetry
from audits.pilot_physics import _movements, check_view
from audits.policy_replay import PolicyReplay
from audits.patrol_reports import CLOSURE_LEG, events, validate
from sim_scenarios.patrol_routes import INITIAL_SOC
from sim_models.sensor_plant import dock_prior
from sim_records.sensor_replay import check


class PatrolTrace:
    """Match each walking interval to exactly one job, goal or camera operator."""
    def __init__(self, trial, owners, rows):
        self.runs = [r["run"]["id"] for r in trial["reports"]]
        self.jobs = {r["run"]["id"]: r["run"]["item_id"] for r in trial["reports"]}
        self.legs = {(r["run"]["id"], leg["name"]): leg["path"]
                     for r in trial["reports"] for leg in r["segments"]}
        self.goals = {g["goal"]: g for g in owners.values()}
        self.auto = {gen: ([g["goal"], g["run"], g["attempt"]], g["name"]) for gen, g in owners.items()}
        self.manual = {k["generation"]: k for k in trial["keys"]}
        self.motions = _movements(rows, self.manual, trial["case"])
        self.receipts, self.exposures, self.seen = {}, {}, {}
        self.active, self.margins = [], []
        self.clock = self.generation = self.moved = self.reverse = self.slow = self.viewed = 0
        self.resumed = self.last_leg = None
        for p in trial["polls"]:
            check(p["run"] in (None, *self.runs), "foreign telemetry")
            if p["generation"] in self.manual and p["run"] == self.runs[0]:
                self.receipts.setdefault((p["generation"], p["camera"]), p["end"])

    def command(self, campus, row, prior, before):
        step, intent = row["step"], row["intent"]
        if not intent:
            check(not self.clock and not any(row["applied"]), "driver disappeared or pre-admission motion")
            return None
        now, gen, run = row["lease"][0], intent["generation"], intent["run"]
        check(now > self.clock and gen >= self.generation, "clock or generation rollback")
        self.clock, self.generation = now, gen
        if run:
            if not self.active or self.active[-1] != run:
                self.active.append(run)
            check(self.runs[:len(self.active)] == self.active and self.jobs[run] == row["item"], "job mismatch")
        if intent["attempt"] == 2 and not self.resumed:
            check(self.margins and step > self.motions[-1]["stopped_step"] and prior["stopped"] and
                  not prior["manual"] and prior["intent"]["phase"] == "HELD" and intent["queue"] == "ARMED",
                  "auto resumed without a measured stop")
            self.resumed = step
        goal = self.goals[intent["selected"]] if intent["selected"] else None
        check(row["goal_name"] == (goal and goal["name"]), "different selected waypoint")
        sent = row["dispatched"]
        if goal:
            check(goal["run"] == run and goal["attempt"] == intent["attempt"], "foreign active goal")
            self.last_leg = self.legs[run, goal["name"]]
        if sent is not None:
            path = goal["path"]
            check(sent == path or (len(path) > 2 and math.dist(*path[:2]) <= .2 and
                  campus._clear(*path[:2]) and math.dist(path[1], path[-1]) > .2 and sent == path[1:]),
                  "unapproved Nav2 shortcut")
        key = row["manual"]
        if key:
            check(key in self.manual and not self.resumed and run == self.runs[0] and
                  self.manual[key]["start"] < step/50 <= self.manual[key]["end"] and
                  intent["phase"] == "HELD" and (prior["manual"] == key or prior["stopped"]), "manual overlap")
        handoff(row, before, self.auto, self.seen, intent["attempt"], next(iter(self.manual), None),
                m35=True, manual_scale=before["speed_scale"])
        if any(row["applied"]):
            check(row["authority"] == "ACTIVE" and row["guard"] == "READY" and
                  (key or (sent and self.auto[row["generation"]][0][1] == run)), "unowned motion")
            if key:
                self.margins.append(check_view(row, self.exposures, self.receipts))
                check(row["viewed"][0] >= self.viewed, "optical input rollback")
                self.viewed = row["viewed"][0]
            self.moved += 1
            self.reverse += int(row["applied"][0] < 0)
            self.slow += int(before["speed_scale"] < 1)
        if row["camera_step"] == step:
            self.exposures[step] = row["camera_ms"]
        return goal


class Field:
    """Re-create odometry, scan, closure and actual swept clearance independently."""
    def __init__(self, campus, trial):
        from sim_models.patrol_plant import CampusSensors
        self.campus, self.case = campus, trial["case"]
        self.sensor = CampusSensors(campus, self.case)
        self.estimator = Perception(campus, dock_prior(campus), bidirectional=True, independent_position=True)
        self.previous = campus.station
        self.errors, self.exclusions = [], []
        self.scanner = ScanClosures(campus)
        self.detected = self.added = self.gap = None
        self.scans = 0
        self.closure = events(trial["reports"][0], "EXCLUSIONS")

    def measure(self, row, drive, goal, leg):
        step, sensor, campus = row["step"], self.sensor, self.campus
        added = sensor.introduce(campus, self.case, goal and goal["name"], any(row["applied"]))
        check(added == row["post_added"] and row["exclusions"] == self.exclusions, "changed closure")
        if added:
            self.added = step
        twist, raw = sensor.read(drive)
        scan, position = sensor.sample(step/50, twist, raw)
        check(row["twist"] == list(twist) and row["scan"] == (None if scan is None else scan.tolist())
              and row["truth"] == sensor.pose.tolist()
              and row["pedestrian"] == (None if sensor.actor is None else sensor.actor.tolist()), "sensor mismatch")
        self.scans += int(scan is not None)
        pose = self.estimator.measure(step/50, twist, scan, position=position)
        check(row["estimated"] == pose and row["sensors"] == self.estimator.status(step/50)
              and not row["sensors"]["latched"], "localization mismatch or veto")
        change = self.scanner.observe(step/50, self.estimator, scan, goal and goal["path"], self.exclusions)
        check(row["closure_update"] == change, "unreproducible closure change")
        hit = change["added"][0] if change and change["added"] else None
        check(row["detection"] == hit, "unreproducible scan decision")
        if hit:
            self.detected = step
            self.exclusions = change["disks"]
            check(self.added and 0 <= step-self.added < 5 and self.exclusions == self.closure[0]["detail"]["obstacles"]
                  and math.dist(hit["disk"][:2], sensor.post[:2])+sensor.post[2] <= hit["disk"][2],
                  "unmeasured or late exclusion")
        xy = row["truth"][:2]
        check(campus.free(*xy) and campus._clear(self.previous, xy) and campus.free(*pose[:2]), "outside road")
        if leg:
            check(covered(self.previous, xy, leg), "physical body outside approved corridor")
        if sensor.post is not None:
            gap = distance(sensor.post, self.previous, xy) - BODY_RADIUS - sensor.post[2]
            self.gap = min(gap, self.gap) if self.gap is not None else gap
            check(gap >= .10, "unsafe physical clearance")
        self.errors.append(math.dist(pose[:2], xy))
        self.previous = xy
        return math.dist(campus.station, xy)


def verify(folder, root, data, binary):
    from campus_runtime import HASHES, SOURCE
    from gait_assets import SCENE
    from sim_models.integrated_plant import source
    from motor_audit import metrics, outside_limits
    from motor_loop import bridge
    from wire_audit import audit
    from stop_scenario import Scenario, observer_input
    from patrol_profile import Profile
    from policy_drive import PolicyDrive
    from sim_models.patrol_plant import policy_factory
    profile = Profile.read(root)
    actor = policy_factory(root, profile)

    directory = folder/"campus_v3"
    check((directory/"SOURCE_COMMIT").read_text().strip() == SOURCE and all(
        hashlib.sha256((directory/name).read_bytes()).hexdigest() == digest for name, digest in HASHES.items()),
        "unexpected campus map")
    recorded = json.loads((folder/"source.json").read_text())
    replay = PolicyReplay(recorded.pop("guard_run_id"), m36=True, policy_name=profile.policy)
    check(recorded == source(root, data, profile.board), "model or simulation version")
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    trial = json.loads((folder/"m36.json").read_text())
    case, reports = trial["case"], trial["reports"]
    owners = validate(trial, campus, folder, board=profile.board)
    with (folder/"ticks.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    web = telemetry(trial["polls"], rows)
    images = optics(rows, trial, campus.station)
    path, field = PatrolTrace(trial, owners, rows), Field(campus, trial)
    charges = reports[-1]["charges"]
    pack = Pack("stall" if case == "stall" else "complete", path.runs, charges[0]["item_id"] if charges else None)
    pack.soc = INITIAL_SOC
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        wire = [json.loads(line) for line in f]
    # The independent virtual rail sampler emits no IF-12 frame. Check its
    # exact position and result against the instrumented replay below.
    counts = audit([r for r in wire if r["op"] != "supply"], profile.board, "nominal")
    instrumented, prior, stop = [], None, None
    with bridge(binary, profile.board, instrumented) as call:
        drive = PolicyDrive(root, data/SCENE, campus.station, call, policy=actor)
        drive.monitor_supply()
        for step, row in enumerate(rows, 1):
            before = field.estimator.status(step/50)
            intent = row["intent"]
            check(step == row["step"] and before == row["before"] and row["closed_cell"] is None,
                  "missing tick or changed input")
            goal = path.command(campus, row, prior, before)
            check(row["terminal"] == (drive.first is not None and not intent["connected"]), "invalid termination")
            replay.cycle(drive, row, before)
            check(not drive.fault and drive.status() == row["physics"] and list(drive.command) == row["applied"]
                  and row.get("stop_observation") == drive.stop_observation(), "drive or feedback mismatch")
            check(not row["stopped"] or (drive.still and row["guard_stopped"]), "false stop")
            if drive.event and not stop:
                stop = step
                check(path.active == path.runs and (not intent["run"] if case == "patrol" else
                      intent["phase"] == "HELD"), "premature stop")
            endpoint = field.measure(row, drive, goal, path.last_leg)
            pack.tick(row, prior, endpoint)
            prior = row
        check(stop and field.scans and rows[-1]["stopped"] and drive.still and drive.now-drive.event == 5_000_000
              and not prior["docked"] and not prior["charging"], "incomplete terminal stop")
        check(instrumented == wire and counts["completed"] == drive.seq == len(rows)
              and counts["reports"] == drive.seq+1 and counts["go_replies"] == 12*drive.seq
              and list(path.seen) == list(owners), "incomplete or altered 12-axis trace")
        inspections = [r["run"]["id"] for r in reports for v in r["visits"] if v["name"] != "HOME"]
        pack.check_reports(reports, inspection_runs=inspections)
        trace = drive.world.trace()
        with np.load(folder/"physics.npz", allow_pickle=False) as recorded:
            check(set(recorded.files) == set(trace) and all(np.array_equal(recorded[k], v)
                  for k, v in trace.items()), "physical state replay mismatch")
        check(call("tick", drive.now)["ok"], "final tick")
        outcome = call("assess", drive.now, observer_input(trace, drive.event, drive.halt, Scenario()))
    stats = metrics(trace, drive.event, drive.world.targets)
    check(outcome["ok"] and outcome["samples"] == 4001 and outcome["state"] == "SUPPORTED"
          and stats["supported_stop"] and not outcome["fault_latched"]
          and not (outside_limits(trace) | trace["trunk_contact"] | trace["internal"]).any(), "unsafe body")
    check(bool(field.detected) == (case in CLOSURE_LEG) and
          (case != "patrol" or (path.resumed and path.slow and len(path.margins) == path.motions[0]["moving_steps"]))
          and (case not in ("patrol", "stall") or (path.reverse and endpoint <= .20)), "incomplete patrol")
    rms = math.sqrt(sum(x*x for x in field.errors)/len(rows))
    check(rms <= .10 and max(field.errors) <= .15, "position error")
    run = reports[-1]["run"]
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, robots=1, case=case,
                board=profile.board, run_ids=path.runs, outcome=run["status"], fault=run["reason"], steps=len(rows),
                policy=replay.summary(case, path.moved), moving_steps=path.moved, reverse_steps=path.reverse,
                stride_reduced_steps=path.slow, manual_steps=len(path.margins), motions=path.motions,
                min_view_remaining_ms=min(path.margins, default=None), charged_steps=pack.charged,
                final_soc=pack.soc, resumed_step=path.resumed, stop_step=stop, scans=field.scans,
                post_step=field.added, detected_step=field.detected, min_gap_m=field.gap,
                endpoint_m=endpoint, rms_position_m=rms, max_position_m=max(field.errors),
                web=web, optics=images, wire=counts, metrics=stats, observer=outcome)


if __name__ == "__main__":
    from sim_bundle import replay_bundle
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--data", type=Path, required=True)
    cli.add_argument("--bridge", type=Path, required=True)
    args = cli.parse_args()
    replay_bundle(args.root, args.bridge, args.folder, m36=True)
    result = verify(args.folder, args.root, args.data, args.bridge)
    (args.folder/"audit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PASS M36 record/replay", result["case"], result["outcome"], result["observer"]["state"])

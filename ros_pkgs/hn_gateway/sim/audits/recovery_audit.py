#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay M42 from the operator's receipts through the simulated R7 and all twelve joints."""
import argparse
from dataclasses import replace
import gzip
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from hn_patrol.absolute_fix import solve
from hn_patrol.corridor import covered, token, valid_path
from hn_patrol.localization import PositionTracker
from hn_patrol.perception import Perception
from hn_patrol.queue import route_token
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import ANCHORS
from audits.mission_audit import handoff
from audits.pilot_audit import telemetry
from audits.policy_replay import PolicyReplay
from audits.patrol_reports import _database, _ledger, events
from sim_models.sensor_plant import dock_prior
from sim_records.sensor_replay import check


def approvals(folder, trial, campus, recover):
    """Bind the offline HTTP evidence to the committed requests, job, goals and generations."""
    report, = trial["reports"]
    spec, = trial["routes"]
    job, = trial["queue"]
    run = report["run"]
    legs = campus.route(spec["points"], spec["home"])
    route = route_token(job["route_id"], 1, campus.version, legs, campus.plan(legs[-1]["path"][-1], campus.station))
    check(trial["passed"] is True and trial["mode"] == run["provenance"]["mode"] == "SIM"
          and run["provenance"]["control"] == "M42-MuJoCo-Campus-v3"
          and run["provenance"]["joint_feedback"] == "IF12_GO_SIM_12" and trial["run_id"] == run["id"]
          and run["item_id"] == job["id"] and run["route_id"] == job["route_id"]
          and report["segments"] == legs and report["events"][0]["detail"]["token"] == route
          and [leg["name"] for leg in legs] == ["W1", "HOME"] and not report["charges"]
          and run["attempt"] == 1+recover and run["status"] == ("SUCCEEDED" if recover else "HELD")
          and run["reason"] == ("" if recover else "LOCALIZATION_LOST"), "wrong mission or outcome")
    _ledger(trial, folder)
    with _database(folder) as db:
        receipts = list(db.execute("SELECT id,body,result FROM requests ORDER BY rowid"))
    for req, (rid, body, reply) in zip(trial["requests"], receipts, strict=True):
        action, params = json.loads(body)
        if action == "ack":
            params.pop("operator")
        check((rid, action, params) == (req["request_id"], req["action"], req["params"]),
              "HTTP request differs from stored receipt")
        if action in ("confirm_position", "resume"):
            check(json.loads(reply) == {"ok": True} and params["run_id"] == run["id"], "foreign approval")
    requests = [q for q in trial["requests"] if q["action"] != "ack"]
    check([q["action"] for q in requests] == ["save", "approve", "enqueue", "arm"] +
          (["confirm_position", "resume"] if recover else []), "unexpected command sequence")
    goals = [e["detail"]["goal"] for e in events(report, "GOAL")]
    nav = [e["detail"] for e in events(report, "NAV2")]
    check([(g["name"], g["attempt"]) for g in goals] ==
          [("W1", 1)] + ([("W1", 2), ("HOME", 2)] if recover else [])
          and len({g["id"] for g in goals}) == len(goals)
          and [v["goal_id"] for v in report["visits"]] == [g["id"] for g in goals[1:]],
          "skipped, duplicated or reused waypoint")
    owners = {}
    for i, g in enumerate(goals):
        leg = legs[int(g["name"] == "HOME")]
        expected = ["acquire", "FollowPath"] + (["succeeded"] if i else ["revoke", "canceled"])
        group, nav = nav[:len(expected)], nav[len(expected):]
        identity = [g["id"], run["id"], g["attempt"]]
        gen = group[0]["generation"]
        check([e["event"] for e in group] == expected and gen > max(owners, default=0)
              and all(e["identity"] == identity and e["generation"] == gen and e["name"] == g["name"] for e in group)
              and g["run_id"] == run["id"] and g["path"][-1] == leg["path"][-1]
              and valid_path(campus, g["path"], leg["path"], []), "unassigned Nav2 goal or unsafe rejoin")
        owners[gen] = (identity, g["name"])
    check(not nav and events(report, "HELD")[0]["detail"]["reason"] == "LOCALIZATION_LOST",
          "missing localization hold or extra goal")
    keys = ("POSITION_CONFIRMED", "PATH_PROPOSED", "PATH_APPROVED", "REACTIVATED")
    check([e["kind"] for e in report["events"] if e["kind"] in keys] == (list(keys) if recover else []),
          "missing, reordered or unauthorized recovery")
    if recover:
        confirm, proposed, approval, restart = (events(report, k)[0] for k in keys)
        fix, review = confirm["detail"], trial["approved"]
        check(events(report, "HELD")[0]["id"] < confirm["id"] < restart["id"] < events(report, "GOAL")[1]["id"]
              and trial["candidate"]["pose"] == fix["pose"] and trial["candidate"]["token"] == fix["token"]
              and fix["attempt"] == 1 and fix["index"] == 0 and fix["samples"] >= 5 and fix["matches"] >= 8 and fix["map_version"] == campus.version
              and requests[-2]["params"]["token"] == fix["token"] != review["token"]
              and requests[-1]["params"]["detour_token"] == approval["detail"]["token"] == review["token"]
              and review == proposed["detail"]["proposal"] and review["kind"] == "RELOCALIZED"
              and review["run_id"] == run["id"] and review["name"] == "W1" and review["index"] == 0
              and review["attempt"] == 1 and review["route_token"] == route and review["map_version"] == campus.version
              and review["token"] == token({k: v for k, v in review.items() if k != "token"})
              and valid_path(campus, review["path"], legs[0]["path"], []) and not report["missed"]
              and events(report, "FINISHED")[-1]["detail"]["measured_stop"], "unbound confirmation or path")
    return owners


class RecoveryTrace:
    """Re-run perception separately from the plant and check all intervals, including braking."""
    def __init__(self, campus, trial, owners, recover):
        from sim_models.patrol_plant import CampusSensors
        self.campus, self.owners, self.recover = campus, owners, recover
        self.sensor = CampusSensors(campus, trial["case"])
        self.estimator = Perception(campus, dock_prior(campus), bidirectional=True, independent_position=True)
        self.withdrawn = []
        self.run = trial["run_id"]
        self.fix = events(trial["reports"][0], "POSITION_CONFIRMED")[0]["detail"] if recover else None
        self.last_frame = self.matches = None
        self.legs = {s["name"]: s["path"] for s in trial["reports"][0]["segments"]}
        self.leg, self.previous = None, campus.station
        self.seen, self.prior, self.candidate = {}, None, None
        self.first = self.lost = self.stopped = self.confirmed = self.resumed = self.released = None
        self.guard_loss = self.guard_held = self.installed = None
        self.moved = self.held_ticks = self.rejected = self.samples = self.last_gen = self.clock = 0
        self.errors = []

    def prepare(self, row):
        # The gateway consumes a scan after its interval has been recorded.
        # Only a third consecutive, independently solved frame can replace the estimator.
        prev = self.prior
        if prev and prev.get("lost") and row["position_samples"] > self.samples:
            check(row["position_samples"] == self.samples+1 and prev["scan"] and prev["stopped"]
                  and prev["intent"]["connected"] and prev["intent"]["phase"] == "HELD",
                  "unobserved position evidence")
            stamp = prev["step"]/50
            fix = solve(self.campus, ANCHORS, prev["landmarks"], prev["scan"], stamp)
            tracker = PositionTracker(self.campus, fix.pose.tolist())
            tracker.time = stamp
            tracker.receive(stamp, self.estimator.position)
            check(tracker.mode == "TRACKING" and math.dist(fix.pose[:2], tracker.pose[:2]) <= .04
                  and abs(math.remainder(fix.pose[2]-tracker.pose[2], math.tau)) <= .03,
                  "missing or conflicting campus position")
            if not self.samples:
                self.candidate = fix.pose.tolist()
            else:
                check(prev["step"] == self.last_frame+5, "gap in accepted scan sequence")
            self.last_frame, self.matches = prev["step"], fix.matches
            check(math.dist(fix.pose[:2], self.candidate[:2]) <= .04 and
                  abs(math.remainder(fix.pose[2]-self.candidate[2], math.tau)) <= .03, "inconsistent position")
            if row["position_samples"] == 3:
                self.estimator.localizer = tracker
                self.installed = prev["step"]
        self.samples = row.get("position_samples", 0)
        return self.estimator.status(row["step"]/50)

    def command(self, row, before):
        step, intent, moving = row["step"], row["intent"], any(row["applied"])
        check(not row["manual"] and not row["charging"] and not row["docked"], "unexpected owner or charge")
        if not intent:
            check(not self.clock and not moving, "driver disappeared or moved before admission")
            return
        check(row["lease"][0] > self.clock and intent["generation"] >= self.last_gen
              and intent["run"] in (None, self.run), "clock, generation or mission changed")
        self.clock, self.last_gen = row["lease"][0], intent["generation"]
        if intent["attempt"] == 2 and not self.resumed:
            prev = self.prior
            check(self.recover and self.released and self.stopped and prev["stopped"] and prev["position_confirmed"]
                  and prev["intent"]["phase"] == prev["intent"]["queue"] == "HELD"
                  and intent["queue"] == "ARMED" and intent["run"] == self.run, "unapproved restart")
            self.resumed = step
        if self.lost and not self.resumed:
            check(not moving and row["lost"] and intent["phase"] == intent["queue"] == "HELD"
                  and intent["attempt"] == 1 and intent["run"] == self.run, "motion or job change during loss")
            if row["stopped"] and not self.stopped:
                self.stopped = step
            if self.stopped:
                self.held_ticks += 1
            if row["position_confirmed"]:
                check(self.recover and self.installed and self.guard_held and self.samples >= 5 and row["stopped"],
                      "position confirmed before stopped observations")
                if not self.confirmed:
                    check(self.fix["pose"] == self.candidate and self.fix["samples"] == self.samples
                          and self.fix["scan_s"] == self.last_frame/50 and self.fix["matches"] == self.matches,
                          "approved position does not match the fresh observations")
                    self.confirmed = step
            if row["m1_reason"] == "HELD":
                self.guard_held = self.guard_held or step
            if self.guard_loss and row["m1_eligible"]:
                check(self.confirmed and row["m1_reason"] == "READY", "M1 re-enabled before position approval")
                self.released = self.released or step
        handoff(row, before, self.owners, self.seen, 2 if self.resumed else 1, None, m35=True)
        if moving:
            owner = self.owners[row["generation"]]
            check(row["authority"] == "ACTIVE" and row["goal_name"] == owner[1] and row["dispatched"]
                  and (not self.lost or self.resumed) and row["guard"] == "READY",
                  "movement while ineligible")
            self.first = self.first or step
            self.moved += 1
            self.leg = self.legs[owner[1]]

    def measure(self, row, drive):
        step = row["step"]
        twist, raw = self.sensor.read(drive)
        scan, position = self.sensor.sample(step/50, twist, raw)
        landmarks = self.sensor.survey() if scan is not None else []
        xy = self.sensor.pose[:2].tolist()
        check(row["truth"] == self.sensor.pose.tolist() and row["twist"] == list(twist)
              and row["scan"] == (None if scan is None else scan.tolist())
              and row["landmarks"] == landmarks, "changed sensor input")
        withdrawn = bool(self.first and 40 <= step-self.first < 55 and scan is not None)
        if withdrawn:
            check(position is not None and position.status == "TRACKING", "position source not live")
            self.withdrawn.append(step)
            position = None
        elif not self.recover and self.first and step-self.first >= 55 and position is not None:
            x, y, yaw = position.pose
            position = replace(position, pose=(x, y, yaw+.12))
        check(row["position_withdrawn"] is withdrawn and row["position_input"] ==
              (dict(vars(position), pose=list(position.pose)) if position else None), "changed position stream")
        pose = self.estimator.measure(step/50, twist, scan, position=position)
        check(row["estimated"] == pose and row["sensors"] == self.estimator.status(step/50),
              "localization replay mismatch")
        if not self.lost and row["sensors"]["reason"] == "LOCALIZATION_LOST":
            check(len(self.withdrawn) == 3 and step == self.withdrawn[0]+10
                  and row["before"]["position_age_ms"] == 300 and row["sensors"]["scan_age_ms"] == 0
                  and row["before"]["reason"] == "LOCALIZATION_LOST" and not any(row["applied"])
                  and row["lost"] and self.moved and row["goal_name"] == "W1"
                  and row["intent"]["attempt"] == 1, "missing 300 ms W1 loss or late veto")
            self.lost = step
        if self.lost and row["m1_reason"] == "LOCALIZATION_LOST":
            check(not row["m1_eligible"], "M1 granted motion during loss")
            self.guard_loss = self.guard_loss or step
        if not self.recover and self.stopped and scan is not None and row["intent"]["connected"]:
            if position is not None:
                try:
                    fix = solve(self.campus, ANCHORS, landmarks, scan, step/50)
                except ValueError as exc:
                    check(str(exc) == "SCAN_MAP_CONFLICT" and not row["position_samples"],
                          "unexpected survey rejection")
                    fix = None
            else:
                fix = None
            if fix is not None:
                check(abs(math.remainder(fix.pose[2]-position.pose[2], math.tau)) > .03
                      and not row["position_samples"] and self.estimator.localizer.mode == "LOST",
                      "conflicting independent position admitted")
                self.rejected += 1
        check(self.campus.free(*xy) and self.campus._clear(self.previous, xy)
              and (not self.leg or covered(self.previous, xy, self.leg)), "body outside approved corridor")
        if row["sensors"]["ready"]:
            self.errors.append(math.dist(pose[:2], xy))
        self.previous, self.prior = xy, row

    def result(self, replay):
        check(self.first and self.lost and self.guard_loss and self.stopped and self.held_ticks
              and self.withdrawn == [self.lost-10, self.lost-5, self.lost]
              and list(self.seen) == list(self.owners) and max(self.errors) <= .15, "incomplete movement or loss")
        check([x["generation"] for x in replay.installations] == list(self.owners)
              and all(x["mode"] == 1 and x["moving_steps"] for x in replay.installations)
              and len(replay.times) == self.moved, "incomplete or changed policy sequence")
        if self.recover:
            check(self.resumed and self.stopped < self.installed < self.confirmed <= self.released < self.resumed
                  and math.dist(self.previous, self.campus.station) <= .2, "incomplete recovery or return")
        else:
            check(not (self.installed or self.confirmed or self.released or self.resumed)
                  and self.rejected >= 2 and self.prior["lost"], "failed fix escaped hold")
        return dict(moving_steps=self.moved, first_motion_step=self.first, lost_step=self.lost,
                    position_outage_ms=300, withdrawn_steps=self.withdrawn,
                    m1_lost_step=self.guard_loss, stopped_step=self.stopped, installed_step=self.installed,
                    position_confirmed_step=self.confirmed, m1_released_step=self.released, resumed_step=self.resumed,
                    stopped_wait_steps=self.held_ticks, nonzero_while_held=0, rejected_scans=self.rejected,
                    max_ready_error_m=max(self.errors), policy=dict(guard_run_id=replay.run_id,
                    installations=replay.installations, proposals=self.moved, min_remaining_ms=replay.min_ttl))


def verify(folder, root, data, binary, case):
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
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    recorded = json.loads((folder/"source.json").read_text())
    replay = PolicyReplay(recorded.pop("guard_run_id"), m36=True, policy_name=profile.policy)
    check(recorded == source(root, data, profile.board), "model or simulation version")
    trial = json.loads((folder/"m42.json").read_text())
    check(case == trial["case"] and case in ("recover", "mismatch"), "unexpected recovery case")
    recover = case == "recover"
    owners = approvals(folder, trial, campus, recover)
    with (folder/"ticks.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        wire = [json.loads(line) for line in f]
    web = telemetry(trial["polls"], rows)
    counts = audit([r for r in wire if r["op"] != "supply"], profile.board, "nominal")
    instrumented = []
    path = RecoveryTrace(campus, trial, owners, recover)
    with bridge(binary, profile.board, instrumented) as call:
        drive = PolicyDrive(root, data/SCENE, campus.station, call, policy=actor)
        drive.monitor_supply()
        for step, row in enumerate(rows, 1):
            before = path.prepare(row)
            check(step == row["step"] and before == row["before"], "missing or modified sensor window")
            check(row["terminal"] == (drive.first is not None and not row["intent"]["connected"]),
                  "premature or missing terminal hold")
            path.command(row, before)
            replay.cycle(drive, row, before)
            check(not drive.fault and drive.status() == row["physics"] and list(drive.command) == row["applied"]
                  and not row.get("stop_observation") and row["physics"]["feedback_axes"] == 12,
                  "drive or feedback mismatch")
            check(not row["stopped"] or (drive.still and row["guard_stopped"]), "false stop")
            path.measure(row, drive)
        check(drive.event and rows[-1]["stopped"] and drive.still and drive.now-drive.event == 5_000_000,
              "incomplete terminal stop")
        check(instrumented == wire and counts["completed"] == drive.seq == len(rows)
              and counts["reports"] == drive.seq+1 and counts["go_replies"] == 12*drive.seq,
              "incomplete or altered 12-axis trace")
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
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, robots=1, case=case,
                board=profile.board, run_id=trial["run_id"], outcome=trial["reports"][0]["run"]["status"], steps=len(rows),
                web=web, wire=counts, metrics=stats, observer=outcome, **path.result(replay))


if __name__ == "__main__":
    from sim_bundle import replay_bundle
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--data", type=Path, required=True)
    cli.add_argument("--bridge", type=Path, required=True)
    cli.add_argument("--case", choices=("recover", "mismatch"), required=True)
    args = cli.parse_args()
    replay_bundle(args.root, args.bridge, args.folder, m36=True)
    result = verify(args.folder, args.root, args.data, args.bridge, args.case)
    (args.folder/"audit.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PASS M42 record/replay", result["case"], result["outcome"], result["observer"]["state"])

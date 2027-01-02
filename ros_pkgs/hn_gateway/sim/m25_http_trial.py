#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive an isolated M25 campus SIM through the loopback API."""
import argparse
import json
from pathlib import Path
import time
from uuid import uuid4

from hn_patrol.route import CampusMap
from sim_http_trial import Trial, summary


CASES = dict(patrol="", crossing="OBSTACLE_BLOCKED", localization="LOCALIZATION_LOST",
             scan="SCAN_STALE", frame="INSPECTION_UNKNOWN")


class SensorOperator(Trial):
    def sample(self, name, s):
        row = dict(summary(s), name=name, attempt=s["attempt"], sensors=s["nav2"]["sensors"],
                   motion_stopped=s["nav2"]["motion_stopped"])
        self.result["samples"].append(row)
        print("M25", name, row["phase"], row["reason"], row["sensors"]["mode"], flush=True)

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory / "sim_nogo.yaml")
        self.result.update(case=case, samples=[])
        self.token = self.api("claim", {"operator": "M25 SIM"})["token"]
        s = self.wait(lambda x: x["nav2"]["ready"] and x["nav2"]["motion_stopped"], 15)
        assert s["map_version"] == campus.version and not s.get("teleop") and not s["queue"]
        self.sample("ready", s)
        route = self.command("save", name="전정대 센서 순찰", points=campus.demo_points()[0])
        self.command("approve", **route)
        run = self.patrol(route["route_id"])
        s = self.wait(lambda x: x["nav2"]["active"] and x["robot"]["vx"] > .05, 12)
        self.sample("moving", s)
        if CASES[case]:
            s = self.wait(lambda x: x["phase"] == "HELD", 32)
            self.sample("held", s)
            assert s["run_id"] == run and s["reason"] == CASES[case], summary(s)
            if case != "frame":
                request = dict(action="resume", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                               params=dict(run_id=run, expected_queue_version=s["queue_version"]))
                self.result["denied"] = self.api("command", request, expect=(400,))
                assert self.result["denied"] == CASES[case]
            s = self.wait(lambda x: x["nav2"]["motion_stopped"], 6)
            self.sample("stopped", s)
            if case == "crossing":
                s = self.wait(lambda x: x["nav2"]["ready"] and x["nav2"]["sensors"]["ready"], 10)
                self.sample("cleared", s)
            # A clear corridor, continuing heartbeats, or a missing image must
            # never re-arm the queue. Prove it over several consecutive polls.
            end = time.monotonic() + 1.1
            while time.monotonic() < end:
                s = self.state()
                assert s["queue_state"] == "HELD" and s["run_id"] == run and s["reason"] == CASES[case]
                assert s["nav2"]["motion_stopped"] and not any(summary(s)["command"])
                time.sleep(.09)
            self.sample("held-still", s)
            if case == "crossing":
                self.command("resume")
                s = self.wait(lambda x: x["nav2"]["active"] and x["robot"]["vx"] > .05, 12)
                assert s["run_id"] == run and s["attempt"] == 2
                self.sample("resumed", s)
        if case in ("patrol", "crossing"):
            s = self.wait(lambda x: not x["run_id"] or x["phase"] == "HELD", 85)
            self.sample("end", s)
            assert s["phase"] == "IDLE" and s["nav2"]["motion_stopped"], summary(s)
        report = self.api("report/" + run)
        if case in ("patrol", "crossing", "frame"):
            event, = [e for e in report["events"] if e["kind"] in ("INCIDENT", "UNKNOWN")]
            assert event["ack_by"] is None
            assert any(e["id"] == event["id"] for e in self.api("events?after=" + str(event["id"]-1)))
            self.command("ack", event_id=event["id"], note="모의 점검 확인")
            self.api("command", self.last_request)  # A retry must not duplicate the acknowledgment.
        self.result.update(report=self.api("report/" + run), passed=True)
        self.api("release", {})


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--case", choices=CASES, required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    op = SensorOperator(args.url)
    try:
        op.run(args.map, args.case)
    finally:
        args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False) + "\n")

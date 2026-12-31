#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M26 black-box acceptance through the same localhost API as the operator UI."""
import argparse
import json
from pathlib import Path
import time
from uuid import uuid4

from sim_http_trial import Trial, summary

CASES = {"patrol": "", "crossing": "OBSTACLE_BLOCKED", "scan": "SCAN_STALE",
         "crc": "MOTOR_CRC", "crc_support": "MOTOR_CRC"}


class Operator(Trial):
    def sample(self, name, s):
        nav = s["nav2"]
        self.result["samples"].append(dict(summary(s), name=name, sensors=nav["sensors"],
                                          physics=nav["physics"], motion_stopped=nav["motion_stopped"],
                                          stop_observation=nav.get("stop_observation")))
        print("M26", name, s["phase"], s["reason"], nav["physics"]["state"], s["robot"]["x"], flush=True)

    def run(self, case):
        self.result.update(case=case, samples=[])
        self.token = self.api("claim", {"operator": "M26 SIM"})["token"]
        s = self.wait(lambda s: s["nav2"]["ready"] and s["nav2"]["motion_stopped"], 15)
        assert not s["queue"] and not s.get("teleop") and len(s["routes"]) == 1
        self.sample("ready", s)
        run = self.patrol(s["routes"][0]["id"])
        s = self.wait(lambda s: s["nav2"]["physics"]["state"] == "WALKING", 12)
        self.sample("moving", s)
        if case == "patrol":
            s = self.wait(lambda s: s["phase"] in ("INSPECT", "HELD"), 18)
            self.sample("inspection", s)
            assert s["phase"] == "INSPECT" and s["nav2"]["motion_stopped"], summary(s)
            s = self.wait(lambda s: s["robot"]["vx"] < -.05 or s["phase"] == "HELD", 10)
            self.sample("reverse", s)
            assert s["robot"]["vx"] < -.05, summary(s)
            s = self.wait(lambda s: not s["run_id"] or s["phase"] == "HELD", 18)
            self.sample("end", s)
            assert s["phase"] == "IDLE" and s["nav2"]["motion_stopped"], summary(s)
            report = self.api("report/" + run)
            event, = [e for e in report["events"] if e["kind"] == "INCIDENT"]
            self.command("ack", event_id=event["id"], note="모의 경고등 확인")
        else:
            motor_fault = case in ("crc", "crc_support")
            s = self.wait(lambda s: s["phase"] == "HELD", 12)
            self.sample("held", s)
            assert s["run_id"] == run and s["reason"] == CASES[case], summary(s)
            s = self.wait(lambda s: s["nav2"]["physics"]["terminal"] and not s["nav2"]["active"]
                          and (motor_fault or s["nav2"]["motion_stopped"]), 10)
            self.sample("blocked", s)
            request = dict(action="resume", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                           params=dict(run_id=run, expected_queue_version=s["queue_version"]))
            self.result["denied"] = self.api("command", request, expect=(400,))
            assert self.result["denied"] == "SIM_RESTART_REQUIRED"
            if motor_fault:
                expected = "SUPPORTED" if case == "crc_support" else "UNSAFE"
                s = self.wait(lambda s: s["nav2"]["stop_observation"]["state"] == expected, 4)
                assert not s["nav2"]["ready"] and not s["nav2"]["motion_stopped"]
                assert not s["nav2"]["stop_observation"]["restart_allowed"]
                assert s["nav2"]["physics"]["feedback_axes"] == 0
                request.update(request_id=uuid4().hex, ticket=s["session"]["ticket"])
                self.result["denied_after_observation"] = self.api("command", request, expect=(400,))
                assert self.result["denied_after_observation"] == "SIM_RESTART_REQUIRED"
            end = time.monotonic() + 1.1
            while time.monotonic() < end:
                s = self.state()
                assert s["phase"] == "HELD" and not any(summary(s)["command"])
                assert s["nav2"]["motion_stopped"] == (not motor_fault)
                time.sleep(.075)
            self.sample("held-final", s)
        self.result.update(report=self.api("report/" + run), passed=True)
        self.api("release", {})


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--case", required=True, choices=CASES)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    op = Operator(args.url)
    try:
        op.run(args.case)
    finally:
        args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False) + "\n")

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One loopback-only camera operator for a single-boot, two-job M36 patrol."""
import argparse
import json
from pathlib import Path
import time
from uuid import uuid4

from hn_patrol.route import CampusMap
from trials.pilot_http_trial import Controller
from sim_scenarios.patrol_routes import first, second
from trials.sim_http_trial import stopped, summary


CASES = ("patrol", "blocked", "return", "stall", "missing")


class PatrolOperator(Controller):
    def command(self, action, **params):
        reply = super().command(action, **params)
        # Keep the identity and content of accepted commands, never a session credential.
        self.result["requests"].append({k: self.last_request[k] for k in ("request_id", "action", "params")})
        return reply

    def sample(self, name, state):
        sample = super().sample(name, state)
        sample.update(idx=state["idx"], charge_id=state["charge_id"], queue_version=state["queue_version"],
                      goal_name=(state["goal"] or {}).get("name"), frame_step=(state["camera"] or {}).get("step"))
        return sample

    def start(self, campus):
        self.token = self.api("claim", {"operator": "M36 SIM"})["token"]
        s = self.wait(lambda x: x["nav2"]["ready"] and x["nav2"]["motion_stopped"] and
                      x["robot"]["camera_fresh"] and stopped(x), 20)
        assert s["map_version"] == campus.version and not s["routes"] and not s["queue"] and not s["runs"]
        assert not s["run_id"] and s["teleop"]["enabled"] and not s["teleop"]["active"]
        self.sample("ready", s)
        self.result["routes"] = [first(campus), second(campus)]
        saved = self.result["saved"] = []
        for spec in self.result["routes"]:
            receipt = self.command("save", **spec)
            saved.append(receipt)
            self.command("approve", **receipt)
        now = self.state()["now"]
        for i, receipt in enumerate(saved):
            reply = self.command("enqueue", route_id=receipt["route_id"], scheduled_at=now+5*i)
            assert self.api("command", self.last_request) == reply
        queue = self.result["queue"] = self.state()["queue"]
        assert len(queue) == 2 and all(
            j["status"] == "PENDING" and j["route_id"] == saved[i]["route_id"] and j["scheduled_at"] == now+5*i
            for i, j in enumerate(queue))
        self.command("arm")
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("moving", s)
        assert s["run_id"] and s["phase"] == "NAV" and s["nav2"]["physics"]["feedback_axes"] == 12
        assert s["item"] == queue[0]["id"] and s["nav2"]["goal"] == "W1"
        return s["run_id"]

    def manual_rejoin(self, run):
        ready = self.wait(lambda x: x["detour"] and x["nav2"]["motion_stopped"] and stopped(x)
                          and x["teleop"]["ready"] and x["robot"]["camera_fresh"], 18)
        initial = self.result["initial_review"] = ready["detour"]
        assert ready["run_id"] == initial["run_id"] == run and initial["kind"] == "DETOUR"
        assert initial["name"] == "W2" and ready["phase"] == ready["queue_state"] == "HELD"
        self.sample("review", ready)
        start, camera = ready["nav2"]["clock_s"], ready["camera"]["step"]
        generation = self.manual(ready, pressed=False, prepare=True, frame_step=camera)["generation"]
        self.heartbeat(self.state(False))
        s = self.wait(lambda x: x["teleop"]["fresh"], 5)
        assert s["teleop"]["generation"] == generation
        params = dict(pressed=True, generation=generation, keys="KeyW", vx=.45, vy=0., wz=0.)
        end = s["nav2"]["clock_s"] + 1.30
        deadline = time.monotonic()+5
        try:
            while s["nav2"]["clock_s"] < end:
                assert time.monotonic() < deadline, "manual SIM clock stalled"
                assert s["run_id"] == run and s["phase"] == s["queue_state"] == "HELD"
                assert not s["nav2"]["goal"] and s["robot"]["camera_fresh"]
                self.manual(s, frame_step=s["camera"]["step"], **params)
                if time.monotonic()-self.beat >= .35:
                    self.heartbeat(s)
                time.sleep(.005)
                s = self.state(False)
            self.sample("manual", s)
            assert s["teleop"]["active"] and s["robot"]["vx"] > 0 and not s["nav2"]["goal"]
        finally:
            self.manual(s, pressed=False, generation=generation)
        s = self.wait(lambda x: x["nav2"]["motion_stopped"] and stopped(x) and not x["teleop"]["generation"]
                      and x["robot"]["camera_fresh"] and x["detour"], 18)
        self.sample("released", s)
        assert s["run_id"] == run and s["phase"] == "HELD"
        denial = self.manual(s, expect=(400,), frame_step=s["camera"]["step"], **params)
        assert denial == "TELEOP_GENERATION"
        self.result["stale_press"] = denial
        self.result["keys"].append(dict(key="KeyW", generation=generation, frame_step=camera,
                                        start=start, end=s["nav2"]["clock_s"], stale=denial,
                                        start_pose=[ready["robot"][k] for k in ("x", "y", "yaw")],
                                        pose=[s["robot"][k] for k in ("x", "y", "yaw")]))
        self.result["denied"] = self.denied(self.state())
        s = self.state()
        obsolete = dict(action="resume", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                        params=dict(run_id=run, expected_queue_version=s["queue_version"],
                                    detour_token=initial["token"]))
        self.result["stale_review"] = self.api("command", obsolete, expect=(400,))
        assert self.result["denied"] == self.result["stale_review"] == "DETOUR_APPROVAL_REQUIRED"
        s = self.state()
        approved = self.result["approved"] = s["detour"]
        assert approved["kind"] == "DETOUR" and approved["run_id"] == run and approved["name"] == "W2"
        assert approved["sequence"] > initial["sequence"] and approved["token"] != initial["token"]
        assert stopped(s) and s["phase"] == "HELD" and s["attempt"] == 1
        self.command("resume", detour_token=approved["token"])
        self.resume_sample(run)

    def resume_sample(self, run):
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("resumed", s)
        assert s["run_id"] == run and s["phase"] == "NAV" and s["attempt"] == 2
        assert s["nav2"]["goal"] == "W2" and not s["detour"]

    def inspect_point(self, run, index):
        s = self.wait(lambda x: x["phase"] == "HELD" or
                      (x["phase"] == "INSPECT" and x["goal"]["name"] == f"W{index}"), 70)
        self.sample(f"inspection-{index}", s)
        assert s["run_id"] == run and s["phase"] == "INSPECT" and s["nav2"]["motion_stopped"], summary(s)

    def return_home(self, run, suffix=""):
        s = self.wait(lambda x: x["phase"] == "HELD" or
                      (x["nav2"]["goal"] == "HOME" and x["robot"]["vx"] < 0.), 30)
        self.sample("reverse"+suffix, s)
        assert s["run_id"] == run and s["phase"] == "NAV" and s["robot"]["vx"] < 0., summary(s)
        s = self.wait(lambda x: x["run_id"] != run or x["phase"] == "HELD", 70)
        assert s["run_id"] != run, summary(s)
        return s

    def held(self, run, reason):
        s = self.wait(lambda x: x["phase"] == "HELD" and x["nav2"]["motion_stopped"] and stopped(x)
                      and not x["robot"]["charging"] and not x["robot"]["docked"], 30)
        assert s["run_id"] == run and s["reason"] == reason, summary(s)
        s = self.observe_hold(s)
        assert s["reason"] == reason
        return s

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
        self.result.update(case=case, station=campus.station, polls=[], samples=[], requests=[], reports=[], keys=[])
        run = self.start(campus)
        runs = [run]
        self.inspect_point(run, 1)
        if case == "return":
            self.inspect_point(run, 2)
        if case in ("patrol", "blocked", "return"):
            s = self.wait(lambda x: x["phase"] in ("WAIT_CLEAR", "HELD"), 35)
            self.sample("wait-clear", s)
            assert s["phase"] == "WAIT_CLEAR" and s["exclusions"] and s["run_id"] == run
            assert s["idx"] == (2 if case == "return" else 1)
        if case in ("blocked", "return", "missing"):
            s = self.held(run, "INSPECTION_UNKNOWN" if case == "missing" else "INTERVENTION")
            assert not s["detour"] and [i["status"] for i in s["queue"]] == ["HELD", "PENDING"]
            assert [i["id"] for i in s["queue"]] == [i["id"] for i in self.result["queue"]]
            assert len(s["runs"]) == 1
        else:
            if case == "patrol":
                self.manual_rejoin(run)
            self.inspect_point(run, 2)
            self.return_home(run)
            s = self.wait(lambda x: x["run_id"] and x["run_id"] != run, 20)
            runs.append(s["run_id"])
            assert s["item"] == self.result["queue"][1]["id"]
            if case == "stall":
                s = self.held(runs[1], "CHARGE_STALLED")
            else:
                s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 30)
                self.sample("second", s)
                assert s["phase"] == "NAV" and s["nav2"]["goal"] == "W3"
                assert not s["robot"]["docked"] and not s["robot"]["charging"]
                self.inspect_point(runs[1], 3)
                s = self.return_home(runs[1], "-2")
                assert not s["run_id"] and not s["queue"] and s["phase"] == "IDLE" and s["nav2"]["motion_stopped"]
        self.result["final"] = self.sample("end" if case == "patrol" else "held", s)
        self.result["pending"] = s["queue"]
        for i, rid in enumerate(runs):
            report = self.report(rid)
            self.result["reports"].append(report)
            item = self.result["queue"][i]
            actual = report["run"]
            assert actual["id"] == rid and actual["item_id"] == item["id"] and actual["started_at"] >= item["scheduled_at"]
            held = (case in ("blocked", "return", "missing") or (case == "stall" and i == 1))
            assert actual["status"] == ("HELD" if held else "SUCCEEDED")
            if not held:
                assert not report["missed"] and [v["name"] for v in report["visits"]] == (
                    ["W3", "HOME"] if i else ["W1", "W2", "HOME"])
            if not i:
                assert not report["charges"]
                if case == "return":
                    assert [(v["name"], v["result"]) for v in report["visits"]] == [
                        ("W1", "INCIDENT"), ("W2", "NORMAL")]
                    assert report["missed"] == ["HOME"]
                    assert not any(e["kind"] in ("PATH_PROPOSED", "PATH_APPROVED") for e in report["events"])
                elif held:
                    visit, = report["visits"]
                    assert visit["name"] == "W1" and (visit["result"] == "UNKNOWN") == (case == "missing")
                    assert "W2" in report["missed"] and "HOME" in report["missed"]
            else:
                charge, = report["charges"]
                assert charge["kind"] == "PRE" and charge["separated_at"] is not None
                assert charge["initial_soc"] < charge["required_soc"]
                if held:
                    assert not report["visits"] and not any(e["kind"] == "GOAL" for e in report["events"])
                else:
                    assert charge["final_soc"] >= charge["required_soc"]
        self.result["passed"] = True


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--case", choices=CASES, required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    op = PatrolOperator(args.url)
    try:
        op.run(args.map, args.case)
    finally:
        try:
            if op.token:
                op.api("release", {}, expect=(200, 403))
        finally:
            args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False) + "\n")

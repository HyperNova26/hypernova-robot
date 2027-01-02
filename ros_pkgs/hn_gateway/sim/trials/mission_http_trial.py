#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One M32 operator. Use only the same dedicated loopback SIM API as the UI."""
import argparse
import json
from pathlib import Path
import time
from uuid import uuid4

from hn_patrol.route import CampusMap
from sim_scenarios.mission_routes import route
from trials.sim_http_trial import Trial, summary


CASES = ("complete", "stall", "crossing", "crc", "handoff", "mid", "blocked")


class Operator(Trial):
    input_seq = 0

    def manual(self, state, expect=(200,), **params):
        self.input_seq += 1
        return self.api("teleop", dict(seq=self.input_seq, ticket=state["session"]["ticket"], **params),
                        expect=expect)

    def sample(self, name, state):
        nav, robot = state["nav2"], state["robot"]
        row = dict(summary(state), name=name, now=state["now"], attempt=state["attempt"], sensors=nav["sensors"],
                   physics=nav["physics"], motion_stopped=nav["motion_stopped"],
                   stop_observation=nav.get("stop_observation"), diagnostics=nav.get("diagnostics"),
                   pose_validity=robot.get("pose_validity"), sensor_fresh=robot.get("sensor_fresh"),
                   soc=robot["soc"],
                   docked=robot["docked"], charging=robot["charging"], teleop=state["teleop"],
                   station_available=robot["station_available"])
        self.result["samples"].append(row)
        print("M32", name, row["phase"], row["reason"], row["physics"]["state"],
              row["xy"], row["soc"], flush=True)
        return row

    def prepare(self, campus, count):
        self.token = self.api("claim", {"operator": "M32 SIM"})["token"]
        s = self.wait(lambda x: x["nav2"]["ready"] and x["nav2"]["motion_stopped"], 20)
        assert s["map_version"] == campus.version and not s["routes"] and not s["queue"] and not s["run_id"]
        assert s["teleop"]["enabled"] and not s["teleop"]["active"] and not s["runs"]
        self.sample("ready", s)
        routes = []
        for i in range(count):
            saved = self.command("save", name=f"전정대 통합 순찰 {i+1}", points=route(campus, i))
            self.command("approve", **saved)
            routes.append(saved["route_id"])
        now = self.state()["now"]
        for i, rid in enumerate(routes):
            queued = self.command("enqueue", route_id=rid, scheduled_at=now+5*i)
            replay = self.api("command", self.last_request)  # Simulate a lost HTTP acknowledgment.
            assert queued == replay
        s = self.state()
        self.result["queue"] = s["queue"]
        assert [j["route_id"] for j in s["queue"]] == routes and all(
            j["status"] == "PENDING" and j["scheduled_at"] == now+5*i for i, j in enumerate(s["queue"]))
        self.command("arm")
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("moving", s)
        assert s["run_id"] and s["phase"] == "NAV" and s["nav2"]["physics"]["feedback_axes"] == 12
        return s["run_id"]

    def denied(self, s):
        request = dict(action="resume", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                       params=dict(run_id=s["run_id"], expected_queue_version=s["queue_version"]))
        return self.api("command", request, expect=(400,))

    def observe_hold(self, s):
        run, reason = s["run_id"], s["reason"]
        end = time.monotonic() + 1.1
        due = self.result["queue"][-1]["scheduled_at"] + .35
        while time.monotonic() < end or s["now"] < due:
            assert time.monotonic() < end + 15, "queued start time never reached"
            s = self.state()
            assert s["run_id"] == run and s["reason"] == reason and s["queue_state"] == s["phase"] == "HELD"
            assert not s["nav2"]["active"] and not any(summary(s)["command"])
            assert s["nav2"]["motion_stopped"] == (reason != "MOTOR_CRC")
            assert not s["robot"]["docked"] and not s["robot"]["charging"]
            time.sleep(.07)
        return s

    def interruption(self, run, motor):
        s = self.wait(lambda x: x["phase"] == "HELD", 25)
        self.sample("held", s)
        assert s["run_id"] == run and s["reason"] == ("MOTOR_CRC" if motor else "OBSTACLE_BLOCKED")
        self.result["denied"] = self.denied(s)
        if motor:
            assert self.result["denied"] == "SIM_RESTART_REQUIRED"
            s = self.wait(lambda x: not x["nav2"]["active"]
                          and (x["nav2"].get("stop_observation") or {}).get("state") == "UNSAFE", 15)
            self.sample("blocked", s)
            nav = s["nav2"]
            assert not nav["ready"] and not nav["motion_stopped"] and not nav["physics"]["feedback_axes"]
            assert not nav["stop_observation"]["restart_allowed"]
            self.result["denied_after_observation"] = self.denied(s)
            assert self.result["denied_after_observation"] == "SIM_RESTART_REQUIRED"
            return self.observe_hold(s)
        assert self.result["denied"] == "OBSTACLE_BLOCKED"
        s = self.wait(lambda x: x["nav2"]["motion_stopped"] and x["nav2"]["ready"]
                      and x["nav2"]["sensors"]["ready"] and not x["nav2"]["active"], 30)
        self.sample("cleared", s)
        self.sample("held-still", self.observe_hold(s))
        self.resume(run)

    def low_battery(self, run, blocked):
        if not blocked:
            s = self.wait(lambda x: x["phase"] in ("BRAKE", "HELD"), 20)
            self.sample("brake", s)
            assert s["run_id"] == run and s["reason"] == "NEEDS_CHARGE" and s["charge_id"]
            assert [(j["kind"], j["status"]) for j in s["queue"]] == [
                ("CHARGE", "RUNNING"), ("PATROL", "HELD"), ("PATROL", "PENDING")]
            s = self.wait(lambda x: x["robot"]["vx"] < 0. or x["phase"] == "HELD", 25)
            self.sample("charger", s)
            assert s["run_id"] == run and s["phase"] == "NAV" and s["nav2"]["goal"] == "CHARGER"
        s = self.wait(lambda x: x["phase"] == "HELD" and x["nav2"]["motion_stopped"]
                      and not x["nav2"]["active"] and not x["robot"]["docked"]
                      and not x["robot"]["charging"], 45)
        self.sample("held", s)
        assert s["run_id"] == run and s["reason"] == ("INTERVENTION" if blocked else "RESUME_REQUIRED")
        assert s["robot"]["station_available"] == (not blocked)
        if blocked:
            assert not s["nav2"]["ready"] and s["nav2"]["reason"] == "INTERVENTION"
            self.result["denied"] = self.denied(s)
            assert self.result["denied"] == "INTERVENTION"
        return self.observe_hold(s)

    def resume(self, run):
        self.command("resume")
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("resumed", s)
        assert s["phase"] == "NAV" and s["run_id"] == run and s["attempt"] == 2

    def handoff(self, run):
        origin_x = self.result["samples"][0]["xy"][0]
        s = self.wait(lambda x: x["robot"]["x"] >= origin_x + .2 or x["phase"] != "NAV", 20)
        assert s["phase"] == "NAV" and s["run_id"] == run
        self.result["denied"] = self.manual(s, expect=(400,), pressed=False, prepare=True)
        assert self.result["denied"] == "MANUAL_NOT_HELD"
        self.command("pause")
        s = self.wait(lambda x: x["nav2"]["motion_stopped"] and x["teleop"]["ready"], 15)
        self.sample("paused", s)
        assert s["reason"] == "PAUSED" and s["run_id"] == run and not s["nav2"]["active"]
        generation = self.manual(s, pressed=False, prepare=True)["generation"]
        self.heartbeat(self.state(False))
        s = self.wait(lambda x: x["teleop"]["fresh"], 5)
        assert s["teleop"]["generation"] == generation
        params = dict(pressed=True, generation=generation, keys="KeyW", vx=.45, vy=0., wz=0.)
        until = s["nav2"]["clock_s"] + .7
        deadline = time.monotonic() + 4
        try:
            while s["nav2"]["clock_s"] < until:
                assert time.monotonic() < deadline, "manual SIM clock stalled"
                assert s["run_id"] == run and s["queue_state"] == s["phase"] == "HELD"
                # Send W immediately after its fresh owner's snapshot. Renew
                # the separate APP lease after the press, never in front of it.
                self.manual(s, **params)
                if time.monotonic() - self.beat >= .35:
                    self.heartbeat(s)
                time.sleep(.005)
                s = self.state(False)
            self.sample("manual", s)
            assert s["teleop"]["active"] and s["robot"]["vx"] > 0 and not s["nav2"]["goal"]
        finally:
            self.manual(s, pressed=False, generation=generation)
        s = self.wait(lambda x: x["nav2"]["motion_stopped"] and x["nav2"]["ready"] and x["nav2"]["stopped"]
                      and not x["teleop"]["generation"] and not x["nav2"]["active"], 15)
        self.sample("released", s)
        assert s["run_id"] == run and s["phase"] == "HELD" and not any(summary(s)["command"])
        self.result["stale_press"] = self.manual(s, expect=(400,), **params)
        assert self.result["stale_press"] == "TELEOP_GENERATION"
        self.resume(run)

    def finish_route(self, run, suffix=""):
        s = self.wait(lambda x: x["phase"] in ("INSPECT", "HELD"), 45)
        self.sample("inspection"+suffix, s)
        assert s["run_id"] == run and s["phase"] == "INSPECT" and s["nav2"]["motion_stopped"], summary(s)
        s = self.wait(lambda x: x["robot"]["vx"] < 0. or x["phase"] == "HELD", 25)
        self.sample("reverse"+suffix, s)
        assert s["run_id"] == run and s["phase"] == "NAV" and s["robot"]["vx"] < 0., summary(s)
        s = self.wait(lambda x: x["run_id"] != run or x["phase"] == "HELD", 45)
        assert s["run_id"] != run, summary(s)
        return s

    def report(self, run):
        result = self.api("report/" + run)
        for event in result["events"]:
            if event["kind"] == "INCIDENT":
                assert event["ack_by"] is None
                assert any(e["id"] == event["id"] for e in self.api("events?after=" + str(event["id"]-1)))
                self.command("ack", event_id=event["id"], note="모의 점검 확인")
                self.api("command", self.last_request)
        return self.api("report/" + run)

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
        self.result.update(case=case, samples=[], reports=[])
        single = case in ("crossing", "handoff")
        runs = [self.prepare(campus, 1 if single else 2)]
        held_first = case in ("crc", "mid", "blocked")
        if held_first:
            s = self.interruption(runs[0], True) if case == "crc" else self.low_battery(runs[0], case == "blocked")
            assert [j["status"] for j in s["queue"]] == ["HELD", "PENDING"]
            assert [j["id"] for j in s["queue"]] == [j["id"] for j in self.result["queue"]]
            assert len(s["runs"]) == 1 and s["queue"][0]["reason"] == s["reason"] == s["runs"][0]["reason"]
        else:
            if case == "crossing":
                self.interruption(runs[0], False)
            elif case == "handoff":
                self.handoff(runs[0])
            s = self.finish_route(runs[0])
            if not single:
                s = self.wait(lambda x: x["run_id"] and x["run_id"] != runs[0], 20)
                runs.append(s["run_id"])
                if case == "stall":
                    s = self.wait(lambda x: x["phase"] == "HELD" and not x["robot"]["docked"]
                                  and not x["robot"]["charging"] and x["nav2"]["motion_stopped"], 30)
                    self.sample("stalled", s)
                    assert s["reason"] == "CHARGE_STALLED"
                    s = self.observe_hold(s)
                else:
                    s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING"
                                  or x["phase"] == "HELD", 30)
                    self.sample("second", s)
                    assert s["phase"] == "NAV" and not s["robot"]["docked"] and not s["robot"]["charging"]
                    s = self.finish_route(runs[1], "-2")
            if case != "stall":
                assert not s["run_id"] and not s["queue"] and s["phase"] == "IDLE" and s["nav2"]["motion_stopped"]
        self.result["final"] = self.sample("held-final" if held_first else "end", s)
        self.result["pending"] = s["queue"]
        reports = self.result["reports"] = [self.report(run) for run in runs]
        for i, report in enumerate(reports):
            held = held_first or (case == "stall" and i == 1)
            assert report["run"]["status"] == ("HELD" if held else "SUCCEEDED")
            assert report["run"]["item_id"] == self.result["queue"][i]["id"]
            if not held:
                assert not report["missed"] and [(v["name"], v["result"]) for v in report["visits"]] == [
                    (f"W{i+1}", "NORMAL" if i else "INCIDENT"), ("HOME", "ARRIVED")]
                if i == 0:
                    incident, = [e for e in report["events"] if e["kind"] == "INCIDENT"]
                    assert incident["ack_by"] == "M32 SIM" and incident["note"] == "모의 점검 확인"
            if held_first:
                assert not report["visits"]
                actual = [e["detail"]["goal"]["name"] for e in report["events"] if e["kind"] == "GOAL"]
                assert actual == (["W1", "CHARGER"] if case == "mid" else ["W1"])
            if case == "mid":
                charge, = report["charges"]
                assert charge["kind"] == "MID" and charge["separated_at"] is not None
                assert charge["initial_soc"] < charge["required_soc"] <= charge["final_soc"]
            elif i == 0:
                assert not report["charges"]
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
    from trials.exception_http_trial import EXCEPTIONS, exception_trial
    cli.add_argument("--case", choices=(*CASES, *EXCEPTIONS), required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    op = Operator(args.url)
    try:
        if args.case in EXCEPTIONS:
            exception_trial(op, args.map, args.case)
        else:
            op.run(args.map, args.case)
    finally:
        try:
            if op.token:
                op.api("release", {}, expect=(200, 403))
        finally:
            args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False) + "\n")

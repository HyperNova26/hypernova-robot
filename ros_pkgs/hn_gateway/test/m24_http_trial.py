#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Single-owner M24 loopback acceptance. All operations use the public web API."""
import argparse
import json
from pathlib import Path
import time

from hn_patrol.route import CampusMap
from sim_http_trial import Trial, stopped, summary


class CampusOperator(Trial):
    input_seq = 0

    def manual(self, state, expect=(200,), **params):
        self.input_seq += 1
        return self.api("teleop", dict(seq=self.input_seq, ticket=state["session"]["ticket"], **params),
                        expect=expect)

    def drive(self, action):
        s = self.wait(lambda s: stopped(s) and s["teleop"]["ready"], 10)
        generation = self.manual(s, pressed=False, prepare=True)["generation"]
        self.heartbeat(self.state(False))
        s = self.wait(lambda s: s["teleop"]["fresh"], 5)
        assert s["teleop"]["generation"] == generation and s["queue_state"] == "HELD"
        params = dict(pressed=True, generation=generation, keys="KeyW", vx=.45, vy=0., wz=0.)
        for _ in range(12):
            self.manual(s, **params)
            time.sleep(.035)
            s = self.state()
            if s["robot"]["vx"] > .4 and s["teleop"]["active"]:
                break
        else:
            raise AssertionError(("no manual motion", summary(s), s["teleop"]))
        event = dict(action=action, generation=generation, moving=summary(s))
        if action == "release":
            self.manual(s, pressed=False, generation=generation)
        if action == "disconnect":
            previous = self.token
            self.wait(lambda x: not x["session"]["owner"] and stopped(x), 5, renew=False)
            self.api("teleop", dict(seq=self.input_seq+1, **params), token=previous, expect=(403,))
            self.claim()
        s = self.wait(lambda x: stopped(x) and not x["teleop"]["generation"], 8)
        assert s["queue_state"] == "HELD" and s["run_id"] == event["moving"]["run_id"]
        event.update(still=summary(s), reason=s["teleop"]["reason"])
        self.result["interruptions"].append(event)
        self.manual(s, expect=(400,), **params)
        print("PASS manual", action, generation, flush=True)

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory / "sim_nogo.yaml")
        self.result.update(case=case, reports=[], transitions=[])
        s = self.claim()
        assert not s["routes"] and not s["queue"] and s["teleop"]["enabled"]
        assert s["map_version"] == campus.version and abs(s["robot"]["soc"] - .55) < 1.e-5
        routes = []
        for title, points in zip(("전정대 한 바퀴", "도서관 왕복"), campus.demo_points(), strict=True):
            route = self.command("save", name=title, points=points)
            self.command("approve", **route)
            routes.append(route["route_id"])
        now = self.state()["now"]
        for i, rid in enumerate(routes):
            self.command("enqueue", route_id=rid, scheduled_at=now + 5*i)
        self.result["queue"] = self.state()["queue"]
        self.command("arm")
        s = self.wait(lambda s: s["nav2"]["active"] and s["robot"]["speed"] > .05, 20)
        first = s["run_id"]
        if case != "stall":
            self.manual(s, expect=(400,), pressed=False, prepare=True)
            self.command("pause")
            for action in (("release", "deadman", "disconnect") if case == "handoff" else ("release",)):
                self.drive(action)
            self.command("resume")
            self.wait(lambda s: s["nav2"]["active"] and s["run_id"] == first
                      and s["robot"]["speed"] > .05, 15)
            if case == "handoff":
                self.command("stop")
                s = self.wait(lambda s: not s["run_id"] and stopped(s), 10)
                assert s["queue_state"] == "HELD" and len(s["queue"]) == 1
                assert s["queue"][0]["route_id"] == routes[1] and s["queue"][0]["status"] == "PENDING"
                self.result.update(passed=True, final=summary(s), pending=s["queue"],
                                   reports=[self.api("report/" + first)])
                self.api("release", {})
                return
        ids = [first]
        deadline = time.monotonic() + 1140
        prior = None
        while time.monotonic() < deadline:
            s = self.state()
            if s["run_id"] and s["run_id"] not in ids:
                ids.append(s["run_id"])
            marker = s["run_id"], s["phase"], s["nav2"]["goal"], s["reason"]
            if marker != prior:
                self.result["transitions"].append(summary(s))
                print("M24", *marker, s["robot"]["soc"], flush=True)
                prior = marker
            if s["queue_state"] == "HELD":
                assert case == "stall" and s["reason"] == "CHARGE_STALLED", summary(s)
                if stopped(s) and not s["robot"]["docked"] and not s["robot"]["charging"]:
                    until = time.monotonic() + 1.
                    while time.monotonic() < until:
                        s = self.state()
                        assert stopped(s) and s["queue_state"] == "HELD" and s["reason"] == "CHARGE_STALLED"
                        assert not s["robot"]["docked"] and not s["robot"]["charging"]
                        time.sleep(.08)
                    break
            elif len(ids) == 2 and not s["run_id"] and stopped(s):
                break
            time.sleep(.12)
        else:
            raise AssertionError("M24 mission timeout")
        assert len(ids) == 2
        self.result["reports"] = [self.api("report/" + run) for run in ids]
        self.result.update(passed=True, final=summary(s))
        self.api("release", {})


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--case", choices=("complete", "stall", "handoff"), required=True)
    opts = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    trial = CampusOperator(opts.url)
    try:
        trial.run(opts.map, opts.case)
    finally:
        opts.output.write_text(json.dumps(trial.result, ensure_ascii=False, allow_nan=False) + "\n")

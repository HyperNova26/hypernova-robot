#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M24 campus queue and owner handoff through the in-process web API, no ROS."""
import argparse
import json
import math
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory

from hn_gateway.gateway import DEADMAN, LEASE, Gateway
from hn_patrol.engine import Patrol, length
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


class Operator:
    """Advance the simulator and the owner's lease clock without sleeping."""

    def __init__(self, patrol):
        self.ticks = self.seq = 0
        self.app = Gateway(patrol, Simulator(patrol), clock=lambda: self.ticks / 20)
        self.claim()

    def claim(self):
        self.token = self.app.handle("claim", body={"operator": "M24 MOCK"})["token"]

    def call(self, op, **body):
        return self.app.handle(op, self.token, body)

    def ticket(self):
        return self.call("state")["session"]["ticket"]

    def command(self, action, **params):
        s = self.call("state")
        if action in ("arm", "pause", "resume"):
            params["run_id"] = s["run_id"]
        if action in ("arm", "pause", "resume", "enqueue"):
            params["expected_queue_version"] = s["queue_version"]
        self.seq += 1
        return self.call("inject" if action == "charge_stalled" else "command",
                         request_id=f"m24-{self.seq:05}", action=action, params=params,
                         ticket=s["session"]["ticket"])

    def beat(self):
        self.seq += 1
        self.call("heartbeat", ticket=self.ticket(), seq=self.seq)

    def step(self, count=1, connected=True):
        for _ in range(count):
            if connected and self.ticks % 20 == 0:
                self.beat()
            self.ticks += 1
            self.app.tick(.05)

    def key(self, pressed):
        self.seq += 1
        self.call("teleop", ticket=self.ticket(), seq=self.seq, pressed=pressed,
                  keys=["W"] if pressed else [], vx=.45 if pressed else 0., vy=0., wz=0.)

    def handoff(self):
        self.step(40)
        moving = self.call("state")
        assert moving["phase"] == "NAV" and moving["robot"]["speed"] > 0
        run = moving["run_id"]
        self.command("pause")
        self.step(15)
        paused = self.call("state")
        assert paused["queue_state"] == "HELD" and paused["robot"]["stopped"]
        for release in (True, False):
            self.key(False)
            self.key(True)
            self.step(2)
            robot = self.call("state")["robot"]
            assert robot["control"] == "TELEOP" and robot["vx"] == .45
            if release:
                self.key(False)
            self.step(1 if release else math.ceil(DEADMAN * 20) - 1)
            stopped = self.call("state")
            assert not any(stopped["robot"]["command"]) and not stopped["session"]["manual"]
            self.step(14)
        self.command("resume")
        self.step(15)
        assert self.call("state")["robot"]["speed"] > 0
        self.beat()
        previous = self.token
        self.step(round(LEASE * 20), connected=False)
        lost = self.call("state")
        assert not lost["session"]["mine"] and lost["reason"] == "DISCONNECTED"
        assert not any(lost["robot"]["command"])
        self.claim()
        try:
            self.app.handle("release", previous, {})
        except PermissionError:
            pass
        else:
            raise AssertionError("previous owner retained control")
        self.step(24)
        held = self.call("state")
        assert held["session"]["mine"] and held["robot"]["stopped"]
        assert not any(held["robot"]["command"]) and held["queue_state"] == "HELD"
        assert held["run_id"] == run and held["attempt"] == 2
        self.command("resume")
        self.step(15)
        resumed = self.call("state")
        assert resumed["run_id"] == run and resumed["attempt"] == 3
        assert resumed["robot"]["speed"] > 0 and resumed["queue_state"] == "ARMED"
        return dict(run_id=run, release_zero=True, deadman_zero=True, lease_expired=True,
                    old_owner_denied=True, explicit_resumes=2, resumed_attempt=resumed["attempt"])


def audit_run(campus, report, route, item, completed):
    run = report["run"]
    assert run["route_id"] == route["id"] and run["item_id"] == item
    assert run["name"] == route["name"] and report["segments"] == route["segments"]
    assert run["provenance"]["map_version"] == campus.version and run["provenance"]["mode"] == "MOCK"
    assert report["events"][0]["detail"]["token"] == route["token"]
    goals = {e["detail"]["goal"]["id"]: e["detail"]["goal"]
             for e in report["events"] if e["kind"] == "GOAL"}
    assert all(g["run_id"] == run["id"] and g["map_version"] == campus.version
               for g in goals.values())
    assert report["samples"] and all(s["soc"] >= .1 and campus.free(s["x"], s["y"])
                                     for s in report["samples"])
    if completed:
        assert run["status"] == "SUCCEEDED" and not report["missed"]
        assert [(v["name"], v["result"]) for v in report["visits"]] == [
            ("W1", "NORMAL"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]
        for visit in report["visits"]:
            goal = goals[visit["goal_id"]]
            assert goal["name"] == visit["name"] and goal["attempt"] == visit["attempt"] == run["attempt"]
        last = report["events"][-1]
        assert last["kind"] == "FINISHED" and last["detail"]["measured_stop"]
        assert math.dist(last["detail"]["xy"], campus.station) <= .2
        assert run["final_soc"] >= .1
    else:
        assert run["status"] == "HELD" and run["reason"] == "CHARGE_STALLED"
        assert not goals and not report["visits"] and report["missed"] == ["W1", "W2", "HOME"]
        assert not any(any(s["command"]) for s in report["samples"])
    return dict(run=run, visits=report["visits"], charges=report["charges"], missed=report["missed"],
                distance_m=report["distance_m"], samples=len(report["samples"]), events=report["events"])


def trial(campus, db, stalled):
    patrol = Patrol(db, campus, mode="MOCK", clock=lambda: 1800000000.)
    try:
        operator = Operator(patrol)
        routes = []
        for name, points in zip(("전정대 한 바퀴", "도서관 왕복"), campus.demo_points(), strict=True):
            saved = operator.command("save", name=name, points=points)
            operator.command("approve", **saved)
            routes.append(saved["route_id"])
        state = operator.call("state")
        assert state["robot"]["soc"] == .55 and all(r["approved"] for r in state["routes"])
        items = [operator.command("enqueue", route_id=rid, scheduled_at=state["now"]+5*i)["item_id"]
                 for i, rid in enumerate(routes)]
        queued = operator.call("state")["queue"]
        assert [r["id"] for r in queued] == items and queued[1]["scheduled_at"] == state["now"] + 5
        operator.command("arm")
        handoff = None if stalled else operator.handoff()
        injected = False
        # Do not confuse the one-tick IDLE between jobs with completion.
        for _ in range(800):
            operator.step(20)
            current = operator.call("state")
            if stalled and not injected and current["robot"]["charging"]:
                operator.command("charge_stalled")
                injected = True
            if current["queue_state"] == "HELD":
                assert injected and current["reason"] == "CHARGE_STALLED", current["reason"]
                operator.step(40)
                current = operator.call("state")
                assert current["phase"] == "HELD" and current["robot"]["stopped"]
                assert not current["robot"]["docked"] and not current["robot"]["charging"]
                break
            if not current["queue"] and len(current["runs"]) == 2:
                assert not stalled and current["phase"] == "IDLE" and current["robot"]["stopped"]
                break
        else:
            raise AssertionError("M24 queue timeout")
        runs = [r["id"] for r in reversed(current["runs"])]
        assert len(runs) == len(set(runs)) == 2
        if handoff:
            assert runs[0] == handoff["run_id"]
        reports = [operator.app.handle("report", operator.token, run) for run in runs]
        events = operator.app.handle("events", operator.token, 0)
        operator.call("release")
    finally:
        patrol.close()

    # An actual Patrol restart deliberately changes an unfinished run to RESTART.
    # Read the committed evidence without starting a second writer.
    restored = sqlite3.connect(db.as_uri() + "?mode=ro", uri=True)
    restored.row_factory = sqlite3.Row
    try:
        for report in reports:
            run = report["run"]
            record = dict(restored.execute("SELECT * FROM runs WHERE id=?", (run["id"],)).fetchone())
            record["provenance"] = json.loads(record["provenance"])
            assert record == run
            for table in ("visits", "charges"):
                records = restored.execute(f"SELECT * FROM {table} WHERE run_id=? ORDER BY rowid", (run["id"],))
                assert [dict(row) for row in records] == report[table]
        result = [audit_run(campus, report, route, item, i == 0 or not stalled)
                  for i, (report, route, item) in enumerate(zip(reports, state["routes"], items, strict=True))]
        queue = [dict(row) for row in restored.execute("SELECT * FROM queue_items ORDER BY id")]
        assert sum(e["kind"] == "REQUEST" and e["detail"]["action"] == "arm" for e in events) == 1
        assert [row["kind"] for row in queue] == ["PATROL", "PATROL", "CHARGE"]
        assert [row["id"] for row in queue[:2]] == items and queue[2]["parent_id"] == items[1]
        assert [q["status"] for q in queue] == ["SUCCEEDED"] + ["HELD" if stalled else "SUCCEEDED"] * 2
        first, second = reports
        if handoff:
            assert [e["detail"]["reason"] for e in first["events"] if e["kind"] == "HELD"] == [
                "PAUSED", "DISCONNECTED"]
            assert [e["detail"]["attempt"] for e in first["events"] if e["kind"] == "REACTIVATED"] == [2, 3]
            assert any(r["control"] == "TELEOP" and r["command"][0] > 0 for r in first["samples"])
        assert first["run"]["ended_at"] <= second["run"]["started_at"]
        assert queued[1]["scheduled_at"] < first["run"]["ended_at"]
        assert first["run"]["final_soc"] == second["run"]["initial_soc"]
        assert not first["charges"]
        charge, = second["charges"]
        distance = sum(length(s["path"]) for s in second["segments"])
        assert distance > 250 and math.isclose(charge["required_soc"], .1 + distance * .002 + 2 * .002)
        assert charge["kind"] == "PRE" and charge["item_id"] == queue[2]["id"]
        assert charge["initial_soc"] < charge["required_soc"]
        assert charge["docked_at"] <= charge["started_at"] <= charge["ended_at"] <= charge["separated_at"]
        assert not any(any(s["command"]) for s in second["samples"] if s["at"] <= charge["separated_at"])
        if stalled:
            assert charge["final_soc"] < charge["required_soc"]
            assert charge["ended_at"] - charge["started_at"] >= 5.
        else:
            assert charge["final_soc"] >= charge["required_soc"]
            assert charge["separated_at"] < min(e["at"] for e in second["events"] if e["kind"] == "GOAL")
        return dict(handoff=handoff, reports=result, queue=queue, planned_library_m=distance,
                    time_s=operator.ticks/20, armed_once=True, passed=True)
    finally:
        restored.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for option in ("map", "terrain", "output"):
        cli.add_argument("--" + option, required=True, type=Path)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    campus = CampusMap.load(args.map, sim_nogo_yaml=args.terrain)
    assert campus.sim_nogo and not campus._synthetic
    with TemporaryDirectory() as directory:
        result = dict(mode="MOCK", simulation_only=True, hardware_approved=False, robots_per_run=1,
                      map=campus.metadata(), complete=trial(campus, Path(directory) / "complete.db", False),
                      stall=trial(campus, Path(directory) / "stall.db", True))
    args.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    print("M24 MOCK passed two campus missions, manual handoff, disconnect and stalled pre-charge")

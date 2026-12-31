# SPDX-License-Identifier: Apache-2.0
"""Handoff reasons must come from saved visits, not current route names or a cached status."""
from contextlib import closing

import pytest

from hn_gateway.gateway import Gateway
from hn_patrol.engine import Observation, Patrol
from hn_patrol.handoff import unfinished
from hn_patrol.inspection import panel_frame
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


@pytest.fixture
def sim():
    clock = [1_800_000_000.]
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", clock=lambda: clock[0])) as p:
        p.enable_sensor_inspection()
        points = p.map.demo_points()[0]
        points[1]["name"] = points[0]["name"]
        saved = p.command("save", "save", name="same label", points=points)
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        goal = p.tick(Observation(*p.map.station))
        assert p.arrive(goal["id"], goal["run_id"], 1)
        obs = Observation(goal["x"], goal["y"])
        assert p.tick(obs) is None and p.state["phase"] == "INSPECT"
        yield p, clock, goal, obs


def capture(p, g, value):
    frame = None if value is None else panel_frame(value)
    return p.inspect_frame(frame, run_id=g["run_id"], attempt=g["attempt"], waypoint=g["name"],
                           goal_id=g["id"], captured_at=None if frame is None else p.clock())


@pytest.mark.parametrize("level,reason", [(None, "MISSING"), (125, "AMBIGUOUS"), ("late", "INSPECTION_TIMEOUT")])
def test_unconfirmed_and_unvisited_are_distinct_after_early_return(sim, level, reason):
    p, clock, g, obs = sim
    if level == "late":
        clock[0] += 11
        p.tick(obs)
    else:
        assert capture(p, g, level)
    assert p.state["reason"] == "INSPECTION_UNKNOWN"
    p.command("return", "return")
    back = p.tick(obs)
    assert back["kind"] == "RETURN" and p.arrive(back["id"], g["run_id"], 2)
    p.tick(Observation(*p.map.station))
    report = p.report(g["run_id"])
    assert report["missed"] == ["W1", "W1", "HOME"]
    rows = report["unfinished"]
    assert [(r["idx"], r["status"], r["reason"]) for r in rows] == [
        (0, "UNCONFIRMED", reason), (1, "UNVISITED", "EARLY_RETURN"),
        (2, "RETURN_SUBSTITUTED", "EARLY_RETURN")]
    unknown, = [e for e in report["events"] if e["kind"] == "UNKNOWN"]
    assert rows[0]["event_id"] == unknown["id"]
    unknown["detail"]["inspection"]["run_id"] = "different"
    assert unfinished(report)[0]["reason"] == "INSPECTION_EVIDENCE"


def test_successful_reinspection_supersedes_the_failed_attempt(sim):
    p, _, g, obs = sim
    assert capture(p, g, 125)
    p.command("retry", "resume")
    new = p.tick(obs)
    assert p.arrive(new["id"], g["run_id"], 2)
    p.tick(obs)
    assert capture(p, new, 40)
    report = p.report(g["run_id"])
    assert [v["result"] for v in report["visits"]] == ["UNKNOWN", "NORMAL"]
    assert [r["idx"] for r in unfinished(report)] == [1, 2]
    assert unfinished(dict(report, missed=None, segments=[])) is None


def test_distant_ack_invalidates_viewers_without_repeating_after_retry():
    with closing(Patrol(":memory:", CampusMap.synthetic())) as p:
        app = Gateway(p, Simulator(p))
        owner = app.handle("claim", body={"operator": "SIM"})["token"]
        with p.transaction():
            key = p.event("INCIDENT", name="W2")
            for n in range(460):
                p.event("INFO", name=str(n))
        s = app.handle("state", owner)
        assert s["events"][0]["id"] > key and s["ack_version"] == 0
        req = dict(action="ack", request_id="same-ack", ticket=s["session"]["ticket"],
                   params=dict(event_id=key, note="confirmed"))
        app.handle("command", owner, req)
        app.handle("command", owner, req)
        observer = app.handle("state")
        assert observer["event_stream"] == s["event_stream"] and observer["ack_version"] == 1
        assert app.handle("events", body=key-1)[0]["note"] == "confirmed"
        assert Gateway(p, Simulator(p)).event_stream != app.event_stream

# SPDX-License-Identifier: Apache-2.0
"""M27 run evidence. SIM supplies observations directly. MOCK uses the local gateway and kinematics."""
from contextlib import closing
from dataclasses import replace
import hashlib
import math

import pytest

from hn_gateway.gateway import Gateway
from hn_patrol.engine import Observation, Patrol
from hn_patrol.inspection import panel_frame, verify_inspection
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


@pytest.fixture
def sim():
    now = [1_800_000_000.]
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", clock=lambda: now[0])) as p:
        p.enable_sensor_inspection()
        points = p.map.demo_points()[0]
        points[0]["yaw"] = math.pi - .05
        # A task may visit the same panel twice. Bind evidence to each visit.
        points.append(dict(points[0], name="W3"))
        saved = p.command("save", "save", name="panel revisit", points=points)
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        first = p.tick(Observation(*p.map.station))
        yield p, now, first


def _capture(p, goal, level):
    return p.inspect_frame(panel_frame(level), run_id=goal["run_id"], goal_id=goal["id"],
                           attempt=goal["attempt"], waypoint=goal["name"], captured_at=p.clock())


def _arrive(p, goal):
    return p.arrive(goal["id"], goal["run_id"], goal["attempt"])


@pytest.mark.parametrize("fault,reason", [("yaw", "ARRIVAL_MISMATCH"), ("position", "ARRIVAL_MISMATCH"),
                                          ("rotating", "STOP_UNCONFIRMED"), ("failed", "NAV_FAILED")])
def test_f13_sim_arrival_guard(sim, fault, reason):
    p, now, g = sim
    assert not _capture(p, g, 220)
    assert p.arrive(g["id"], g["run_id"], g["attempt"], success=fault != "failed")
    at_goal = Observation(g["x"], g["y"], g["yaw"])
    if fault == "rotating":
        now[0] += 5.1
    measured = dict(yaw=replace(at_goal, yaw=0.), position=replace(at_goal, x=g["x"]-.45),
                    rotating=replace(at_goal, angular_speed=.1), failed=at_goal)
    assert p.tick(measured[fault]) is None
    assert p.tick(at_goal) is None and not _capture(p, g, 220)
    report = p.report(g["run_id"])
    assert (report["run"]["status"], report["run"]["reason"]) == ("HELD", reason)
    assert not report["visits"] and report["missed"] == ["W1", "W2", "W3", "HOME"]
    assert not any("inspection" in e["detail"] for e in report["events"])


def test_f13_sim_repeated_panel(sim):
    p, now, first = sim
    run, g = first["run_id"], first
    for name, level in (("W1", 220), ("W2", 40), ("W3", 125), ("W3", 40)):
        assert g["name"] == name and _arrive(p, g)
        now[0] += .5
        # The two yaw representations on either side of pi are 0.1 rad apart.
        obs = Observation(g["x"], g["y"], -math.pi+.05 if g["yaw"] else 0.)
        assert p.tick(obs) is None and p.state["phase"] == "INSPECT"
        if name == "W3":
            assert not _capture(p, first, 220)
        assert _capture(p, g, level)
        assert not _capture(p, g, level)
        if level == 125:
            before = p.report(run)
            assert before["missed"] == ["W3", "HOME"] and before["run"]["reason"] == "INSPECTION_UNKNOWN"
            unknown, = [e for e in before["events"] if e["kind"] == "UNKNOWN"]
            p.command("ack", "ack", event_id=unknown["id"], operator="Reviewer", note="Retry W3")
            assert p.tick(obs) is None and p.snapshot()["queue_state"] == "HELD"
            p.command("retry", "resume")
        now[0] += .5
        g = p.tick(obs)
    assert g["name"] == "HOME" and _arrive(p, g)
    p.tick(Observation(*p.map.station))
    report = p.report(run)
    assert not report["missed"] and report["run"]["status"] == "SUCCEEDED"
    assert [(v["name"], v["attempt"], v["result"]) for v in report["visits"]] == [
        ("W1", 1, "INCIDENT"), ("W2", 1, "NORMAL"), ("W3", 1, "UNKNOWN"),
        ("W3", 2, "NORMAL"), ("HOME", 2, "ARRIVED")]
    events = [e for e in report["events"] if "inspection" in e["detail"]]
    visits = report["visits"][:-1]
    assert len({v["evidence"] for v in visits}) == 4
    for event, visit, level in zip(events, visits, (220, 40, 125, 40), strict=True):
        reading = verify_inspection(event, visit)
        assert reading["sha256"] == hashlib.sha256(panel_frame(level)).hexdigest()
        assert reading["run_id"] == run and reading["source"] == "SIM_PANEL"
        assert reading["captured_at"] == event["at"] and reading["pose"][:2] == event["detail"]["xy"]
        assert event["detail"]["severity"] == ("INFO" if level == 40 else "WARNING")
    assert events[2]["ack_by"] == "Reviewer" and events[2]["note"] == "Retry W3"
    with pytest.raises(ValueError, match="INSPECTION_EVIDENCE"):
        verify_inspection(events[1], visits[3])  # Identical pixels from a different visit.


@pytest.mark.parametrize("reason", ["OBSTACLE", "NO_PROGRESS", "LOCALIZATION_LOST", "OFF_ROUTE"])
def test_f16_sim_recovery(sim, reason):
    p, now, g = sim
    base = Observation(*p.map.station)
    if reason == "OBSTACLE":
        problem = replace(base, obstacle=True)
        assert p.tick(problem) is None and p.snapshot()["phase"] == "WAIT_CLEAR"
        now[0] += 3.
    elif reason == "NO_PROGRESS":
        now[0] += 5.1
        problem = base
    elif reason == "OFF_ROUTE":
        problem = replace(base, y=1.)
    else:
        problem = replace(base, nav_fault=reason)
    assert p.tick(problem) is None
    assert p.tick(base) is None and not _arrive(p, g)
    report = p.report(g["run_id"])
    assert report["run"]["reason"] == reason and report["run"]["status"] == "HELD"
    assert not report["visits"] and report["missed"][0] == "W1"
    p.command("resume", "resume")
    fresh = p.tick(base)
    assert (fresh["run_id"], fresh["name"], fresh["attempt"]) == (g["run_id"], "W1", 2)
    assert fresh["id"] != g["id"] and not _arrive(p, g)


@pytest.fixture
def mock_app(tmp_path):
    with closing(Patrol(tmp_path/"events.db", CampusMap.synthetic(), clock=lambda: 1_800_000_000.)) as p:
        sim = Simulator(p)
        sim.seed_demo()
        app = Gateway(p, sim, clock=lambda: sim.now/8, speed=8)
        owner = app.handle("claim", body={"operator": "Day"})["token"]
        p.command("enqueue", "enqueue", route_id=1)
        p.command("arm", "arm")
        app.tick(.5)
        yield app, owner


def test_f14_mock_offline_replay(mock_app):
    app, owner = mock_app
    state = app.handle("state", owner)
    cursor = state["events"][-1]["id"]
    assert state["robot"]["speed"] > 0
    app.handle("release", owner, {})
    # A local fault occurs without a connected operator. No web injection rights.
    app.sim.inject("estop")
    app.tick(.6)
    other = app.handle("claim", body={"operator": "Night"})["token"]
    page = app.handle("events", body=cursor)
    assert page == app.handle("events", body=cursor)
    assert not app.handle("events", body=page[-1]["id"])
    alert, = [e for e in page if e["kind"] == "MOCK_ESTOP_LATCHED"]
    assert alert["run_id"] == state["run_id"] and not alert["ack_by"]
    token = app.handle("state", other)["session"]["ticket"]
    ack = dict(request_id="night-ack", ticket=token, action="ack", params=dict(event_id=alert["id"], note="Inspect"))
    with pytest.raises(PermissionError):
        app.handle("command", owner, ack)
    assert app.handle("command", other, ack) == app.handle("command", other, ack) == {"ok": True}
    app.tick(.1)
    live = app.handle("state", other)
    assert live["queue_state"] == "HELD" and live["robot"]["estop_latched"] and not any(live["robot"]["command"])
    saved = app.handle("events", body=alert["id"]-1)[0]
    assert (saved["id"], saved["ack_by"], saved["note"]) == (alert["id"], "Night", "Inspect")
    assert saved["ack_at"] >= alert["at"]


def test_f19_mock_early_return_report(mock_app, tmp_path):
    app, owner = mock_app
    app.sim.inject("incident")
    app.tick(3.)
    live = app.handle("state", owner)
    run = live["run_id"]
    assert live["goal"]["name"] == "W2" and live["remaining_m"] > 0 and live["eta_s"] > 0
    app.handle("command", owner, dict(request_id="early-return", action="return", ticket=live["session"]["ticket"],
                                     params=dict(run_id=run, expected_queue_version=live["queue_version"])))
    app.tick(6.)
    report = app.handle("report", body=run)
    result = report["run"]
    assert result["id"] == run and (result["status"], result["reason"]) == ("CANCELED", "EARLY_RETURN")
    assert report["revision"] == 1 and report["segments"] == live["routes"][0]["segments"]
    assert report["missed"] == ["W2", "HOME"]  # EARLY_RETURN is distinct from a scheduled HOME visit.
    visit, = report["visits"]
    assert (visit["name"], visit["result"]) == ("W1", "INCIDENT")
    events = report["events"]
    incident, = [e for e in events if e["kind"] == "INCIDENT"]
    assert incident["detail"]["evidence"] == visit["evidence"] and incident["detail"]["source"] == "MOCK"
    assert events[-1]["kind"] == "FINISHED" and events[-1]["detail"]["measured_stop"]
    assert events[-1]["detail"]["xy"] == pytest.approx(live["station"])
    meta = result["provenance"]
    assert (meta["mode"], meta["robot"], meta["map_version"]) == ("MOCK", "HYPER-v1", live["map_version"])
    assert meta["code_sha256"] == app.patrol.code_id and meta["parameters"] == vars(app.patrol.energy)
    assert meta["joint_feedback"] is None and meta["firmware"] is None
    samples = report["samples"]
    assert all(r["run_id"] == run for r in [*samples, *events, visit])
    assert report["trajectory"] == [[s["x"], s["y"]] for s in samples]
    assert report["distance_m"] > 1.4 and any(s["command"][0] > 0 and s["speed"] > 0 for s in samples)
    at_alert = next(s for s in samples if s["at"] >= incident["at"])
    assert at_alert["goal_id"] == visit["goal_id"] and not any(at_alert["command"])
    assert [at_alert["x"], at_alert["y"]] == incident["detail"]["xy"]
    app.patrol.close()
    with closing(Patrol(tmp_path/"events.db", CampusMap.synthetic())) as restored:
        assert restored.report(run) == report

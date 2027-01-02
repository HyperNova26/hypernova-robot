# SPDX-License-Identifier: Apache-2.0
"""M25 interlocks when a hold outlives a canceled run or a stale web reply."""
from contextlib import closing
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway.sensor_gateway import SensorGateway
from hn_patrol.campus_guard import CampusGuard
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol


@pytest.fixture
def app():
    p = Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)
    p.map._synthetic = False
    p.control_version = "M9-Web-Campus-v3"
    p.campus_status = lambda: dict(ready=True, reason="READY")
    p.tick(Observation(0., 0.))
    driver = SimpleNamespace(live=True, patrol=p, canceling=False, follow=SimpleNamespace(server_is_ready=lambda: True),
                             observation=lambda *_: Observation(0., 0.), revoke=Mock())
    monitor = SimpleNamespace(inputs=SimpleNamespace(campus=p.map), guard=SimpleNamespace(evidence={"stamp_ns": 0}))
    estimator = Mock(last_scan=1.)
    estimator.status.side_effect = lambda _t: dict(latched=True, ready=True, reason="OBSTACLE_BLOCKED", clear_s=.5)
    estimator.resume.return_value = True
    world = SimpleNamespace(driver=driver, gait=None, live=True, campus_monitor=monitor, steps=50, commands=[[0]*4],
                            docked=False, charging=False, sensors=SimpleNamespace(estimator=estimator))
    try:
        yield SensorGateway(p, world)
    finally:
        p.close()


def test_new_arm_after_cancel_requires_clear_grid_and_explicit_new_request(app):
    estimator = app.sim.sensors.estimator
    old = app.patrol.state["queue_version"]
    with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
        app._command("a", "arm", {})
    app.sim.campus_monitor.guard.evidence["stamp_ns"] = 500_000_000
    with pytest.raises(ValueError, match="QUEUE_VERSION"):
        app._command("a", "arm", dict(expected_queue_version=old+1))
    estimator.resume.assert_not_called()
    app._command("a", "arm", dict(expected_queue_version=old))
    estimator.resume.assert_called_once_with(1., stopped=True)
    app.patrol.command("hold", "pause")
    app._command("a", "arm", dict(expected_queue_version=old))
    assert app.patrol.state["phase"] == "HELD"
    assert estimator.resume.call_count == 1


def test_hold_cannot_be_bypassed_by_return_or_old_resume(app):
    app.sim.campus_monitor.guard.evidence["stamp_ns"] = 600_000_000
    for action in ("return", "resume"):
        with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
            app._command("blocked", action, {})
    app.sim.sensors.estimator.resume.assert_not_called()


def test_reviewed_return_after_a_passenger_clears_requires_fresh_grid_and_matching_approval(app):
    with closing(drawn_patrol(":memory:", CampusMap.synthetic(), clock=lambda: 100.)) as patrol:
        app.patrol = app.driver.patrol = patrol
        saved = patrol.command("save", "save", name="library", points=[[1., 0.], [3., 0.]])
        patrol.command("approve", "approve", **saved)
        patrol.command("enqueue", "enqueue", route_id=saved["route_id"])
        patrol.command("arm", "arm")
        first = patrol.tick(Observation(0., 0.))
        w1 = Observation(1., 0., control="NONE", soc=.103)
        app.driver.observation = lambda *_: w1
        assert patrol.arrive(first["id"], first["run_id"], first["attempt"])
        patrol.tick(Observation(1., 0.))
        patrol.tick(Observation(1., 0.))
        patrol.command("pause", "pause")
        patrol.require_rejoin()
        patrol.tick(w1)
        snap = patrol.snapshot()
        assert not snap["detour"] and snap["return_review"]
        params = dict(run_id=snap["run_id"], expected_queue_version=snap["queue_version"],
                      return_token=snap["return_review"]["token"])
        resume = app.sim.sensors.estimator.resume
        with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
            app._command("stale-map", "return", params)
        app.sim.campus_monitor.guard.evidence["stamp_ns"] = 600_000_000
        with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
            app._command("stale-review", "return", dict(params, return_token="old"))
        with pytest.raises(ValueError, match="QUEUE_VERSION"):
            app._command("old-queue", "return", dict(params, expected_queue_version=0))
        resume.assert_not_called()
        app._command("approved", "return", params)
        resume.assert_called_once_with(1., stopped=True)
        assert patrol.tick(w1)["kind"] == "RETURN"


def test_costmap_expires_after_corridor_clears_stop_and_poll_still_work(app):
    w, d = app.sim, app.driver
    d.goal = d.handle = None
    d.cancel_unconfirmed = False
    d.actions = d.canceled = 0
    d.events, d.diag = [], {}
    d.motion = SimpleNamespace(active=False, mode=0, reason="STOP", generation=0)
    w.blocked_reason, w.sensor_stop_confirmed, w.step = "", lambda: True, Mock()
    token = app.handle("claim", body={"operator": "test"})["token"]
    app.patrol.map.sim_nogo = True
    guard = w.campus_monitor.guard = CampusGuard(app.patrol.map)
    guard._gid = b"map"
    guard._reject("NAV2_COSTMAP_STALE")
    app.patrol.campus_status = lambda: dict(ready=False, reason=guard.reason)
    assert guard.evidence is None
    state = app.handle("state", token)
    assert not state["nav2"]["sensors"]["ready"]
    assert not state["nav2"]["ready"]
    app.handle("command", token, {"action": "stop", "request_id": "stale-stop"})
    app.tick(app.period)
    w.step.assert_called_once()
    after = app.handle("state", token)
    assert after["queue_state"] == "HELD"
    assert after["nav2"]["reason"] == "NAV2_COSTMAP_STALE"
    with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
        app._command("stale-arm", "arm", {})
    w.sensors.estimator.resume.assert_not_called()

# SPDX-License-Identifier: Apache-2.0
"""M25 interlocks when a hold outlives a canceled run or a stale web reply."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway.sensor_gateway import SensorGateway
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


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

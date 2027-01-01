# SPDX-License-Identifier: Apache-2.0
"""M42 guard handshake on the gateway clock, without ROS or a physical device."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from hn_gateway.patrol_gateway import PatrolGateway
from hn_gateway.recovery_gateway import RecoveryGateway


@pytest.fixture
def app(monkeypatch):
    monkeypatch.setattr(PatrolGateway, "tick", lambda self, dt: None)
    monkeypatch.setattr(PatrolGateway, "_connection", lambda self, connected: None)
    gateway = RecoveryGateway.__new__(RecoveryGateway)
    gateway.clock = Mock(return_value=10.)
    gateway.token, gateway.lease = "owner", 12.
    gateway._manual = NS(generation=0)
    gateway.driver = NS(assessment=NS(eligible=False, estop_latched=False, assessed_steady_ms=9876),
                        motion=NS(mode=0), station_available=True)
    gateway.sim = NS(charging=False, docked=False, drive=NS(fault="", event=None),
                     campus_monitor=NS(status=lambda: {"ready": True}), sensor_stop_confirmed=lambda: True,
                     sensors=NS(scan=None, review_socket=Mock()))
    gateway._status = lambda: {"ready": True, "latched": False}
    gateway._observation = lambda connected: NS(xy=(1., 2.), yaw=.1)
    state = dict(lost=True, phase="HELD", queue_state="HELD", queue_version=7,
                 early=False, charge_id=None, goal=None, detour=None)
    proof = NS(token="fix", pose=[1., 2., .1], reason="")
    receipts = {}

    def commit(request, action, **params):
        assert action == "confirm_position" and params["token"] == proof.token
        if request not in receipts:
            state.update(confirmed_position=proof.token, queue_version=state["queue_version"]+1)
            receipts[request] = {"ok": True}
        return receipts[request]

    def abandon(reason):
        state.pop("confirmed_position", None)
        state["detour"] = proof.token = None
        proof.reason = reason

    gateway.patrol = NS(storage_fault=False, state=state, position=proof, command=Mock(side_effect=commit),
                        position_current=Mock(side_effect=lambda: bool(proof.token)), abandon_fix=abandon)
    return gateway


def confirm(app):
    return app._command("request-1", "confirm_position", {"token": "fix"})


def test_durable_replay_does_not_resend_or_extend_guard_deadline(app):
    assert confirm(app) == {"ok": True}
    app.clock.return_value = 10.999
    assert confirm(app) == {"ok": True}
    app.sim.sensors.review_socket.send.assert_called_once_with(b"CHECK 9876")
    app.tick(.02)
    assert app.patrol.state["confirmed_position"] == "fix"
    app.clock.return_value = 11.
    app.tick(.02)
    assert app.patrol.position.reason == "GUARD_HELD"
    assert not app.patrol.state.get("confirmed_position")
    with pytest.raises(ValueError, match="POSITION_CHANGED"):
        confirm(app)


def test_guard_socket_failure_revokes_even_a_committed_confirmation(app):
    app.sim.sensors.review_socket.send.side_effect = BlockingIOError()
    with pytest.raises(ValueError, match="GUARD_UNAVAILABLE"):
        confirm(app)
    assert app.patrol.state["queue_version"] == 8
    assert app.patrol.position.reason == "GUARD_UNAVAILABLE" and not app.patrol.position.token
    assert not app.patrol.state.get("confirmed_position")


@pytest.mark.parametrize("cause,reason", [("disconnect", "DISCONNECTED"), ("estop", "WAIT_FOR_SAFE_STOP"),
                                          ("lease", "WAIT_FOR_SAFE_STOP"), ("stale", "SCAN_STALE")])
def test_new_interlock_withdraws_position_and_path(app, cause, reason):
    confirm(app)
    app.driver.assessment.eligible = True
    app.patrol.state["detour"] = {"token": "path"}
    if cause == "disconnect":
        app._connection(False)
    else:
        if cause == "estop":
            app.driver.assessment.estop_latched = True
        elif cause == "lease":
            app.clock.return_value = app.lease
        else:
            app.patrol.position_current.side_effect = lambda: False
        app.tick(.02)
    assert app.patrol.position.reason == reason and not app.patrol.state["detour"]
    with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
        app._command("late", "resume", {"detour_token": "path"})
    with pytest.raises(ValueError, match="POSITION_CHANGED"):
        confirm(app)
    assert app.patrol.command.call_count == 1


def test_guard_response_alone_cannot_rearm_or_return(app):
    confirm(app)
    app.driver.assessment.eligible = True
    app.clock.return_value = 11.1
    app.tick(.02)
    assert app.patrol.state["confirmed_position"] == "fix"
    for action in ("arm", "resume", "return"):
        with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
            app._command("no-review", action, {})
    assert app.patrol.command.call_count == 1

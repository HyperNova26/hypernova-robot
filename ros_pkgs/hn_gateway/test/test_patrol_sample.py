# SPDX-License-Identifier: Apache-2.0
"""Post-tick telemetry follows the public SIM state without reading the full UI."""
from dataclasses import replace
import json
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from hn_gateway.patrol_gateway import PatrolGateway
from hn_patrol.engine import Observation
from trials.sim_http_trial import summary


@pytest.fixture
def app():
    gateway = PatrolGateway.__new__(PatrolGateway)
    gateway.token, gateway.clock = "operator", lambda: 1.
    gateway._diagnostics = None
    gateway._manual = NS(snapshot=lambda o: {})
    s = dict(queue_state="ARMED", phase="NAV", reason="", run_id="run", idx=1, charge_id=None)
    gateway.patrol = NS(state=s, snapshot=lambda: dict(s, detour=None), storage_fault=False, campus_status=None)
    motion = NS(active=True, issued_ms=980, expires_ms=1060, reason="ACTIVE", generation=2)
    robot = NS(header=NS(stamp=NS(sec=1, nanosec=0), frame_id="pair360_map"), pose_validity=NS(value=1))
    d = gateway.driver = NS(motion=motion, actions=2, canceled=0, events=[], goal=dict(name="W2"),
                            diag=dict(reason="READY"), canceling=False, cancel_unconfirmed=False,
                            handle=NS(accepted=True), follow=NS(server_is_ready=lambda: True), robot=robot,
                            observed=995, current=Observation(1., 2., speed=.3, stopped=False, yaw=.4))
    d.observation = lambda connected, cmd: replace(d.current, command=cmd, connected=connected)
    drive = NS(halt=None, event=None, fault="", status=lambda: dict(feedback_axes=0 if drive.halt else 12),
               stop_observation=lambda: dict(state="PENDING"))
    rig = NS(estimator=NS(status=lambda t: dict(ready=True, latched=False, clear_s=t)),
             camera=NS(view=lambda now: None))
    gateway.sim = NS(driver=d, sensors=rig, drive=drive, steps=25, commands=[[.5, .3, 0., .1]],
                     sensor_stop_confirmed=lambda: False, docked=False, charging=False, blocked_reason="")
    return gateway


@pytest.mark.parametrize("event,reason", [
    ("running", "READY"), ("expired", "READY"), ("canceling", "READY"), ("lost", "LOCALIZATION_LOST"),
    ("hold", "SIM_RESTART_REQUIRED"), ("fault", "LINK_FAULT"), ("station", "INTERVENTION"),
])
def test_sample_matches_the_recorded_subset_of_snapshot(app, event, reason):
    d, w = app.driver, app.sim
    if event == "expired":
        d.motion.expires_ms = 1000
    if event == "canceling":
        d.canceling = d.cancel_unconfirmed = True
    if event == "lost":
        w.sensors.estimator.status = lambda t: dict(ready=False, latched=True, reason="LOCALIZATION_LOST")
    if event in ("hold", "fault", "station"):
        w.drive.event = 0
        app.patrol.state.update(phase="HELD", reason="MOTION_LEASE_EXPIRED")
    if event == "fault":
        w.drive.halt, w.drive.fault = True, "LINK_FAULT"
    if event == "station":
        d.current = replace(d.current, station_available=False)
    s = app.snapshot()
    n, r = s["nav2"], s["robot"]
    expected = dict(summary(s), step=w.steps, soc=r["soc"], yaw=r["yaw"], idx=s["idx"],
                    physics=n["physics"], sensors=n["sensors"], stop=n.get("stop_observation"),
                    stopped=w.sensor_stop_confirmed(), goal=n["goal"], charge=s["charge_id"])
    assert n["reason"] == reason and n["ready"] == (event in ("running", "expired"))
    assert n["active"] == (event != "expired")
    assert n["phase"] == ("CANCEL_UNCONFIRMED" if event == "canceling" else "FOLLOWING")
    assert app.patrol_sample() == expected


def test_sample_uses_current_values_and_does_not_issue_tickets_or_query_history(app):
    forbidden = Mock(side_effect=AssertionError("unexpected dashboard access"))
    app.handle = app.snapshot = app.patrol.snapshot = app._issue_ticket = forbidden
    app.sim.sensors.camera.view = app.driver.follow.server_is_ready = forbidden
    app.driver.current = replace(app.driver.current, x=4., soc=float("nan"))
    sample = app.patrol_sample()
    assert sample["xy"] == [4., 2.] and sample["soc"] is None
    before = json.dumps(sample, allow_nan=False)
    app.sim.steps += 1
    app.sim.commands[-1][1] = 0.
    app.driver.current = replace(app.driver.current, x=5.)
    app.driver.goal["name"] = "HOME"
    app.patrol.state.update(phase="INSPECT", idx=2)
    assert app.patrol_sample()["xy"] == [5., 2.]
    assert json.dumps(sample, allow_nan=False) == before
    forbidden.assert_not_called()

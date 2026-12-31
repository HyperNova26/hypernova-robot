# SPDX-License-Identifier: Apache-2.0
"""M24 admission and final input checks without any ROS graph."""
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway.sim_gateway import SimGateway
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


class Rig:
    def __init__(self, patrol):
        self.now = 20.
        self.patrol = patrol
        self.obs = Observation(0., 0., control="NONE")
        self.motion = SimpleNamespace(mode=0, generation=0, reason="STOP", active=False,
                                      AUTO=1, TELEOP=2, issued_ms=0, expires_ms=0)
        self.driver = d = SimpleNamespace(
            patrol=patrol, live=True, gen=0, goal=None, canceling=False, cancel_unconfirmed=False,
            motion=self.motion, assessment=SimpleNamespace(eligible=True), diag={"reason": "READY", "teleop_eligible": "true"},
            handle=None, actions=0, canceled=0, events=[], revoke=Mock(),
            observation=lambda link, cmd: replace(self.obs, connected=link, command=cmd),
            follow=SimpleNamespace(server_is_ready=Mock(return_value=True)),
            acquire_manual=self.acquire, teleop_keys=Mock(return_value=True),
            manual_app=Mock(return_value=True), source_times=lambda: (int(self.now * 1000),) * 3)
        # Keep real Patrol command and queue rules. Only the ROS graph is stubbed.
        patrol.map._synthetic = False
        patrol.campus_status = lambda: dict(ready=True, reason="READY")
        patrol.control_version = "M9-Web-Campus-v3"
        monitor = SimpleNamespace(inputs=SimpleNamespace(campus=patrol.map))
        self.world = w = SimpleNamespace(live=True, driver=d, commands=[[0., 0., 0., 0.]],
                                         campus_monitor=monitor, lease_trial=None, gait=None,
                                         steps=0, docked=False, charging=False, blocked_reason="", step=Mock())
        self.app = SimGateway(patrol, w, teleop=True)
        self.app.clock = lambda: self.now
        self.token = self.app.handle("claim", body={"operator": "SIM"})["token"]
        self.seq = 0
        self.pause()

    def acquire(self):
        self.driver.gen += 1
        self.driver.started = int(self.now * 1000)

    def pause(self):
        self.patrol.command("pause", "pause")

    def state(self):
        return self.app.handle("state", self.token)

    def ticket(self):
        return self.state()["session"]["ticket"]

    def send(self, **params):
        self.seq += 1
        return self.app.handle("teleop", self.token, dict(seq=self.seq, **params))

    def prepare(self):
        return self.send(ticket=self.ticket(), pressed=False, prepare=True)["generation"]

    def arm(self):
        gen = self.prepare()
        self.now += .02
        self.motion.mode, self.motion.generation, self.motion.reason = 2, gen, "WAIT_APP"
        self.app.handle("heartbeat", self.token, dict(seq=gen, ticket=self.ticket()))
        self.motion.reason = "WAIT_TELEOP"
        self.now += .02
        assert self.state()["teleop"]["fresh"]
        return gen

    def press(self, **updates):
        args = dict(generation=self.driver.gen, pressed=True, ticket=self.ticket(),
                    keys="KeyW", vx=.45, vy=0, wz=0)
        self.send(**dict(args, **updates))

    def moving(self):
        gen = self.arm()
        self.press()
        self.motion.reason, self.motion.active = "ACTIVE", True
        self.motion.issued_ms = int(self.now * 1000)
        self.motion.expires_ms = self.motion.issued_ms + 80
        return gen


@pytest.fixture
def rig():
    p = Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)
    try:
        yield Rig(p)
    finally:
        p.close()


def test_requires_explicit_campus_opt_in_and_never_exposes_injection(rig):
    with pytest.raises(ValueError, match="SIM_CONTROL_UNAVAILABLE"):
        rig.app.handle("inject", rig.token, {})
    with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
        SimGateway(rig.patrol, rig.world, teleop=True)
    rig.world.manual = None
    rig.patrol.map._synthetic = True
    rig.patrol.control_version = "M8-Web-Nav2"
    with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
        SimGateway(rig.patrol, rig.world, teleop=True)


@pytest.mark.parametrize("fault", ["ACTIVE", "CANCELING", "WAIT_STOP", "CHARGING", "DOCKED", "LOW",
                                   "COSTMAP", "UNSAFE", "FAULT", "MISSING_PERMISSION"])
def test_no_manual_acquisition_if_not_ready(rig, fault):
    if fault == "ACTIVE":
        rig.patrol.state["queue_state"] = "ARMED"
    elif fault == "CANCELING":
        rig.driver.canceling = True
    elif fault == "WAIT_STOP":
        rig.obs = replace(rig.obs, stopped=False)
    elif fault == "CHARGING":
        rig.world.charging = True
    elif fault == "DOCKED":
        rig.world.docked = True
    elif fault == "LOW":
        rig.obs = replace(rig.obs, soc=.1)
    elif fault == "COSTMAP":
        rig.patrol.campus_status = lambda: dict(ready=False, reason="COSTMAP_STALE")
    elif fault == "UNSAFE":
        rig.obs = replace(rig.obs, safe=False)
    elif fault == "FAULT":
        rig.patrol.state["charge_id"] = 3
    else:
        rig.driver.assessment.eligible = False  # READY diagnostics cannot override the guard
    assert not rig.state()["teleop"]["ready"]
    with pytest.raises(ValueError):
        rig.prepare()
    assert rig.driver.gen == 0 and not rig.driver.teleop_keys.called


def test_release_needs_new_heartbeat_and_a_new_press(rig):
    old = rig.ticket()
    generation = rig.prepare()
    assert not rig.state()["teleop"]["fresh"]
    with pytest.raises(ValueError):
        rig.app.handle("heartbeat", rig.token, dict(seq=1, ticket=old))
    assert not rig.driver.teleop_keys.called
    rig.now += .03
    stamp = int(rig.now * 1000)
    ticket = rig.ticket()
    rig.now += .04
    rig.app.handle("heartbeat", rig.token, dict(seq=2, ticket=ticket))
    rig.driver.manual_app.assert_called_once_with(generation, stamp)
    rig.driver.teleop_keys.assert_called_once_with((), deadman=False, generation=generation, issued_ms=stamp)
    assert not rig.state()["teleop"]["fresh"]
    with pytest.raises(ValueError, match="TELEOP_PENDING"):
        rig.press()
    rig.driver.revoke.assert_called_once()


def test_current_generation_and_original_ticket_deadline_at_sample_time(rig):
    generation = rig.moving()
    now = rig.now * 1000
    manual = rig.world.manual
    assert manual.permits(generation, now, (.45, 0., 0.))
    assert not manual.permits(generation + 1, now, (.45, 0., 0.))
    assert not manual.permits(generation, now, (0., .3, 0.))
    assert not manual.permits(generation, rig.motion.expires_ms, (.45, 0., 0.))
    rig.driver.source_times = lambda: (int(now), int(now - 100), int(now))
    assert not manual.permits(generation, now, (.45, 0., 0.))
    with pytest.raises(ValueError, match="WAIT_FOR_SAFE_STOP"):
        rig.app._command("resume-manual", "resume", {})
    rig.send(pressed=False)
    assert not manual.permits(generation, now, (.45, 0., 0.))
    assert not rig.state()["teleop"]["generation"]
    assert not rig.app.motion
    rig.driver.revoke.assert_called_once()
    with pytest.raises(ValueError, match="TELEOP_GENERATION"):
        rig.press(generation=generation)


def test_expired_key_cannot_be_refreshed_by_polling_or_heartbeat(rig):
    generation = rig.moving()
    deadline = rig.app.motion
    rig.now += .1
    rig.app.handle("heartbeat", rig.token, dict(seq=2, ticket=rig.ticket()))
    assert rig.app.motion == deadline
    rig.now = deadline
    assert not rig.state()["teleop"]["generation"]
    rig.driver.revoke.assert_called_once()
    with pytest.raises(ValueError, match="TELEOP_GENERATION"):
        rig.press(generation=generation)


@pytest.mark.parametrize("updates", [dict(keys=["KeyW", "KeyS"]), dict(keys="KeyS"), dict(keys=None),
                                     dict(vx=.451), dict(vy=False), dict(ticket="bad")])
def test_invalid_input_revokes_manual_authority(rig, updates):
    rig.moving()
    with pytest.raises(ValueError):
        rig.press(**updates)
    assert not rig.world.manual.generation
    rig.driver.revoke.assert_called_once()


def test_queued_press_cannot_bridge_key_up_or_owner_replacement(rig):
    old = rig.token
    generation = rig.moving()
    ticket = rig.ticket()
    rig.seq += 1
    rig.send(pressed=False, generation=generation)
    with pytest.raises(ValueError):
        rig.app.handle("teleop", old, dict(seq=rig.seq-1, pressed=True, ticket=ticket, generation=generation))
    rig.app.handle("release", old, {})
    rig.token = rig.app.handle("claim", body={"operator": "other"})["token"]
    assert not rig.state()["teleop"]["generation"]
    assert rig.state()["queue_state"] == "HELD"
    with pytest.raises(PermissionError):
        rig.app.handle("teleop", old, dict(seq=rig.seq+1, pressed=True, ticket=ticket, generation=generation))


def test_pending_acquisition_is_revoked_on_disconnect(rig):
    rig.prepare()
    assert rig.motion.mode == 0
    rig.now = rig.app.lease
    assert not rig.state()["session"]["mine"]
    rig.driver.revoke.assert_called_once()
    assert not rig.world.manual.generation


def test_new_path_cannot_use_a_delayed_manual_grant(rig):
    old = rig.moving()
    now = rig.now * 1000
    gate = rig.world.manual
    assert not gate.permits_auto(old, now)
    rig.send(pressed=False)
    assert not gate.permits_auto(old, now)
    rig.driver.gen += 1
    rig.motion.mode = rig.motion.AUTO
    assert not gate.permits_auto(old, now)
    rig.motion.generation = rig.driver.gen
    assert not gate.permits_auto(old, now)
    assert gate.permits_auto(rig.driver.gen, now)
    assert not gate.permits_auto(rig.driver.gen, rig.motion.expires_ms)
    rig.motion.active = False
    assert not gate.permits_auto(rig.driver.gen, now)


def test_change_of_direction_requires_release_and_new_generation(rig):
    rig.moving()
    rig.press(keys="ArrowUp")
    with pytest.raises(ValueError, match="DEADMAN_RELEASED"):
        rig.press(keys="KeyS", vx=-.35)
    assert not rig.world.manual.generation
    rig.driver.revoke.assert_called_once()


def test_late_app_ack_does_not_imply_a_fresh_release(rig):
    rig.prepare()
    ticket = rig.ticket()
    rig.now += .25
    rig.app.handle("heartbeat", rig.token, dict(seq=1, ticket=ticket))
    rig.driver.teleop_keys.assert_not_called()
    rig.app.handle("heartbeat", rig.token, dict(seq=2, ticket=rig.ticket()))
    rig.driver.teleop_keys.assert_called_once()


def test_key_cannot_use_ticket_issued_before_guard_ack(rig):
    gen = rig.prepare()
    rig.now += .02
    rig.motion.mode, rig.motion.generation, rig.motion.reason = 2, gen, "WAIT_APP"
    early = rig.ticket()
    rig.app.handle("heartbeat", rig.token, dict(seq=gen, ticket=early))
    rig.motion.reason = "WAIT_TELEOP"
    assert rig.state()["teleop"]["fresh"]
    # Even with the very same clock reading, a pre-grant ticket is ineligible.
    with pytest.raises(ValueError, match="TELEOP_EXPIRED"):
        rig.press(ticket=early)
    assert not rig.world.manual.generation
    rig.driver.revoke.assert_called_once()


def test_local_veto_immediately_retires_an_unexpired_manual_sample(rig):
    gen = rig.moving()
    now = rig.now * 1000
    sample = (.45, 0., 0.)
    manual = rig.world.manual
    assert manual.permits(gen, now, sample)
    manual.withdraw("UNSAFE_POSITION")
    assert not manual.permits(gen, now + 20, sample)
    assert not manual.press_tickets and not manual.candidate
    rig.driver.revoke.assert_called_once()

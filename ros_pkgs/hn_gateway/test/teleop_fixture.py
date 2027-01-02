# SPDX-License-Identifier: Apache-2.0
"""Virtual driver, guard and operator shared by the SIM teleoperation tests."""
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

from hn_gateway.sim_gateway import SimGateway
from hn_patrol.engine import Observation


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

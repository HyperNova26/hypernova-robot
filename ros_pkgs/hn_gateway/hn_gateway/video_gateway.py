# SPDX-License-Identifier: Apache-2.0
"""Opt-in M33 localhost SIM. The camera can veto motion but cannot issue a grant."""
from collections import OrderedDict

from .gateway import check
from .sensor_gateway import SystemGateway
from .sim_gateway import SimGateway
from .sim_teleop import SimTeleop


class VideoTeleop(SimTeleop):
    def __init__(self, app):
        super().__init__(app)
        self.frames = OrderedDict()
        self.viewed = None

    def offer(self, ticket, camera):
        if ticket and camera and camera["fresh"]:
            self.frames[ticket] = (camera["step"], camera["captured_ms"] + camera["lifetime_ms"])
            while len(self.frames) > 64:
                self.frames.popitem(last=False)

    def withdraw(self, reason):
        self.frames.clear()
        self.viewed = None
        super().withdraw(reason)

    def handle(self, body, stamp, now):
        # Release is unconditional, including on a frozen or missing image.
        if body.get("pressed") is False and body.get("prepare") is not True:
            return super().handle(body, stamp, now)
        if body.get("pressed") is True and body.get("generation") != self.generation:
            raise ValueError("TELEOP_GENERATION")
        ticket = body.get("ticket")
        frame = self.frames.pop(ticket, None) if isinstance(ticket, str) else None
        try:
            check(frame and type(body.get("frame_step")) is int and body["frame_step"] == frame[0]
                  and (not self.viewed or frame[0] >= self.viewed[0]) and now * 1000 + 45 < frame[1],
                  "CAMERA_EXPIRED")
            result = super().handle(body, stamp, now)
            if body.get("prepare") is True and body.get("pressed") is False:
                self.app.patrol.require_rejoin()
                self.frames.clear()
            else:
                self.viewed = frame
                self.app.motion = min(self.app.motion, frame[1] / 1000)
            return result
        except (TypeError, ValueError, OverflowError):
            self.withdraw("TELEOP_REJECTED")
            raise

    def poll(self, now):
        if self.viewed and now * 1000 + 25 >= self.viewed[1]:
            self.withdraw("CAMERA_EXPIRED")
        super().poll(now)

    def permits(self, generation, now_ms, sample):
        return bool(self.viewed and now_ms + 23 < self.viewed[1]
                    and super().permits(generation, now_ms, sample))


def observation(driver, now):
    stamp = driver.robot.header.stamp
    return dict(sim_ns=stamp.sec*10**9+stamp.nanosec, received_ms=driver.observed,
                snapshot_ms=now, age_ms=now-driver.observed, frame=driver.robot.header.frame_id)


class PilotGateway(SystemGateway):
    forward_only = False
    manual_type = VideoTeleop

    def __init__(self, patrol, world):
        super().__init__(patrol, world)
        patrol.control_version = "M33-MuJoCo-Campus-v3"

    def _command(self, request_id, action, params):
        proposal = self.patrol.state.get("return_review" if action == "return" else "detour")
        key = "return_token" if action == "return" else "detour_token"
        if action in ("resume", "return") and proposal and params.get(key) == proposal["token"]:
            o = self._observation(True)
            self.patrol.check_alignment(proposal, [o.x, o.y, o.yaw])
        return super()._command(request_id, action, params)

    def manual_block(self):
        if not self.sim.sensors.camera.valid(int(self.clock()*1000)):
            return "CAMERA_EXPIRED"
        return super().manual_block()

    def snapshot(self):
        state = super().snapshot()
        now = int(self.clock()*1000)
        view = self.sim.sensors.camera.view(now)
        state["teleop"]["forward_only"] = False
        for key, flag in (("detour", "alignment_required"), ("return_review", "return_alignment_required")):
            if state.get(key):
                pose = [state["robot"][k] for k in ("x", "y", "yaw")]
                state[flag] = not self.patrol.aligned(state[key], pose)
        state["camera"] = view
        state["robot"]["camera_fresh"] = bool(view and view["fresh"])
        state["observation"] = observation(self.driver, now)
        return state

    def handle(self, op, token="", body=None):
        result = super().handle(op, token, body)
        if op == "state":
            self._manual.offer(result["session"]["ticket"], result["camera"])
        return result


class CorridorGateway(SimGateway):
    """Planar Nav2 trial. Introduce a persistent side intrusion after W2 was accepted."""
    def __init__(self, patrol, world, exclusion):
        super().__init__(patrol, world)
        patrol.control_version = "M33-Corridor-Campus-v3"
        self.exclusion = exclusion
        self.introduced = False

    def tick(self, dt):
        goal = self.driver.goal
        if (not self.introduced and goal and goal["name"] == "W2"
                and self.driver.handle and self.driver.handle.accepted):
            self.patrol.set_exclusions([self.exclusion])
            self.introduced = True
        super().tick(dt)

    def snapshot(self):
        state = super().snapshot()
        state["observation"] = observation(self.driver, int(self.clock()*1000))
        state["exclusions"] = [self.exclusion] if self.introduced else []
        return state

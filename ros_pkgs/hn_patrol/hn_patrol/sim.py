# SPDX-License-Identifier: Apache-2.0
"""Deterministic MOCK kinematics and charger. No ROS, socket or hardware transport."""
import math
import time

from .control import forward, move, stop
from .engine import Observation
from .queue import require


class Simulator:
    def __init__(self, patrol):
        require(patrol.mode == "MOCK", "MOCK_ONLY")
        self.patrol = patrol
        self.now = patrol.clock()
        self.patrol.clock = lambda: self.now
        self.x, self.y = patrol.map.station
        self.yaw = self.speed = 0.
        self.soc = .55
        self.rest = .5
        self.connected = True
        self.docked = self.charging = self.incident = False
        self.fault = ""
        self.key = self.manual = None
        self.released = False
        self.command = (0., 0., 0.)
        self.cursor = 0

    def seed_demo(self):
        p = self.patrol
        names = ["전정대 한 바퀴 (예시)", "도서관 왕복 (예시)"]
        for i, points in enumerate(p.map.demo_points()):
            route = p.command(f"demo-save-{i}", "save", name=names[i], points=points)
            p.command(f"demo-approve-{i}", "approve", **route)

    def inject(self, kind):
        if kind == "low_battery":
            self.soc = min(self.soc, .105)
        elif kind == "incident":
            self.incident = True
        elif kind in ("clear", "reset"):
            self.fault = ""
            self.incident = False
        elif kind in ("estop", "reset_estop"):
            p = self.patrol
            if kind == "reset_estop":
                require(p.state.get("mock_estop_latched") and self.connected and
                        not self.fault and self._observe().still, "ESTOP_RESET_BLOCKED")
            # This latch is independent of the replaceable fault stimulus. Keep
            # it in MOCK's durable state so restarting the console cannot clear it.
            with p.transaction():
                p.state["mock_estop_latched"] = kind == "estop"
                p.event("MOCK_ESTOP_LATCHED" if kind == "estop" else "MOCK_ESTOP_RESET")
        else:
            require(kind in ("tilt", "collapse", "stale", "obstacle", "dock_failure",
                             "undock_failure", "charge_stalled", "station_unavailable", "bms"), "BAD_FAULT")
            self.fault = kind
        self.step(0., self.connected)

    def _observe(self):
        s = self.patrol.state
        fault = self.fault.upper() if self.fault in ("tilt", "collapse", "stale") else ""
        if s.get("mock_estop_latched"):
            fault = "ESTOP"
        mode = "TELEOP" if self.manual else ("AUTO" if s["goal"] else "IDLE")
        if not self.manual and s["queue_state"] == "HELD":
            mode = "PAUSED"
        if fault:
            mode = "ESTOP" if fault == "ESTOP" else "ERROR"
        return Observation(self.x, self.y, self.yaw, self.speed, self.rest >= .5 and self.fault != "stale",
                           None if self.fault == "bms" else self.soc, not fault, self.connected, fault,
                           self.fault == "obstacle", self.fault != "station_unavailable",
                           self.docked, self.charging, control=mode, command=self.command,
                           angular_speed=self.command[2])

    def _can_drive(self):
        o, s = self._observe(), self.patrol.state
        return (not o.block and not o.obstacle and not o.docked and not o.charging and
                not self.patrol.storage_fault and s["queue_state"] != "ARMED" and s["phase"] != "STOPPING"
                and not s["charge_id"] and not s.get("handoff") and o.soc > .10)

    def teleop(self, vx, vy, wz, pressed):
        if not pressed:
            self.manual = None
            self.released = True
            return True
        try:
            candidate = move(vx, vy, wz)
        except ValueError:
            candidate = None
        if (pressed is not True or candidate is None or not self._can_drive() or not self.released
                or (not self.manual and not self._observe().still)):
            self.manual = None
            self.released = False
            return False
        self.manual = (candidate, time.monotonic() + .2)
        return True

    def _auto(self, goal, dt):
        if self.key != goal["id"]:
            self.key, self.cursor = goal["id"], 0
        path = goal["path"]
        while self.cursor < len(path) and math.dist(path[self.cursor], [self.x, self.y]) < 1e-7:
            self.cursor += 1
        if self.cursor == len(path):
            if goal["yaw"] is not None:
                angle = math.remainder(goal["yaw"] - self.yaw, math.tau)
                if abs(angle) > .001:
                    return move(wz=max(-1.5, min(1.5, angle / dt)))
            self.patrol.arrive(goal["id"], goal["run_id"], goal["attempt"])
            return stop()
        x, y = path[self.cursor]
        angle = math.remainder(math.atan2(y-self.y, x-self.x) - self.yaw, math.tau)
        if abs(angle) > .001:
            return move(wz=max(-1.5, min(1.5, angle / dt)))
        return forward(min(.5, math.hypot(x-self.x, y-self.y) / dt))

    def _charger(self, phase, dt):
        self.charging = False
        if phase == "DOCK":
            self.docked = self.fault != "dock_failure"
        elif phase == "CHARGING" and self.docked:
            self.charging = self.fault != "charge_stalled" and self.connected
            if self.charging:
                self.soc = min(1., self.soc + .05 * dt)
        elif phase in ("UNDOCK", "STOPPING", "HELD") and self.fault != "undock_failure":
            self.docked = False

    def _step(self, dt):
        p = self.patrol
        self.now += dt
        if self.manual and (time.monotonic() >= self.manual[1] or not self._can_drive()):
            self.manual = None
            self.released = False
        self._charger(p.state["phase"], dt)
        goal = p.tick(self._observe())
        s = p.state
        if s["phase"] == "INSPECT" and self.now - s["since"] >= 1:
            g = s["last_goal"]
            if p.inspect("INCIDENT" if self.incident else "NORMAL", f"mock://{g['run_id']}/{g['id']}",
                         goal_id=g["id"], run_id=g["run_id"], attempt=g["attempt"], captured_at=self.now):
                self.soc = max(0., self.soc - p.energy.per_inspection)
                self.incident = False
        command = (0., 0., 0.)
        if self.manual and self._can_drive():
            command = self.manual[0]
        elif goal and dt:
            command = self._auto(goal, dt)
        vx, vy, wz = command
        c, sn = math.cos(self.yaw), math.sin(self.yaw)
        x, y = self.x + (c*vx - sn*vy)*dt, self.y + (sn*vx + c*vy)*dt
        if not p.map.free(x, y):
            self.manual = None
            self.released = False
            command = (0., 0., 0.)
        else:
            self.x, self.y = x, y
            self.yaw = math.remainder(self.yaw + wz*dt, math.tau)
        self.command = command
        self.speed = math.hypot(*command[:2])
        self.soc = max(0., self.soc - p.energy.cost(self.speed * dt))
        self.rest = 0. if any(command) else self.rest + dt

    def step(self, dt, connected=True):
        require(math.isfinite(dt) and 0 <= dt <= 60, "SIM_STEP")
        self.connected = connected
        count = max(1, math.ceil(dt / .1))
        for _ in range(count):
            self._step(dt / count)

    def snapshot(self):
        o = self._observe()
        robot = dict(vars(o), vx=self.command[0], vy=self.command[1], wz=self.command[2],
                     estop_latched=self.patrol.state.get("mock_estop_latched", False),
                     camera_fresh=o.connected and o.safe, sensor_fresh=self.fault != "stale")
        return dict(self.patrol.snapshot(), robot=robot, injection=self.fault)

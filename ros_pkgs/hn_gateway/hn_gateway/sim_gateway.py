# SPDX-License-Identifier: Apache-2.0
"""Single-threaded gateway ↔ Nav2 binding for the isolated SIM."""
from dataclasses import replace
import math

from .gateway import Gateway, check


class SimGateway(Gateway):
    """Only the web owner's lease allows this world's mission to advance."""

    mode = "SIM"
    period = .02

    def __init__(self, patrol, world, *, teleop=False):
        version = "M8-Web-Nav2" if patrol.map._synthetic else "M9-Web-Campus-v3"
        if getattr(world, "gait", None) is not None:
            version = "M10-MuJoCo-Campus-v3"
        check(world.live and world.driver.live and world.driver.patrol is patrol
              and patrol.control_version == version
              and (patrol.map._synthetic or (world.campus_monitor and patrol.campus_status
                   and world.campus_monitor.inputs.campus is patrol.map)), "WRONG_ENVIRONMENT")
        if teleop:
            check(teleop is True and version == "M9-Web-Campus-v3" and not world.lease_trial
                  and not getattr(world, "manual", None), "WRONG_ENVIRONMENT")
        super().__init__(patrol, world)
        self.driver = world.driver
        if teleop:
            from .sim_teleop import SimTeleop
            self._manual = world.manual = getattr(self, "manual_type", SimTeleop)(self)

    def _expire(self, now):
        if self._manual and self.motion and now >= self.motion:
            self._manual.withdraw("TELEOP_EXPIRED")
        super()._expire(now)
        if self._manual:
            self._manual.poll(now)

    def _command(self, request_id, action, params):
        pending_version = None
        if action in ("arm", "resume", "return"):
            check(not self._manual or not self._manual.generation, "WAIT_FOR_SAFE_STOP")
            if getattr(self.sim, "gait", None) is not None:
                check(not self.sim.gait.fault, self.sim.gait.fault)
            lease = getattr(self.sim, "lease_trial", None)
            if lease:
                check(not lease.fault, lease.fault)
            crossing = getattr(self.sim, "crossing", None)
            if crossing:
                check(not crossing.blocked, "MOVING_OBSTACLE")
            if self.patrol.campus_status:
                status = self.patrol.campus_status()
                check(status["ready"], status["reason"])
            check(not self.driver.canceling, "NAV2_CANCELING")
            check(self.driver.follow.server_is_ready(), "NAV2_UNAVAILABLE")
            observation = self._observation(True)
            check(not observation.block, "NAV2_NOT_READY")
            if crossing and self.sim.crossing_pending:
                check(self.sim.crossing_clear(observation.still), "WAIT_FOR_CLEARANCE")
                pending_version = self.patrol.state["queue_version"]
            # An ordinary early return may first request a stop. Reviewed
            # paths start from a measured standstill at the approved pose.
            check((action == "return" and "return_token" not in params) or observation.still,
                  "WAIT_FOR_SAFE_STOP")
        result = super()._command(request_id, action, params)
        # The durable request log can return a past success without rearming.
        if (pending_version is not None and self.patrol.state["queue_version"] > pending_version
                and self.patrol.state["queue_state"] == "ARMED"):
            self.sim.crossing_pending = False
        return result

    def _zero(self):
        if self._manual and self._manual.generation:
            self._manual.withdraw("DISCONNECTED" if not self.token else "STOP")
            return
        # A canceled *queued* job must not revoke a different active job.
        # An idle arm/resume has no velocity to revoke. Injecting STOP then
        # would invalidate the guard's measured stop just before ACQUIRE.
        goal = self.patrol.state["goal"]
        current = self.driver.goal
        if (current and (not self.token or not goal or goal["id"] != current["id"])) or (
                not current and self.driver.motion.mode):
            self.driver.revoke()

    def _observation(self, connected):
        world = self.sim
        observation = self.driver.observation(connected, tuple(world.commands[-1][1:]))
        check(observation is not None, "STATE_STALE")
        if self.patrol.campus_status:
            status = self.patrol.campus_status()
            if not status["ready"]:
                observation = replace(observation, nav_fault=status["reason"])
        if getattr(world, "gait", None) is not None and world.gait.fault:
            observation = replace(observation, nav_fault=world.gait.fault)
        lease = getattr(world, "lease_trial", None)
        if lease and lease.fault and not observation.nav_fault:
            observation = replace(observation, nav_fault=lease.fault)
        if getattr(world, "crossing", None) and world.crossing.blocked and not observation.nav_fault:
            observation = replace(observation, nav_fault="MOVING_OBSTACLE")
        return replace(observation, docked=world.docked, charging=world.charging,
                       stopped=observation.stopped and not self.driver.canceling)

    def _connection(self, connected):
        # Apply a disconnect synchronously, even if another tab claims the
        # session before the next ROS frame. No simulated time passes here.
        self.patrol.tick(self._observation(connected))

    def tick(self, dt):
        self._expire(self.clock())
        deadline = int(self.lease * 1000)
        self.sim.step(connected=self.token is not None, app_deadline_ms=deadline)
        self._expire(self.clock())
        s = self.patrol.state
        if s["phase"] == "INSPECT" and self.token and self.patrol.clock() - s["since"] >= .5:
            observed = self._observation(True)
            if observed.block or not observed.still:
                return
            if self._inspect(s["last_goal"]):
                battery = self.sim.devices.power
                battery.percentage = max(0., battery.percentage - self.patrol.energy.per_inspection)

    def _inspect(self, g):
        # The legacy fixture is only for the pre-M25 simulations.
        return self.patrol.inspect("NORMAL", evidence=f"sim://synthetic/{g['run_id']}/{g['id']}",
                                   captured_at=self.patrol.clock(), run_id=g["run_id"],
                                   attempt=g["attempt"], goal_id=g["id"])

    def _nav_sample(self, o):
        """Current motion and any readiness veto shared with the SIM recorder."""
        world, d = self.sim, self.driver
        phase = ("CANCEL_UNCONFIRMED" if d.cancel_unconfirmed else "CANCELING" if d.canceling
                 else "FOLLOWING" if d.handle and d.handle.accepted
                 else "ACQUIRING" if d.goal else "IDLE")
        now = int(self.clock() * 1000)
        active = d.motion.active and d.motion.issued_ms <= now < d.motion.expires_ms
        nav = dict(phase=phase, goal=d.goal["name"] if d.goal else None, clock_s=world.steps / 50,
                   reason=o.fault or o.nav_fault or d.diag.get("reason", "STATE_STALE"), motion_reason=d.motion.reason,
                   generation=d.motion.generation, active=active, stopped=o.still,
                   actions=d.actions, canceled=d.canceled)
        if getattr(world, "crossing_pending", False) and not world.crossing_clear(o.still):
            nav["reason"] = o.fault or o.nav_fault or "WAIT_FOR_CLEARANCE"
            return nav, True
        return nav, False

    def snapshot(self):
        world, d = self.sim, self.driver
        o = self._observation(bool(self.token))
        state = self.patrol.snapshot()
        vx, vy, wz = o.command
        robot = dict(vars(o), vx=vx, vy=vy, wz=wz, sensor_fresh=o.safe, camera_fresh=False,
                     estop_latched=d.diag.get("estop_latched") == "true")
        if o.soc is None or not math.isfinite(o.soc):
            robot["soc"] = None
        if not o.safe:
            robot["control"] = "ESTOP" if robot["estop_latched"] else "ERROR"
        elif o.control == "NONE":
            robot["control"] = "PAUSED" if state["queue_state"] == "HELD" else "IDLE"
        connected = d.follow.server_is_ready()
        nav, veto = self._nav_sample(o)
        nav.update(connected=connected, ready=connected and o.safe and not o.nav_fault
                   and not d.canceling and not self.patrol.storage_fault and not veto,
                   events=d.events[-24:], blocked_reason=world.blocked_reason)
        if self.patrol.campus_status:
            nav["campus"] = self.patrol.campus_status()
            nav["ready"] = nav["ready"] and nav["campus"]["ready"]
        if self._manual:
            state["teleop"] = self._manual.snapshot(o)
        return dict(state, robot=robot, nav2=nav, injection="")

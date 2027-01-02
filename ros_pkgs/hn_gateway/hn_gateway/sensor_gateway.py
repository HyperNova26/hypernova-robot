# SPDX-License-Identifier: Apache-2.0
"""Sensor and physical-plant web SIM adapters. No physical devices."""
from dataclasses import replace

from .diagnostics import publish_fault
from .gateway import check
from .sim_gateway import SimGateway


class SensorGateway(SimGateway):
    def __init__(self, patrol, world, *, teleop=False):
        super().__init__(patrol, world, teleop=teleop)
        check(world.sensors and not patrol.map._synthetic and not world.gait, "WRONG_ENVIRONMENT")
        patrol.enable_sensor_inspection()
        patrol.control_version = "M25-Sensor-Campus-v3"

    def _status(self):
        estimator = self.sim.sensors.estimator
        status = estimator.status(self.sim.steps/50)
        if status["latched"] and status["ready"]:
            # The global costmap must have observed the clearance interval too.
            clear_since = estimator.last_scan - status["clear_s"]
            grid = self.sim.campus_monitor.guard.evidence
            # CampusGuard clears its evidence on expiry. Even when the
            # corridor has cleared, missing evidence cannot release a hold.
            stamp = grid.get("stamp_ns") if grid is not None else None
            status["ready"] = type(stamp) is int and stamp > 0 and stamp >= round(clear_since * 1e9)
        return status

    def _observation(self, connected):
        observed = super()._observation(connected)
        status = self._status()
        if not status["ready"] and not observed.nav_fault:
            return replace(observed, nav_fault=status["reason"])
        return observed

    def _command(self, request_id, action, params):
        if action not in ("resume", "return", "arm"):
            # Withdrawal does not require proof that it is safe to move.
            return super()._command(request_id, action, params)
        status = self._status()
        release = status["latched"]
        if release:
            state = self.patrol.state
            expected = "resume" if state["run_id"] else "arm"
            review = state.get("return_review")
            retreat = (action == "return" and review and state["run_id"]
                       and params.get("run_id") == state["run_id"] == review["run_id"]
                       and params.get("return_token") == review["token"])
            check((action == expected or retreat) and status["ready"], status["reason"])
            check(self._observation(True).still, "WAIT_FOR_SAFE_STOP")
            version = self.patrol.state["queue_version"]
        result = super()._command(request_id, action, params)
        if release and self.patrol.state["queue_version"] > version and self.patrol.state["queue_state"] == "ARMED":
            # A rejected command or replay of a previous success cannot release
            # the latch. The gateway dispatches commands and ticks serially.
            if not self.sim.sensors.estimator.resume(self.sim.steps/50, stopped=True):
                self.driver.revoke()
                raise RuntimeError("sensor interlock disagrees with approved resume")
        return result

    def _inspect(self, g):
        frame = self.sim.sensors.capture(g["x"], g["y"])
        return self.patrol.inspect_frame(frame, run_id=g["run_id"], attempt=g["attempt"], goal_id=g["id"],
                                         waypoint=g["name"], captured_at=self.patrol.clock() if frame else None)

    def snapshot(self):
        state = super().snapshot()
        nav = state["nav2"]
        nav["sensors"] = self._status()
        # M1 stop feedback is independent of eligibility to walk. In
        # particular a lost localization does not authorize motion on recovery.
        nav["motion_stopped"] = self.sim.sensor_stop_confirmed()
        return state


class PhysicsGateway(SensorGateway):
    """Measured motion and motor fault interlock for the firmware SIM."""
    def __init__(self, patrol, world, *, teleop=False):
        super().__init__(patrol, world, teleop=teleop)
        check(world.drive and world.drive.still, "WAIT_FOR_SAFE_STOP")
        patrol.control_version = "M26-MuJoCo-Campus-v3"
        if world.sensors.case == "crc_support":
            patrol.control_version += "+M27.1-Catch"
        board = world.drive.status()["board"]
        check(board in ("R7", "L3_SIM"), "WRONG_ENVIRONMENT")
        patrol.sim_firmware = f"hn_control-{board}-SIM"
        self._diagnostics = None

    def tick(self, dt):
        super().tick(dt)
        if self.sim.drive.halt:
            self._diagnostics = publish_fault(self.patrol, self.sim.drive, self._diagnostics)

    def _observation(self, connected):
        o = super()._observation(connected)
        return replace(o, nav_fault=self.sim.drive.fault) if self.sim.drive.fault else o

    def _nav_sample(self, o):
        nav, veto = super()._nav_sample(o)
        if self.sim.drive.event is not None:
            nav["reason"] = self.sim.drive.fault or "SIM_RESTART_REQUIRED"
            return nav, True
        return nav, veto

    def snapshot(self):
        state = super().snapshot()
        nav = state["nav2"]
        nav["physics"] = self.sim.drive.status()
        if self.sim.drive.halt:
            nav["stop_observation"] = self.sim.drive.stop_observation()
            if getattr(self.sim.drive, "final_veto_reason", None):
                nav["veto_shutdown"] = self.sim.final_veto_shutdown()
            if self._diagnostics:
                nav["diagnostics"] = self._diagnostics.current
        return state


class IntegratedGateway(PhysicsGateway):
    """One approved reversible test strip and one boot per M26 SIM."""
    def _command(self, request_id, action, params):
        check(action not in ("save", "approve", "delete", "schedule", "return"), "SIM_FIXED_ROUTE")
        if action in ("resume", "arm", "enqueue"):
            drive = self.sim.drive
            check(not drive.fault and drive.event is None and drive.first is None, "SIM_RESTART_REQUIRED")
            if action == "enqueue":
                check(not self.patrol.snapshot()["queue"], "SIM_SINGLE_TRIAL")
        return super()._command(request_id, action, params)


class SystemGateway(PhysicsGateway):
    """M32 permits new generations after verified stops on the same plant."""

    forward_only = True
    drawn_routes = False

    def __init__(self, patrol, world):
        super().__init__(patrol, world, teleop=True)
        patrol.control_version = "M32-MuJoCo-Campus-v3"

    def _nav_sample(self, o):
        nav, veto = super()._nav_sample(o)
        if not o.station_available:
            nav["reason"] = "INTERVENTION"
            return nav, True
        return nav, veto

    def snapshot(self):
        state = super().snapshot()
        state["nav2"]["system_sim"] = True
        if getattr(self.driver, "robot", None) is not None:
            state["robot"]["pose_validity"] = self.driver.robot.pose_validity.value
        state["teleop"]["forward_only"] = True
        return state

    def manual_block(self):
        drive = self.sim.drive
        if self.patrol.state.get("lost"):
            return "LOCALIZATION_LOST"
        if drive.fault or drive.event is not None:
            return "SIM_RESTART_REQUIRED"
        if not getattr(self.driver, "station_available", True):
            return "INTERVENTION"
        status = self._status()
        return status["reason"] if status["latched"] else ""

    def _command(self, request_id, action, params):
        if action in ("resume", "arm", "enqueue", "return"):
            drive = self.sim.drive
            check(not drive.fault and drive.event is None, "SIM_RESTART_REQUIRED")
        if action in ("arm", "resume", "return"):
            check(getattr(self.driver, "station_available", True), "INTERVENTION")
        if action == "save" and not self.drawn_routes:
            check(params.get("points") in self.sim.sensors.routes and "home" not in params, "SIM_FIXED_ROUTE")
        return super()._command(request_id, action, params)

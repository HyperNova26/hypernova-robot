# SPDX-License-Identifier: Apache-2.0
"""M25 web SIM adapter. No manual control, injection or physical devices."""
from dataclasses import replace

from .gateway import check
from .sim_gateway import SimGateway


class SensorGateway(SimGateway):
    def __init__(self, patrol, world):
        super().__init__(patrol, world)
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
            status["ready"] = grid.get("stamp_ns", 0) >= round(clear_since * 1e9)
        return status

    def _observation(self, connected):
        observed = super()._observation(connected)
        status = self._status()
        if not status["ready"] and not observed.nav_fault:
            return replace(observed, nav_fault=status["reason"])
        return observed

    def _command(self, request_id, action, params):
        status = self._status()
        release = action in ("resume", "return", "arm") and status["latched"]
        if release:
            expected = "resume" if self.patrol.state["run_id"] else "arm"
            check(action == expected and status["ready"], status["reason"])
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

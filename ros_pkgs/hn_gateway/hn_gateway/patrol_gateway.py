# SPDX-License-Identifier: Apache-2.0
"""Translate one-shot SIM obstacle evidence and expose the route editor."""
import math

from .gateway import check
from .video_gateway import PilotGateway


class PatrolGateway(PilotGateway):
    drawn_routes = True

    def __init__(self, patrol, world):
        check(getattr(patrol, "drawn_routes", False), "WRONG_ENVIRONMENT")
        super().__init__(patrol, world)
        self.handled = None

    def tick(self, dt):
        super().tick(dt)
        hit = self.sim.sensors.detected
        if hit and not self.handled:
            # The sensor provides range-derived evidence only. Route changes
            # go through the same cancellation, rest and review as M33.
            self.patrol.set_exclusions([hit["disk"]])
            self.handled = hit

    def snapshot(self):
        state = super().snapshot()
        state["nav2"]["drawn_routes"] = True
        return state

    def patrol_sample(self):
        """Copy one post-tick SIM observation without reading the UI or issuing a ticket."""
        w, s = self.sim, self.patrol.state
        o = self._observation(bool(self.token))
        nav, _ = self._nav_sample(o)
        return dict(run_id=s["run_id"], queue=s["queue_state"], phase=s["phase"], reason=s["reason"],
                    nav=nav, xy=o.xy, speed=o.speed, command=list(o.command), step=w.steps,
                    soc=o.soc if o.soc is not None and math.isfinite(o.soc) else None,
                    yaw=o.yaw, idx=s["idx"], physics=w.drive.status(), sensors=self._status(),
                    stop=w.drive.stop_observation() if w.drive.halt else None,
                    stopped=w.sensor_stop_confirmed(), goal=nav["goal"], charge=s["charge_id"])

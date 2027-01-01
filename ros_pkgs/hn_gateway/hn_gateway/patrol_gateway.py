# SPDX-License-Identifier: Apache-2.0
"""Translate one-shot SIM obstacle evidence and expose the route editor."""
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

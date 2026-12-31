# SPDX-License-Identifier: Apache-2.0
"""Drawn route admission in the single-robot M36 campus SIM."""
import math

from hn_patrol.corridor import CorridorPatrol, valid_path
from hn_patrol.patrol_scan import detour

from .gateway import check
from .video_gateway import PilotGateway


class PatrolGateway(PilotGateway):
    drawn_routes = True

    def __init__(self, patrol, world):
        super().__init__(patrol, world)
        check(isinstance(patrol, CorridorPatrol) and world.sensors.m35, "WRONG_ENVIRONMENT")
        patrol.control_version = "M36-MuJoCo-Campus-v3"
        patrol.plan_detour = detour
        self.handled = None

    def tick(self, dt):
        super().tick(dt)
        hit = self.sim.sensors.detected
        if hit and not self.handled:
            # The sensor provides range-derived evidence only. Route changes
            # go through the same cancellation, rest and review as M33.
            self.patrol.set_exclusions([hit["disk"]])
            self.handled = hit

    def _command(self, request_id, action, params):
        if action == "save":
            campus = self.patrol.map
            segments = campus.route(params.get("points"), params.get("home"))
            check([segments[-1]["x"], segments[-1]["y"]] == list(campus.station), "STATION_REQUIRED")
            check(len({s["name"] for s in segments}) == len(segments), "DUPLICATE_WAYPOINT")
        return super()._command(request_id, action, params)

    @staticmethod
    def aligned(campus, proposal, pose):
        path = proposal["path"]
        if not valid_path(campus, [pose[:2], *path], proposal["original"], proposal["obstacles"]):
            return False
        target = next((p for p in path if math.dist(p, pose[:2]) > .20), None)
        if target is None:
            return False
        heading = math.atan2(target[1]-pose[1], target[0]-pose[0])
        return abs(math.remainder(heading-pose[2], math.pi)) <= .30

    def snapshot(self):
        state = super().snapshot()
        state["nav2"]["drawn_routes"] = True
        return state

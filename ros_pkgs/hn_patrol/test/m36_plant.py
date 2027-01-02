# SPDX-License-Identifier: Apache-2.0
"""M36 free-body SIM, optical manual control and scan-derived corridor closure."""
import math

import numpy as np

from hn_patrol.localization import PositionFix, RANGE_M, ScanLocalizer
from hn_patrol.patrol_scan import detect
from hn_patrol.perception import Perception
from hn_patrol.route import FRAME
from hn_patrol.velocity_lease import sample_once
from integrated_plant import PhysicalSensors
from m33_gait import OmniTrot
from m33_plant import PilotRig
from m35_drive import Fixture
from m36_routes import first, intrusion, second
from sensor_plant import dock_prior


class CampusTrot(OmniTrot):
    """Single SIM gait for both owners, with a bounded obstacle stride."""
    def stride(self, ramp, vx, scale):
        # The receiver already reduced vx. Applying the same factor again
        # on approach can leave the feet oscillating without progress.
        return ramp * min(scale, .65 + abs(vx))


class TimedFixture(Fixture):
    def __init__(self, timing):
        super().__init__(CampusTrot())
        self.timing = timing

    def act(self, state):
        self.timing.mark("actor")
        try:
            return super().act(state)
        finally:
            self.timing.mark("actor_done")


def actor(mode):
    return Fixture(CampusTrot())


class RangeSensors(PhysicalSensors):
    """A stationary 22 cm radius post is introduced into the M25 range fixture."""
    post = None

    def _scan(self, elapsed):
        if self.post is not None:
            self.actor = np.array(self.post[:2])
        return super()._scan(elapsed)

    def introduce(self, campus, case, goal, moving):
        target = {"patrol": "W2", "blocked": "W2", "return": "HOME"}.get(case)
        if self.post is None and target and goal == target and moving:
            self.post = intrusion(campus, case)
            return True
        return False


class CampusSensors(RangeSensors):
    """SIM map registration instrument. Only the clipped scan goes to obstacle consumers."""
    ray_limit = 12.  # Synthetic sensor capability, never a hardware calibration.

    def __init__(self, campus, case):
        super().__init__(campus, case)
        self.distances = np.concatenate((self.distances, np.arange(RANGE_M, self.ray_limit, .04)[:, None]))
        self.registration = ScanLocalizer(campus, dock_prior(campus), range_m=self.ray_limit)
        self.version = campus.version

    def sample(self, t, twist, raw):
        # The estimator consumes only odometry and ranges. No ground-truth pose
        # or route waypoint is available through the position input.
        local = self.registration
        local.predict(t, twist)
        if raw is None:
            return None, None
        local.correct(t, raw)
        position = None
        if local.mode != "ODOMETRY":
            position = PositionFix(round(t*1e9), self.version, FRAME, "trunk", local.mode,
                                   tuple(local.pose.tolist()), local.matches)
        return np.minimum(raw, RANGE_M), position


class PatrolRig(PilotRig):
    separate_receive = True
    input_fault = ""

    def __init__(self, *args, timing=None, **kwargs):
        factory = actor if timing is None else lambda mode: TimedFixture(timing)
        super().__init__(*args, m35=True, policy=factory, **kwargs)
        self.timing = timing
        self.drive.monitor_supply()
        self._plant = CampusSensors(self.campus, self.case)
        self.estimator = Perception(self.campus, dock_prior(self.campus), bidirectional=True,
                                    independent_position=True)
        self.scenario = self.case
        # Disable the older M32 one-shot battery-loss injection named "blocked".
        self.case = "m36"
        self.routes = [first(self.campus), second(self.campus)]
        panels = [p for route in self.routes for p in route["points"]]
        self.panels = {(p["x"], p["y"]): level for p, level in zip(panels, (220, 40, 220), strict=True)}
        if self.scenario == "missing":
            self.panels.pop((panels[0]["x"], panels[0]["y"]))
        self.detected = None
        self.sent = {}

    def estimate(self, t):
        if not isinstance(self._plant, CampusSensors):  # M42 surveyed recovery uses the 3 m instrument.
            return super().estimate(t)
        self.scan, position = self._plant.sample(t, self.twist, self.scan)
        return self.estimator.measure(t, self.twist, self.scan, position=position)

    def sample_command(self, nav):
        consumed = getattr(self, "decision", {}).get("policy", {}).get("grant_seq")
        trace = {} if self.timing is not None and self.timing.row is not None else None
        sample, self.input_fault = sample_once(nav, consumed, trace=trace)
        if trace is not None:
            self.timing.mark("velocity_done")
            self.timing.row["velocity_read"] = trace
        return sample

    def path(self, goal):
        from hn_patrol.ros_nav import approved_path
        # Keep every approved vertex. Only the initial sub-20 cm projection
        # connector may be omitted; never cut a later corner or inspection.
        path = goal["path"]
        if (len(path) > 2 and math.dist(*path[:2]) <= .2 and
                self.campus._clear(*path[:2]) and math.dist(path[1], path[-1]) > .2):
            path = path[1:]
        self.sent[goal["id"]] = path
        return approved_path(dict(goal, path=path))

    def integrate(self, world, cmd, intent, fault):
        patrol = world.driver.patrol if world.driver else None
        state = patrol.state if patrol else {}
        goal = state.get("goal")
        name = goal and goal["name"]
        introduced = self._plant.introduce(self.campus, self.scenario, name, any(cmd))
        fault = super().integrate(world, cmd, intent, fault)
        hit = None
        if self.scan is not None and goal and not self.detected:
            hit = detect(self.campus, (world.x, world.y, world.yaw), self.scan, goal["path"])
            if hit:
                self.detected = dict(hit, step=world.steps, goal=goal["id"])
        self.decision.update(post_added=introduced, detection=hit, exclusions=state.get("exclusions", []),
                             dispatched=goal and self.sent.get(goal["id"]), goal_name=name,
                             waypoint_index=state.get("idx"), review=state.get("review_kind"))
        return fault

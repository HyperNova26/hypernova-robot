# SPDX-License-Identifier: Apache-2.0
"""M36 free-body SIM, optical manual control and scan-derived corridor closure."""
from functools import partial
import math
import socket

import numpy as np

from hn_patrol.localization import PositionFix, RANGE_M, ScanLocalizer
from hn_patrol.patrol_scan import ScanClosures
from hn_patrol.perception import Perception
from hn_patrol.route import FRAME
from hn_patrol.sim_mission import ANCHORS
from hn_patrol.velocity_lease import sample_once
from hn_policy.session import SLOTS
from sim_models.integrated_plant import PhysicalSensors
from omni_gait import OmniTrot
from sim_models.pilot_plant import PilotRig
from policy_drive import Fixture
from sim_records.joint_recorder import JointRecorder
from sim_scenarios.patrol_routes import campus_routes, first, intrusion, second
from if12_feedback import decode_feedback
from sim_models.sensor_plant import dock_prior


class CampusTrot(OmniTrot):
    """Single SIM gait for both owners, with a bounded obstacle stride."""
    def stride(self, ramp, vx, scale):
        # The receiver already reduced vx. Applying the same factor again
        # on approach can leave the feet oscillating without progress.
        return ramp * min(scale, .65 + abs(vx))


class TimedFixture(Fixture):
    def __init__(self, timing, gait):
        super().__init__(gait)
        self.timing = timing

    def act(self, state):
        self.timing.mark("actor")
        try:
            return super().act(state)
        finally:
            self.timing.mark("actor_done")


def policy_factory(root, profile, timing=None):
    # Resolve a pinned learned policy before starting the control clock.
    # Installation, reset and proposal rejection still belong to Supervisor.
    if profile.policy == "HYPER4999":
        from hn_policy.catalog import load_actor
        model = load_actor(root, root/"actor.npz")
        model.name = profile.policy
        return lambda mode: model
    gait = {"CampusTrot": CampusTrot, "OmniTrot": OmniTrot}[profile.policy]
    return lambda mode: Fixture(gait()) if timing is None else TimedFixture(timing, gait())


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

    def survey(self):
        # Like the ray caster, this simulated instrument exposes only relative
        # measurements. It cannot provide a pose to navigation or the tracker.
        x, y, yaw = self.pose.tolist()
        c, s = math.cos(yaw), math.sin(yaw)
        observations = []
        for name, (px, py) in ANCHORS.items():
            dx, dy = px-x, py-y
            if math.hypot(dx, dy) <= RANGE_M:
                observations.append([name, round(c*dx+s*dy, 3), round(c*dy-s*dx, 3)])
        return observations


class PatrolRig(PilotRig):
    separate_receive = True
    input_fault = ""

    def __init__(self, stack, campus, case, work, root, data, binary, *, timing=None, **kwargs):
        from patrol_profile import Profile
        self.profile = Profile.read(root)
        factory = policy_factory(root, self.profile, timing)
        super().__init__(stack, campus, case, work, root, data, binary, m35=True, policy=factory,
                         board=self.profile.board, **kwargs)
        self.timing = timing
        self.drive.monitor_supply()
        decode = partial(decode_feedback, session=self.drive.device_session)
        self.joints = stack.enter_context(JointRecorder(work/"patrol.db", self.profile.board, SLOTS, decode=decode))
        self._plant = CampusSensors(self.campus, self.case)
        self.estimator = Perception(self.campus, dock_prior(self.campus), bidirectional=True,
                                    independent_position=True)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.review_socket = stack.enter_context(parent)
        self.review_socket.setblocking(False)
        self.recovery_fd = stack.enter_context(child).fileno()
        self.scenario = self.case
        # Disable the older M32 one-shot battery-loss injection named "blocked".
        self.case = "m36"
        long_route = self.scenario == "route12"
        self.routes = campus_routes(self.campus) if long_route else [first(self.campus), second(self.campus)]
        panels = [p for route in self.routes for p in route["points"]]
        levels = (220, 40, 220, 40) if long_route else (220, 40, 220)
        self.panels = {(p["x"], p["y"]): level for p, level in zip(panels, levels, strict=True)}
        if self.scenario == "missing":
            self.panels.pop((panels[0]["x"], panels[0]["y"]))
        self.closures = ScanClosures(self.campus)
        self.closure_update = None
        self.sent = {}

    def record(self, world, intent, before):
        super().record(world, intent, before)
        if world.driver:
            self.joints.capture(world.steps, world.driver.patrol.clock(), intent, self.drive)

    def observations(self, t):
        self.landmarks = self._plant.survey() if self.scan is not None else []
        return self._plant.sample(t, self.twist, self.scan)

    def estimate(self, t):
        self.scan, position = self.observations(t)
        return self.estimator.measure(t, self.twist, self.scan, position=position)

    def terminal(self, d, intent, fault):
        # Loss vetoes velocity, while the same simulated MCU maintains support
        # during independent position review. Keep all drive interlocks.
        return super().terminal(d, intent, "" if fault == "LOCALIZATION_LOST" else fault)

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
        # Also observe an unapproved proposal while stopped. A new obstacle
        # there invalidates the pending token before the operator can accept it.
        route = goal or state.get("detour")
        retreat = state.get("return_review") or state.get("station_review")
        change = self.closure_update = self.closures.observe(
            world.steps / 50, self.estimator, self.scan, route and route["path"], state.get("scan_exclusions", []),
            retreat=retreat and retreat.get("path"))
        hit = change["added"][0] if change and change["added"] else None
        self.decision.update(post_added=introduced, detection=hit, closure_update=change,
                             exclusions=state.get("exclusions", []),
                             dispatched=goal and self.sent.get(goal["id"]), goal_name=name,
                             waypoint_index=state.get("idx"), review=state.get("review_kind"))
        return fault

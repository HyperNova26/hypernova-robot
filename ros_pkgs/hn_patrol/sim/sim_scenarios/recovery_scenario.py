# SPDX-License-Identifier: Apache-2.0
"""A deterministic campus and a loss of localization between two waypoints."""
import math

import numpy as np

from hn_patrol.engine import Observation
from hn_patrol.localization import PositionFix
from hn_patrol.perception import Perception
from hn_patrol.recovery import RecoveryPatrol
from hn_patrol.route import CampusMap, FRAME
from sim_models.sensor_plant import SensorPlant


ANCHORS = {"north": (-.7, 1.3), "east": (1.4, -.3), "west": (-1.1, -.9)}
ANCHOR_POSE = (.07, -.03, .113)


def campus(*, walls=True):
    grid = np.full((121, 121), 254, np.uint8)
    if walls:
        grid[36, 45:75] = 0
        grid[33, 76:94] = 0
        grid[50:84, 36] = 0
    road = np.ones_like(grid, dtype=bool)
    road[65:71, 85:95] = False
    return CampusMap(grid, road, [-6.05, -6.05, 0.], (0., 0.), {"synthetic": "m42"})


def observations(anchors=ANCHORS, pose=ANCHOR_POSE):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [[name, (px-x)*c + (py-y)*s, (py-y)*c - (px-x)*s] for name, (px, py) in anchors.items()]


def ranges(grid, pose=ANCHOR_POSE):
    sensor = SensorPlant(grid, "reference", seed=42)
    sensor.pose[:] = pose
    return sensor._scan(0.)


POSE = (.7, 0., .04)


class LostRun:
    """Lose the estimate after W1. Keep SIM, mission and receipt clocks distinct."""
    def __init__(self, path):
        self.path, self.grid = path, campus()
        self.now, self.steady, self.stamp = 100., 30., .02
        self.estimator = Perception(self.grid, POSE, bidirectional=True, independent_position=True)
        self.estimator.measure(self.stamp, (0., 0., 0.), ranges(self.grid, POSE),
                               position=self.sample(POSE))
        for step in range(2, 17):
            self.stamp = step/50
            self.estimator.measure(self.stamp, (0., 0., 0.), ranges(self.grid, POSE) if step % 5 == 1 else None)
        if self.estimator.status(self.stamp)["position_age_ms"] != 300:
            raise RuntimeError("expected a 300 ms gap in independent position samples")
        if self.estimator.localizer.mode != "LOST":
            raise RuntimeError("localizer did not enter LOST after the sample gap")
        p = self.p = self.open()
        p.tick(Observation(0., 0.))
        saved = p.command("save", "save", name="test", points=[
            dict(name="W1", x=.6, y=0., required=True, inspect=False),
            dict(name="W2", x=1.7, y=0., required=True, inspect=True)])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        goal = p.tick(Observation(0., 0.))
        self.run = goal["run_id"]
        if goal["name"] != "W1" or not p.arrive(goal["id"], self.run, 1):
            raise RuntimeError("could not confirm arrival at W1")
        p.tick(Observation(.6, 0.))
        self.goal = p.tick(Observation(.6, 0.))
        if self.goal["name"] != "W2":
            raise RuntimeError("patrol did not advance from W1 to W2")
        self.tick(nav_fault="LOCALIZATION_LOST")
        if not p.state["lost"]:
            raise RuntimeError("patrol did not register position loss")

    def open(self):
        return RecoveryPatrol(self.path, self.grid, anchors=ANCHORS, clock=lambda: self.now)

    def tick(self, pose=POSE, **fields):
        self.now += .01
        self.steady += .01
        return self.p.tick(Observation(*pose, **fields))

    def sample(self, pose):
        return PositionFix(round(self.stamp*1e9), self.grid.version, FRAME, "trunk", "TRACKING", pose)

    def frame(self, pose=POSE, *, scope=None, transform=lambda fix: fix):
        scan = ranges(self.grid, pose)
        for i in range(5):
            self.now += .02
            self.steady += .02
            self.stamp += .02
            self.estimator.measure(self.stamp, (0., 0., 0.), scan if i == 4 else None,
                                   position=transform(self.sample(pose)) if i == 4 else None)
        self.p.position.observe(self.estimator, self.p.scope() if scope is None else scope, self.now,
                                self.stamp, observations(pose=pose), scan)

    def fix(self):
        for _ in range(5):
            self.frame()
            self.tick()
        if not self.p.position_current():
            raise RuntimeError("fresh recovery fix was not accepted")
        return self.p.position.token

    def review(self):
        token = self.fix()
        self.p.command("confirm", "confirm_position", token=token)
        if self.tick() is not None:
            raise RuntimeError("new goal issued before route approval")
        return self.p.snapshot()["detour"]["token"]

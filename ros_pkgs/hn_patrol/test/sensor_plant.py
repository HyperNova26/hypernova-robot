# SPDX-License-Identifier: Apache-2.0
"""M25 planar physics and synthetic sensor fixtures. Never imported by the estimator."""
import math
import numpy as np

from hn_patrol.localization import ANGLES, MOUNT_X, RANGE_M


class SensorPlant:
    def __init__(self, campus, case, seed=25):
        self.case = case
        self.rng = np.random.default_rng(seed)
        self.pose = np.array([*campus.station, 0.])
        self.origin = np.asarray(campus.origin[:2])
        self.walls = (campus._grid < 90)[::-1]
        self.cell = campus.resolution
        self.distances = np.arange(.01, RANGE_M, .015)[:, None]
        self.start = None
        self.actor = None
        # One scripted pedestrian crosses a fixed point on the W1 road.
        self.dock = np.asarray(campus.station)
        along = math.atan2(1., 4.9)
        self.axis = np.array([math.cos(along), math.sin(along)])
        self.side = np.array([-self.axis[1], self.axis[0]])

    def _scan(self, elapsed):
        # Only black occupancy is physical. The road, keepout and terrain
        # exclusions are planning rules, not perfect localization landmarks.
        x, y, yaw = self.pose
        ox, oy = x + MOUNT_X*math.cos(yaw), y + MOUNT_X*math.sin(yaw)
        a = ANGLES + yaw
        px = ox + self.distances*np.cos(a)
        py = oy + self.distances*np.sin(a)
        u = np.floor((px-self.origin[0])/self.cell).astype(int)
        v = np.floor((py-self.origin[1])/self.cell).astype(int)
        h, w = self.walls.shape
        hits = (u >= 0) & (v >= 0) & (u < w) & (v < h) & self.walls[v.clip(0, h-1), u.clip(0, w-1)]
        if self.actor is not None:
            hits |= (px-self.actor[0])**2 + (py-self.actor[1])**2 <= .22**2
        noise = self.rng.normal(0., .004, len(a))
        d = self.distances[hits.argmax(axis=0), 0] + noise
        ranges = np.where(hits.any(axis=0), d.clip(.01, RANGE_M-.001), RANGE_M)
        if self.case == "localization" and elapsed >= 1.:
            # Angular encoder loses its zero. Ranges and timestamps stay valid.
            ranges = np.roll(ranges, len(a)//2)
        return np.round(ranges, 4)

    def advance(self, step, applied):
        vx, vy, wz = applied
        if self.start is None and math.hypot(vx, vy) > .05:
            self.start = step
        elapsed = -1. if self.start is None else (step-self.start) / 50
        self.actor = (self.dock + 2.0*self.axis + (.75*elapsed - 2.5)*self.side
                      if self.case == "crossing" and 0 <= elapsed <= 7. else None)
        # Differentiate the actual displacement in the body frame. The plant
        # has small slip; the odometer and gyro have independent scale and noise.
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        delta = np.array([.992*(c*vx-s*vy), .992*(s*vx+c*vy), .996*wz])/50
        self.pose += delta
        dx, dy, da = delta*50
        measured = np.array([1.011*(c*dx+s*dy), 1.011*(c*dy-s*dx), .998*da])
        measured += self.rng.normal(0., (.001, .001, .0006))
        scan = None
        if step % 5 == 1 and not (self.case == "scan" and elapsed >= 1.):
            scan = self._scan(elapsed)
        return tuple(measured.tolist()), scan


def dock_prior(campus):
    # Deployment hint from the known dock, deliberately offset by 5 cm and
    # 0.015 rad. It is never replaced with the simulated body's initial pose.
    return [campus.station[0]+.04, campus.station[1]+.03, .015]


class SensorRig:
    """Isolate ground truth from control. Record it only for the offline scorer."""

    def __init__(self, campus, case, stream):
        from hn_patrol.perception import Perception
        self.estimator = Perception(campus, dock_prior(campus))
        self._plant = SensorPlant(campus, case)
        # Two stationary targets, independent of operator-controlled labels.
        self.panels = {(p["x"], p["y"]): level for p, level in
                       zip(campus.demo_points()[0], (40, 220), strict=True)}
        self.stream = stream
        self.case = case

    def capture(self, x, y):
        from hn_patrol.inspection import panel_frame
        if self.case == "frame" or (x, y) not in self.panels:
            return None
        return panel_frame(self.panels[x, y])

    def measure(self, step, applied):
        self.twist, self.scan = self._plant.advance(step, applied)
        return self.estimator.measure(step/50, self.twist, self.scan), self.twist

    def publish(self, nav, t):
        if self.scan is None:
            return
        points = np.column_stack((self.scan*np.cos(ANGLES), self.scan*np.sin(ANGLES), np.zeros(len(ANGLES))))
        nav.publish_observation(t, points, self.scan < RANGE_M, lost=self.estimator.localizer.mode == "LOST",
                                acquired=bool(self.estimator.localizer.fix))

    def record(self, world, intent, before):
        import json
        if self.stream is None:
            return
        plant, d, step = self._plant, world.driver, world.steps
        row = dict(step=step, twist=self.twist, scan=None if self.scan is None else self.scan.tolist(),
                   authorized=world.authorized, applied=world.commands[-1][1:], estimated=[world.x, world.y, world.yaw],
                   truth=plant.pose.tolist(), pedestrian=None if plant.actor is None else plant.actor.tolist(),
                   before=before, sensors=self.estimator.status(step/50), intent=intent,
                   lease=world.last_lease, generation=world.lease_generation,
                   guard=d.diag.get("reason") if d else None,
                   stopped=bool(d and d.diag.get("stop_confirmed") == "true"))
        if hasattr(self, "drive"):
            row.update(physics=self.drive.status(), guard_stopped=row["stopped"],
                       stopped=world.sensor_stop_confirmed(), **self.decision)
            if self.drive.halt:
                row["stop_observation"] = self.drive.stop_observation()
        self.stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

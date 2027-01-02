# SPDX-License-Identifier: Apache-2.0
"""M26 and M32 campus SIM. Sensors observe the one free body advanced by the C control loop."""
from collections import deque
import gzip
import json
import math
import time

import mujoco as mj
import numpy as np

from gait_assets import SCENE, validate_assets
from hn_patrol.control import motion_budget
from hn_patrol.energy import RESERVE
from hn_patrol.perception import Perception
from motor_loop import bridge
from robot_world import START, require
from drive_loop import BOARD, Drive, ZERO
from passive_support import Catch
from sim_models.sensor_plant import SensorPlant, SensorRig, dock_prior
from sim_records.sim_recorder import Recorder


def route(campus):
    x, y = campus.station
    return [dict(name="W1", x=x+1., y=y, required=True, inspect=True)]


def source(root, data, board=BOARD):
    require(mj.__version__ == "3.12.0", "expected MuJoCo 3.12.0")
    return dict(mujoco=mj.__version__, numpy=np.__version__, assets=validate_assets(root, data), board=board)


class PhysicalSensors(SensorPlant):
    """Synthesize the same M25 range and odometry errors from measured motion."""

    def read(self, drive):
        w = drive.world
        d = w.data
        mj.mj_forward(w.model, d)
        rot = d.xmat[w.trunk].reshape(3, 3)
        x, y, yaw = self.pose
        self.pose = np.array([*d.qpos[:2], math.atan2(rot[1, 0], rot[0, 0])])
        dx, dy, da = self.pose - (x, y, yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        measured = np.array([1.011*(c*dx+s*dy), 1.011*(c*dy-s*dx), .998*math.remainder(da, math.tau)])*50
        measured += self.rng.normal(0., (.001, .001, .0006))
        elapsed = -1. if drive.first is None else (drive.now-drive.first)/1e6
        if self.case == "crossing" and 0 <= elapsed <= 5.:
            self.actor = self.dock + (1.30, .75*elapsed-1.94)
        else:
            self.actor = None
        scan = None
        if (drive.now-START) % 100000 == 20000 and not (self.case == "scan" and elapsed >= 1.2):
            scan = self._scan(elapsed)
        return tuple(measured.tolist()), scan


class IntegratedRig(SensorRig):
    def __init__(self, stack, campus, case, work, root, data, binary, *, record, policy=None, m35=False, board=BOARD):
        self.work, self.case, self.campus = work, case, campus
        self.source = source(root, data, board)
        self.stream = stack.enter_context(Recorder(work/"ticks.jsonl")) if record else None
        self.rows = [] if record else deque(maxlen=1)
        call = stack.enter_context(bridge(binary, board, self.rows))
        self.m35 = m35
        if m35:
            from policy_drive import PolicyDrive
            self.drive = PolicyDrive(root, data/SCENE, campus.station, call, crc=case == "crc", record=record,
                                     policy=policy)
        else:
            self.drive = Drive(root, data/SCENE, campus.station, call, crc=case in ("crc", "crc_support"),
                               catch=Catch() if case == "crc_support" else None, record=record, policy=policy)
        from lidar_memory import HeightfieldRaycaster
        w = self.drive.world
        self.ground, = HeightfieldRaycaster.from_mujoco(w.model, w.data).fields
        self._plant = PhysicalSensors(campus, case)
        self.estimator = Perception(campus, dock_prior(campus), bidirectional=True)
        point, = route(campus)
        self.panels = {(point["x"], point["y"]): 220}

    def path(self, goal):
        from hn_patrol.ros_nav import approved_path
        # Rejoining the straight strip from a small lateral offset adds a
        # 90-degree spur. RPP can classify that spur as another reversing cusp.
        # Begin at its projection on the same approved edge. Never drop a
        # corner, skip a visit or bypass a swept-footprint check.
        points = goal["path"]
        if len(points) == 3:
            p, projection, end = points
            require(projection[1] == end[1] == self.campus.station[1]
                    and math.dist(p, projection) <= .2 and self.campus._clear(p, end)
                    and self.campus.station[0] <= projection[0] <= self.campus.station[0]+1.,
                    "invalid straight strip rejoin")
            goal = dict(goal, path=[projection, end])
        return approved_path(goal)

    def terminal(self, d, intent, fault):
        last = d and d.patrol.state["last_goal"]
        return bool(self.drive.first is not None and (fault or not intent["connected"]
                        or intent["queue"] != "ARMED" or (last and last["name"] == "HOME" and
                                                         intent["phase"] == "VERIFY")))

    def integrate(self, world, cmd, intent, fault):
        drive, t = self.drive, world.steps / 50
        d = world.driver
        # Reserve the complete interval at consumption. Keep ROS steady-clock
        # timestamps distinct from the M23 firmware microsecond epoch.
        now = time.monotonic_ns()
        stamps = d.source_times() if d else ()
        _, _, expires = world.last_lease
        limit, ttl = 0, 40
        if any(cmd):
            manual = world.manual
            manual_ms = int(manual.app.motion * 1000) if manual and manual.generation else None
            limit, ttl = motion_budget(
                now, stamps, lease_ms=expires, operator_ms=intent["deadline_ms"], motion_ms=d.motion.expires_ms,
                manual_ms=manual_ms)
            safe = d.observation().safe if ttl else None
            if world.timing:
                world.timing.admission(world, now, stamps, intent["deadline_ms"], manual_ms, limit, ttl, safe)
            if not ttl or not safe:
                cmd, fault, ttl = ZERO, "MOTION_LEASE_EXPIRED", 40
            elif self.m35 and drive.session.needs_feedback_round(world.lease_generation):
                # The first reply can still describe the installation tick.
                # Hold at the confirmed pose and resample the receiver next
                # cycle. Never queue this velocity or extend its deadline.
                cmd, limit, ttl = ZERO, 0, 40
        terminal = self.terminal(d, intent, fault)
        self.decision = dict(window_ns=now, source_ms=stamps, limit_ms=limit, ttl_ms=ttl, terminal=terminal,
                             authority=d.motion.reason if d else None, candidate=world.candidate)
        if self.m35:
            manual = world.manual
            row = dict(self.decision, intent=intent, lease=world.last_lease, generation=world.lease_generation,
                       authorized=list(world.authorized), manual=manual.generation if manual else 0,
                       manual_until_ms=int(manual.app.motion * 1000) if manual else 0)
            self.decision["policy"] = drive.cycle(
                row, cmd, world.speed_scale, run_id=d.run if d else None,
                receiver=world.nav.sampled_decision if d else None, commit=world.nav.commit_motion)
            self.decision["ttl_ms"] = row["ttl_ms"]
            if world.timing:
                world.timing.mark("sensors")
        else:
            drive.step(cmd, world.lease_generation, terminal, ttl, world.speed_scale,
                       manual=bool(getattr(self, "omni", False) and world.manual and world.manual.generation))
        if drive.halt:
            world.devices.latch_emergency()
        self.twist, self.scan = self._plant.read(drive)
        before = world.x, world.y
        world.x, world.y, world.yaw = self.estimate(t)
        after = world.x, world.y
        guard = world.campus_monitor.guard
        if not guard.campus.free(*after) or not guard.campus._clear(before, after):
            fault = fault or "UNSAFE_POSITION"
        if guard.reason == "READY":
            fault = fault or guard.position_fault(*after)
        if d:
            power = world.devices.power
            power.percentage = max(0., power.percentage - world.meter.cost(math.hypot(*self.twist[:2])/50))
            if power.percentage < RESERVE:
                fault = fault or "BATTERY_RESERVE"
        # The sensor mount is levelled. Publish the estimated planar transform,
        # but feed measured gravity, vertical velocity and terrain heights to M1.
        w, ground = drive.world, self.ground
        data = w.data
        c, s = math.cos(world.yaw), math.sin(world.yaw)
        vx, vy, wz = self.twist
        vel = (vx, vy, data.qvel[2])
        world.nav.publish_state(t, (*after, data.qpos[2]), ((c, -s, 0.), (s, c, 0.), (0., 0., 1.)),
                                vel, (0., 0., wz))
        xy = w.io.height_scan_world_xy(self._plant.pose[:2], self._plant.pose[2], center=(0., 0.))
        hits = ground.surface((xy[:, 0]-ground.vx0)/ground.res, (xy[:, 1]-ground.vy0)/ground.res)
        state = dict(projected_gravity_b=-data.xmat[w.trunk].reshape(3, 3)[2], base_lin_vel_b=vel,
                     command=drive.command, base_pos_z=data.qpos[2], height_hits_z=hits)
        world.status.publish(world.estimator.update(state, t))
        return drive.fault or fault

    def estimate(self, t):
        return self.estimator.measure(t, self.twist, self.scan)

    def save(self):
        if self.stream:
            (self.work/"source.json").write_text(json.dumps(self.source, indent=2) + "\n")
            with gzip.open(self.work/"bus.jsonl.gz", "wt", compresslevel=2) as stream:
                for row in self.rows:
                    stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
            if self.drive.world.samples:
                np.savez_compressed(self.work/"physics.npz", **self.drive.world.trace())

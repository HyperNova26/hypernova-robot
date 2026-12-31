# SPDX-License-Identifier: Apache-2.0
"""HYPER v1 on PAIR360. One 50 Hz policy tick advances 16 MuJoCo substeps.

Only the isolated SIM fixture imports this module. No transport or ROS publisher.
"""
import math
import re

import mujoco as mj
import numpy as np

from actuator_model import DCMotor
from lidar_memory import LidarMemoryHeightMap, LidarSensor
from nav_lidar import MujocoNavLidar, nav_lidar_pattern
from policy_io import load_policy_io
from runner import PolicyRunner

from gait_audit import GaitAudit, STRIDE
from stand_transition import advance, profile


def assemble(io, urdf, scene, start, *, refine=False):
    """Match 44c6847 play_mujoco and M5's solver settings, with real campus hfields."""
    terrain = mj.MjSpec.from_file(str(scene))
    terrain.compiler.inertiafromgeom = mj.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
    friction = [.85, .005, .0001]
    for geom in terrain.geoms:
        geom.friction = friction
    model = terrain.compile()
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    distance = mj.mj_ray(model, data, np.array([*start, 60.]), np.array([0., 0., -1.]),
                         np.array([1, 0, 0, 0, 0, 0], np.uint8), 1, -1, np.zeros(1, np.int32))
    if distance < 0 or model.nhfield != 2:
        raise ValueError("campus ground or obstacle hfield missing")
    # The v1 visual mesh exceeds MuJoCo's triangle limit. Keep collision geometry.
    xml = re.sub(r"<mujoco>.*?</mujoco>", "", urdf.read_text(), flags=re.S)
    block = f'<mujoco><compiler meshdir="{urdf.parent}" strippath="false" discardvisual="true"/></mujoco>'
    robot = mj.MjSpec.from_string(re.sub(r"(<robot\b[^>]*>)", lambda m: m[1] + block, xml, count=1))
    robot.compiler.fusestatic = False
    robot.compiler.inertiafromgeom = terrain.compiler.inertiafromgeom
    if refine:
        from refine_geometry import refine_collisions
        refine_collisions(robot, urdf)
    for geom in robot.geoms:
        geom.group = 1
        if geom.contype or geom.conaffinity:
            geom.contype = geom.conaffinity = 1
            geom.friction = friction
    for joint in robot.joints:
        joint.damping = np.zeros_like(joint.damping)
        joint.frictionloss = joint.armature = 0.
    body = robot.body(io.root_link)
    body.add_freejoint()
    frame = terrain.worldbody.add_frame(pos=[*start, 60. - distance + .40])
    frame.attach_body(body, "hn_", "")
    for name, effort in zip(io.joints, io.effort_limit):
        motor = terrain.add_actuator(name=name, target="hn_" + name, trntype=mj.mjtTrn.mjTRN_JOINT)
        motor.gaintype, motor.biastype = mj.mjtGain.mjGAIN_FIXED, mj.mjtBias.mjBIAS_NONE
        motor.gainprm[0] = 1.
        motor.ctrllimited, motor.ctrlrange = 1, [-float(effort), float(effort)]
    model = terrain.compile()
    model.opt.timestep = io.sim_dt / 4
    model.geom_solref[:] = [.002, 1]
    model.geom_solimp[:, :3] = [.99, .999, .001]
    if (model.nq, model.nv, model.nu, model.opt.timestep, io.policy_dt) != (19, 18, 12, .00125, .02):
        raise ValueError("expected one 12-axis HYPER at 800/50 Hz")
    return model


class Gait:
    def __init__(self, root, scene, station, *, comparison=False, trial=None, on_contact=None,
                 settle_wait=None, refine=False):
        if mj.__version__ != "3.12.0":
            raise ValueError("use the pinned M5 MuJoCo 3.12.0")
        self.comparison = comparison
        self.on_contact = on_contact
        self.settle = profile(settle_wait) if settle_wait is not None else None
        self.settle_verify = False
        self.stand_blend = 1.
        io = self.io = load_policy_io(root / "policies/urdf_v1/policy_io.yaml")
        urdf = root / io.urdf
        self.refine = refine
        m = self.model = assemble(io, urdf, scene, station, refine=refine)
        self.trial = trial
        if trial:
            trial.configure(m, m.body("hn_" + io.root_link).id)
        d = self.data = mj.MjData(m)
        self.q = np.array([m.joint("hn_" + n).qposadr[0] for n in io.joints])
        self.v = np.array([m.joint("hn_" + n).dofadr[0] for n in io.joints])
        self.body = m.body("hn_" + io.root_link).id
        self.feet = [m.body("hn_" + n).id for n in io.foot_links]
        d.qpos[self.q] = io.default_pos
        mj.mj_forward(m, d)
        self.lidar = MujocoNavLidar(io, urdf, m, d, nav_lidar_pattern(io, max_range_m=3.))
        self.policy_lidar = LidarSensor(io, urdf, self.lidar.ground)
        self.runner = PolicyRunner(io, root / "actor.npz")
        self.runner.height_memory = LidarMemoryHeightMap(io)
        self.runner.reset()
        self.motor = DCMotor(io)
        self.audit = GaitAudit(io.joints)
        self.idle = 50
        self.fault = ""
        self.steps = self.corrected = self.actor_steps = self.contact_steps = self.self_contacts = 0
        self.contact_examples = []
        self.quiet = self.scans = self.points = self.obstacles = 0
        self.peak_tilt = self.peak_torque = 0.
        self.pos = d.xpos[self.body].copy()
        self.rotation = d.xmat[self.body].reshape(3, 3).copy()
        self.yaw = 0.
        self.readback = self._state(np.zeros(3))

    def _state(self, command):
        d, rot = self.data, self.rotation
        xy = self.io.height_scan_world_xy(self.pos[:2], self.yaw, center=(0., 0.))
        ground, = self.lidar.ground.fields
        hits = ground.surface((xy[:, 0]-ground.vx0)/ground.res, (xy[:, 1]-ground.vy0)/ground.res)
        if not np.isfinite(hits).all():
            raise ValueError("outside measured terrain")
        return dict(base_lin_vel_b=rot.T @ d.qvel[:3], base_ang_vel_b=d.qvel[3:6].copy(),
                    projected_gravity_b=-rot[2].copy(), command=np.asarray(command),
                    joint_pos=d.qpos[self.q], joint_vel=d.qvel[self.v],
                    height_hits_z=hits, base_pos_z=np.array([self.pos[2]]))

    def _target(self, cmd, verifying):
        wait = self.settle["wait_ticks"] if self.settle else None
        self.idle, w = advance(self.idle, cmd, wait, verifying=verifying, previous=self.settle_verify)
        self.settle_verify, self.stand_blend = verifying, w
        state = dict(self.readback, command=np.asarray(cmd))
        if self.trial:
            # Perturb only the input to the actor. M1 and Nav2 still see truth.
            state = self.trial.gyro.sample(state)
            self.trial.gyro_input = state["base_ang_vel_b"].copy()
        state["height_scan"] = self.runner.height_memory.update(
            self.pos[:2], self.yaw, self.data.xpos[self.feet],
            lambda: self.policy_lidar.scan(self.pos, self.rotation))
        nominal = self.io.default_pos.astype(float)
        if w == 1 or self.fault:
            raw = nominal
        else:
            raw = self.runner.act(state).astype(float)
            self.actor_steps += 1
        bad = self.audit.target(raw)
        if bad and not self.comparison:
            self.fault = self.fault or "JOINT_TARGET_REJECTED"
        target = nominal if self.fault else (1-w)*raw + w*nominal
        # SIM-only stand damping. Walking retains the actor's original 0.5.
        self.motor.kd = self.io.kd + (1.5-self.io.kd) * (1. if self.fault else w)
        if w or self.fault:
            self.runner.last_action = ((target-nominal)/self.io.action_scale).astype(np.float32)
        if self.comparison:
            self.corrected += bool(bad)
        target = np.asarray(self.audit.applied(target, comparison=self.comparison))
        self.raw, self.target = raw, target
        return target

    def step(self, cmd, *, verifying=False):
        m, d = self.model, self.data
        target = self._target(cmd, verifying)
        for _ in range(STRIDE):
            d.ctrl[:] = self.motor(target, d.qpos[self.q], d.qvel[self.v])
            self.peak_torque = max(self.peak_torque, float(np.abs(d.ctrl).max()))
            if self.on_contact is not None:
                before = d.qpos.copy()
            mj.mj_step(m, d)
            self.audit.feedback(d.qpos[self.q], d.qvel[self.v])
            if d.ncon:
                ids = m.geom_bodyid[d.contact.geom]
                self.contact_steps += int(np.any((ids != 0).sum(axis=1) == 1))
                internal = (ids != 0).all(axis=1)
                if internal.any():
                    self.self_contacts += 1
                    if self.on_contact is not None:
                        self.on_contact(self, before, np.flatnonzero(internal))
                    if self.trial and len(self.contact_examples) < 32:
                        # mj_step's contacts refer to the start of the substep.
                        for index in np.flatnonzero(internal)[:32-len(self.contact_examples)]:
                            contact = d.contact[index]
                            wrench = np.zeros(6)
                            if contact.efc_address >= 0:
                                mj.mj_contactForce(m, d, int(index), wrench)
                            self.contact_examples.append(dict(
                                physics_step=self.audit.substeps-1,
                                bodies=[m.body(int(i)).name for i in ids[index]],
                                geoms=contact.geom.tolist(), xyz_m=contact.pos.tolist(),
                                separation_m=float(contact.dist), active=bool(contact.efc_address >= 0),
                                normal_force_n=float(wrench[0])))
            # Check body and twelve joints at the same physics instant.
            rot = np.empty(9)
            mj.mju_quat2Mat(rot, d.qpos[3:7])
            body_v = rot.reshape(3, 3).T @ d.qvel[:3]
            still = math.hypot(*body_v[:2]) < .02 and abs(d.qvel[5]) < .05
            self.quiet = self.quiet + 1 if still and self.audit.last_speed <= .02 else 0
        self.steps += 1
        if abs(d.time - self.steps*.02) > 1e-7 or not np.isfinite(d.qpos).all() or d.warning.number.any():
            raise ValueError("MuJoCo reset, nonfinite pose or solver warning")
        # mj_step leaves derived xmat/xpos at the previous substep.
        mj.mj_forward(m, d)
        if self.trial:
            self.trial.check_contact(self)
        self.pos = d.xpos[self.body].copy()
        self.rotation = d.xmat[self.body].reshape(3, 3).copy()
        self.yaw = math.atan2(self.rotation[1, 0], self.rotation[0, 0])
        self.peak_tilt = max(self.peak_tilt, math.degrees(math.acos(np.clip(self.rotation[2, 2], -1, 1))))
        self.readback = self._state(np.zeros(3) if self.fault else cmd)
        return self.readback

    @property
    def still(self):
        return self.quiet >= 401

    def scan(self):
        pts, obstacles = self.lidar.scan(self.pos, self.rotation)
        self.scans += 1
        self.points += len(pts)
        self.obstacles += int(obstacles.sum())
        return pts, obstacles

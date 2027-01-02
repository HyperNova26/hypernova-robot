# SPDX-License-Identifier: Apache-2.0
"""One free-floating HYPER on flat ground, driven exclusively by GO bytes."""
import math

import mujoco as mj
import numpy as np

from hn_policy.session import NOMINAL, SLOTS
from motor_peer import Motors
from sim_scenarios.terrain_trial import configure

START = 1_000_000
STEP = 1250
PERIOD = 20000
BOARD_LOAD = 1.0


def require(ok, why):
    if not ok:
        raise ValueError(why)


class World:
    def __init__(self, root, load, lidar=False, *, scene=None, station=(0., 0.)):
        # Imported only after verifying the pinned Python, URDF and terrain files.
        from sim_models.mujoco_gait import assemble, load_policy_io

        self.io = io = load_policy_io(root / "policies/urdf_v1/policy_io.yaml")
        urdf = root / io.urdf
        self.model = m = assemble(io, urdf, scene or root / "flat/scene/scene.xml", station, refine=True)
        self.trunk = m.body("hn_" + io.root_link).id
        self.feet = [m.body("hn_" + name).id for name in io.foot_links]
        self.config = configure(m, self.trunk, payload_kg=load)
        self.data = d = mj.MjData(m)
        self.q = np.array([m.joint("hn_" + n).qposadr[0] for n in SLOTS])
        self.v = np.array([m.joint("hn_" + n).dofadr[0] for n in SLOTS])
        self.a = np.array([m.actuator(n).id for n in SLOTS])
        require(sorted(self.a) == list(range(12)) and all(
            m.actuator_trnid[self.a[i], 0] == m.joint("hn_" + n).id for i, n in enumerate(SLOTS)),
            "actuator order")
        # Only set initial conditions here, before any command or physics step.
        d.qpos[self.q] = NOMINAL
        d.qpos[2] = .33 if scene is None else m.qpos0[2] - .07  # 33 cm above the terrain ray hit
        mj.mj_forward(m, d)
        if lidar:
            from lidar_memory import HeightfieldRaycaster, LidarMemoryHeightMap, LidarSensor
            self.lidar = LidarSensor(io, urdf, HeightfieldRaycaster.from_mujoco(m, d))
            self.memory = LidarMemoryHeightMap(io)
            self.memory.reset()
        self.now = START
        self.drives = Motors()
        self.expires = {}
        self.samples = []
        self.wire = []
        self.record_initial = np.r_[d.qpos[:7], d.qpos[self.q], d.qvel[:6], d.qvel[self.v]]

    def sensors(self, actor, report):
        """The actor gets joint observations only through host telemetry."""
        d = self.data
        mj.mj_forward(self.model, d)
        pos = d.xpos[self.trunk]
        rot = d.xmat[self.trunk].reshape(3, 3)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        scan = self.memory.update(pos[:2], yaw, d.xpos[self.feet], lambda: self.lidar.scan(pos, rot))
        order = [SLOTS.index(key) for key in actor.joints]
        return dict(base_lin_vel_b=rot.T @ d.qvel[:3], base_ang_vel_b=d.qvel[3:6].copy(),
                    projected_gravity_b=-rot[2].copy(), base_pos_z=np.array([pos[2]]),
                    height_scan=scan, joint_pos=np.asarray(report["q"])[order],
                    joint_vel=np.asarray(report["dq"])[order])

    def advance(self, end):
        """Split a nominal 800 Hz step at every delivery and watchdog edge."""
        require(end >= self.now, "physics time reversed")
        m, d = self.model, self.data
        while self.now < end:
            boundary = (self.now // STEP + 1) * STEP
            until = min(end, boundary, min(self.expires.values(), default=end))
            require(until > self.now, "invalid event order")
            m.opt.timestep = (until - self.now) * 1e-6
            tau = self.drives.torques(d.qpos[self.q], d.qvel[self.v], self.now)
            mode = self.drives.modes(self.now)
            # The only input to MuJoCo is torque derived by the simulated drives.
            d.ctrl[self.a] = tau
            mj.mj_step(m, d)
            require(abs(d.time - (until - START) * 1e-6) < 1e-8 and not d.warning.number.any(),
                    "MuJoCo time discontinuity or solver warning")
            contact = d.contact
            ids = m.geom_bodyid[contact.geom[contact.efc_address >= 0]]
            internal = d.ncon > 0 and (ids != 0).all(axis=1).any()
            trunk_contact = d.ncon > 0 and ((ids == 0).any(axis=1) & (ids == self.trunk).any(axis=1)).any()
            touching = set(ids[(ids == 0).any(axis=1)].ravel())
            feet = sum(1 << i for i, body in enumerate(self.feet) if body in touching)
            self.samples.append((until, d.qpos[:7].copy(), d.qvel[:6].copy(), d.qpos[self.q],
                                 d.qvel[self.v], tau, mode, internal, trunk_contact, feet))
            self.now = until
            if self.expires:
                self.expires = {i: t for i, t in self.expires.items() if t > until}

    def exchange(self, slot, hex_tx, *, error=0):
        """The sensor snapshot is taken on receipt, before another integration step."""
        d = self.data
        tx = bytes.fromhex(hex_tx)
        self.drives.accept(slot, tx, self.now)
        if tx[2] >> 4 and not error:
            self.expires[slot] = self.now + self.drives.watchdog_us
        else:
            self.expires.pop(slot, None)
        q, dq = d.qpos[self.q[slot]], d.qvel[self.v[slot]]
        effort = d.actuator_force[self.a[slot]]
        rx = self.drives.feedback(slot, q, dq, effort, self.now, error=error)
        self.wire.append((self.now, slot, hex_tx, rx.hex()))
        return rx.hex()

    def trace(self):
        names = ("us", "pose", "body_v", "q", "dq", "tau", "mode", "internal", "trunk_contact", "feet")
        arrays = {n: np.asarray(v) for n, v in zip(names, zip(*self.samples), strict=True)}
        return dict(arrays, initial=self.record_initial, deliveries=np.array(
            self.wire, dtype=[("us", "<i8"), ("slot", "u1"), ("tx", "S34"), ("rx", "S32")]))

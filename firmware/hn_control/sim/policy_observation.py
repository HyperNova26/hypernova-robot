# SPDX-License-Identifier: Apache-2.0
"""Connect the M23 MuJoCo world and SIM bridge to the HYPER v1 observation layer."""
import math

from hn_runtime.feedback import ROUND_US
from hn_runtime.observation import JOINTS, SCAN_US, ObservationSource, SensorSample, checked_scan
from robot_world import PERIOD, START, require
from if12_feedback import decode_feedback


def _feedback(report, seq, now):
    """Compatibility entry for callers that only need the acquisition time."""
    return decode_feedback(report, seq, now).sample_ms


class _Scan:
    def __init__(self, sensor):
        self.sensor = sensor
        self.count = 0

    def scan(self, pos, rot):
        xyz = checked_scan(self.sensor.scan(pos, rot))
        self.count += 1
        return xyz


class SimSensors:
    """MuJoCo owns body kinematics and terrain. Joint states come only from the MCU."""

    def __init__(self, root, world):
        from lidar_memory import HeightfieldRaycaster, LidarSensor

        io = world.io
        require(io.schema == 2 and io.raw["robot"]["hardware_revision"] == "v1" and
                tuple(io.joints) == JOINTS and io.hs_shape == (17, 11) and
                PERIOD == ROUND_US and io.policy_dt == PERIOD / 1e6 and
                io.lidar["scan_period_s"] == SCAN_US / 1e6, "incompatible HYPER v1 observation layout")
        self.world = world
        rays = HeightfieldRaycaster.from_mujoco(world.model, world.data)
        world.lidar = _Scan(LidarSensor(io, root / io.urdf, rays))

    def reset(self):
        from lidar_memory import LidarMemoryHeightMap

        # A new binding must also reset the acquisition clock.
        self.world.memory = LidarMemoryHeightMap(self.world.io)
        self.world.lidar.count = 0

    def read(self, now_us):
        import mujoco as mj

        w = self.world
        d = w.data
        require(type(w.now) is int and w.now == now_us and
                abs(d.time - (w.now - START) * 1e-6) < 1e-8, "stale body clock")
        mj.mj_forward(w.model, d)
        pos = d.xpos[w.trunk]
        rot = d.xmat[w.trunk].reshape(3, 3)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        count = w.lidar.count
        scan = w.memory.update(pos[:2], yaw, d.xpos[w.feet], lambda: w.lidar.scan(pos, rot))
        return SensorSample(w.now, rot, d.qvel[:3], d.qvel[3:6], pos[2], scan, w.lidar.count - count)


class Observations(ObservationSource):
    def __init__(self, root, world):
        self.world = world
        super().__init__(SimSensors(root, world), start_us=START)

    def sample(self, report, seq):
        """Legacy trial entry. The runtime consumes only decoded feedback."""
        try:
            feedback = decode_feedback(report, seq, self.world.now)
        except ValueError:
            self.invalidate()
            raise
        return self.observe(feedback, seq)

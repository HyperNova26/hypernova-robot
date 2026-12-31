# SPDX-License-Identifier: Apache-2.0
"""SIM-only HYPER v1 observation source for the R7 bridge and M23 world."""
import numpy as np

from hn_policy.session import SLOTS
from m23_world import PERIOD, START, require
from m38_feedback import decode_feedback

# IF-12 is leg-major. The verified 4999 policy is hip/thigh/calf-major.
JOINTS = tuple(name for axis in range(3) for name in SLOTS[axis::3])
_SCAN_US = 50_000
_LENGTHS = dict(base_lin_vel_b=3, base_ang_vel_b=3, projected_gravity_b=3,
                base_pos_z=1, height_scan=187, joint_pos=12, joint_vel=12)


def _feedback(report, seq, now):
    """Compatibility entry for callers that only need the acquisition time."""
    return decode_feedback(report, seq, now).sample_ms


class _Scan:
    """Record acquisition only when the 20 Hz raycaster is actually called."""

    def __init__(self, sensor):
        self.sensor = sensor
        self.count = 0

    def scan(self, pos, rot):
        xyz = np.asarray(self.sensor.scan(pos, rot))
        require(xyz.shape == (915, 3) and xyz.dtype.kind == "f", "LiDAR shape")
        hit = np.isfinite(xyz).all(axis=1)
        # A missed ray is (+inf, +inf, +inf). Reject a lost scan before the
        # policy's terrain memory can silently fill it with a foot plane.
        require(hit.any() and (hit | np.isposinf(xyz).all(axis=1)).all(), "invalid LiDAR scan")
        self.count += 1
        return xyz


class Observations:
    """One source owns a world's LiDAR memory for the lifetime of a drive."""

    joints = JOINTS

    def __init__(self, root, world):
        # Use the same pinned policy assets and sensor implementation as M23.
        from lidar_memory import HeightfieldRaycaster, LidarSensor

        io = world.io
        require(io.schema == 2 and io.raw["robot"]["hardware_revision"] == "v1" and
                tuple(io.joints) == JOINTS and io.hs_shape == (17, 11) and
                io.policy_dt == PERIOD / 1e6 and io.lidar["scan_period_s"] == _SCAN_US / 1e6,
                "incompatible HYPER v1 observation layout")
        self.world = world
        rays = HeightfieldRaycaster.from_mujoco(world.model, world.data)
        world.lidar = _Scan(LidarSensor(io, root / io.urdf, rays))
        self._last_seq = 1
        self.reset()

    def reset(self):
        from lidar_memory import LidarMemoryHeightMap

        # Its reset() clears cells but keeps the scan clock. A new binding
        # needs a fresh scan on its very first observation, even mid-period.
        self.world.memory = LidarMemoryHeightMap(self.world.io)
        self.world.lidar.count = 0
        self._first_seq = None
        self._ready = True
        self.observed_ms, self.stamps = None, {}

    def sample(self, report, seq):
        """Return the seven policy inputs for the upcoming 1-based control round."""
        require(self._ready, "observation source requires reset")
        self._ready = False
        previous_scan = self.stamps.get("scan_ms")
        self.observed_ms, self.stamps = None, {}
        try:
            world = self.world
            now = world.now
            require(type(seq) is int and self._last_seq < seq <= 0xffffffff and
                    (self._first_seq is None or seq == self._last_seq + 1) and
                    type(now) is int and now == START + (seq - 1) * PERIOD, "observation sequence")
            feedback = decode_feedback(report, seq, now)
            require(abs(world.data.time - (now - START) * 1e-6) < 1e-8, "stale body clock")
            body_ms = now // 1000
            if self._first_seq is None:
                self._first_seq = seq
            elapsed = (seq - self._first_seq) * PERIOD
            due = elapsed // _SCAN_US != (elapsed - PERIOD) // _SCAN_US
            count = world.lidar.count
            state = world.sensors(self, {"q": feedback.q, "dq": feedback.dq})
            require(world.lidar.count == count + int(due), "missing or unexpected LiDAR scan")
            scan_ms = body_ms if due else previous_scan
            require(scan_ms is not None and 0 <= body_ms - scan_ms < _SCAN_US // 1000, "stale LiDAR")
            require(state.keys() == _LENGTHS.keys() and all(
                isinstance(state[k], np.ndarray) and state[k].shape == (n,) and
                state[k].dtype.kind == "f" and np.isfinite(state[k]).all()
                for k, n in _LENGTHS.items()), "invalid policy observation")
            require(abs(np.linalg.norm(state["projected_gravity_b"]) - 1.) < 1e-5, "invalid gravity")
        except (AttributeError, IndexError, KeyError, OverflowError, TypeError) as exc:
            raise ValueError("malformed SIM observation") from exc
        self.stamps = dict(joint_ms=feedback.sample_ms, body_ms=body_ms, scan_ms=scan_ms)
        self.observed_ms = min(self.stamps.values())
        self._last_seq, self._ready = seq, True
        return state

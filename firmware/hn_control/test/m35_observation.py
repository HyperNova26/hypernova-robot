# SPDX-License-Identifier: Apache-2.0
"""SIM-only HYPER v1 observation source for the R7 bridge and M23 world."""
import struct

import numpy as np

from hn_policy.session import SLOTS
from m23_wire_audit import _if12
from m23_world import PERIOD, START, require

# IF-12 is leg-major. The verified 4999 policy is hip/thigh/calf-major.
JOINTS = tuple(name for axis in range(3) for name in SLOTS[axis::3])
_SCAN_US = 50_000
_LENGTHS = dict(base_lin_vel_b=3, base_ang_vel_b=3, projected_gravity_b=3,
                base_pos_z=1, height_scan=187, joint_pos=12, joint_vel=12)
_CLEAR = dict(faults=0, rejection=0, stop=0, sent=0xfff, answered=0xfff, failed_slot=255,
              brake_sent=0, brake_answered=0, brake_failed=0, detail=0)


def _feedback(report, seq, now):
    """Check the original STATUS and four FB frames before using decoded axes."""
    previous = seq - 1
    stamp = (now - PERIOD) // 1000
    expected = dict(_CLEAR, accepted=previous, confirmed=previous, applied=previous, sample_ms=stamp)
    require(report["ok"] is True and report["valid"] is True and
            all(type(report[k]) is int and report[k] == v for k, v in expected.items()),
            "incomplete R7 report")
    frames = report["if12"]
    # The boot report has wire sequence 1. Each completed round adds one report.
    require(len(frames) == 5, "incomplete IF-12 report")
    status = _if12(frames[0], "R7", 0x20, 0, seq)
    require(stamp <= struct.unpack_from("<I", status)[0] < now // 1000 and
            status[4:] == struct.pack("<II24x", previous, previous), "R7 STATUS")
    vectors = [report[k] for k in ("q", "dq", "tau")]
    require(all(len(v) == 12 for v in vectors), "incomplete R7 axes")
    for leg, frame in enumerate(frames[1:]):
        fb = _if12(frame, "R7", 0x21, leg, seq)
        require(struct.unpack_from("<I", fb)[0] == stamp and fb[34:] == b"\x07\x00", "stale R7 FB")
        for axis, (q, dq, tau, _, error) in enumerate(struct.iter_unpack("<hhhhH", fb[4:34])):
            i = 3 * leg + axis
            require(not error and all(type(v[i]) in (int, float) and v[i] == value / 1000
                                      for v, value in zip(vectors, (q, dq, tau))), "R7 axis mismatch")
    return stamp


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
            joint_ms = _feedback(report, seq, now)
            require(abs(world.data.time - (now - START) * 1e-6) < 1e-8, "stale body clock")
            body_ms = now // 1000
            if self._first_seq is None:
                self._first_seq = seq
            elapsed = (seq - self._first_seq) * PERIOD
            due = elapsed // _SCAN_US != (elapsed - PERIOD) // _SCAN_US
            count = world.lidar.count
            state = world.sensors(self, report)
            # JSON encodes a stationary all-zero velocity vector as integers.
            for key in ("joint_pos", "joint_vel"):
                state[key] = state[key].astype(float, copy=False)
            require(world.lidar.count == count + int(due), "missing or unexpected LiDAR scan")
            scan_ms = body_ms if due else previous_scan
            require(scan_ms is not None and 0 <= body_ms - scan_ms < _SCAN_US // 1000, "stale LiDAR")
            require(state.keys() == _LENGTHS.keys() and all(
                isinstance(state[k], np.ndarray) and state[k].shape == (n,) and
                state[k].dtype.kind == "f" and np.isfinite(state[k]).all()
                for k, n in _LENGTHS.items()), "invalid policy observation")
            require(abs(np.linalg.norm(state["projected_gravity_b"]) - 1.) < 1e-5, "invalid gravity")
        except (AttributeError, IndexError, KeyError, OverflowError, TypeError, struct.error) as exc:
            raise ValueError("malformed SIM observation") from exc
        self.stamps = dict(joint_ms=joint_ms, body_ms=body_ms, scan_ms=scan_ms)
        self.observed_ms = min(self.stamps.values())
        self._last_seq, self._ready = seq, True
        return state

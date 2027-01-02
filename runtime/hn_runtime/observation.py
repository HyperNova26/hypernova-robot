# SPDX-License-Identifier: Apache-2.0
"""Build HYPER v1 policy observations from decoded joint, body and terrain samples."""
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from hn_policy.limits import sim_measurement_limits

from .feedback import DeviceFeedback, ROUND_US


# The bus carries three axes per leg. The observation preserves the v1 policy order.
JOINTS = tuple(f"{leg}_{axis}_joint" for axis in ("hip", "thigh", "calf")
               for leg in ("FL", "FR", "RL", "RR"))
_ORDER = [leg * 3 + axis for axis in range(3) for leg in range(4)]
_ANGLES, _SPEED, _EFFORT, _TRAVEL_MRAD_S, _DELTA_ERROR_NRAD = sim_measurement_limits()
_MODEL = tuple((lo / 1000, hi / 1000) for lo, hi in _ANGLES)
SCAN_US = 50_000
_LENGTHS = dict(base_lin_vel_b=3, base_ang_vel_b=3, projected_gravity_b=3,
                base_pos_z=1, height_scan=187, joint_pos=12, joint_vel=12)


def _check(condition, reason):
    if not condition:
        raise ValueError(reason)


@dataclass(frozen=True, slots=True)
class SensorSample:
    """A body snapshot and its terrain memory, with actual acquisitions in this tick."""

    stamp_us: int
    world_from_body: np.ndarray
    linear_world: np.ndarray
    angular_body: np.ndarray
    height_m: float
    terrain_m: np.ndarray
    scans: int


class SensorPort(Protocol):
    def reset(self) -> None: ...
    def read(self, now_us: int) -> SensorSample: ...


def checked_scan(points):
    """Reject a blind or corrupt LiDAR frame before terrain memory can fill it in."""
    xyz = np.asarray(points)
    _check(xyz.shape == (915, 3) and xyz.dtype.kind == "f", "LiDAR shape")
    hit = np.isfinite(xyz).all(axis=1)
    # A missed ray is (+inf, +inf, +inf).
    _check(hit.any() and (hit | np.isposinf(xyz).all(axis=1)).all(), "invalid LiDAR scan")
    return xyz


def _state(body, feedback):
    rotation = body.world_from_body
    _check(isinstance(rotation, np.ndarray) and rotation.shape == (3, 3)
           and rotation.dtype.kind == "f" and np.isfinite(rotation).all()
           and np.max(np.abs(rotation)) <= 1.00001, "invalid body rotation")
    # A unit gravity row alone admits collapsed axes, shear and reflections.
    r = rotation.astype(np.float64, copy=False)
    _check(np.max(np.abs(r.T @ r - np.eye(3))) < 1e-5
           and abs(np.linalg.det(r) - 1.) < 1e-5, "invalid body rotation")
    state = dict(base_lin_vel_b=rotation.T @ body.linear_world, base_ang_vel_b=body.angular_body.copy(),
                 projected_gravity_b=-rotation[2].copy(), base_pos_z=np.array([body.height_m]),
                 height_scan=body.terrain_m.copy(), joint_pos=np.asarray(feedback.q)[_ORDER],
                 joint_vel=np.asarray(feedback.dq)[_ORDER])
    _check(all(isinstance(state[k], np.ndarray) and state[k].shape == (n,) and
               state[k].dtype.kind == "f" and np.isfinite(state[k]).all()
               for k, n in _LENGTHS.items()), "invalid policy observation")
    _check(abs(np.linalg.norm(state["projected_gravity_b"]) - 1.) < 1e-5, "invalid gravity")
    return state


class ObservationSource:
    """A failed read invalidates the observation until an explicit reset."""

    joints = JOINTS

    def __init__(self, port: SensorPort, *, start_us: int):
        _check(type(start_us) is int and start_us >= 0 and start_us % 1000 == 0, "invalid clock origin")
        self._port, self._start_us = port, start_us
        self._last_seq = 1
        # One source per device session. Resetting policy or LiDAR state in
        # this session must not erase the preceding joint measurement.
        self._previous_feedback = None
        self.reset()

    def invalidate(self):
        self._ready = False
        self.observed_ms, self.stamps = None, {}

    def reset(self):
        self.invalidate()
        self._port.reset()
        self._first_seq = None
        self._ready = True

    def check_feedback(self, feedback: DeviceFeedback, seq: int):
        """Share the device-clock checks between standing and walking."""
        now = self._start_us + (seq - 1) * ROUND_US
        _check(isinstance(feedback, DeviceFeedback)
               and all(type(n) is int for n in (feedback.applied, feedback.sample_ms, feedback.status_ms))
               and feedback.applied == seq - 1
               and feedback.sample_ms == (now - ROUND_US) // 1000
               and feedback.sample_ms <= feedback.status_ms < now // 1000
               and all(isinstance(values, tuple) and len(values) == 12
                       and np.asarray(values).dtype.kind == "f" and np.isfinite(values).all()
                       for values in (feedback.q, feedback.dq, feedback.tau)), "stale joint observation")
        # The upstream SIM model admits tracking error outside the command
        # envelope. Apply its limits before a sensor read or a posture update.
        _check(all(lo <= v <= hi for v, (lo, hi) in zip(feedback.q, _MODEL))
               and all(abs(v) <= _SPEED / 1000 for v in feedback.dq)
               and all(abs(v) <= _EFFORT / 1000 for v in feedback.tau),
               "implausible joint measurement")
        prior = self._previous_feedback
        if prior is not None:
            elapsed_ms = feedback.sample_ms - prior.sample_ms
            _check(feedback.session == prior.session and elapsed_ms > 0, "stale joint observation")
            # IF-12 carries the group acquisition tick, not host arrival time.
            # The SIM uses a fixed per-axis offset within each host round.
            travel = (_TRAVEL_MRAD_S * elapsed_ms * 1000 + _DELTA_ERROR_NRAD) / 1e9
            _check(all(abs(q - old) <= travel for q, old in zip(feedback.q, prior.q)),
                   "implausible joint displacement")
        self._previous_feedback = feedback
        return now

    def observe(self, feedback: DeviceFeedback, seq: int):
        _check(self._ready, "observation source requires reset")
        previous_scan = self.stamps.get("scan_ms")
        self.invalidate()
        try:
            _check(type(seq) is int and self._last_seq < seq <= 0xffffffff and
                   (self._first_seq is None or seq == self._last_seq + 1), "observation sequence")
            now = self.check_feedback(feedback, seq)
            body_ms = now // 1000
            body = self._port.read(now)
            _check(isinstance(body, SensorSample) and type(body.stamp_us) is int
                   and body.stamp_us == now, "stale body clock")
            if self._first_seq is None:
                self._first_seq = seq
            elapsed = (seq - self._first_seq) * ROUND_US
            due = elapsed // SCAN_US != (elapsed - ROUND_US) // SCAN_US
            _check(type(body.scans) is int and body.scans == int(due), "missing or unexpected LiDAR scan")
            scan_ms = body_ms if due else previous_scan
            _check(scan_ms is not None and 0 <= body_ms - scan_ms < SCAN_US // 1000, "stale LiDAR")
            state = _state(body, feedback)
        except (AttributeError, IndexError, KeyError, OverflowError, TypeError) as exc:
            raise ValueError("malformed observation") from exc
        self.stamps = dict(joint_ms=feedback.sample_ms, body_ms=body_ms, scan_ms=scan_ms)
        self.observed_ms = min(self.stamps.values())
        self._last_seq, self._ready = seq, True
        return state

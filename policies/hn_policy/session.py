# SPDX-License-Identifier: Apache-2.0
"""M21 single-writer SIM policy boundary. No ROS publishers or motor access.

An adapter consumes observation data and proposes joint positions. Only the
caller has the original Motion, and only the existing guard can approve it.
"""
from dataclasses import dataclass
import math
import time

import numpy as np

from .limits import SLOTS, mrad, outside, profile


_PROFILE = profile()
_J = _PROFILE["joints"]
_BOUNDS = np.array([_J[key]["command_rad"] for key in SLOTS], dtype=np.float32)
_RAW_BOUNDS = np.array([_J[key]["command_rad"] for key in SLOTS])
_WIRE = tuple(dict(joint=k, command_mrad=list(map(mrad, _J[k]["command_rad"]))) for k in SLOTS)
_CONTROL = _PROFILE["reference_control"]
KP, KD = _CONTROL["kp_Nm_per_rad"], _CONTROL["kd_Nm_s_per_rad"]
NOMINAL = tuple(_J[key]["nominal_rad"] for key in SLOTS)
HEALTH_MS = 120
MAX_GRANT_MS = 80


def clock_ms():
    return time.monotonic_ns() // 1_000_000


class Refused(ValueError):
    """A failed inference or invalid grant retires the current generation."""


class WatchdogExpired(Refused):
    """The prior accepted target or its observation has reached its deadline."""


class InvalidTarget(Refused):
    """An actor returned a vector that failed the joint output contract."""


@dataclass(frozen=True)
class Permit:
    run_id: int
    generation: int
    seq: int
    issued_ms: int
    expires_ms: int
    mode: int
    command: tuple  # vx, vy, yaw rate, in the body frame


@dataclass(frozen=True)
class Proposal:
    permit: Permit
    sampled_ms: int
    position: tuple  # rad, named by SLOTS, never clamped


def _uint(value, bits=32):
    return type(value) is int and 0 < value < 1 << bits


def _layout(actor):
    names = tuple(actor.joints)
    if len(names) != len(SLOTS) or set(names) != set(SLOTS):
        raise Refused("AXES")
    if actor.hardware_revision != "v1" or actor.kp != KP or actor.kd != KD:
        raise Refused("INCOMPATIBLE")
    return names


def checked_positions(raw, order):
    q = np.asarray(raw)
    if q.shape != (len(SLOTS),) or q.dtype not in (np.float32, np.float64):
        raise InvalidTarget("AXES")
    if not np.isfinite(q).all():
        raise InvalidTarget("NONFINITE")
    # JointTargets carries float32. Never let a conversion rescue an unsafe
    # wider input, or allow quantisation onto an unsafe IF-12 grid point.
    q = q[order]
    bounds = _BOUNDS if q.dtype == np.float32 else _RAW_BOUNDS
    if np.any(q < bounds[:, 0]) or np.any(q > bounds[:, 1]):
        raise InvalidTarget("TARGET_LIMIT")
    published = q.astype(np.float32, copy=False)
    values = tuple(float(x) for x in published)
    wire = {k: int(math.copysign(math.floor(abs(v) * 1000 + .5), v)) for k, v in zip(SLOTS, values)}
    if outside(_WIRE, wire):
        raise InvalidTarget("TARGET_LIMIT")
    coupling = _PROFILE["coupled_front_thigh"]
    for i, sign in ((0, 1), (3, -1)):
        for proposal in ((q,) if q is published else (q, published)):
            hip, thigh = max(0., sign * float(proposal[i])), float(proposal[i+1])
            # As in hn_device::valid_targets, exact mrad grid values are
            # covered by the integer coupling check above.
            if all(float(proposal.dtype.type(round(x * 1000) / 1000)) == x for x in (hip, thigh)):
                continue
            if thigh + coupling["slope"] * hip > coupling["command_intercept_rad"]:
                raise InvalidTarget("TARGET_LIMIT")
    return values


class Session:
    """One policy per generation. Scheduling and stop evidence come from SIM."""

    def __init__(self, run_id, clock=clock_ms):
        if not _uint(run_id):
            raise Refused("RUN_ID")
        self.run_id, self.clock = run_id, clock
        self.generation = self.seq = self._issued = self._last_time = 0
        self._closed = self._observed = self._installed = 0
        self._actor = None
        self._deadline = self._mode = None
        self._last_position = self._hold = None

    @property
    def bound(self):
        return self._actor is not None

    def _now(self):
        now = self.clock()
        if not _uint(now, 64) or now < self._last_time:
            self._actor = None
            self._deadline = self._mode = None
            self._closed = self._last_time
            raise Refused("CLOCK")
        self._last_time = now
        return now

    def revoke(self):
        self._actor = None
        self._deadline = self._mode = None
        self._last_position = self._hold = None
        self._closed = self._now()

    def install(self, actor, generation, *, stopped, assessed_ms):
        now = self._now()
        if self.bound or not _uint(generation) or generation <= self.generation:
            raise Refused("GENERATION")
        if (stopped is not True or not _uint(assessed_ms, 64) or assessed_ms <= self._closed
                or not 0 <= now - assessed_ms < HEALTH_MS):
            raise Refused("STOP_UNCONFIRMED")
        try:
            names = _layout(actor)
            actor.reset()
            if _layout(actor) != names:
                raise Refused("AXES")
        except Refused:
            raise
        except Exception as exc:
            raise Refused("RESET") from exc
        now = self._now()
        if now - assessed_ms >= HEALTH_MS:
            raise Refused("STOP_UNCONFIRMED")
        self._names = names
        self._order = [names.index(key) for key in SLOTS]
        self._installed = now
        self.generation, self._actor = generation, actor
        self._last_position = self._hold = None

    def tick(self):
        now = self._now()
        if self._deadline is not None and now >= self._deadline:
            self.revoke()
            raise WatchdogExpired("EXPIRED")
        return now

    def request_hold(self):
        """SIM normal stop only. A request grants no authority and never extends a deadline."""
        now = self.tick()
        if not self.bound or self._last_position is None:
            self.revoke()
            raise Refused("NO_ACTIVE_TARGET")
        if self._hold is None:
            self._hold = (now, np.asarray(self._last_position), np.zeros(len(SLOTS)))

    def _hold_position(self, grant, state, previous_observation):
        # Only the supervisor can issue fresh zero-velocity grants. Hold is
        # latched for this generation, even if a live input source returns.
        start, anchor, filtered = self._hold
        if grant.issued_ms < start or any(grant.command):
            raise Refused("HOLD_LATCHED")
        dq = np.asarray(state.get("dq"))
        if (self._observed <= previous_observation or dq.shape != (len(SLOTS),)
                or dq.dtype.kind != "f" or not np.isfinite(dq).all()):
            raise Refused("HOLD_OBSERVATION")
        # The bridge supplies measured joint rates in IF-12 order. Blend the
        # last approved proposal to neutral over ten 50 Hz intervals.
        filtered[:] = .5 * filtered + .5 * dq
        rate = np.where(np.abs(filtered) > .055, filtered, 0.)
        phase = min(1., (grant.issued_ms - start + 20) / 200.)
        blend = .5 * (1. + math.cos(math.pi * phase))
        q = NOMINAL + blend * (anchor - NOMINAL) - .04 * np.clip(rate, -1., 1.)
        return checked_positions(q, list(range(len(SLOTS))))

    def infer(self, grant, *, observed_ms, state):
        """Consume once. Recheck both the previous watchdog and this grant on return."""
        if not self.bound:
            raise Refused("UNBOUND")
        try:
            now = self.tick()
            if (not isinstance(grant, Permit) or not _uint(grant.run_id) or grant.run_id != self.run_id
                    or not _uint(grant.generation) or grant.generation != self.generation
                    or not _uint(grant.seq) or grant.seq <= self.seq):
                raise Refused("REPLAY")
            if (not _uint(grant.issued_ms, 64) or not _uint(grant.expires_ms, 64)
                    or not max(self._installed, self._issued) <= grant.issued_ms <= now < grant.expires_ms
                    or grant.expires_ms - grant.issued_ms > MAX_GRANT_MS):
                raise Refused("EXPIRED")
            if (type(grant.mode) is not int or grant.mode not in (1, 2)
                    or self._mode not in (None, grant.mode) or type(grant.command) is not tuple
                    or len(grant.command) != 3
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in grant.command)
                    or math.hypot(*grant.command[:2]) > 1 or abs(grant.command[2]) > 1.5):
                raise Refused("MOTION")
            if (not _uint(observed_ms, 64) or observed_ms <= self._installed or observed_ms < self._observed
                    or not 0 <= now - observed_ms < HEALTH_MS):
                raise Refused("OBSERVATION")
            if "command" in state or "last_action" in state:
                raise Refused("OBSERVATION")
            previous_observation = self._observed
            self.seq, self._issued, self._mode = grant.seq, grant.issued_ms, grant.mode
            self._observed = observed_ms
            actor = self._actor
            hold = self._hold
            if hold is None:
                raw = actor.act(dict(state, command=np.asarray(grant.command, dtype=np.float32)))
            if (actor is not self._actor or grant.generation != self.generation
                    or self.seq != grant.seq or self._hold is not hold):
                raise Refused("REVOKED")
            if _layout(actor) != self._names:
                raise Refused("AXES")
            position = (checked_positions(raw, self._order) if hold is None else
                        self._hold_position(grant, state, previous_observation))
            end = self.tick()
            if end >= grant.expires_ms:
                raise Refused("EXPIRED")
            if end - observed_ms >= HEALTH_MS:
                raise Refused("OBSERVATION")
            # Reading the observation or clock can itself revoke a live grant.
            if (actor is not self._actor or grant.generation != self.generation
                    or self.seq != grant.seq or self._hold is not hold):
                raise Refused("REVOKED")
            self._deadline = min(grant.expires_ms, observed_ms + HEALTH_MS)
            self._last_position = position
            return Proposal(grant, end, position)
        except Refused:
            self.revoke()
            raise
        except Exception as exc:
            self.revoke()
            raise Refused("INFERENCE") from exc

# SPDX-License-Identifier: Apache-2.0
"""One local walking policy. All times here are on the guard's monotonic host clock."""
import math

import numpy as np

from .session import HEALTH_MS, MAX_GRANT_MS, Permit, Refused, Session, _uint


def check(ok, why):
    if not ok:
        raise Refused(why)


def _vector(values):
    return (len(values) == 3 and all(type(v) in (float, int) and abs(v) <= 1. for v in values))


def matched_permit(sample, lease, command, scale):
    """Bind the float64 Twist before the receiver's float32 conversion and speed limit."""
    check(type(sample) is dict and type(lease) in (tuple, list) and len(lease) == 3, "TWIST")
    now, issued, expires = lease
    velocity, twist, received = sample.get("velocity"), sample.get("twist"), sample.get("received_ms")
    check(sample.get("retired") is False and type(velocity) is list and type(twist) is list
          and _vector(velocity) and _vector(twist) and math.hypot(*velocity[:2]) <= 1. and velocity == twist
          and all(_uint(t, 64) for t in (issued, expires, sample.get("issued_ms"), sample.get("expires_ms")))
          and (issued, expires) == (sample["issued_ms"], sample["expires_ms"])
          and type(now) in (int, float) and type(received) in (int, float)
          and issued <= received <= now < expires <= issued + MAX_GRANT_MS, "TWIST")
    check(all(_uint(sample.get(k)) for k in ("run_id", "generation", "seq", "mode"))
          and sample["mode"] in (1, 2), "OWNER")
    check(type(scale) in (int, float) and scale in (.7, 1.) and
          type(command) is tuple and _vector(command) and any(command) and
          tuple(float(np.float32(v))*scale for v in velocity) == command, "COMMAND")
    return Permit(sample["run_id"], sample["generation"], sample["seq"], issued, expires,
                  sample["mode"], command)


def compatible_window(sample, seq, velocity):
    """A navigation update may steer within one step. Never cross an axis or sign change."""
    original = sample["velocity"]
    check(type(velocity) in (tuple, list) and _vector(velocity), "REVOKED")
    if tuple(original) == tuple(velocity):
        return 40
    # The active Nav2 owner continuously adjusts speed and yaw. A modified
    # command permits only the current 20 ms frame (+2 ms IF-12 +1 ms margin).
    # TELEOP is a fixed single key. Turns in place must keep the same sign.
    x, y, z = original
    a, b, c = velocity
    check(seq > sample["seq"] and sample["mode"] == 1 and not y and not b and
          (x*a > 0 or (not x and not a and z*c > 0)), "REVOKED")
    return 23


class PatrolPolicy:
    """Bind at measured rest, then consume fresh guard decisions exactly once.

    A closed generation cannot be reactivated. The caller serializes commit
    with receiver revocation and supplies original (never restamped) samples.
    """

    def __init__(self, run_id):
        self.now_ns = 0
        self.session = Session(run_id, clock=lambda: self.now_ns // 1_000_000)
        self.ready_ns = self.floor = self.observation_deadline = 0
        self._receiver_seq = self._receiver_expires = 0
        self.mode = self.pending = None

    def advance(self, ns):
        if not _uint(ns, 64) or ns < max(self.now_ns, 1_000_000):
            self.revoke()
            raise Refused("CLOCK")
        self.now_ns = ns
        try:
            return self.session.tick()
        except Refused:
            self.pending = None
            raise

    def revoke(self):
        self.pending = None
        if self.now_ns:
            self.session.revoke()

    def install(self, actor, generation, mode, seq, *, stopped, assessed_ms, finished):
        check(type(mode) is int and mode in (1, 2), "MOTION")
        check(_uint(seq) and seq > max(self.floor, self._receiver_seq), "REPLAY")
        check(callable(finished), "CLOCK")
        self.session.install(actor, generation, stopped=stopped, assessed_ms=assessed_ms)
        try:
            check(self.advance(finished()) - assessed_ms < HEALTH_MS, "STOP_UNCONFIRMED")
            self.ready_ns, self.floor, self.mode = self.now_ns, seq, mode
        except Exception:
            self.revoke()
            raise

    def propose(self, permit, state, observed_ms):
        try:
            check(self.pending is None and isinstance(permit, Permit) and self.mode == permit.mode
                  and type(permit.command) is tuple and _vector(permit.command) and any(permit.command), "MOTION")
            check(_uint(permit.seq) and permit.seq > self.floor and permit.seq >= self._receiver_seq, "REPLAY")
            check(permit.seq != self._receiver_seq or permit.expires_ms == self._receiver_expires, "DEADLINE")
            check(_uint(permit.issued_ms, 64) and permit.issued_ms * 1_000_000 > self.ready_ns, "PREVIOUS_GRANT")
            check(isinstance(state, dict) and _uint(observed_ms, 64)
                  and observed_ms * 1_000_000 > self.ready_ns, "OBSERVATION")
            self.pending = self.session.infer(permit, observed_ms=observed_ms, state=state)
            self.observation_deadline = observed_ms + HEALTH_MS
            self.floor = permit.seq
            return self.pending
        except Exception:
            self.revoke()
            raise

    def consume(self, proposal, ns, seq, expires_ms, limit_ms):
        """One-shot final veto, including the budget actually left after inference."""
        try:
            check(self.pending is not None and proposal is self.pending and self.session.bound, "REVOKED")
            p = proposal.permit
            check((p.run_id, p.generation, p.mode, p.seq) ==
                  (self.session.run_id, self.session.generation, self.mode, self.session.seq), "REVOKED")
            check(_uint(seq) and p.seq <= seq, "REPLAY")
            check(_uint(expires_ms, 64) and _uint(limit_ms, 64)
                  and (seq != p.seq or expires_ms == p.expires_ms), "DEADLINE")
            self.advance(ns)
            limit = min(limit_ms, expires_ms, p.expires_ms, self.observation_deadline)
            ttl = min(40, limit - ((ns + 999_999) // 1_000_000))
            check(23 <= ttl, "SHORT_LEASE")
            # A newer receiver decision can still be proposed once on the
            # next tick. Never accept an intervening sequence or restamp it.
            self._receiver_seq, self._receiver_expires = seq, expires_ms
            self.pending = None
            return ttl
        except Exception:
            self.revoke()
            raise

# SPDX-License-Identifier: Apache-2.0
"""Optional SIM-only independent joint catch. No actuator, base or terrain changes."""
from dataclasses import dataclass

import numpy as np

from robot_world import STEP, require
from stop_scenario import StopWorld


@dataclass(frozen=True)
class Catch:
    """Hypothetical unpowered hardware, not part of the HYPER v1 BOM."""
    delay_us: int = 10000
    stiffness: float = 60.     # N m/rad
    damping: float = 1.5      # N m s/rad
    gap: float = .01          # rad of play on each side
    cap: float = 12.          # N m, spring and damper together
    axes: int = 0xfff

    def __post_init__(self):
        require(type(self.delay_us) is int and self.delay_us >= 0 and
                type(self.axes) is int and 0 <= self.axes <= 0xfff and
                all(type(x) in (int, float) and 0 <= x < np.inf for x in
                    (self.stiffness, self.damping, self.gap, self.cap)) and
                self.stiffness > 0 and self.cap > 0, "invalid catch parameters")

    def engage_at(self, detected):
        # Never round the delay down or change the integration grid.
        require(type(detected) is int and detected >= 0, "invalid detection time")
        return ((detected + self.delay_us + STEP-1)//STEP)*STEP

    def torque(self, delta, velocity):
        delta, velocity = np.asarray(delta), np.asarray(velocity)
        require(all(x.shape == (12,) and x.dtype.kind in "iuf" and np.isfinite(x).all()
                    for x in (delta, velocity)), "invalid catch input")
        delta, velocity = delta.astype(float, copy=False), velocity.astype(float, copy=False)
        deflection = np.sign(delta)*np.maximum(np.abs(delta)-self.gap, 0.)
        elastic = np.clip(-self.stiffness*deflection, -self.cap, self.cap)
        total = np.clip(elastic-self.damping*velocity, -self.cap, self.cap)
        return np.where(self.axes & (1 << np.arange(12)), total, 0.)


class CatchWorld(StopWorld):
    """A one-shot loss of release. Spring rests at the actual engagement angle."""
    def __init__(self, *args, catch, **kwargs):
        super().__init__(*args, **kwargs)
        self.catch = catch
        self.engage_us = self.anchor = None
        self.reactions = []

    def trip(self, detected):
        require(self.engage_us is None and detected >= self.now, "invalid catch trigger")
        self.engage_us = self.catch.engage_at(detected)

    def advance(self, end):
        if self.engage_us is None or end <= self.engage_us:
            return super().advance(end)
        if self.anchor is None:
            super().advance(self.engage_us)
            self.anchor = self.data.qpos[self.q].copy()
        require(self.now <= end, "catch clock reversed")
        while self.now < end:
            d = self.data
            require(not d.qfrc_applied.any() and not d.xfrc_applied.any(), "unexpected external load")
            reaction = self.catch.torque(d.qpos[self.q]-self.anchor, d.qvel[self.v])
            # Only generalized joint forces. Motor ctrl remains GO-only, even
            # after the rail disappears. No pose, foot or base constraints.
            d.qfrc_applied[self.v] = reaction
            until = min(end, (self.now//STEP + 1)*STEP, min(self.expires.values(), default=end))
            try:
                super().advance(until)
                self.reactions.append((until, reaction))
            finally:
                d.qfrc_applied[self.v] = 0.

    def trace(self):
        return dict(super().trace(), catch_us=np.asarray([t for t, _ in self.reactions], dtype=np.int64),
                    catch_nm=np.asarray([x for _, x in self.reactions]).reshape(-1, 12))


def audit_catch(trace, detected, catch):
    """Recompute from the pre-step angle, independently of the simulation object."""
    start = catch.engage_at(detected)
    stamps = trace["us"]
    require(stamps.ndim == 1 and len(stamps) and stamps.dtype.kind in "iu" and
            (stamps[1:] > stamps[:-1]).all() and trace["catch_us"].dtype.kind in "iu",
            "invalid catch clock")
    for name in ("q", "dq"):
        x = trace[name]
        require(x.shape == (len(stamps), 12) and x.dtype.kind in "iuf" and np.isfinite(x).all(),
                "incomplete joint sample")
    i = int(np.searchsorted(stamps, start))
    t, tau = trace["catch_us"], trace["catch_nm"]
    require(i < len(trace["us"]) and trace["us"][i] == start and len(t) and
            np.array_equal(t, stamps[i+1:]) and tau.shape == (len(t), 12) and
            int(t[-1]) % STEP == 0 and len(t[t % STEP == 0]) == (int(t[-1])-start)//STEP,
            "catch activation or sample gap")
    require(tau.dtype.kind in "iuf", "invalid catch torque")
    q = trace["q"][i:].astype(float, copy=False)
    dq = trace["dq"][i:-1].astype(float, copy=False)
    # Potential of a saturated elastic element with free play. Clip the
    # elastic part before summing damping, so damping cannot add power.
    y = np.maximum(np.abs(q-q[0])-catch.gap, 0.)
    r = np.minimum(y, catch.cap/catch.stiffness)
    enabled = np.array([bool(catch.axes & (1 << j)) for j in range(12)])
    energy = (.5*catch.stiffness*r*r + catch.cap*(y-r))*enabled
    elastic = np.sign(q[0]-q[:-1])*catch.stiffness*r[:-1]*enabled
    expected = np.maximum(-catch.cap, np.minimum(catch.cap, elastic - catch.damping*dq*enabled))
    require(np.isfinite(tau).all() and np.allclose(expected, tau, rtol=0, atol=1e-10)
            and np.max((tau-elastic)*dq) < 1e-9, "inconsistent joint reaction")
    work = np.cumsum((tau*np.diff(q, axis=0)).sum(axis=1))
    balance = work + energy[1:].sum(axis=1)
    require(float(balance.max()) <= 1e-8, "catch supplied net mechanical energy")
    return dict(engaged_us=start, delay_us=start-detected, peak_nm=float(np.max(np.abs(tau))),
                saturated_steps=int(np.count_nonzero(np.any(np.abs(tau) >= catch.cap, axis=1))),
                max_stored_j=float(energy.sum(axis=1).max()), net_work_j=float(work[-1]),
                max_balance_j=float(balance.max()))

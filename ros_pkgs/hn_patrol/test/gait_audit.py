# SPDX-License-Identifier: Apache-2.0
"""Observe SIM gait proposals and post-integration joints without changing either."""
from collections import Counter
import hashlib
import json
import math
from numbers import Real
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
try:
    from check_hyper_joint_limits import project, violations  # Same named constraints as M5.
finally:
    sys.path.pop(0)

PROFILE = ROOT / "policies/hyper/joint_limits_v0.1.json"
POLICY_HZ, PHYSICS_HZ = 50, 800
STRIDE = PHYSICS_HZ // POLICY_HZ
STILL_SPEED, DWELL_S = .02, .5


def milliradians(pose):
    """Round to the nearest mrad, ties away from zero as in std::round."""
    return {n: math.copysign(math.floor(abs(q) * 1000 + .5) / 1000, q)
            for n, q in pose.items()}


class _Hits:
    def __init__(self):
        self.steps = 0
        self.first = None
        self.counts = Counter()

    def record(self, bad, step, time_s, field, values):
        if not bad:
            return
        self.steps += 1
        self.counts.update(bad)
        if self.first is None:
            self.first = dict(step=step, time_s=time_s, constraints=list(bad), **{field: values})

    def summary(self):
        return dict(outside_steps=self.steps, first_outside=self.first, by_constraint=dict(self.counts))


class GaitAudit:
    """One proposal then 16 integrated observations, all in the supplied joint order.

    Times are inferred from callback order. Only the simulator can establish
    that these are fresh physics samples. Quiet joints alone do not prove a body stop.
    """

    def __init__(self, names):
        data = PROFILE.read_bytes()
        self.profile = json.loads(data)
        self.digest = hashlib.sha256(data).hexdigest()
        self.names = tuple(names) if names is not None else ()
        if (len(self.names) != 12 or not all(isinstance(n, str) for n in self.names)
                or set(self.names) != set(self.profile["joints"])):
            raise ValueError("expected all 12 HYPER joint names exactly once")
        self.raw, self.rounded = _Hits(), _Hits()
        self.observed = {key: _Hits() for key in ("soft", "command", "upstream_model", "velocity")}
        self.samples = self.substeps = self.rejected = 0
        self.quiet = self.longest = 0
        self.first_still_s = self.last_speed = self.peak_speed = None
        self._valid = True

    def _pose(self, values, field):
        try:
            pose = {}
            for name, value in zip(self.names, values, strict=True):
                if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                    raise ValueError
                pose[name] = float(value)
            return pose
        except (TypeError, ValueError, OverflowError) as exc:
            self._valid = False
            self.quiet = 0
            raise ValueError(f"{field} requires 12 finite joint values") from exc

    def target(self, raw):
        """Return the union of raw and IF-12 milliradian violations for this tick."""
        pose = self._pose(raw, "target")
        wire = milliradians(pose)
        before = violations(self.profile, pose, "command")
        after = violations(self.profile, wire, "command")
        if self.substeps != self.samples * STRIDE:
            self._valid = False
            self.quiet = 0
        for hits, bad, values in ((self.raw, before, pose), (self.rounded, after, wire)):
            hits.record(bad, self.samples, self.samples / POLICY_HZ, "target_rad", values)
        self.samples += 1
        self.rejected += bool(before or after)
        return list(dict.fromkeys(before + after))

    def applied(self, target, *, comparison=False):
        """Check the final stand/blend/walk input independently of the raw proposal."""
        pose = self._pose(target, "applied")
        if comparison:
            pose = milliradians(project(self.profile, pose))
            # The rounded hip can lower the coupled upper thigh limit. Round
            # that new upper bound down, never to the next higher milliradian.
            for name, x in project(self.profile, pose).items():
                if x < pose[name]:
                    pose[name] = math.floor(x * 1000) / 1000
        if any(violations(self.profile, candidate, "command") for candidate in (pose, milliradians(pose))):
            raise ValueError("unsafe applied SIM target")
        return [pose[n] for n in self.names]

    @property
    def joints_still(self):
        # M6 uses elapsed time between observations, i.e. 401 quiet readings at 800 Hz.
        return self.quiet > DWELL_S * PHYSICS_HZ

    def feedback(self, q, dq):
        pose, rates = self._pose(q, "q"), self._pose(dq, "dq")
        specs = self.profile["joints"]
        speed_limit = self.profile["actuator"]["simulation_velocity_limit_rad_s"]
        t = (self.substeps + 1) / PHYSICS_HZ
        for key in ("soft", "command"):
            bad = violations(self.profile, pose, key)
            self.observed[key].record(bad, self.substeps, t, "q_rad", pose)
        model = [n for n, v in pose.items() if not
                 specs[n]["upstream_model_rad"][0] <= v <= specs[n]["upstream_model_rad"][1]]
        fast = [n for n, v in rates.items() if abs(v) > speed_limit]
        self.observed["upstream_model"].record(model, self.substeps, t, "q_rad", pose)
        self.observed["velocity"].record(fast, self.substeps, t, "dq_rad_s", rates)
        self.substeps += 1
        self.last_speed = max(map(abs, rates.values()))
        self.peak_speed = max(self.peak_speed or 0., self.last_speed)
        self.quiet = self.quiet + 1 if self.last_speed <= STILL_SPEED else 0
        self.longest = max(self.longest, self.quiet)
        if self.joints_still and self.first_still_s is None:
            self.first_still_s = t

    def summary(self):
        feedback = {key: hits.summary() for key, hits in self.observed.items()}
        feedback.update(samples=self.substeps, hz=PHYSICS_HZ, joints_still=self.joints_still,
                        still_speed_rad_s=STILL_SPEED, dwell_s=DWELL_S, first_still_s=self.first_still_s,
                        quiet_s=max(0, self.quiet - 1) / PHYSICS_HZ,
                        longest_quiet_s=max(0, self.longest - 1) / PHYSICS_HZ,
                        last_max_abs_dq_rad_s=self.last_speed, peak_abs_dq_rad_s=self.peak_speed)
        return dict(profile=self.profile["profile_id"], sha256=self.digest, samples=self.samples,
                    hz=POLICY_HZ, enforced=False, hardware_approved=False,
                    complete=self._valid and self.samples > 0 and self.substeps == STRIDE * self.samples,
                    raw_outside_steps=self.raw.steps, first_outside=self.raw.first,
                    by_constraint=dict(self.raw.counts), outside_after_mrad_rounding=self.rounded.steps,
                    first_rounded_outside=self.rounded.first, rounded_by_constraint=dict(self.rounded.counts),
                    outside_either_steps=self.rejected, feedback=feedback)

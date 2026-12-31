# SPDX-License-Identifier: Apache-2.0
"""Rebuild M15 arrival timing from mission phases during the 800 Hz replay."""
import numpy as np

from stand_transition import profile


class ArrivalReplay:
    def __init__(self, result, trace):
        config = result["settle"]
        self.wait = config["wait_ticks"]
        if config != profile(self.wait) or "timing" not in result or "robustness" not in result:
            raise ValueError("expected a timed SIM arrival profile")
        n = result["step_count"]
        self.blend = trace["stand_blend"]
        mask = trace["settle_verify"]
        if (self.blend.shape != (n,) or self.blend.dtype.kind != "f" or not np.isfinite(self.blend).all()
                or mask.shape != (n,) or mask.dtype.kind != "b"):
            raise ValueError("invalid arrival trace")
        self.goals = [None] * n
        phases = result["phases"]
        for i, phase in enumerate(phases):
            if phase["phase"] != "VERIFY":
                continue
            # Phases are recorded AFTER integration. The controller first
            # observes a transition on the following tick.
            start = phase["step"] + 1
            end = phases[i+1]["step"] + 1 if i+1 < len(phases) else n
            if phase["goal"] not in ("W1", "W2", "HOME") or not 0 < start <= end <= n:
                raise ValueError("invalid arrival interval")
            self.goals[start:end] = [phase["goal"]] * (end-start)
        if not np.array_equal(mask, [g is not None for g in self.goals]):
            raise ValueError("arrival phase differs from recorded controller inputs")
        self.windows = []

    def enter(self, k, gait):
        if self.goals[k] is None:
            return False
        if self.goals[k-1] is None:
            self.base = {key: hits.steps for key, hits in gait.audit.observed.items()}
            self.contacts = gait.self_contacts
            self.before = gait.audit.substeps
            self.windows.append(dict(goal=self.goals[k], start=k, max_tracking_error_rad=0.))
        return True

    def observe(self, k, gait, measured):
        if self.blend[k] != gait.stand_blend:
            raise ValueError(f"stand blend mismatch at {k}")
        if self.goals[k] is None:
            return
        row = self.windows[-1]
        error = np.abs(measured["joint_pos"] - gait.target)
        j = int(error.argmax())
        if error[j] > row["max_tracking_error_rad"]:
            row.update(max_tracking_error_rad=float(error[j]), joint=gait.io.joints[j], peak_tick=k)
        if k+1 == len(self.goals) or self.goals[k+1] is None:
            row.update(end=k, substeps=gait.audit.substeps-self.before,
                       self_contact_steps=gait.self_contacts-self.contacts,
                       outside_substeps={key: hits.steps-self.base[key]
                                         for key, hits in gait.audit.observed.items()})

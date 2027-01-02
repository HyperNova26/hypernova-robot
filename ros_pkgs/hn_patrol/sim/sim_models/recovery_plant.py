# SPDX-License-Identifier: Apache-2.0
"""Withdraw only the campus position input. Keep the normal 12-axis SIM and scans."""
from dataclasses import replace

from sim_models.patrol_plant import PatrolRig


class RecoveryRig(PatrolRig):
    first_motion = None

    def observations(self, t):
        scan, position = super().observations(t)
        if self.scenario in ("recover", "mismatch") and any(self.drive.command) and self.first_motion is None:
            self.first_motion = round(t*50)
        self.withdrawn = False
        if self.first_motion is not None and position is not None:
            age = round(t*50)-self.first_motion
            if 40 <= age < 55:  # Three consecutive 10 Hz samples, with 3 m scans still flowing.
                self.withdrawn = True
                position = None
            elif age >= 55 and self.scenario == "mismatch":
                # Plausible, fresh, but inconsistent with the independent survey.
                x, y, yaw = position.pose
                position = replace(position, pose=(x, y, yaw+.12))
        return scan, position

    def record(self, world, intent, before):
        d = world.driver
        position = self.estimator.position
        self.decision.update(position_withdrawn=self.withdrawn, landmarks=self.landmarks,
                             position_input=vars(position) if position else None)
        if d:
            p = d.patrol
            self.decision.update(lost=bool(p.state.get("lost")), position_samples=p.position.samples,
                                 position_confirmed=bool(p.state.get("confirmed_position")),
                                 m1_eligible=d.assessment.eligible, m1_reason=d.assessment.reason,
                                 recovery_reason=p.position.reason)
        super().record(world, intent, before)

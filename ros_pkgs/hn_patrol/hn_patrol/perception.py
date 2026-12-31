# SPDX-License-Identifier: Apache-2.0
"""Single-clock SIM perception. Only measured motion, scans and a map enter this path."""
from .localization import ANGLES, MOUNT_X, ScanLocalizer
from .obstacle import CorridorGuard


class Perception:
    def __init__(self, campus, prior, *, bidirectional=False):
        self.localizer = ScanLocalizer(campus, prior)
        self.guard = CorridorGuard(ANGLES, mount_x=MOUNT_X, bidirectional=bidirectional)
        self.last_scan = None

    def measure(self, t, twist, scan):
        self.localizer.predict(t, twist)
        if scan is not None and self.guard.observe(t, scan):
            self.localizer.correct(t, scan)
            self.last_scan = t
        return self.localizer.pose.tolist()

    def status(self, now):
        gate = self.guard.status(now)
        if self.localizer.mode == "LOST":
            gate.update(reason="LOCALIZATION_LOST", ready=False, speed_scale=0., latched=True)
        elif not self.localizer.fix and not gate["reason"]:
            gate.update(reason="LOCALIZATION_ACQUIRING", ready=False, speed_scale=0.)
        age = None if self.last_scan is None else round(1000 * (now-self.last_scan))
        return dict(gate, mode=self.localizer.mode, matches=self.localizer.matches, scan_age_ms=age)

    def resume(self, now, *, stopped):
        return self.status(now)["ready"] and self.guard.resume(now, stopped=stopped)

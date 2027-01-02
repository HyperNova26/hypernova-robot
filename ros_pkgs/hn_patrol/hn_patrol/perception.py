# SPDX-License-Identifier: Apache-2.0
"""Single-clock SIM perception. Only measured motion, scans and a map enter this path."""
from .localization import ANGLES, MOUNT_X, PositionTracker, ScanLocalizer
from .obstacle import CorridorGuard


class Perception:
    def __init__(self, campus, prior, *, bidirectional=False, independent_position=False):
        self.localizer = (PositionTracker if independent_position else ScanLocalizer)(campus, prior)
        self.guard = CorridorGuard(ANGLES, mount_x=MOUNT_X, bidirectional=bidirectional)
        self.last_scan = None
        self.position = None

    def measure(self, t, twist, scan, *, position=None):
        self.localizer.predict(t, twist)
        observed = scan is not None and self.guard.observe(t, scan)
        if isinstance(self.localizer, PositionTracker):
            # Keep only this tick's input for an independent, stopped review.
            # receive() deliberately ignores new samples once LOST is latched.
            self.position = position if observed else None
            self.localizer.receive(t, position)
        elif position is not None:
            raise ValueError("position input not configured")
        elif observed:
            self.localizer.correct(t, scan)
        if observed:
            self.last_scan = t
        return self.localizer.pose.tolist()

    def status(self, now):
        gate = self.guard.status(now)
        if isinstance(self.localizer, PositionTracker):
            if self.localizer.expired(now):
                self.localizer.mode = "LOST"
            gate["position_age_ms"] = (None if self.localizer.last_ns is None else
                                       round((now - self.localizer.fix) * 1000))
        if self.localizer.mode == "LOST":
            gate.update(reason="LOCALIZATION_LOST", ready=False, speed_scale=0., latched=True)
        elif not self.localizer.fix and not gate["reason"]:
            gate.update(reason="LOCALIZATION_ACQUIRING", ready=False, speed_scale=0.)
        age = None if self.last_scan is None else round(1000 * (now-self.last_scan))
        return dict(gate, mode=self.localizer.mode, matches=self.localizer.matches, scan_age_ms=age)

    def resume(self, now, *, stopped):
        return self.status(now)["ready"] and self.guard.resume(now, stopped=stopped)

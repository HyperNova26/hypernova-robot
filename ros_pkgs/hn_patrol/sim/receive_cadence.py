# SPDX-License-Identifier: Apache-2.0
"""Monotonic SIM control releases, independent of receiver and callback load."""
import time


class Cadence:
    """Pace one control thread. Scheduled times are never observation timestamps."""

    def __init__(self, period_ns=20_000_000, clock=time.monotonic_ns, sleep=time.sleep):
        if type(period_ns) is not int or period_ns <= 0:
            raise ValueError("invalid control period")
        self.period_ns = period_ns
        self.clock, self.sleep = clock, sleep
        self.next_ns = self._last_ns = None
        self.skipped = self.late_ns = 0
        self._aligned = False

    def _now(self):
        now = self.clock()
        if type(now) is not int or (self._last_ns is not None and now < self._last_ns):
            raise ValueError("non-monotonic control clock")
        self._last_ns = now
        return now

    def align(self, published_ns):
        now = self._now()
        if self.next_ns is not None or type(published_ns) is not int or not 0 < published_ns <= now:
            raise ValueError("invalid initial control phase")
        self.next_ns = now + (published_ns + self.period_ns//2 - now) % self.period_ns
        self._aligned = True

    def sampled(self, sample_ns):
        """Account for an overrun that sampled in a later publication interval.

        Releases are centred between fixed guard publications. If we already
        took a snapshot in the following interval, its midpoint is not a second
        control opportunity. Do not wait here, poll DDS or extend any deadline.
        """
        if not self._aligned:
            return
        boundary = self.next_ns - self.period_ns//2
        if sample_ns >= boundary:
            used = 1 + (sample_ns - boundary)//self.period_ns
            self.skipped += used
            self.next_ns += used*self.period_ns

    def wait(self):
        """Return the latest due release, skipping expired slots in constant time."""
        now = self._now()
        target = now if self.next_ns is None else self.next_ns
        while now < target:
            try:
                self.sleep((target-now)/1_000_000_000)
            except InterruptedError:
                pass
            now = self._now()
        missed, self.late_ns = divmod(now-target, self.period_ns)
        self.skipped += missed
        release = target + missed*self.period_ns
        self.next_ns = release + self.period_ns
        return release

# SPDX-License-Identifier: Apache-2.0
"""A levelled, forward pinhole sensor in a synthetic calibration lane. No device I/O."""
from base64 import b64encode
import hashlib
import time

from hn_patrol.mock_camera import HEIGHT, WIDTH, render


PERIOD = 2  # one exposure per two 50 Hz SIM ticks
LIFETIME_MS = 250


class Camera:
    def __init__(self, station):
        self.station, self.frame, self.stamp_ms = station, None, 0

    def capture(self, step, pose, *, frozen=False):
        if frozen or step % PERIOD or (self.frame and self.frame["step"] >= step):
            return
        self.stamp_ms = time.monotonic_ns() // 1_000_000
        raw = render(pose, self.station)
        self.frame = dict(step=step, sim_ms=step*20, captured_ms=self.stamp_ms, width=WIDTH, height=HEIGHT,
                          sha256=hashlib.sha256(raw).hexdigest(), rgb=b64encode(raw).decode("ascii"))

    def valid(self, now_ms):
        return self.frame is not None and 0 <= now_ms-self.stamp_ms < LIFETIME_MS

    def view(self, now_ms):
        if not self.frame:
            return None
        return dict(self.frame, age_ms=now_ms-self.stamp_ms, fresh=self.valid(now_ms), lifetime_ms=LIFETIME_MS)

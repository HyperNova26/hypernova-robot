# SPDX-License-Identifier: Apache-2.0
"""A levelled, forward pinhole sensor in a synthetic calibration lane. No device I/O."""
from base64 import b64encode
import hashlib
import math
import time

import numpy as np

WIDTH, HEIGHT = 160, 78
PERIOD = 2  # one exposure per two 50 Hz SIM ticks
LIFETIME_MS = 250
# Ray directions in a levelled body frame. +x forward, +y left, +z up.
_V, _U = np.indices((HEIGHT, WIDTH), dtype=np.float64)
_LEFT = (WIDTH/2 - .5 - _U) / 95
_DOWN = (_V - 26.5) / 95


def render(pose, station):
    """Calibrated SIM target boards, striped kerbs and ground at fixed world positions.

    This scene is an optical test fixture, separate from the planning map,
    LiDAR returns and panel inspection sensor. It cannot clear an obstacle.
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = x-station[0]+.21*c, y-station[1]+.21*s
    dx, dy = c - s*_LEFT, s + c*_LEFT
    depth = np.where(_DOWN > .02, .49/_DOWN, 50.)
    a, b = x+dx*depth, y+dy*depth
    rgb = np.empty((HEIGHT, WIDTH, 3), dtype=np.uint8)
    rgb[:] = (182, 213, 228)
    ground = depth < 25
    rgb[ground] = (154, 177, 144)
    road = ground & (np.abs(b) < 1.55)
    rgb[road] = (94, 106, 116)
    rgb[road & ((a % .5) < .014)] = (122, 135, 143)
    rgb[ground & (np.abs(np.abs(b)-1.48) < .037)] = (253, 196, 75)
    rgb[road & (np.abs(b) < .025) & ((a % .6) < .38)] = (243, 248, 245)
    # Intersect upright targets at independent depths; nearer pixels win.
    for distance, lateral in ((7., -1.), (4.5, .85), (2.1, -.95)):
        z = (distance-x)/np.where(abs(dx) > 1.e-6, dx, 1.e-6)
        side, height = y+dy*z-lateral, .49-_DOWN*z
        visible = (z > .05) & (z < depth) & (height >= 0) & (height < 1.05)
        post = visible & (abs(side) < .026)
        panel = visible & (abs(side) < .22) & (height >= .48)
        rgb[post] = (58, 70, 75)
        rgb[panel] = (242, 248, 244)
        rgb[panel & (abs(side) < .19) & (height < 1.02) & (height > .51)] = (8, 91, 97)
        rgb[panel & (abs(side) + abs(height-.76) < .135)] = (254, 193, 80)
        depth[post | panel] = z[post | panel]
    return rgb.tobytes()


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

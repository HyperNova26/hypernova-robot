# SPDX-License-Identifier: Apache-2.0
"""M32 SIM-only steering fixture for the IF-12 and 12-axis feedback loop."""
import math

import numpy as np

from hn_policy.session import NOMINAL
from robot_world import require
from drive_loop import StraightTrot


class SteeringTrot(StraightTrot):
    """Diagonal steps with opposed fore/hind hip strokes for yaw.

    The policy gets only a body-frame command, an obstacle speed scale and
    measured joint rates. It does not read the route, pose, or map. Requested
    velocities select gait amplitudes, not guaranteed physical velocities.
    """

    allow_turn = True

    def reset(self):
        super().reset()
        self.bootstrap = True

    def stride(self, ramp, vx, scale):
        return ramp * scale * min(1., .65 + abs(vx))

    def act(self, state):
        vx, vy, wz = map(float, state["command"])
        require(not vy and abs(vx) <= 1. and abs(wz) <= 1., "unsupported steering request")
        if "dq" not in state:
            require(self.bootstrap and not (vx or wz), "missing gait feedback")
        else:
            dq = np.asarray(state["dq"])
            require(dq.shape == (12,) and dq.dtype.kind == "f" and np.isfinite(dq).all(),
                    "invalid gait feedback")
        self.bootstrap = False
        if not (vx or wz):
            # Reuse the M26 bootstrap, waypoint deceleration and dwell.
            # A terminal stop is independently owned by Session.request_hold.
            return super().act(state)
        require(state.get("stride_scale") in (.7, 1.), "invalid stride scale")
        phase = self.steps / 50.
        self.steps += 1
        self.anchor = None
        ramp = .5*(1.-math.cos(math.pi*min(1., phase/.4)))
        if vx:
            # Reduce stride during approach. The direction transition and
            # standstill interlock are enforced independently by the drive.
            amp = self.stride(ramp, vx, state["stride_scale"])
            bias, thigh, calf, turn = (.07, .12, .30, .10) if vx > 0 else (-.09, -.24, .12, .15)
        else:
            amp = ramp * state["stride_scale"]
            # Symmetric calf lift avoids the longitudinal bias of walking.
            bias, thigh, calf, turn = 0., 0., .24, .10
        wave = amp*math.cos(6*math.pi*phase)*np.array([1., -1., -1., 1.])
        steer = max(-.045, min(.045, turn*wz))
        target = np.array(NOMINAL)
        target[0::3] += steer*wave*np.array([-1., -1., 1., 1.])
        target[1::3] += bias*amp + thigh*wave
        target[2::3] += calf*wave
        self.filtered = .5*self.filtered + .5*dq
        rate = np.where(np.abs(self.filtered) > .055, self.filtered, 0.)
        self.last = target - .02*np.clip(rate, -1., 1.)
        return self.last

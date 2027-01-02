# SPDX-License-Identifier: Apache-2.0
"""M33 SIM-only side steps. The drive and Session own admission and stopping."""
import math

import numpy as np

from hn_policy.session import NOMINAL
from robot_world import require
from steering_gait import SteeringTrot


class OmniTrot(SteeringTrot):
    """Six single-key actions plus the original signed Nav2 steering request.

    In contrast to the opposed front and rear yaw strokes, a side step uses
    the same hip stroke on both axles. Commands select amplitudes. There is no
    ground-truth velocity or pose tracking in this fixture.
    """

    allow_lateral = True

    def act(self, state):
        vx, vy, wz = map(float, state["command"])
        if not vy:
            return super().act(state)
        require(not vx and not wz and abs(vy) <= 1., "unsupported lateral request")
        dq = np.asarray(state.get("dq"))
        require(dq.shape == (12,) and dq.dtype.kind == "f" and np.isfinite(dq).all(),
                "invalid lateral feedback")
        require(state.get("stride_scale") in (.7, 1.), "invalid stride scale")
        self.bootstrap = False
        phase = self.steps / 50.
        self.steps += 1
        self.anchor = None
        amp = .5*(1.-math.cos(math.pi*min(1., phase/.4))) * state["stride_scale"]
        wave = amp*math.cos(6*math.pi*phase)*np.array([1., -1., -1., 1.])
        target = np.array(NOMINAL)
        target[0::3] -= max(-.07, min(.07, vy*(.07/.30)))*wave
        target[2::3] += .24*wave
        self.filtered = .5*self.filtered + .5*dq
        rate = np.where(np.abs(self.filtered) > .055, self.filtered, 0.)
        self.last = target - .02*np.clip(rate, -1., 1.)
        return self.last

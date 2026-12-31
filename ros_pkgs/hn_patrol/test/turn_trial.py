# SPDX-License-Identifier: Apache-2.0
"""M16 SIM only. Attenuate a granted initial HOME pivot, never create motion."""
import math

import numpy as np

from robustness_trial import require


RAMP_TICKS = 25
PROFILE = dict(goal="HOME", phase="NAV", ramp_ticks=RAMP_TICKS, until="first_translation",
               feet=["FL_foot", "FR_foot", "RL_foot", "RR_foot"])


class TurnRamp:
    def __init__(self):
        self.translated = False
        self.owner = None
        self.tick = 0
        self.request = (0., 0., 0.)

    def apply(self, command, returning, generation):
        """One fresh receiver sample per tick. STOP never goes through a rate limiter."""
        self.request = command
        x, y, rate = command
        if not all(map(math.isfinite, command)) or abs(rate) > 1:
            raise ValueError("invalid SIM turn request")
        if not returning:
            self.translated = False
        elif x or y:
            self.translated = True
        if not returning or self.translated or rate == 0:
            self.owner = None
            self.tick = 0
            return command
        if generation <= 0:
            raise ValueError("unowned turn")
        key = generation, rate > 0
        self.tick = min(self.tick + 1, RAMP_TICKS) if self.owner == key else 1
        self.owner = key
        return x, y, rate * (self.tick / RAMP_TICKS)


def support(gait):
    """Per-foot active ground constraints at the end of this 20 ms tick."""
    mask = 0
    for c in gait.data.contact:
        if c.efc_address >= 0:
            a, b = gait.model.geom_bodyid[c.geom]
            if not a or not b:
                foot = int(a or b)
                if foot in gait.feet:
                    mask |= 1 << gait.feet.index(foot)
    return mask


def verify_turn(result, trace):
    """Reconstruct the permitted window from the previous phase, independently of TurnRamp."""
    n = result["step_count"]
    require(result["turn"] == PROFILE and result.get("settle") == dict(wait_ticks=5, blend_ticks=25, phase="VERIFY")
            and "timing" in result and result["comparison"] is True, "wrong M16 SIM profile")
    request, actual = trace["turn_request"], trace["policy_input"]
    ticks, mask = trace["turn_tick"], trace["foot_mask"]
    require(request.shape == actual.shape == (n, 3) and request.dtype.kind == "f"
            and np.isfinite(request).all() and (abs(request[:, 2]) <= 1.).all(), "invalid turn request")
    require(ticks.shape == mask.shape == (n,) and ticks.dtype.kind == "i" and mask.dtype.kind == "i"
            and ((0 <= mask) & (mask < 16)).all(), "invalid turn evidence")
    # Several contact points can belong to one foot. The cumulative total
    # includes warmup, so there is no previous value for the first sample.
    counts = np.diff(trace["foot_contacts"])
    feet = np.array([i.bit_count() for i in range(16)])[mask[1:]]
    require(counts.shape == feet.shape and (feet <= counts).all()
            and np.array_equal(feet > 0, counts > 0), "foot support disagrees with active contacts")
    phases = result["phases"]
    gen, watched, latched = (trace[k] for k in ("lease_generation", "lease_watched", "lease_latched"))
    require(gen.shape == watched.shape == latched.shape == (n,) and gen.dtype.kind in "iu"
            and watched.dtype.kind == latched.dtype.kind == "b", "invalid turn grant evidence")
    expected = np.zeros(n, dtype=int)
    for i, phase in enumerate(phases):
        if phase["phase"] != "NAV" or phase["goal"] != "HOME":
            continue
        start = phase["step"] + 1
        stop = phases[i+1]["step"] + 1 if i+1 < len(phases) else n
        require(0 < start <= stop <= n, "wrong HOME phase bounds")
        for k in range(start, stop):
            x, y, yaw = request[k]
            if x or y:
                break
            if not yaw:
                continue
            require(watched[k] and not latched[k] and gen[k] > 0,
                    "turn without a watched grant")
            continuous = k > start and gen[k] == gen[k-1] and request[k-1, 2]*yaw > 0
            expected[k] = min(25, expected[k-1]+1) if continuous else 1
    require(np.array_equal(ticks, expected), "wrong initial turn schedule")
    scaled = request.copy()
    active = expected > 0
    scaled[active, 2] *= expected[active] / 25
    require(np.array_equal(scaled, actual) and np.array_equal(actual, trace["command"]),
            "wrong applied turn velocity")
    return dict(pivot_ticks=int(active.sum()), reduced_ticks=int((active & (expected < 25)).sum()),
                stance_ticks={name: int(np.count_nonzero(mask[active] & (1 << i)))
                              for i, name in enumerate(PROFILE["feet"])})

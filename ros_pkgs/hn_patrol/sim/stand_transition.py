# SPDX-License-Identifier: Apache-2.0
"""M15 SIM-only arrival experiment. Inputs are already guarded velocities."""
import math


WAITS = (5, 10, 25)
BLEND = 25


def profile(wait):
    if type(wait) is not int or wait not in WAITS:
        raise ValueError("expected a 5, 10 or 25 tick SIM arrival wait")
    return dict(wait_ticks=wait, blend_ticks=BLEND, phase="VERIFY")


def advance(idle, command, wait, *, verifying, previous):
    """Only shorten the delay on entry to VERIFY. Never undo an ongoing blend."""
    quiet = math.hypot(*command[:2]) < .05 and abs(command[2]) < .05
    idle = idle + 1 if quiet else 0
    if verifying:
        if wait is None or any(command):
            raise ValueError("arrival settling requires a zero input and an explicit SIM profile")
        if not previous:
            # Include this first zero tick; wait=25 follows the reference exactly.
            idle = max(idle, 1 + 25 - wait)
    return idle, min(1., max(0., (idle - 25) / BLEND))

# SPDX-License-Identifier: Apache-2.0
"""HYPER command transitions. This check can veto, never grant motion."""
from dataclasses import dataclass


@dataclass
class MotionOwner:
    generation: int = 0
    direction: int = 0
    manual_key: tuple | None = None
    manual_closed: bool = False

    def admit(self, command, generation, *, manual, stopped, allow_turn, allow_lateral, inhibited):
        """One signed TELEOP axis per generation. AUTO can steer through zero yaw."""
        if self.manual_key is not None and not manual:
            self.manual_closed = True
        if not any(command):
            return False
        vx, vy, wz = command
        sign = (1 if vx > 0 else -1) if vx else 0
        if vy:
            sign = 2 if vy > 0 else -2
        key = tuple((1 if v > 0 else -1) if v else 0 for v in command) if manual else None
        same = generation == self.generation
        if ((not vx and not allow_turn) or (vy and (not allow_lateral or vx or wz))
                or abs(wz) > 1. or generation <= 0
                or (manual and sum(bool(value) for value in command) != 1)
                or (same and (self.manual_closed or key != self.manual_key))
                or (same and (abs(self.direction) == 2) != bool(vy))
                or (same and self.direction and sign and self.direction != sign)
                or (not same and (generation < self.generation or not stopped))):
            raise ValueError("UNSUPPORTED_MOTION")
        if inhibited:
            return False
        self.manual_closed, self.manual_key = False, key
        if not same or sign:
            self.generation, self.direction = generation, sign
        return True

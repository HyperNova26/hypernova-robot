# SPDX-License-Identifier: Apache-2.0
"""Read-only HYPER v1 safety input. No ROS or diagnostic text dependencies."""
from dataclasses import dataclass

from .control import STATE_VALID_MS


@dataclass(frozen=True, slots=True)
class Assessment:
    sim_time_ns: int = 0
    assessed_steady_ms: int = 0
    eligible: bool = False
    stop_confirmed: bool = False
    estop_latched: bool = False
    reason: str = "STATE_STALE"
    held_without_authority: bool = False

    def current(self, now_ms):
        return (self.eligible and self.assessed_steady_ms > 0
                and 0 <= now_ms - self.assessed_steady_ms < STATE_VALID_MS)

    def receive(self, msg, now_ms):
        """V1 has a common guard for AUTO and TELEOP. Never refresh from receipt time."""
        sim, stamp = msg.sim_time_ns, msg.assessed_steady_ms
        if (msg.version != 1 or not 0 < sim < 2**31 * 1_000_000_000 or sim < self.sim_time_ns
                or stamp < self.assessed_steady_ms or not 0 < stamp <= now_ms
                or now_ms - stamp >= STATE_VALID_MS):
            return Assessment(self.sim_time_ns, self.assessed_steady_ms, estop_latched=self.estop_latched)
        if msg.held or msg.estop_latched or not (msg.auto_eligible and msg.teleop_eligible):
            # DEVICE_FAULT can lock both owners without a physical E-stop.
            locked = msg.held is True and msg.auto_eligible is False and msg.teleop_eligible is False
            return Assessment(sim, stamp, False, msg.stop_confirmed, msg.estop_latched, msg.reason, locked)
        if sim == self.sim_time_ns:
            return self
        return Assessment(sim, stamp, True, msg.stop_confirmed, False, msg.reason)

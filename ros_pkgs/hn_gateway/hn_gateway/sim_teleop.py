# SPDX-License-Identifier: Apache-2.0
"""M24 opt-in campus SIM. Only the existing guard can publish movement."""
import math

from hn_patrol.control import keyboard, state_window
from hn_patrol.energy import RESERVE
from .gateway import DEADMAN, check


class SimTeleop:
    def __init__(self, app):
        self.app, self.driver = app, app.driver
        self.generation = self.released = 0
        self.press_tickets = set()
        self.candidate = None
        self.reason = "TELEOP_READY"

    def _block(self, o):
        p, d = self.app.patrol, self.driver
        if hasattr(self.app, "manual_block") and (block := self.app.manual_block()):
            return block
        s = p.state
        if s.get("handoff"):
            return "HANDOFF_PENDING"
        if s["queue_state"] != "HELD" or s["phase"] != "HELD" or s["goal"]:
            return "MANUAL_NOT_HELD"
        if d.goal or d.canceling:
            return "NAV2_CANCELING"
        if p.storage_fault or o.block:
            return o.block or "STORAGE_FAULT"
        if s["charge_id"] or o.docked is not False or o.charging is not False:
            return "NOT_SEPARATED"
        if o.soc <= RESERVE:
            return "BATTERY_RESERVE"
        if not d.assessment.eligible:
            return "NAV2_NOT_READY"
        if not self.generation and (not o.still or d.motion.mode):
            return "WAIT_FOR_SAFE_STOP"
        return ""

    def withdraw(self, reason):
        if not self.generation:
            return
        self.generation = self.released = self.app.motion = 0
        self.press_tickets.clear()
        self.app.tickets.clear()
        self.reason, self.candidate = reason, None
        # STOP also retires a pending acquisition, before the first decision.
        self.driver.revoke()

    def poll(self, now):
        if not self.generation:
            return
        d, m = self.driver, self.driver.motion
        block = self._block(self.app._observation(bool(self.app.token)))
        if block:
            self.withdraw(block)
        elif d.gen != self.generation or m.generation == self.generation and m.mode != m.TELEOP:
            self.withdraw(m.reason)
        elif m.generation != self.generation and int(now * 1000) - d.started >= 400:
            self.withdraw("TELEOP_EXPIRED")

    def heartbeat(self, stamp):
        if not self.generation:
            return
        issued = int(stamp * 1000)
        if (self.driver.manual_app(self.generation, issued) and not self.released
                and self.app.clock() < stamp + DEADMAN):
            # Only the first ticket issued AFTER preparation may establish release.
            if self.driver.teleop_keys((), deadman=False, generation=self.generation, issued_ms=issued):
                self.released = issued

    def _fresh(self):
        m = self.driver.motion
        return bool(self.generation and self.released and m.generation == self.generation
                    and m.mode == m.TELEOP and (m.active or m.reason == "WAIT_TELEOP"))

    def acknowledge(self, ticket):
        # Only an owner's snapshot that observed the new guard grant can arm a
        # key. A queued press must not reuse the preceding release heartbeat.
        self.press_tickets.intersection_update(self.app.tickets)
        self.press_tickets.add(ticket)

    def snapshot(self, o):
        block = self._block(o)
        fresh = not block and self._fresh()
        active = bool(fresh and self.app.motion and self.driver.motion.active
                      and int(self.app.clock() * 1000) < self.driver.motion.expires_ms)
        reason = "TELEOP_ACTIVE" if active else "TELEOP_READY" if fresh else (
            "TELEOP_PENDING" if self.generation else self.reason)
        return dict(enabled=True, ready=not block, reason=block or reason,
                    generation=self.generation, fresh=fresh, active=active)

    def handle(self, body, stamp, now):
        d = self.driver
        if body.get("pressed") is False and body.get("prepare") is True:
            check(not self.generation, "TELEOP_PENDING")
            check(stamp is not None and now < stamp + DEADMAN, "TELEOP_EXPIRED")
            block = self._block(self.app._observation(True))
            check(not block, block)
            try:
                d.acquire_manual()
            except RuntimeError as exc:
                raise ValueError("WAIT_FOR_SAFE_STOP") from exc
            self.app.tickets.clear()
            self.generation = d.gen
            return dict(generation=self.generation)
        if body.get("pressed") is False:
            self.withdraw("DEADMAN_RELEASED")
            return {}
        generation = body.get("generation")
        check(type(generation) is int and generation == self.generation > 0, "TELEOP_GENERATION")
        try:
            check(body.get("pressed") is True and self._fresh(), "TELEOP_PENDING")
            check(stamp is not None and body.get("ticket") in self.press_tickets and now < stamp + DEADMAN
                  and int(stamp * 1000) >= self.released, "TELEOP_EXPIRED")
            pressed, v = keyboard(body.get("keys"), deadman=True)
            offered = tuple(body.get(k) for k in ("vx", "vy", "wz"))
            check(pressed and all(type(x) in (int, float) for x in offered) and offered == v,
                  "TELEOP_KEYS")
            if getattr(self.app, "forward_only", False):
                check(v[0] > 0 and not v[1] and not v[2], "UNSUPPORTED_MOTION")
            check(self.candidate is None or self.candidate == v, "DEADMAN_RELEASED")
            check(d.teleop_keys(body["keys"], deadman=True, generation=generation,
                                issued_ms=int(stamp * 1000)), "TELEOP_GENERATION")
            self.app.motion = stamp + DEADMAN
            self.candidate = v
        except (ValueError, TypeError, OverflowError):
            self.withdraw("TELEOP_REJECTED")
            raise
        return dict(generation=self.generation)

    def _matches(self, generation, now_ms, mode):
        d, m = self.driver, self.driver.motion
        return bool(self.app.token and not self.app.patrol.state.get("handoff") and m.active and m.mode == mode
                    and 0 < generation == d.gen == m.generation
                    and m.issued_ms <= now_ms < min(m.expires_ms, 1000 * self.app.lease))

    def permits_auto(self, generation, now_ms):
        """An approved new path cannot consume a delayed manual Twist."""
        return not self.generation and self._matches(generation, now_ms, self.driver.motion.AUTO)

    def permits(self, generation, now_ms, sample):
        """Last veto at the planar integrator, after the atomic Twist/lease read."""
        d = self.driver
        return bool(self.candidate and self.released and self.generation == generation
                    and self._matches(generation, now_ms, d.motion.TELEOP)
                    and now_ms < 1000 * self.app.motion
                    and state_window(d.source_times(), int(now_ms * 1_000_000))
                    and len(sample) == 3
                    and all(math.isclose(x, y, abs_tol=1e-6) for x, y in zip(sample, self.candidate)))

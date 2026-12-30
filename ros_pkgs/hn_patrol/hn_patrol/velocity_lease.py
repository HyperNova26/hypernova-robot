# SPDX-License-Identifier: Apache-2.0
"""Final SIM input gate. Sender and consumer share a host monotonic clock."""
import math


class VelocityLease:
    """Match the compatibility Twist to a still-live guard decision.

    Sequence numbers increase across generations. A delayed sample cannot
    extend the original grant, and expiry retires the whole generation.
    """

    def __init__(self, run_id):
        if type(run_id) is not int or not 0 < run_id < 2**32:
            raise ValueError("expected a fresh SIM run ID")
        self.run_id = run_id
        self.generation = self.seq = self.issued = self.expires = 0
        self.mode = self.velocity = None
        self.retired = True

    def revoke(self):
        self.retired = True
        self.velocity = None

    def observe(self, msg, now):
        if msg.run_id != self.run_id or msg.seq <= self.seq or msg.generation < self.generation:
            return
        self.seq = msg.seq
        if msg.generation > self.generation:
            self.generation = msg.generation
            self.velocity = None
            self.mode = msg.mode
            self.retired = False
        if self.retired:
            return
        if (msg.mode not in (msg.AUTO, msg.TELEOP) or msg.mode != self.mode
                or not self.issued <= msg.issued_ms <= now):
            return self.revoke()
        if not msg.active:
            # An acquired owner can wait for its first permit or button press.
            if self.velocity is not None:
                self.revoke()
            return
        v = msg.twist
        if (not 0 < msg.issued_ms <= now < msg.expires_ms <= msg.issued_ms + 80
                or (self.velocity is not None and now >= self.expires)
                or v.linear.z != 0 or v.angular.x != 0 or v.angular.y != 0
                or not math.hypot(v.linear.x, v.linear.y) <= 1 or not abs(v.angular.z) <= 1):
            return self.revoke()
        self.issued, self.expires = msg.issued_ms, msg.expires_ms
        self.velocity = (v.linear.x, v.linear.y, v.angular.z)

    def permits(self, velocity, received, now):
        if self.velocity is None:
            return False
        if not self.issued <= now < self.expires:
            self.revoke()
            return False
        return self.issued <= received <= now and tuple(velocity) == self.velocity

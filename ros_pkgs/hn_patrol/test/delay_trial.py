# SPDX-License-Identifier: Apache-2.0
"""M13/M14 SIM. Queue the two existing DDS inputs ahead of the unmodified receiver."""
from collections import deque
from threading import Lock
from time import monotonic_ns


class DeliveryQueue:
    """One FIFO for the Twist and its independent Motion. Never re-date a grant."""

    def __init__(self, delay_ms):
        if delay_ms not in (20, 120):
            raise ValueError("unknown M13 delay")
        self.delay_ms = delay_ms
        self.started = None
        self.pending = deque()
        self.lock = Lock()
        self.overflow = False

    def start(self):
        with self.lock:
            if self.started is not None:
                raise RuntimeError("already delaying")
            self.started = monotonic_ns()

    def push(self, kind, msg):
        with self.lock:
            if self.started is None:
                return False
            now = monotonic_ns()
            # Restore transport after a 1 s outage. Drain older packets first.
            delay = 0 if self.delay_ms == 120 and now - self.started >= 10**9 else self.delay_ms
            if len(self.pending) >= 256:
                self.overflow = True
                return True
            self.pending.append((now + delay * 10**6, now, kind, msg))
            return True

    def pop_ready(self):
        with self.lock:
            if self.overflow:
                raise RuntimeError("M13 delivery queue overflow")
            now = monotonic_ns()
            ready = []
            while self.pending and self.pending[0][0] <= now:
                ready.append(self.pending.popleft())
            return ready


def delayed_receiver(base, delay_ms, **kwargs):
    """Only the existing guarded receiver decides whether to use a velocity."""
    class Delayed(base):
        def __init__(self):
            self.delivery = DeliveryQueue(delay_ms)
            self.decisions = []
            self.twists = self.sampled_count = self.sampled_twists = 0
            self.sampled_retired = True
            self._zero_grant = False
            self.dispatch_lock = Lock()
            super().__init__(**kwargs)
            # SimNav has its own executor and use_sim_time=False. A 50 Hz
            # physics step must not decide when a queued packet is delivered.
            try:
                self._timer = self._node.create_timer(.002, self.dispatch)
            except Exception:
                self.close()
                raise

        def _on_motion(self, msg):
            # Also serialize direct callbacks before delay injection. The
            # command and its zero/retired flags must describe one grant.
            with self.dispatch_lock:
                if not self.delivery.push("motion", msg):
                    self._apply_motion(msg)

        def _apply_motion(self, msg):
            super()._on_motion(msg)
            # Retirement clears lease.velocity. Keep the last admitted
            # zero even if the plant missed it between two physics samples.
            if not self.lease.retired:
                self._zero_grant = self.lease.velocity == (0., 0., 0.)

        def _on_cmd(self, msg):
            with self.dispatch_lock:
                if not self.delivery.push("twist", msg):
                    super()._on_cmd(msg)

        def command_with_generation(self):
            with self.dispatch_lock:
                if self.delivery.overflow:
                    raise RuntimeError("M13 delivery queue overflow")
                cmd = super().command_with_generation()
                self.sampled_count = len(self.decisions)
                self.sampled_twists = self.twists
                self.sampled_retired = self.lease.retired
                self.sampled_zero = self._zero_grant
                return cmd

        def dispatch(self):
            with self.dispatch_lock:
                self._drain()

        def _drain(self):
            for due, received, kind, msg in self.delivery.pop_ready():
                if kind == "twist":
                    super()._on_cmd(msg)
                    self.twists += 1
                    continue
                delivered = monotonic_ns()
                self._apply_motion(msg)
                self.decisions.append(dict(
                    received_ns=received, due_ns=due, delivery_ns=delivered,
                    generation=msg.generation, seq=msg.seq, issued_ms=msg.issued_ms, expires_ms=msg.expires_ms,
                    active=msg.active, velocity=[msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z],
                    retired=self.lease.retired))
            return super().command_with_generation()

    return Delayed()

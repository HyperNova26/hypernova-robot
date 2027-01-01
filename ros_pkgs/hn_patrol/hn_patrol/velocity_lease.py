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


def _pending_auto_pair(decision):
    # The compatible Twist and its Motion travel on independent DDS topics.
    # Only poll for a matching pair during a same-direction AUTO update.
    if decision.get("mode") != 1 or decision.get("retired") is not False:
        return False
    v, t = decision["velocity"], decision["twist"]
    # Match compatible_window's AUTO transitions, including a turn in
    # place. This only permits another read, never use of the unmatched pair.
    return bool(v and t and not v[1] and not t[1]
                and (v[0] * t[0] > 0 or (not v[0] and not t[0] and v[2] * t[2] > 0))
                and (v != t or decision["received_ms"] < decision["issued_ms"]))


def sample_after(nav, consumed, *, trace=None):
    """Wait briefly for a new SIM decision if the previous one was already used.

    Both clocks run at 50 Hz. Never hold the receiver lock between reads,
    renew a deadline or change an input. An unchanged result is still
    subject to M35's one-use check at admission. Optional SIM telemetry
    observes existing snapshots, never taking an extra read or clock sample.
    """
    import time

    sample = nav.command_with_generation()
    if trace is not None:
        trace.update(consumed=consumed, retries=0, pair_retries=0,
                     first_ms=sample[1], first_seq=nav.sampled_decision["seq"],
                     first_age_ms=sample[1] - sample[2])
    if consumed is None:
        return sample
    # If sampling late in the 20 ms period, the next decision may land
    # during inference. Prefer the new pair before starting the calculation.
    # In particular, do not race the scheduled zero on reaching a goal.
    first = nav.sampled_decision["seq"]
    late = first == consumed or sample[1] - sample[2] >= 14
    until = min(sample[1] + 8, sample[3] - 23)
    if trace is not None:
        trace.update(late=late, until_ms=until)
    while sample[1] < min(until, sample[3] - 23):
        present = any(sample[0])
        if present:
            if not late or nav.sampled_decision["seq"] != first:
                break
        elif not _pending_auto_pair(nav.sampled_decision):
            break
        # Discard the incomplete pair. Never mix fields, replay a previous
        # command or hold the lock while a STOP might be arriving.
        if trace is not None:
            trace["retries"] += 1
            trace["pair_retries"] += int(not present)
        time.sleep(.00025)
        sample = nav.command_with_generation()
    if trace is not None:
        trace.update(last_seq=nav.sampled_decision["seq"], elapsed_ms=sample[1]-trace["first_ms"],
                     until_ms=min(until, sample[3] - 23))
    return sample

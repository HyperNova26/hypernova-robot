# SPDX-License-Identifier: Apache-2.0
"""Command delivery, original lease expiry and restoration, without a ROS graph."""
import numpy as np
import pytest

import delay_trial
from hn_patrol.velocity_lease import VelocityLease
from robustness_trial import verify_delivery
from test_velocity_lease import SPEED, decision


@pytest.fixture
def clock(monkeypatch):
    now = [1000]
    monkeypatch.setattr(delay_trial, "monotonic_ns", lambda: now[0] * 10**6)
    return now


class Receiver:
    def __init__(self, clock):
        self._node = self
        self.now = clock
        self.lease = VelocityLease(41)
        self.received = -1
        self.velocity = (0., 0., 0.)

    def create_timer(self, period, callback):
        assert period == .002
        return callback

    def _on_motion(self, msg):
        self.lease.observe(msg, self.now[0])

    def _on_cmd(self, msg):
        self.received = self.now[0]
        self.velocity = (msg.linear.x, msg.linear.y, msg.angular.z)

    def command_with_generation(self):
        lease, now = self.lease, self.now[0]
        cmd = self.velocity if lease.permits(self.velocity, self.received, now) else (0., 0., 0.)
        return cmd, now, lease.issued, lease.expires, lease.generation


@pytest.mark.parametrize("order", ["twist", "motion"])
def test_pair_only_delivered_when_due_and_still_uses_original_deadline(clock, order):
    receiver = delay_trial.delayed_receiver(Receiver, 20, clock=clock)
    receiver.delivery.start()
    msg = decision()
    if order == "motion":
        receiver._on_motion(msg)
        receiver._on_cmd(msg.twist)
    else:
        receiver._on_cmd(msg.twist)
        receiver._on_motion(msg)
    clock[0] = 1019
    receiver.dispatch()
    assert not any(receiver.command_with_generation()[0])
    clock[0] = 1020
    receiver.dispatch()
    assert receiver.command_with_generation() == (SPEED, 1020, 1000, 1080, 1)
    clock[0] = 1080
    assert not any(receiver.command_with_generation()[0])
    assert receiver.twists == len(receiver.decisions) == 1
    assert receiver.lease.retired


def test_restoration_cannot_overtake_backlog_or_reinstate_expired_generation(clock):
    receiver = delay_trial.delayed_receiver(Receiver, 120, clock=clock)
    receiver._on_cmd(decision().twist)
    receiver._on_motion(decision())
    assert receiver.command_with_generation()[0] == SPEED
    receiver.delivery.start()
    clock[0] = 1990
    receiver._on_motion(decision(seq=2, issued_ms=1990, expires_ms=2070))
    clock[0] = 2050  # Restored, but the earlier packet is still en route.
    receiver._on_motion(decision(seq=3, issued_ms=2050, expires_ms=2130))
    receiver._on_cmd(decision().twist)
    receiver.dispatch()
    assert not any(receiver.command_with_generation()[0]) and not receiver.decisions
    clock[0] = 2110
    receiver.dispatch()
    assert not any(receiver.command_with_generation()[0])
    assert [r["seq"] for r in receiver.decisions] == [2, 3]
    assert all(r["retired"] for r in receiver.decisions)
    receiver._on_motion(decision(seq=4, generation=2, issued_ms=2110, expires_ms=2190))
    receiver._on_cmd(decision().twist)
    receiver.dispatch()
    assert receiver.command_with_generation()[0] == SPEED


def test_queue_never_silently_drops_a_revocation(clock):
    q = delay_trial.DeliveryQueue(20)
    q.start()
    with pytest.raises(RuntimeError):
        q.start()
    for _ in range(257):
        q.push("motion", decision(active=False))
    with pytest.raises(RuntimeError, match="overflow"):
        q.pop_ready()


def expired_trace():
    # A guard grant arrived between motion sampling (1000) and injection (1015).
    n = 70
    t = 1000 + 20 * np.arange(n)
    cmd = np.zeros((n, 3))
    cmd[:5] = SPEED
    lease = np.column_stack((t, np.full(n, 1010), np.full(n, 1090)))
    lease[0, 1:] = 990, 1070
    trace = dict(lease_ms=lease, policy_input=cmd, command=cmd.copy(), lease_generation=np.ones(n),
                 lease_retired=t >= 1090, delivered=(t >= 1140).astype(int) + (t >= 2040),
                 stopped=t >= 1700, joint_dwell=t >= 1720, xyz=np.zeros((n, 3)))
    def packet(seq, rx, delay):
        return dict(received_ns=rx*10**6, due_ns=(rx+delay)*10**6, delivery_ns=(rx+delay)*10**6,
                    issued_ms=rx, expires_ms=rx+80, seq=seq, generation=1, active=True,
                    velocity=SPEED, retired=True)
    return dict(start_ns=1015*10**6, delay_after_step=0, twists=2,
                decisions=[packet(3, 1020, 120), packet(4, 2040, 0)]), trace


def test_last_admitted_grant_can_arrive_between_tick_and_injection():
    e, t = expired_trace()
    checks = verify_delivery(e, t, 120)
    assert checks["first_zero_after_expiry"] == 5 and checks["stop_step"] == 36
    assert not checks["used_ticks"]


@pytest.mark.parametrize("fault", ["motion", "renewed", "reactivated", "early", "wrong_generation", "no_stop",
                                   "no_restoration", "stale_seq", "already_expired", "late_restoration",
                                   "wrong_tick", "wrong_start"])
def test_outage_requires_actual_late_and_recovered_packets(fault):
    e, t = expired_trace()
    first, second = e["decisions"]
    if fault == "motion":
        t["command"][5] = t["policy_input"][5] = SPEED
    elif fault == "renewed":
        t["lease_ms"][6, 2] += 80
    elif fault == "reactivated":
        t["lease_retired"][-1] = False
    elif fault == "early":
        first["delivery_ns"] -= 1
    elif fault == "wrong_generation":
        second["generation"] += 1
    elif fault == "no_stop":
        t["joint_dwell"][:] = False
    elif fault == "no_restoration":
        second["active"] = False
    elif fault == "stale_seq":
        second["seq"] = first["seq"]
    elif fault == "already_expired":
        first.update(issued_ms=940, expires_ms=1020)
    elif fault == "late_restoration":
        second.update(received_ns=2041*10**6, due_ns=2041*10**6, delivery_ns=2041*10**6, expires_ms=2059)
        t["delivered"][52] = 1
    elif fault == "wrong_tick":
        t["delivered"][52] = 1
    elif fault == "wrong_start":
        e["start_ns"] = 995*10**6
    with pytest.raises(ValueError):
        verify_delivery(e, t, 120)

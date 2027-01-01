# SPDX-License-Identifier: Apache-2.0
"""No ROS, network or physical actuator required."""
from queue import Queue
from threading import Event, get_ident
from types import SimpleNamespace

import pytest

from hn_patrol.sim_receive import Inbox
from hn_patrol.velocity_lease import sample_once
from test_control import adapters


class Executor:
    def __init__(self):
        self.tasks = Queue()
        self.context = SimpleNamespace(ok=lambda: True)
        self.nodes = []
        self.stopped = False

    def add_node(self, node):
        self.nodes.append(node)

    def spin_once(self, timeout_sec):
        self.tasks.get(timeout=2)()

    def wake(self):
        self.tasks.put(lambda: None)

    def remove_node(self, node):
        self.nodes.remove(node)

    def shutdown(self):
        assert not self.nodes
        self.stopped = True


def test_slow_receiver_does_not_hold_control_or_mutate_owner():
    inbox, executor = Inbox(), Executor()
    entered, allow, done = Event(), Event(), Event()
    owner, calls = get_ident(), []

    def slow():
        assert get_ident() != owner
        entered.set()
        assert allow.wait(2)
        inbox.put(lambda: calls.append(get_ident()))
        done.set()

    inbox._start(object(), executor)
    try:
        executor.tasks.put(slow)
        assert entered.wait(2)
        assert inbox.drain() == 0
        allow.set()
        assert done.wait(2) and not calls
        assert inbox.drain() == 1 and calls == [owner]
    finally:
        allow.set()
        inbox.close()
    assert not inbox.failure and executor.stopped
    inbox.close()
    with pytest.raises(RuntimeError):
        inbox._start(object(), Executor())


def test_batch_is_fifo_and_new_arrivals_wait_for_next_tick(monkeypatch):
    inbox, calls = Inbox(), []
    stamps = iter((184, 912))
    monkeypatch.setattr("time.monotonic_ns", lambda: next(stamps))

    def apply(value, ns):
        calls.append((value, ns))
        if value == 1:
            inbox.put(calls.append, "later")

    receive = inbox.stamped(apply)
    receive(1)
    receive(2)
    assert inbox.drain() == 2 and calls == [(1, 184), (2, 912)]
    assert inbox.drain() == 1 and calls[-1] == "later"


def test_overflow_is_latched_and_does_not_overwrite_earlier_messages():
    inbox, calls = Inbox(1), []
    inbox.put(calls.append, "stop")
    inbox.put(calls.append, "go")
    assert inbox.failure == "overflow"
    assert inbox.drain() == 1 and calls == ["stop"]
    inbox.put(calls.append, "go")
    assert inbox.failure and not inbox.drain()


def test_executor_failure_is_latched_before_exit():
    inbox, executor = Inbox(), Executor()
    executor.tasks.put(lambda: 1/0)
    inbox._start(object(), executor)
    inbox._thread.join(timeout=2)
    assert inbox.failure == "ZeroDivisionError"
    inbox.close()
    assert executor.stopped


@pytest.mark.parametrize("seq, cmd, twist, expected", [
    (42, .5, .5, "MOTION_INPUT_GAP"), (41, .5, .5, "MOTION_INPUT_GAP"),
    (43, 0., .45, "MOTION_INPUT_GAP"), (43, .5, .5, ""), (42, 0., 0., ""),
])
def test_late_snapshot_never_polls_or_renews(monkeypatch, seq, cmd, twist, expected):
    monkeypatch.setattr("time.sleep", lambda *_: pytest.fail("blocked the control tick"))
    decision = dict(seq=seq, mode=1, velocity=(.5, 0, 0), twist=(twist, 0, 0), retired=False,
                    issued_ms=100, received_ms=101)
    sample = (cmd, 0., 0.), 119, 100, 150, 8
    nav = SimpleNamespace(sampled_decision=decision, command_with_generation=iter([sample]).__next__)
    trace = {}
    assert sample_once(nav, 42, trace=trace) == (sample, expected)
    assert trace["first_seq"] == seq and trace["retries"] == trace["pair_retries"] == 0


def test_overflow_after_sampling_vetoes_final_dispatch(adapters):
    from threading import Lock
    from hn_patrol.velocity_lease import VelocityLease
    from test_velocity_lease import decision
    _, receiver = adapters
    nav = object.__new__(receiver)
    nav._lock, nav._closed = Lock(), False
    nav.lease, nav.inbox = VelocityLease(41), Inbox(1)
    nav.lease.observe(decision(), 1001)
    lease = nav.lease
    sample = dict(run_id=lease.run_id, generation=lease.generation, mode=lease.mode, seq=lease.seq)
    assert lease.velocity and not lease.retired
    nav.inbox.put(bool, 1)
    nav.inbox.put(bool, 2)
    with pytest.raises(ValueError, match="REVOKED"):
        nav.commit_motion(sample, lambda *_: pytest.fail("dispatched despite overflow"))


def test_delayed_observations_keep_original_receipt_times(adapters):
    driver, _ = adapters
    d = object.__new__(driver)
    d.run, d.motion = 41, SimpleNamespace(seq=1)
    d.gen, d.canceling, d.feedback_count, d.goal = 7, False, 0, True
    inbox = Inbox()
    inbox.put(d._robot, object(), 110_999_999)
    inbox.put(d._decision, SimpleNamespace(run_id=41, seq=2), 114_999_999)
    feedback = SimpleNamespace(feedback=SimpleNamespace(distance_to_goal=1., speed=.5))
    inbox.put(d._feedback, 7, feedback, 120_999_999)
    inbox.drain()
    assert (d.observed, d.decision_received_ns, d.last_feedback) == (110, 114_999_999, 120)


def test_bad_delivery_closes_admission_without_applying_subsequent_updates():
    inbox = Inbox()
    inbox.put(int, "fault")
    inbox.put(pytest.fail, "applied after failure")
    assert inbox.drain() == 0 and inbox.failure == "ValueError"

# SPDX-License-Identifier: Apache-2.0
"""M17 offline executor fixtures. No ROS graph or wall-clock sleeps."""
from collections import deque

import pytest

from hn_patrol.velocity_lease import VelocityLease
from state_service import PROFILE, top_up
from test_velocity_lease import SPEED, decision


class Executor:
    """One pending item or an empty return per nonblocking poll."""

    def __init__(self, *pending, cost_ns=50_000):
        self.pending = deque(pending)
        self.cost = cost_ns
        self.now = 1_020_000_000
        self.calls = 0

    def poll(self):
        self.calls += 1
        self.now += self.cost
        if self.pending:
            self.pending.popleft()()

    def service(self, prior):
        return top_up(self.poll, prior, clock=lambda: self.now)


@pytest.mark.parametrize("prior,extra", [(0, 6), (1, 5), (5, 1), (6, 0), (12, 0)])
def test_attempts_bounded_even_on_empty_queue_and_frozen_clock(prior, extra):
    executor = Executor(cost_ns=0)
    row = executor.service(prior)
    assert PROFILE == dict(min_spins=6, budget_ns=1_000_000)
    assert executor.calls == extra
    assert row == dict(prior=prior, polls=extra, start_ns=executor.now, end_ns=executor.now,
                       budget_hit=False)


@pytest.mark.parametrize("cost,polls", [(250_000, 4), (400_000, 3), (1_200_000, 1)])
def test_no_extra_poll_after_budget_even_with_backlog(cost, polls):
    processed = []
    executor = Executor(*(lambda i=i: processed.append(i) for i in range(20)), cost_ns=cost)
    row = executor.service(0)
    assert row["budget_hit"] and row["polls"] == polls
    assert row["end_ns"]-row["start_ns"] == cost*polls
    assert processed == list(range(polls)) and len(executor.pending) == 20-polls


def test_late_cycle_processes_queued_stop_and_cannot_revive_retired_generation():
    lease = VelocityLease(41)
    lease.observe(decision(), 1001)
    assert lease.permits(SPEED, 1010, 1019)
    observed = []
    stop = decision(seq=2, issued_ms=1010, active=False, mode=0)
    replay = decision(seq=3, issued_ms=1015)
    executor = Executor(lambda: observed.append("robot"), lambda: observed.append("diag"),
                        lambda: lease.observe(stop, executor.now/1e6),
                        lambda: lease.observe(replay, executor.now/1e6),
                        lambda: observed.append("feedback"), lambda: observed.append("next"))
    row = executor.service(1)
    assert row["polls"] == 5 and not row["budget_hit"]
    assert observed == ["robot", "diag", "feedback"] and len(executor.pending) == 1
    assert lease.retired and not lease.permits(SPEED, 1020, executor.now/1e6)


def test_polling_cannot_extend_expiring_grant_or_make_old_source_fresh():
    lease = VelocityLease(41)
    msg = decision(expires_ms=1021)
    last = []
    executor = Executor(lambda: lease.observe(msg, executor.now/1e6),
                        lambda: last.append(msg.issued_ms), cost_ns=250_000)
    row = executor.service(0)
    assert row["budget_hit"] and last == [1000]
    assert lease.issued == 1000 and lease.expires == executor.now/1e6 == 1021
    assert not lease.permits(SPEED, 1020.5, executor.now/1e6)
    # A different receiver seeing its first decision cannot re-date it either.
    fresh = VelocityLease(41)
    old = decision(issued_ms=900, expires_ms=980)
    queued = Executor(lambda: fresh.observe(old, queued.now/1e6))
    queued.service(1)
    assert old.issued_ms == 900 and queued.now/1e6-old.issued_ms >= 120
    assert fresh.retired and not fresh.permits(SPEED, 1020, queued.now/1e6)


@pytest.mark.parametrize("prior", [-1, 1.5, True])
def test_invalid_prior_fails_before_poll(prior):
    executor = Executor()
    with pytest.raises(ValueError, match="count"):
        executor.service(prior)
    assert executor.calls == 0


def test_faults_are_visible_and_abort_the_batch():
    def broken():
        raise RuntimeError("executor failed")

    executor = Executor(broken)
    with pytest.raises(RuntimeError, match="executor failed"):
        executor.service(0)
    assert executor.calls == 1
    with pytest.raises(ValueError, match="monotonic"):
        Executor(cost_ns=-1).service(1)

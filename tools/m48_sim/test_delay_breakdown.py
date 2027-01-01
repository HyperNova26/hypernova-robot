# SPDX-License-Identifier: Apache-2.0
"""Reproducible SIM timing attribution without wall-clock sleeps or DDS."""
from types import SimpleNamespace

import pytest

from hn_patrol.velocity_lease import sample_after
from route12_timing import Timing, interval_parts


MS = 1_000_000
MOVE = (.45, 0., 0.)
ZERO = (0., 0., 0.)


def tick(start, *, read=1, spin=10, spun=20, serviced=20, end=20):
    def mark(wall, cpu):
        return (start+wall)*MS, cpu*MS

    return dict(deadline_ns=(start+20)*MS, window_ns=(start+read+2)*MS, commit_ns=(start+read+3)*MS,
                marks=dict(begin=mark(0, 0), sample=mark(1, 1), velocity_done=mark(1+read, 2),
                           spin=mark(spin, 5), spun=mark(spun, 7), serviced=mark(serviced, 7),
                           next=mark(end, 7)),
                service=dict(polls=0, budget_hit=False),
                velocity_read=dict(retries=0, pair_retries=0))


def test_only_spin_past_the_deadline_counts_as_late_and_signed_parts_sum_to_the_gap():
    a = tick(1000, spun=26, serviced=27, end=28)
    b = tick(1028, read=7)
    a["service"].update(polls=2, budget_hit=True)
    b["velocity_read"].update(retries=21, pair_retries=1, first_ms=1029, until_ms=1037,
                              elapsed_ms=6.8, consumed=6, first_seq=7)
    timer = Timing()
    for row in (a, b):
        timer.row = row
        timer.finish()
    report = timer.report()
    worst = report["worst_interval"]
    assert worst["ms"] == 34 and worst["from_commit_ms"] == 33
    breakdown = worst["breakdown"]
    parts = breakdown["parts_ms"]
    assert sum(parts.values()) == worst["ms"]
    assert parts == dict(tick_budget=20, spin_overrun=6, work_overrun=0, top_up=1, after_service=1,
                         pre_sample_delta=0, velocity_read_delta=6, to_window_delta=0)
    assert breakdown["before"]["spin"] == dict(wall_ms=16, cpu_ms=2, off_cpu_ms=14)
    assert breakdown["after"]["velocity_read"] == dict(wall_ms=7, cpu_ms=1, off_cpu_ms=6)
    counts = report["intervals"]
    assert counts["distribution"]["tail_retried"] == 1
    assert counts["count"] == counts["over_period"] == counts["top_up_polled"] == counts["top_up_budget_hit"] == 1
    assert counts["velocity_retried"] == counts["aged_retried"] == counts["pair_retried"] == 1
    assert counts["consumed_retried"] == counts["retry_budget_reached"] == 0


def test_late_work_does_not_get_billed_to_spin_and_read_delta_can_shorten_a_gap():
    a = tick(1000, read=8, spin=23, spun=23, serviced=24, end=24)
    b = tick(1024)
    parts = interval_parts(a, b)
    assert parts["work_overrun"] == 3*MS and parts["spin_overrun"] == 0
    assert parts["velocity_read_delta"] == -7*MS
    assert sum(parts.values()) == b["window_ns"]-a["window_ns"] == 17*MS
    timer = Timing()
    timer.interval(a, b)
    assert timer.intervals["work_overrun"] == 1 and timer.intervals["over_period"] == 0
    assert not timer.largest_late_component


def test_intervals_require_a_previous_commit_and_count_exact_two_period_boundary():
    timer = Timing()
    a = tick(1000, spin=40, spun=40, serviced=40, end=40)
    b = tick(1040)
    b["velocity_read"].update(retries=2, first_ms=1041, until_ms=1042, elapsed_ms=1, consumed=6, first_seq=6)
    for row in (dict(tick(920), commit_ns=None), a, b):
        timer.row = row
        timer.finish()
    counts = timer.report()["intervals"]
    assert counts["count"] == counts["at_least_two_periods"] == 1
    assert counts["consumed_retried"] == counts["retry_budget_reached"] == 1
    assert counts["largest_late_component"] == {"work_overrun": 1}


def test_quantile_bins_and_long_intervals_are_bounded_and_separate():
    timer = Timing()
    assert timer.distribution()["lower_ms"] == {}
    for ms in [20]*94 + [27]*4 + [30, 90]:
        timer.interval(tick(1000, end=ms, serviced=ms, spun=ms), tick(1000+ms))
    dist = timer.distribution()
    assert dist["lower_ms"] == {"p50": 20, "p95": 27, "p99": 30}
    assert dist["tail_largest_component"] == {"spin_overrun": 2}
    assert dist["tail_count"] == 2 and dist["tail_retried"] == 0
    assert timer.histogram[-1] == 1 and timer.worst_interval["ms"] == 90


@pytest.mark.parametrize("consumed,seq,age,expires,velocity,retries", [
    (None, 7, 18, 1080, MOVE, 0),   # no previous grant
    (6, 7, 13, 1080, MOVE, 0),     # fresh
    (6, 7, 14, 1080, MOVE, 1),     # late in period
    (7, 7, 2, 1080, MOVE, 1),      # already consumed
    (7, 7, 2, 1043, MOVE, 0),      # no room to wait
    (6, 7, 2, 1080, ZERO, 1),      # compatible pair still in transit
    (7, 7, 2, 1044, MOVE, 1),      # 1 ms left before the 23 ms floor
])
def test_velocity_trace_never_adds_reads_sleeps_or_budget(monkeypatch, consumed, seq, age, expires, velocity, retries):
    def run(trace):
        nav = SimpleNamespace(calls=0)
        sleeps = []

        def read():
            i = nav.calls
            nav.calls += 1
            nav.sampled_decision = dict(seq=seq+i, mode=1, retired=False, velocity=MOVE,
                                        twist=(.4, 0., 0.) if not i and velocity == ZERO else MOVE,
                                        received_ms=1020+i, issued_ms=1020-age)
            return MOVE if i else velocity, 1020+i, 1020-age, expires, 1

        nav.command_with_generation = read
        monkeypatch.setattr("time.sleep", sleeps.append)
        result = sample_after(nav, consumed, trace=trace)
        return result, nav.calls, sleeps

    trace = {}
    actual = run(trace)
    assert actual == run(None)
    assert actual[1:] == (1+retries, [.00025]*retries)
    assert trace["retries"] == retries
    assert trace["pair_retries"] == (1 if velocity == ZERO else 0)
    if consumed is not None:
        assert trace["first_seq"] == seq and trace["last_seq"] == seq+retries
        assert trace["until_ms"] == min(1028, expires-23)
        assert trace["elapsed_ms"] == retries

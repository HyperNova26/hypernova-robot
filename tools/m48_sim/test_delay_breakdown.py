# SPDX-License-Identifier: Apache-2.0
"""Reproducible SIM timing attribution without wall-clock sleeps or DDS."""
from types import SimpleNamespace

import pytest

from hn_patrol.velocity_lease import sample_once
from route12_timing import ObserverGap, Timing, interval_parts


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


@pytest.mark.parametrize("consumed,seq,age,expires,velocity,gap", [
    (None, 7, 18, 1080, MOVE, False),
    (6, 7, 13, 1080, MOVE, False),
    (6, 7, 14, 1080, MOVE, False),
    (7, 7, 2, 1080, MOVE, True),
    (7, 7, 2, 1043, MOVE, True),
    (6, 7, 2, 1080, ZERO, True),
    (7, 7, 2, 1044, MOVE, True),
])
def test_velocity_trace_never_adds_reads_sleeps_or_budget(monkeypatch, consumed, seq, age, expires, velocity, gap):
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
        result = sample_once(nav, consumed, trace=trace)
        return result, nav.calls, sleeps

    trace = {}
    actual = run(trace)
    assert actual == run(None)
    assert actual[1:] == (1, []) and bool(actual[0][1]) == gap
    assert trace["retries"] == trace["pair_retries"] == 0
    assert trace["first_seq"] == seq and trace["first_age_ms"] == age


def paced(release, wake, handoff, *, skipped=0):
    def mark(offset):
        return (release+wake+offset)*MS, offset*MS

    return dict(release_ns=release*MS, deadline_ns=(release+20)*MS, window_ns=mark(handoff+3)[0],
                commit_ns=mark(handoff+4)[0], grant_seq=2, refusal=None, blockers=[],
                receiver=dict(seq=2), patrol=dict(seq=1),
                marks=dict(begin=mark(0), handoff=mark(handoff), graph_done=mark(handoff+1),
                           sample=mark(handoff+1), velocity_done=mark(handoff+2), patrol=mark(8),
                           control_done=mark(9), serviced=mark(9)),
                velocity_read=dict(retries=0, pair_retries=0),
                service=dict(separate=True, late_ns=wake*MS, skipped=skipped, delivered=5, failed=False))


def test_absolute_cadence_has_a_signed_breakdown_without_polling_statistics():
    timer = Timing()
    a = paced(1000, 4, 1, skipped=7)  # Warmup losses are outside this trace.
    b = paced(1060, 1, 3, skipped=9)
    a["marks"]["next"] = b["marks"]["begin"]
    b["service"]["failed"] = True
    for row in (a, b):
        timer.row = row
        timer.finish()
    result = timer.report()
    period = result["worst_interval"]
    assert period["ms"] == 59
    parts = period["breakdown"]["parts_ms"]
    assert sum(parts.values()) == period["ms"]
    assert parts == dict(tick_budget=20, skipped=40, wake_delta=-3, handoff_delta=2,
                         pre_sample_delta=0, velocity_read_delta=0, to_window_delta=0)
    assert period["breakdown"]["after"]["handoff"]["wall_ms"] == 3
    assert result["cadence"] == dict(skipped_slots=2, max_late_ms=4., delivered=10, failed_ticks=1)
    assert result["intervals"]["skipped_slots"] == 2
    assert result["intervals"]["largest_late_component"] == {"skipped": 1}
    assert result["motion_max_ms"]["control_work"] == 9 and result["motion_max_ms"]["graph_check"] == 1
    for item in (result["counts"], result["intervals"], result["motion_max_ms"], period["breakdown"]["before"]):
        assert not any("spin" in k or "top_up" in k for k in item)


def test_grid_offset_and_inbox_cost_can_shorten_an_admission_interval():
    before, after = paced(1000, 2, 4), paced(1020, 1, 1)
    parts = interval_parts(before, after)
    assert parts["skipped"] == 0 and parts["wake_delta"] == -MS and parts["handoff_delta"] == -3*MS
    assert sum(parts.values()) == after["window_ns"]-before["window_ns"] == 16*MS
    timer = Timing()
    timer.begin(1, release_ns=1000*MS, deadline_s=1.02)
    assert timer.row["release_ns"] == 1000*MS and timer.row["deadline_ns"] == 1020*MS


def test_callback_receipt_controls_the_gap_even_when_delivered_later(monkeypatch):
    seen = []

    class Reader:
        gen, run, canceling = 2, 7, False
        motion = SimpleNamespace(seq=1, active=True, mode=1, AUTO=1, generation=2)

        def _decision(self, msg, received_ns):
            seen.append((msg.seq, received_ns))

    gap = ObserverGap()
    d = gap.observer(Reader)()
    world = SimpleNamespace(driver=d, drive=SimpleNamespace(command=MOVE, evidence=dict(grant_seq=1)),
                            timing=SimpleNamespace(counts=dict(commits=50)), steps=123)
    monkeypatch.setattr("route12_timing.time.monotonic_ns", lambda: 1000*MS)
    gap.arm(world)
    monkeypatch.setattr("route12_timing.time.monotonic_ns", lambda: 1100*MS)
    for seq, at in enumerate((999, 1000, 1079, 1080), 2):
        msg = SimpleNamespace(seq=seq, active=True, mode=1, AUTO=1, issued_ms=at, run_id=7, generation=2,
                              twist=SimpleNamespace(linear=SimpleNamespace(x=.45, y=0.)))
        d._decision(msg, received_ns=at*MS)
    assert seen == [(2, 999*MS), (5, 1080*MS)]
    assert gap.skipped == [dict(seq=3, issued_ms=1000, at_ns=1000*MS),
                           dict(seq=4, issued_ms=1079, at_ns=1079*MS)]
    assert gap.owner is None


@pytest.mark.parametrize("failure,gap", [("overflow", ""), (None, "MOTION_INPUT_GAP")])
def test_first_input_stop_survives_history_rollover_without_a_policy_veto(failure, gap):
    timing = Timing()
    driver = SimpleNamespace(motion=SimpleNamespace(seq=23), decision_received_ns=99,
                             patrol=SimpleNamespace(state=dict(phase="HELD", reason="SIM_RESTART_REQUIRED")))
    world = SimpleNamespace(driver=driver, drive=SimpleNamespace(command=ZERO), service={},
                            inbox=SimpleNamespace(failure=failure), nav=SimpleNamespace(sampled_decision=dict(seq=24)),
                            sensors=SimpleNamespace(input_fault=gap, decision=dict(policy={}, window_ns=120)))
    for step in range(1, 72):
        timing.begin(step)
        timing.serviced(world)
    report = timing.report()
    assert report["history"][0]["step"] > 1 and not report["veto"]
    assert report["input_stop"] == dict(step=1, reason=gap or "SIM_RECEIVER_FAULT", failure=failure,
                                        receiver=dict(seq=24), grant_seq=None, applied=ZERO)

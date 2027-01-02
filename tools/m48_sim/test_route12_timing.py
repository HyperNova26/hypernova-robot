# SPDX-License-Identifier: Apache-2.0
"""The timing recorder must preserve the safety boundary and identify its limiting input."""
import gc
from types import SimpleNamespace as Fields

import pytest

from hn_patrol.control import motion_budget
from route12_timing import ObserverGap, Timing, budget, reproduced

NOW = 1000_000_001
STAMPS = (997, 990, 938)


@pytest.mark.parametrize("source", ["receiver", "patrol", "operator", "manual"])
@pytest.mark.parametrize("expires", [1000, 1023, 1024])
def test_deadline_rounds_down_before_the_23_ms_cutoff(source, expires):
    deadlines = dict(receiver=1078, patrol=1040, operator=2000, manual=None)
    deadlines[source] = expires
    actual = motion_budget(NOW, STAMPS, lease_ms=deadlines["receiver"], operator_ms=deadlines["operator"],
                           motion_ms=deadlines["patrol"], manual_ms=deadlines["manual"])
    record = budget(NOW, STAMPS, deadlines, True)
    assert actual == (expires, 23 if expires == 1024 else 0)
    assert record["remaining_ms"][source] == expires - 1001
    assert record["blockers"] == ([] if actual[1] else [source])


def test_multiple_short_clocks_and_unchecked_observation_are_distinct():
    deadlines = dict(receiver=1010, patrol=1010, operator=2000, manual=None)
    record = budget(NOW, (900, 1001, 901), deadlines, None)
    assert record["blockers"] == ["receiver", "patrol", "robot_window", "assessment_window"]
    assert budget(NOW, STAMPS, dict(receiver=1078), False)["blockers"] == ["unsafe_observation"]


@pytest.mark.parametrize("change", [
    dict(active=False), dict(run_id=5), dict(generation=3), dict(mode=2), dict(speed=0), dict(speed=-.1),
    dict(canceling=True), dict(timeout=True),
])
def test_probe_only_drops_same_owner_forward_observations(monkeypatch, change):
    delivered = []

    class Observer:
        motion, gen, canceling = Fields(seq=30), 2, False

        def _decision(self, msg):
            delivered.append(msg.seq)

    monkeypatch.setattr("route12_timing.time.monotonic_ns", lambda: NOW)
    gap = ObserverGap()
    gap.owner, gap.until_ns = (4, 2), NOW+1
    d = gap.observer(Observer)()
    v = Fields(linear=Fields(x=.4, y=0.))
    msg = Fields(seq=31, issued_ms=995, mode=1, AUTO=1, run_id=4, generation=2, active=True, twist=v)
    d._decision(msg)
    assert not delivered and gap.skipped[0]["seq"] == 31
    v.linear.x = change.get("speed", .4)
    d.canceling = change.get("canceling", False)
    if change.get("timeout"):
        gap.until_ns = NOW
    d._decision(Fields(**dict(vars(msg), **change, seq=32)))
    assert delivered == [32] and gap.owner is None


def test_history_is_bounded_and_committed_interval_includes_next_sample_wait():
    trace = Timing()
    for step in range(1, 101):
        trace.begin(step)
        start = step*20_000_000
        trace.row.update(window_ns=start + (7_000_000 if step == 3 else 0), commit_ns=start+8_000_000)
    report = trace.report()
    assert len(report["history"]) == 64 and report["history"][0]["step"] == 37
    interval = report["worst_interval"]
    assert (interval["ms"], interval["from_commit_ms"], interval["before"]["step"]) == (27, 19, 2)


def test_input_stop_keeps_the_failed_sample_through_a_long_shutdown():
    trace = Timing()
    for step in range(1, 187):
        trace.begin(step)
        trace.row.update(window_ns=step*20_000_000, commit_ns=None)
        if step == 71:
            trace.input_stop = dict(step=step, reason="MOTION_INPUT_GAP")
    report = trace.report()
    assert not report["veto"] and len(report["input_history"]) == 64
    assert report["input_history"][-1]["step"] == report["input_stop"]["step"] == 71
    assert report["history"][-1]["step"] == 186


def test_gc_observer_is_removed_even_on_failed_run():
    trace = Timing()
    before = gc.callbacks.copy()
    with pytest.raises(RuntimeError, match="stop"):
        with trace:
            trace.begin(1)
            trace.row.update(window_ns=NOW, commit_ns=None)
            gc.collect()
            raise RuntimeError("stop")
    assert gc.callbacks == before
    start, end, generation = trace.report()["history"][0]["collections"][-1]
    assert start <= end and generation == 2


def test_handoff_cost_only_counts_collections_overlapping_the_sample():
    trace = Timing()
    trace.begin(1)
    trace.row.update(window_ns=NOW, commit_ns=None,
                     collections=[(10, 30, 1), (90, 110, 2), (120, 130, 0)])
    trace.row["marks"].update(record=(20, 0), record_done=(100, 0))
    trace.begin(2)
    trace.row.update(window_ns=NOW+20_000_000, commit_ns=None)
    assert trace.report()["recording"] == dict(samples=1, peak_ms=80/1e6, total_ms=80/1e6, gc_overlap_ms=20/1e6)


def test_same_reason_or_zero_command_alone_is_insufficient():
    p = dict(seq=300, run_id=4, mode=1, generation=2)
    r = dict(p, seq=303, retired=False, velocity=[.45, 0, 0], twist=[.45, 0, 0], issued_ms=997, received_ms=998.)
    row = dict(step=292, window_ns=NOW, patrol=p, receiver=r, sample_ms=999., motion_ttl_ms=0,
               grant_seq=None, commit_ns=None, applied=[0, 0, 0], reason="MOTION_LEASE_EXPIRED",
               source_ms=STAMPS, safe=None, limit_ms=1015, phase="HELD",
               **budget(NOW, STAMPS, dict(receiver=1077, patrol=1015, operator=2000, manual=None), None))
    prior = dict(step=291, grant_seq=302, applied=[.45, 0, 0])
    report = dict(veto=True, armed_step=288, skipped=[dict(seq=303, at_ns=NOW-1)],
                  counts=dict(commits=54), history=[prior, row])
    result = dict(held_steps=151, post_hold_motion=0, resume_denied="SIM_RESTART_REQUIRED",
                  stop_confirmed=True, passed=False)
    assert reproduced(report, result)
    for changed in (dict(stop_confirmed=False), dict(post_hold_motion=1), dict(resume_denied=None), dict(passed=True)):
        assert not reproduced(report, dict(result, **changed))
    for changed in (dict(blockers=["operator"]), dict(receiver=dict(r, seq=300)), dict(grant_seq=303),
                    dict(applied=[.1, 0., 0.]), dict(reason="LOCALIZATION_LOST"), dict(limit_ms=1077),
                    dict(deadlines_ms=dict(row["deadlines_ms"], operator=1010)), dict(phase="NAV")):
        assert not reproduced(dict(report, history=[prior, dict(row, **changed)]), result)

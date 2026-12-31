# SPDX-License-Identifier: Apache-2.0
"""M32 offline corruption tests. No ROS graph, device, or MuJoCo assets."""
import pytest

from m32_audit import Pack, check_charge, handoff


@pytest.fixture
def auto():
    return dict(intent=dict(run="r1", attempt=1, generation=1, phase="NAV", queue="ARMED", connected=True,
                            goal="g", selected="g", canceling=False, deadline_ms=300),
                applied=[.45, 0., .05], authorized=[.45, 0., .05], manual=0, generation=1,
                lease=[100, 98, 160], source_ms=[98, 98, 96], window_ns=101_000_000, limit_ms=147, ttl_ms=40,
                charging=False, docked=False, charge_id=None, terminal=False)


READY = dict(ready=True, latched=False, reason="", speed_scale=1.)
OWNERS = {1: (["g", "r1", 1], "W1")}


def test_approved_auto_and_manual_are_distinct(auto):
    seen = {}
    handoff(auto, READY, OWNERS, seen, 1, 2)
    assert seen == {1: ("g", 1)}
    auto["intent"].update(generation=2, phase="HELD", queue="HELD", selected=None, goal=None)
    auto.update(generation=2, manual=2, manual_until_ms=147, applied=[.45, 0., 0.], authorized=[.45, 0., 0.],
                manual_candidate=[.45, 0., 0.])
    handoff(auto, READY, OWNERS, seen, 1, 2)
    assert seen == {1: ("g", 1)}
    for edit in (dict(manual=0), dict(manual=1), dict(manual_until_ms=146),
                 dict(manual_candidate=[0., 0., 0.]), dict(applied=[.45, 0., .01])):
        with pytest.raises(ValueError):
            handoff(dict(auto, **edit), READY, OWNERS, seen, 1, 2)


@pytest.mark.parametrize("edit", [dict(charging=True), dict(docked=True), dict(charge_id=3),
                                  dict(terminal=True), dict(ttl_ms=39), dict(limit_ms=161),
                                  dict(source_ms=[102, 99, 96]), dict(lease=[100, 98, 99])])
def test_reject_invalid_handoff(auto, edit):
    with pytest.raises(ValueError):
        handoff(dict(auto, **edit), READY, OWNERS, {}, 1, None)


def test_generation_does_not_transfer_between_runs(auto):
    auto["intent"]["run"] = "r2"
    with pytest.raises(ValueError, match="unapproved goal"):
        handoff(auto, READY, OWNERS, {}, 1, None)


def current(stall):
    return dict(step=1, intent=dict(run="b", phase="CHARGING"), charge_id=3, docked=True, charging=True,
                applied=[0., 0., 0.], twist=[0., 0., 0.], physics=dict(stopped=True), soc=.109 if stall else .119)


@pytest.mark.parametrize("stall", [False, True])
def test_current_requires_actual_separation_before_departure(stall):
    pack = Pack("stall" if stall else "complete", ["a", "b"], 3)
    row = current(stall)
    pack.tick(row, None, .1)
    assert pack.charged == 1 and not pack.separated
    row.update(charging=False, docked=False)
    pack.tick(row, None, .1)
    row.update(applied=[.45, 0., 0.], charge_id=None)
    if stall:
        with pytest.raises(ValueError, match="departure"):
            pack.tick(row, None, .1)
    else:
        pack.tick(row, None, .1)


@pytest.mark.parametrize("edit,distance", [(dict(soc=.109), .1), (dict(docked=False), .1),
                                           (dict(physics=dict(stopped=False)), .1), ({}, .201),
                                           (dict(charge_id=4), .1), (dict(applied=[.1, 0., 0.]), .1)])
def test_reject_false_pack_evidence(edit, distance):
    with pytest.raises(ValueError):
        Pack("complete", ["a", "b"], 3).tick(dict(current(False), **edit), None, distance)


def test_charge_estimate_includes_return_inspection_and_reserve():
    charge = dict(kind="PRE", item_id=3, pack="sim-6s", initial_soc=.104, required_soc=.106,
                  created_at=1., docked_at=2., started_at=3., ended_at=4., separated_at=5., final_soc=.15)
    report = dict(charges=[charge], run=dict(started_at=1.),
                  segments=[dict(path=[[0., 0.], [1., 0.]], inspect=True),
                            dict(path=[[1., 0.], [0., 0.]], inspect=False)],
                  events=[dict(kind="CHARGE_INSERTED"), dict(kind="GOAL", at=6.), dict(kind="GOAL", at=7.)])
    assert check_charge(report, False) == 3
    charge["required_soc"] = .104
    with pytest.raises(ValueError, match="charge plan"):
        check_charge(report, False)


@pytest.mark.parametrize("case", ["mid", "blocked"])
def test_drop_timing_and_station_availability(case):
    pack = Pack(case, ["a"], 3 if case == "mid" else None)
    row = dict(step=10, applied=[.45, 0., 0.], intent=dict(run="a", phase="NAV"), docked=False,
               charging=False, charge_id=None, twist=[0., 0., 0.], soc=.55)
    pack.tick(row, None, .1)
    drop = dict(row, step=85, injected_soc=.103, station_available=case == "mid", soc=.103)
    with pytest.raises(ValueError, match="SOC injection"):
        pack.tick(dict(drop, step=84), row, .3)
    pack.tick(drop, row, .3)
    with pytest.raises(ValueError, match="availability"):
        pack.tick(dict(row, step=86, soc=.103, station_available=case != "mid"), drop, .3)


def test_report_must_use_published_battery_samples():
    pack = Pack("crc", ["a"], None)
    pack.tick(dict(step=1, applied=[0., 0., 0.], intent=dict(run="a", phase="NAV"), docked=False,
                   charging=False, charge_id=None, twist=[0., 0., 0.], soc=.55), None, .1)
    measured, = pack.published
    report = dict(run=dict(id="a", initial_soc=measured, final_soc=None, status="HELD"),
                  visits=[], samples=[dict(soc=measured)], charges=[])
    pack.check_reports([report])
    report["samples"][0]["soc"] = .6
    with pytest.raises(ValueError, match="unpublished"):
        pack.check_reports([report])


def test_stalled_job_stays_held_without_reclosing_contact():
    pack = Pack("stall", ["a", "b"], 3)
    row = current(True)
    pack.tick(row, None, .1)
    held = dict(row, step=2, intent=dict(phase="HELD", run="b"), charging=False, docked=False)
    pack.tick(held, row, .1)
    pack.tick(dict(held, step=3), held, .1)
    assert pack.separated
    with pytest.raises(ValueError, match="charge"):
        pack.tick(dict(held, step=4, docked=True), held, .1)

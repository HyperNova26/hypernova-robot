# SPDX-License-Identifier: Apache-2.0
"""Corrupt individual 50 Hz observations without needing a live ROS graph."""
from types import SimpleNamespace

import pytest

from m24_audit import check_charge, check_ticks


@pytest.fixture
def trial():
    campus = SimpleNamespace(station=(0., 0.), free=lambda *_: True, _clear=lambda *_: True)
    nav = dict(kind="NAV2", detail=dict(generation=1, identity=["goal", "run", 1], event="FollowPath"))
    report = dict(run=dict(id="run"), events=[nav], visits=[])
    result = dict(case="handoff", reports=[report], interruptions=[dict(generation=2)])
    auto = dict(step=1, graph=79, blocked="", generation=1, applied=1, run_id="run", lease=[100, 80, 160],
                velocity=[.45, 0., 0.], owner=True, canceling=False, docked=False, charging=False,
                charge_id=None, deadline_ms=1500, manual=0, phase="NAV", queue_state="ARMED", goal="goal",
                xy=[.009, 0.], yaw=0., soc=.549982, stopped=False)
    manual = dict(auto, step=2, lease=[120, 110, 190], generation=2, applied=2, manual=2, manual_until_ms=300,
                  goal=None, phase="HELD", queue_state="HELD", xy=[.018, 0.], soc=.549964)
    stopped = dict(manual, step=3, manual=0, lease=[140, 110, 190], velocity=[0., 0., 0.], stopped=True)
    return [auto, manual, stopped], campus, result


def test_audit_tracks_both_control_sources(trial):
    audit = check_ticks(*trial)
    assert audit["distance_m"] == pytest.approx(.018)
    assert audit["manual_steps"] == {2: 1}


@pytest.mark.parametrize("idx,change", [
    (0, {"goal": "other"}), (0, {"docked": True}), (0, {"charging": True}), (0, {"charge_id": 3}),
    (0, {"canceling": True}), (0, {"deadline_ms": 100}), (0, {"lease": [100, 101, 181]}),
    (1, {"owner": False}), (1, {"generation": 3}), (1, {"manual_until_ms": 120}),
    (1, {"lease": [120, 40, 120]}), (1, {"graph": 80}), (1, {"queue_state": "ARMED"}),
    (1, {"xy": [.1, 0.]}), (1, {"yaw": .1}), (1, {"soc": .55}), (1, {"step": 3}),
    (2, {"lease": [119, 110, 190]}), (2, {"generation": 1}), (2, {"stopped": False}),
])
def test_audit_rejects_tampering(trial, idx, change):
    trial[0][idx].update(change)
    with pytest.raises(ValueError):
        check_ticks(*trial)


def test_audit_rejects_crossing_a_forbidden_cell(trial):
    trial[1]._clear = lambda *_: False
    with pytest.raises(ValueError, match="map exclusion"):
        check_ticks(*trial)


@pytest.mark.parametrize("stall", [False, True])
def test_departure_requires_charge_and_detachment(stall):
    charge = dict(kind="PRE", pack="sim-6s", initial_soc=.101, required_soc=.104,
                  created_at=1., docked_at=2., started_at=3., ended_at=8., separated_at=9.,
                  final_soc=.101 if stall else .11)
    report = dict(charges=[charge], run=dict(started_at=0., reason="CHARGE_STALLED" if stall else ""),
                  segments=[dict(path=[[0., 0.], [1., 0.]], inspect=True)], visits=[],
                  events=[dict(kind="CHARGE_INSERTED")])
    if stall:
        report["events"].append(dict(kind="CHARGE_RELEASED_HELD"))
    else:
        report["events"].extend(dict(kind="GOAL", at=t) for t in (10., 11., 12.))
    assert check_charge(report, stall) == charge
    if stall:
        report["events"].insert(1, dict(kind="GOAL", at=10.))
    else:
        charge["separated_at"] = 10.
    with pytest.raises(ValueError):
        check_charge(report, stall)

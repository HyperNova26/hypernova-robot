# SPDX-License-Identifier: Apache-2.0
"""Check SIM control, charging and stop evidence independently of the ROS graph."""
from types import SimpleNamespace
import json

import pytest

from m24_audit import check_charge as check_planar_charge, check_ticks
from m32_audit import Pack, check_charge as check_pack_charge, handoff
from m32_report import EXPECTED, summarize
from m40_stability import arrivals, verify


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
    assert check_planar_charge(report, stall) == charge
    if stall:
        report["events"].insert(1, dict(kind="GOAL", at=10.))
    else:
        charge["separated_at"] = 10.
    with pytest.raises(ValueError):
        check_planar_charge(report, stall)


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
    assert check_pack_charge(report, False) == 3
    charge["required_soc"] = .104
    with pytest.raises(ValueError, match="charge plan"):
        check_pack_charge(report, False)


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


@pytest.fixture
def trials(tmp_path):
    for case, reason in EXPECTED.items():
        p = tmp_path/case
        p.mkdir()
        runs = [dict(id=case, status="HELD" if reason else "SUCCEEDED", reason=reason,
                     provenance=dict(code_sha256="code", map_version="map"))]
        if case in ("complete", "stall"):
            runs.insert(0, dict(runs[0], id=case+"1", status="SUCCEEDED", reason=""))
        supported = case != "crc"
        audit = dict(case=case, run_ids=[r["id"] for r in runs], robots=1, simulation_only=True, hardware_approved=False,
                     policy_approved=False, observer=dict(state="SUPPORTED" if supported else "UNSAFE",
                                                         fault_latched=not supported, eligible=supported),
                     wire=dict(go_brake=12, crc_errors=1), metrics=dict(trunk_contact=not supported,
                                                                       supported_stop=supported),
                     fault=reason, outcome=runs[-1]["status"], steps=100, matched_poses=3, endpoint_m=.1)
        trial = dict(case=case, passed=True, reports=[dict(run=r) for r in runs],
                     denied="SIM_RESTART_REQUIRED", denied_after_observation="SIM_RESTART_REQUIRED")
        for key, value in (("bundle", {"build": 1}), ("source", {"source": 1}), ("audit", audit), ("m32", trial)):
            (p/(key+".json")).write_text(json.dumps(value))
    return tmp_path


def test_all_expected_outcomes_do_not_approve_hardware(trials):
    summary = summarize(trials)
    assert summary["runs"] == 9 and summary["supported"] == 6 and summary["F15"] == "FAIL"
    assert summary["hardware_approved"] is summary["policy_approved"] is False


@pytest.mark.parametrize("name,edit", [("bundle", {"build": 2}), ("source", {"source": 2}),
                                      ("audit", {"observer": {"state": "SUPPORTED"}}),
                                      ("audit", {"run_ids": ["other"]}), ("audit", {"hardware_approved": True}),
                                      ("m32", {"denied_after_observation": "accepted"})])
def test_refuse_mixed_or_relabelled_evidence(trials, name, edit):
    p = trials/"crc"/(name+".json")
    p.write_text(json.dumps(dict(json.loads(p.read_text()), **edit)))
    with pytest.raises(ValueError):
        summarize(trials)


def stop():
    tracking = dict(step=10, intent=dict(phase="NAV"), goal_name="HOME", generation=7,
                    dispatched=[[1., 0.], [0., 0.]], truth=[.12, 0., 0.])
    settling = dict(step=11, intent=dict(phase="VERIFY"), truth=[.11, 0., 0.], estimated=[.10, 0., 0.],
                    applied=[0., 0., 0.], stopped=False,
                    physics=dict(fault="", stopped=False, feedback_axes=12))
    final = dict(settling, step=12, stopped=True, physics=dict(settling["physics"], stopped=True))
    return tracking, settling, final


def test_stop_only_counts_on_joint_and_world_confirmation():
    record, = arrivals(stop())
    assert record["name"] == "HOME" and record["held_step"] == 12
    assert record["max_drift_m"] == pytest.approx(.01)


@pytest.mark.parametrize("field,value", [
    ("stopped", False), ("estimated", [.201, 0, 0]), ("truth", [.201, 0, 0]),
    ("truth", [.03, 0, 0]), ("applied", [.01, 0., 0.]),
])
def test_unconfirmed_or_out_of_bounds_visit(field, value):
    rows = stop()
    rows[-1][field] = value
    with pytest.raises(ValueError):
        arrivals(rows)


@pytest.mark.parametrize("field,value", [("stopped", False), ("feedback_axes", 11), ("fault", "INTERLOCK")])
def test_body_evidence_is_mandatory(field, value):
    rows = stop()
    rows[-1]["physics"][field] = value
    with pytest.raises(ValueError):
        arrivals(rows)


def test_transient_settling_excursion_survives_final_recovery():
    rows = stop()
    rows[1]["truth"][1] += .09
    with pytest.raises(ValueError, match="settling"):
        arrivals(rows)


def test_different_builds_cannot_form_a_series(tmp_path):
    for i in (1, 2, 3):
        folder = tmp_path/f"patrol-{i}"
        folder.mkdir()
        (folder/"bundle.json").write_text(str(i))
    with pytest.raises(ValueError, match="build changed"):
        verify(tmp_path)


@pytest.mark.parametrize("reuse", ["guard", "job"])
def test_repeated_records_do_not_count_as_independent_sessions(tmp_path, monkeypatch, reuse):
    import m40_stability

    def replay(folder):
        i = int(folder.name[-1])
        return dict(guard=1 if reuse == "guard" else i, runs=[str(i), "same" if reuse == "job" else f"b{i}"])

    monkeypatch.setattr(m40_stability, "patrol", replay)
    for i in (1, 2, 3):
        folder = tmp_path/f"patrol-{i}"
        folder.mkdir()
        (folder/"bundle.json").write_text("{}")
    with pytest.raises(ValueError, match="reused run identity"):
        verify(tmp_path)

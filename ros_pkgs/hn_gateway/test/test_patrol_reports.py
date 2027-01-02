# SPDX-License-Identifier: Apache-2.0
"""Validate route identity, ownership and inspection evidence against the saved patrol."""
from contextlib import closing
from copy import deepcopy
import json
import sqlite3

import pytest

from hn_patrol.corridor import CorridorPatrol, token
from hn_patrol.engine import Observation, length
from hn_patrol.inspection import classify_panel, evidence_id
from hn_patrol.route import CampusMap
from audits.patrol_reports import HOLDS, _closure, _goals, _ledger, _requests, _review, _terminal, _visits, validate


@pytest.fixture
def campus():
    return CampusMap.synthetic()


def legs(campus):
    return campus.route([dict(name=f"W{i}", x=float(i), y=0., inspect=True) for i in (1, 2)],
                        home=dict(x=0., y=0., original=[[1.5, -.25]]))


@pytest.mark.parametrize("field,value", [
    ("path", [[1., 0.], [2., 0.]]), ("path", [[1., 0.], [1.5, -.6], [2., 0.]]),
    ("run_id", "old"), ("attempt", 2), ("name", "HOME"), ("route_token", "other"),
    ("remaining_m", 0.), ("obstacles", []), ("original", [[0., 0.], [2., 0.]]),
])
def test_recomputed_token_cannot_authorize_changed_detour(campus, field, value):
    route = legs(campus)
    path = [[1., 0.], [1.5, -.20], [2., 0.]]
    obstacles = [[1.5, .60, .10]]
    review = dict(name="W2", index=1, kind="DETOUR", route_token="approved", run_id="run", attempt=1,
                  path=path, original=route[1]["path"], obstacles=obstacles, pose=[1., 0., 0.],
                  map_version=campus.version, remaining_m=length(path) + length(route[-1]["path"]))
    args = (route, obstacles, "run", campus, "approved")
    _review(dict(review, token=token(review)), *args)
    changed = dict(review, **{field: value})
    with pytest.raises(ValueError):
        _review(dict(changed, token=token(changed)), *args)


@pytest.mark.parametrize("change", ["stale", "owner", "duplicate", "cancel", "path", "attempt"])
def test_nav_ownership_is_bound_to_each_goal(campus, change):
    route = legs(campus)
    goal = dict(route[0], kind="PATROL", id="g", run_id="run", attempt=1)
    timeline = [dict(kind="GOAL", detail=dict(goal=goal))]
    for label in ("acquire", "FollowPath", "succeeded"):
        timeline.append(dict(kind="NAV2", detail=dict(event=label, generation=3,
                                                     identity=["g", "run", 1], name="W1")))
    report = dict(events=timeline, segments=route, run=dict(id="run", status="HELD"))
    args = (dict(case="missing"), report, 0, campus)
    owners = {}
    assert _goals(*args, owners, []) == [goal]
    assert owners[3] == dict(run="run", goal="g", name="W1", attempt=1, path=route[0]["path"])
    if change == "stale":
        timeline[2]["detail"]["generation"] = 2
    if change == "owner":
        timeline[-1]["detail"]["identity"][1] = "old"
    if change == "cancel":
        timeline[-1]["detail"]["event"] = "canceled"
    if change == "path":
        goal["path"] = [[0., 0.], [2., 0.]]
    if change == "attempt":
        goal["attempt"] = 2
    with pytest.raises(ValueError):
        _goals(*args, owners if change == "duplicate" else {}, [])


@pytest.mark.parametrize("change", ["result", "completed", "evidence", "unrecorded", "other_goal"])
def test_absent_panel_never_credits_a_visit(campus, change):
    route = legs(campus)
    record = dict(classify_panel(None), run_id="run", attempt=1, waypoint="W1", waypoint_index=0, goal_id="g",
                  pose=[1., 0., 0.], captured_at=None)
    visit = dict(run_id="run", result="UNKNOWN", idx=0, attempt=1, name="W1", goal_id="g",
                 at=100., evidence=evidence_id(record))
    detail = dict(visit, source="SIM", inspection=record, xy=[1., 0.], captured_at=None)
    event = dict(run_id="run", at=100., detail=detail, kind="UNKNOWN")
    report = dict(events=[event], visits=[visit], segments=route, missed=["W1", "W2", "HOME"])
    goals = [dict(id="g", attempt=1, name="W1")]
    _visits(report, goals, True)
    if change == "result":
        visit["result"] = "NORMAL"
    if change == "completed":
        report["missed"].pop(0)
    if change == "evidence":
        record["pose"][0] = 1.5
    if change == "unrecorded":
        report["visits"].clear()
    if change == "other_goal":
        goals[0]["id"] = "new"
    with pytest.raises(ValueError):
        _visits(report, goals, True)


def test_missing_or_incomplete_trial_fails_closed(campus, tmp_path):
    with pytest.raises(ValueError):
        validate({"passed": True}, campus, tmp_path)


@pytest.mark.parametrize("charging", [False, True])
def test_superseding_hold_updates_only_the_active_queue_entry(campus, charging):
    now = 100.
    obs = Observation(*campus.station, soc=.101 if charging else .8)
    with closing(CorridorPatrol(":memory:", campus, clock=lambda: now)) as patrol:
        patrol.tick(obs)
        saved = patrol.command("save", "save", name="P", points=[[1., 0.]])
        patrol.command("approve", "approve", **saved)
        patrol.command("enqueue", "enqueue", route_id=saved["route_id"])
        patrol.command("next", "enqueue", route_id=saved["route_id"], scheduled_at=now+5)
        patrol.command("arm", "arm")
        goal = patrol.tick(obs)
        if charging:
            patrol.command("pause", "pause")
            patrol.command("stop", "stop")
            reason = "STOP"
        else:
            patrol.set_exclusions([[goal["x"], goal["y"], .2]])
            now += 3.05
            assert not patrol.tick(obs)
            reason = "INTERVENTION"
        state = patrol.snapshot()
        active, *other = state["queue"]
        assert active["status"] == "HELD" and active["reason"] == state["reason"] == reason
        assert patrol.report(active["run_id"])["run"]["reason"] == reason
        assert [j["reason"] for j in other] == (["NEEDS_CHARGE", ""] if charging else [""])
        assert other[-1]["status"] == "PENDING"


@pytest.mark.parametrize("case,idx", [("blocked", 1), ("return", 2)])
def test_impassable_leg_cannot_be_credited_as_an_arrival(campus, case, idx):
    route = legs(campus)
    timeline = []

    def emit(kind, **detail):
        timeline.append(dict(id=len(timeline), at=float(len(timeline)), kind=kind, detail=detail))

    for i, leg in enumerate(route[:idx+1]):
        goal = dict(leg, id=f"g{i}", kind="PATROL", run_id="run", attempt=1)
        emit("GOAL", goal=goal)
        owner = dict(generation=i+1, name=goal["name"], identity=[goal["id"], "run", 1])
        emit("NAV2", event="acquire", **owner)
        emit("NAV2", event="FollowPath", **owner)
        if i < idx:
            emit("NAV2", event="succeeded", **owner)
        else:
            emit("EXCLUSIONS", obstacles=[[*goal["path"][-1], .2]])
            emit("REVOKE", goal_id=goal["id"], reason="OBSTACLE")
            emit("WAIT_CLEAR")
            emit("NAV2", event="revoke", **owner)
            emit("NAV2", event="canceled", **owner)
            emit("HELD", reason="INTERVENTION")
    sample = dict(name="wait-clear", phase="WAIT_CLEAR", run_id="run", idx=idx)
    trial = dict(case=case, polls=[sample], samples=[sample])
    report = dict(events=timeline, segments=route, run=dict(id="run", status="HELD"))
    obstacles = _closure(trial, report, campus, "approved")
    arrivals = _goals(trial, report, 0, campus, {}, obstacles)
    assert [g["name"] for g in arrivals] == ["W1", "W2"][:idx]
    timeline[-2]["detail"]["event"] = "succeeded"
    with pytest.raises(ValueError):
        _goals(trial, report, 0, campus, {}, obstacles)
    with pytest.raises(ValueError):
        _closure(trial, report, campus, "approved")


@pytest.mark.parametrize("case", ["missing", "blocked", "return", "stall", "patrol"])
def test_stopped_does_not_authorize_dropping_or_advancing_the_queue(case):
    jobs = [dict(id=i, kind="PATROL", status="PENDING", reason="", run_id=None) for i in (1, 2)]
    report = dict(run=dict(id="run"))
    final = dict(motion_stopped=True, command=[0., 0., 0.], nav=dict(active=False), docked=False, charging=False,
                 reason=HOLDS.get(case, ""), phase="HELD", run_id="run", charge_id=None)
    if case == "patrol":
        final.update(phase="IDLE", run_id=None)
        pending = []
    elif case == "stall":
        final["charge_id"] = 3
        report["charges"] = [dict(item_id=3)]
        pending = [dict(id=3, parent_id=2, kind="CHARGE", run_id="run", status="HELD", reason="CHARGE_STALLED"),
                   dict(jobs[1], status="HELD", run_id="run", reason="NEEDS_CHARGE")]
    else:
        pending = [dict(jobs[0], status="HELD", run_id="run", reason=HOLDS[case]), deepcopy(jobs[1])]
    trial = dict(case=case, queue=jobs, final=final, samples=[final], reports=[report], pending=pending)
    _terminal(trial)
    if case == "patrol":
        pending.append(jobs[1])
    elif case == "stall":
        pending[0]["parent_id"] = 1
    else:
        pending[1]["status"] = "RUNNING"
    with pytest.raises(ValueError):
        _terminal(trial)


@pytest.mark.parametrize("table", ["runs", "events", "visits", "charges"])
def test_operator_report_cannot_hide_an_extra_decision(tmp_path, table):
    report = dict(run=dict(id="r", provenance={}), events=[], visits=[], charges=[])
    trial = dict(reports=[report])
    db = sqlite3.connect(tmp_path/"patrol.db")
    db.executescript("""
        CREATE TABLE runs(id, provenance);
        INSERT INTO runs VALUES('r', '{}');
        CREATE TABLE events(run_id, detail);
        INSERT INTO events VALUES(NULL, '{}');
        CREATE TABLE visits(run_id);
        CREATE TABLE charges(run_id);
    """)
    _ledger(trial, tmp_path)
    columns = "'r','{}'" if table in ("runs", "events") else "'r'"
    db.execute(f"INSERT INTO {table} VALUES({columns})")
    db.commit()
    db.close()
    with pytest.raises(ValueError):
        _ledger(trial, tmp_path)


@pytest.mark.parametrize("change", ["id", "command", "scheduled_at", "approval"])
def test_receipts_are_read_only_and_linked_to_approved_queue(tmp_path, change):
    trial = dict(routes=[], saved=[], queue=[], requests=[], case="missing", reports=[])
    items = []
    for i in (1, 2):
        spec = dict(name=f"P{i}", points=[[i, 0.]])
        saved = dict(route_id=i, token=f"token-{i}")
        trial["routes"].append(spec)
        trial["saved"].append(saved)
        trial["queue"].append(dict(id=i, route_id=i, scheduled_at=100 + 5*i))
        items.extend([("save", spec, saved), ("approve", saved, dict(ok=True))])
    for i in (1, 2):
        items.append(("enqueue", dict(route_id=i, scheduled_at=100+5*i, expected_queue_version=i-1), dict(item_id=i)))
    items.append(("arm", dict(expected_queue_version=2, run_id=None), dict(ok=True)))
    db = sqlite3.connect(tmp_path/"patrol.db")
    db.execute("CREATE TABLE requests(id,body,result)")
    for idx, (action, params, result) in enumerate(items):
        db.execute("INSERT INTO requests VALUES(?,?,?)", [str(idx), json.dumps([action, params]), json.dumps(result)])
        trial["requests"].append(dict(request_id=str(idx), action=action, params=deepcopy(params)))
    db.commit()
    db.close()
    _requests(trial, tmp_path)
    if change == "id":
        trial["requests"][0]["request_id"] = "1"
    if change == "command":
        trial["requests"][0]["action"] = "delete"
    if change == "scheduled_at":
        trial["queue"][0]["scheduled_at"] = 1
    if change == "approval":
        trial["saved"][1]["token"] = "old"
    with pytest.raises(ValueError):
        _requests(trial, tmp_path)


def test_precharge_restart_requires_explicit_stationary_retry_at_dock(tmp_path, campus):
    from dataclasses import replace

    obs = Observation(*campus.station, soc=.101)
    path = tmp_path/"charge.db"
    with closing(CorridorPatrol(path, campus)) as p:
        p.tick(obs)
        saved = p.command("save", "save", name="P", points=[[1., 0.]])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        assert p.tick(obs) is None
        charge = p.state["charge_id"]
        assert charge and not p.state["started"]
    with closing(CorridorPatrol(path, campus)) as p:
        for unsafe in (replace(obs, connected=False), replace(obs, x=.5), replace(obs, stopped=False),
                       replace(obs, docked=True), replace(obs, charging=True), replace(obs, pack="other")):
            assert p.tick(unsafe) is None
            with pytest.raises(ValueError):
                p.command("retry", "resume")
            assert p.state["phase"] == "HELD" and p.state["review_kind"] == "CHARGE_RETRY"
        assert p.tick(obs) is None and p.state["reason"] == "RESTART"
        p.command("retry", "resume")
        assert p.tick(obs) is None and p.state["phase"] == "DOCK"
        assert p.state["charge_id"] == charge and p.state["attempt"] == 2

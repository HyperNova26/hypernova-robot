# SPDX-License-Identifier: Apache-2.0
"""Acceptance regressions for one queue, one robot and the virtual charger."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
import math

import pytest

from hn_patrol.energy import Energy, decision
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


@pytest.fixture
def system():
    p = Patrol(":memory:", CampusMap.synthetic(), clock=lambda: 1800000000.)
    sim = Simulator(p)
    sim.seed_demo()
    yield p, sim
    p.close()


def start(p, route_id=1):
    item = p.command("enqueue", "enqueue", route_id=route_id)
    p.command("arm", "arm")
    return item["item_id"]


def until(sim, check, seconds=60):
    for _ in range(seconds*10):
        sim.step(.1)
        if check(sim.patrol.state):
            return
    pytest.fail(str(sim.patrol.state))


def identity(g):
    return g["id"], g["run_id"], g["attempt"]


def test_live_trajectory_is_bounded_incremental_and_run_scoped(system):
    p, _ = system
    p.db.executemany("INSERT INTO runs(id) VALUES(?)", [("first",), ("second",)])
    insert = "INSERT INTO samples(run_id,x,y) VALUES(?,?,?)"
    p.db.executemany(insert, (("first", i, -i) for i in range(2010)))
    p.state["run_id"] = "first"
    first = p.snapshot()["trajectory"]
    assert json.loads(json.dumps(first)) == [[i, -i] for i in range(10, 2010)]
    first.pop()
    current = p.snapshot()["trajectory"]
    assert len(current) == 2000 and current[0] is first[0]
    with pytest.raises(TypeError):
        current[0][1] = 2
    with pytest.raises(InterruptedError):
        with p.transaction():
            p.write(insert, "first", 9999, 0)
            assert p.snapshot()["trajectory"][-1] == (9999, 0)
            raise InterruptedError
    assert p.snapshot()["trajectory"] == current
    p.write(insert, "first", 2010, -2010)
    updated = p.snapshot()["trajectory"]
    assert len(updated) == 2000 and updated[0] is current[1] and updated[-1] == (2010, -2010)
    assert current[-1] == (2009, -2009)
    p.write(insert, "second", 1, 2)
    p.state["run_id"] = "second"
    assert p.snapshot()["trajectory"] == [(1, 2)]
    p.state["run_id"] = None
    assert p.snapshot()["trajectory"] == []
    p.state["run_id"] = "first"
    assert p.snapshot()["trajectory"] == updated


@pytest.mark.parametrize("soc,need,back,full,expected", [
    (.60, .50, .05, .50, "CONTINUE"), (.59, .50, .05, .50, "CHARGE"),
    (.14, .50, .05, .50, "INTERVENTION"), (.59, .50, .05, .91, "TOO_LONG"),
    (None, .50, .05, .50, "ENERGY_UNKNOWN"), (.70, math.inf, .05, .50, "ENERGY_UNKNOWN"),
    (.01, .50, 0., .50, "CHARGE"),
])
def test_reserve(soc, need, back, full, expected):
    assert decision(soc, need, back, full) == expected


def test_concurrent_requests_and_version(system):
    p, sim = system
    with ThreadPoolExecutor(8) as pool:
        results = list(pool.map(lambda _: p.command("same", "enqueue", route_id=1), range(40)))
    assert len(p.snapshot()["queue"]) == 1 and all(r == results[0] for r in results)
    with pytest.raises(ValueError, match="REQUEST_CONFLICT"):
        p.command("same", "enqueue", route_id=2)
    with pytest.raises(ValueError, match="QUEUE_VERSION"):
        p.command("late", "enqueue", route_id=1, expected_queue_version=0)
    p.command("arm", "arm")
    sim.step(.1)
    with pytest.raises(ValueError, match="RUN_CHANGED"):
        p.command("old", "pause", run_id="obsolete")
    with pytest.raises(ValueError, match="PENDING_ONLY"):
        p.command("bad", "reorder", ids=[results[0]["item_id"]])


def test_order_due_kst_and_repeat_cancellation(system):
    p, sim = system
    future = p.command("later", "enqueue", route_id=1, scheduled_at=sim.now + 1000)["item_id"]
    first = p.command("first", "enqueue", route_id=1)["item_id"]
    second = p.command("second", "enqueue", route_id=2)["item_id"]
    p.command("reorder", "reorder", ids=[future, second, first])
    sid = p.command("repeat", "schedule", route_id=1, weekdays=list(range(7)),
                    scheduled_at=sim.now + .1)["schedule_id"]
    p.command("arm", "arm")
    sim.step(.2)
    assert p.state["item"] == second
    for _ in range(5):
        sim.step(0)
    assert len(p.snapshot()["queue"]) == 4
    p.command("cancel", "unschedule", schedule_id=sid)
    assert [q["id"] for q in p.snapshot()["queue"]] == [second, first, future]
    p.command("cancel-first", "cancel", item_id=first)
    until(sim, lambda s: s["phase"] == "IDLE")
    sim.step(.2)
    assert p.state["reason"] == "SCHEDULED" and not p.state["goal"]


def test_revision_and_original_history(system):
    p, sim = system
    start(p)
    sim.step(.1)
    with pytest.raises(ValueError, match="ACTIVE_REVISION"):
        p.command("deletion", "delete", route_id=1)
    until(sim, lambda s: s["phase"] == "IDLE")
    run = p.snapshot()["runs"][0]
    p.command("later", "enqueue", route_id=1)
    new = p.command("edited", "save", name="R2", route_id=1, points=[[1, 0]])
    assert not p.snapshot()["queue"]
    with pytest.raises(ValueError, match="APPROVAL_REQUIRED"):
        p.command("not-yet", "enqueue", route_id=new["route_id"])
    with pytest.raises(ValueError, match="APPROVAL_TOKEN"):
        p.command("wrong", "approve", route_id=new["route_id"], token="wrong")
    p.command("yes", "approve", **new)
    assert p.snapshot()["routes"][-1]["revision"] == 2
    assert p.report(run["id"])["revision"] == 1
    assert p.report(run["id"])["visits"][-1]["name"] == "HOME"


def test_restart_no_replay_and_missed_schedules(tmp_path):
    path = tmp_path / "machine.db"
    m = CampusMap.synthetic()
    p = Patrol(path, m, clock=lambda: 1800000000.)
    with pytest.raises(BlockingIOError):
        Patrol(path, m)
    sim = Simulator(p)
    sim.seed_demo()
    start(p)
    sim.step(.1)
    old = identity(p.state["goal"])
    p.command("repeat", "schedule", route_id=1, weekdays=list(range(7)), scheduled_at=sim.now+1)
    p.close()
    with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
        Patrol(path, m, mode="SIM")
    p = Patrol(path, m, clock=lambda: sim.now + 2*86400)
    assert p.state["reason"] == "RESTART" and not p.state["goal"]
    assert not p.arrive(*old)
    assert len([e for e in p.events() if e["kind"] == "MISSED"]) == 2
    assert p.tick(Observation(0, 0)) is None
    p.command("resume", "resume")
    g = p.tick(Observation(0, 0))
    assert g["attempt"] == 2 and g["run_id"] == old[1] and g["id"] != old[0]
    p.close()


def test_map_change_blocks_old_plan_and_can_be_edited(system):
    p, sim = system
    start(p)
    p.command("repeat", "schedule", route_id=1, weekdays=list(range(7)), scheduled_at=sim.now+.1)
    p.map.version = "changed"
    sim.step(.2)
    assert p.state["reason"] == "MAP_CHANGED" and not p.snapshot()["schedules"]
    assert not p.snapshot()["routes"][0]["approved"]
    p.command("edited", "save", name="R2", route_id=1, points=[[1, 0]])
    assert not p.snapshot()["queue"]


def test_disk_error_revokes_motion_and_blocks_new_writes(system):
    p, sim = system
    start(p)
    sim.step(.2)
    p.db.execute("PRAGMA query_only=ON")
    sim.step(.2)
    assert p.storage_fault and p.state["reason"] == "STORAGE" and not p.state["goal"]
    assert sim.speed == 0
    with pytest.raises(ValueError, match="STORAGE"):
        p.command("x", "enqueue", route_id=1)


def test_nav_success_requires_pose_stop_and_current_ids(system):
    p, _ = system
    start(p)
    here = Observation(0, 0)
    goal = p.tick(here)
    assert p.arrive(*identity(goal))
    p.tick(replace(here, x=.75, speed=.06))
    assert p.state["phase"] == "VERIFY"
    p.tick(replace(here, x=.3))
    assert p.state["reason"] == "ARRIVAL_MISMATCH"
    p.command("yes", "resume")
    newer = p.tick(replace(here, x=.3))
    assert not p.arrive(*identity(goal))
    p.arrive(*identity(newer))
    p.tick(replace(here, x=.75))
    assert not p.inspect("INCIDENT", "expired", run_id=goal["run_id"], attempt=1, goal_id=goal["id"])
    assert p.inspect("UNKNOWN", "no image", run_id=newer["run_id"], attempt=2, goal_id=newer["id"])
    assert p.state["reason"] == "INSPECTION_UNKNOWN"
    assert p.report(goal["run_id"])["missed"] == ["W1", "W2", "HOME"]


def test_precharge_disconnect_never_auto_resumes(system):
    p, sim = system
    sim.soc = .105
    start(p)
    until(sim, lambda s: s["phase"] == "UNDOCK")
    assert len(p.snapshot()["queue"]) == 2 and p.snapshot()["queue"][0]["kind"] == "CHARGE"
    sim.step(.1, connected=False)
    sim.step(1)
    assert p.state["reason"] == "DISCONNECTED" and not p.state["goal"]
    p.command("resume", "resume")
    until(sim, lambda s: s["phase"] == "IDLE")
    report = p.report(p.snapshot()["runs"][0]["id"])
    assert len(report["charges"]) == 1 and report["charges"][0]["separated_at"]


def test_mid_charge_then_scheduler_waits_for_same_run(system):
    p, sim = system
    start(p)
    until(sim, lambda s: s["idx"] == 1 and s["phase"] == "NAV")
    run = p.state["run_id"]
    p.command("next", "enqueue", route_id=2, scheduled_at=sim.now+.2)
    sim.inject("low_battery")
    until(sim, lambda s: s["queue_state"] == "HELD")
    assert p.state["reason"] == "RESUME_REQUIRED"
    assert p.state["run_id"] == run and p.state["idx"] == 1
    assert p.report(run)["charges"][0]["kind"] == "MID"
    held, pending = p.snapshot()["queue"]
    assert held["status"] == "HELD" and held["reason"] == "RESUME_REQUIRED"
    assert pending["status"] == "PENDING" and not pending["reason"]
    sim.step(2)
    p.command("resume", "resume", run_id=run)
    sim.step(.1)
    assert p.state["goal"]["name"] == "W2"
    until(sim, lambda s: s["run_id"] != run)
    report = p.report(run)
    assert [v["name"] for v in report["visits"]] == ["W1", "W2", "HOME"]
    assert [v["attempt"] for v in report["visits"]] == [1, 2, 2]
    assert not report["missed"] and report["run"]["status"] == "SUCCEEDED"


@pytest.mark.parametrize("fault,reason", [
    ("dock_failure", "DOCK_TIMEOUT"), ("undock_failure", "NOT_SEPARATED"),
    ("charge_stalled", "CHARGE_STALLED"), ("station_unavailable", "INTERVENTION"),
])
def test_fault_during_charge(system, fault, reason):
    p, sim = system
    sim.soc = .105
    sim.inject(fault)
    start(p)
    until(sim, lambda s: s["queue_state"] == "HELD")
    assert p.state["reason"] == reason
    assert p.state["goal"] is None and not sim.speed


def test_stop_during_charge_waits_for_separation(system):
    p, sim = system
    sim.soc = .105
    start(p)
    sim.inject("undock_failure")
    until(sim, lambda s: s["phase"] == "CHARGING")
    p.command("stop1", "stop")
    with pytest.raises(ValueError, match="STOPPING"):
        p.command("resume", "resume")
    with pytest.raises(ValueError, match="STOPPING"):
        p.command("cancel-active", "cancel")
    with pytest.raises(ValueError, match="STOPPING"):
        p.command("cancel-charge", "cancel", item_id=p.state["charge_id"])
    queued = p.command("next", "enqueue", route_id=2)
    p.command("cancel-next", "cancel", **queued)
    sim.step(1)
    assert p.state["phase"] == "STOPPING"
    sim.inject("clear")
    assert p.state["phase"] == "HELD" and not p.state["item"]
    assert p.snapshot()["runs"][0]["status"] == "CANCELED"
    assert p.snapshot()["runs"][0]["reason"] == "STOP"


@pytest.mark.parametrize("fault", ["tilt", "collapse", "stale", "bms", "obstacle", "estop"])
def test_fault_clear_reconnect_never_implies_motion(system, fault):
    p, sim = system
    start(p)
    sim.step(.5)
    old = identity(p.state["goal"])
    sim.inject(fault)
    sim.step(3.2)
    assert p.state["queue_state"] == "HELD" and sim.speed == 0.
    assert not p.arrive(*old)
    sim.inject("clear")
    sim.step(1.)
    assert not p.state["goal"] and not p.state["idx"]
    if fault == "estop":
        with pytest.raises(ValueError, match="WAIT_FOR_SAFE_STOP"):
            p.command("premature", "resume")
        sim.inject("reset_estop")
        assert p.state["queue_state"] == "HELD" and not p.state["goal"]
    p.command("resume", "resume")
    sim.step(.1)
    assert p.state["goal"]["attempt"] == 2


def test_estop_independent_of_other_injections_and_restart(tmp_path):
    db = tmp_path / "estop.db"
    campus = CampusMap.synthetic()
    p = Patrol(db, campus)
    try:
        sim = Simulator(p)
        sim.seed_demo()
        start(p)
        sim.step(.05)
        sim.inject("estop")
        sim.inject("station_unavailable")
        sim.step(.8)
        assert not p.obs.station_available and p.obs.fault == "ESTOP" and p.obs.still
        with pytest.raises(ValueError, match="ESTOP_RESET_BLOCKED"):
            sim.inject("reset_estop")
        for kind in ("clear", "stale", "reset"):
            sim.inject(kind)
            assert sim.snapshot()["robot"]["estop_latched"]
            assert p.obs.fault == "ESTOP" and not p.state["goal"]
            with pytest.raises(ValueError, match="WAIT_FOR_SAFE_STOP"):
                p.command("rejected-" + kind, "resume")
            sim.teleop(0., 0., 0., False)
            assert not sim.teleop(.2, 0., 0., True)
            assert not any(sim.command)
    finally:
        p.close()
    p = Patrol(db, campus)
    try:
        sim = Simulator(p)
        sim.step(.1)
        assert p.obs.fault == "ESTOP" and p.state["queue_state"] == "HELD"
        sim.inject("reset_estop")
        assert not p.obs.block and not p.state["goal"] and not any(sim.command)
        p.command("reapproved", "resume")
        sim.step(.05)
        assert sim.speed > 0 and p.state["attempt"] == 2
    finally:
        p.close()


@pytest.mark.parametrize("route", ["CHARGE", "RETURN", "PATROL"])
def test_obstacle_before_next_goal_cannot_issue_one_tick_of_motion(system, route):
    p, sim = system
    start(p)
    sim.step(.8)
    assert sim.x == pytest.approx(.4)
    if route == "CHARGE":
        sim.inject("low_battery")
        assert p.state["phase"] == "BRAKE"
    elif route == "RETURN":
        p.command("early", "return")
    else:
        p.command("pause", "pause")
        sim.step(.8)
        p.command("resume", "resume")
    last_id = p.events()[-1]["id"]
    sim.inject("obstacle")
    for _ in range(20):
        sim.step(.05)
        assert p.obs.obstacle and p.state["phase"] == "WAIT_CLEAR"
        assert not p.state["goal"] and not any(sim.command)
    assert not [e for e in p.events(last_id) if e["kind"] == "GOAL"]
    sim.inject("clear")
    assert p.state["goal"]["kind"] == route


@pytest.mark.parametrize("delay", [10., 60.])
@pytest.mark.parametrize("tick_first", [False, True])
def test_delayed_inspection_cannot_complete_even_before_next_tick(system, delay, tick_first):
    p, sim = system
    start(p)
    until(sim, lambda s: s["phase"] == "INSPECT")
    g = p.state["last_goal"]
    captured = sim.now
    sim.now += delay
    if tick_first:
        p.tick(p.obs)
    assert not p.inspect("NORMAL", "old-frame", run_id=g["run_id"], attempt=g["attempt"],
                         goal_id=g["id"], captured_at=captured)
    assert p.state["reason"] == "INSPECTION_UNKNOWN" and p.state["idx"] == 0
    report = p.report(g["run_id"])
    assert [v["result"] for v in report["visits"]] == ["UNKNOWN"]
    rejected = [e["detail"] for e in report["events"] if e["kind"] == "INSPECTION_REJECTED"]
    assert len(rejected) == 1 and rejected[0]["reason"] == "INSPECTION_TIMEOUT"
    assert rejected[0]["result"] == "NORMAL" and rejected[0]["captured_at"] == captured


def test_inspection_requires_current_pose_stop_and_capture_time(system, monkeypatch):
    p, sim = system
    start(p)
    until(sim, lambda s: s["phase"] == "INSPECT")
    goal = p.state["last_goal"]
    key = dict(run_id=goal["run_id"], attempt=goal["attempt"], goal_id=goal["id"])
    for invalid in (None, True, math.nan, math.inf, sim.now - .01, sim.now + .01):
        assert not p.inspect("NORMAL", "frame", **key, captured_at=invalid)
    sim.now += .25
    assert not p.inspect("NORMAL", "frame", **key, captured_at=sim.now)
    p.tick(replace(p.obs, speed=.06))
    assert not p.inspect("NORMAL", "frame", **key, captured_at=sim.now)
    p.tick(replace(p.obs, speed=0.))
    with monkeypatch.context() as clock:
        clock.setattr("hn_patrol.engine.time.monotonic", lambda: p._observed_steady + .25)
        assert not p.inspect("NORMAL", "frame", **key, captured_at=sim.now)
    assert not p.report(goal["run_id"])["visits"]
    assert p.inspect("INCIDENT", "new-frame", **key, captured_at=sim.now)
    assert p.state["idx"] == 1


@pytest.mark.parametrize("charging", [True, None])
def test_target_reached_is_not_charge_end(system, charging):
    p, sim = system
    sim.soc = .1001
    start(p)
    until(sim, lambda s: s["phase"] == "UNDOCK")
    run = p.state["run_id"]
    assert sim.charging and sim.docked and p.report(run)["charges"][0]["ended_at"] is None
    for _ in range(55):
        sim.now += .1
        p.tick(replace(p.obs, charging=charging))
    charge = p.report(run)["charges"][0]
    assert p.state["reason"] == "NOT_SEPARATED"
    assert charge["ended_at"] is None and charge["separated_at"] is None
    assert not [e for e in p.events() if e["kind"] == "CHARGE_ENDED"]


def test_current_off_before_detach_has_separate_evidence(system):
    p, sim = system
    sim.soc = .1001
    start(p)
    until(sim, lambda s: s["phase"] == "UNDOCK")
    run = p.state["run_id"]
    sim.now += .1
    p.tick(replace(p.obs, charging=False))
    charge = p.report(run)["charges"][0]
    assert charge["ended_at"] == sim.now and charge["separated_at"] is None
    assert p.state["phase"] == "UNDOCK" and not p.state["goal"]
    sim.step(.2)
    report = p.report(run)
    assert report["charges"][0]["ended_at"] == charge["ended_at"] < report["charges"][0]["separated_at"]
    expected = ["CHARGE_TARGET_REACHED", "CHARGE_END_REQUESTED", "CHARGE_ENDED", "SEPARATED"]
    assert [e["kind"] for e in report["events"] if e["kind"] in expected] == expected


@pytest.mark.parametrize("cancel", [False, True])
def test_charge_current_reappearing_invalidates_end_record(system, cancel):
    p, sim = system
    sim.soc = .1001
    start(p)
    until(sim, lambda s: s["phase"] == "UNDOCK")
    run = p.state["run_id"]
    if cancel:
        p.command("stop", "stop")
    p.tick(replace(p.obs, charging=False))
    assert p.report(run)["charges"][0]["ended_at"] is not None
    sim.now += .1
    assert p.tick(replace(p.obs, charging=True)) is None
    assert p.state["queue_state"] == "HELD"
    assert p.state["phase"] == ("STOPPING" if cancel else "HELD")
    charge = p.report(run)["charges"][0]
    assert charge["ended_at"] is None and charge["separated_at"] is None
    assert [event for event in p.events() if event["kind"] == "CHARGE_RESTARTED"]


def test_stop_before_manual_deviation_no_illegal_rejoin(system):
    p, sim = system
    start(p)
    sim.step(.5)
    p.command("pause", "pause")
    assert not sim.teleop(0, .3, 0, True)
    sim.step(1)
    assert not sim.teleop(0, .3, 0, True)
    sim.teleop(0, 0, 0, False)
    assert sim.teleop(0, .4, 0, True)
    sim.step(1.5)
    sim.teleop(0, 0, 0, False)
    sim.step(1)
    with pytest.raises(ValueError, match="corridor"):
        p.command("resume", "resume")
    assert p.state["queue_state"] == "HELD"


def test_early_return_keeps_other_jobs_held(system):
    p, sim = system
    start(p)
    p.command("second", "enqueue", route_id=2)
    sim.step(.8)
    previous = p.state["goal"]
    p.command("return", "return")
    assert not p.arrive(*identity(previous))
    distance = math.dist(p.obs.xy, p.map.station)
    assert 0 < distance < 1
    assert p.snapshot()["remaining_m"] == pytest.approx(distance)
    assert p.snapshot()["required_soc"] == pytest.approx(.10 + p.energy.cost(distance))
    until(sim, lambda s: s["phase"] == "NAV" and s["remaining_m"] < distance - .05)
    assert p.snapshot()["eta_s"] == pytest.approx(p.snapshot()["remaining_m"] / .5)
    until(sim, lambda s: s["run_id"] is None)
    report = p.report(previous["run_id"])
    assert report["run"]["reason"] == "EARLY_RETURN" and report["missed"] == ["W1", "W2", "HOME"]
    assert len(p.snapshot()["queue"]) == 1 and p.state["queue_state"] == "HELD"


def test_too_long_never_inserts_charger(system):
    p, sim = system
    p.energy = Energy(per_m=.31)
    start(p)
    sim.step(.1)
    assert p.state["reason"] == "TOO_LONG" and not p.state["charge_id"]


def test_v3_sequential_with_charging(nav2_v3):
    p = Patrol(":memory:", CampusMap.load(nav2_v3))
    sim = Simulator(p)
    sim.seed_demo()
    start(p)
    p.command("second", "enqueue", route_id=2)
    until(sim, lambda s: s["phase"] == "IDLE" and not p.pending(sim.now), seconds=700)
    runs = list(reversed(p.snapshot()["runs"]))
    assert len(runs) == 2 and all(r["status"] == "SUCCEEDED" for r in runs)
    short, long = (p.report(r["id"]) for r in runs)
    assert not short["charges"] and len(long["charges"]) == 1
    assert long["charges"][0]["kind"] == "PRE" and long["run"]["final_soc"] >= .1
    assert long["visits"][1]["name"] == "W2" and not long["missed"]
    assert 257 <= long["distance_m"] <= 259
    assert math.dist(long["trajectory"][-1], p.map.station) <= .2
    p.close()


def test_wait_clear_then_stall_and_failed_rejoin(system):
    p, sim = system
    start(p)
    sim.step(.4)
    old = identity(p.state["goal"])
    sim.inject("obstacle")
    assert p.state["phase"] == "WAIT_CLEAR"
    sim.step(.6)
    sim.inject("clear")
    assert p.state["goal"] and identity(p.state["goal"]) != old and not p.arrive(*old)
    sim.now += 5.1
    p.tick(Observation(sim.x, sim.y))
    assert p.state["reason"] == "NO_PROGRESS" and not p.state["goal"]


def test_cancel_cause_of_precharge_cannot_launch(system):
    p, sim = system
    sim.soc = .105
    sid = p.command("sid", "schedule", route_id=1, weekdays=list(range(7)), scheduled_at=sim.now)
    p.command("arm", "arm")
    until(sim, lambda s: s["phase"] == "CHARGING")
    p.command("off", "unschedule", **sid)
    sim.step(.5)
    assert p.state["queue_state"] == "HELD" and not p.snapshot()["queue"]
    assert p.snapshot()["runs"][0]["reason"] == "UNSCHEDULED"
    assert not [e for e in p.events() if e["kind"] == "GOAL"]


def test_route_access_and_report_scoping(system):
    p, sim = system
    other = p.command("custom", "save", name="Custom Home", points=[dict(x=1, y=0, yaw=1.2)], home=[1, 1])
    p.command("approved", "approve", **other)
    start(p, other["route_id"])
    sim.step(.1)
    first = p.state["run_id"]
    p.command("other-job", "enqueue", route_id=1)
    until(sim, lambda s: s["run_id"] and s["run_id"] != first)
    assert [0., 0.] in p.state["goal"]["path"]  # Approved access from custom HOME via station.
    assert all(e["kind"] != "QUEUED" for e in p.report(first)["events"])
    until(sim, lambda s: s["phase"] == "IDLE")


def test_position_veto_is_recorded_even_if_the_current_position_is_free(system):
    p, _ = system
    start(p)
    goal = p.tick(Observation(0, 0))
    assert p.arrive(*identity(goal), success=False, failure_reason="NAV2_POSITION_BLOCKED")
    assert p.tick(Observation(0, 0)) is None
    report = p.report(goal["run_id"])
    assert report["run"]["reason"] == "NAV2_POSITION_BLOCKED"
    assert not report["visits"] and p.state["phase"] == "HELD"


def test_costmap_loss_blocks_departure_but_allows_confirmed_stop(system):
    p, _ = system
    start(p)
    moving = p.tick(Observation(0, 0))
    lost = Observation(0, 0, nav_fault="NAV2_COSTMAP_STALE")
    assert p.tick(lost) is None and p.state["reason"] == lost.nav_fault
    p.command("stop", "stop")
    for bad in (dict(stopped=False), dict(speed=.2), dict(connected=False), dict(fault="STALE"),
                dict(safe=False), dict(soc=None), dict(docked=None), dict(charging=True)):
        assert p.tick(replace(lost, **bad)) is None and p.state["phase"] == "STOPPING"
    assert p.tick(lost) is None and not p.state["item"]
    assert p.report(moving["run_id"])["run"]["status"] == "CANCELED"
    with pytest.raises(ValueError, match="WAIT_FOR_SAFE_STOP"):
        p.command("retry", "arm")


def test_stop_persists_through_restart_and_pack_change(tmp_path):
    db = tmp_path / "run.db"
    m = CampusMap.synthetic()
    p = Patrol(db, m)
    Simulator(p).seed_demo()
    start(p)
    obs = Observation(0, 0)
    p.tick(obs)
    p.tick(replace(obs, pack="other"))
    assert p.state["reason"] == "PACK_CHANGED"
    with pytest.raises(ValueError, match="PACK_CHANGED"):
        p.command("resume", "resume")
    p.command("stop", "stop")
    p.close()
    p = Patrol(db, m)
    assert p.state["phase"] == "STOPPING"
    assert not p.tick(replace(obs, stopped=False, speed=.1)) and p.state["item"]
    assert not p.tick(obs) and not p.state["item"]
    assert p.snapshot()["runs"][0]["status"] == "CANCELED"
    p.close()


@pytest.mark.parametrize("mode", ["REAL", "BENCH", "", None])
def test_other_modes_do_not_create_a_database(tmp_path, mode):
    db = tmp_path / "unexpected.db"
    with pytest.raises(ValueError, match="SIMULATION_ONLY"):
        Patrol(db, CampusMap.synthetic(), mode=mode)
    assert not db.exists()


def _stalled_with_current(system):
    p, sim = system
    sim.soc = .105
    start(p)
    until(sim, lambda s: s["phase"] == "CHARGING")
    run = p.state["run_id"]
    # Model current feedback with no gain at the battery. The ordinary
    # charge_stalled MOCK fixture instead reports no current at all.
    first = replace(p.obs, charging=True, docked=True)
    sim.now += .1
    p.tick(first)
    sim.now += 5.1
    assert p.tick(first) is None and p.state["reason"] == "CHARGE_STALLED"
    charge, patrol = p.snapshot()["queue"]
    assert charge["reason"] == "CHARGE_STALLED" and patrol["reason"] == "NEEDS_CHARGE"
    return p, sim, run


@pytest.mark.parametrize("bad", [
    dict(pack="another"), dict(safe=False), dict(connected=False), dict(soc=None), dict(charging=None),
])
def test_held_charge_records_only_live_same_pack_feedback(system, bad):
    p, sim, run = _stalled_with_current(system)
    off = replace(p.obs, charging=False, docked=False)
    sim.now += .1
    p.tick(replace(off, **bad))
    c, = p.report(run)["charges"]
    assert c["started_at"] and c["ended_at"] is c["separated_at"] is c["final_soc"] is None
    sim.now += .1
    p.tick(replace(off, stopped=False))
    c, = p.report(run)["charges"]
    assert c["ended_at"] == sim.now and c["separated_at"] is None
    for _ in range(3):
        sim.now += .1
        assert p.tick(off) is None
    m = p.report(run)
    c, = m["charges"]
    assert c["ended_at"] < c["separated_at"] < sim.now and c["final_soc"] == off.soc
    assert [e["kind"] for e in m["events"]][-4:] == [
        "CHARGE_END_REQUESTED", "HELD", "CHARGE_ENDED", "CHARGE_RELEASED_HELD"]
    assert m["run"]["status"] == "HELD" and not p.state["goal"]
    assert p.state["queue_state"] == "HELD" and p.state["reason"] == "CHARGE_STALLED"


@pytest.mark.parametrize("signal", [dict(docked=True), dict(charging=True)])
def test_contact_or_current_return_requires_a_new_release_before_retry(system, signal):
    p, sim, run = _stalled_with_current(system)
    off = replace(p.obs, charging=False, docked=False)
    p.tick(off)
    assert p.report(run)["charges"][0]["separated_at"]
    p.tick(replace(off, **signal))
    c, = p.report(run)["charges"]
    assert c["separated_at"] is c["final_soc"] is None
    assert bool(c["ended_at"]) == ("docked" in signal)
    with pytest.raises(ValueError, match="NOT_SEPARATED"):
        p.command("early", "resume")
    sim.now += .1
    p.tick(off)
    p.command("later", "resume")
    c, = p.report(run)["charges"]
    assert all(c[k] is None for k in ("started_at", "docked_at", "ended_at", "separated_at", "final_soc"))
    assert p.state["attempt"] == 2 and p.state["phase"] == "PREPARE"
    # Return from the manually injected observations to the same open contact.
    sim.docked, sim.charging = off.docked, off.charging
    until(sim, lambda s: s["phase"] == "IDLE")
    m = p.report(run)
    assert m["run"]["status"] == "SUCCEEDED" and len(m["charges"]) == 1
    assert [e["kind"] for e in m["events"]].count("SEPARATED") == 1


def test_cancel_charge_cannot_accept_detachment_of_another_pack(system):
    p, sim, run = _stalled_with_current(system)
    p.command("stop", "stop")
    off = replace(p.obs, charging=False, docked=False)
    p.tick(replace(off, pack="wrong"))
    assert p.state["phase"] == "STOPPING" and not p.report(run)["charges"][0]["ended_at"]
    p.tick(off)
    assert p.report(run)["run"]["status"] == "CANCELED"
    assert [e["kind"] for e in p.report(run)["events"]].count("CHARGE_END_REQUESTED") == 1


def test_recontact_while_stopping_invalidates_previous_held_release(system):
    p, sim, run = _stalled_with_current(system)
    off = replace(p.obs, charging=False, docked=False)
    p.tick(off)
    first = p.report(run)["charges"][0]["separated_at"]
    p.command("stop", "stop")
    sim.now += .1
    p.tick(replace(off, docked=True))
    c, = p.report(run)["charges"]
    assert c["ended_at"] and c["separated_at"] is c["final_soc"] is None
    sim.now += .1
    p.tick(replace(off, soc=.103))
    m = p.report(run)
    c, = m["charges"]
    assert c["separated_at"] == sim.now > first
    assert c["final_soc"] == m["run"]["final_soc"] == .103


@pytest.mark.parametrize("signal", [dict(docked=True), dict(charging=True), dict(charging=None)])
def test_retry_rechecks_separation_before_requesting_a_new_dock(system, signal):
    p, sim, run = _stalled_with_current(system)
    off = replace(p.obs, charging=False, docked=False)
    p.tick(off)
    old, = p.report(run)["charges"]
    p.command("retry", "resume")
    sim.now += .1
    assert p.tick(replace(off, **signal)) is None
    assert p.state["phase"] == "HELD" and p.state["reason"] == "NOT_SEPARATED"
    events = p.report(run)["events"]
    assert [e["detail"] for e in events if e["kind"] == "CHARGE_RETRY"] == [dict(previous=old, attempt=2)]
    assert not [e for e in events if e["kind"] == "SEPARATED"]

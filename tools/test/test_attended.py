# SPDX-License-Identifier: Apache-2.0
"""Exercise the public queue API. Only negative tests damage persisted rows."""
from contextlib import closing
import json

import pytest

from hn_patrol.attended import AttendedPatrol
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator
from hn_sim.fixtures.handoff import OPERATOR, field_record
from hn_sim.scenarios.charge import confirm, observe, park, reopen, scenario


@pytest.fixture
def parked(tmp_path):
    path = tmp_path/"queue.sqlite"
    h, _ = park(path, False)
    return path, h


@pytest.fixture
def ready(parked):
    with closing(reopen(*parked)) as p:
        sim = Simulator(p)
        observe(sim)
        yield sim, field_record(parked[1])


def pending(sim, note):
    p = sim.patrol
    confirm(p, "record_charge", note=note)
    for step in ("approve_idle", "approve_queue", "resume_attended"):
        observe(sim)
        confirm(p, step)
    assert p.state["handoff"]["stage"] == "RESUME_PENDING" and not p.state["goal"]


@pytest.mark.parametrize("mid", [False, True])
def test_handoff_retains_visits_and_runs_next_job(tmp_path, mid):
    report = scenario(tmp_path/"queue", mid)
    assert report["completed"] == 2 and report["visits"] == [0, 1, 2]
    assert report["next_index"] == int(mid) and report["missed_schedules"] == 1


def test_cannot_change_environment_or_reuse_same_boot(parked):
    path, h = parked
    with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
        Patrol(path, CampusMap.synthetic())
    with pytest.raises(ValueError, match="SIMULATION_ONLY"):
        AttendedPatrol(path, CampusMap.synthetic(), "REAL", mcu_boot=2)
    with closing(reopen(path, h, 1)) as p:
        sim = Simulator(p)
        observe(sim)
        assert p.state["handoff"]["blocked"] == "BOOT_UNCONFIRMED"
        with pytest.raises(ValueError, match="FRESH_READING_REQUIRED"):
            p.ticket()


@pytest.mark.parametrize("changes", [
    dict(attendant="somebody"), dict(pack="other"), dict(charge_id=3.), dict(run_id="old"),
    dict(supervised=1), dict(current_a=.1), dict(current_a=False), dict(source="SIM_DEVICE"),
    dict(detached=None), dict(drive_isolated=0), dict(permission_revoked=4102444800),
])
def test_bad_record_never_sets_a_charge_timestamp(ready, changes):
    sim, note = ready
    p = sim.patrol
    with pytest.raises(ValueError):
        confirm(p, "record_charge", note=dict(note, **changes))
    assert p.state["charge_id"] and not p.one("SELECT * FROM charges WHERE started_at IS NOT NULL")
    assert p.state["handoff"]["stage"] == "FIELD_REQUIRED"


@pytest.mark.parametrize("changes", [
    dict(charging=None), dict(docked=None), dict(charging=True), dict(docked=True), dict(mcu_boot=1),
    dict(mcu_boot=3), dict(pack="replacement"), dict(robot="different"), dict(board="R7"),
    dict(soc=None), dict(soc=.105), dict(guard_idle=False), dict(power_checked=False), dict(estop=True),
    dict(connected=False), dict(location_valid=False), dict(stopped=False), dict(speed=.2), dict(x=.5),
    dict(control="AUTO"), dict(command=(.1, 0., 0.)), dict(obstacle=True), dict(captured_at=0.),
    dict(captured_at=4102444800.),
])
def test_latest_reading_revokes_pending_drive(ready, changes):
    sim, note = ready
    p = sim.patrol
    pending(sim, note)
    assert not observe(sim, **changes)
    assert p.state["handoff"]["stage"] == "RECONCILED" and p.state["queue_state"] == "HELD"
    assert not observe(sim) and p.state["attempt"] == 1
    with pytest.raises(ValueError, match="APPROVAL_ORDER"):
        confirm(p, "resume_attended", request="another")


@pytest.mark.parametrize("action", ["arm", "return", "resume"])
def test_no_shortcut_even_when_charge_is_closed(ready, action):
    sim, note = ready
    p = sim.patrol
    confirm(p, "record_charge", note=note)
    assert not p.state["charge_id"]
    assert sim.teleop(0., 0., 0., False) and not sim.teleop(.2, 0., 0., True)
    with pytest.raises(ValueError, match="FIELD_REQUIRED"):
        p.command("shortcut", action)
    with pytest.raises(ValueError, match="APPROVAL_ORDER"):
        confirm(p, "approve_queue")
    assert "session" not in p.snapshot()["handoff"]


def test_invalidates_reordered_queue_and_wrong_actor(ready):
    sim, note = ready
    p = sim.patrol
    confirm(p, "record_charge", note=note)
    confirm(p, "approve_idle")
    old = p.ticket()
    with pytest.raises(ValueError, match="OPERATOR_CHANGED"):
        confirm(p, "approve_queue", operator="another")
    p.command("added", "enqueue", route_id=2)
    confirm(p, "approve_idle", request="new")
    with pytest.raises(ValueError, match="TICKET_CHANGED"):
        p.command("old", "approve_queue", operator=OPERATOR, ticket=old)
    confirm(p, "approve_queue")
    assert not observe(sim, dt=.3) and p.state["handoff"]["stage"] == "RECONCILED"


def test_reboot_does_not_restore_approvals_or_reapply_receipts(parked):
    path, h = parked
    with closing(reopen(path, h)) as p:
        sim = Simulator(p)
        observe(sim)
        pending(sim, field_record(h))
        row = p.one("SELECT body FROM requests WHERE id='resume_attended'")
        stale = p.ticket()
    with closing(reopen(path, h, 3)) as p:
        sim = Simulator(p)
        assert not observe(sim)
        action, args = json.loads(row["body"])
        assert p.command(action, action, **args) == {"ok": True}
        assert p.state["handoff"]["stage"] == "RECONCILED"
        with pytest.raises(ValueError, match="TICKET_CHANGED"):
            p.command("reuse", "approve_idle", ticket=stale, operator=OPERATOR)
        assert not observe(sim) and p.state["attempt"] == 1
        assert len(p.report(h["run_id"])["charges"]) == 1


@pytest.mark.parametrize("damage", [
    "UPDATE routes SET approved=0", "UPDATE routes SET revision=revision+1",
    "UPDATE run_routes SET segments='[]'", "UPDATE routes SET map_version='old'",
])
def test_changed_route_rejected_at_final_tick(ready, damage):
    sim, note = ready
    pending(sim, note)
    p = sim.patrol
    p.write(damage)
    assert not observe(sim)
    assert p.state["queue_state"] == "HELD" and p.state["handoff"]["stage"] == "RECONCILED"


def test_charge_and_child_updates_are_atomic(ready):
    sim, note = ready
    p = sim.patrol
    p.write("UPDATE queue_items SET parent_id=NULL WHERE kind='CHARGE'")
    with pytest.raises(ValueError, match="CHARGE_PARENT"):
        confirm(p, "record_charge", note=note)
    assert p.state["charge_id"] and not p.one("SELECT * FROM charges WHERE started_at IS NOT NULL")


def test_stop_with_short_charge_waits_for_proof_and_cannot_resume(ready):
    sim, note = ready
    p = sim.patrol
    observe(sim, soc=.101)
    assert p.state["handoff"]["blocked"] == "CHARGE_SHORT"
    p.command("stop", "stop")
    observe(sim, soc=.101, docked=True)
    assert p.state["phase"] == "STOPPING"
    observe(sim, soc=.101)
    confirm(p, "record_charge", note=note)
    assert not observe(sim, soc=.101) and not p.state["item"]
    assert p.state["queue_state"] == "HELD" and len(p.pending(sim.now)) == 1
    assert p.one("SELECT status FROM runs")["status"] == "CANCELED"
    assert p.one("SELECT status FROM queue_items WHERE kind='CHARGE'")["status"] == "CANCELED"


def test_first_goal_and_device_observation_are_atomic(ready):
    sim, note = ready
    pending(sim, note)
    goal = observe(sim)
    assert goal["attempt"] == 2
    assert not sim.patrol.one("SELECT id FROM events WHERE kind='APPROVAL_REVOKED'")
    assert not observe(sim, estop=True)
    assert sim.patrol.state["queue_state"] == "HELD" and not sim.patrol.state["goal"]


def test_duplicate_sample_does_not_refresh_deadline(ready):
    sim, note = ready
    pending(sim, note)
    p = sim.patrol
    assert not observe(sim, captured_at=p.obs.captured_at)
    assert p.state["handoff"]["blocked"] == "STALE_READING"
    assert not observe(sim) and p.state["handoff"]["stage"] == "RECONCILED"


def test_stop_supersedes_last_approval(ready):
    sim, note = ready
    pending(sim, note)
    p = sim.patrol
    p.command("stop", "stop")
    assert not observe(sim, stopped=False, speed=.3)
    assert p.state["phase"] == "STOPPING" and not p.state["goal"]
    assert not observe(sim) and not p.state["item"]
    assert p.state["queue_state"] == "HELD"


def test_new_pause_while_already_paused_revokes_pending_resume(ready):
    sim, note = ready
    p = sim.patrol
    confirm(p, "record_charge", note=note)
    p.command("pause-first", "pause")
    for action in ("approve_idle", "approve_queue", "resume_attended"):
        confirm(p, action)
    assert p.state["reason"] == "PAUSED"
    p.command("pause-again", "pause")
    assert not observe(sim) and p.state["handoff"]["stage"] == "RECONCILED"
    assert p.state["queue_state"] == "HELD" and p.state["attempt"] == 1


def test_older_healthy_sample_cannot_erase_a_newer_fault(ready):
    sim, _ = ready
    observe(sim, estop=True)
    assert not observe(sim, captured_at=sim.now-.01)
    with pytest.raises(ValueError, match="FRESH_READING_REQUIRED"):
        sim.patrol.ticket()
    observe(sim)
    assert sim.patrol.ticket()["stage"] == "FIELD_REQUIRED"

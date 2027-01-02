# SPDX-License-Identifier: Apache-2.0
"""M6 test-only handoff checks. No robot, data bus or ROS process is used."""
from contextlib import closing
from dataclasses import replace
import json
import sqlite3

import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from hn_sim.fixtures.handoff import (CASES, Reading, Recovery, check_field, field_record, handoff,
                            run_scenarios, scenario)


@pytest.fixture(scope="module")
def results():
    data = run_scenarios()
    json.dumps(data, allow_nan=False)
    assert set(data) == {"handoff_" + case for case in CASES}
    return data


@pytest.mark.parametrize("case", CASES)
def test_isolated_mock_run_and_specific_verdict(results, case):
    entry = results["handoff_" + case]
    assert entry["passed"], entry
    assert entry["mode"] == "MOCK" and entry["hardware_tested"] is False
    assert entry["offline_observation"] is None
    assert entry["missed_recurring"] == 1
    assert len({entry[k] for k in ("item_id", "charge_id", "later_item_id")}) == 3
    if CASES[case]:
        assert entry["observed"] == CASES[case]
        assert entry["next_goal"] is None and entry["queue_state"] == "HELD"
        assert "RESUME" not in entry["approvals"]


@pytest.mark.parametrize("case,kind,visited,next_goal", [
    ("precharge", "PRE", [], "W1"),
    ("midcharge", "MID", ["W1"], "W2"),
])
def test_only_a_new_attempt_can_depart(results, case, kind, visited, next_goal):
    entry = results["handoff_" + case]
    assert entry["kind"] == kind and entry["visited"] == visited
    assert entry["held_checks"] == ["RESTART", "RECONCILED", "ROBOT_IDLE", "QUEUE_CONFIRMED"]
    assert entry["approvals"] == ["RECONCILED", "ROBOT_IDLE", "QUEUE_CONFIRMED", "RESUME"]
    assert entry["queue_state"] == "ARMED" and entry["next_goal"] == next_goal
    assert entry["charge_confirmed"] and entry["final_soc"] >= entry["required_soc"]
    assert entry["field_record"]["attendant"] != entry["operator"]
    assert entry["field_record"]["source"] != entry["post_boot_source"]


def test_full_pack_does_not_replace_attendant_evidence(results):
    for name in ("no_record", "no_end", "current_nonzero", "permit_still_on", "not_detached",
                 "no_manual_permission", "wrong_job", "unattended", "old_bms", "changed_pack"):
        entry = results["handoff_" + name]
        assert not entry["charge_confirmed"] and entry["final_soc"] is None
    complete = results["handoff_no_resume"]
    assert complete["charge_confirmed"] and complete["queue_state"] == "HELD"
    assert complete["held_checks"][-1] == "QUEUE_CONFIRMED"


def test_sqlite_distinguishes_outage_field_log_and_reboot_observation(tmp_path):
    path = tmp_path / "mock.db"
    result = scenario("midcharge", path)
    assert result["passed"]
    note = json.loads(path.with_suffix(".field.json").read_text(encoding="utf-8"))
    db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        run = result["run_id"]
        rows = db.execute("SELECT kind,at,detail FROM events WHERE run_id=? ORDER BY id", (run,)).fetchall()
        stages = [(kind, at, json.loads(data)) for kind, at, data in rows if kind.startswith("MOCK_")]
        assert [e[0] for e in stages] == ["MOCK_HANDOFF", "MOCK_FIELD_IMPORT", "MOCK_RECONCILED",
                                         "MOCK_ROBOT_IDLE", "MOCK_QUEUE_CONFIRMED"]
        assert stages[1][2]["evidence"] == note
        assert stages[0][1] < note["logic_off"] < note["detached"] < stages[1][1]
        assert stages[2][2]["source"] == "MOCK_DEVICE"
        assert db.execute("SELECT count(*) FROM samples WHERE at>? AND at<?",
                          (result["handoff_at"], result["boot_at"])).fetchone()[0] == 0
        assert db.execute("SELECT started_at,ended_at,separated_at FROM charges").fetchall() == [
            (note["started"], note["ended"], note["detached"])]
        assert db.execute("SELECT id,attempt,status FROM runs").fetchall() == [(run, 2, "RUNNING")]
        assert db.execute("SELECT name,attempt FROM visits").fetchall() == [("W1", 1)]
        assert db.execute("SELECT status FROM queue_items WHERE id=?",
                          (result["later_item_id"],)).fetchone()[0] == "PENDING"
        assert db.execute("SELECT count(*) FROM queue_items WHERE reason='MISSED'").fetchone()[0] == 1
    finally:
        db.close()


def test_wrong_current_types_cannot_be_read_as_zero(results):
    entry = results["handoff_precharge"]
    note = entry["field_record"]
    anchor = dict(note, at=entry["handoff_at"])
    for value in (False, "0", -0.001, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="CURRENT_NOT_ZERO"):
            check_field(anchor, dict(note, current_a=value), entry["boot_at"])


def test_reboot_requires_a_valid_and_continuous_identity(tmp_path):
    path, campus = tmp_path / "reboot.db", CampusMap.synthetic()
    a = handoff(path, campus, True)
    t = a["at"] + 620
    obs = Observation(*campus.station, soc=.80, control="IDLE")
    with closing(Patrol(path, campus, clock=lambda: t)) as patrol:
        assert patrol.tick(obs) is None
        gate = Recovery(patrol, a, t)
        sample = Reading(t, obs, mcu_boot=2)
        with pytest.raises(ValueError, match="BOOT_ID_INVALID"):
            gate.reconcile(field_record(a), Reading(t, obs))
        incomplete = {k: v for k, v in a.items() if k != "mcu_boot"}
        with pytest.raises(ValueError, match="BOOT_ID_INVALID"):
            Recovery(patrol, incomplete, t).reconcile(field_record(a), sample)
        for bad in (None, 0, -1, 2.0, False, "2", 2**32):
            with pytest.raises(ValueError, match="BOOT_ID_INVALID"):
                gate.reconcile(field_record(a), replace(sample, mcu_boot=bad))
            assert gate.stage == "RESTART" and patrol.state["charge_id"] == a["charge_id"]
        gate.reconcile(field_record(a), sample)
        gate.approve("ROBOT_IDLE", sample)
        gate.approve("QUEUE_CONFIRMED", sample)
        with pytest.raises(ValueError, match="BOOT_CHANGED"):
            gate.approve("RESUME", replace(sample, mcu_boot=3))
        with pytest.raises(ValueError, match="APPROVAL_ORDER"):
            gate.approve("RESUME", sample)
        assert gate.stage == "INVALIDATED" and patrol.tick(obs) is None
        assert patrol.state["queue_state"] == "HELD" and patrol.state["goal"] is None
        assert any(e["kind"] == "MOCK_APPROVAL_REVOKED" for e in patrol.events())

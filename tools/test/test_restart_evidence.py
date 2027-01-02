# SPDX-License-Identifier: Apache-2.0
"""Exercise SQLite crash recovery and reject incomplete device or remote restart reports."""
import json
import subprocess
import sys

import pytest

from hn_sim.scenarios import crash
from hn_sim.scenarios.evidence import verify_charge, verify_crashes, verify_device
from hn_sim.scenarios.remote_evidence import check_ticks, link


def test_crash_report(tmp_path, monkeypatch):
    monkeypatch.delenv("PYTHONPATH", raising=False)
    output = tmp_path / "crash.json"
    command = [sys.executable, "-B", crash.__file__, "--out", str(output)]
    subprocess.run(command, cwd=tmp_path, timeout=140, check=True)
    report = json.loads(output.read_text())
    assert report["simulation_only"] and report["checks_passed"]
    assert not any(report[k] for k in ("hardware_approved", "restart_allowed", "drive_enabled",
                                       "stale_goals_accepted", "restored_goals"))
    assert report["crashes"] == 4 and report["restarts"] == 8
    cases = report["cases"]
    assert {k: v["phase"] for k, v in cases.items()} == {
        "driving": "NAV", "stopping": "STOPPING", "position": "HELD", "handoff": "HELD"}
    for name, case in cases.items():
        assert case["exit_code"] == crash.ABRUPT_EXIT
        assert case["rolled_back"] and case["wal_bytes"] > case["uncommitted_bytes"] > 0
        first, second = case["restarts"]
        assert first["phase"] == ("STOPPING" if name == "stopping" else "HELD")
        assert second["phase"] == "HELD"
        for restart in (first, second):
            assert restart["integrity"] == "ok" and restart["queue"] == "HELD"
            assert restart["old_goal_rejected"] and not restart["receipt_reapplied"]


def test_replayed_goal_fails_audit(monkeypatch):
    # The spawned writer imports its own unmodified Patrol. Fault only the reader.
    monkeypatch.setattr(crash.Patrol, "arrive", lambda *args: True)
    with pytest.raises(RuntimeError, match="stale arrival"):
        crash.run_case("driving")


def test_existing_report_is_not_overwritten(tmp_path, monkeypatch):
    output = tmp_path / "prior.json"
    output.write_text("prior")
    monkeypatch.setattr(sys, "argv", ["crash.py", "--out", str(output)])
    with pytest.raises(SystemExit, match="2"):
        crash.main()
    assert output.read_text() == "prior"


def test_missing_command_trial_even_with_safe_totals():
    with pytest.raises(ValueError, match="session rejection"):
        verify_device(dict(restart_allowed=False, restart_count=4, stale_accepted=0, unapproved_tx=0,
                           scenarios=[]))


def test_false_is_not_a_count():
    with pytest.raises(ValueError, match="unsafe queue"):
        verify_crashes(dict(cases=dict.fromkeys(("driving", "stopping", "position", "handoff")),
                            restart_allowed=False, drive_enabled=False, crashes=4, restarts=8,
                            stale_goals_accepted=False, restored_goals=0))


@pytest.mark.parametrize("damage", [dict(outage_samples=1), dict(measured=.11), dict(next_index=0),
                                    dict(stages=[]), dict(run_ids=["a", "b"])])
def test_charge_requires_new_readings_and_separate_consents(damage):
    pre = dict(kind="PRE", run_ids=["a", "b"], before=.104, required=.12, measured=.8,
               stages=["RECONCILED", "ROBOT_IDLE", "QUEUE_CONFIRMED", "RESUME_PENDING"],
               visits=[0, 1, 2], completed=2, next_index=0, outage_samples=0, missed_schedules=1,
               approval_attempt=2)
    mid = dict(pre, kind="MID", run_ids=["c", "d"], next_index=1)
    data = dict(automatic_resume=False, cases=[pre, mid])
    assert verify_charge(data)["run_ids"] == list("abcd")
    mid.update(damage)
    with pytest.raises(ValueError):
        verify_charge(data)


def record():
    rows = []
    for i in range(1, 6):
        intent = dict(run="a", connected=i in (1, 4), phase="NAV" if i == 1 else "HELD",
                      queue="ARMED" if i == 1 else "HELD", goal=None, canceling=False)
        physics = dict(board="R7", feedback_axes=12, simulation_only=True, fault="", terminal=i > 1,
                       stopped=i >= 3, state="SUPPORTED" if i >= 3 else "WALKING")
        rows.append(dict(step=i, intent=intent, physics=physics, manual=0, applied=[int(i == 1), 0, 0],
                         authorized=[int(i == 1), 0, 0], guard_stopped=i >= 3, stopped=i >= 3))
    return rows, dict(trigger_step=1, stopped_step=3, final_step=4, fault="auto")


@pytest.mark.parametrize("damage", [
    lambda r: r[0].update(applied=[0, 0, 0]),
    lambda r: r[1].update(authorized=[.1, 0, 0]),
    lambda r: r[1].update(position_confirmed=True),
    lambda r: r[2]["physics"].update(stopped=False),
    lambda r: r[2]["physics"].update(feedback_axes=11),
    lambda r: r[3]["intent"].update(connected=False),
    lambda r: r[3]["intent"].update(run="b"),
    lambda r: r[4].update(manual=1),
    lambda r: r.pop(2),
])
def test_no_credit_for_incomplete_stop(damage):
    rows, metrics = record()
    assert check_ticks(rows, metrics, "a")["post_loss_motion"] == 0
    damage(rows)
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a")


@pytest.mark.parametrize("change", [dict(mode="MOCK"), dict(runs=["b"]), dict(tx_bytes=True),
                                    dict(transport="HTTP"), dict(passed=1), dict(fault="auto")])
def test_distinct_sessions(change):
    data = dict(mode="SIM", transport="WSS", runs=["a"], case="recover", passed=True,
                store_id="a"*32, tx_bytes=12, rx_bytes=100, max_rpc_ms=10, elapsed_s=1.,
                calls=dict(state=1, heartbeat=1, command=1, report=1, claim=1, release=1))
    link(data, "recover", ["a"])
    with pytest.raises(ValueError):
        link(dict(data, **change), "recover", ["a"])


def test_l3_interruptions_require_one_matching_board():
    rows, metrics = record()
    for row in rows:
        row["physics"]["board"] = "L3_SIM"
    assert check_ticks(rows, metrics, "a", board="L3_SIM")["post_loss_motion"] == 0
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a")
    rows[3]["physics"]["board"] = "R7"
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a", board="L3_SIM")

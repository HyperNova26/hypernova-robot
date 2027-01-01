# SPDX-License-Identifier: Apache-2.0
"""Partial or inconsistent restart reports must not earn coverage."""
import pytest

from m48_sim.evidence import verify_charge, verify_crashes, verify_device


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

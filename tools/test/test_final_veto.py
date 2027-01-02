# SPDX-License-Identifier: Apache-2.0
"""Audit SIM vetoes independently of the web UI and human-readable fault text."""
from types import SimpleNamespace as NS

import pytest

from hn_sim.scenarios.final_veto import verified_veto
from hn_patrol.assessment import Assessment
from hn_patrol.sim_shutdown import veto_shutdown


@pytest.mark.parametrize("change", [
    dict(held=False), dict(estop_latched=True), dict(auto_eligible=True), dict(teleop_eligible=True),
    dict(version=0), dict(assessed_steady_ms=800), dict(sim_time_ns=0), dict(assessed_steady_ms=1001),
])
def test_both_owners_must_be_inhibited_and_the_physical_interlock_is_separate(change):
    msg = NS(version=1, held=True, auto_eligible=False, teleop_eligible=False, estop_latched=False,
             assessed_steady_ms=1000, sim_time_ns=1_000_000_000, stop_confirmed=True, reason="any label")
    driver = NS(run=7, gen=2, motion=NS(run_id=7, generation=2), assessment=Assessment().receive(msg, 1000))
    drive = NS(final_veto_reason="SHORT_LEASE", final_veto_stop_confirmed=lambda: True)
    receiver = dict(run_id=7, generation=2, retired=True, velocity=None)
    result = veto_shutdown(drive, driver, receiver, released=True)
    assert result["confirmed"] and not result["restart_allowed"] and not driver.assessment.current(1000)
    assert not veto_shutdown(drive, driver, receiver, released=False)["confirmed"]
    for bad in (dict(retired=False), dict(velocity=[0, 0, 0]), dict(generation=1), dict(run_id=8)):
        assert not veto_shutdown(drive, driver, receiver | bad, released=True)["confirmed"]
    vars(msg).update(change)
    driver.assessment = driver.assessment.receive(msg, 1000)
    assert not veto_shutdown(drive, driver, receiver, released=True)["confirmed"]


@pytest.fixture(params=("deadline", "revoked"))
def trial(request):
    deadline = request.param == "deadline"
    reason = "SHORT_LEASE" if deadline else "REVOKED"
    fault = dict(kind=request.param, run_id=7, generation=3, seq=80, step=100, armed_step=99,
                 start_ns=1006_000_000, target_ns=1047_000_001, end_ns=1047_000_002)
    attempt = dict(ns=1047_000_003, seq=82, expires_ms=1100) if deadline else None
    row = dict(step=100, window_ns=1000_000_000, source_ms=[997, 982, 993],
               deadlines_ms=dict(receiver=1070, operator=2100, patrol=1072, manual=None),
               receiver=dict(run_id=7, generation=3, seq=80, mode=1, expires_ms=1070),
               veto_receipt=dict(reason=reason, attempt=attempt, observation_deadline_ms=1100),
               blockers=[], safe=True, limit_ms=1070, motion_ttl_ms=40, grant_seq=None,
               final_seq=None, commit_ns=None, applied=[0, 0, 0], phase="HELD", reason="POLICY_REFUSED",
               refusal=reason)
    before = dict(step=99, grant_seq=79, applied=[.45, 0., 0.])
    report = dict(veto=True, final_veto_probe=fault, counts=dict(commits=51), history=[before, row])
    proof = dict(reason=reason, local_stop=True, confirmed=True, guard_locked=True,
                 receiver_retired=True, released=True, restart_allowed=False)
    last = dict(phase="HELD", queue="HELD", stopped=False, step=349, command=[0, 0, 0], run_id="mission",
                physics=dict(seq=100, terminal=True, stopped=False, fault="POLICY_REFUSED"),
                stop=dict(state="SUPPORTED", restart_allowed=False, source="SIM_OBSERVER", passive_model=False,
                          accepted=99, confirmed=99))
    halt = dict(ok=True, stop=14, local_active=True, completed=251, fresh_axes=4095, fault_axes=0, motion_state=2,
                inhibited=False, catch_requested=False, brake_sent=0, brake_answered=0, brake_failed=0,
                accepted=99, confirmed=99, restart_allowed=False, support_confirmed=False)
    result = dict(held_veto=proof, veto_shutdown=proof.copy(), passed=False, fault="POLICY_REFUSED",
                  held_run="mission", held_generation=3,
                  held_steps=249, post_hold_motion=0, resume_denied="SIM_RESTART_REQUIRED", last=last,
                  halt=halt, stop_confirmed=False, fault_hold=False)
    assert verified_veto(report, result)
    return report, result


def test_failure_and_support_alone_do_not_prove_veto_shutdown(trial):
    report, result = trial
    for key in ("held_veto", "veto_shutdown"):
        for flag in ("guard_locked", "receiver_retired", "local_stop", "released", "confirmed", "restart_allowed"):
            change = {key: result[key] | {flag: not result[key][flag]}}
            assert not verified_veto(report, result | change)
    for bad in (dict(stop_confirmed=True), dict(post_hold_motion=1), dict(resume_denied=None),
                dict(passed=True), dict(held_steps=248), dict(halt=result["halt"] | dict(accepted=100))):
        assert not verified_veto(report, result | bad)
    for patch in (dict(inhibited=True), dict(brake_sent=1), dict(catch_requested=True), dict(motion_state=1)):
        assert not verified_veto(report, result | dict(halt=result["halt"] | patch))
    for patch in (dict(command=[.2, 0, 0]), dict(step=348), dict(run_id="another mission")):
        assert not verified_veto(report, result | dict(last=result["last"] | patch))


def test_wrong_failure_or_a_dispatched_grant_cannot_pass(trial):
    report, result = trial
    before, row = report["history"]
    for bad in (dict(blockers=["patrol"]), dict(grant_seq=80), dict(commit_ns=1047_000_000),
                dict(motion_ttl_ms=0), dict(applied=[.2, 0., 0.]), dict(refusal="OTHER")):
        assert not verified_veto(report | dict(history=[before, row | bad]), result)
    # Exactly 23 ms is still sufficient. An actual receiver-side revocation
    # must stop before the callback can supply any attempted grant.
    row["veto_receipt"]["attempt"] = dict(ns=1047_000_000, seq=80, expires_ms=1070)
    assert not verified_veto(report, result)

# SPDX-License-Identifier: Apache-2.0
"""Guarded turn attenuation, independent evidence reconstruction and foot identity."""
from types import SimpleNamespace

import numpy as np
import pytest

from test_settle_audit import recording
from test_turn_limits import evidence
from turn_audit import summarize
from turn_limits import diagnose
from turn_trial import PROFILE, TurnRamp, support, verify_turn


ZERO = (0., 0., 0.)


@pytest.mark.parametrize("sign", [-1, 1])
def test_only_attenuate_initial_granted_pivot_and_stop_without_coasting(sign):
    trial = TurnRamp()
    for k in range(1, 36):
        request = (0., 0., sign * (.92 if k != 8 else .15))
        rate = trial.apply(request, True, 8)[2]
        assert rate == request[2] * min(k/25, 1.)
        assert 0 < sign*rate <= abs(request[2]) and trial.request == request
    assert trial.apply(ZERO, True, 8) == ZERO and not trial.tick
    assert trial.apply(request, True, 8)[2] == request[2] * .04
    assert trial.apply(request, True, 9)[2] == request[2] * .04
    reverse = (0., 0., -request[2])
    assert trial.apply(reverse, True, 9)[2] == reverse[2] * .04
    assert trial.apply(ZERO, False, 0) == ZERO and not trial.tick


@pytest.mark.parametrize("translation", [(.3, 0., .1), (0., -.01, .9)])
def test_no_effect_on_other_goals_or_moving_and_later_turns(translation):
    trial = TurnRamp()
    spin = (0., 0., -.92)
    assert trial.apply(spin, False, 5) == spin
    assert trial.apply(spin, True, 7) != spin
    for command in (translation, ZERO, spin, spin):
        assert trial.apply(command, True, 7) == command and trial.tick == 0
    assert trial.apply(ZERO, False, 0) == ZERO
    assert trial.apply(spin, True, 11) != spin


@pytest.mark.parametrize("rate,generation", [(1.1, 2), (float("nan"), 2), (.5, 0), (-.5, -1)])
def test_reject_out_of_range_and_missing_grant(rate, generation):
    with pytest.raises(ValueError):
        TurnRamp().apply((0., 0., rate), True, generation)


def fixture():
    result, a = evidence()
    n = result["step_count"]
    result.update(turn=PROFILE, settle=dict(wait_ticks=5, blend_ticks=25, phase="VERIFY"), timing={})
    a.update(turn_request=a["policy_input"].copy(), turn_tick=np.zeros(n, int), foot_mask=np.full(n, 9),
             lease_generation=np.full(n, 3), lease_watched=np.ones(n, bool), lease_latched=np.zeros(n, bool))
    a["turn_tick"][260:526] = np.clip(np.arange(1, 267), 1, 25)
    a["policy_input"][260:285, 2] *= np.arange(1, 26)/25
    a["command"] = a["policy_input"].copy()
    a["stand_blend"][260] = 1.
    result["actor_steps"] -= 1
    return result, a


def test_first_granted_tick_can_still_be_in_stand():
    result, trace = fixture()
    verified = verify_turn(result, trace)
    assert verified["reduced_ticks"] == 24 and verified["pivot_ticks"] == 266
    assert verified["stance_ticks"] == dict(FL_foot=266, FR_foot=0, RL_foot=0, RR_foot=266)
    window = diagnose(result, trace)["windows"]["return_turn"]
    assert window["actor_ticks"] == 265 and window["ticks"] == 266


@pytest.mark.parametrize("fault", ["goal", "wait", "phase", "post_hold", "late", "zero", "sign", "grant",
                                   "renewal", "mask", "nan", "moving", "command", "generation", "clock"])
def test_detect_altered_replay(fault):
    result, a = fixture()
    if fault == "goal":
        result["phases"][4]["goal"] = "W2"
    elif fault == "wait":
        result["settle"]["wait_ticks"] = 10
    elif fault == "phase":
        result["phases"][4]["step"] = 260
    elif fault == "post_hold":
        a["turn_tick"][526] = 1
    elif fault == "late":
        a["turn_tick"][270] = 25
    elif fault == "zero":
        a["turn_request"][270, 2] = 0
    elif fault == "sign":
        a["command"][269, 2] *= -1
        a["policy_input"][269, 2] *= -1
    elif fault == "grant":
        a["lease_watched"][260] = False
    elif fault == "renewal":
        a["lease_generation"][263:] += 1
    elif fault == "mask":
        a["foot_mask"][0] = 16
    elif fault == "nan":
        a["turn_request"][100, 2] = np.nan
    elif fault == "moving":
        a["turn_request"][261, 0] = .3
    elif fault == "command":
        a["command"][268] = 0.
    elif fault == "generation":
        a["lease_generation"][260] = 0
    else:
        a["lease_latched"][270] = True
    with pytest.raises(ValueError):
        verify_turn(result, a)


def test_support_counts_each_active_foot_once_in_declared_order():
    contacts = [SimpleNamespace(geom=np.array(pair), efc_address=addr)
                for pair, addr in [((0, 2), 1), ((2, 0), 2), ((0, 1), -1), ((0, 4), 0), ((1, 3), 4)]]
    gait = SimpleNamespace(feet=[1, 2, 3, 4], model=SimpleNamespace(geom_bodyid=np.arange(5)),
                           data=SimpleNamespace(contact=contacts))
    assert support(gait) == 10


def test_an_m15_recording_and_a_missing_trial_cannot_pass_as_m16(tmp_path):
    path, *_ = recording(tmp_path/"old")
    report = summarize([path, tmp_path/"absent"], "delay20")
    assert not report["passed"] and not report["repeat_passed"]
    assert report["counts"] == {"invalid": 1, "missing": 1}
    assert "missing M16 turn evidence" in report["runs"][0]["error"]


def test_dds_matches_original_even_when_applied_and_recorded_commands_agree(tmp_path):
    from robustness_trial import verify_trial
    from test_timing_trial import timing_case

    result, a = timing_case(tmp_path)
    n = result["step_count"]
    result.update(turn=PROFILE, settle=dict(wait_ticks=5, blend_ticks=25, phase="VERIFY"))
    a.update(turn_request=a["policy_input"].copy(), foot_mask=np.ones(n, int), turn_tick=np.zeros(n, int))
    # One final delivered tick as a pivot. Earlier deliveries and their
    # timestamps remain the ordinary M14 motion fixture.
    k = 27
    result["phases"] = [dict(step=0, phase="NAV", goal="W2"), dict(step=k-1, phase="NAV", goal="HOME"),
                        dict(step=k, phase="HELD", goal="HOME")]
    decision = result["robustness"]["decisions"][a["delivered"][k]-1]
    decision["velocity"] = [0, 0, -.92]
    a["turn_request"][k] = np.asarray(decision["velocity"], np.float32)
    a["turn_tick"][k] = 1
    a["policy_input"][k] = a["command"][k] = a["turn_request"][k] * .04
    assert verify_trial(result, a)["turn"]["reduced_ticks"] == 1
    decision["velocity"][2] = -.2
    with pytest.raises(ValueError, match="unmatched delayed velocity"):
        verify_trial(result, a)


def test_m15_audit_cannot_relabel_m16_and_m16_requires_an_exercised_turn(tmp_path):
    import settle_audit
    from robustness_trial import verify_trial
    from test_settle_audit import save

    path, r, a, mission = recording(tmp_path/"new")
    n = r["step_count"]
    r["turn"] = PROFILE
    a.update(turn_request=a["policy_input"].copy(), foot_mask=np.ones(n, int), turn_tick=np.zeros(n, int))
    r["disturbance_check"] = verify_trial(r, a)
    save(path, r, a, mission)
    old = settle_audit.summarize([path], "delay20", 5)
    assert not old["passed"] and "turn_audit.py" in old["runs"][0]["error"]
    new = summarize([path], "delay20")
    assert not new["passed"] and "not exercised" in new["runs"][0]["error"]


@pytest.mark.parametrize("count,mask", [(1, 15), (0, 4), (3, 0)])
def test_contact_constraint_count_must_support_declared_feet(count, mask):
    result, a = fixture()
    a["foot_contacts"][260:] += count-2
    a["foot_mask"][260] = mask
    with pytest.raises(ValueError, match="active contacts"):
        verify_turn(result, a)


@pytest.mark.parametrize("motion,success", [(0., False), (.04, False), (-1., False), (1., True)])
def test_forward_handoff_requires_measured_progress_in_the_requested_direction(motion, success):
    from test_turn_geometry import recording as geometry
    from turn_audit import check_turn

    result, a, m = geometry()
    angles = np.linspace(0, motion, 28)
    a["quat"][5:33, 0] = np.cos(angles/2)
    a["quat"][5:33, 3] = np.sin(angles/2)
    row = dict(passed=True, name="library", check=dict(turn=dict(reduced_ticks=24)))
    check_turn(row, result, a, m)
    assert row["passed"] is success


def test_stale_hold_is_observed_before_turn_and_never_converted_to_success():
    from turn_audit import check_turn

    result = dict(step_count=4, held_step=2, phases=[dict(step=0, phase="NAV", goal="W1"),
                                                    dict(step=2, phase="HELD", goal="W1")])
    row = dict(name="delay20", passed=False, reason="STATE_STALE", check=dict(turn=dict(pivot_ticks=0)))
    a = dict(command=np.zeros((4, 3)), policy_input=np.zeros((4, 3)), done_ns=np.full(4, 700_000_000),
             source_ms=np.tile([680, 655, 555], (4, 1)))
    check_turn(row, result, a, {})
    assert not row["passed"] and row["reason"] == "STATE_STALE"
    assert row["hold_observation"] == dict(step=2, ages_ms=dict(robot=20., diagnostics=45., motion=145.),
                                            zero_through_end=True, turn_started=False)

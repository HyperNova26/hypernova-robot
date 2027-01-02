# SPDX-License-Identifier: Apache-2.0
"""Measure turn limits, ramp attenuation and individual foot support."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from gait_audit import GaitAudit, PROFILE as GAIT_PROFILE, violations
from test_stand_evidence import recording
from turn_audit import summarize
from turn_limits import analyze, diagnose, main
from turn_trial import PROFILE, TurnRamp, support, verify_turn


NAMES = list(reversed(json.loads(GAIT_PROFILE.read_bytes())["joints"]))


def evidence():
    n = 530
    audit = GaitAudit(NAMES)
    nominal = [audit.profile["joints"][name]["nominal_rad"] for name in NAMES]
    phases = [(0, "NAV", "W2"), (250, "VERIFY", "W2"), (253, "INSPECT", "W2"),
              (254, "PREPARE", None), (255, "NAV", "HOME"), (525, "HELD", "HOME")]
    result = dict(step_count=n, case="library", mission=dict(id="sample"), passed=False,
                  last_reason="NO_PROGRESS", hardware_approved=False, policy_approved=False,
                  policy=4999, comparison=True, fault="", actor_steps=n, joint_order=NAMES.copy(),
                  applied_v01_checked=n+5, robustness=dict(name="library", contacts=100+2*n),
                  phases=[dict(step=k, phase=p, goal=g) for k, p, g in phases],
                  audit=dict(sha256=audit.digest, complete=True, samples=n+5, hz=50, raw_outside_steps=0))
    a = {key: np.tile(nominal, (n, 1)) for key in ("raw", "target", "q")}
    a.update(policy_input=np.zeros((n, 3)), foot_contacts=100+2*np.arange(1, n+1),
             stand_blend=np.zeros(n), t=(6+np.arange(n))/50)
    a["policy_input"][1:251, 0] = .3
    a["policy_input"][260:526, 2] = -.92
    return result, a


def test_post_step_boundaries_and_cumulative_foot_constraints():
    result, a = evidence()
    a["foot_contacts"][260] -= 2  # no active constraint then four at 261
    r = diagnose(result, a)
    assert not r["recorded_passed"] and not r["hardware_approved"] and not r["policy_approved"]
    assert r["turn_window_overlap_ticks"] == 234
    w = r["windows"]
    assert [(x["start_tick"], x["end_tick_exclusive"]) for x in w.values()] == [
        (0, 530), (1, 251), (251, 254), (260, 526), (260, 510), (276, 526)]
    assert w["mission"]["foot_world_constraints"]["ticks"] == 529
    assert w["return_turn"]["foot_world_constraints"] == dict(
        ticks=266, mean=2., histogram={"0": 1, "2": 264, "4": 1})
    assert w["return_turn"]["mean_command_wz_rad_s"] == pytest.approx(-.92)
    json.dumps(r, allow_nan=False)


@pytest.mark.parametrize("stop", ["translation", "reverse", "zero"])
def test_first_spin_ends_even_if_turning_restarts(stop):
    result, a = evidence()
    a["policy_input"][510] = dict(translation=(.1, 0, -.9), reverse=(0, 0, .9), zero=(0, 0, 0))[stop]
    assert diagnose(result, a)["windows"]["return_turn"]["ticks"] == 250


def test_joint_order_direction_tolerance_and_overlapping_constraints():
    result, a = evidence()
    a["raw"][260, NAMES.index("FR_hip_joint")] = -.3
    a["raw"][260, NAMES.index("FR_thigh_joint")] = .906
    result["audit"]["raw_outside_steps"] = 1
    a["target"][260, NAMES.index("FR_hip_joint")] = -.3
    a["target"][260, NAMES.index("FR_thigh_joint")] = .905  # command boundary
    for name, value in dict(FL_hip_joint=.3, FL_thigh_joint=.906, FR_hip_joint=.1,
                            FR_thigh_joint=1.15, RR_thigh_joint=-.04).items():
        a["q"][260, NAMES.index(name)] = value
    a["q"][261, NAMES.index("FL_hip_joint")] = .25 + 5e-11
    row = diagnose(result, a)["windows"]["return_turn"]
    assert row["raw"]["command"]["coupled_ticks"] == 1
    assert row["target"]["command"]["outside_ticks"] == 0
    assert row["target"]["soft"]["coupled_ticks"] == 1
    q = row["q"]["soft"]
    assert q["outside_ticks"] == q["single_ticks"] == q["coupled_ticks"] == 1
    assert q["by_constraint"]["RR_thigh_joint"]["below_ticks"] == 1
    assert q["by_constraint"]["RR_thigh_joint"]["peak_excess_rad"] == pytest.approx(.36)
    assert q["by_constraint"]["FL_coupled"]["peak_tick"] == 260
    assert q["by_constraint"]["FR_coupled"]["outside_ticks"] == 0
    profile = GaitAudit(NAMES).profile
    for key in ("raw", "target", "q"):
        for kind in ("soft", "command"):
            hits = row[key][kind]["by_constraint"]
            expected = violations(profile, dict(zip(NAMES, a[key][260])), kind)
            assert {k for k, v in hits.items() if v["outside_ticks"]} == set(expected)


@pytest.mark.parametrize("bad", ["clock", "contact", "total", "shape", "nan", "axis", "profile",
                                 "blend", "missing", "phase", "short", "wrong_count"])
def test_invalid_evidence_is_not_a_turn(bad):
    result, a = evidence()
    if bad == "clock":
        a["t"][4] = a["t"][5]
    elif bad == "contact":
        a["foot_contacts"][3] = 1
    elif bad == "total":
        result["robustness"]["contacts"] = 0
    elif bad == "shape":
        a["q"] = a["q"][:, :-1]
    elif bad == "nan":
        a["target"][1, 0] = np.nan
    elif bad == "axis":
        result["joint_order"][1] = NAMES[0]
    elif bad == "profile":
        result["audit"]["sha256"] = "wrong"
    elif bad == "blend":
        a["stand_blend"][261] = .1
    elif bad == "missing":
        del a["policy_input"]
    elif bad == "phase":
        result["phases"][1]["goal"] = "W1"
    elif bad == "short":
        a["policy_input"][509, 0] = .3
    else:
        result["audit"]["raw_outside_steps"] = 1
    with pytest.raises(ValueError):
        diagnose(result, a)


def test_cli_preserves_unsuccessful_run_and_rejects_damaged_data(tmp_path, capsys):
    result, a = evidence()
    (tmp_path/"result.json").write_text(json.dumps(result))
    np.savez(tmp_path/"trace.npz", **a)
    assert main([str(tmp_path)]) == 0
    assert json.loads(capsys.readouterr().out)["runs"] == [analyze(tmp_path)]
    (tmp_path/"trace.npz").write_bytes(b"broken")
    assert main([str(tmp_path)]) == 1
    assert "error" in json.loads(capsys.readouterr().err)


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
    from test_command_delay import timing_case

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
    from test_stand_evidence import save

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

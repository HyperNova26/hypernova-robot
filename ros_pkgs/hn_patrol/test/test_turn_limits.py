# SPDX-License-Identifier: Apache-2.0
"""Synthetic 50 Hz samples only. No ROS, model assets or simulator."""
import json

import numpy as np
import pytest

from gait_audit import GaitAudit, PROFILE, violations
from turn_limits import analyze, diagnose, main


NAMES = list(reversed(json.loads(PROFILE.read_bytes())["joints"]))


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

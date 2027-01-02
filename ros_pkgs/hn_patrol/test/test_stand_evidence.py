# SPDX-License-Identifier: Apache-2.0
"""Replay the Nav2 handoff, stand transition and settling interval."""
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from settle_audit import summarize, verify_settle
from settling_probe import intervals
from stand_replay import ArrivalReplay
from stand_transition import advance, profile
from test_command_delay import timing_case


def save(path, result, trace, mission):
    for name, data in (("result", result), ("mission", mission)):
        (path/f"{name}.json").write_text(json.dumps(data, allow_nan=False))
    np.savez_compressed(path/"trace.npz", **trace)


def recording(root, run="a", *, wait=5, shift=.01):
    root.mkdir()
    r, a = timing_case(root)
    path = root/"delay20"
    m = json.loads((path/"mission.json").read_text())
    m["run"]["id"] = run
    r["mission"] = m["run"]
    for event in m["events"]:
        if event["kind"] == "GOAL":
            event["detail"]["goal"]["run_id"] = run
        else:
            event["run_id"] = run
    for visit in m["visits"]:
        visit["run_id"] = run
    a["xyz"][9, 1] += shift
    # Last moving sample at 27. VERIFY is recorded at the end of that tick.
    a["xyz"][27, 1] -= .03
    a["stopped"][5:53] = a["joint_dwell"][5:53] = False
    r["phases"][2].update(step=27, xy=a["xyz"][27, :2].tolist(), body_and_joints_still=False)
    r["phases"][3]["step"] = 60
    n = r["step_count"]
    r["settle"] = dict(wait_ticks=wait, blend_ticks=25, phase="VERIFY")
    a["settle_verify"] = np.zeros(n, bool)
    for current, following in zip(r["phases"], r["phases"][1:]):
        if current["phase"] == "VERIFY":
            a["settle_verify"][current["step"]+1:following["step"]+1] = True
    # Only W1 starts from motion. The later fixture poses are already at rest.
    a["stand_blend"] = np.clip((np.arange(n)-27-wait)/25, 0., 1.)
    a["stand_blend"][:5] = 1.
    a["raw"][28:49, 0] += .05
    a["target"][28:49, 0] += .05*(1-a["stand_blend"][28:49])
    a["target"] = a["target"].round(3)
    save(path, r, a, m)
    return path, r, a, m


@pytest.mark.parametrize("wait", [5, 10, 25])
def test_previous_phase_and_weight_replay(tmp_path, wait):
    path, _, a, _ = recording(tmp_path/"case", wait=wait)
    assert a["command"][27, 0] > 0 and not a["settle_verify"][27]
    assert a["settle_verify"][28:61].all() and not a["settle_verify"][61]
    assert a["stand_blend"][27+wait] == 0 and a["stand_blend"][28+wait] == .04
    assert a["stand_blend"][52+wait] == 1.
    summary = summarize([path], "delay20", wait)
    assert summary["passed"] and not summary["repeat_passed"]
    row, = summary["runs"]
    assert row["terminal_stop"] and row["settle"]["arrivals_ok"]
    first = row["settle"]["goals"]["W1"]
    assert first["verify_step"] == 27 and first["exit_step"] == 60 and first["stop_step"] == 53
    assert first["max_drift_m"] == pytest.approx(.03) and first["stop_error_m"] == 0.


@pytest.mark.parametrize("issue", [None, "run", "trajectory", "controller", "asset", "wait", "missing"])
def test_repeats_require_independent_identical_conditions(tmp_path, issue):
    first, *_ = recording(tmp_path/"a")
    second, *_ = recording(tmp_path/"b", "a" if issue == "run" else "b",
                           wait=10 if issue == "wait" else 5, shift=.01 if issue == "trajectory" else .02)
    if issue == "controller":
        config = second/"nav2_m10.yaml"
        config.write_text(config.read_text().replace("RPP", "other"))
    if issue == "asset":
        path = second/"assets.json"
        assets = json.loads(path.read_text())
        key = next(key for key in assets["sha256"] if "/meshes/" in key)
        assets["sha256"][key] = "3"*64
        path.write_text(json.dumps(assets))
    if issue == "missing":
        second = tmp_path/"missing"
    batch = summarize([first, second], "delay20", 5)
    assert batch["passed"] is batch["repeat_passed"] is (issue is None)
    assert not batch["hardware_approved"] and not batch["policy_approved"]
    assert len(batch["runs"]) == 2
    if issue in ("run", "trajectory"):
        assert batch["counts"]["duplicate"] == 1
    if issue in ("controller", "asset"):
        assert batch["errors"] == ["mixed conditions"]


@pytest.mark.parametrize("bad", ["early", "late", "cmd", "policy", "shape", "nan", "blend", "target",
                                 "wait", "phase", "missing", "tamper"])
def test_reject_wrong_transition_or_applied_joint_target(tmp_path, bad):
    path, r, a, m = recording(tmp_path/"trial")
    if bad in ("early", "late"):
        a["settle_verify"][27 if bad == "early" else 60] ^= True
    elif bad in ("cmd", "policy"):
        a["command" if bad == "cmd" else "policy_input"][60, 2] = .001
    elif bad == "shape":
        a["stand_blend"] = a["stand_blend"][:, None]
    elif bad in ("nan", "blend"):
        a["stand_blend"][33] = np.nan if bad == "nan" else .08
    elif bad == "target":
        a["target"][33, 0] += .003
    elif bad == "wait":
        r["settle"]["wait_ticks"] = 5.
    elif bad == "phase":
        r["settle"]["phase"] = "INSPECT"
    elif bad == "missing":
        del r["settle"]
    else:
        r["settle_check"] = {"arrivals_ok": True}
    save(path, r, a, m)
    result = summarize([path], "delay20", 5)
    assert not result["passed"] and result["runs"][0]["status"] == "invalid"


@pytest.mark.parametrize("failure", ["self_contact", "arrival"])
def test_partial_and_rejected_trips_remain_in_report(tmp_path, failure):
    path, r, a, m = recording(tmp_path/"trial")
    r["passed"] = False
    if failure == "self_contact":
        r["self_contacts"] = 3
    else:
        n = 61
        r.update(held_step=n-1, step_count=n, applied_v01_checked=n, last_reason="ARRIVAL_MISMATCH",
                 mission_sim_s=n/50, phases=r["phases"][:4])
        r["audit"]["samples"] = r["robustness"]["contacts"] = n
        r["audit"]["feedback"]["samples"] = n*16
        a = {k: v[:n].copy() for k, v in a.items()}
        a["xyz"][28:, 0] += .21
        r["phases"][-1].update(phase="HELD", xy=a["xyz"][-1, :2].tolist())
        m["run"].update(status="HELD", reason="ARRIVAL_MISMATCH")
        m.update(visits=[], events=m["events"][:2], missed=["W1", "W2", "HOME"])
    save(path, r, a, m)
    result = summarize([path], "delay20", 5)
    assert not result["passed"]
    row, = result["runs"]
    goals = row["settle"]["goals"]
    if failure == "self_contact":
        assert row["self_contact_steps"] == 3 and row["recorded_status"] == "SUCCEEDED"
        assert goals["HOME"]["exit_phase"] == "IDLE"
    else:
        assert row["status"] == "held" and row["reason"] == "ARRIVAL_MISMATCH"
        assert goals["W1"]["stopped"] and goals["W1"]["exit_error_m"] == pytest.approx(.21)
        assert not goals["W1"]["within_radius"] and goals["W2"] is goals["HOME"] is None


def test_expiry_before_arrival_uses_the_unchanged_stand_schedule(tmp_path):
    _, r, a, m = recording(tmp_path/"trial", wait=25)
    r["robustness"]["name"] = "delay120"
    r["settle"]["wait_ticks"] = 5
    r["phases"] = r["phases"][:3]
    r["phases"][-1]["phase"] = "HELD"
    m["run"]["status"] = "HELD"
    a["settle_verify"][:] = False
    check = verify_settle(r, a, m, 5)
    assert not check["verify_ticks"] and not any(check["goals"].values())
    a["stand_blend"][33] = .04
    with pytest.raises(ValueError, match="schedule"):
        verify_settle(r, a, m, 5)


def test_failed_trial_before_injection_keeps_diagnostics_but_cannot_pass(tmp_path):
    path, r, a, m = recording(tmp_path/"partial")
    r.update(passed=False, last_reason="STATE_STALE")
    r["robustness"]["delay_after_step"] = None
    m["run"]["status"] = "HELD"
    save(path, r, a, m)
    report = summarize([path], "delay20", 5)
    row, = report["runs"]
    assert not report["passed"] and row["status"] == "invalid"
    assert row["unverified"]["reason"] == "STATE_STALE"
    assert row["unverified"]["recorded_status"] == "HELD"


def test_cli_diagnostic_and_failure_status(tmp_path):
    path, *_ = recording(tmp_path/"case")
    cli = [sys.executable, "-B", str(Path(__file__).with_name("settle_audit.py")),
           "--name", "delay20", "--wait-ticks", "5", str(path)]
    proc = subprocess.run(cli, capture_output=True, text=True, timeout=10)
    assert proc.returncode == 0 and not json.loads(proc.stdout)["repeat_passed"]
    proc = subprocess.run([*cli, str(tmp_path/"absent")], capture_output=True, text=True, timeout=10)
    assert proc.returncode == 1 and json.loads(proc.stdout)["counts"]["missing"] == 1


@pytest.mark.parametrize("verify", [2, 3])
def test_zero_interval_ends_at_next_departure(verify):
    result = dict(phases=[dict(phase="NAV", step=1, goal="W2"), dict(phase="VERIFY", step=verify, goal="W2")])
    mission = dict(segments=[dict(name="W2", x=21.9, y=184.4)])
    commands = np.zeros((20, 3))
    commands[2, 2] = .92
    commands[15, 0] = .3
    assert intervals(result, mission, commands) == {3: ("W2", [21.9, 184.4], 15)}


@pytest.mark.parametrize("verify", [0, 1, 4, 5])
def test_missing_stop_must_not_select_an_unrelated_pose(verify):
    result = dict(phases=[dict(phase="VERIFY", step=verify, goal="W1")])
    commands = np.zeros((6, 3))
    commands[2, 0] = commands[5, 0] = .3
    with pytest.raises(ValueError):
        intervals(result, dict(segments=[]), commands)


ZERO = (0., 0., 0.)


@pytest.mark.parametrize("wait", [5, 10, 25])
def test_exact_wait_and_half_second_blend_do_not_restart(wait):
    idle, previous = 0, False
    for k in range(1, 80):
        verifying = k <= wait + 12
        idle, w = advance(idle, ZERO, wait, verifying=verifying, previous=previous)
        assert w == min(25, max(0, k - wait))/25
        previous = verifying
    # An unrelated moving command still leaves stand immediately.
    assert advance(idle, (0., .05, 0.), wait, verifying=False, previous=False) == (0, 0.)


@pytest.mark.parametrize("wait", [5, 10, 25, None])
def test_ordinary_nav_and_fault_holds_keep_the_reference(wait):
    idle = 0
    for k in range(1, 55):
        idle, w = advance(idle, ZERO, wait, verifying=False, previous=False)
        assert w == max(0., min(1., (k - 25)/25))
    for cmd in [(.05, 0., 0.), (0., 0., -.05), (.04, -.04, 0.)]:
        assert advance(idle, cmd, wait, verifying=False, previous=False) == (0, 0.)


def test_never_reverse_an_existing_transition_or_join_motion_to_stand():
    assert advance(39, ZERO, 5, verifying=True, previous=False) == (40, .6)
    assert advance(1, ZERO, 25, verifying=True, previous=False) == (2, 0.)
    assert advance(1, ZERO, 5, verifying=True, previous=False) == (21, 0.)
    with pytest.raises(ValueError):
        advance(0, (0., 1e-9, 0.), 5, verifying=True, previous=False)
    with pytest.raises(ValueError):
        advance(0, ZERO, None, verifying=True, previous=False)


@pytest.mark.parametrize("wait", [True, None, -1, 0, 1, 5., "10", 26])
def test_invalid_profile_is_not_an_experiment(wait):
    with pytest.raises(ValueError):
        profile(wait)


def evidence():
    result = dict(settle=profile(5), timing={}, robustness={}, step_count=6, phases=[
        dict(step=0, phase="NAV", goal="W1"), dict(step=1, phase="VERIFY", goal="W1"),
        dict(step=4, phase="INSPECT", goal="W1")])
    trace = dict(settle_verify=np.array([False, False, True, True, True, False]), stand_blend=np.zeros(6))
    return result, trace


def test_post_step_phase_and_800hz_counts_are_kept_separate():
    data, trace = evidence()
    replay = ArrivalReplay(data, trace)
    count = SimpleNamespace(steps=12)
    audit = SimpleNamespace(substeps=100, observed=dict(soft=count))
    gait = SimpleNamespace(audit=audit, self_contacts=2, stand_blend=0.,
                           io=SimpleNamespace(joints=["hip"]), target=np.array([.3]))
    for k in range(6):
        assert replay.enter(k, gait) == (2 <= k <= 4)
        audit.substeps += 16
        count.steps += 4
        replay.observe(k, gait, dict(joint_pos=np.array([.1 if k == 3 else .2])))
    row, = replay.windows
    assert (row["goal"], row["start"], row["end"], row["substeps"]) == ("W1", 2, 4, 48)
    assert row["outside_substeps"] == {"soft": 12} and row["self_contact_steps"] == 0
    assert row["max_tracking_error_rad"] == pytest.approx(.2) and row["peak_tick"] == 3


@pytest.mark.parametrize("fault", ["mask", "dtype", "nan", "phase", "blend", "owner"])
def test_replay_rejects_wrong_timing_or_independent_changes(fault):
    result, trace = evidence()
    if fault == "mask":
        trace["settle_verify"] = np.roll(trace["settle_verify"], -1)
    elif fault == "dtype":
        trace["settle_verify"] = trace["settle_verify"].astype(int)
    elif fault == "nan":
        trace["stand_blend"][1] = float("nan")
    elif fault == "phase":
        result["settle"]["phase"] = "NAV"
    elif fault == "owner":
        del result["timing"]
    else:
        trace["stand_blend"][0] = .1
    with pytest.raises(ValueError):
        replay = ArrivalReplay(result, trace)
        replay.observe(0, SimpleNamespace(stand_blend=0.), {})

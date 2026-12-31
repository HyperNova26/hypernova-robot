# SPDX-License-Identifier: Apache-2.0
"""M15 offline replay using M14's small timed fixtures. No ROS or physics process."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from settle_audit import summarize, verify_settle
from test_timing_trial import timing_case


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

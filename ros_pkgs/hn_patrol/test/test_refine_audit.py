# SPDX-License-Identifier: Apache-2.0
"""M17 time checks and the full M12–M17 offline audit on small SIM fixtures."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from refine_audit import MS, PROFILE, summarize, verify_service
from robustness_trial import verify_trial
from test_settle_audit import recording, save
from timing_trial import verify_timing
from turn_trial import PROFILE as TURN


def clocks(n):
    now = 1000 + 24*np.arange(n)
    start = (now+19)*MS
    return dict(tick_ns=(now-2)*MS, entered_ns=(now-1)*MS, done_ns=(now+4)*MS,
                source_ms=np.tile(now[:, None]-10, (1, 3)), spins=np.full(n, 6),
                service_prior=np.full(n, 4), service_polls=np.full(n, 2),
                service_start_ns=start, service_end_ns=start+200_000,
                service_budget_hit=np.zeros(n, bool))


def test_stalled_source_and_callback_overrun_are_visible():
    result = dict(step_count=10, refine=PROFILE)
    a = clocks(10)
    a["service_end_ns"][:2] = a["service_start_ns"][:2]+[MS, 1_300_000]
    a["service_budget_hit"][:2] = True
    # Exactly on budget after the last poll, then a slow first poll on a late tick.
    a["service_prior"][1], a["service_polls"][1], a["spins"][1] = 0, 1, 1
    a["service_prior"][2], a["service_polls"][2], a["spins"][2] = 7, 0, 7
    a["service_end_ns"][2] = a["service_start_ns"][2]
    a["source_ms"][1:7, 2] = a["source_ms"][0, 2]
    # Sender time can predate the cycle which processed the message.
    a["source_ms"][1, 1] = a["source_ms"][0, 1]+1
    stats = verify_service(result, a)
    json.dumps(stats, allow_nan=False)
    assert stats["top_up_ticks"] == 9 and stats["polls"] == 17
    assert stats["max_service_ms"] == 1.3 and stats["max_service_step"] == 1
    assert stats["budget_hit_ticks"] == 2 and stats["over_budget_ticks"] == 1
    assert stats["no_prior_ticks"] == stats["below_target_ticks"] == 1
    assert stats["max_age_ms"] == dict(robot=14., diagnostics=37., motion=158.)
    assert stats["max_age_step"]["motion"] == 6 and stats["age_ge_120_ticks"]["motion"] == 2
    assert stats["max_unchanged_ticks"] == dict(robot=0, diagnostics=0, motion=6)
    assert stats["unchanged_ticks"] == dict(robot=0, diagnostics=0, motion=6)
    assert stats["max_unchanged_age_ms"] == dict(robot=0., diagnostics=0., motion=158.)
    assert stats["max_unchanged_ms"]["motion"] == 144.


@pytest.mark.parametrize("bad", [
    "missing", "extra", "geometry", "budget", "type", "shape", "negative", "omitted", "sum",
    "too_many", "empty", "flag", "short", "early", "before_done", "reverse", "overlap", "late",
    "regression", "receipt", "future", "source_type",
])
def test_cannot_credit_inconsistent_services(bad):
    r = dict(step_count=10, refine=deepcopy(PROFILE))
    a = clocks(10)
    if bad == "missing":
        del r["refine"]
    elif bad == "extra":
        r["refine"]["unverified"] = True
    elif bad == "geometry":
        r["refine"]["geometry"]["profile"] = "old"
    elif bad == "budget":
        r["refine"]["service"]["budget_ns"] = 1e6  # Must be integer nanoseconds.
    elif bad == "type":
        a["service_budget_hit"] = np.zeros(10, int)
    elif bad == "shape":
        a["service_start_ns"] = a["service_start_ns"][:, None]
    elif bad == "negative":
        a["service_prior"][1], a["service_polls"][1] = -1, 7
    elif bad == "omitted":
        a["service_polls"][1], a["spins"][1] = 0, 4
    elif bad == "sum":
        a["spins"][1] = 5
    elif bad == "too_many":
        a["service_polls"][1], a["spins"][1] = 3, 7
    elif bad == "empty":
        a["service_prior"][1], a["service_polls"][1] = 6, 0
    elif bad == "flag":
        a["service_budget_hit"][1] = True
    elif bad == "short":
        a["service_polls"][1], a["spins"][1] = 1, 5
    elif bad == "early":
        a["service_start_ns"][1] -= 1
    elif bad == "before_done":
        a["done_ns"][1] = a["service_start_ns"][1]+1
    elif bad == "reverse":
        a["service_end_ns"][1] = a["service_start_ns"][1]-1
    elif bad == "overlap":
        a["service_end_ns"][1] = a["tick_ns"][2]+1
        a["service_budget_hit"][1] = True
    elif bad == "late":
        r["elapsed_s"] = .1
    elif bad == "regression":
        a["source_ms"][2, 1] = a["source_ms"][1, 1]-1
    elif bad == "receipt":
        a["source_ms"][1, 0] = a["source_ms"][0, 0]+1
    elif bad == "future":
        a["source_ms"][1, 2] = a["service_end_ns"][0]//MS+1
    elif bad == "source_type":
        a["source_ms"] = a["source_ms"].astype(float)
    with pytest.raises(ValueError):
        verify_service(r, a)


def trial(root, run="a", shift=.01):
    path, r, a, m = recording(root, run=run, shift=shift)
    n = r["step_count"]
    r.update(turn=TURN, refine=deepcopy(PROFILE))
    a.update(clocks(n), turn_request=a["policy_input"].copy(), foot_mask=np.ones(n, int),
             turn_tick=np.zeros(n, int))
    m["events"][-1]["detail"]["goal"]["path"] = m["segments"][-1]["path"]
    # HOME starts after k=137. Keep M16's first reduced tick in stand, then
    # turn with a measured signed yaw change and transition to translation.
    a["turn_request"][138:140, 2] = np.float32(.92)
    a["turn_request"][140, 0] = np.float32(.3)
    a["turn_tick"][138:140] = [1, 2]
    cmd = a["turn_request"].copy()
    cmd[138:140, 2] *= np.array([1, 2])/25
    a["command"] = a["policy_input"] = cmd
    a["quat"][139:, [0, 3]] = [np.cos(.04), np.sin(.04)]
    a["stand_blend"][139:] = np.clip((np.arange(139, n)-157)/25, 0., 1.)
    motion = cmd.any(axis=1)
    a.update(lease_watched=motion, lease_zero_grant=~motion, authority_active=motion,
             lease_nav_generation=motion.astype(int))
    now = (a["done_ns"]//MS)-4
    a["lease_ms"] = np.column_stack((now, now-20, now+60))
    delivered = motion & (np.arange(n) > 5)
    a["delivered"] = delivered.cumsum()
    decisions = []
    for k in np.flatnonzero(delivered):
        t = int(now[k])
        decisions.append(dict(received_ns=(t-20)*MS, due_ns=t*MS, delivery_ns=t*MS,
                              issued_ms=t-20, expires_ms=t+60, active=True,
                              velocity=a["turn_request"][k].tolist(), seq=len(decisions)+1,
                              generation=1, retired=False))
    r["robustness"].update(start_ns=int(now[5]+21)*MS, twists=len(decisions), decisions=decisions)
    r["disturbance_check"] = verify_trial(r, a)
    r["timing_check"] = verify_timing(r, a, m)
    save(path, r, a, m)
    return path, r, a, m


def test_batch_and_cli_keep_m16_checks_and_repetition_rules(tmp_path):
    one, *_ = trial(tmp_path/"first")
    two, *_ = trial(tmp_path/"second", "b", .02)
    batch = summarize([one, two], "delay20")
    assert batch["passed"] and batch["repeat_passed"], batch["runs"]
    assert not batch["policy_approved"] and not batch["hardware_approved"]
    assert batch["refine"] == PROFILE and batch["turn"] == TURN
    assert all(r["service"]["polls"] and r["initial_turn"]["forward_handoff"] for r in batch["runs"])
    assert summarize([one, one], "delay20")["counts"]["duplicate"] == 1
    config = two/"nav2_m10.yaml"
    config.write_text(config.read_text().replace("RPP", "different"))
    assert summarize([one, two], "delay20")["errors"] == ["mixed conditions"]
    cli = [sys.executable, "-B", str(Path(__file__).with_name("refine_audit.py")), "--name", "delay20"]
    single = subprocess.run([*cli, str(one)], capture_output=True, text=True, check=True)
    assert not json.loads(single.stdout)["repeat_passed"]
    missing = subprocess.run([*cli, str(one), str(tmp_path/"missing")], capture_output=True, text=True)
    assert missing.returncode == 1 and json.loads(missing.stdout)["counts"]["missing"] == 1


@pytest.mark.parametrize("case", ["old", "incomplete", "no_yaw", "contact", "failed"])
def test_service_cannot_promote_old_incomplete_or_unsafe_results(tmp_path, case):
    path, r, a, m = trial(tmp_path/"case")
    if case == "old":
        r.pop("refine")
    elif case == "incomplete":
        a.pop("service_end_ns")
    elif case == "no_yaw":
        a["quat"][:] = [1., 0., 0., 0.]
    elif case == "contact":
        r["self_contacts"] = 1
    else:
        r["passed"] = False
        r["last_reason"] = "STATE_STALE"
    save(path, r, a, m)
    batch = summarize([path], "delay20")
    assert not batch["passed"] and not batch["repeat_passed"]
    row, = batch["runs"]
    if case in ("old", "incomplete"):
        assert row["status"] == "invalid"
    else:
        assert row["service"]["max_age_ms"]["motion"] == 14.
        assert row["status"] == "failed"


@pytest.mark.parametrize("profile", [True, False])
def test_original_turn_report_never_credits_refined_geometry(tmp_path, profile):
    import turn_audit

    path, r, a, m = trial(tmp_path/"case")
    if not profile:
        r.pop("refine")
        save(path, r, a, m)
    batch = turn_audit.summarize([path], "delay20")
    assert not batch["passed"] and "refine_audit.py" in batch["runs"][0]["error"]

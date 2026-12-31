# SPDX-License-Identifier: Apache-2.0
"""Offline M14 trace checks and fault injection constraints. No ROS graph."""
import json
from pathlib import Path
import subprocess

import numpy as np
import pytest

from delay_trial import delayed_receiver
from robustness_audit import summarize
from robustness_trial import verify_delivery
from test_delay_trial import Receiver, expired_trace
from test_robustness_audit import make_case
from test_velocity_lease import SPEED, decision
from timing_trial import verify_timing


def test_expired_zero_between_physics_samples_does_not_look_like_lost_motion():
    time = [1000]
    nav = delayed_receiver(Receiver, 20, clock=time)
    msg = decision()
    nav._on_cmd(msg.twist)
    nav._on_motion(msg)
    assert nav.command_with_generation()[0] == SPEED and not nav.sampled_zero
    time[0] = 1020
    stop = decision(seq=2, issued_ms=1020, expires_ms=1100)
    stop.twist.linear.x = 0.
    nav._on_motion(stop)
    time[0] = 1100
    assert not any(nav.command_with_generation()[0])
    assert nav.sampled_retired and nav.sampled_zero


@pytest.mark.parametrize("bad", ["reactivate", "no_stop", "wrong_generation", "stale_stop", "backlog",
                                 "missing", None])
def test_prompt_hold_requires_new_traffic_but_no_new_grant(bad):
    e, a = expired_trace()
    restored = e["decisions"][-1]
    restored.update(active=False, velocity=(0., 0., 0.), expires_ms=2040)
    if bad == "reactivate":
        restored.update(active=True, velocity=SPEED, expires_ms=2120)
    elif bad == "no_stop":
        restored["velocity"] = SPEED
    elif bad == "wrong_generation":
        restored["generation"] += 1
    elif bad == "stale_stop":
        restored["issued_ms"] -= 100
    elif bad == "backlog":
        restored["delivery_ns"] += 100 * 10**6
        a["delivered"][52:57] = 1
    elif bad == "missing":
        e["decisions"].pop()
        a["delivered"][a["delivered"] > 1] = 1
    if bad:
        with pytest.raises(ValueError):
            verify_delivery(e, a, 120, prompt=True)
    else:
        assert verify_delivery(e, a, 120, prompt=True)["recovered_seq"] == restored["seq"]
        with pytest.raises(ValueError):
            verify_delivery(e, a, 120)  # M13 still requires fresh active traffic.


def timing_case(root):
    case = root / "delay20"
    r, a = make_case(root, "delay20")
    report = json.loads((case / "mission.json").read_text())
    n = r["step_count"]
    now = a["lease_ms"][:, 0]
    moving = a["policy_input"].any(axis=1)
    a.update(tick_ns=(now-2)*10**6, entered_ns=(now-1)*10**6, done_ns=(now+4)*10**6,
             source_ms=np.tile(now[:, None]-10, (1, 3)), spins=np.ones(n, int),
             authority_active=moving.copy(), lease_nav_generation=moving.astype(int),
             lease_watched=moving.copy(), lease_latched=np.zeros(n, bool),
             lease_zero_grant=~moving, generation=np.ones(n, int))
    r["timing"] = dict(probe_step=None, rejected={})
    r["timing_check"] = verify_timing(r, a, report)
    return r, a


@pytest.mark.parametrize("problem", ["tick_ns", "done_ns", "source_ms", "spins", "lease_watched",
                                     "latch", "report", None])
def test_timing_audit_excludes_mixed_records_and_unobserved_cycles(tmp_path, problem):
    r, a = timing_case(tmp_path)
    case = tmp_path / "delay20"
    if problem == "report":
        r["timing_check"]["period_max_ms"] = 10.
    elif problem == "latch":
        a["lease_latched"][-1] = True
    elif problem:
        a[problem][10] = 0
    (case / "result.json").write_text(json.dumps(r))
    np.savez_compressed(case / "trace.npz", **a)
    assert not summarize(tmp_path, ["delay20"])["passed"]
    summary = summarize(tmp_path, ["delay20"], timing=True)
    assert summary["passed"] is (problem is None)
    if not problem:
        assert not summary["full_short_matrix"]
        assert summary["runs"][0]["timing"]["period_max_ms"] == 20.
        assert not summarize(tmp_path, timing=True)["passed"]


@pytest.mark.parametrize("args", [["baseline"], ["delay120", "delay20"], ["combined37"], ["hardware"]])
def test_unknown_timing_trial_rejected_before_build(args):
    proc = subprocess.run(["bash", str(Path(__file__).with_name("verify_sim.sh")), "--gait-timing", *args],
                          capture_output=True, text=True, timeout=5)
    assert proc.returncode == 2 and "Usage:" in proc.stderr and not proc.stdout

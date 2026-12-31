# SPDX-License-Identifier: Apache-2.0
"""The fixed M18 timestamp comparison never creates a new mission result."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

import freshness_baseline as baseline
from test_fastdds_audit import recording
from test_settle_audit import save


@pytest.mark.parametrize("source", range(3))
def test_age_is_measured_at_input_and_only_nonzero_inputs_change(source):
    now = np.array([200., 399.999, 500., 599.999, 800.])
    source_ms = np.tile(np.array([200, 300, 400, 500, 800])[:, None], 3)
    source_ms[3, source] = 600  # Future.
    source_ms[4, source] = 670  # Already stopped.
    source_ms[2] = 480
    source_ms[2, source] = 400
    cmd = np.ones((5, 3))
    cmd[-1] = 0
    a = dict(lease_ms=np.column_stack([now, now-40, now+40]), source_ms=source_ms, policy_input=cmd)
    summary = baseline.compare(dict(held_step=None), a)
    assert summary["blocked_ticks"] == 3 and summary["changed_input_ticks"] == [2, 3]
    assert summary["blocked_by_source"][baseline.SOURCES[source]] == 3
    assert summary["moving_peak_age_ms"][baseline.SOURCES[source]] == 100
    assert cmd[2].all() and cmd[3].all()


def hold():
    # A delayed command subscriber still has 52 ms of original lease.
    # The separate patrol subscriber has an older observation.
    n, k = 7, 3
    r = dict(held_step=k, last_reason="STATE_STALE", mission=dict(status="HELD", reason="STATE_STALE"),
             phases=[dict(step=k, phase="HELD")], hold_observation_s=.06, drift_after_hold_m=.04,
             robustness=dict(decisions=[dict(seq=2237, issued_ms=529), dict(seq=2238, issued_ms=549)]))
    now = np.arange(n)*32+461
    a = dict(lease_ms=np.column_stack([now, now-28, now+52]), source_ms=np.tile(now[:, None]-5, 3),
             done_ns=(now+24)*baseline.MS, service_prior=np.array([3, 0, 0, 0, 0, 8, 3]),
             delivered=np.array([0, 0, 0, 1, 2, 2, 2]), policy_input=np.zeros((n, 3)),
             xyz=np.zeros((n, 3)), service_polls=np.full(n, 6))
    a["xyz"][k+1, 0] = .04
    a["policy_input"][k, 0] = .45
    a["source_ms"][:k+1, 2] = 449
    return r, a


def test_hold_preserves_the_input_prior_to_detection_and_distinct_receive_paths():
    r, a = hold()
    out = baseline.compare(r, a)
    h = out["hold"]
    assert out["changed_input_ticks"] == [3] and h["would_veto"]
    assert h["recorded_input"] == [.45, 0, 0] and not h["zero_from_hold"] and h["zero_from_next_step"]
    assert h["age_at_input_ms"]["motion"] == 108 and h["age_at_done_ms"]["motion"] == 132
    assert h["receiver"]["issue_minus_patrol_ms"] == 80 and h["receiver"]["last_delivered"]["seq"] == 2237
    assert h["receiver"]["expiry_ms"] - h["receiver"]["sample_ms"] == 52
    assert h["prior_unpolled_steps"] == 2 and h["unpolled_span"] == dict(first=1, last=4, ticks=4)
    assert h["max_displacement_m"] == .04 and h["observation_s"] == .06
    a["delivered"][3] = 0
    a["policy_input"][4, 0] = .3
    h = baseline.compare(r, a)["hold"]
    assert not h["zero_from_next_step"] and h["receiver"]["last_delivered"] is None


@pytest.mark.parametrize("fault", ["reason", "step", "duration", "drift"])
def test_hold_cannot_be_relabelled_or_shortened(fault):
    r, a = hold()
    if fault == "reason":
        r["last_reason"] = "MOTION_LEASE_EXPIRED"
    elif fault == "step":
        r["held_step"] += 1
    elif fault == "duration":
        r["hold_observation_s"] = 0.
    else:
        r["drift_after_hold_m"] = 0.
    with pytest.raises(ValueError, match="hold"):
        baseline.compare(r, a)


@pytest.mark.parametrize("fault", ["runtime", "resources", "source", "delivery", "report", "m19", "trace"])
def test_recheck_original_m18_files_before_comparing(tmp_path, fault):
    path, r, a, mission, data = recording(tmp_path, 0)
    if fault == "runtime":
        r["fastdds"]["publishers"]["/cmd_vel"]["owner"] = "other"
    elif fault == "resources":
        data["started_ns"] = int(a["tick_ns"][0])+1
        (path/"resources.json").write_text(json.dumps(data))
    elif fault == "source":
        a["source_ms"][7, 1] += 200
    elif fault == "delivery":
        r["robustness"]["decisions"][0]["delivery_ns"] += 1
    elif fault == "report":
        r["disturbance_check"] = {}
    elif fault == "m19":
        r["freshness"] = {}
    else:
        a["decision_received_ns"] = a["tick_ns"]
    save(path, r, a, mission)
    report = baseline.summarize([path])
    assert not report["complete"] and not report["passed"] and report["counts"] == {"invalid": 1}
    assert not report["unique_recordings"] and "baseline" not in report["runs"][0]


def test_cli_preserves_failures_and_duplicates(tmp_path):
    first = recording(tmp_path, 0)[0]
    second, r, a, mission, _ = recording(tmp_path, 1)
    r.update(passed=False, last_reason="STATE_STALE")
    save(second, r, a, mission)
    cmd = [sys.executable, "-B", str(Path(baseline.__file__)), str(first)]
    clean = json.loads(subprocess.check_output(cmd, text=True))
    assert clean["passed"] and clean["complete"] and not clean["closed_loop"] and not clean["physics_replayed"]
    assert not clean["hardware_approved"] and not clean["policy_approved"]
    result = subprocess.run([*cmd, str(second)], capture_output=True, text=True)
    report = json.loads(result.stdout)
    assert result.returncode == 1 and report["complete"] and not report["passed"]
    assert report["failed_recordings"] == 1 and report["runs"][1]["reason"] == "STATE_STALE"
    report = baseline.summarize([first, second, second, tmp_path/"missing"])
    assert not report["complete"] and report["unique_recordings"] == 2 and report["failed_recordings"] == 1
    assert report["counts"] == dict(succeeded=1, failed=1, duplicate=1, missing=1)
    assert not baseline.summarize([])["complete"]

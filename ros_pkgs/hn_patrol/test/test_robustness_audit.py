# SPDX-License-Identifier: Apache-2.0
"""M13 evidence checks, with the same tiny patrol fixtures as the M12 audit."""
from contextlib import ExitStack
from dataclasses import asdict
import gc
import json
from pathlib import Path
import subprocess

import numpy as np
import pytest

from repeat_audit import summarize as repeat
from robustness_audit import summarize
from robustness_trial import CASES, Robustness, conditions, verify_trial
from sensor_trial import GyroNoise
from test_repeat_audit import make


def make_case(root, name, *, run="a", offset=.01):
    case = make(root/name, run, offset=offset)
    r = json.loads((case/"result.json").read_text())
    with np.load(case/"trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    n = r["step_count"]
    c = CASES[name]
    inertia = np.array([.08, .06, .04])
    sizes = [.08, .12, .20]
    squares = np.square(sizes)
    before = dict(total_mass_kg=12., body_mass_kg=2., body_inertia_kg_m2=inertia.tolist(), sliding_friction=.85)
    after = dict(total_mass_kg=12.+c.payload_kg, body_mass_kg=2.+c.payload_kg, sliding_friction=c.friction,
                 body_inertia_kg_m2=(inertia + c.payload_kg * (squares.sum() - squares) / 12).tolist())
    plant = dict(before=before, after=after, payload_box_principal_m=sizes, friction=c.friction,
                 payload_kg=c.payload_kg, hardware_approved=False)
    r.update(robustness=dict(name=name, plant=plant, conditions=asdict(c), contacts=n, delay_after_step=None),
             tracking="margin", peak_tilt_deg=6., self_contacts=0, mission_sim_s=n/50)
    r["audit"]["feedback"].update({k: dict(outside_steps=0) for k in ("upstream_model", "velocity", "soft")})
    g = GyroNoise(c.sigma_rad_s, c.seed)
    noise = np.array([g.sample(dict(base_ang_vel_b=np.zeros(3)))["base_ang_vel_b"] for _ in range(n)])
    trace.update(gyro_noise=noise, gyro_input=noise.copy(), foot_contacts=np.arange(1, n+1))
    if name == "delay20":
        ticks = np.arange(n)
        clock = 1000 + 20*ticks
        motion = (ticks >= 7) & (ticks <= 27)
        decisions = [dict(received_ns=(i-20)*10**6, due_ns=i*10**6, delivery_ns=i*10**6, issued_ms=i-20,
                          expires_ms=i+60, active=True, velocity=[.3, 0., 0.], seq=k, generation=1, retired=False)
                     for k, i in enumerate(clock[motion].tolist(), 1)]
        trace["command"][motion, 0] = trace["policy_input"][motion, 0] = np.float32(.3)
        trace.update(lease_ms=np.column_stack((clock, clock-20, clock+60)), delivered=motion.cumsum(),
                     lease_retired=np.zeros(n, bool), lease_generation=np.ones(n, int))
        r["robustness"].update(start_ns=1105*10**6, delay_after_step=5, dispatch_ms=2, twists=21, decisions=decisions)
    r["disturbance_check"] = verify_trial(r, trace)
    (case/"result.json").write_text(json.dumps(r))
    np.savez_compressed(case/"trace.npz", **trace)
    return r, trace


def test_cross_condition_comparison_is_not_a_repeat(tmp_path):
    make_case(tmp_path, "baseline")
    make_case(tmp_path, "friction", run="b", offset=.02)
    make_case(tmp_path, "payload", run="c", offset=.03)
    make_case(tmp_path, "gyro37", run="d", offset=.04)
    make_case(tmp_path, "delay20", run="e", offset=.05)
    r = summarize(tmp_path, ["baseline", "friction", "payload", "gyro37", "delay20"])
    assert r["passed"] and not r["full_short_matrix"] and r["completed"] == 5
    assert not r["policy_approved"] and not r["hardware_approved"]
    assert repeat([tmp_path/"baseline", tmp_path/"friction"])["errors"] == ["mixed conditions"]
    full = summarize(tmp_path)
    assert not full["passed"] and sum(row["status"] == "missing" for row in full["runs"]) == 4


@pytest.mark.parametrize("problem", ["timer", "twist", "time", "generation", "renewal"])
def test_delayed_evidence_must_match_receiver_snapshot(tmp_path, problem):
    r, trace = make_case(tmp_path, "delay20")
    if problem == "timer":
        r["robustness"]["dispatch_ms"] = 20
    elif problem == "twist":
        r["robustness"]["decisions"][1]["velocity"][0] += .1
    elif problem == "time":
        trace["delivered"][7] = 0
    elif problem == "generation":
        trace["lease_generation"][7] += 1
    elif problem == "renewal":
        trace["lease_ms"][7, 1:] += 1
    (tmp_path/"delay20"/"result.json").write_text(json.dumps(r))
    np.savez_compressed(tmp_path/"delay20"/"trace.npz", **trace)
    assert not summarize(tmp_path, ["delay20"])["passed"]


def test_reject_duplicate_traces_and_mixed_library(tmp_path):
    make_case(tmp_path, "baseline")
    make_case(tmp_path, "friction", run="b")
    summary = summarize(tmp_path, ["baseline", "friction"])
    assert not summary["passed"] and summary["completed"] == 1
    for names in [[], ["library", "baseline"], ["baseline", "baseline"], ["unknown"]]:
        with pytest.raises(ValueError):
            summarize(tmp_path, names)
    assert conditions("library") == CASES["combined13"]


def test_only_long_recording_defers_old_generation_and_restores_on_abort():
    original = gc.get_threshold()
    enabled = gc.isenabled()
    with pytest.raises(RuntimeError, match="abort"), ExitStack() as stack:
        Robustness("combined13").prepare_recording(stack)
        assert gc.get_threshold() == original
        Robustness("library").prepare_recording(stack)
        assert gc.get_threshold() == (*original[:2], 60_000)
        assert gc.isenabled() == enabled
        raise RuntimeError("abort")
    assert gc.get_threshold() == original


@pytest.mark.parametrize("name", ["baseline", "gyro13", "payload", "friction"])
def test_invalid_records_do_not_prevent_audit_of_remaining_cases(tmp_path, name):
    r, trace = make_case(tmp_path, name)
    make_case(tmp_path, "gyro37", run="b", offset=.02)
    if name == "baseline":
        trace["foot_contacts"][:] = 0
    elif name == "gyro13":
        trace["gyro_input"][8] = 0.
    elif name == "payload":
        r["robustness"]["plant"]["after"]["body_inertia_kg_m2"][2] += .01
    elif name == "friction":
        r["robustness"]["plant"]["after"]["sliding_friction"] = .85
    (tmp_path/name/"result.json").write_text(json.dumps(r))
    np.savez_compressed(tmp_path/name/"trace.npz", **trace)
    result = summarize(tmp_path, [name, "gyro37"])
    assert not result["passed"] and result["completed"] == 1
    assert [row["status"] for row in result["runs"]] == ["invalid", "succeeded"]


def test_no_claim_of_full_success_for_stopped_or_incomplete_record(tmp_path):
    r, _ = make_case(tmp_path, "payload")
    r["passed"] = False
    (tmp_path/"payload"/"result.json").write_text(json.dumps(r))
    report = summarize(tmp_path, ["payload"])
    assert report["completed"] == 0 and not report["passed"]


def test_mission_success_cannot_override_self_contact(tmp_path):
    r, _ = make_case(tmp_path, "payload")
    r["self_contacts"] = 3
    (tmp_path/"payload"/"result.json").write_text(json.dumps(r))
    report = summarize(tmp_path, ["payload"])
    row, = report["runs"]
    assert not report["passed"] and report["completed"] == 0 and row["recorded_status"] == "SUCCEEDED"
    assert row["self_contact_steps"] == 3 and "self-contact" in row["error"]


@pytest.mark.parametrize("args", [["gyro"], ["baseline", "2"], ["combined"], ["library", "37"]])
def test_cli_rejects_unknown_presets_before_build(args):
    script = Path(__file__).with_name("verify_sim.sh")
    proc = subprocess.run(["bash", str(script), "--gait-robust", *args],
                          capture_output=True, text=True, timeout=5)
    assert proc.returncode == 2 and "Usage:" in proc.stderr and not proc.stdout

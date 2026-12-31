# SPDX-License-Identifier: Apache-2.0
"""Test M20 physical evidence with a single stateful stand-in for MuJoCo."""
from dataclasses import asdict
import json
import sys
from types import SimpleNamespace as Fields

import numpy as np
import pytest

import queue_replay
from robustness_trial import CASES
from sensor_trial import GyroNoise
from test_freshness_trial import fresh_recording
from test_robustness_audit import make_case
from test_settle_audit import save


def run(tmp_path, monkeypatch, *, case="complete", defect=None):
    path, r, a, mission = fresh_recording(tmp_path, 0)
    assets = json.loads((path / "assets.json").read_text())
    monkeypatch.setattr(queue_replay, "validate_assets", lambda *_: assets)
    n, warmup = r["step_count"], 3
    # Include charging and a second set of VERIFY windows on one clock.
    # Only phase boundaries enter the physical replay. The database and
    # route validators have their own full-duration fixtures.
    phases = r["phases"]
    phases.pop()
    phases.append(dict(step=156, phase="CHARGING"))
    if case == "complete":
        phases.append(dict(step=160, phase="UNDOCK"))
        for k, goal in zip((162, 168, 174), ("W1", "W2", "HOME")):
            phases.extend([dict(step=k, phase="NAV", goal=goal), dict(step=k+2, phase="VERIFY", goal=goal)])
        phases.append(dict(step=n-1, phase="IDLE"))
    else:
        phases.append(dict(step=n-1, phase="HELD"))
        r["last_reason"] = "CHARGE_STALLED"
    a["settle_verify"][157:] = False
    for current, following in zip(phases, phases[1:]):
        if current["phase"] == "VERIFY":
            a["settle_verify"][current["step"]+1:following["step"]+1] = True
    a["torque"] = np.arange(n*12, dtype=float).reshape(n, 12)/100
    a["t"] = (warmup+np.arange(1, n+1))/50
    a["foot_contacts"] += warmup
    c = CASES["combined13"]
    plant = make_case(tmp_path, "payload")[0]["robustness"]["plant"]
    plant["friction"] = plant["after"]["sliding_friction"] = c.friction
    r["robustness"].update(name="combined13", conditions=asdict(c), plant=plant, contacts=warmup+n)
    noise = GyroNoise(c.sigma_rad_s, c.seed)
    a["gyro_noise"] = np.array([noise.sample(dict(base_ang_vel_b=np.zeros(3)))["base_ang_vel_b"]
                                for _ in range(n+warmup)])[warmup:]
    a["gyro_input"] = a["gyro_noise"].copy()
    a["gyro_input"][1:] += a["omega"][:-1]
    scans = (warmup+n)*2//5
    r.update(queue=dict(case=case), applied_v01_checked=n+warmup, contact_examples=[], contact_steps=700,
             peak_torque_nm=28., lidar_scans=scans, lidar_points=8*scans, obstacle_points=2*scans)
    r["audit"].update(samples=n+warmup)
    r["audit"]["feedback"]["samples"] = (n+warmup)*16
    started = []

    class Plant:
        def __init__(self, *args, comparison, trial, refine, settle_wait):
            assert comparison and refine and settle_wait == 5 and not started
            started.append(True)
            self.refine, self.trial, trial.plant = refine, trial, plant
            self.io = Fields(joints=r["joint_order"], foot_links=r["turn"]["feet"])
            self.audit = Fields(substeps=0, observed={}, digest=r["audit"]["sha256"], summary=lambda: r["audit"])
            self.contact_examples, self.contact_steps, self.self_contacts = [], 700, 0
            self.actor_steps, self.corrected = r["actor_steps"], r["projected_steps"]
            self.peak_torque, self.peak_tilt = 28., r["peak_tilt_deg"]
            self.steps = self.scans = self.points = self.obstacles = 0

        def step(self, command, *, verifying):
            k = self.steps-warmup
            self.steps += 1
            self.audit.substeps += 16
            self.trial.contacts += 1
            previous = a["omega"][k-1] if k > 0 else np.zeros(3)
            self.trial.gyro_input = self.trial.gyro.sample(dict(base_ang_vel_b=previous))["base_ang_vel_b"]
            if k < 0:
                assert not any(command) and not verifying
                return
            assert verifying == a["settle_verify"][k]
            self.stand_blend, self.still = a["stand_blend"][k], bool(a["joint_dwell"][k])
            self.pos, self.raw, self.target = a["xyz"][k], a["raw"][k], a["target"][k]
            self.data = Fields(time=self.steps/50, qpos=np.r_[self.pos, a["quat"][k]], ctrl=a["torque"][k])
            return dict(joint_pos=a["q"][k], joint_vel=a["dq"][k], base_lin_vel_b=a["velocity"][k],
                        base_ang_vel_b=a["omega"][k], command=command)

        def scan(self):
            assert self.steps % 5 in (0, 3)
            self.scans += 1
            self.points += 8
            self.obstacles += 2

    monkeypatch.setitem(sys.modules, "mujoco_gait", Fields(Gait=Plant))
    monkeypatch.setattr(queue_replay, "support", lambda _: 1)
    saved = {key: value.copy() for key, value in a.items()}
    if defect in ("q", "dq", "raw", "target", "xyz", "torque"):
        saved[defect][170, -1] += .001
    elif defect == "missing":
        del saved["torque"]
    elif defect == "clock":
        saved["t"][160:] -= 3.
    elif defect == "phase":
        saved["settle_verify"][165] = False
    elif defect == "profile":
        r["robustness"]["name"] = "delay20"
    elif defect == "failed":
        r["passed"] = False
    elif defect:
        r[defect] += 1
    save(path, r, saved, mission)
    return queue_replay.replay(tmp_path, tmp_path, path)


@pytest.mark.parametrize("case,count", [("complete", 6), ("stall", 3)])
def test_queue_preserves_a_single_warmup_and_sensor_clock(tmp_path, monkeypatch, case, count):
    result = run(tmp_path, monkeypatch, case=case)
    assert result["replay_match"] and result["recorded_passed"] and result["warmup_steps"] == 3
    assert result["physics_steps"] == 16*(result["mission_steps"]+3)
    assert len(result["verify_windows"]) == count
    assert not result["hardware_approved"] and not result["policy_approved"]
    json.dumps(result, allow_nan=False)


def test_matching_physics_cannot_promote_a_failed_attempt(tmp_path, monkeypatch):
    result = run(tmp_path, monkeypatch, defect="failed")
    assert result["replay_match"] and not result["recorded_passed"]


@pytest.mark.parametrize("defect", ["q", "dq", "xyz", "raw", "target", "torque", "missing", "phase", "clock",
                                    "profile", "peak_torque_nm", "contact_steps", "self_contacts", "lidar_scans",
                                    "lidar_points", "obstacle_points"])
def test_reject_changed_physics_or_reset_after_charge(tmp_path, monkeypatch, defect):
    with pytest.raises(ValueError):
        run(tmp_path, monkeypatch, defect=defect)

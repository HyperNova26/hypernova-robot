#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M20. Replay one continuous campus SIM from startup through the queue.

No ROS or device access. A match reproduces the saved physical trajectory,
including failed attempts. It does not establish the queue's logical outcome.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import fastdds_audit
from freshness_trial import verify_window
from gait_assets import SCENE, validate_assets
from library_replay import check_trace
from refine_audit import verify_service
from robustness_trial import Robustness, require, verify_trial
from stand_replay import ArrivalReplay
from turn_trial import support


def _step(gait, command, verifying=False):
    measured = gait.step(command, verifying=verifying)
    # The scan clock also runs during startup and the charging interval.
    if gait.steps * 2 // 5 != (gait.steps - 1) * 2 // 5:
        gait.scan()
    return measured


def replay(root, data, recording):
    """Run one policy, actuator, noise stream and MuJoCo state without a reset."""
    assets = validate_assets(root, data)
    require(assets == json.loads((recording / "assets.json").read_text()), "different M20 SIM assets")
    result = json.loads((recording / "result.json").read_text())
    with np.load(recording / "trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    case = result["queue"]["case"]
    require(case in ("complete", "stall") and result["case"] == "patrol"
            and result["hardware_approved"] is False and result["policy_approved"] is False
            and type(result["passed"]) is bool and result["station"] == [-48.46, 119.61]
            and result["robustness"]["name"] == "combined13" and result["freshness"]["mode"] == "latest",
            "wrong M20 SIM profile")
    n = result["step_count"]
    require(type(n) is int and type(result["applied_v01_checked"]) is int, "invalid policy tick count")
    warmup = check_trace(result, trace)
    torque = trace.get("torque")
    require(torque is not None and torque.shape == (n, 12) and torque.dtype.kind == "f"
            and np.isfinite(torque).all(), "invalid 12-axis torque trace")
    verify_service(result, trace)
    fastdds_audit.runtime(result["fastdds"])
    verify_trial(result, trace)
    verify_window(result, trace)
    arrival = ArrivalReplay(result, trace)

    from mujoco_gait import Gait
    trial = Robustness(result["robustness"]["name"])
    gait = Gait(root, data / SCENE, result["station"], comparison=True, trial=trial,
                settle_wait=arrival.wait, refine=True)
    require(gait.refine and trial.plant == result["robustness"]["plant"], "different M20 contact model")
    require(list(gait.io.joints) == result["joint_order"] and gait.audit.digest == result["audit"]["sha256"]
            and list(gait.io.foot_links) == result["turn"]["feet"], "different M20 joints, limits or feet")
    for _ in range(warmup):
        _step(gait, (0., 0., 0.))
    for i, command in enumerate(trace["policy_input"]):
        measured = _step(gait, command, arrival.enter(i, gait))
        arrival.observe(i, gait, measured)
        # ctrl is the last of the 16 substeps. peak_torque_nm below covers
        # all 16, including any transient absent from the 50 Hz samples.
        signals = dict(t=gait.data.time, xyz=gait.pos, quat=gait.data.qpos[3:7],
                       q=measured["joint_pos"], dq=measured["joint_vel"], torque=gait.data.ctrl,
                       raw=gait.raw, target=gait.target, command=measured["command"],
                       velocity=measured["base_lin_vel_b"], omega=measured["base_ang_vel_b"],
                       gyro_noise=trial.gyro.last, gyro_input=trial.gyro_input,
                       foot_mask=support(gait), foot_contacts=trial.contacts, joint_dwell=gait.still)
        for key, actual in signals.items():
            require(np.array_equal(actual, trace[key][i]), f"M20 replay diverged at tick {i}, signal {key}")

    summary = dict(actor_steps=gait.actor_steps, projected_steps=gait.corrected, peak_tilt_deg=gait.peak_tilt,
                   peak_torque_nm=gait.peak_torque, contact_steps=gait.contact_steps, self_contacts=gait.self_contacts,
                   contact_examples=gait.contact_examples, body_and_joints_stop=gait.still,
                   lidar_scans=gait.scans, lidar_points=gait.points, obstacle_points=gait.obstacles)
    for key, value in summary.items():
        require(value == result[key], f"different M20 {key}")
    require(gait.audit.summary() == result["audit"] and gait.audit.substeps == 16*(warmup+n),
            "different 800 Hz joint audit")
    return dict(replay_match=True, case=case, recorded_passed=result["passed"], recorded_reason=result["last_reason"],
                warmup_steps=warmup, mission_steps=n, physics_steps=gait.audit.substeps,
                self_contact_steps=gait.self_contacts, verify_windows=arrival.windows,
                hardware_approved=False, policy_approved=False, **summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(replay(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve()),
                     indent=2, allow_nan=False))

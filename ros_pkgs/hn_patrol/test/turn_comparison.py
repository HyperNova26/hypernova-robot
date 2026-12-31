#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline MuJoCo branches at the end of the W2 inspection. No ROS or new grants."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from gait_audit import POLICY_HZ
from library_replay import replay
from settling_probe import clone_gait
from turn_geometry import describe
from turn_trial import PROFILE, TurnRamp, support


ANGLE_RAD = 3.05
DURATION = 9 * POLICY_HZ


def simulate(gait, trace, start, rate, ramped):
    """Cross the two turn directions with two launch profiles at one physical state."""
    branch = clone_gait(gait)
    ramp = TurnRamp()
    masks, angles = [], []
    yaw, previous, peak_tilt, drift = 0., gait.yaw, 0., 0.
    prefix = 0
    for t in range(DURATION):
        request = (0., 0., rate)
        applied = ramp.apply(request, True, 1) if ramped else request
        state = branch.step(applied)
        k = start+t
        # Check every common leading tick against the recording. Once the
        # commands differ, the states are no longer expected to match.
        if prefix == t and k < len(trace["policy_input"]) and np.array_equal(applied, trace["policy_input"][k]):
            for key, value in (("xyz", branch.pos), ("quat", branch.data.qpos[3:7]),
                               ("q", state["joint_pos"]), ("dq", state["joint_vel"])):
                if not np.array_equal(value, trace[key][k]):
                    raise ValueError(f"turn clone diverged at {k} for {key}")
            prefix += 1
        yaw += math.remainder(branch.yaw - previous, math.tau)
        previous = branch.yaw
        angles.append(yaw)
        drift = max(drift, float(np.linalg.norm(branch.pos[:2]-gait.pos[:2])))
        tilt = math.degrees(math.acos(np.clip(branch.rotation[2, 2], -1., 1.)))
        peak_tilt = max(tilt, peak_tilt)
        masks.append(support(branch))
        if yaw * math.copysign(1., rate) >= ANGLE_RAD or branch.fault or tilt >= 35:
            break
    hits = {key: value.steps-gait.audit.observed[key].steps for key, value in branch.audit.observed.items()}
    return dict(rate_rad_s=rate, ramped=ramped, replay_prefix_ticks=prefix, duration_s=len(angles)/POLICY_HZ,
                reached=yaw * math.copysign(1., rate) >= ANGLE_RAD, yaw_change_rad=yaw,
                max_displacement_m=drift, peak_tilt_deg=peak_tilt, fault=branch.fault,
                self_contacts=branch.self_contacts-gait.self_contacts,
                substeps=branch.audit.substeps-gait.audit.substeps, outside_substeps=hits,
                support_ticks={name: sum(bool(m & (1 << i)) for m in masks)
                               for i, name in enumerate(PROFILE["feet"])},
                yaw_rad=angles, foot_mask=masks)


def loads(gait):
    """Last actuator input and the end-of-tick generalized forces after mj_forward."""
    data, indices = gait.data, gait.v
    return dict(actuator=data.qfrc_actuator[indices].copy(),
                constraint=data.qfrc_constraint[indices].copy(),
                passive=data.qfrc_passive[indices].copy(),
                bias=data.qfrc_bias[indices].copy(),
                support=support(gait))


def summarize_loads(samples, joints):
    """All constraint types are included. These are not individual foot forces."""
    if not samples:
        raise ValueError("empty turn load window")
    fields = ("actuator", "constraint", "passive", "bias")
    matrix = {k: np.array([r[k] for r in samples]) for k in fields}
    if any(v.shape != (len(samples), len(joints)) or not np.isfinite(v).all() for v in matrix.values()):
        raise ValueError("invalid joint forces")
    per_axis = {}
    for i, name in enumerate(joints):
        entry = {k+"_mean_nm": float(v[:, i].mean()) for k, v in matrix.items()}
        entry["peak_abs_actuator_nm"] = float(np.abs(matrix["actuator"][:, i]).max())
        per_axis[name] = entry
    return dict(ticks=len(samples), hz=POLICY_HZ, joints=per_axis,
                support_ticks={name: sum(bool(s["support"] & (1 << i)) for s in samples)
                               for i, name in enumerate(PROFILE["feet"])})


def compare(root, data, recording):
    result = json.loads((recording/"result.json").read_text())
    mission = json.loads((recording/"mission.json").read_text())
    with np.load(recording/"trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    turn = describe(result, trace, mission)
    if (result["case"] != "library" or not turn or result.get("settle", {}).get("wait_ticks") != 5
            or "timing" not in result or ("turn" in result) != ("turn_request" in trace)):
        raise ValueError("expected an M15 or M16 library departure from W2")
    k = turn["start_step"]
    rate = abs(turn["requested_rad_s"])
    if not .05 <= rate <= 1. or not trace["lease_watched"][k] or trace["lease_latched"][k]:
        raise ValueError("expected a guarded rotation")
    variants, samples = [], []
    first = max(k, turn["end_step"]+1-5*POLICY_HZ)

    def branch(tick, gait):
        # At callback k the simulator has just finished sample k-1.
        if first <= tick-1 <= turn["end_step"]:
            samples.append(loads(gait))
        if tick == k:
            if list(gait.io.foot_links) != PROFILE["feet"]:
                raise ValueError("different support foot order")
            for requested in (rate, -rate):
                for ramped in (False, True):
                    variants.append(simulate(gait, trace, k, requested, ramped))

    baseline = replay(root, data, recording, before_tick=branch)
    if len(variants) != 4 or not any(v["replay_prefix_ticks"] for v in variants):
        raise ValueError("unreproduced departure")
    if len(samples) != turn["end_step"] - first + 1:
        raise ValueError("incomplete turn load window")
    return dict(replay=baseline, loads=summarize_loads(samples, result["joint_order"]),
                initial_turn=turn, target_angle_rad=ANGLE_RAD, timeout_s=DURATION/POLICY_HZ,
                variants=variants, closed_loop=False, policy_approved=False, hardware_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve()),
                     indent=2, allow_nan=False))

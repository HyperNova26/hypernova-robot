#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""합성 평지에서 원본 정책과 각 명령 한계의 폐루프 보행을 비교합니다. 실기와 ROS는 사용하지 않습니다.

M2에서 준비한 소스·actor.npz·flat/scene/scene.xml을 사용합니다. --profile은 반복할 수 있습니다.
    python3 -B tools/simulate_joint_limits.py --root "$work" --steps 500 \
        --profile policies/hyper/joint_limits_v0.1.json --out "$work/limits-comparison.json"

매 실행을 같은 초기 자세에서 시작합니다. 현재 관측으로 actor를 다시 계산하고, 원본 last_action을
유지한 채 이번 스텝의 위치 목표만 PD 입력 직전에 투영합니다. 시뮬레이터 원본 파일은 변경하지 않습니다.
"""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import runpy
import sys
from unittest.mock import patch

os.environ["MUJOCO_GL"] = "disable"
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import mujoco
import numpy as np

from check_hyper_joint_limits import basic_checks, load_urdf_model, project, require, violations


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def projected(profile, names, raw):
    pose = project(profile, dict(zip(names, raw.tolist())))
    require(not violations(profile, pose, "command"), "infeasible projected command")
    return np.array([pose[name] for name in names], dtype=np.float64)


def excursions(names, samples, bounds):
    """Independent per-axis intervals. A measured excursion is not a rejected target."""
    lo, hi = np.asarray(bounds).T
    values = np.asarray(samples)
    margin = np.minimum(values - lo, hi - values)
    excess = np.maximum(0.0, -margin)
    outside = excess > 1e-10
    return {"samples": len(values), "outside_samples": int(np.any(outside, axis=1).sum()),
            "min_margin_rad": float(margin.min()), "closest_axis": names[margin.min(axis=0).argmin()],
            "outside_axis_samples": int(outside.sum()), "max_excursion_rad": float(excess.max()),
            "by_axis": {name: {"below": int((values[:, i] < lo[i] - 1e-10).sum()),
                               "above": int((values[:, i] > hi[i] + 1e-10).sum()),
                               "max_excursion_rad": float(excess[:, i].max())}
                        for i, name in enumerate(names)}}


def sampled_clearance(urdf, names, measured, search_m=0.005):
    """Replay measured angles in a separate robot-only model, never changing live contacts."""
    model = load_urdf_model(urdf)
    model.geom_margin[:] = search_m
    data = mujoco.MjData(model)
    data.qpos[2] = 1.0
    indices = [model.joint(name).qposadr[0] for name in names]
    minimum, pair, near = search_m, None, 0
    for row in measured:
        data.qpos[indices] = row
        mujoco.mj_fwdPosition(model, data)
        distances = [c for c in data.contact if c.dist < search_m]
        if distances:
            near += 1
            closest = min(distances, key=lambda c: c.dist)
            if closest.dist < minimum:
                minimum = float(closest.dist)
                pair = [model.body(int(model.geom_bodyid[g])).name for g in (closest.geom1, closest.geom2)]
    return {"search_m": search_m, "near_substeps": near, "min_distance_capped_m": minimum,
            "closest_pair": pair}


def coupling(profile, names, samples, kind="command"):
    """Evaluate the front thigh cap using the simultaneous ipsilateral hip angle."""
    rule = profile["coupled_front_thigh"]
    values = np.asarray(samples)
    excess = {}
    for leg in rule["legs"]:
        outward = values[:, names.index(f"{leg}_hip_joint")] * (1 if leg == "FL" else -1)
        thigh = values[:, names.index(f"{leg}_thigh_joint")]
        excess[leg] = thigh + rule["slope"] * np.maximum(outward, 0) - rule[kind + "_intercept_rad"]
    worst = np.maximum.reduce(list(excess.values()))
    return {"samples": len(values), "outside_samples": int((worst > 1e-10).sum()),
            "mean_sum_excess_rad": sum(float(np.maximum(diff, 0).mean()) for diff in excess.values()),
            "max_excursion_rad": max(0.0, float(worst.max())),
            "by_leg": {leg: {"above": int((diff > 1e-10).sum()), "max_excursion_rad": max(0.0, float(diff.max()))}
                       for leg, diff in excess.items()}}


def policy_metrics(profile, trial):
    """Evaluate penalty inputs at the end of each control period, before reward weighting."""
    stride = round(trial.policy_dt / trial.dt)
    measured = np.asarray(trial.q)[stride - 1::stride]
    lo, hi = np.array([profile["joints"][name]["soft_rad"] for name in trial.names]).T
    joint = (np.maximum(lo - measured, 0) + np.maximum(measured - hi, 0)).sum(axis=1)
    front = coupling(profile, trial.names, measured, "soft")
    # Screen resolution separately. No IF-12 frame is sent or applied to the model.
    applied = np.asarray(trial.applied, dtype=np.float32).astype(np.float64)
    rounded = np.sign(applied) * np.floor(np.abs(applied) * 1000 + 0.5) / 1000
    invalid = sum(bool(violations(profile, dict(zip(trial.names, row)), "command")) for row in rounded)
    return {"samples": len(measured), "mean_joint_soft_excess_rad": float(joint.mean()),
            "mean_front_soft_excess_rad": front["mean_sum_excess_rad"],
            "targets_outside_after_mrad_rounding": invalid}


def motor_summary(io, targets, pre_q, pre_dq, applied):
    """Reconstruct the DCMotor request from the pre-integration state and check the actual clamp."""
    q, dq = np.asarray(pre_q), np.asarray(pre_dq)
    request = io.kp * (targets - q) - io.kd * dq
    speed = io.velocity_limit.astype(np.float64)
    peak = io.effort_limit.astype(np.float64)
    normalized = np.clip(dq, -speed, speed) / speed
    available = peak * np.minimum(1.0, 1.0 - np.sign(request) * normalized)
    magnitude = np.abs(request)
    expected = np.sign(request) * np.minimum(available, magnitude)
    require(np.allclose(expected, applied, rtol=0, atol=1e-9), "unexpected DCMotor output")
    saturated = magnitude > available + 1e-10
    blocked = (available == 0) & (magnitude > 0)
    ratio = np.divide(magnitude, available, out=np.zeros_like(request), where=available > 0)
    return {
        "saturated_substeps": int(saturated.any(axis=1).sum()),
        "saturated_axis_samples": int(saturated.sum()), "axis_samples": int(request.size),
        "saturated_by_axis": dict(zip(io.joints, saturated.sum(axis=0).tolist())),
        "max_abs_requested_effort_Nm": float(magnitude.max()),
        "min_directional_margin_Nm": float((available - magnitude).min()),
        "zero_available_with_request": int(blocked.sum()),
        "max_requested_to_available_ratio": None if blocked.any() else float(ratio.max()),
    }


def clipping(profile, names, raw, limited):
    """Count once per step, once per axis and separately for each active constraint."""
    delta = limited - raw
    changed = np.abs(delta) > 1e-10
    steps = np.any(changed, axis=1)
    per_axis = {}
    for i, name in enumerate(names):
        lo, hi = profile["joints"][name]["command_rad"]
        per_axis[name] = {
            "raw_rad": [float(raw[:, i].min()), float(raw[:, i].max())],
            "projected_rad": [float(limited[:, i].min()), float(limited[:, i].max())],
            "below_min": int((raw[:, i] < lo).sum()), "above_max": int((raw[:, i] > hi).sum()),
            "increased": int((delta[:, i] > 1e-10).sum()), "decreased": int((delta[:, i] < -1e-10).sum()),
            "max_abs_change_rad": float(np.abs(delta[:, i]).max()),
        }
    coupled = {}
    raw_violations = {leg: s["above"] for leg, s in coupling(profile, names, raw)["by_leg"].items()}
    rule = profile["coupled_front_thigh"]
    for leg in rule["legs"]:
        name = f"{leg}_thigh_joint"
        i = names.index(name)
        # The coupled cap is applied after clipping individual axes.
        independent = np.clip(raw[:, i], *profile["joints"][name]["command_rad"])
        coupled[leg] = int((limited[:, i] < independent - 1e-10).sum())
    return {"steps": len(raw), "clipped_steps": int(steps.sum()), "step_fraction": float(steps.mean()),
            "axis_sample_fraction": float(changed.mean()), "by_axis": per_axis,
            "raw_coupled_violations": raw_violations, "coupled_reductions": coupled,
            "max_abs_change_rad": float(np.abs(delta).max())}


class Trial:
    def __init__(self, profile):
        self.profile = profile
        self.names = ()
        self.raw, self.applied, self.vx = [], [], []
        self.pre_q, self.pre_dq = [], []
        self.xyz, self.q, self.dq, self.torque = [], [], [], []
        self.contact_steps = 0
        self.max_penetration = 0.0
        self.pairs = Counter()

    def action(self, runner, state, original):
        raw = original(runner, state)
        if not self.names:
            self.io = runner.io
            self.names = runner.io.joints
            self.policy_dt = runner.io.policy_dt
            require(len(self.names) == 12, "expected HYPER v1 policy")
            if self.profile:
                ref = self.profile["reference_control"]
                nominal = {n: j["nominal_rad"] for n, j in self.profile["joints"].items()}
                require(self.io.default_pos_by_name == nominal and self.io.action_clip is None
                        and self.io.action_scale == ref["action_scale_rad"]
                        and self.io.kp == ref["kp_Nm_per_rad"] and self.io.kd == ref["kd_Nm_s_per_rad"]
                        and self.policy_dt == ref["policy_dt_s"], "unexpected policy action or PD settings")
        require(np.isfinite(raw).all(), "nonfinite actor target")
        target = raw if self.profile is None else projected(self.profile, self.names, raw)
        self.raw.append(raw.copy())
        self.applied.append(target.copy())
        self.vx.append(float(state["base_lin_vel_b"][0]))
        return target

    def physics(self, model, data, original):
        if not self.xyz:
            self.dt = float(model.opt.timestep)
            joints = [model.joint("go2_" + n) for n in self.names]
            require(all(j.limited[0] for j in joints), "expected finite URDF joint ranges")
            self.model_bounds = np.asarray([j.range.copy() for j in joints])
            self.qadr = [j.qposadr[0] for j in joints]
            self.dadr = [j.dofadr[0] for j in joints]
            trunk = model.body("go2_trunk")
            self.robot = model.body_rootid[model.geom_bodyid] == trunk.id
            start = int(model.jnt_qposadr[trunk.jntadr[0]])
            self.position = slice(start, start + 3)
            self.xyz.append(data.qpos[self.position].copy())
        self.pre_q.append(data.qpos[self.qadr])
        self.pre_dq.append(data.qvel[self.dadr])
        original(model, data)
        self.xyz.append(data.qpos[self.position].copy())
        self.q.append(data.qpos[self.qadr])
        self.dq.append(data.qvel[self.dadr])
        self.torque.append(data.qfrc_actuator[self.dadr])
        # Only active contacts between two geometries of the robot, never terrain.
        pairs = set()
        for contact in data.contact:
            a, b = int(contact.geom1), int(contact.geom2)
            if (a >= 0 and b >= 0 and self.robot[a] and self.robot[b] and
                    contact.efc_address >= 0 and contact.dist <= 0):
                links = sorted(model.body(int(model.geom_bodyid[g])).name for g in (a, b))
                pairs.add(" / ".join(links))
                self.max_penetration = max(self.max_penetration, -float(contact.dist))
        self.pairs.update(pairs)
        self.contact_steps += bool(pairs)

    def summary(self, steps, fell):
        n = len(self.raw)
        substeps = round(self.policy_dt / self.dt)
        require((fell or n == steps) and n > 0 and len(self.q) == n * substeps, "incomplete simulation")
        xyz = np.asarray(self.xyz)
        q, dq, torque = map(np.asarray, (self.q, self.dq, self.torque))
        # Each post-integration angle is compared with the target held over that substep.
        targets = np.repeat(np.asarray(self.applied, dtype=np.float64), substeps, axis=0)
        error = q - targets
        duration = n * self.policy_dt
        dx, dy = xyz[-1, :2] - xyz[0, :2]
        warmup = round(1.0 / self.policy_dt)
        per_axis = {}
        for i, name in enumerate(self.names):
            per_axis[name] = {
                "measured_rad": [float(q[:, i].min()), float(q[:, i].max())],
                "max_abs_speed_rad_s": float(np.abs(dq[:, i]).max()),
                "max_abs_effort_Nm": float(np.abs(torque[:, i]).max()),
                "tracking_rmse_rad": float(np.sqrt(np.mean(error[:, i] ** 2))),
                "max_abs_error_rad": float(np.abs(error[:, i]).max()),
            }
        return {
            "steps": n, "physics_steps": len(q), "duration_s": duration, "fell": fell,
            "dx_m": float(dx), "dy_m": float(dy), "mean_world_vx_mps": float(dx / duration),
            "xy_path_m": float(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1).sum()),
            "mean_body_vx_after_1s_mps": float(np.mean(self.vx[warmup:])) if n > warmup else None,
            "min_trunk_z_m": float(xyz[:, 2].min()), "max_abs_effort_Nm": float(np.abs(torque).max()),
            "max_abs_speed_rad_s": float(np.abs(dq).max()), "tracking_rmse_rad": float(np.sqrt(np.mean(error**2))),
            "self_contact_substeps": self.contact_steps, "self_contact_substeps_by_pair": dict(sorted(self.pairs.items())),
            "max_self_penetration_m": self.max_penetration, "by_axis": per_axis,
            "dc_motor": motor_summary(self.io, targets, self.pre_q, self.pre_dq, torque),
            "model_range": {
                "raw_policy_targets": excursions(self.names, self.raw, self.model_bounds),
                "applied_targets": excursions(self.names, self.applied, self.model_bounds),
                "measured_substeps": excursions(self.names, q, self.model_bounds),
            },
        }


def simulate(root, steps, speed, profile):
    directory = root / "policies/route_walk"
    argv = [str(directory / "play_mujoco.py"), "--yaml", str(root / "policies/urdf_v1/policy_io.yaml"),
            "--actor", str(root / "actor.npz"), "--scene", str(root / "flat/scene/scene.xml"),
            "--urdf", str(root / "description/hn_v1_hyper/hypernova_hyper.urdf"),
            "--visuals", "0", "--self-collision", "1", "--headless", "--substeps", "4",
            "--solref", "0.002,1", "--solimp", "0.99,0.999,0.001", "--start", "0,0",
            "--vmax", str(speed), "--max-steps", str(steps)]
    trial = Trial(profile)
    with patch.object(sys, "path", [str(directory), *sys.path]), patch.object(sys, "argv", argv):
        from runner import PolicyRunner
        act, step = PolicyRunner.act, mujoco.mj_step

        def policy(runner, state):
            return trial.action(runner, state, act)

        def physics(model, data):
            trial.physics(model, data, step)

        with patch.object(PolicyRunner, "act", policy), patch.object(mujoco, "mj_step", physics):
            try:
                runpy.run_path(argv[0], run_name="__main__")
            except SystemExit as exit_status:
                # The headless player returns 1 for a fall, 0 for a complete run.
                if not trial.q or exit_status.code not in (0, 1):
                    raise
                result = trial.summary(steps, exit_status.code == 1)
            else:
                raise RuntimeError("unexpected player exit")
    result["measured_clearance"] = sampled_clearance(
        root / "description/hn_v1_hyper/hypernova_hyper.urdf", trial.names, trial.q)
    label = profile["profile_id"] if profile else "baseline"
    print(f"{label}: {result['steps']} steps, dx={result['dx_m']:.3f} m, "
          f"vx={result['mean_world_vx_mps']:.3f} m/s, fell={result['fell']}, "
          f"self-contact substeps={result['self_contact_substeps']}", flush=True)
    return trial, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path, help="M2 소스와 합성 장면이 있는 작업 경로")
    parser.add_argument("--profile", action="append", type=Path, required=True, help="비교할 JSON 프로필")
    parser.add_argument("--out", type=Path, required=True, help="결과를 새로 기록할 JSON 파일")
    parser.add_argument("--steps", type=int, default=500, help="정책 스텝 수, 50 Hz")
    parser.add_argument("--speed", type=float, default=0.5, help="몸체 전방 직진 명령 [m/s], 기본 0.5")
    args = parser.parse_args()
    require(args.steps > 0, "steps must be positive")
    require(0 <= args.speed <= 1.0, "forward speed must be in [0, 1] m/s")
    root = args.root.resolve()
    configs = [json.loads(p.read_text(encoding="utf-8")) for p in args.profile]
    urdf_hash = digest(root / "description/hn_v1_hyper/hypernova_hyper.urdf")
    for config in configs:
        basic_checks(config)
        if "urdf_sha256" in config["source"]:
            require(config["source"]["urdf_sha256"] == urdf_hash, "unexpected HYPER v1 URDF")
            require(mujoco.__version__ == config["validation_protocol"]["mujoco_version"],
                    "use the pinned MuJoCo version")
    base, baseline = simulate(root, args.steps, args.speed, None)
    output = {
        "mujoco": mujoco.__version__, "numpy": np.__version__, "requested_steps": args.steps,
        "command_vx_mps": args.speed, "policy_dt_s": base.policy_dt, "physics_dt_s": base.dt,
        "model_range_source": "MuJoCo joint ranges from URDF, not verified physical stops",
        "model_limits_rad": dict(zip(base.names, base.model_bounds.tolist())),
        "actor_sha256": digest(root / "actor.npz"), "urdf_sha256": urdf_hash,
        "baseline": baseline, "profiles": [],
    }
    raw = np.asarray(base.raw, dtype=np.float64)
    for path, config in zip(args.profile, configs):
        hypothetical = np.array([projected(config, base.names, row) for row in raw])
        trial, result = simulate(root, args.steps, args.speed, config)
        actual = clipping(config, trial.names, np.asarray(trial.raw, dtype=np.float64), np.asarray(trial.applied))
        bounds = [config["joints"][name]["command_rad"] for name in base.names]
        print(f"  projected {actual['clipped_steps']}/{actual['steps']} policy steps", flush=True)
        output["profiles"].append({
            "profile_id": config["profile_id"], "profile_sha256": digest(path),
            "baseline_if_projected": clipping(config, base.names, raw, hypothetical),
            "closed_loop_projection": actual, "simulation": result,
            "policy_metrics": policy_metrics(config, trial),
            "measured_vs_command_intervals": {
                "baseline_substeps": excursions(base.names, base.q, bounds),
                "projected_substeps": excursions(trial.names, trial.q, bounds),
            },
            "measured_vs_command_coupling": {
                "baseline_substeps": coupling(config, base.names, base.q),
                "projected_substeps": coupling(config, trial.names, trial.q),
            },
        })
    text = json.dumps(output, indent=2, allow_nan=False)
    with args.out.open("x", encoding="utf-8") as stream:
        stream.write(text + "\n")


if __name__ == "__main__":
    main()

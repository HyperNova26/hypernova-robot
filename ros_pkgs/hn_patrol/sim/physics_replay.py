#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay the first ros_patrol run on flat MuJoCo terrain, with no live ROS input.

Use the pinned M3 --physics working directory (actor.npz and flat/scene).
The gait actor receives physics observations on every tick. Nav2's recorded
velocity commands stay fixed, so this cannot establish closed-loop navigation,
device acceptance, stopping performance or hardware readiness.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch

os.environ['MUJOCO_GL'] = 'disable'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))

import numpy as np  # noqa: E402
import simulate_joint_limits as sim  # noqa: E402
from check_hyper_joint_limits import require, violations  # noqa: E402


PINNED = {
    'actor.npz': '8a2f2cb2bc79ab009acc204e75d69c24b6ef9963d126e8b36ef42a1d3baa2e91',
    'policies/urdf_v1/policy_io.yaml': '4ee706f6b1eec2845fd7f94250b7b726e0be457d88a786c05b1fbf93ec05dfbb',
    'policies/route_walk/play_mujoco.py': '5b52ad71ff2239f33e9d036592bb2e0d96cbba3d966313d9938fb7cc89085c1b',
    'description/hn_v1_hyper/hypernova_hyper.urdf':
        '4ccb21c80d3c1ca50e6e852d79ee5698ae4f24ed2c0bef006a622196199046e5',
    'flat/scene/scene.xml': 'f3649491e405b360caebbdcb300651c0943461b862ad36e207e8a369cccdd8d8',
    'flat/scene/hfields/ground.bin': 'e5607b198c7f9002e87c74eb0bafe8d2feefa13775572525360702249c547234',
    'flat/scene/hfields/nogo.bin': 'e5607b198c7f9002e87c74eb0bafe8d2feefa13775572525360702249c547234',
}


def read_trace(record):
    """Command k applies over [k/50, (k+1)/50). References are post-step."""
    commands = record['commands']
    measured = record['measured']
    require(len(commands) == len(measured) > 0, 'incomplete ROS trace')
    for k, (cmd, pose) in enumerate(zip(commands, measured)):
        require(len(cmd) == 4 and len(pose) >= 4 and
                all(type(x) in (int, float) and math.isfinite(x) for x in cmd + pose[:4]),
                f'invalid command or measurement at step {k}')
        require(abs(cmd[0] - k / 50) < 1e-8 and abs(pose[0] - (k + 1) / 50) < 1e-8,
                f'missing, duplicated or misaligned sample at step {k}')
    return np.asarray(commands, dtype=float)[:, 1:], np.array([r[1:4] for r in measured])


class Replay(sim.Trial):
    def __init__(self, commands):
        super().__init__(None)  # Unmodified policy targets, no projection.
        self.commands = commands
        self.orientation = []

    def action(self, runner, state, original):
        require(runner.io.policy_dt == .02, 'expected a 50 Hz policy')
        state = dict(state, command=self.commands[len(self.raw)])
        return super().action(runner, state, original)

    def physics(self, model, data, original):
        super().physics(model, data, original)
        # Read the integrated free-joint state, not the previous step's xmat.
        start = self.position.stop
        self.orientation.append(data.qpos[start:start + 4].copy())


def audit_targets(trial):
    source = ROOT / 'policies/hyper/joint_limits_v0.1.json'
    limits = json.loads(source.read_text())
    require(set(limits['joints']) == set(trial.names), 'unexpected policy joints')
    counts, first, bad, rounded_bad = Counter(), None, 0, 0
    for step, values in enumerate(np.asarray(trial.raw, dtype=np.float64)):
        pose = dict(zip(trial.names, values))
        outside = violations(limits, pose, 'command')
        if outside:
            counts.update(outside)
            bad += 1
            if first is None:
                first = dict(step=step, time_s=step / 50, constraints=outside, target_rad=pose)
        rounded = np.sign(values) * np.floor(np.abs(values) * 1000 + .5) / 1000
        rounded_bad += bool(violations(limits, dict(zip(trial.names, rounded)), 'command'))
    return dict(profile=limits['profile_id'], sha256=sim.digest(source), samples=len(trial.raw),
                raw_outside_steps=bad, first_outside=first, by_constraint=dict(counts),
                outside_after_mrad_rounding=rounded_bad, enforced=False)


def replay(root, record):
    for name, expected in PINNED.items():
        require(sim.digest(root / name) == expected, f'changed M3 asset: {name}')
    require(sim.mujoco.__version__ == '3.12.0', 'use the M3 MuJoCo 3.12.0 environment')
    commands, reference = read_trace(record)
    trial = Replay(commands)
    # Reuse exactly the M3 headless player, contacts, sensor model and instrumentation.
    with patch.object(sim, 'Trial', lambda _: trial):
        _, stats = sim.simulate(root, len(commands), 0., None)
    n = stats['steps']
    stride = round(trial.policy_dt / trial.dt)
    xyz = np.asarray(trial.xyz)[stride::stride]
    w, x, y, z = np.asarray(trial.orientation).T
    tilt = np.rad2deg(np.arccos(np.clip(1 - 2 * (x*x + y*y), -1, 1)))
    yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))[stride - 1::stride]
    error = np.linalg.norm(xyz[:, :2] - reference[:n, :2], axis=1)
    dyaw = yaw - reference[:n, 2]
    at_end = n == len(commands)
    home = record.get('goals', [])[-1:] == ['HOME']
    home_error = math.hypot(*xyz[-1, :2]) if home and at_end else None
    if stats['fell'] or tilt.max() > 70:
        verdict = 'FALL'
    elif not at_end:
        verdict = 'INCOMPLETE'
    elif home:
        verdict = 'INSIDE_HOME_RADIUS' if home_error <= .2 else 'OUTSIDE_HOME_RADIUS'
    else:
        verdict = 'NO_HOME_GOAL'
    return dict(
        replay='offline_velocity_trace_flat_mujoco', policy_iteration=4999, source='44c6847',
        assets=PINNED, mujoco=sim.mujoco.__version__, numpy=np.__version__,
        command_steps=len(commands), policy_dt_s=trial.policy_dt, physics_dt_s=trial.dt,
        verdict=verdict, hardware_approved=False, navigation_approved=False,
        m3_target_check=audit_targets(trial), physics=stats, max_tilt_deg=float(tilt.max()),
        max_xy_error_m=float(error.max()), rms_xy_error_m=float(np.sqrt(np.mean(error**2))),
        final_xy_error_m=float(error[-1]) if at_end else None, home_error_m=home_error,
        final_abs_yaw_error_rad=abs(math.remainder(dyaw[-1], 2 * math.pi)) if at_end else None,
        trajectory_columns=['elapsed_s', 'x_m', 'y_m', 'z_m', 'yaw_rad', 'xy_error_m'],
        trajectory=np.column_stack((np.arange(1, n+1) / 50, xyz, yaw, error)).tolist(),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('provide a new output path')
    raw = args.input.read_bytes()
    report = replay(args.root.resolve(), json.loads(raw))
    report['input_sha256'] = hashlib.sha256(raw).hexdigest()
    text = json.dumps(report, allow_nan=False, indent=2)
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(text + '\n')
    check = report['m3_target_check']
    print(f"{report['verdict']}, home error {report['home_error_m']} m, "
          f"M3 raw targets outside limits {check['raw_outside_steps']}/{check['samples']}")


if __name__ == '__main__':
    main()

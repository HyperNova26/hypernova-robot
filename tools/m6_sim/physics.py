# SPDX-License-Identifier: Apache-2.0
"""Offline stop evidence for the pinned, unmodified HYPER v1 actor.

The actor continues to command its PD model after the velocity request becomes
zero. No torque cut, transport, brake, contactor or E-stop is simulated here.
M3 rejection is evaluated separately and never feeds the physics experiment.
"""
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np


# M1 body criteria and M4 single-axis observation criterion extended to 12
# simultaneous axes. All values are simulation assumptions, not hardware limits.
DWELL_US = 500_000
BODY_TTL_US = 200_000
JOINT_TTL_US = 120_000
MOVE_STEPS = 150
ZERO_STEPS = 250


def stop_evidence(times_us, body, joints, *, body_us=None, joints_us=None):
    """Evaluate ordered receipt times, source times and measured rates.

    Body columns are trunk-frame vx, vy and wz. The twelve named axes must
    have been placed in a fixed order before calling. A missing reading is NaN.
    Duplicate or invalid samples break the dwell. Receipt time alone cannot
    advance it, even if someone repeatedly publishes the same observation.
    """
    now = np.asarray(times_us)
    n = len(now)
    body, joints = np.asarray(body, dtype=float), np.asarray(joints, dtype=float)
    if (not n or now.shape != (n,) or now.dtype.kind != 'i' or np.any(np.diff(now) <= 0)
            or body.shape != (n, 3) or joints.shape != (n, 12)):
        raise ValueError('expected increasing integer times and 3 body + 12 joint rates')

    def quality(stamp, values, ttl):
        stamp = now if stamp is None else np.asarray(stamp)
        if stamp.shape != (n,) or stamp.dtype.kind != 'i':
            raise ValueError('expected integer source times')
        age = now - stamp
        valid = (age >= 0) & (age < ttl) & np.isfinite(values).all(axis=1)
        valid[1:] &= np.diff(stamp) > 0
        gap = np.r_[True, (np.diff(stamp) >= ttl) | (np.diff(now) >= ttl)]
        return stamp, valid, gap

    bstamp, body_ok, bgap = quality(body_us, body, BODY_TTL_US)
    jstamp, joints_ok, jgap = quality(joints_us, joints, JOINT_TTL_US)
    slow_body = body_ok & (np.hypot(body[:, 0], body[:, 1]) < .02) & (abs(body[:, 2]) < .05)
    slow_joints = joints_ok & (abs(joints).max(axis=1) <= .02)

    def dwell(quiet, stamp, gap):
        starts = gap | ~quiet | np.r_[True, ~quiet[:-1]]
        first = np.maximum.accumulate(np.where(starts, np.arange(n), 0))
        # Start at the first receipt, end at the oldest current measurement.
        return np.maximum(0, stamp - now[first])

    body_dwell = dwell(slow_body, bstamp, bgap)
    joint_dwell = dwell(slow_joints, jstamp, jgap)
    both = dwell(slow_body & slow_joints, np.minimum(bstamp, jstamp), bgap | jgap)
    confirmed = np.flatnonzero(both >= DWELL_US)
    if not body_ok[-1] or not joints_ok[-1]:
        state = 'UNKNOWN'
    elif not (slow_body[-1] and slow_joints[-1]):
        state = 'MOVING'
    else:
        state = 'CONFIRMED' if both[-1] >= DWELL_US else 'DWELL_PENDING'
    return dict(state=state, stop_confirmed=state == 'CONFIRMED',
                first_confirmed_s=float(now[confirmed[0]] - now[0]) / 1e6 if confirmed.size else None,
                longest_body_quiet_s=float(body_dwell.max()) / 1e6,
                longest_joint_quiet_s=float(joint_dwell.max()) / 1e6,
                longest_both_quiet_s=float(both.max()) / 1e6,
                invalid_body_samples=int((~body_ok).sum()), invalid_joint_samples=int((~joints_ok).sum()))


def observation_scenarios():
    """Controlled positive and negative references independent of actor motion."""
    time = np.arange(51) * 20_000
    body, joints = np.zeros((51, 3)), np.zeros((51, 12))
    cases = {}

    def check(name, expected, **stamps):
        result = stop_evidence(time, body, joints, **stamps)
        first = .5 if expected == 'CONFIRMED' else None
        cases[name] = dict(source='SYNTHETIC_OBSERVATIONS', hardware_approved=False, expected=expected,
                           passed=result['state'] == expected and result['first_confirmed_s'] == first,
                           **result)

    check('stop_quiet_reference', 'CONFIRMED')
    # A single noisy encoder exceeds the threshold every 400 ms.
    joints[10::20, 11] = [.021, -.021, .021]
    check('stop_one_axis_noise', 'MOVING')
    joints.fill(0)
    joints[20:, 6] = np.nan
    check('stop_one_axis_missing', 'UNKNOWN')
    joints.fill(0)
    check('stop_frozen_joints', 'UNKNOWN', joints_us=np.minimum(time, 400_000))
    body[20:, :] = np.nan
    check('stop_body_missing', 'UNKNOWN')
    return cases


def _measure(trial, stats):
    """After step k, velocity[k-1] corresponds to position[k], including t_stop."""
    stride = round(trial.policy_dt / trial.dt)
    cut = MOVE_STEPS * stride
    position = np.asarray(trial.xyz)[cut:, :2]
    body = np.asarray(trial.body)[cut - 1:]
    joints = np.asarray(trial.dq)[cut - 1:]
    times = np.arange(len(position)) * round(trial.dt * 1e6)
    evidence = stop_evidence(times, body, joints)
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(position, axis=0), axis=1))]
    displacement = np.linalg.norm(position - position[0], axis=1)
    linear = np.hypot(body[:, 0], body[:, 1])
    first = evidence['first_confirmed_s']
    until = None if first is None else float(distance[round(first / trial.dt)])
    return dict(**evidence, observation_s=float(times[-1]) / 1e6,
                speed_at_request_m_s=float(linear[0]), yaw_rate_at_request_rad_s=float(body[0, 2]),
                final_speed_m_s=float(linear[-1]), final_yaw_rate_rad_s=float(body[-1, 2]),
                final_joint_rates_rad_s=dict(zip(trial.names, joints[-1].tolist())),
                peak_joint_rate_rad_s=float(abs(joints).max()),
                min_simultaneous_max_joint_rate_rad_s=float(abs(joints).max(axis=1).min()),
                distance_until_confirmation_m=until, observed_path_m=float(distance[-1]),
                observed_displacement_m=float(displacement[-1]),
                peak_displacement_m=float(displacement.max()),
                observed_abs_yaw_motion_rad=float(np.abs(np.diff(np.unwrap(trial.yaw[cut - 1:]))).sum()),
                self_contact_substeps=stats['self_contact_substeps'])


def _write_prefix(path, trial, end):
    """M2 trace format, up to and including the first rejected proposal."""
    stride = round(trial.policy_dt / trial.dt)
    with path.open('x', encoding='ascii') as out:
        for step in range(end + 1):
            fields = [step]
            q, dq = trial.pre_q[step * stride], trial.pre_dq[step * stride]
            for i, joint in enumerate(trial.names):
                fields.extend((joint, float(trial.raw[step][i]), 0, 0, trial.io.kp, trial.io.kd,
                               float(q[i]), float(dq[i])))
            print(*fields, file=out)


def run_scenarios(root: Path, trace_dir=None) -> dict:
    """Measure two raw-policy responses and test stop evidence on known inputs."""
    # Reuse M5's asset pins, policy-state integration and v0.1 target audit.
    sim_dir = Path(__file__).resolve().parents[2] / 'ros_pkgs/hn_patrol/sim'
    with patch.object(sys, 'path', [str(sim_dir), *sys.path]):
        from physics_replay import PINNED, Replay, audit_targets, sim

    root = root.resolve()
    if sim.mujoco.__version__ != '3.12.0':
        raise ValueError('use the pinned MuJoCo 3.12.0 environment')
    for name, digest in PINNED.items():
        if sim.digest(root / name) != digest:
            raise ValueError(f'unexpected physics asset: {name}')

    class StopTrial(Replay):
        def __init__(self, commands):
            super().__init__(commands)
            self.body, self.yaw = [], []
            self.max_tilt = 0.

        def physics(self, model, data, original):
            super().physics(model, data, original)
            # Free joint translation is in world coordinates, angular velocity
            # is in local coordinates. Use the post-integration quaternion.
            rotation = np.empty(9)
            sim.mujoco.mju_quat2Mat(rotation, self.orientation[-1])
            rotation = rotation.reshape(3, 3)
            dof = model.body('go2_trunk').dofadr[0]
            velocity = data.qvel[dof:dof + 6]
            vx, vy, _ = rotation.T @ velocity[:3]
            self.body.append((vx, vy, velocity[5]))
            self.yaw.append(np.arctan2(rotation[1, 0], rotation[0, 0]))
            self.max_tilt = max(self.max_tilt, float(np.degrees(np.arccos(np.clip(rotation[2, 2], -1, 1)))))

    results = observation_scenarios()
    for name, velocity in [('stop_forward', (.5, 0., 0.)), ('stop_turn', (0., 0., .7))]:
        commands = np.zeros((MOVE_STEPS + ZERO_STEPS, 3))
        commands[:MOVE_STEPS] = velocity
        trial = StopTrial(commands)
        with patch.object(sim, 'Trial', lambda _: trial):
            _, stats = sim.simulate(root, len(commands), 0., None)
        audit = audit_targets(trial)
        if trace_dir is not None and audit['first_outside']:
            path = trace_dir / f'{name}.txt'
            _write_prefix(path, trial, audit['first_outside']['step'])
            audit['replay_prefix_sha256'] = sim.digest(path)
        fell = stats['fell'] or trial.max_tilt > 70.
        result = dict(source='MUJOCO_RAW_POLICY_4999', hardware_approved=False,
                      expected='MOVING', mujoco=sim.mujoco.__version__, actor_sha256=PINNED['actor.npz'],
                      policy_dt_s=trial.policy_dt, zero_means='VELOCITY_REQUEST_ONLY',
                      command_before_zero=list(velocity), zero_requested_s=MOVE_STEPS * trial.policy_dt,
                      policy_steps=stats['steps'], physics_steps=stats['physics_steps'],
                      physics_dt_s=trial.dt, fell=fell, max_tilt_deg=trial.max_tilt,
                      m3_target_check=audit, passed=False, stop_confirmed=False)
        if not fell and stats['steps'] == len(commands):
            result.update(_measure(trial, stats))
            moving = (result['speed_at_request_m_s'] >= .1 if velocity[0]
                      else abs(result['yaw_rate_at_request_rad_s']) >= .1)
            # This pinned actor keeps moving. Success here means that the
            # observer withheld confirmation and identified the incompatible
            # raw target, never that the robot has met a stopping requirement.
            result['passed'] = (moving and result['state'] == result['expected']
                                and audit['first_outside'] is not None
                                and audit['first_outside']['step'] < MOVE_STEPS
                                and result['first_confirmed_s'] is None
                                and not result['invalid_body_samples'] and not result['invalid_joint_samples']
                                and result['min_simultaneous_max_joint_rate_rad_s'] > .02)
        else:
            result['state'] = 'FALL' if fell else 'INCOMPLETE'
        results[name] = result
    return results

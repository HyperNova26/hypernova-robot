#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline sensitivity of a sustained in-place return turn before a NO_PROGRESS hold."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait_audit import POLICY_HZ
from library_replay import replay
from settling_probe import clone_gait


TICKS = 5 * POLICY_HZ


def turn_window(result, trace):
    """Use the last five seconds ending at the HELD sample, before the first zero."""
    k = result["held_step"]
    nav, held = result["phases"][-2:]
    if (result["case"] != "library" or result["passed"] is not False or
            result["last_reason"] != "NO_PROGRESS" or held["phase"] != "HELD" or held["step"] != k or
            nav["phase"] != "NAV" or nav["goal"] != "HOME" or nav["step"] > k-TICKS):
        raise ValueError("expected a failed HOME navigation with a five second observation")
    start = k + 1 - TICKS
    cmd = trace["policy_input"][start:k+1]
    if (cmd.shape != (TICKS, 3) or not np.isfinite(cmd).all() or cmd[:, :2].any()
            or not cmd[0, 2] or not (cmd == cmd[0]).all() or trace["stand_blend"][start:k+1].any()
            or not trace["lease_watched"][start:k+1].all() or trace["lease_latched"].any()
            or not np.array_equal(trace["policy_input"], trace["command"])
            or k+1 >= len(trace["command"]) or trace["command"][k+1:].any()):
        raise ValueError("expected a continuous leased turn followed by a stop")
    return start, float(cmd[0, 2])


def response(gait, trace, start, rate, scale):
    branch = clone_gait(gait)
    angles, xy = [gait.yaw], [gait.pos[:2].copy()]
    for i in range(start, start+TICKS):
        state = branch.step((0., 0., rate*scale))
        if scale == 1:
            for key, value in (("xyz", branch.pos), ("quat", branch.data.qpos[3:7]),
                               ("q", state["joint_pos"]), ("dq", state["joint_vel"])):
                if not np.array_equal(value, trace[key][i]):
                    raise ValueError("turn clone diverged from recorded " + key)
        angles.append(branch.yaw)
        xy.append(branch.pos[:2].copy())
    yaw = np.unwrap(angles) - angles[0]
    return dict(command_rad_s=rate*scale, scale=scale, yaw_change_rad=float(yaw[-1]),
                peak_abs_yaw_rad=float(np.abs(yaw).max()),
                max_displacement_m=float(np.linalg.norm(np.asarray(xy)-xy[0], axis=1).max()),
                self_contacts=branch.self_contacts-gait.self_contacts,
                soft_outside_substeps=branch.audit.observed["soft"].steps-gait.audit.observed["soft"].steps)


def compare(root, data, recording):
    result = json.loads((recording/"result.json").read_text())
    with np.load(recording/"trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    start, rate = turn_window(result, trace)
    variants = []

    def branch(k, gait):
        if k == start:
            variants.extend(response(gait, trace, k, rate, scale) for scale in (1., .75, .5, .25, 0.))

    report = replay(root, data, recording, before_tick=branch)
    if not variants:
        raise ValueError("unreplayed turn")
    return dict(replay=report, start_step=start, seconds=TICKS/POLICY_HZ, variants=variants,
                closed_loop=False, hardware_approved=False, policy_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve()),
                     indent=2, allow_nan=False))

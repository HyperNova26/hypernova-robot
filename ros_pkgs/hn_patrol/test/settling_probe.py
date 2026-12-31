#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M14 offline sensitivity experiment at the start of a recorded zero-input interval."""
import argparse
from copy import copy, deepcopy
import json
from pathlib import Path

import numpy as np

from gait_audit import POLICY_HZ
from library_replay import replay


def intervals(result, mission, commands):
    """Use the last motion at each Nav2 handoff, not a convenient earlier pose."""
    goals = {s["name"]: [s["x"], s["y"]] for s in mission["segments"]}
    moving = np.asarray(commands).any(axis=1)
    runs = {}
    for phase in result["phases"]:
        if phase["phase"] != "VERIFY":
            continue
        k = phase["step"]
        first = k + 1 if moving[k] else k
        if first < 1 or first >= len(commands) or not moving[first-1] or moving[first]:
            raise ValueError("expected one moving-to-zero transition at the Nav2 handoff")
        after = np.flatnonzero(moving[first:])
        end = first + int(after[0]) if len(after) else len(commands)
        name = phase["goal"]
        runs[first] = (name, goals[name], end)
    if not runs:
        raise ValueError("no recorded arrival attempt")
    return runs


def probe(gait, target, trace, start, end, wait):
    """Branch only at rest command. Keep the original 25-tick blend, damping and terrain."""
    if gait.idle or not 0 <= wait <= 25:
        raise ValueError("unexpected stand transition")
    branch = copy(gait)
    branch.data = copy(gait.data)
    for key in ("runner", "motor", "audit", "trial", "contact_examples", "readback"):
        setattr(branch, key, deepcopy(getattr(gait, key)))
    branch.idle = 25 - wait
    positions, stopped = [], []
    for i in range(5 * POLICY_HZ):
        sample = branch.step((0., 0., 0.))
        if wait == 25 and start+i < end:
            for key, actual in (("xyz", branch.pos), ("q", sample["joint_pos"]), ("dq", sample["joint_vel"])):
                if not np.array_equal(actual, trace[key][start+i]):
                    raise ValueError("baseline clone diverged from recorded " + key)
        positions.append(branch.pos[:2].copy())
        stopped.append(branch.still)
    errors = np.linalg.norm(np.array(positions) - target, axis=1)
    not_stopped = np.flatnonzero(~np.asarray(stopped))
    index = int(not_stopped[-1]+1) if len(not_stopped) else 0
    return dict(wait_s=wait/POLICY_HZ, blend_s=25/POLICY_HZ, final_error_m=float(errors[-1]),
                peak_error_m=float(errors.max()), quiet_from_s=(index+1)/POLICY_HZ if index < len(errors) else None,
                self_contacts=branch.self_contacts - gait.self_contacts,
                soft_outside_substeps=branch.audit.observed["soft"].steps - gait.audit.observed["soft"].steps)


def compare(root, data, recording):
    result = json.loads((recording / "result.json").read_text())
    mission = json.loads((recording / "mission.json").read_text())
    with np.load(recording / "trace.npz", allow_pickle=False) as f:
        trace = {key: f[key] for key in ("policy_input", "xyz", "q", "dq")}
    windows = intervals(result, mission, trace["policy_input"])
    experiments = []

    def branch(k, gait):
        if k in windows:
            name, goal, end = windows[k]
            variants = [probe(gait, goal, trace, k, end, wait) for wait in (25, 20, 15, 10, 5, 0)]
            experiments.append(dict(name=name, first_zero_tick=k, original_zero_ticks=end-k, variants=variants))

    report = replay(root, data, recording, before_tick=branch)
    if len(experiments) != len(windows):
        raise ValueError("unreplayed stop")
    return dict(replay=report, zero_input_s=5, experiments=experiments,
                closed_loop=False, hardware_approved=False, policy_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve()),
                     indent=2, allow_nan=False))

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Branch at every M16 contact cluster. Same recorded input, no new Nav2 or ROS authority."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait_assets import SCENE
from gait_audit import POLICY_HZ, STRIDE
from library_replay import replay
from refine_geometry import GEOMETRY
from robustness_trial import Robustness
from settling_probe import clone_gait


LEAD = 5  # Check an unchanged 100 ms prefix before the first affected policy tick.


def windows(result):
    """Merge overlapping windows so all recorded self-contacts are counted exactly once."""
    if (result["case"] != "library" or "turn" not in result or "refine" in result or
            result["robustness"]["name"] != "library" or not result["self_contacts"]):
        raise ValueError("expected a library M16 contact recording")
    n = result["step_count"]
    warmup = result["applied_v01_checked"] - n
    steps = sorted({item["physics_step"] for item in result["contact_examples"]})
    if len(steps) != result["self_contacts"]:
        raise ValueError("incomplete contact examples")
    spans = []
    for step in steps:
        tick = step//STRIDE - warmup
        if tick < LEAD or tick + POLICY_HZ > n:
            raise ValueError("incomplete contact window")
        if spans and tick-LEAD < spans[-1][1]:
            spans[-1][1] = tick + POLICY_HZ
        else:
            spans.append([tick-LEAD, tick+POLICY_HZ])
    return dict(spans)


def compare_window(gait, root, data, result, trace, start, stop):
    import mujoco as mj
    from mujoco_gait import Gait

    # Transfer the integration state, including the solver warm start. Keep
    # the actor, height memory, motor, noise RNG and audit histories at k-1.
    plant = Gait(root, data / SCENE, result["station"], comparison=True, trial=Robustness("library"),
                 settle_wait=5, refine=True)
    if (plant.trial.plant != gait.trial.plant or not np.array_equal(plant.q, gait.q)
            or not np.array_equal(plant.v, gait.v) or plant.feet != gait.feet or plant.body != gait.body):
        raise ValueError("different plant or joint order")
    new = clone_gait(gait)
    new.refine = True
    new.model, new.data = plant.model, plant.data
    new.lidar, new.policy_lidar = plant.lidar, plant.policy_lidar
    flag = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(gait.model, flag))
    if len(state) != mj.mj_stateSize(new.model, flag):
        raise ValueError("incompatible integration state")
    mj.mj_getState(gait.model, gait.data, state, flag)
    mj.mj_setState(new.model, new.data, state, flag)
    mj.mj_fwdPosition(new.model, new.data)
    check = np.empty_like(state)
    mj.mj_getState(new.model, new.data, check, flag)
    if not np.array_equal(state, check):
        raise ValueError("incomplete state transfer")
    new.contact_examples = []
    errors = []
    for k in range(start, stop):
        sample = new.step(trace["policy_input"][k], verifying=bool(trace["settle_verify"][k]))
        if (new.fault or not np.array_equal(new.trial.gyro.last, trace["gyro_noise"][k])
                or not np.array_equal(sample["command"], trace["command"][k])):
            raise ValueError("changed branch input or noise")
        if k < start + LEAD:
            for key, actual in (("xyz", new.pos), ("quat", new.data.qpos[3:7]), ("q", sample["joint_pos"]),
                                ("dq", sample["joint_vel"]), ("raw", new.raw), ("target", new.target)):
                if not np.array_equal(actual, trace[key][k]):
                    raise ValueError(f"diverged before recorded contact at {k} for {key}")
        errors.append((np.linalg.norm(new.pos[:2]-trace["xyz"][k, :2]),
                       abs(new.pos[2]-trace["xyz"][k, 2]), np.max(np.abs(sample["joint_pos"]-trace["q"][k]))))
    first = gait.audit.substeps
    old = [c for c in result["contact_examples"] if first <= c["physics_step"] < first+(stop-start)*STRIDE]
    steps = new.self_contacts-gait.self_contacts
    if steps != len({c["physics_step"] for c in new.contact_examples}) or len(new.contact_examples) >= 32:
        raise ValueError("truncated branch contacts")

    def forces(contacts):
        # A peak of individual normal forces, not a sum across contact points.
        return dict(steps=len({c["physics_step"] for c in contacts}),
                    peak_normal_n=max((c["normal_force_n"] for c in contacts), default=0.),
                    contacts=contacts)

    xy, z, q = np.asarray(errors).T
    return dict(start_tick=start, first_contact_tick=start+LEAD, end_tick_exclusive=stop,
                matching_prefix_ticks=LEAD, original=forces(old), refined=forces(new.contact_examples),
                max_xy_m=float(xy.max()), final_xy_m=float(xy[-1]), max_z_m=float(z.max()),
                max_joint_rad=float(q.max()), xy_difference_m=xy.tolist())


def compare(root, data, recording):
    result = json.loads((recording / "result.json").read_text())
    spans = windows(result)
    with np.load(recording / "trace.npz", allow_pickle=False) as f:
        trace = dict(f)
    rows = []

    def branch(k, gait):
        if k in spans:
            rows.append(compare_window(gait, root, data, result, trace, k, spans[k]))

    baseline = replay(root, data, recording, before_tick=branch)
    if len(rows) != len(spans) or sum(row["original"]["steps"] for row in rows) != result["self_contacts"]:
        raise ValueError("incomplete branch coverage")
    return dict(replay=baseline, geometry=GEOMETRY, windows=rows, policy_hz=POLICY_HZ,
                closed_loop=False, policy_approved=False, hardware_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve()),
                     indent=2, allow_nan=False))

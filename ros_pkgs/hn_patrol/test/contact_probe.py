#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Diagnose recorded trunk/front-thigh contacts, preserving the original SIM verdict."""
import argparse
import json
from pathlib import Path

import numpy as np

from contact_geometry import audit_pair
from gait_assets import URDF
from gait_audit import PHYSICS_HZ, STRIDE, violations
from library_replay import replay


def sensitivity(model, before, geoms, leg, separation):
    """Static perturbations on separate MjData. Never change the live plant or policy."""
    import mujoco as mj

    scratch = mj.MjData(model)

    def distance():
        mj.mj_forward(model, scratch)
        return mj.mj_geomDistance(model, scratch, *geoms, .05, None)

    scratch.qpos[:] = before
    reference = distance()
    if not np.isclose(reference, separation, atol=1e-9, rtol=0):
        raise ValueError("contact and signed distance disagree at pre-integration pose")
    probes = {}
    for kind in ("hip", "thigh"):
        name = f"{leg}_{kind}_joint"
        index = model.joint("hn_" + name).qposadr[0]
        values = []
        for delta in (-.001, .001):
            scratch.qpos[:] = before
            scratch.qpos[index] += delta
            values.append(distance())
        probes[name] = dict(minus_1_mrad_m=values[0], plus_1_mrad_m=values[1])
    return dict(reference_m=reference, by_joint=probes)


def diagnose(root, data, recording):
    rows = []

    def capture(gait, before, indices):
        # mj_step has advanced qpos. Its contact and link transforms still
        # belong to 'before'. Reconstruct these transforms independently.
        import mujoco as mj

        m, d = gait.model, gait.data
        ref = mj.MjData(m)
        ref.qpos[:] = before
        mj.mj_forward(m, ref)
        if not all(np.array_equal(getattr(d, k), getattr(ref, k))
                   for k in ("xpos", "xmat", "geom_xpos", "geom_xmat")):
            raise ValueError("contact transforms do not belong to the captured pose")
        profile = gait.audit.profile

        def named(values):
            return dict(zip(gait.io.joints, map(float, values), strict=True))

        measured, raw, applied = named(before[gait.q]), named(gait.raw), named(gait.target)
        if violations(profile, applied, "command"):
            raise ValueError("out-of-profile comparison target")
        for index in indices:
            if len(rows) >= 32:
                raise ValueError("contact count exceeds bounded M13 example log")
            contact = d.contact[index]
            geoms = contact.geom.tolist()
            geometry = audit_pair(root / URDF, m, ref, *geoms, contact.dist)
            leg = next(p["link"][:2] for p in geometry["parts"] if p["link"].endswith("_thigh"))
            rows.append(dict(physics_step=gait.audit.substeps-1, leg=leg, geoms=geoms,
                             active=bool(contact.efc_address >= 0), qpos=before.tolist(),
                             observed_rad=measured, raw_rad=raw, applied_rad=applied,
                             observed_soft_violations=violations(profile, measured, "soft"),
                             observed_command_violations=violations(profile, measured, "command"),
                             raw_command_violations=violations(profile, raw, "command"),
                             geometry=geometry, sensitivity=sensitivity(m, before, geoms, leg, contact.dist)))

    report = replay(root, data, recording, on_contact=capture)
    return reconcile(report, rows)


def reconcile(report, rows):
    """Fail on omitted/shifted examples. Geometric diagnosis cannot approve a run."""
    if (not report["replay_match"] or not rows or report["recorded_passed"]
            or len({row["physics_step"] for row in rows}) != report["self_contact_steps"]):
        raise ValueError("expected a faithfully replayed self-contact failure")
    warmup = report["warmup_steps"] * STRIDE
    for row, event in zip(rows, report["contact_examples"], strict=True):
        geometry = row["geometry"]
        if (any(row[k] != event[k] for k in ("physics_step", "geoms", "active"))
                or geometry["convex_distance_m"] != event["separation_m"]):
            raise ValueError("replay contact mismatch")
        step = row["physics_step"] - warmup
        row.update(mission_time_s=step / PHYSICS_HZ, mission_tick=step // STRIDE,
                   substep=step % STRIDE)
    return dict(replay=report, contacts=rows, hardware_approved=False, policy_approved=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "recording"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    report = diagnose(args.root.resolve(), args.data.expanduser().resolve(), args.recording.resolve())
    print(json.dumps(report, indent=2, allow_nan=False))

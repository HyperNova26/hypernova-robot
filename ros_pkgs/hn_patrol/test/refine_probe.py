#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M17 static SIM comparison at recorded pre-integration poses.

Only forward kinematics and collision detection are used. The stored qpos
cannot reproduce contact forces, trajectories or physical clearances.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from gait_assets import SCENE, URDF, validate_assets
from gait_audit import PHYSICS_HZ, STRIDE


TRUNK = "hn_base_trunk_c05"
DELTA_RAD = .12  # A separate, deliberately intersecting static geometry fixture.


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _records(report):
    replay, rows = report["replay"], report["contacts"]
    _require(replay["replay_match"] is True and replay["recorded_passed"] is False
             and report["hardware_approved"] is False and report["policy_approved"] is False
             and 0 < len(rows) == len(replay["contact_examples"]) <= 32
             and len({r["physics_step"] for r in rows}) == replay["self_contact_steps"],
             "incomplete contact evidence")
    for row, event in zip(rows, replay["contact_examples"], strict=True):
        k, q = row["physics_step"], row["qpos"]
        _require(type(k) is int and replay["warmup_steps"]*STRIDE <= k < replay["physics_steps"]
                 and k == event["physics_step"] and row["leg"] in ("FL", "FR")
                 and row["active"] is event["active"] is True
                 and row["geoms"] == event["geoms"] == row["geometry"]["geoms"]
                 and row["geometry"]["convex_distance_m"] == event["separation_m"] < 0,
                 "recorded event and geometry disagree")
        step = k-replay["warmup_steps"]*STRIDE
        _require(divmod(step, STRIDE) == (row["mission_tick"], row["substep"])
                 and row["mission_time_s"] == step/PHYSICS_HZ, "shifted contact")
        _require(len(q) == 19 and all(type(x) in (int, float) for x in q)
                 and np.isfinite(q).all() and abs(np.linalg.norm(q[3:7])-1) < 1e-10,
                 "invalid pre-step pose")
        yield row, event


def _source_pair(leg):
    return TRUNK, f"hn_{leg}_thigh_thigh_c03"


def _parts(model, leg):
    def group(link):
        ids = np.flatnonzero(model.geom_bodyid == model.body("hn_"+link).id)
        _require(len(ids) and (model.geom_contype[ids] == 1).all()
                 and (model.geom_conaffinity[ids] == 1).all(), "missing or disabled collision geometry")
        return ids.tolist()

    trunk, thigh = group("trunk"), group(leg+"_thigh")
    for name, ids in zip(_source_pair(leg), (trunk, thigh)):
        names = {model.geom(i).name for i in ids}
        _require(name not in names and {f"{name}_slab{i}" for i in range(6)} <= names,
                 "incomplete slab replacement")
    # MuJoCo excludes the direct trunk/hip parent-child joint from contacts.
    _require(model.body("hn_"+leg+"_hip").parentid[0] == model.body("hn_trunk").id,
             "unexpected hip attachment")
    return trunk, dict(thigh=thigh, calf=group(leg+"_calf"), foot=group(leg+"_foot"),
                       parent_child_hip=group(leg+"_hip"))


def _measure(mj, model, state, leg):
    trunk, groups = _parts(model, leg)

    def name(i):
        return model.geom(i).name or model.body(model.geom_bodyid[i]).name + "/unnamed"

    distances = {}
    for key, group in groups.items():
        candidates = [(mj.mj_geomDistance(model, state, a, b, 1., None), a, b)
                      for a in trunk for b in group]
        _require(all(np.isfinite(v) and v < 1. for v, _, _ in candidates), "invalid geom distance")
        distance, a, b = min(candidates)
        distances[key] = dict(distance_m=float(distance), pair=[name(a), name(b)], pairs=len(candidates))
    contacts = [dict(pair=[name(i) for i in c.geom], distance_m=float(c.dist),
                     active=bool(c.efc_address >= 0)) for c in state.contact
                if model.geom_bodyid[c.geom].all()]
    return dict(trunk_distances=distances, self_contacts=contacts)


def _matches_slabs(contact, leg):
    pair = set(contact["pair"])
    return (contact["active"] and contact["distance_m"] < 0
            and all(any(f"{name}_slab{i}" in pair for i in range(6)) for name in _source_pair(leg)))


def _passes(leg, control, intersects, measured):
    contacts, gaps = measured["self_contacts"], measured["trunk_distances"]
    if control:
        return (intersects and gaps["thigh"]["distance_m"] < 0
                and any(_matches_slabs(contact, leg) for contact in contacts))
    return (not intersects and not contacts
            and all(gaps[k]["distance_m"] > 0 for k in ("thigh", "calf", "foot")))


def _compare(mj, urdf, original, refined, row, event, *, control=False):
    from contact_geometry import audit_pair

    old, a = original
    new, b = refined
    leg = row["leg"]
    ids = [old.geom(name).id for name in _source_pair(leg)]
    _require(ids == row["geoms"], "wrong source pair")
    a.qpos[:] = row["qpos"]
    joints = {old.joint(i).name.removeprefix("hn_"): float(a.qpos[old.jnt_qposadr[i]])
              for i in range(1, old.njnt)}
    _require(joints == row["observed_rad"], "joint order or pose mismatch")
    if control:
        a.qpos[old.joint("hn_"+leg+"_thigh_joint").qposadr[0]] += DELTA_RAD
    b.qpos[:] = a.qpos
    mj.mj_forward(old, a)
    mj.mj_forward(new, b)
    _require(np.array_equal(a.qpos, b.qpos) and np.allclose(a.xpos, b.xpos, rtol=0, atol=1e-11)
             and np.allclose(a.xmat, b.xmat, rtol=0, atol=1e-11), "different link transforms")
    matches = [c for c in a.contact if c.geom.tolist() == ids and c.efc_address >= 0 and c.dist < 0]
    _require(matches, "original collision not detected")
    c = min(matches, key=lambda contact: contact.dist)
    geo = audit_pair(urdf, old, a, *ids, c.dist)
    _require(geo["hull_triangles_intersect"], "original convex hulls do not intersect")
    if not control:
        saved = row["geometry"]
        _require(abs(c.dist-event["separation_m"]) <= 1e-12
                 and np.asarray(event["xyz_m"]).shape == (3,)
                 and np.allclose(c.pos, event["xyz_m"], rtol=0, atol=1e-10)
                 and geo["triangles_intersect"] is saved["triangles_intersect"] is False
                 and abs(geo["surface_distance_m"]-saved["surface_distance_m"]) <= 1e-12
                 and [p["sha256"] for p in geo["parts"]] == [p["sha256"] for p in saved["parts"]],
                 "recorded source geometry or contact changed")
    refined_result = _measure(mj, new, b, leg)
    ok = _passes(leg, control, geo["triangles_intersect"], refined_result)
    return dict(physics_step=row["physics_step"], leg=leg, thigh_delta_rad=DELTA_RAD if control else 0.,
                original_contact_m=float(c.dist), source_gap_m=geo["surface_distance_m"],
                source_intersects=geo["triangles_intersect"], triangle_indices=geo["triangle_indices"],
                refined=refined_result, passed=ok)


def compare(root, data, paths):
    assets = validate_assets(root, data)
    import mujoco as mj
    from mujoco_gait import assemble, load_policy_io
    from refine_coverage import verify

    _require(mj.__version__ == "3.12.0", "expected MuJoCo 3.12.0")
    io = load_policy_io(root / "policies/urdf_v1/policy_io.yaml")
    urdf = root / URDF
    models = [assemble(io, urdf, data / SCENE, [-48.46, 119.61], refine=x) for x in (False, True)]
    original, refined = [(model, mj.MjData(model)) for model in models]
    for leg in ("FL", "FR", "RL", "RR"):
        _parts(refined[0], leg)
    sources, controls, seen = [], {}, set()
    for path in paths:
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        _require(digest not in seen, "duplicate contact file")
        seen.add(digest)
        samples = []
        for row, event in _records(json.loads(raw)):
            args = mj, urdf, original, refined, row, event
            samples.append(_compare(*args))
            if row["leg"] not in controls:
                controls[row["leg"]] = dict(source=path.name, **_compare(*args, control=True))
        sources.append(dict(source=path.name, sha256=digest, samples=samples))
    _require(controls, "missing contact samples")
    rows = [row for source in sources for row in source["samples"]]
    return dict(coverage=verify(urdf, *models), passed=all(r["passed"] for r in [*rows, *controls.values()]),
                samples=len(rows), source_commit=assets["source_commit"], urdf_sha256=assets["urdf_sha256"],
                sources=sources, positive_controls=controls, dynamic_replay=False,
                hardware_approved=False, policy_approved=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data"):
        parser.add_argument("--"+name, type=Path, required=True)
    parser.add_argument("contacts", type=Path, nargs="+")
    args = parser.parse_args(argv)
    try:
        result = compare(args.root.expanduser().resolve(), args.data.expanduser().resolve(), args.contacts)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, IndexError, ArithmeticError) as exc:
        print(json.dumps(dict(error=str(exc))), file=sys.stderr)
        return 1
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

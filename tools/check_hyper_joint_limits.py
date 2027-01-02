#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check the HYPER handoff without training or stepping a dynamics simulator.

Basic checks require Python 3.10+. --collision also needs numpy, the profile's
MuJoCo version and pinned assets (v0.1 upstream MJCF, v0.2 HYPER v1 URDF).
Source files are parsed as data; no upstream Python is imported or executed.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEGS = ("FL", "FR", "RL", "RR")
KINDS = ("hip", "thigh", "calf")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def grid(lo, hi, count):
    return [lo + (hi - lo) * i / (count - 1) for i in range(count)]


def project(config, pose):
    """Offline reproduction of the specified command mapping, by joint name."""
    require(set(pose) == set(config["joints"]), "joint names must match exactly")
    require(all(math.isfinite(v) for v in pose.values()), "nonfinite joint target")
    out = {}
    for name, joint in config["joints"].items():
        lo, hi = joint["command_rad"]
        out[name] = min(hi, max(lo, pose[name]))
    coupling = config["coupled_front_thigh"]
    for leg in coupling["legs"]:
        hip = out[f"{leg}_hip_joint"] * (1 if leg[1] == "L" else -1)
        thigh = f"{leg}_thigh_joint"
        upper = coupling["command_intercept_rad"] - coupling["slope"] * max(hip, 0)
        out[thigh] = min(out[thigh], upper)
    return out


def violations(config, pose, kind):
    bad = []
    for name, value in pose.items():
        lo, hi = config["joints"][name][kind + "_rad"]
        if value < lo - 1e-10 or value > hi + 1e-10:
            bad.append(name)
    coupling = config["coupled_front_thigh"]
    for leg in coupling["legs"]:
        hip = pose[f"{leg}_hip_joint"] * (1 if leg[1] == "L" else -1)
        value = pose[f"{leg}_thigh_joint"] + coupling["slope"] * max(hip, 0)
        if value > coupling[kind + "_intercept_rad"] + 1e-10:
            bad.append(leg + "_coupled")
    return bad


def ik(config, x, outward_y, down):
    g = config["geometry"]
    d, l1, l2 = g["hip_lateral_offset_m"], g["thigh_length_m"], g["calf_length_m"]
    depth2 = outward_y**2 + down**2 - d**2
    require(depth2 > 0, "foot target inside hip offset radius")
    depth = math.sqrt(depth2)
    hip = math.atan2(outward_y, down) - math.atan2(d, depth)
    cosine = (x*x + depth2 - l1*l1 - l2*l2) / (2*l1*l2)
    require(-1 <= cosine <= 1, "unreachable IK target")
    calf = -math.acos(cosine)
    thigh = math.atan2(-x, depth) - math.atan2(l2*math.sin(calf), l1+l2*math.cos(calf))
    return hip, thigh, calf


def fk(config, hip, thigh, calf):
    g = config["geometry"]
    d, l1, l2 = g["hip_lateral_offset_m"], g["thigh_length_m"], g["calf_length_m"]
    depth = l1*math.cos(thigh) + l2*math.cos(thigh+calf)
    return (-l1*math.sin(thigh)-l2*math.sin(thigh+calf),
            d*math.cos(hip)+depth*math.sin(hip),
            depth*math.cos(hip)-d*math.sin(hip))


def workspace_poses(config):
    nominal = {n: j["nominal_rad"] for n, j in config["joints"].items()}
    counts = config["design_workspace"]["grid_counts"]
    for leg in LEGS:
        w = config["design_workspace"]["front" if leg[0] == "F" else "rear"]
        axes = [grid(*w[key], count) for key, count in zip(("x_m", "outward_y_m", "down_m"), counts)]
        for point in itertools.product(*axes):
            angles = ik(config, *point)
            pose = nominal.copy()
            for kind, angle in zip(KINDS, angles):
                pose[f"{leg}_{kind}_joint"] = angle * (-1 if kind == "hip" and leg[1] == "R" else 1)
            yield leg, point, angles, pose


def basic_checks(config):
    expected = {f"{leg}_{kind}_joint" for leg in LEGS for kind in KINDS}
    require(config["schema_version"] == 1, "unsupported schema")
    require(set(config["joints"]) == expected, "expected all 12 named joints")
    require(config["units"]["position"] == "rad", "angles must be radians")
    require(config["scope"]["hardware_approved"] is False, "this profile is not hardware approved")
    for name, joint in config["joints"].items():
        for key in ("command_rad", "soft_rad", "upstream_model_rad"):
            bound = joint[key]
            require(len(bound) == 2 and all(math.isfinite(x) for x in bound) and bound[0] < bound[1], f"invalid {name} {key}")
        lo, hi = joint["command_rad"]
        sl, su = joint["soft_rad"]
        ml, mu = joint["upstream_model_rad"]
        require(ml <= lo <= sl <= joint["nominal_rad"] <= su <= hi <= mu, f"inconsistent ranges: {name}")
        require(joint["physical_rad"] is None, "do not label sampled geometry as physical certification")
    for end in ("F", "R"):
        for kind in KINDS:
            left, right = (config["joints"][f"{end}{side}_{kind}_joint"] for side in ("L", "R"))
            for key in ("command_rad", "soft_rad"):
                mirror = [-left[key][1], -left[key][0]] if kind == "hip" else left[key]
                require(right[key] == mirror, f"mirror mismatch: {end} {kind}")
    nominal = {n: j["nominal_rad"] for n, j in config["joints"].items()}
    require(not violations(config, nominal, "soft"), "nominal pose outside soft envelope")
    require(project(config, nominal) == nominal, "projection changes nominal pose")
    c = config["coupled_front_thigh"]
    require(sorted(c["legs"]) == ["FL", "FR"], "expected both front legs")
    require(math.isfinite(c["slope"]) and c["slope"] >= 0, "invalid coupling slope")
    require(0 < c["soft_intercept_rad"] <= c["command_intercept_rad"] < math.inf,
            "invalid coupled bounds")
    for leg in c["legs"]:
        hip = config["joints"][f"{leg}_hip_joint"]["command_rad"]
        outward_max = hip[1] if leg[1] == "L" else -hip[0]
        require(c["command_intercept_rad"] - c["slope"]*outward_max >= config["joints"][f"{leg}_thigh_joint"]["command_rad"][0], "coupled cap below lower bound")
    stats = {leg: {"samples": 0, "min_rad": [math.inf]*3, "max_rad": [-math.inf]*3, "max_fk_error_m": 0.0} for leg in LEGS}
    for leg, point, angles, pose in workspace_poses(config):
        require(not violations(config, pose, "soft"), f"workspace outside soft envelope: {leg}, {point}")
        require(not violations(config, pose, "command"), f"workspace outside command envelope: {leg}, {point}")
        s = stats[leg]
        s["samples"] += 1
        s["min_rad"] = [min(a, b) for a, b in zip(s["min_rad"], angles)]
        s["max_rad"] = [max(a, b) for a, b in zip(s["max_rad"], angles)]
        s["max_fk_error_m"] = max(s["max_fk_error_m"], max(abs(a-b) for a, b in zip(point, fk(config, *angles))))
    require(max(s["max_fk_error_m"] for s in stats.values()) < 1e-10, "IK/FK mismatch")
    return {"passed": True, "joint_count": 12, "workspace": stats}


def verify_sources(source_root, manifest, config, *, urdf=False):
    require(manifest["hyper"]["commit"] == config["source"]["commit"], "source commit mismatch")
    verified = []
    # Only these source files are consumed by the geometric check.
    for item in manifest["hyper"]["files"]:
        name = item["path"]
        if not (name.startswith("meshes/collision/") or
                (not urdf and name in ("urdf/hyper.urdf", "mujoco/hyper_scene.xml"))):
            continue
        data = (source_root / name).read_bytes()
        digest = hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()
        require(digest == item["git_blob_sha"], "upstream asset changed: " + name)
        verified.append(name)
    if urdf:
        name = "hypernova_hyper.urdf"
        digest = hashlib.sha256((source_root / name).read_bytes()).hexdigest()
        require(digest == config["source"]["urdf_sha256"], "HYPER v1 URDF changed")
        verified.append(name)
        require(len(verified) == 37, "expected URDF and 36 collision meshes")
    return verified


def load_urdf_model(path):
    """Build the robot-only collision model, preserving feet and named joint frames."""
    import mujoco

    spec = mujoco.MjSpec.from_file(str(path))
    spec.compiler.fusestatic = False
    spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
    spec.body("trunk").add_freejoint()
    model = spec.compile()
    require(model.ngeom == 62 and model.njnt == 13, "unexpected HYPER model geometry")
    return model


def collision_checks(config, source_root, manifest):
    import mujoco
    import numpy as np

    protocol = config["validation_protocol"]
    require(mujoco.__version__ == protocol["mujoco_version"], "use the pinned MuJoCo version")
    model_kind = protocol.get("model", "upstream_mjcf")
    require(model_kind in ("hn_v1_hyper_urdf", "upstream_mjcf"), "unknown collision model")
    urdf = model_kind == "hn_v1_hyper_urdf"
    verified = verify_sources(source_root, manifest, config, urdf=urdf)
    if urdf:
        model = load_urdf_model(source_root / "hypernova_hyper.urdf")
        for name, joint in config["joints"].items():
            require(np.allclose(model.joint(name).range, joint["upstream_model_rad"], atol=1e-7, rtol=0),
                    "URDF joint range mismatch: " + name)
    else:
        model = mujoco.MjModel.from_xml_path(str(source_root / "mujoco/hyper_scene.xml"))
    data = mujoco.MjData(model)
    if not urdf:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] = protocol["root_height_m"]
    initial = data.qpos.copy()
    nominal = {n: j["nominal_rad"] for n, j in config["joints"].items()}
    addresses = {n: int(model.joint(n).qposadr[0]) for n in nominal}
    # Widen contact queries only, without dynamics, to report near contacts too.
    model.geom_margin[:] = protocol["near_contact_query_m"]
    tolerance = protocol["penetration_tolerance_m"]

    def geom_name(i):
        return model.geom(i).name or model.body(int(model.geom_bodyid[i])).name + ":unnamed_geom"

    def evaluate(pose, stat):
        data.qpos[:] = initial
        for name, value in pose.items():
            data.qpos[addresses[name]] = value
        mujoco.mj_forward(model, data)  # kinematics/contact computation; never mj_step
        stat["evaluations"] += 1
        penetrated = False
        for contact in data.contact:
            distance = float(contact.dist)
            if distance < stat["minimum_reported_distance_capped_m"]:
                stat["minimum_reported_distance_capped_m"] = distance
                stat["closest_pair"] = [geom_name(int(contact.geom1)), geom_name(int(contact.geom2))]
                stat["closest_pose_rad"] = dict(pose)
            penetrated |= distance < -tolerance
        stat["penetrating_configurations"] += int(penetrated)

    def empty():
        return {"evaluations": 0, "penetrating_configurations": 0,
                "minimum_reported_distance_capped_m": protocol["near_contact_query_m"],
                "closest_pair": None, "closest_pose_rad": None}

    def leg_grid(leg, counts):
        return itertools.product(*(grid(*config["joints"][f"{leg}_{kind}_joint"]["command_rad"], n) for kind, n in zip(KINDS, counts)))

    def apply_leg(pose, leg, values):
        pose.update({f"{leg}_{kind}_joint": value for kind, value in zip(KINDS, values)})

    results = {}
    # A known bad front pose must be detected, rather than a trivially empty checker.
    known_bad = nominal.copy()
    known_bad.update(FL_hip_joint=0.3, FL_thigh_joint=1.2)
    stat = empty()
    evaluate(known_bad, stat)
    require(stat["penetrating_configurations"] == 1, "collision regression pose not detected")
    results["known_bad_regression"] = stat
    if urdf:
        # The second pose is inside a box with front thigh max 1.25, away from
        # some of its corners. The third combines independent policy extrema.
        cases = [known_bad, dict(nominal, FL_hip_joint=0., FL_thigh_joint=1.25, FL_calf_joint=-.90,
                                 RL_hip_joint=-.01838, RL_thigh_joint=.30, RL_calf_joint=-1.58653),
                 dict(nominal, RL_hip_joint=-.453, RR_hip_joint=.402)]
        safe = empty()
        for label, pose in zip(("front", "same_side", "rear_pair"), cases):
            if label != "front":
                stat = empty()
                evaluate(pose, stat)
                require(stat["penetrating_configurations"] == 1, "missed collision: " + label)
                results["known_bad_" + label] = stat
            evaluate(project(config, pose), safe)
        results["projected_regression_poses"] = safe

    stat = empty()
    max_fk_error = 0.0
    for leg, point, _, pose in workspace_poses(config):
        evaluate(pose, stat)
        sign = 1 if leg[1] == "L" else -1
        expected = np.array([point[0], sign*point[1], -point[2]])
        measured = data.xpos[model.body(leg + "_foot").id] - data.xpos[model.body(leg + "_hip").id]
        max_fk_error = max(max_fk_error, float(np.max(np.abs(expected-measured))))
    stat["max_urdf_ik_error_m" if urdf else "max_mjcf_ik_error_m"] = max_fk_error
    require(max_fk_error < 2e-6, "IK does not match model foot coordinates")
    results["workspace"] = stat
    print("workspace checked", flush=True)

    stat = empty()
    for leg in LEGS:
        for angles in leg_grid(leg, protocol["leg_grid_counts"]):
            pose = nominal.copy()
            apply_leg(pose, leg, angles)
            evaluate(project(config, pose), stat)
    results["single_leg_grids"] = stat
    print("single-leg grids checked", flush=True)

    stat = empty()
    nodes = protocol["pair_grid_count"]
    for a, b in itertools.combinations(LEGS, 2):
        for qa, qb in itertools.product(list(leg_grid(a, [nodes]*3)), list(leg_grid(b, [nodes]*3))):
            pose = nominal.copy()
            apply_leg(pose, a, qa)
            apply_leg(pose, b, qb)
            evaluate(project(config, pose), stat)
    results["all_six_leg_pair_grids"] = stat
    print("all leg-pair grids checked", flush=True)

    stat = empty()
    names = list(nominal)
    for values in itertools.product(*(config["joints"][n]["command_rad"] for n in names)):
        evaluate(project(config, dict(zip(names, values))), stat)
    results["projected_box_corners"] = stat

    stat = empty()
    rng = np.random.default_rng(protocol["seed"])
    for _ in range(protocol["random_samples"]):
        pose = {n: float(rng.uniform(*config["joints"][n]["command_rad"])) for n in names}
        projected = project(config, pose)
        require(not violations(config, projected, "command"), "invalid projected command")
        evaluate(projected, stat)
    results["full_body_random"] = stat
    print("full-body sampling checked", flush=True)

    # Adjacent geometries already overlap at nominal due to joint assembly and convex hulls.
    # Quantify this separately; do not misreport the default collision filter as full CAD QA.
    evaluate(nominal, empty())
    adjacent_overlaps = []
    for i, j in itertools.combinations(range(0 if urdf else 1, model.ngeom), 2):
        bi, bj = int(model.geom_bodyid[i]), int(model.geom_bodyid[j])
        if bi == bj or (model.body_parentid[bi] != bj and model.body_parentid[bj] != bi):
            continue
        distance = mujoco.mj_geomDistance(model, data, i, j, .001, None)
        if distance < -tolerance:
            adjacent_overlaps.append([geom_name(i), geom_name(j)])
    accepted = [v for k, v in results.items() if not k.startswith("known_bad_")]
    return {"passed": all(s["penetrating_configurations"] == 0 for s in accepted),
            "mujoco_version": mujoco.__version__, "numpy_version": np.__version__,
            "verified_source_file_count": len(verified), "seed": protocol["seed"],
            "accepted_envelope_evaluations": sum(s["evaluations"] for s in accepted),
            "sampled_minimum_reported_distance_m": min(s["minimum_reported_distance_capped_m"] for s in accepted),
            "cases": results, "adjacent_overlapping_pairs_at_nominal": adjacent_overlaps,
            "interpretation": "default nonadjacent convex collision pairs only; not a continuous, CAD, dynamic or hardware safety certificate"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "policies/hyper/joint_limits_v0.1.json")
    parser.add_argument("--sources", type=Path, default=ROOT / "policies/hyper/joint_limits_sources.json")
    parser.add_argument("--source-root", type=Path, help="v0.1: upstream HYPER root, v0.2: description/hn_v1_hyper")
    parser.add_argument("--collision", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    report = {"profile_id": config["profile_id"], "source_commit": config["source"]["commit"],
              "config_sha256": hashlib.sha256(args.config.read_bytes()).hexdigest(),
              "checker_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "basic": basic_checks(config), "collision": None,
              "training_executed": False, "dynamics_stepped": False, "hardware_tested": False}
    if args.collision:
        require(args.source_root is not None, "--collision requires --source-root")
        report["collision"] = collision_checks(config, args.source_root, json.loads(args.sources.read_text()))
    report["passed"] = report["basic"]["passed"] and (report["collision"] is None or report["collision"]["passed"])
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({"passed": report["passed"], "workspace_poses": sum(s["samples"] for s in report["basic"]["workspace"].values()),
                      "collision_evaluations": report["collision"]["accepted_envelope_evaluations"] if report["collision"] else None,
                      "hardware_tested": False}, ensure_ascii=False))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

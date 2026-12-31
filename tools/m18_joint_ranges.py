#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M18 offline position envelope for IF-12 SIM. No motor calibration or I/O."""
import argparse
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

if __package__:
    from .check_hyper_joint_limits import violations
else:
    from check_hyper_joint_limits import violations


ROOT = Path(__file__).resolve().parents[1]
PROFILE = "policies/hyper/joint_limits_v0.1.json"
URDF = "description/hn_v1_hyper/hypernova_hyper.urdf"
POLICY = "policies/urdf_v1/policy_io.yaml"
SOURCE = "44c6847207db06d232d8eee19bccab473123f815"
SHA256 = {
    PROFILE: "0456ab38478efe4fffc26e02692b7f370ab42c3b0f19df0ff61ae5d9c5ae22a2",
    URDF: "4ccb21c80d3c1ca50e6e852d79ee5698ae4f24ed2c0bef006a622196199046e5",
    POLICY: "4ee706f6b1eec2845fd7f94250b7b726e0be457d88a786c05b1fbf93ec05dfbb",
}
SLOTS = tuple(f"{leg}_{part}_joint" for leg in ("FL", "FR", "RL", "RR")
              for part in ("hip", "thigh", "calf"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def pinned(root, name):
    data = (root / name).read_bytes()
    require(hashlib.sha256(data).hexdigest() == SHA256[name], f"unexpected input digest: {name}")
    return data


def unique(pairs):
    result = {}
    for name, value in pairs:
        require(name not in result, f"duplicate key: {name}")
        result[name] = value
    return result


def mrad(value):
    scaled = Fraction(str(value)) * 1000
    require(scaled.denominator == 1, "non-integral mrad boundary")
    return int(scaled)


def profile():
    return json.loads(pinned(ROOT, PROFILE), object_pairs_hook=unique)


def axes(config, robot, policy):
    """Cross-check the two axis orders, coordinate frames and each model limit."""
    joints = config["joints"]
    order = policy["joints"]["order"]
    model = unique((j.attrib["name"], j) for j in robot.findall("joint") if j.get("type") != "fixed")
    require(robot.get("name") == "hn_v1_hyper" and policy["robot"]["urdf"] == URDF
            and len(order) == len(SLOTS) and set(order) == set(model) == set(joints) == set(SLOTS),
            "expected 12 distinct HYPER v1 axis names")
    require(config["scope"]["hardware_approved"] is False and
            config["scope"]["physical_joint_limits_verified"] is False, "expected SIM-only profile")
    motor, rows = config["actuator"], []
    for slot, name in enumerate(SLOTS):
        j, spec = model[name], joints[name]
        leg, part, _ = name.split("_")
        parent = {"hip": "trunk", "thigh": leg+"_hip", "calf": leg+"_thigh"}[part]
        lim = j.find("limit")
        axis = list(map(float, j.find("axis").attrib["xyz"].split()))
        require(j.get("type") == "revolute" and j.find("parent").get("link") == parent
                and j.find("child").get("link") == leg+"_"+part
                and axis == config["coordinates"][part+"_axis"], f"frame mismatch: {name}")
        bounds = [float(lim.attrib[k]) for k in ("lower", "upper")]
        require(bounds == spec["upstream_model_rad"] and spec["physical_rad"] is None
                and float(lim.get("effort")) == motor["simulation_peak_effort_Nm"]
                and float(lim.get("velocity")) == motor["simulation_velocity_limit_rad_s"],
                f"model limit mismatch: {name}")
        nominal = spec["nominal_rad"]
        lo, hi = spec["command_rad"]
        a, b = spec["soft_rad"]
        require(bounds[0] <= lo <= a < nominal < b <= hi <= bounds[1]
                and nominal == policy["joints"]["default_pos_rad"][name], f"range mismatch: {name}")
        rows.append(dict(slot=slot, policy_index=order.index(name), joint=name, axis_xyz=axis,
                         nominal_mrad=mrad(nominal), command_mrad=[mrad(lo), mrad(hi)],
                         soft_mrad=[mrad(a), mrad(b)], model_rad=bounds,
                         physical_joint_rad=None, absolute_rotor_rad=None,
                         calibration=dict(direction=None, zero_rad=None, effective_ratio=None)))
    return rows


def outside(rows, pose):
    """Whole-group check on signed, joint-side IF-12 integer positions only."""
    require(tuple(r["joint"] for r in rows) == SLOTS, "invalid IF-12 slots")
    require(type(pose) is dict and set(pose) == set(SLOTS), "expected exactly 12 named positions")
    require(all(type(q) is int and -32768 <= q <= 32767 for q in pose.values()),
            "expected signed int16 mrad values")
    bad = []
    for row in rows:
        lo, hi = row["command_mrad"]
        if not lo <= pose[row["joint"]] <= hi:
            bad.append(row["joint"])
    for leg, sign in (("FL", 1), ("FR", -1)):
        outward = max(0, sign * pose[leg+"_hip_joint"])
        if 20*pose[leg+"_thigh_joint"] + 33*outward > 28000:
            bad.append(leg+"_coupled")
    return bad


def _f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def _round_wire(x):
    return int(math.copysign(math.floor(abs(_f32(x))*1000 + .5), x))


def sweep(config, rows):
    """Compare exact mrad boundaries with v0.1 and a non-fused float32 expression."""
    rule = config["coupled_front_thigh"]
    require(rule["legs"] == ["FL", "FR"] and Fraction(str(rule["slope"])) == Fraction(33, 20)
            and mrad(rule["command_intercept_rad"]) == 1400, "unexpected coupling")
    limits = {r["joint"]: r["command_mrad"] for r in rows}
    nominal = {r["joint"]: r["nominal_mrad"] for r in rows}
    require(not outside(rows, nominal), "invalid nominal pose")
    for name, (lo, hi) in limits.items():
        for q in (lo-1, lo, lo+1, hi-1, hi, hi+1):
            pose = dict(nominal, **{name: q})
            require(outside(rows, pose) == ([] if lo <= q <= hi else [name]),
                    f"axis boundary mismatch: {name}")
    totals, float_edges = {}, []
    for leg, sign in (("FL", 1), ("FR", -1)):
        hip, thigh = leg+"_hip_joint", leg+"_thigh_joint"
        low, high = limits[hip]
        lo, hi = limits[thigh]
        accepted = 0
        for h in range(low, high+1):
            outward = max(0, sign*h)
            top = min(hi, (28000-33*outward)//20)
            # Exhaust the front pair's scalar command grid. The two legs are
            # independent. No all-joint collision or reachability claim follows.
            for t in range(lo, hi+1):
                fits = 20*t + 33*outward <= 28000
                reference = (t/1000 + rule["slope"]*(outward/1000)
                             <= rule["command_intercept_rad"]+1e-10)
                require(fits == reference, "integer and profile grid disagree")
                accepted += fits
            for t in (top, top+1):
                p = dict(nominal, **{hip: h, thigh: t})
                expected = violations(config, {k: v/1000 for k, v in p.items()}, "command")
                require(outside(rows, p) == expected and bool(expected) == (t > top),
                        f"coupled boundary mismatch: {leg} {h}, {t}")
            # Reconstruct the pre-M18 non-fused float32 check for comparison.
            product = _f32(_f32(rule["slope"]) * _f32(outward/1000))
            if _f32(_f32(top/1000) + product) > _f32(rule["command_intercept_rad"]):
                float_edges.append(dict(leg=leg, hip_mrad=h, thigh_mrad=top))
        total = (high-low+1)*(hi-lo+1)
        totals[leg] = dict(pairs=total, accepted=accepted, rejected=total-accepted)
    proposal = {k: v/1000 for k, v in nominal.items()}
    proposal.update(FL_hip_joint=.2006, FL_thigh_joint=1.06855)
    wire = {k: _round_wire(v) for k, v in proposal.items()}
    require(not violations(config, proposal, "command") and outside(rows, wire) == ["FL_coupled"],
            "rounded crossing was not rejected")
    return dict(scalar_boundary_cases=6*len(rows), grids=totals, integer_profile_mismatches=0,
                legacy_nonfused_float32_false_rejects=float_edges,
                rounding_counterexample=dict(leg="FL", raw_rad=[.2006, 1.06855],
                                              rounded_mrad=[wire["FL_hip_joint"], wire["FL_thigh_joint"]]))


def handoff(root):
    import yaml

    config = profile()
    robot = ET.fromstring(pinned(root, URDF))
    policy = yaml.safe_load(pinned(root, POLICY))
    rows = axes(config, robot, policy)
    return dict(scope="SIM_JOINT_OUTPUT_ONLY", hardware_approved=False, motor_limits_verified=False,
                calibrated_axes=0, robot_source_commit=SOURCE, profile=config["profile_id"], sha256=SHA256,
                nominal_pose_mrad={r["joint"]: r["nominal_mrad"] for r in rows},
                wire=dict(field="q_mrad", type="int16", joint_side=True, inclusive=True),
                coupling=dict(legs=["FL", "FR"], outward_sign=[1, -1],
                              command="20*thigh_mrad + 33*max(0, outward_sign*hip_mrad) <= 28000",
                              soft="20*thigh_mrad + 33*max(0, outward_sign*hip_mrad) <= 27600"),
                axes=rows, checks=sweep(config, rows))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="pinned 44c6847 source directory")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--verify", type=Path, help="compare published handoff to regenerated content")
    action.add_argument("--pose-mrad", type=Path, help="JSON object of all 12 named joint positions")
    args = parser.parse_args(argv)
    try:
        report = handoff(args.root.expanduser())
        if args.verify:
            saved = json.loads(args.verify.read_bytes(), object_pairs_hook=unique)
            require(json.dumps(saved, sort_keys=True) == json.dumps(report, sort_keys=True),
                    "published handoff differs from pinned inputs")
            report = dict(match=True, hardware_approved=False, checks=report["checks"])
        if args.pose_mrad:
            bad = outside(report["axes"], json.loads(args.pose_mrad.read_bytes(), object_pairs_hook=unique))
            report = dict(sim_position_ok=not bad, outside=bad, hardware_approved=False)
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report.get("sim_position_ok", True) else 1
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(json.dumps(dict(error=str(exc), hardware_approved=False)), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

# SPDX-License-Identifier: Apache-2.0
"""Pinned HYPER v1 joint-side envelope shared by policy sessions and offline tooling."""
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path


PROFILE = "policies/hyper/joint_limits_v0.1.json"
PROFILE_SHA256 = "0456ab38478efe4fffc26e02692b7f370ab42c3b0f19df0ff61ae5d9c5ae22a2"
SLOTS = tuple(f"{leg}_{part}_joint" for leg in ("FL", "FR", "RL", "RR")
              for part in ("hip", "thigh", "calf"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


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
    data = (Path(__file__).resolve().parents[2] / PROFILE).read_bytes()
    require(hashlib.sha256(data).hexdigest() == PROFILE_SHA256, f"unexpected input digest: {PROFILE}")
    return json.loads(data, object_pairs_hook=unique)


def sim_measurement_limits():
    """Joint-side IF-12 measurement bounds, independent of command limits and physical calibration."""
    config = profile()
    actuator = config["actuator"]
    require(config["scope"]["hardware_approved"] is False and actuator["calf_belt_ratio"] == 1,
            "expected uncalibrated simulation profile")
    gear = actuator["gear_ratio"]
    # Each measurement is rounded first on the GO wire, then to an IF-12
    # integer. Include at most half of each quantization step, never clip.
    angle_unit = 6.28318 / (32768 * gear)
    speed_unit = 6.28318 / (256 * gear)
    torque_unit = gear / 256

    def upper(value, unit):
        return math.floor(1000 * (value + unit / 2) + .5)

    angles = []
    for name in SLOTS:
        lo, hi = config["joints"][name]["upstream_model_rad"]
        angles.append((-upper(-lo, angle_unit), upper(hi, angle_unit)))
    velocity = actuator["simulation_velocity_limit_rad_s"]
    # Two positions together can differ by one GO step plus one IF-12
    # milliradian purely from rounding. Use nanoradians for integer MCU math.
    delta_error_nrad = 1_000_000 + math.ceil(angle_unit * 1_000_000_000)
    return (tuple(angles), upper(velocity, speed_unit),
            upper(actuator["simulation_peak_effort_Nm"], torque_unit),
            mrad(velocity), delta_error_nrad)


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

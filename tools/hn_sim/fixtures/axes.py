# SPDX-License-Identifier: Apache-2.0
"""Offline staged IF-12 tests. All inputs, limits, encoder values and timing are synthetic.

Set HN_M6_INTERFACES_PREFIX to the colcon install/hn_interfaces directory to
compile with generated Jazzy message headers. Neither mode starts ROS or DDS.
"""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[3]
LINK = ROOT / "firmware/hn_link"
PROTOCOL = ROOT / "ros_pkgs/hn_device_protocol"
STAGES = {"single_axis": 1, "single_leg": 3, "fixed_body": 12}
INJECTIONS = {
    "single_axis": {"reverse": "REVERSE", "position": "POSITION", "speed": "SPEED",
                    "coast": "STILL_MOVING", "outside_mask": "UNSELECTED_AXIS"},
    "single_leg": {"missing": "MISSING_FEEDBACK", "axis_fault": "AXIS_FAULT",
                   "outside_mask": "UNSELECTED_AXIS", "coast": "STILL_MOVING"},
    "fixed_body": {"missing": "MISSING_FEEDBACK", "mixed": "MIXED_SAMPLE", "axis_fault": "AXIS_FAULT",
                   "duplicate_name": "NAME", "wrong_bus": "MAPPING", "wrong_sign": "MAPPING",
                   "wrong_zero": "MAPPING", "wrong_ratio": "MAPPING", "wrong_board": "MAPPING"},
}
COMMON = {"old_generation": "SESSION", "disconnect": "DEADLINE", "limit": "LIMIT",
          "stop_missing": "MISSING_FEEDBACK"}

# Value-only test double for the exact fields read by M2 host.cpp (IF-20/21,
# 44c6847). No generated ROS code, middleware, serialization or device API.
COMMAND = """#pragma once
#include <cstdint>
#include <string>
#include <vector>
namespace hn_interfaces::msg {
struct JointTargets {
  std::vector<std::string> name;
  std::vector<float> position, velocity, kp, kd, effort;
};
struct JointCommand {
  static constexpr std::uint8_t MODE_CUT = 2, MODE_ACTIVE = 3;
  std::uint8_t mode{};
  JointTargets targets;
};
}
"""


def _build(work):
    prefix = os.getenv("HN_M6_INTERFACES_PREFIX")
    if prefix is None:
        header = work / "hn_interfaces/msg/joint_command.hpp"
        header.parent.mkdir(parents=True)
        header.write_text(COMMAND, encoding="utf-8")
        includes = ["-I", work]
    else:
        generated = Path(prefix).resolve() / "include/hn_interfaces"
        if not prefix or not (generated / "hn_interfaces/msg/joint_command.hpp").is_file():
            raise FileNotFoundError("HN_M6_INTERFACES_PREFIX must contain generated hn_interfaces headers")
        includes = ["-I", generated]
        for package in ("builtin_interfaces", "std_msgs", "rcutils", "rosidl_typesupport_interface",
                        "rosidl_runtime_cpp", "rosidl_runtime_c", "rosidl_typesupport_cpp"):
            includes.extend(["-isystem", Path("/opt/ros/jazzy/include") / package])
    flags = ["-Wall", "-Wextra", "-Wpedantic", "-Werror", "-I", LINK / "include"]
    objects = []
    for unit in ("codec", "mapping", "receiver"):
        objects.append(work / f"{unit}.o")
        subprocess.run(["cc", "-std=c11", *flags, "-c", LINK / f"src/{unit}.c", "-o", objects[-1]],
                       cwd=work, check=True, timeout=30)
    exe = work / "axes"
    subprocess.run(["c++", "-std=c++17", *flags, *includes, "-I", PROTOCOL / "include",
                    Path(__file__).resolve().with_suffix(".cpp"), PROTOCOL / "src/host.cpp",
                    PROTOCOL / "src/telemetry.cpp", *objects, "-o", exe], cwd=work, check=True, timeout=60)
    return exe


def _trial(exe, board, width, first, sign, injection):
    lines = subprocess.run([exe, board, str(first), str(width), str(sign), injection],
                           text=True, stdout=subprocess.PIPE, check=True, timeout=5).stdout.splitlines()
    axes, speeds = [], []
    for line in lines[:-1]:
        if line.startswith("SPEED "):
            _, dt, peak = line.split()
            speeds.append([int(dt), float(peak)])
            continue
        tag, name, bus, motor, direction, zero, gear, qt, vt, q, v, fault = line.split()
        if tag != "AXIS":
            raise ValueError("Unexpected IF-12 report")
        axes.append(dict(name=name, bus=bus, motor_id=int(motor), direction=int(direction),
                         zero_mrad=int(zero), gear_ratio=int(gear) / 100, target_rad=float(qt),
                         target_rad_s=float(vt), measured_rad=float(q), measured_rad_s=float(v), fault=int(fault)))
    tag, reason, active, ready, accepted, applied, frames, stop, expiry = lines[-1].split()
    if tag != "RESULT":
        raise ValueError("Missing IF-12 result")
    return dict(first_slot=first, sign=sign, reason=reason, output_active=bool(int(active)),
                pending=bool(int(ready)), accepted=int(accepted), applied=int(applied), frames=int(frames),
                stop_confirmed_after_cut_ms=None if stop == "-1" else int(stop),
                expiry_after_apply_ms=None if expiry == "-1" else int(expiry), axes=axes,
                post_cut_ms_and_peak_rad_s=speeds)


def _stage(exe, board, stage, injection="nominal", expected="STOPPED", previous=None):
    width = STAGES[stage]
    data = dict(board=board, selected_axes=width, injection=injection, expected=expected,
                command_type="generated" if "HN_M6_INTERFACES_PREFIX" in os.environ else "fixture")
    # A negative test may pass with motion blocked. Only a confirmed, successful
    # stop across every group and both directions qualifies the next test fixture.
    if previous is not None and not previous["qualified"]:
        return dict(data, passed=expected == "PREREQUISITE", reason="PREREQUISITE", qualified=False, trials=[])
    groups = ((i, d) for i in range(0, 12, width) for d in (-1, 1))
    if injection != "nominal":
        groups = [(0 if width == 12 else 3, 1)]
    trials = [_trial(exe, board, width, i, d, injection) for i, d in groups]
    passed = all(t["reason"] == expected and not t["output_active"] and not t["pending"] for t in trials)
    if expected == "STOPPED":
        passed &= all(t["accepted"] == t["applied"] == 1 and len(t["axes"]) == width
                      and t["stop_confirmed_after_cut_ms"] == 60 for t in trials)
    else:
        pre_motion = expected in ("LIMIT", "MAPPING", "NAME", "UNSELECTED_AXIS", "SESSION")
        passed &= all(t["applied"] == int(not pre_motion) and t["stop_confirmed_after_cut_ms"] is None
                      for t in trials)
        if expected == "DEADLINE":
            passed &= trials[0]["expiry_after_apply_ms"] == 35  # 40 ms TTL - 2 ms skew - 3 ms until apply
    return dict(data, passed=passed, qualified=passed and expected == "STOPPED",
                reason=trials[0]["reason"] if passed else "UNEXPECTED_RESULT", trials=trials)


def run_scenarios():
    """Return JSON-safe evidence keyed by stage, board and optional injection."""
    results = {}
    with TemporaryDirectory(prefix="hn-m6-axes-") as temp:
        exe = _build(Path(temp))
        for board in ("PCBA", "R7"):
            previous = unconfirmed = None
            for stage in STAGES:
                key = f"{stage}_{board.lower()}"
                if unconfirmed is not None:
                    results[key + "_prerequisite"] = _stage(
                        exe, board, stage, "prior_unconfirmed_stop", "PREREQUISITE", unconfirmed)
                results[key] = _stage(exe, board, stage, previous=previous)
                for fault, expected in (INJECTIONS[stage] | COMMON).items():
                    results[f"{key}_{fault}"] = _stage(exe, board, stage, fault, expected, previous)
                previous = results[key]
                unconfirmed = results.get(key + "_coast")
    return results

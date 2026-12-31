# SPDX-License-Identifier: Apache-2.0
"""Bind one isolated SIM build to its interface, policy, firmware and two host bridges."""
import argparse
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV = "ros_pkgs/hn_nav2_sim/config/nav2_params.yaml"
EXTRACT = ("ros_pkgs/hn_interfaces/**/*", "ros_pkgs/hn_robot_state/**/*", NAV)
GO = ("firmware/nucleo-g474-motor-test/include/go_m8010.h", "firmware/nucleo-g474-motor-test/src/go_m8010.c")
# Generated from the archived 44c6847 files, independent of the project checkout.
REFERENCE = "f8a38dabf8de6f00ede029eebc4b4b6f39d1be678da2aca87013e87b9329cc9e"
MOTOR = "df5186fb482c5cff025f2b3a5577910440a9e6af72ef2dd167f128dfe0aea88a"
SOURCES = (
    "firmware/hn_control/src/*.c", "firmware/hn_control/include/*.h", "firmware/hn_link/include/**/*.h",
    "firmware/hn_link/src/*.c", "firmware/hn_control/test/loop_bridge.cpp", "firmware/hn_control/test/m*.py",
    "firmware/hn_control/test/CMakeLists.txt", "ros_pkgs/hn_device_protocol/include/**/*",
    "policies/hn_policy/*.py", "policies/hyper/joint_limits_v0.1.json", "tools/m18_joint_ranges.py",
    "tools/generate_hn_sim_limits.py", "tools/fastdds_sim.sh", "tools/check_hyper_joint_limits.py",
    "ros_pkgs/hn_motion_guard/CMakeLists.txt", "ros_pkgs/hn_device_protocol/CMakeLists.txt",
    "ros_pkgs/hn_gateway/test/m25_audit.py", "ros_pkgs/hn_patrol/test/terrain_trial.py",
    "ros_pkgs/hn_motion_guard/src/*", "ros_pkgs/hn_motion_guard/include/**/*",
    "ros_pkgs/hn_sim_interfaces/msg/*", "ros_pkgs/hn_device_protocol/src/*",
    "ros_pkgs/hn_patrol/hn_patrol/*.py", "ros_pkgs/hn_gateway/hn_gateway/*.py",
    "ros_pkgs/hn_gateway/hn_gateway/static/*", "ros_pkgs/hn_gateway/test/sim_console.py",
    "ros_pkgs/hn_gateway/test/m32_audit.py", "ros_pkgs/hn_gateway/test/m32_http_trial.py",
    "ros_pkgs/hn_gateway/test/m24_http_trial.py", "ros_pkgs/hn_gateway/test/sim_http_trial.py",
    "ros_pkgs/hn_patrol/test/m32*.py", "ros_pkgs/hn_patrol/test/sensor_replay.py",
    "ros_pkgs/hn_patrol/test/planar_world.py", "ros_pkgs/hn_patrol/test/integrated_plant.py",
    "ros_pkgs/hn_patrol/test/sensor_plant.py", "ros_pkgs/hn_patrol/test/nav2_sim.py",
    "ros_pkgs/hn_patrol/test/gait_assets.py", "ros_pkgs/hn_motion_guard/test/sim_support.py",
    "ros_pkgs/hn_patrol/test/campus_runtime.py", "ros_pkgs/hn_patrol/test/verify_sim.sh",
)
DDS = {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
       "RMW_FASTRTPS_PUBLICATION_MODE": "SYNCHRONOUS", "RMW_FASTRTPS_USE_QOS_FROM_XML": "0",
       "SKIP_DEFAULT_XML": "1"}


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def files(base, patterns):
    return {str(p.relative_to(base)): sha(p) for pattern in patterns for p in sorted(base.glob(pattern))
            if p.is_file() and "__pycache__" not in p.parts}


def digest(table):
    return hashlib.sha256(json.dumps(table, sort_keys=True).encode()).hexdigest()


def inputs(root):
    extracted = files(root, EXTRACT)
    if digest(extracted) != REFERENCE:
        raise ValueError("M32_INTERFACE_MISMATCH")
    sources = files(ROOT, SOURCES)
    if any(pattern not in sources for pattern in SOURCES if "*" not in pattern):
        raise ValueError("M32_SOURCE_MISSING")
    return dict(reference="44c6847207db06d232d8eee19bccab473123f815", extracted=extracted,
                sources=sources, board="R7", policy="SteeringTrot", dds=DDS)


def bundle(root, build):
    manifest = inputs(root)
    if json.loads((root/"m32-inputs.json").read_text()) != manifest:
        raise ValueError("M32_BUILD_INPUT_CHANGED")
    motor = files(build, GO)
    if digest(motor) != MOTOR:
        raise ValueError("M32_GO_MISMATCH")
    return dict(manifest, motor=motor, generated_limits=sha(build/"hn_sim_limits.h"),
                bridges={mode: sha(build/mode/"loop_bridge") for mode in ("native", "sanitized")})


def admit(root, nav, binary, folder):
    if (nav.resolve() != (root/NAV).resolve() or binary.name != "loop_bridge" or binary.parent.name != "native"
            or any(os.getenv(key) != value for key, value in DDS.items())):
        raise ValueError("M32_SIM_CONFIGURATION")
    record = bundle(root, binary.parent.parent)
    if record != json.loads((root/"m32-build.json").read_text()):
        raise ValueError("M32_BUILD_MISMATCH")
    with (folder/"bundle.json").open("x") as f:
        json.dump(record, f, sort_keys=True, indent=2)
        f.write("\n")


def replay_bundle(root, binary, folder):
    record = json.loads((folder/"bundle.json").read_text())
    if (record != bundle(root, binary.parent.parent) or sha(binary) != record["bridges"]["sanitized"]):
        raise ValueError("M32_REPLAY_MISMATCH")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("--build", type=Path)
    args = cli.parse_args()
    target = args.root/("m32-build.json" if args.build else "m32-inputs.json")
    result = bundle(args.root, args.build) if args.build else inputs(args.root)
    with target.open("x") as f:
        json.dump(result, f, sort_keys=True, indent=2)
        f.write("\n")

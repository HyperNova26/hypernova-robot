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
    "firmware/hn_control/test/sim_safety.h",
    "firmware/hn_control/test/CMakeLists.txt", "ros_pkgs/hn_device_protocol/include/**/*",
    "runtime/hn_runtime/*.py", "ros_pkgs/hn_device/src/authority.cpp", "ros_pkgs/hn_device/include/hn_device/authority.hpp",
    "policies/hn_policy/*.py", "policies/hyper/joint_limits_v0.1.json", "tools/m18_joint_ranges.py",
    "tools/generate_hn_sim_limits.py", "tools/fastdds_sim.sh", "tools/check_hyper_joint_limits.py",
    "ros_pkgs/hn_motion_guard/CMakeLists.txt", "ros_pkgs/hn_device_protocol/CMakeLists.txt",
    "ros_pkgs/hn_gateway/test/m25_audit.py", "ros_pkgs/hn_patrol/test/terrain_trial.py",
    "ros_pkgs/hn_motion_guard/src/*", "ros_pkgs/hn_motion_guard/include/**/*",
    "ros_pkgs/hn_sim_interfaces/CMakeLists.txt", "ros_pkgs/hn_sim_interfaces/msg/*", "ros_pkgs/hn_device_protocol/src/*",
    "ros_pkgs/hn_patrol/hn_patrol/*.py", "ros_pkgs/hn_gateway/hn_gateway/*.py",
    "ros_pkgs/hn_gateway/hn_gateway/static/*", "ros_pkgs/hn_gateway/test/sim_console.py",
    "ros_pkgs/hn_gateway/test/m34_*.py", "ros_pkgs/hn_gateway/test/m32_audit.py", "ros_pkgs/hn_gateway/test/m32_http_trial.py",
    "ros_pkgs/hn_gateway/test/m24_http_trial.py", "ros_pkgs/hn_gateway/test/sim_http_trial.py",
    "ros_pkgs/hn_patrol/test/m32*.py", "ros_pkgs/hn_patrol/test/sensor_replay.py",
    "ros_pkgs/hn_patrol/test/m33_corridor.py", "ros_pkgs/hn_patrol/test/sim_recorder.py",
    "ros_pkgs/hn_patrol/test/receive_cadence.py",
    "ros_pkgs/hn_patrol/test/state_service.py", "ros_pkgs/hn_patrol/test/planar_world.py", "ros_pkgs/hn_patrol/test/integrated_plant.py",
    "ros_pkgs/hn_patrol/test/sensor_plant.py", "ros_pkgs/hn_patrol/test/nav2_sim.py",
    "ros_pkgs/hn_patrol/test/gait_assets.py", "ros_pkgs/hn_motion_guard/test/sim_support.py",
    "ros_pkgs/hn_patrol/test/campus_runtime.py", "ros_pkgs/hn_patrol/test/verify_sim.sh",
    "ros_pkgs/hn_patrol/test/sim_paths.sh",
)
M35_SOURCES = (
    "firmware/hn_control/test/m35*.py", "firmware/hn_control/test/test_policy_*.py",
    "ros_pkgs/hn_patrol/test/m35*.py", "ros_pkgs/hn_gateway/test/m35*.py",
)
M36_SOURCES = tuple(
    f"{directory}/{pattern}"
    for directory in ("ros_pkgs/hn_patrol/test", "ros_pkgs/hn_gateway/test")
    for pattern in ("m33*.py", "m36*.py", "m42*.py")
) + (
    "ros_pkgs/hn_patrol/test/test_scan_approval.py", "ros_pkgs/hn_patrol/test/test_position_recovery.py",
    "ros_pkgs/hn_gateway/test/test_motion_authority.py", "ros_pkgs/hn_gateway/test/test_patrol_reports.py",
    "ros_pkgs/hn_gateway/test/test_operator_handoff.py", "ros_pkgs/hn_gateway/test/console_fixture.mjs",
    "ros_pkgs/hn_gateway/test/test_console_controls.mjs", "ros_pkgs/hn_gateway/test/test_console_map.mjs",
    "ros_pkgs/hn_gateway/test/test_console_history.mjs", "ros_pkgs/hn_gateway/test/test_console_recovery.mjs",
    "ros_pkgs/hn_gateway/test/test_report_client.mjs",
)
ACTOR_INPUTS = ("policies/route_walk/*.py", "policies/urdf_v1/policy_io.yaml",
                "policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt")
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


def inputs(root, *, m33=False, m35=False, m36=False, profile=None):
    if sum((m33, m35, m36)) > 1:
        raise ValueError("M32_MIXED_PROFILES")
    extracted = files(root, EXTRACT)
    if digest(extracted) != REFERENCE:
        raise ValueError("M32_INTERFACE_MISMATCH")
    if profile is not None and not m36:
        raise ValueError("M32_MIXED_PROFILES")
    patterns = SOURCES
    policy = "SteeringTrot"
    if m33:
        policy = "OmniTrot"
        patterns += ("ros_pkgs/hn_patrol/test/m33*.py", "ros_pkgs/hn_gateway/test/m33*.py",
                     "ros_pkgs/hn_patrol/hn_patrol/corridor.py", "firmware/hn_control/test/m33_gait.py",
                     "ros_pkgs/hn_gateway/hn_gateway/video_gateway.py")
    elif m35 or m36:
        policy = "SteeringTrot+OmniTrot"
        patterns += M35_SOURCES + ("firmware/hn_control/test/m33_gait.py", "firmware/hn_control/test/m35_trial.py",
                                  "ros_pkgs/hn_patrol/test/test_control.py", "policies/hn_policy/test/test_*.py")
        if m36:
            from m36_profile import Profile
            profile = profile or Profile()
            policy = profile.policy
            patterns += M36_SOURCES + ("ros_pkgs/hn_gateway/test/m40_stability.py",
                                      "ros_pkgs/hn_patrol/test/m33_camera.py",
                                      "ros_pkgs/hn_patrol/test/m33_plant.py",
                                      "ros_pkgs/hn_gateway/test/m33_http_trial.py",
                                      "ros_pkgs/hn_gateway/test/m35_replay.py")
        extracted.update(files(root, ACTOR_INPUTS))
    sources = files(ROOT, patterns)
    if any(pattern not in sources for pattern in patterns if "*" not in pattern):
        raise ValueError("M32_SOURCE_MISSING")
    manifest = dict(reference="44c6847207db06d232d8eee19bccab473123f815", extracted=extracted,
                    sources=sources, board="R7", policy=policy, dds=DDS)
    if m36:
        manifest.update(profile="M36", board=profile.board)
    return manifest


def bundle(root, build, *, m33=False, m35=False, m36=False):
    profile = None
    if m36:
        from m36_profile import Profile
        profile = Profile.read(root)
    manifest = inputs(root, m33=m33, m35=m35, m36=m36, profile=profile)
    if json.loads((root/"m32-inputs.json").read_text()) != manifest:
        raise ValueError("M32_BUILD_INPUT_CHANGED")
    motor = files(build, GO)
    if digest(motor) != MOTOR:
        raise ValueError("M32_GO_MISMATCH")
    if m35 or m36:
        # The pre-build manifest pins the exporter and checkpoint. The exact
        # exported actor becomes available after the isolated workspace build.
        manifest["actor_sha256"] = sha(root/"actor.npz")
    return dict(manifest, motor=motor, generated_limits=sha(build/"hn_sim_limits.h"),
                bridges={mode: sha(build/mode/(profile.bridge if m36 else "loop_bridge")) for mode in ("native", "sanitized")})


def admit(root, nav, binary, folder, *, m33=False, m35=False, m36=False):
    expected = "loop_bridge"
    if m36:
        from m36_profile import Profile
        expected = Profile.read(root).bridge
    if (nav.resolve() != (root/NAV).resolve() or binary.name != expected or binary.parent.name != "native"
            or any(os.getenv(key) != value for key, value in DDS.items())):
        raise ValueError("M32_SIM_CONFIGURATION")
    record = bundle(root, binary.parent.parent, m33=m33, m35=m35, m36=m36)
    if record != json.loads((root/"m32-build.json").read_text()):
        raise ValueError("M32_BUILD_MISMATCH")
    with (folder/"bundle.json").open("x") as f:
        json.dump(record, f, sort_keys=True, indent=2)
        f.write("\n")


def replay_bundle(root, binary, folder, *, m33=False, m35=False, m36=False):
    record = json.loads((folder/"bundle.json").read_text())
    expected = "loop_bridge"
    if m36:
        from m36_profile import Profile
        expected = Profile.read(root).bridge
    if (binary.name != expected or binary.parent.name != "sanitized"
            or record != bundle(root, binary.parent.parent, m33=m33, m35=m35, m36=m36)
            or sha(binary) != record["bridges"]["sanitized"]):
        raise ValueError("M32_REPLAY_MISMATCH")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("--build", type=Path)
    profiles = cli.add_mutually_exclusive_group()
    profiles.add_argument("--m33", action="store_true")
    profiles.add_argument("--m35", action="store_true")
    profiles.add_argument("--m36", action="store_true")
    cli.add_argument("--board", default="R7")
    cli.add_argument("--policy", default="CampusTrot")
    args = cli.parse_args()
    if not args.m36 and (args.board, args.policy) != ("R7", "CampusTrot"):
        cli.error("board and policy require the 12-axis patrol")
    target = args.root/("m32-build.json" if args.build else "m32-inputs.json")
    profile = dict(m33=args.m33, m35=args.m35, m36=args.m36)
    if args.m36:
        from m36_profile import Profile
        chosen = Profile(args.board, args.policy)
        if not args.build:
            profile["profile"] = chosen
        elif Profile.read(args.root) != chosen:
            cli.error("changed board or policy since build start")
    result = bundle(args.root, args.build, **profile) if args.build else inputs(args.root, **profile)
    with target.open("x") as f:
        json.dump(result, f, sort_keys=True, indent=2)
        f.write("\n")

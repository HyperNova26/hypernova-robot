#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run the single-robot handover checks. No hardware mode, live server or deployment."""
import argparse
from importlib.util import find_spec
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from hn_sim.acceptance.safety import require, summarize
from hn_sim.replay import manifest

ROOT = Path(__file__).resolve().parents[1]
FW = Path("firmware/hn_control/test")
PATROL = Path("ros_pkgs/hn_patrol/test")
GATEWAY = Path("ros_pkgs/hn_gateway/test")
CHECKS = Path("tools/test")
sys.path.insert(0, str(ROOT / PATROL.parent / "sim"))
from gait_assets import SCENE_FILES, SOURCE, TERRAIN

QUICK = (
    "runtime/test",
    CHECKS / "test_patrol_acceptance.py",
    CHECKS / "test_offline.py",
    CHECKS / "test_acceptance_evidence.py",
    CHECKS / "test_device_evidence.py",
    CHECKS / "test_replay.py",
    CHECKS / "test_attended.py",
    CHECKS / "test_campus_position.py",
    CHECKS / "test_control_timing.py",
    CHECKS / "test_final_veto.py",
    CHECKS / "test_restart_evidence.py",
    CHECKS / "test_route12.py",
    CHECKS / "test_soak.py",
    CHECKS / "test_handoff.py",
    CHECKS / "test_power_interlock.py",
    CHECKS / "test_axes.py",
    CHECKS / "test_verify_sim.py",
    FW / "test_host_feedback.py",
    FW / "test_sim_workspace.py",
    FW.parent / "boards/pcba_r7/pins",
    PATROL / "test_blackbox.py",
    PATROL / "test_control.py",
    PATROL / "test_control_delivery.py",
    PATROL / "test_engine.py",
    PATROL / "test_library_return.py",
    PATROL / "test_mission_returns.py",
    PATROL / "test_position_recovery.py",
    PATROL / "test_scan_approval.py",
    GATEWAY / "test_dispatch.py",
    GATEWAY / "test_operator_handoff.py",
    GATEWAY / "test_patrol_sample.py",
    GATEWAY / "test_scan_closures.py",
    GATEWAY / "test_sensor_gateway.py",
    GATEWAY / "test_stop_diagnostics.py",
)
ASSETS = ("nav2_v3/map.yaml", "nav2_v3/map.png", "nav2_v3/keepout_mask.yaml", "nav2_v3/keepout_mask.png",
          "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml", "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.pgm",
          *(TERRAIN / f for f in SCENE_FILES))


def preflight(full, env, l3=False):
    commands = ["cc", "g++", "node", "bash"]
    modules = ["pytest", "numpy", "scipy", "PIL", "yaml"]
    missing = []
    if full:
        commands += ["git", "openssl", "ffmpeg", "ffprobe", "cmake", "colcon", "arm-none-eabi-gcc", "arm-none-eabi-ld",
                     "arm-none-eabi-objcopy", "arm-none-eabi-nm", "arm-none-eabi-readelf"]
        modules += ["mujoco", "unicorn"]
        if not 1 <= int(env["ROS_DOMAIN_ID"]) <= 92:
            missing.append("ROS_DOMAIN_ID must be 1..92")
        data = Path(env["HN_DATA_DIR"])
        ros = Path("/opt/ros/jazzy")
        nav = Path(env.get("HN_NAV2_PREFIX") or ros)
        paths = [data / item for item in ASSETS] + [ros / "setup.bash", ros / "lib/librmw_fastrtps_cpp.so",
                                                    nav / "lib/nav2_controller/controller_server"]
        missing += [str(p) for p in paths if not p.is_file()]
        if shutil.which("git") and not reference_available():
            missing.append(f"Git reference {SOURCE} and its assets (fetch main with history)")
        if l3:
            sys.path.insert(0, str(ROOT / FW.parent))
            from boards.l3.pins.generate import COMMIT, SOURCE as netlist
            commands += ["qemu-aarch64", env.get("HN_AARCH64_CC") or "aarch64-linux-gnu-gcc"]
            if shutil.which("git") and subprocess.run(
                    ["git", "cat-file", "-e", f"{COMMIT}:{netlist}"], cwd=ROOT, stderr=subprocess.DEVNULL).returncode:
                missing.append("Carrier Lite L3 netlist (fetch feat/poc-pcb-v1 with history)")
        actor = env.get("HN_ACTOR_PYTHON") or "python3"
        cloud = env.get("HN_CLOUD_PYTHON") or actor
        if not shutil.which(cloud) or subprocess.run(
                [cloud, "-B", "-c", "import aiohttp, numpy, scipy, PIL, yaml"], env=env,
                stderr=subprocess.DEVNULL).returncode:
            missing.append(f"Loopback WSS test environment ({cloud})")
        if not shutil.which(actor) or subprocess.run(
                [actor, "-B", "-c", "import torch, numpy, yaml"], env=env, stderr=subprocess.DEVNULL).returncode:
            missing.append(f"PyTorch export environment ({actor})")
    missing += [cmd for cmd in commands if not shutil.which(cmd)]
    missing += [f"Python module {name}" for name in modules if find_spec(name) is None]
    if missing:
        raise ValueError("Missing or invalid prerequisites:\n  " + "\n  ".join(missing))


def reference_available():
    paths = ("ros_pkgs/hn_interfaces", "ros_pkgs/hn_robot_state", "firmware/nucleo-g474-motor-test",
             "description/hn_v1_hyper", "policies/route_walk", "policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt",
             "ros_pkgs/hn_nav2_sim/config/nav2_params.yaml", "sim_scenes/pair360_map_v3/checksums.json",
             "tools/map/synthetic_hfield_scene.py")
    return all(subprocess.run(["git", "cat-file", "-e", f"{SOURCE}:{path}"], cwd=ROOT,
                              stderr=subprocess.DEVNULL).returncode == 0 for path in paths)


def single_build(parent, prefix):
    matches = list(parent.glob(f"hn-{prefix}.????????"))
    if len(matches) != 1 or not matches[0].is_dir() or matches[0].is_symlink():
        raise ValueError(f"Expected one new {prefix} build under {parent}")
    return matches[0]


def run(out, env, full, l3=False):
    result = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                  suite="full" if full else "quick", checks_passed=False, stages=[])

    def record():
        tmp = out / "summary.tmp"
        tmp.write_text(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False) + "\n")
        tmp.replace(out / "summary.json")

    def step(name, *command, extra=None):
        log = out / f"{name}.log"
        result["current"] = name
        record()
        print(f"Running {name}  {log}", flush=True)
        with log.open("x") as stream:
            process = subprocess.run(command, cwd=ROOT, env={**env, **(extra or {})},
                                     stdout=stream, stderr=subprocess.STDOUT)
        if process.returncode:
            print("\n".join(log.read_text(errors="replace").splitlines()[-20:]), file=sys.stderr)
            raise ValueError(f"{name} exited {process.returncode}, see {log}")
        result["stages"].append(name)

    record()
    files = {}

    def pin(*patterns):
        files.update(manifest.index(out, patterns))

    if full:
        inputs = manifest.sources(ROOT)
        (out/"sources.json").write_text(json.dumps(inputs, indent=2, sort_keys=True)+"\n")
        pin("sources.json")
    env["TMPDIR"] = str(out)
    paths = [ROOT / p for p in ("runtime", "policies", PATROL.parent, GATEWAY.parent, "tools",
                                PATROL.parent / "sim", GATEWAY.parent / "sim", FW.parent / "sim",
                                "ros_pkgs/hn_motion_guard/sim")]
    extra = {"PYTHONPATH": os.pathsep.join([str(p) for p in paths] + [env.get("PYTHONPATH", "")])}
    step("quick", sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider", "-q",
         "--deselect=ros_pkgs/hn_patrol/test/test_engine.py::test_v3_sequential_with_charging",
         *QUICK, extra=extra)
    step("web", "node", "--test", *sorted((ROOT / GATEWAY).glob("web/test_*.mjs")))
    if full:
        pin("quick.log", "web.log")
        step("operators", sys.executable, "-B", "tools/hn_sim/operators/verify.py", "--output", out/"ops.json")
        pin("ops.json", "operators.log")
        step("localization", sys.executable, "-B", "tools/hn_sim/localization/verify.py",
             "--data", env["HN_DATA_DIR"], "--output", out/"localization.json")
        pin("localization.json", "localization.log")
        cloud = env.get("HN_CLOUD_PYTHON") or env.get("HN_ACTOR_PYTHON") or "python3"
        step("wss", cloud, "-B", "-m", "unittest", "discover", "-s", "runtime/cloud/test", "-v")
        pin("wss.log")
        for name in ("crash", "charge"):
            step(name, sys.executable, "-B", f"tools/hn_sim/scenarios/{name}.py", "--out", out/f"{name}.json")
            pin(f"{name}.log", f"{name}.json")
        step("campus", sys.executable, "-B", "tools/hn_sim/scenarios/campus.py",
             "--data", env["HN_DATA_DIR"], "--out", out/"campus.json")
        pin("campus.log", "campus.json")
        step("firmware", "bash", FW / "verify_runtime.sh", "--contracts", "--arm")
        firmware = single_build(out, "m38")
        fw = firmware.name
        pin("firmware.log", f"{fw}/builds.sha256", f"{fw}/*.json", f"{fw}/stops/**/*",
            f"{fw}/hn-m22.????????/m28_arm/*")
        result["safety"] = summarize(firmware)
        build = single_build(firmware, "m22")
        libs = single_build(build, "link") / "install/hn_interfaces/lib"
        bridge_env = dict(LD_LIBRARY_PATH=f"{libs}:/opt/ros/jazzy/lib",
                          ASAN_OPTIONS="detect_leaks=0:halt_on_error=1", UBSAN_OPTIONS="halt_on_error=1")
        for mode in ("native", "sanitized"):
            name = "device" if mode == "native" else "device-sanitized"
            step(name, sys.executable, "-B", "tools/hn_sim/scenarios/device.py", "--bridge",
                 build/mode/"loop_bridge", "--output", out/f"{name}.json", extra=bridge_env)
            pin(f"{name}.log", f"{name}.json")
        require((out/"device.json").read_bytes() == (out/"device-sanitized.json").read_bytes(),
                "device restart sanitizer mismatch")
        step("patrol", sys.executable, "-B", "tools/hn_sim/scenarios/soak_monitor.py",
             "--out", out/"monitor.json", "--", "bash", PATROL / "verify_sim.sh", "--m48")
        pin("monitor.json")
        patrol = single_build(out, "m36")
        pin("patrol.log", f"{patrol.name}/m*.json", f"{patrol.name}/actor.npz")
        for case in ("recover", "mismatch", "patrol", "link-auto", "link-position", "link-manual"):
            pin(f"{patrol.name}/{case}/**/*")
        for target in (fw, patrol.name):
            build = f"{target}/hn-m22.????????"
            pin(f"{build}/*.o", f"{build}/hn_sim_limits.h")
            for mode in ("native", "sanitized"):
                for program in manifest.BRIDGE_PROGRAMS:
                    pin(f"{build}/{mode}/{program}")
                pin(f"{build}/{mode}/vectors.bin", f"{build}/{mode}/*.jsonl")
        bus = patrol / "recover/bus.jsonl.gz"
        step("observer", "bash", "tools/hn_sim/observer/verify_sim.sh", out / "observer", bus)
        pin("observer.log", "observer/*.json", "observer/reports/*", "observer/arm/**/*",
            "observer/bundles/**/*", "observer/replay/bench.json", "observer/replay/captures*",
            "observer/replay/captures/*", "observer/replay/arm/passive.o")
        if l3:
            step("l3", "bash", "tools/hn_sim/l3/verify_sim.sh", out/"l3", bus)
            if (out/"l3/rx/report.json").is_file():
                pin("l3/rx/*")
            pin("l3.log", "l3/L3/*", "l3/arm/*", "l3/jetson/*.json", "l3/pins/*", "l3/*",
                "l3/drive/report.json", "l3/drive/l3-drive-sim.elf", "l3/drive/jetson-sim", "l3/drive/jetson-sanitized")
        result["current"] = "evidence"
        record()
        print("Replaying the raw patrol, localization and restart records", flush=True)
        manifest.check(out, files)
        from sim_evidence import evaluate
        verdict = evaluate(firmware, patrol, out / "observer", data=Path(env["HN_DATA_DIR"]), l3=l3)
        require(result["safety"] == verdict["safety"], "safety result changed")
        require(inputs == manifest.sources(ROOT), "SIM source files changed during the run")
        manifest.check(out, files)
        (out/"evidence.json").write_text(json.dumps(files, sort_keys=True, indent=2)+"\n")
        result.update(verdict, evidence_sha256=manifest.sha(out/"evidence.json"),
                      sources_sha256=files["sources.json"], base=inputs["head"])
        result["stages"].append("evidence")
    result.pop("current")
    result["checks_passed"] = True
    record()
    print(f"PASS {result['suite']} SIM checks. Hardware approval remains false. {out / 'summary.json'}")
    if full:
        print("Acceptance", result["acceptance"], result["feature_counts"])
        print("Summary SHA-256", manifest.sha(out/"summary.json"))


def main():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--full", action="store_true", help="also run ARM, Nav2/MuJoCo and Fast DDS on localhost")
    p.add_argument("--l3", action="store_true", help="include L3 Cortex-M4 and Linux ARM64 replay with --full")
    p.add_argument("--check", action="store_true", help="check prerequisites only")
    p.add_argument("--out", type=Path, help="new results directory (default: unique temporary directory)")
    args = p.parse_args()
    if args.l3 and not args.full:
        p.error("--l3 requires --full")
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               MUJOCO_GL="disable", ROS_DOMAIN_ID=os.getenv("ROS_DOMAIN_ID") or "61")
    env["HN_DATA_DIR"] = str(Path(env.get("HN_DATA_DIR") or "~/hypernova-data").expanduser().resolve())
    for key in ("HN_NAV2_PREFIX", "HN_ACTOR_PYTHON", "HN_CLOUD_PYTHON"):
        if env.get(key) and (key == "HN_NAV2_PREFIX" or "/" in env[key]):
            env[key] = str(Path(env[key]).expanduser().absolute())
    try:
        preflight(args.full, env, args.l3)
        if args.check:
            print("SIM prerequisites found. Build and runtime checks have not run.")
            return
        if args.out:
            out = args.out.absolute()
            out.mkdir(parents=True)
        else:
            out = Path(tempfile.mkdtemp(prefix="hn-sim-")).resolve()
        run(out.resolve(), env, args.full, args.l3)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        p.exit(1, f"SIM check failed. {exc}\n")


if __name__ == "__main__":
    main()

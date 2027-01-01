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

from m41_sim.safety import summarize

ROOT = Path(__file__).resolve().parents[1]
FW = Path("firmware/hn_control/test")
PATROL = Path("ros_pkgs/hn_patrol/test")
GATEWAY = Path("ros_pkgs/hn_gateway/test")
sys.path.insert(0, str(ROOT / PATROL))
from gait_assets import SCENE_FILES, SOURCE, TERRAIN

QUICK = (FW.parent / "m43_pins", FW / "test_sim_workspace.py", FW / "test_m39_feedback.py",
         "runtime/test", "tools/m41_sim", "tools/m46_sim/test_offline.py", "tools/test_verify_sim.py",
         PATROL / "test_settle_cli.py",
         PATROL / "test_engine.py", PATROL / "test_m42_absolute_fix.py", PATROL / "test_m42_recovery.py",
         GATEWAY / "test_m41_dispatch.py", GATEWAY / "test_m42_gateway.py")
ASSETS = ("nav2_v3/map.yaml", "nav2_v3/map.png", "nav2_v3/keepout_mask.yaml", "nav2_v3/keepout_mask.png",
          "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml", "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.pgm",
          *(TERRAIN / f for f in SCENE_FILES))


def preflight(full, env):
    commands = ["cc", "node", "bash"]
    modules = ["pytest", "numpy", "scipy", "PIL", "yaml"]
    missing = []
    if full:
        commands += ["git", "cmake", "colcon", "g++", "arm-none-eabi-gcc", "arm-none-eabi-ld",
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
        actor = env.get("HN_ACTOR_PYTHON") or "python3"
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


def run(out, env, full):
    result = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                  suite="full" if full else "quick", checks_passed=False, stages=[])

    def record():
        tmp = out / "summary.tmp"
        tmp.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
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
    env["TMPDIR"] = str(out)
    paths = [ROOT / p for p in ("runtime", "policies", PATROL.parent, GATEWAY.parent, "tools")]
    extra = {"PYTHONPATH": os.pathsep.join([str(p) for p in paths] + [env.get("PYTHONPATH", "")])}
    step("quick", sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider", "-q",
         "--deselect=ros_pkgs/hn_patrol/test/test_engine.py::test_v3_sequential_with_charging",
         *QUICK, extra=extra)
    step("web", "node", "--test", *sorted((ROOT / GATEWAY).glob("test_*.mjs")))
    if full:
        step("firmware", "bash", FW / "verify_runtime.sh", "--contracts", "--arm")
        firmware = single_build(out, "m38")
        result["safety"] = summarize(firmware)
        step("patrol", "bash", PATROL / "verify_sim.sh", "--m42")
        patrol = single_build(out, "m36")
        bus = patrol / "recover/bus.jsonl.gz"
        step("observer", "bash", "tools/m43_sim/verify_sim.sh", out / "observer", bus)
        result["current"] = "evidence"
        record()
        from sim_evidence import evaluate
        result.update(evaluate(firmware, patrol, out / "observer"))
    result.pop("current")
    result["checks_passed"] = True
    record()
    print(f"PASS {result['suite']} SIM checks. Hardware approval remains false. {out / 'summary.json'}")


def main():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--full", action="store_true", help="also run ARM, Nav2/MuJoCo and Fast DDS on localhost")
    p.add_argument("--check", action="store_true", help="check prerequisites only")
    p.add_argument("--out", type=Path, help="new results directory (default: unique temporary directory)")
    args = p.parse_args()
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               MUJOCO_GL="disable", ROS_DOMAIN_ID=os.getenv("ROS_DOMAIN_ID") or "61")
    env["HN_DATA_DIR"] = str(Path(env.get("HN_DATA_DIR") or "~/hypernova-data").expanduser().resolve())
    for key in ("HN_NAV2_PREFIX", "HN_ACTOR_PYTHON"):
        if env.get(key) and (key == "HN_NAV2_PREFIX" or "/" in env[key]):
            env[key] = str(Path(env[key]).expanduser().absolute())
    try:
        preflight(args.full, env)
        if args.check:
            print("SIM prerequisites found. Build and runtime checks have not run.")
            return
        if args.out:
            out = args.out.absolute()
            out.mkdir(parents=True)
        else:
            out = Path(tempfile.mkdtemp(prefix="hn-sim-")).resolve()
        run(out, env, args.full)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        p.exit(1, f"SIM check failed. {exc}\n")


if __name__ == "__main__":
    main()

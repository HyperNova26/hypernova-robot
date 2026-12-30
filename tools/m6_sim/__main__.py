# SPDX-License-Identifier: Apache-2.0
"""Run M6 simulations. A matched negative test never counts as a successful stop."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from . import axes, handoff, physics, power


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PIN = "44c6847207db06d232d8eee19bccab473123f815"
POWER_CASES = 15


def provenance():
    source = sorted(p for p in HERE.iterdir() if p.suffix in (".py", ".cpp", ".sh"))
    source += [ROOT / "policies/hyper/joint_limits_v0.1.json"]
    return {
        "base_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "interface_reference": PIN,
        "command_header": "rosidl" if os.getenv("HN_M6_INTERFACES_PREFIX") else "value_only_fixture",
        "source_sha256": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in source},
    }


def power_qualified(results):
    positive = results.get("independent", {})
    return bool(len(results) == POWER_CASES and positive.get("independent") is True
                and positive.get("verdict") == "SIM_CUTOFF_CONFIRMED"
                and all(case.get("passed") is True for case in results.values()))


def summarize(groups, *, ros=False, physics_requested=False):
    expected = dict(power=POWER_CASES, axes=70, handoff=len(handoff.CASES), stop=7 if physics_requested else 5,
                    ros=(4 if physics_requested else 2) if ros else 0)
    counts, unexpected = {}, []
    for scope, size in expected.items():
        scenarios = groups.get(scope, {})
        if len(scenarios) != size:
            unexpected.append(f"{scope}/CASE_COUNT")
        failed = [name for name, case in scenarios.items() if case.get("passed") is not True]
        unexpected.extend(f"{scope}/{name}" for name in failed)
        counts[scope] = {"expected": size, "executed": len(scenarios), "matched": len(scenarios) - len(failed)}
    checks = {}
    for name in ("stop_forward", "stop_turn"):
        motion = groups.get("stop", {}).get(name)
        if motion is not None:
            checks[name] = {
                "stop_confirmed": motion["stop_confirmed"],
                "state": motion["state"],
                "fell": motion["fell"],
                "outside_steps": motion["m3_target_check"]["raw_outside_steps"],
                "policy_steps": motion["policy_steps"],
                "observed_path_m": motion.get("observed_path_m"),
                "distance_until_confirmation_m": motion.get("distance_until_confirmation_m"),
            }
    problems = []
    if len(checks) != 2:
        problems.append("POLICY_NOT_FULLY_TESTED")
        if physics_requested:
            unexpected.append("stop/MISSING_POLICY_RUN")
    if any(c["outside_steps"] for c in checks.values()):
        problems.append("JOINT_LIMIT_VIOLATION")
    if any(not c["stop_confirmed"] for c in checks.values()):
        problems.append("STABLE_STOP_UNCONFIRMED")
    if any(c["fell"] for c in checks.values()):
        problems.append("FALL")
    if not power_qualified(groups["power"]):
        problems.append("UNQUALIFIED_POWER_FIXTURE")
    if not groups.get("axes"):
        problems.append("AXIS_TRIALS_NOT_RUN")
    if not groups.get("ros"):
        problems.append("ROS_GRAPH_NOT_RUN")
    if unexpected:
        problems.append("REGRESSION")
    return {
        "mode": "SIMULATION_ONLY",
        "counts": counts,
        "unexpected": unexpected,
        "policy_4999": checks,
        "blockers": problems + ["NO_PHYSICAL_EVIDENCE"],
        "real_test": "NOT_RUN",
        "hardware_authorized": False,
    }


def run(ros=False, physics_root=None):
    groups = {"power": power.run_scenarios()}
    if power_qualified(groups["power"]):
        groups["axes"] = axes.run_scenarios()
    groups["handoff"] = handoff.run_scenarios()
    with TemporaryDirectory(prefix="hn-m6-traces-") as directory:
        traces = Path(directory) if ros and physics_root else None
        groups["stop"] = (physics.run_scenarios(physics_root, traces) if physics_root
                          else physics.observation_scenarios())
        if ros:
            from . import ros_graph
            groups["ros"] = ros_graph.run_scenarios(traces, groups["stop"])
    summary = summarize(groups, ros=ros, physics_requested=physics_root is not None)
    return dict(schema=1, produced_utc=datetime.now(timezone.utc).isoformat(), provenance=provenance(),
                summary=summary, scenarios=groups)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros", action="store_true", help="include localhost virtual MCU and boot replay")
    parser.add_argument("--physics-root", type=Path, help="pinned M3/M5 flat scene and exported actor directory")
    parser.add_argument("--output", type=Path, required=True, help="new JSON file")
    args = parser.parse_args()
    if not __debug__ or args.output.exists():
        parser.error("enable Python assertions and supply a new report path")
    report = run(args.ros, args.physics_root)
    payload = json.dumps(report, indent=2, allow_nan=False, ensure_ascii=False)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(payload + "\n")
    summary = report["summary"]
    for group, count in summary["counts"].items():
        print(f"{group}: {count['matched']}/{count['executed']} matched" if count["executed"]
              else f"{group}: NOT RUN")
    for name, check in summary["policy_4999"].items():
        print(f"{name}: {check['state']}, {check['outside_steps']}/{check['policy_steps']} outside v0.1")
    print("REAL BLOCKED:", ", ".join(summary["blockers"]))
    print("Report:", args.output)
    if summary["unexpected"] or not power_qualified(report["scenarios"]["power"]):
        raise SystemExit("Unmatched or blocked regression checks: " + str(summary["unexpected"]))


if __name__ == "__main__":
    main()

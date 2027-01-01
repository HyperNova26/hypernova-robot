#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Cross-check deployed artifacts, Cortex-M4 captures, ROS diagnostics and optional bus replay."""
import csv
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "runtime/jetson"))
from observe import LEGS, MODE, check, digest, require


def read(path):
    return json.loads(path.read_bytes())


def audit(work, bus=None):
    index = read(work / "bundles/index.json")
    arm = read(work / "arm/report.json")
    checks = read(work / "preflight.json")
    require(len(set(checks)) == len(checks) >= 25, "missing deployment checks")
    cases = []
    for board in ("PCBA", "R7"):
        m = check(work / "bundles" / board, board, index[board])
        cpu = arm["boards"][board.lower()]
        observed = digest(work / "arm" / board.lower() / "observations.bin")
        require(cpu["observations_sha256"] == m["observations_sha256"] == observed
                and cpu["sha256"] == m["files"]["stm32/passive.o"] and cpu["native_match"]
                and cpu["tx_symbols"] == [], "ARM capture or object mismatch")
        for leg, port in zip(LEGS, m["ports"], strict=True):
            path = work / "reports" / f"{board}_{leg}.json"
            report = read(path)
            require(report["manifest_sha256"] == index[board] and report["observations_sha256"] == observed
                    and report["board"] == board and report["leg"] == leg and report["source"] == MODE["source"]
                    and report["tx_frames"] == 0 and report["rejected"] == 15 and report["graph_checks"] >= 50,
                    f"incomplete graph {path}")
            with path.with_suffix(".csv").open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            frames = [r for r in rows if r["event"] not in {"START", "TICK"}]
            require(len(frames) == report["received_frames"] == 35 and
                    sum(r["event"] == "REJECT" for r in frames) == report["rejected"], "capture length")
            for row in rows:
                require(row["run_id"] == report["run_id"] and row["board"] == board and row["leg"] == leg
                        and int(row["config"]) == m["config"] and int(row["if12_version"]) == m["if12_version"]
                        and row["motion_allowed"] == row["restart_allowed"] == "false"
                        and row["body_support"] == "UNKNOWN"
                        and all(row[axis + ".bus"] == port for axis in ("hip", "thigh", "calf")), "binding")
            phases = {row["phase"]: row for row in report["events"]}
            end = phases["ARM faults"]
            require(phases["disconnected"]["observation"] == "NEED_GENERATION"
                    and phases["ARM observations"]["observation"] == "OBSERVED"
                    and end["observation"] == "INVALID" and end["stop"] == "UNKNOWN"
                    and end["first_hazard"] == "CALF_FAULT"
                    and end["first_hazard_ms"] == phases["axis fault"]["ms"]
                    and end["hazards"] == "ESTOP|UNEXPECTED_ACTIVITY|BOARD_FAULT|HIP_FAULT|THIGH_FAULT|CALF_FAULT",
                    "diagnostic state or first cause lost")
            cases.append(dict(board=board, leg=leg, port=port, frames=len(frames), rejected=report["rejected"],
                              graph_checks=report["graph_checks"], tx_frames=report["tx_frames"],
                              csv_sha256=digest(path.with_suffix(".csv")), report_sha256=digest(path)))
    replay = read(work / "replay/bench.json")
    require(replay["passed"] and replay["replay_matched"] and not replay["drive_enabled"]
            and replay["tx_frames"] == 0 and replay["output_symbols_absent"]
            and {(r["board"], r["leg"], r["port"]) for r in replay["cases"]} ==
            {(r["board"], r["leg"], r["port"]) for r in cases}, "M34 bindings differ")
    prior = replay["recorded"]
    if bus:
        require(prior and prior["source_sha256"] == digest(bus) and prior["tx_frames"] == 0
                and prior["matched_axes"] == prior["go_replies"] == 12 * prior["reports"] > 0
                and prior["replay_matched"], "incomplete recorded replay")
    else:
        require(prior is None, "unexpected recorded replay")
    return dict(**MODE, passed=True, drive_enabled=False, jetson_verified=False, arch=m["arch"],
                bundles=index, deployment_checks=len(checks), cases=cases, recorded=prior,
                **{key: sum(r[key] for r in cases) for key in ("frames", "rejected", "graph_checks", "tx_frames")})


if __name__ == "__main__":
    root = Path(sys.argv[1])
    result = audit(root, Path(sys.argv[2]) if len(sys.argv) > 2 else None)
    (root / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(f"PASS M43 SIM. {len(result['cases'])} bindings, {result['frames']} frames, "
          f"{result['rejected']} rejected, {result['tx_frames']} commands. No hardware approval.")

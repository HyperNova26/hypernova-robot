# SPDX-License-Identifier: Apache-2.0
"""Join the existing firmware, campus, restart and receiver verdicts from one SIM run."""
import json
from pathlib import Path
import sys

from m41_sim.safety import require

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros_pkgs/hn_patrol/test"))
from gait_assets import SOURCE
from m32_bundle import DDS, sha


def read_sim(path):
    data = json.loads(path.read_bytes())
    require(data["simulation_only"] is True and data["hardware_approved"] is False,
            f"invalid SIM boundary in {path}")
    return data


def verify_runs(case, audit, restart):
    """The database must refer to this same execution, including failed runs."""
    runs = audit["run_ids"] if case == "patrol" else [audit["run_id"]]
    require(audit["case"] == restart["case"] == case and restart["run_ids"] == runs
            and len(set(runs)) == len(runs) == (2 if case == "patrol" else 1), f"{case} execution IDs")
    require(len(restart["restarts"]) == 2 and all(
        r["active_goals"] == 0 and r["drive_enabled"] is False and r["stale_denied"] is True
        for r in restart["restarts"]), f"{case} restart granted motion")
    require(audit["policy_approved"] is False and audit["robots"] == 1 and audit["board"] == "R7"
            and audit["observer"]["state"] == "SUPPORTED", f"{case} patrol boundary")
    wire = audit["wire"]
    require(wire["crc_errors"] == 0 and wire["go_replies"] == 12 * audit["steps"] > 0,
            f"{case} axis evidence")
    if case == "patrol":
        require(audit["outcome"] == "SUCCEEDED" and audit["manual_steps"] > 0 and audit["charged_steps"] > 0,
                "missing handover or charge")
    else:
        require(audit["nonzero_while_held"] == 0, "motion during position hold")
        approvals = [audit[k] for k in ("installed_step", "position_confirmed_step",
                                        "m1_released_step", "resumed_step")]
        if case == "recover":
            install, confirm, release, resume = approvals
            require(audit["outcome"] == "SUCCEEDED" and audit["lost_step"] < audit["stopped_step"]
                    <= install < confirm <= release <= resume, "missing recovery order")
        else:
            require(case == "mismatch" and audit["outcome"] == "HELD"
                    and audit["rejected_scans"] > 0 and approvals == [None] * 4, "accepted bad position")
    return dict(outcome=audit["outcome"], steps=audit["steps"], replies=wire["go_replies"],
                run_ids=runs, restarts=len(restart["restarts"]))


def evaluate(firmware, patrol, observer):
    assets = read_sim(firmware / "stops/summary.json")["assets"]
    cpu_path, = firmware.glob("hn-m22.????????/m28_arm/report.json")
    cpu = read_sim(cpu_path)
    require(cpu["cpu"] == "Cortex-M4" and cpu["native_match"] is True and len(cpu["result_words"]) == 16,
            "ARM result mismatch")
    build = json.loads((patrol / "m32-build.json").read_bytes())
    require(build["dds"] == DDS and build["board"] == "R7" and build["policy"] == "CampusTrot"
            and build["reference"] == assets["source_commit"] == SOURCE
            and build["actor_sha256"] == assets["actor_sha256"], "different builds or inputs")
    guard = read_sim(patrol / "m38-guard.json")
    require(guard["diagnostic_grants"] == guard["nonzero"] == 0 and guard["if07_preserved"] is True
            and guard["decisions"] > 0, "guard probe")
    cases = {}
    for case in ("recover", "mismatch", "patrol"):
        folder = patrol / case
        audit = read_sim(folder / "audit.json")
        restart = read_sim(folder / "restart.json")
        source = json.loads((folder / "source.json").read_bytes())
        require(json.loads((folder / "bundle.json").read_bytes()) == build and source["assets"] == assets
                and source["guard_run_id"] == audit["policy"]["guard_run_id"]
                and restart["database_sha256"] == sha(folder / "patrol.db"), f"{case} mixed evidence")
        cases[case] = verify_runs(case, audit, restart)
    receiver = read_sim(observer / "summary.json")
    prior = receiver["recorded"]
    require(receiver["passed"] is True and receiver["drive_enabled"] is False
            and receiver["transmit_enabled"] is False and receiver["flashable"] is False
            and receiver["tx_frames"] == prior["tx_frames"] == 0 and len(receiver["cases"]) == 8
            and prior["source_sha256"] == sha(patrol / "recover/bus.jsonl.gz")
            and prior["matched_axes"] == cases["recover"]["replies"], "receiver used a different recording")
    return dict(reference=SOURCE, firmware=firmware.name, patrol=patrol.name, cases=cases,
                receiver=dict(bindings=len(receiver["cases"]), tx_frames=receiver["tx_frames"],
                              replayed_axes=prior["matched_axes"]), acceptance="HELD", f16="PARTIAL")

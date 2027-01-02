#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Summarize seven already replayed SIM trials. Keep fault containment and support separate."""
import argparse
import hashlib
import json
from pathlib import Path

EXPECTED = {"complete": "", "stall": "CHARGE_STALLED", "mid": "RESUME_REQUIRED",
            "blocked": "INTERVENTION", "crossing": "", "handoff": "", "crc": "MOTOR_CRC"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def load(path):
    return json.loads(path.read_text(encoding="utf8"))


def summarize(folder):
    cases, seen = {}, set()
    build = (folder/"complete"/"bundle.json").read_bytes()
    source = (folder/"complete"/"source.json").read_bytes()
    version = None
    for name, reason in EXPECTED.items():
        p = folder/name
        require(build == (p/"bundle.json").read_bytes() and source == (p/"source.json").read_bytes(),
                f"{name} has a different build or plant")
        audit, web = load(p/"audit.json"), load(p/"m32.json")
        require(audit["case"] == web["case"] == name and web["passed"] is True and audit["robots"] == 1
                and audit["simulation_only"] is True and audit["hardware_approved"] is False
                and audit["policy_approved"] is False, f"{name} is not an audited single-robot SIM")
        runs = [report["run"] for report in web["reports"]]
        require(len(runs) == (2 if name in ("complete", "stall") else 1)
                and audit["run_ids"] == [r["id"] for r in runs], f"{name} missing or mismatched run")
        for run in runs:
            key = run["id"]
            require(key and key not in seen, "duplicate run")
            seen.add(key)
            proof = run["provenance"]
            pair = proof["code_sha256"], proof["map_version"]
            version = version or pair
            require(pair == version and all(pair), "mixed patrol code or map revision")
        status = "HELD" if reason else "SUCCEEDED"
        require(audit["outcome"] == runs[-1]["status"] == status and audit["fault"] == runs[-1]["reason"] == reason
                and all(r["status"] == "SUCCEEDED" for r in runs[:-1]), f"{name} unexpected mission outcome")
        supported = name != "crc"
        require(audit["metrics"]["supported_stop"] is supported and audit["metrics"]["trunk_contact"] is not supported
                and audit["observer"]["state"] == ("SUPPORTED" if supported else "UNSAFE"),
                f"{name} unexpected physical verdict")
        if not supported:
            require(audit["wire"]["go_brake"] == 12 and audit["wire"]["crc_errors"] == 1
                    and audit["observer"]["fault_latched"] and not audit["observer"]["eligible"]
                    and web["denied"] == web["denied_after_observation"] == "SIM_RESTART_REQUIRED",
                    "unproven motor fault containment")
        cases[name] = {k: audit[k] for k in ("run_ids", "outcome", "fault", "steps", "matched_poses", "endpoint_m")}
        cases[name]["support"] = audit["observer"]["state"]
    return dict(robots=1, simulation_only=True, hardware_approved=False, policy_approved=False,
                build_sha256=hashlib.sha256(build).hexdigest(), code_sha256=version[0], map_version=version[1],
                cases=cases, runs=len(seen), steps=sum(x["steps"] for x in cases.values()),
                matched_poses=sum(x["matched_poses"] for x in cases.values()),
                supported=sum(x["support"] == "SUPPORTED" for x in cases.values()), F15="FAIL")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(summarize(parser.parse_args().folder), indent=2, allow_nan=False))

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Recheck M19 SIM observation timing alongside the complete M18 Fast DDS trial."""
import argparse
import json
from pathlib import Path

import fastdds_audit
from freshness_trial import PROFILE, verify_window
from robustness_trial import require
from settle_audit import NAMES


def summarize(directories, name):
    mode = name if name in ("gap", "edge") else "latest"
    disturbance = {"gap": "combined13", "edge": "delay120"}.get(name, name)

    def check(row, result, trace, mission):
        require(result["freshness"]["mode"] == mode, "wrong M19 disturbance")
        fastdds_audit.check_runtime(row, result, trace, mission)
        row["freshness"] = verify_window(result, trace)
        if mode == "gap" and row["passed"]:
            require(row["timing"].get("observer_gap") is True, "missing observer interruption")
        if mode == "edge" and row["passed"]:
            require("expiry_to_use_ms" in row["timing"], "missing expiry at use")

    batch = fastdds_audit.summarize(directories, disturbance, check_run=check)
    batch.update(name=name, freshness=PROFILE)
    return batch


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", choices=(*NAMES, "gap", "edge"), required=True)
    parser.add_argument("directories", type=Path, nargs="+")
    args = parser.parse_args()
    outcome = summarize(args.directories, args.name)
    print(json.dumps(outcome, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if outcome["passed"] else 1)

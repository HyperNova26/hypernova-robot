#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M16 SIM batch verdict, including incomplete returns and expected expiry holds."""
import argparse
import json
from pathlib import Path

import settle_audit
from robustness_trial import require
from turn_geometry import describe
from turn_trial import PROFILE


def check_turn(row, result, trace, mission):
    # M15 also checks M14 authority and M13 DDS delivery. verify_trial
    # independently checks each M16 reduction against the received velocity.
    require("turn" in row["check"], "missing M16 turn evidence")
    turn = describe(result, trace, mission)
    row["initial_turn"] = turn
    if (held := result.get("held_step")) is not None:
        # Values sampled after the patrol decision, before servicing callbacks.
        # These are observations and do not override the stored failure reason.
        age = trace["done_ns"][held]/1e6 - trace["source_ms"][held]
        row["hold_observation"] = dict(step=held,
            ages_ms=dict(zip(("robot", "diagnostics", "motion"), age.tolist())),
            zero_through_end=not trace["policy_input"][held:].any(),
            turn_started=turn is not None)
    check = row["check"]["turn"]
    if row["name"] == "delay120" or row.get("timing", {}).get("observer_gap"):
        require(turn is None and not check["pivot_ticks"], "unexpected turn before expiry hold")
    elif row["passed"]:
        if not (turn and turn["forward_handoff"] and check["reduced_ticks"]):
            row.update(status="failed", passed=False, error="initial turn and forward handoff not exercised")
        elif not (abs(turn["yaw_change_rad"]) > .05 and turn["yaw_change_rad"]*turn["requested_rad_s"] > 0):
            # Use the mission's existing yaw-progress threshold before crediting a pivot.
            row.update(status="failed", passed=False, error="insufficient measured turn in requested direction")


def summarize(directories, name):
    def original(row, result, trace, mission):
        require("refine" not in result and not any(k.startswith("service_") for k in trace),
                "M17 recordings require refine_audit.py")
        check_turn(row, result, trace, mission)

    batch = settle_audit.summarize(directories, name, 5, check_turn=original)
    batch["turn"] = PROFILE
    return batch


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", choices=settle_audit.NAMES, required=True)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    outcome = summarize(args.directories, args.name)
    print(json.dumps(outcome, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if outcome["passed"] else 1)

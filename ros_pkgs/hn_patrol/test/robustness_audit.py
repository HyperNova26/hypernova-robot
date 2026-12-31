#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline M13/M14 audit. By default require every short-route trial exactly once."""
import argparse
import json
from pathlib import Path
import zipfile
import zlib

import numpy as np
import yaml

from repeat_audit import digest, recording, stopped
from robustness_trial import CASES, LIBRARY, require, verify_trial


TIMED = ("delay20", "delay120", "combined13")


def evaluate(directory, name, *, timing=False):
    row, group = recording(directory)
    r = json.loads((directory / "result.json").read_text())
    if "settle" in r:
        row["settle"] = r["settle"]
    require(r["robustness"]["name"] == name, "wrong disturbance for directory")
    require(("timing" in r) == timing, "mixed M13 and M14 recordings")
    timer = 2 if r["robustness"]["conditions"]["delay_ms"] else None
    require(group.pop("dispatch_ms") == timer, "wrong delivery timer")
    with np.load(directory / "trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    check = verify_trial(r, trace)
    # Reuse the M12 source, asset, control and route identity checks. Only
    # the declared perturbations are allowed to vary in a short-route sweep.
    group.pop("disturbance")
    group["plant"] = r["robustness"]["plant"]["before"]
    row.update(name=name, check=check, conditions=r["robustness"]["conditions"],
               expected="held" if name == "delay120" else "succeeded",
               peak_tilt_deg=r["peak_tilt_deg"], sim_s=r["mission_sim_s"],
               self_contact_steps=r["self_contacts"],
               contacts=r["robustness"]["contacts"], mass_kg=r["robustness"]["plant"]["after"]["total_mass_kg"])
    feedback = r["audit"]["feedback"]
    row.update(soft_outside_steps=feedback["soft"]["outside_steps"], feedback_steps=feedback["samples"])
    safe = (row["terminal_stop"] and row["min_soc"] >= .1 and r["campus"]["ready"] is True
            and r["projected_steps"] > 0 and not r["fault"] and 0 <= row["peak_tilt_deg"] < 35
            and not r["self_contacts"] and not feedback["upstream_model"]["outside_steps"]
            and not feedback["velocity"]["outside_steps"])
    expected = row["status"] == row["expected"]
    if timing:
        from timing_trial import timing_metrics, verify_timing
        if r["passed"] is False:
            # Keep the actual hold, partial route, contact count and clocks
            # visible. They cannot satisfy a missing successful trip.
            row.update(passed=False, timing=timing_metrics(r, trace),
                       error=r["last_reason"] or ("self-contact" if r["self_contacts"] else "failed trial"))
            return row, digest(group)
        mission = json.loads((directory / "mission.json").read_text())
        row["timing"] = verify_timing(r, trace, mission)
        require(row["timing"] == r.get("timing_check"), "timing report differs from evidence")
        if row["timing"].get("observer_gap"):
            row["expected"] = "held"
            expected = (row["status"] == "held" and r["hold_stop_verified"] is True
                        and not row["geometry_ok"] and row["max_deviation_m"] <= .50
                        and all(v is None for v in row["stops"].values()))
    if name == "delay120":
        delivery = check["delivery"]
        k, zero, stop = r["robustness"]["delay_after_step"], delivery["first_zero_after_expiry"], delivery["stop_step"]
        held = r["held_step"]
        expected_reason = "MOTION_LEASE_EXPIRED" if timing else "NO_PROGRESS"
        order_ok = zero == held < stop if timing else zero <= stop <= held
        if timing and "receiver_step" in row["timing"]:
            order_ok = held+1 == zero == row["timing"]["receiver_step"] < stop
        expected = (expected and row["reason"] == expected_reason and r["hold_stop_verified"] is True
                    and r["nav_actions"] == r["canceled"] == 1 and r["mission"]["attempt"] == 1
                    and r["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
                    and not row["geometry_ok"] and row["max_deviation_m"] <= .50
                    and all(v is None for v in row["stops"].values())
                    and k < zero and order_ok and max(stop, held) < r["step_count"]
                    and stopped(trace, stop) and trace["stopped"][stop:].all() and trace["joint_dwell"][stop:].all()
                    and (np.linalg.norm(trace["velocity"][stop:, :2], axis=1) < .02).all()
                    and (abs(trace["omega"][stop:, 2]) < .05).all() and (abs(trace["dq"][stop:]) <= .02).all())
        row.update(stop_after_zero_s=(stop-zero)/50, hold_after_zero_s=(held-zero)/50,
                   expired_before_zero_ms=float(trace["lease_ms"][zero, 0] - trace["lease_ms"][zero, 2]))
        if timing and "expiry_to_use_ms" in row["timing"]:
            row.update(stop_after_zero_s=(stop-held)/50, hold_after_zero_s=0.,
                       expired_before_zero_ms=row["timing"]["expiry_to_use_ms"])
    row["passed"] = bool(safe and expected and r["passed"] is True and check == r["disturbance_check"])
    if not row["passed"] and row["status"] == "succeeded":
        row["status"] = "failed"
    if row["self_contact_steps"]:
        row["error"] = "self-contact in the 800 Hz simulation"
    return row, digest(group)


def summarize(root, names=None, *, timing=False):
    matrix = TIMED if timing else CASES
    names = tuple(matrix if names is None else names)
    if not names or len(names) != len(set(names)) or (LIBRARY in names and len(names) != 1):
        raise ValueError("expected distinct short cases or a separate library report")
    rows, errors, groups, ids, paths = [], [], set(), set(), set()
    for name in names:
        require(name in matrix or name == LIBRARY, "unknown trial")
        try:
            row, group = evaluate(root / name, name, timing=timing)
            require("settle" not in row, "M15 recordings require settle_audit.py")
            if row["run_id"] in ids or row["trace_sha256"] in paths:
                row.update(status="duplicate", passed=False, error="duplicate run or trajectory")
            ids.add(row["run_id"])
            paths.add(row["trace_sha256"])
            groups.add(group)
        except (OSError, TypeError, ValueError, KeyError, IndexError, AttributeError, ArithmeticError,
                EOFError, zipfile.BadZipFile, zlib.error, yaml.YAMLError) as exc:
            row = dict(name=name, status="missing" if isinstance(exc, FileNotFoundError) else "invalid",
                       passed=False, error=str(exc))
        rows.append(row)
    if len(groups) > 1:
        errors.append("inconsistent route, controller, assets or initial model")
    return dict(passed=not errors and all(row["passed"] for row in rows),
                full_short_matrix=set(names) == set(matrix), hardware_approved=False, policy_approved=False,
                completed=sum(r["status"] == "succeeded" for r in rows),
                verified_holds=sum(r["status"] == "held" and r["passed"] for r in rows),
                runs=rows, errors=errors)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timing", action="store_true")
    parser.add_argument("root", type=Path)
    parser.add_argument("names", nargs="*")
    args = parser.parse_args()
    try:
        result = summarize(args.root, args.names or None, timing=args.timing)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if result["passed"] else 1)

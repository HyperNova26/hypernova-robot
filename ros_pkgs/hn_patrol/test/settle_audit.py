#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline M15 SIM audit. One recording is diagnostic, two or more test repeatability."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import zipfile
import zlib

import numpy as np
import yaml

from gait_audit import GaitAudit
from repeat_audit import digest, stopped
from robustness_audit import LIBRARY, TIMED, evaluate as evaluate_timing
from robustness_trial import require


NAMES = (*TIMED, LIBRARY)
WAITS = (5, 10, 25)
INVALID = (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError, ArithmeticError,
           RecursionError, EOFError, StopIteration, zipfile.BadZipFile, zlib.error, yaml.YAMLError)


def _profile(wait):
    require(type(wait) is int and wait in WAITS, "unknown M15 wait")
    return dict(wait_ticks=wait, blend_ticks=25, phase="VERIFY")


def _verify_windows(phases, n):
    """A phase stamped at k is observed *after* physics. It governs tick k+1."""
    require(phases and phases[0]["step"] == 0, "missing initial phase")
    windows, prev = [], -1
    for i, phase in enumerate(phases):
        k = phase["step"]
        require(type(k) is int and prev < k < n, "invalid phase step")
        prev = k
        if phase["phase"] != "VERIFY":
            continue
        require(i > 0 and phases[i-1]["phase"] == "NAV" and phases[i-1]["goal"] == phase["goal"],
                "VERIFY without a matching NAV goal")
        following = phases[i+1] if i+1 < len(phases) else None
        windows.append((phase["goal"], k, following["step"] if following else n-1,
                        following["phase"] if following else "INCOMPLETE"))
    return windows


def _blend(result, a, mask, wait):
    """Rebuild the stand weight from inputs. Do not call the production transition."""
    n = len(mask)
    verify, weights = a["settle_verify"], a["stand_blend"]
    require(verify.shape == (n,) and verify.dtype.kind == "b" and np.array_equal(verify, mask),
            "VERIFY flag disagrees with previous phase")
    require(weights.shape == (n,) and weights.dtype.kind == "f" and np.isfinite(weights).all(),
            "invalid stand weights")
    cmd = a["policy_input"]
    require(cmd.shape == a["command"].shape == (n, 3) and np.isfinite(cmd).all()
            and not cmd[mask].any() and not a["command"][mask].any(), "nonzero input in VERIFY")
    idle, expected = 50, np.empty(n)
    for k, (vx, vy, wz) in enumerate(cmd):
        idle = idle + 1 if math.hypot(vx, vy) < .05 and abs(wz) < .05 else 0
        if mask[k] and not mask[k-1]:
            idle = max(idle, 26 - wait)
        expected[k] = min(25, max(0, idle-25)) / 25
    require(np.array_equal(weights, expected.astype(weights.dtype)), "wrong stand blend schedule")

    # A plausible logged weight alone does not show that it reached the joints.
    # Reapply the pinned float32 nominal pose and M10 projection on the transition.
    audit = GaitAudit(result["joint_order"])
    nominal = np.array([audit.profile["joints"][j]["nominal_rad"] for j in audit.names],
                       dtype=np.float32).astype(float)
    require(a["raw"].shape == a["target"].shape == (n, 12), "invalid joint targets")
    check = np.flatnonzero(mask | ((expected > 0) & (expected < 1)))
    for k in check:
        w = expected[k]
        target = audit.applied((1-w)*a["raw"][k] + w*nominal, comparison=True)
        require(np.array_equal(target, a["target"][k]), f"joint blend mismatch at {k}")
    return len(check)


def verify_settle(result, trace, report, wait_ticks):
    """Reconstruct each VERIFY interval, including an unsuccessful arrival."""
    cfg, n = _profile(wait_ticks), result["step_count"]
    require(result["settle"] == cfg and type(result["settle"]["wait_ticks"]) is int
            and type(result["settle"]["blend_ticks"]) is int, "wrong M15 profile")
    require(type(n) is int and 0 < n <= 60_000, "invalid length")
    windows = _verify_windows(result["phases"], n)
    legs = {leg["name"]: leg for leg in report["segments"]}
    require(list(legs) == ["W1", "W2", "HOME"] and [w[0] for w in windows] == list(legs)[:len(windows)],
            "wrong arrival sequence")
    mask = np.zeros(n, bool)
    for _, start, end, _ in windows:
        mask[start+1:end+1] = True
    checked = _blend(result, trace, mask, wait_ticks)
    xy = trace["xyz"][:, :2]
    require(xy.shape == (n, 2) and np.isfinite(xy).all(), "invalid trajectory")
    goals = dict.fromkeys(legs)
    for name, start, end, phase in windows:
        leg = legs[name]
        window = xy[start:end+1]
        distance = np.linalg.norm(window - [leg["x"], leg["y"]], axis=1)
        drift = np.linalg.norm(window - window[0], axis=1)
        stop = next((k for k in range(start+1, end+1) if stopped(trace, k)), None)
        goals[name] = dict(verify_step=start, exit_step=end, exit_phase=phase,
                           entry_error_m=float(distance[0]), exit_error_m=float(distance[-1]),
                           max_drift_m=float(drift.max()), net_drift_m=float(drift[-1]),
                           travel_m=float(np.linalg.norm(np.diff(window, axis=0), axis=1).sum()),
                           stop_step=stop, stop_s=(stop-start)/50 if stop is not None else None,
                           stop_error_m=float(distance[stop-start]) if stop is not None else None,
                           stopped=stopped(trace, end), within_radius=bool(distance[-1] <= leg["radius"]))
    arrivals_ok = all(g and g["exit_phase"] == ("INSPECT" if legs[name]["inspect"] else "IDLE")
                      and g["stopped"] and g["within_radius"] for name, g in goals.items())
    if result["robustness"]["name"] == "delay120":
        require(not windows, "unexpected arrival during receiver expiry")
    return dict(**cfg, verify_ticks=int(mask.sum()), checked_targets=checked, goals=goals, arrivals_ok=arrivals_ok,
                max_drift_m=max((g["max_drift_m"] for g in goals.values() if g), default=None))


def evaluate(directory, name, wait_ticks, *, check_turn=None):
    directory = Path(directory)
    row, base = evaluate_timing(directory, name, timing=True)
    result = json.loads((directory / "result.json").read_text())
    report = json.loads((directory / "mission.json").read_text())
    with np.load(directory / "trace.npz", allow_pickle=False) as saved:
        trace = dict(saved)
    row["settle"] = verify_settle(result, trace, report, wait_ticks)
    if check_turn is None:
        require("turn" not in row["check"], "M16 recordings require turn_audit.py")
    else:
        check_turn(row, result, trace, report)
    if row["expected"] != "held" and row["passed"] and not row["settle"]["arrivals_ok"]:
        row.update(status="failed", passed=False, error="missing stopped arrival within radius")
    if "settle_check" in result:
        require(row["settle"] == result["settle_check"], "settling report differs from evidence")
    group = digest(dict(base=base, name=name, settle=result["settle"]))
    return row, group


def _partial(directory):
    """An early failure can precede delay injection. Preserve its unverified observations separately."""
    try:
        r = json.loads((directory / "result.json").read_text())
        if r.get("passed") is False:
            m = json.loads((directory / "mission.json").read_text())
            observed = dict(recorded_status=m["run"]["status"], reason=r["last_reason"],
                            self_contact_steps=r["self_contacts"], last_phase=r["phases"][-1],
                            visits=[v["name"] for v in m["visits"]])
            json.dumps(observed, allow_nan=False)
            return observed
    except INVALID:
        pass
    return None


def summarize(directories, name, wait_ticks, *, check_turn=None):
    """Keep every requested directory, including missing, failed and duplicate trials."""
    require(name in NAMES, "unknown M15 trial")
    cfg = _profile(wait_ticks)
    rows, groups, ids, traces = [], set(), set(), set()
    for directory in directories:
        try:
            row, group = evaluate(directory, name, wait_ticks, check_turn=check_turn)
            row.update(directory=str(directory), group=group)
            json.dumps(row, allow_nan=False)
            groups.add(group)
            if row["run_id"] in ids or row["trace_sha256"] in traces:
                row.update(status="duplicate", passed=False, error="duplicate run ID or physical trajectory")
            ids.add(row["run_id"])
            traces.add(row["trace_sha256"])
        except INVALID as exc:
            row = dict(directory=str(directory), status="missing" if isinstance(exc, FileNotFoundError)
                       else "invalid", passed=False, error=str(exc))
            if observed := _partial(Path(directory)):
                row["unverified"] = observed
        rows.append(row)
    errors = []
    if not rows:
        errors.append("no recordings")
    if len(groups) > 1:
        errors.append("mixed conditions")
    passed = not errors and all(row["passed"] for row in rows)
    return dict(name=name, settle=cfg, passed=passed, repeat_passed=passed and len(rows) >= 2,
                hardware_approved=False, policy_approved=False,
                counts=dict(Counter(row["status"] for row in rows)), runs=rows, errors=errors)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", choices=NAMES, required=True)
    parser.add_argument("--wait-ticks", type=int, choices=WAITS, required=True)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    outcome = summarize(args.directories, args.name, args.wait_ticks)
    print(json.dumps(outcome, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if outcome["passed"] else 1)

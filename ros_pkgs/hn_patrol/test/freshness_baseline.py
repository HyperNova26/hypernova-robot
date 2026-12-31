#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check individual M18 SIM recordings and flag original inputs at the M19 freshness boundary.

The recorded timeline is fixed. There is no ROS, physics replay or prediction of the
trajectory after a veto. Exit 1 also preserves a failed original M18 attempt.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import fastdds_audit
from refine_audit import MS, SOURCES
from robustness_trial import require
import settle_audit


LIMIT_MS = 100


def _sources(values):
    return dict(zip(SOURCES, values.tolist()))


def _hold(r, a, ages, blocked):
    k = r["held_step"]
    if k is None:
        return None
    n = len(ages)
    require(type(k) is int and 0 <= k < n and r["mission"]["status"] == "HELD"
            and r["last_reason"] == r["mission"]["reason"]
            and k == next(p["step"] for p in r["phases"] if p["phase"] == "HELD"),
            "inconsistent hold step or reason")
    xy = a["xyz"][k:, :2]
    drift = float(np.linalg.norm(xy-xy[0], axis=1).max())
    duration = (n-1-k)*.02
    require(r["hold_observation_s"] == duration and r["drift_after_hold_m"] == drift,
            "hold duration or drift differs from recording")
    # These are regular polls before M17's supplemental service. A zero does
    # not imply that no callbacks were dispatched during the entire tick.
    prior = a["service_prior"]
    start = stop = k
    while start > 0 and not prior[start-1]:
        start -= 1
    while stop < n and not prior[stop]:
        stop += 1
    source = a["source_ms"][k]
    now, issued, expiry = a["lease_ms"][k].tolist()
    # GuardedSimNav and PatrolNav have separate subscriptions. The logged
    # receipt and dispatch below belong only to the former.
    count = int(a["delivered"][k])
    packet = r["robustness"]["decisions"][count-1] if count else None
    receiver = dict(sample_ms=now, issued_ms=issued, expiry_ms=expiry,
                    issue_minus_patrol_ms=issued-int(source[2]) if issued else None,
                    last_delivered=packet)
    return dict(step=k, source_ms=_sources(source), age_at_input_ms=_sources(ages[k]),
                age_at_done_ms=_sources(a["done_ns"][k]/MS-source),
                receiver=receiver, recorded_input=a["policy_input"][k].tolist(),
                would_veto=bool(blocked[k]), zero_from_hold=not a["policy_input"][k:].any(),
                zero_from_next_step=bool(n > k+1 and not a["policy_input"][k+1:].any()),
                observation_s=duration, max_displacement_m=drift,
                prior_unpolled_steps=k-start, unpolled_span=(
                    dict(first=start, last=stop-1, ticks=stop-start) if not prior[k] else None),
                supplemental_polls=int(a["service_polls"][k]))


def compare(result, trace):
    """Pointwise veto on the original pre-integration time, before the patrol decision."""
    ages = trace["lease_ms"][:, :1] - trace["source_ms"]
    invalid = (ages < 0) | (ages >= LIMIT_MS)
    blocked = invalid.any(axis=1)
    moving = trace["policy_input"].any(axis=1)
    affected = np.flatnonzero(moving & blocked)
    return dict(ticks=len(moving), moving_ticks=int(moving.sum()), blocked_ticks=int(blocked.sum()),
                blocked_by_source=_sources(invalid.sum(axis=0)), changed_input_ticks=affected.tolist(),
                moving_peak_age_ms=_sources(ages[moving].max(axis=0)) if moving.any() else None,
                hold=_hold(result, trace, ages, blocked))


def _check(row, result, trace, mission):
    require("freshness" not in result and "decision_received_ns" not in trace, "expected an M18 recording")
    fastdds_audit.check(row, result, trace, mission)
    require(result["disturbance_check"] == row["check"], "disturbance report differs from trace")
    row["baseline"] = compare(result, trace)


def evaluate(directory):
    name = json.loads((directory/"result.json").read_text())["robustness"]["name"]
    require(name in settle_audit.NAMES, "unknown M18 condition")
    # No A/B order is assumed here. A mix of failed and successful recordings
    # from different campaigns is useful for diagnosing false positives.
    row, _ = settle_audit.evaluate(directory, name, 5, check_turn=_check)
    fastdds_audit.resources(row, json.loads((directory/"resources.json").read_text()))
    fields = ("run_id", "trace_sha256", "name", "status", "recorded_status", "reason", "passed",
              "terminal_stop", "trajectory_m", "baseline")
    return dict({key: row[key] for key in fields}, mode=row["fastdds"]["mode"], error=row.get("error"))


def summarize(directories):
    runs, ids, traces, unique = [], set(), set(), []
    for directory in directories:
        try:
            row = evaluate(Path(directory))
            json.dumps(row, allow_nan=False)
            if row["run_id"] in ids or row["trace_sha256"] in traces:
                row.update(status="duplicate", passed=False, error="duplicate run ID or physical trajectory")
            else:
                unique.append(row)
            ids.add(row["run_id"])
            traces.add(row["trace_sha256"])
        except settle_audit.INVALID as exc:
            row = dict(status="missing" if isinstance(exc, FileNotFoundError) else "invalid",
                       passed=False, error=str(exc))
        runs.append(dict(directory=str(directory), **row))
    complete = bool(runs) and len(unique) == len(runs)
    return dict(comparison="fixed M18 timeline at lease sample", limit_ms=LIMIT_MS, closed_loop=False,
                physics_replayed=False, hardware_approved=False, policy_approved=False,
                complete=complete, passed=complete and all(r["passed"] for r in unique),
                counts=dict(Counter(r["status"] for r in runs)), unique_recordings=len(unique),
                failed_recordings=sum(not r["passed"] for r in unique),
                changed_input_count=sum(len(r["baseline"]["changed_input_ticks"]) for r in unique), runs=runs)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path, help="M18 run directories with raw SIM evidence")
    report = summarize(parser.parse_args().directories)
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    raise SystemExit(0 if report["passed"] else 1)

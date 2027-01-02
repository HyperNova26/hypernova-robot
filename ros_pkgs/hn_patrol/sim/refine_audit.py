#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M17 offline SIM audit of the refined contact model and bounded ROS polling."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

import settle_audit
import turn_audit
from refine_geometry import GEOMETRY
from robustness_trial import require
from state_service import PROFILE as SERVICE


PROFILE = dict(geometry=GEOMETRY, service=SERVICE)
SOURCES = ("robot", "diagnostics", "motion")
MS = 1_000_000


def _ages(trace, done, end):
    """Measure source age before service. Repeated timestamps count from the first repeat."""
    n = len(done)
    source = trace["source_ms"]
    require(source.shape == (n, 3) and source.dtype.kind == "i" and (source > 0).all()
            and (source[1:] >= source[:-1]).all(), "invalid M17 source times")
    # PatrolNav's single-threaded executor cannot dispatch the new observations
    # until after done[k]. The next control sample sees at most that service.
    # Only robot is timestamped on callback receipt. Diagnostics and Motion
    # carry sender times and can predate the previous control cycle.
    changed_robot = source[1:, 0] != source[:-1, 0]
    require((source[0] <= trace["tick_ns"][0]//MS).all()
            and (source[1:] <= end[:-1, None]//MS).all()
            and (source[1:, 0][changed_robot] >= done[:-1][changed_robot]//MS).all(),
            "source outside the recorded service window")
    age = done[:, None] - source.astype(np.int64, copy=False) * MS
    changed = np.vstack((np.ones(3, bool), source[1:] != source[:-1]))
    steps = np.arange(n)[:, None]
    first = np.maximum.accumulate(np.where(changed, steps, 0), axis=0)

    def per_source(values):
        return dict(zip(SOURCES, values.tolist()))

    return dict(max_age_ms=per_source(age.max(axis=0)/MS),
                max_age_step=per_source(age.argmax(axis=0)),
                age_ge_120_ticks=per_source((age >= 120*MS).sum(axis=0)),
                unchanged_ticks=per_source((~changed).sum(axis=0)),
                max_unchanged_age_ms=per_source(np.where(changed, 0, age).max(axis=0)/MS),
                max_unchanged_ticks=per_source((steps-first).max(axis=0)),
                max_unchanged_ms=per_source((done[:, None]-done[first]).max(axis=0)/MS))


def verify_service(result, trace):
    """Check the polling schedule, preserving real callback overruns and stale observations."""
    require(json.dumps(result.get("refine"), sort_keys=True, allow_nan=False)
            == json.dumps(PROFILE, sort_keys=True, allow_nan=False), "wrong M17 profile")
    n = result["step_count"]
    require(type(n) is int and 0 < n <= 60_000, "invalid M17 tick count")

    def field(key, kind="i"):
        a = trace[key]
        require(a.shape == (n,) and a.dtype.kind == kind, "invalid " + key)
        return a

    tick, entered, done, spins = (field(k) for k in ("tick_ns", "entered_ns", "done_ns", "spins"))
    prior, polls, start, end = (field("service_"+k) for k in ("prior", "polls", "start_ns", "end_ns"))
    hit = field("service_budget_hit", "b")
    require((tick > 0).all() and (tick <= entered).all() and (entered <= done).all()
            and (done <= start).all() and (start-entered >= 20*MS).all()
            and (start <= end).all() and (end[:-1] <= tick[1:]).all(),
            "inconsistent M17 service clocks")
    if "elapsed_s" in result:
        elapsed = result["elapsed_s"]
        require(math.isfinite(elapsed) and int(end[-1]-tick[0]) <= elapsed*1e9 + 1_000,
                "last service outside recorded run")
    target, budget = SERVICE["min_spins"], SERVICE["budget_ns"]
    cost = end-start
    require((prior >= 0).all() and (polls >= 0).all() and (spins >= prior).all()
            and np.array_equal(spins-prior, polls) and np.array_equal(polls > 0, prior < target)
            and (polls <= np.maximum(0, target-prior)).all(), "inconsistent M17 spin counts")
    # The budget is checked between calls. An individual callback can cross
    # it, including on the last requested poll. Preserve the measured excess.
    require(np.array_equal(hit, cost >= budget) and (cost[polls == 0] == 0).all()
            and ((spins >= target) | hit).all(), "inconsistent M17 poll budget")
    return dict(polls=int(polls.sum()), top_up_ticks=int((polls > 0).sum()),
                no_prior_ticks=int((prior == 0).sum()), budget_hit_ticks=int(hit.sum()),
                over_budget_ticks=int((cost > budget).sum()), below_target_ticks=int((spins < target).sum()),
                max_service_ms=float(cost.max()/MS), max_service_step=int(cost.argmax()),
                **_ages(trace, done, end))


def check_refine(row, result, trace, mission):
    turn_audit.check_turn(row, result, trace, mission)
    row["service"] = verify_service(result, trace)


def summarize(directories, name):
    def original(row, result, trace, mission):
        require("fastdds" not in result, "M18 recordings require fastdds_audit.py")
        check_refine(row, result, trace, mission)

    batch = settle_audit.summarize(directories, name, 5, check_turn=original)
    batch.update(turn=turn_audit.PROFILE, refine=PROFILE)
    return batch


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", choices=settle_audit.NAMES, required=True)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    outcome = summarize(args.directories, args.name)
    print(json.dumps(outcome, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if outcome["passed"] else 1)

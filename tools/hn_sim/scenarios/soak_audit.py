#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Cross-check the accelerated and paced 12-axis measurements, without issuing any commands."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from hn_sim.replay.records import equal, read


def require(valid, problem):
    if not valid:
        raise ValueError(problem)


def assess(data, paced, digest):
    require(data["simulation_only"] is data["checks_passed"] is data["expired"] is True
            and data["policy_approved"] is data["hardware_approved"] is data["restart_allowed"] is False
            and data["paced"] is paced and data["bridge_sha256"] == digest,
            "wrong binary, mode or stop outcome")
    seconds = data["simulation_s"]
    require(type(seconds) is int and 1 <= seconds <= 86400, "invalid duration")
    rounds = 50*seconds
    expected = dict(if12_commands=256*rounds, if12_feedback=320*rounds,
                    go_commands=204*rounds, go_replies=192*rounds)
    require(equal([data[k] for k in ("period_us", "rounds", "walking_rounds", "confirmed_axes",
                                      "payload_bytes", "stale_accepted", "unapproved_tx")],
                  [20000, rounds, rounds-13, 12*rounds, expected, 0, 0]), "incomplete or unsafe exchange")
    rows = data["windows"]
    require(len(rows) == math.ceil(rounds/1500), "missing windows")
    for start, row in zip(range(0, rounds, 1500), rows, strict=True):
        n = min(1500, rounds-start)
        missed = row["missed_budgets"]
        require(equal([row["count"], row["end_round"]], [n, start+n]) and row["wall_s"] > 0
                and type(missed) is int and 0 <= missed <= n, "inconsistent measurement window")
        for name in ("work_ms", "interval_ms"):
            values = [row[name][k] for k in ("min", "p50", "p95", "p99", "max")]
            require(all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in values)
                    and values == sorted(values), "invalid percentiles")
        require(missed or row["work_ms"]["max"] < 20, "unreported missed budget")
    wall = sum(r["wall_s"] for r in rows)
    missed = sum(r["missed_budgets"] for r in rows)
    work = max(r["work_ms"]["max"] for r in rows)
    require(math.isclose(data["wall_s"], wall, abs_tol=1e-6) and (not paced or wall >= seconds-.02)
            and equal(data["missed_budgets"], missed) and data["within_wall_budget"] is (missed == 0)
            and work == data["max_work_ms"], "inconsistent clock or budget totals")
    processes = {}
    for name in ("host", "mcu"):
        records = [r["processes"][name] for r in rows]
        first, last = data["initial"][name], data["final"][name]
        cores = (last["cpu_s"]-first["cpu_s"])/wall
        require(cores >= 0 and math.isclose(cores, data["process_average"][name]["cpu_cores"])
                and math.isclose(cores, sum(r["wall_s"]*r["processes"][name]["cpu_cores"] for r in rows)/wall),
                "inconsistent CPU readings")
        for k in ("fds", "rss_bytes"):
            require(last[k] == records[-1][k] and all(type(r[k]) is int and r[k] > 0 for r in records),
                    "inconsistent process readings")
        processes[name] = dict(average_cores=cores, min_fds=min(r["fds"] for r in records),
                               max_fds=max(r["fds"] for r in records),
                               peak_sampled_rss_bytes=max(r["rss_bytes"] for r in records),
                               rss_delta_after_first_window=last["rss_bytes"]-records[0]["rss_bytes"])
    return dict(paced=paced, simulation_s=seconds, wall_s=wall, confirmed_axes=rounds*12, rounds=rounds,
                payload_bytes=sum(expected.values()), missed_budgets=missed, max_work_ms=work,
                max_interval_ms=max(r["interval_ms"]["max"] for r in rows),
                max_window_p99_work_ms=max(r["work_ms"]["p99"] for r in rows), processes=processes)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for flag in ("--bridge", "--fast", "--paced"):
        cli.add_argument(flag, type=Path, required=True)
    args = cli.parse_args()
    digest = hashlib.sha256(args.bridge.read_bytes()).hexdigest()
    reports = dict(simulation_only=True, hardware_approved=False, policy_approved=False, bridge_sha256=digest,
                   fast=assess(read(args.fast), False, digest), paced=assess(read(args.paced), True, digest))
    print(json.dumps(reports, indent=2, allow_nan=False))

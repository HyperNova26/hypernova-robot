#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M18. Compare Fast DDS publication modes without pooling unlike workloads."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median

import numpy as np

import fastdds_resources
from fastdds_trial import MODES, PROCESSES, RMW, TOPICS, check_environment
import refine_audit
from robustness_trial import require
import settle_audit


ORDER = ("sync", "async", "async", "sync")


def runtime(evidence):
    mode, domain = evidence["mode"], evidence["domain"]
    require(mode in MODES and type(domain) is int and 1 <= domain <= 99 and evidence["rmw"] == RMW,
            "unexpected Fast DDS deployment")
    env = evidence["environment"]
    require(env == check_environment(mode, dict(env, ROS_DOMAIN_ID=str(domain))), "changed DDS settings")
    qos = {topic: dict(owner=node, reliability="RELIABLE", durability="VOLATILE")
           for topic, node in TOPICS.items()}
    require(evidence["publishers"] == qos, "changed Fast DDS writer or QoS")
    libs = evidence["libraries"]
    require(libs.keys() == PROCESSES and all(v == libs["host"] for v in libs.values())
            and len(libs["host"]) == 2 and libs["host"][0].startswith("libfastrtps.so.")
            and libs["host"][1] == "librmw_fastrtps_cpp.so", "missing or mixed Fast DDS runtime")
    cores = evidence["affinity"]
    require(isinstance(cores, list) and cores and all(type(i) is int and i >= 0 for i in cores)
            and sorted(set(cores)) == cores, "invalid CPU set")
    return dict(mode=mode, domain=domain, libraries=libs["host"], affinity=cores)


def timing(result, a):
    """Issued time is truncated to milliseconds. The age includes scheduling and transport.

    received_ns precedes the artificial delay queue. delivery_ns follows it.
    These are different observations, neither a pure DDS wire time nor an RTT.
    """
    decisions = result["robustness"]["decisions"]
    # An inactive decision may not carry a grant. Keep those in the M13
    # verifier, and use only active decisions for the sender-to-receiver age.
    active = [d for d in decisions if d["active"]]
    require(active, "no active decision timestamps")
    before = np.array([d["received_ns"] - d["issued_ms"]*10**6 for d in active]) / 1e6
    after = np.array([d["delivery_ns"] - d["issued_ms"]*10**6 for d in active]) / 1e6
    require(np.isfinite(before).all() and np.isfinite(after).all() and (0 <= before).all()
            and (before <= after).all(), "invalid decision timestamps")

    def stats(values):
        require(values.size and np.isfinite(values).all() and (values >= 0).all(),
                "invalid timing interval")
        return dict(p50=float(np.median(values)), p99=float(np.percentile(values, 99)), max=float(values.max()))

    return dict(active_decisions=len(active), receive_age_ms=stats(before), delivery_age_ms=stats(after),
                control_work_ms=stats((a["done_ns"]-a["entered_ns"])/1e6),
                service_ms=stats((a["service_end_ns"]-a["service_start_ns"])/1e6),
                tick_ms=stats(np.diff(a["tick_ns"])/1e6),
                first_ns=int(a["tick_ns"][0]), last_ns=int(a["service_end_ns"][-1]))


def check(row, result, trace, mission):
    require("freshness" not in result and "window_ns" not in trace and "decision_received_ns" not in trace,
            "M19 recordings require freshness_audit.py")
    check_runtime(row, result, trace, mission)


def check_runtime(row, result, trace, mission):
    refine_audit.check_refine(row, result, trace, mission)
    row["fastdds"] = runtime(result["fastdds"])
    row["latency"] = timing(result, trace)


def resources(row, data):
    require(set(data["pids"]) == PROCESSES, "missing M18 process")
    times = row["latency"]
    require(data["started_ns"] <= times["first_ns"] < times["last_ns"] <= data["stopped_ns"],
            "resource samples do not cover this mission")
    stats = fastdds_resources.summarize(data)
    require(stats["samples"] >= 3, "insufficient mission samples")
    stats["begin_ns"] = data["samples"][0]["begin_ns"]
    stats["end_ns"] = data["samples"][-1]["end_ns"]
    return stats


def metrics(row):
    total, latency = row["resources"]["total"], row["latency"]
    return dict(cpu_cores=total["mean_cpu_cores"], peak_rss_mib=total["peak_rss_mib"],
                peak_pss_mib=total["peak_pss_mib"], peak_threads=total["peak_threads"],
                receive_p99_ms=latency["receive_age_ms"]["p99"], tick_p99_ms=latency["tick_ms"]["p99"],
                work_p99_ms=latency["control_work_ms"]["p99"], service_p99_ms=latency["service_ms"]["p99"])


def verdict(batch):
    runs, errors = batch["runs"], batch["errors"]
    if not 2 <= len(runs) <= 8 or len(runs) % 2:
        errors.append("expected one to four complete pairs")
    seen, versions, affinity = set(), set(), set()
    last = 0
    overlap = False
    for i, row in enumerate(runs):
        if "resources" not in row:
            continue
        info = row["fastdds"]
        if info["mode"] != ORDER[i % 4]:
            errors.append("unexpected publication order")
        if info["domain"] in seen:
            errors.append("reused ROS domain")
        seen.add(info["domain"])
        versions.add(tuple(info["libraries"]))
        affinity.add(tuple(info["affinity"]))
        overlap |= last > min(row["resources"]["begin_ns"], row["latency"]["first_ns"])
        last = max(last, row["resources"]["end_ns"], row["latency"]["last_ns"])
    if len(versions) > 1:
        errors.append("different Fast DDS builds")
    ok = bool(runs) and not errors and all(r["passed"] and "resources" in r for r in runs)
    repeated = ok and len(runs) >= 4
    # One pair or concurrent runs can check functionality. They do not
    # establish repeatability or an uncontended performance comparison.
    comparable = repeated and not overlap and len(affinity) == 1
    batch.update(passed=ok, repeat_passed=repeated, comparable=comparable, overlap=overlap,
                 same_cpu_set=len(affinity) == 1, counts=dict(Counter(r["status"] for r in runs)))
    if comparable:
        values = {}
        for mode in MODES:
            rows = [metrics(r) for r in runs if r["fastdds"]["mode"] == mode]
            values[mode] = {}
            for key in rows[0]:
                column = [r[key] for r in rows]
                values[mode][key] = median(column) if None not in column else None
        batch["median_by_mode"] = values
    return batch


def summarize(directories, name, *, check_run=check):
    batch = settle_audit.summarize(directories, name, 5, check_turn=check_run)
    batch.update(turn=refine_audit.turn_audit.PROFILE, refine=refine_audit.PROFILE, rmw=RMW)
    for row in batch["runs"]:
        if "fastdds" not in row:
            continue
        try:
            data = json.loads((Path(row["directory"]) / "resources.json").read_text())
            row["resources"] = resources(row, data)
        except settle_audit.INVALID as exc:
            row.update(passed=False, status="invalid", error=str(exc))
    return verdict(batch)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", choices=settle_audit.NAMES, required=True)
    parser.add_argument("directories", type=Path, nargs="+")
    args = parser.parse_args()
    outcome = summarize(args.directories, args.name)
    print(json.dumps(outcome, allow_nan=False, ensure_ascii=False, indent=2))
    raise SystemExit(0 if outcome["passed"] else 1)

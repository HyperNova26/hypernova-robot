#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Measure a local SIM subprocess tree, or summarize one recorded M36/42 control stream."""
import argparse
from collections import Counter
import gzip
import json
import os
from pathlib import Path
import resource
import subprocess
import sys
import time


def sample_tree(pid):
    """Linux procfs snapshots. Shared RSS pages can appear in more than one process."""
    processes, denied = [], Counter()
    seen, pending = set(), [pid]
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        seen.add(pid)
        root = Path("/proc") / str(pid)
        try:
            status = (root/"stat").read_text()
            fields = status.rsplit(")", 1)[1].split()
            name = status.split("(", 1)[1].rsplit(")", 1)[0]
            for task in (root/"task").iterdir():
                try:
                    pending.extend(map(int, (task/"children").read_text().split()))
                except PermissionError:
                    denied["children"] += 1
                except (ProcessLookupError, FileNotFoundError):
                    continue
            # Access to these files can change during exec/exit. Keep the
            # independent stat sample and distinguish missing data from zero.
            try:
                io = dict(line.split(": ") for line in (root/"io").read_text().splitlines())
                rchar, wchar = int(io["rchar"]), int(io["wchar"])
            except PermissionError:
                denied["io"] += 1
                rchar = wchar = None
            try:
                fds = len(os.listdir(root/"fd"))
            except PermissionError:
                denied["fd"] += 1
                fds = None
            processes.append(dict(pid=pid, name=name, born_ticks=int(fields[19]),
                                  rss_bytes=int(fields[21])*os.sysconf("SC_PAGE_SIZE"),
                                  cpu_ticks=int(fields[11])+int(fields[12]), fds=fds,
                                  rchar=rchar, wchar=wchar))
        except PermissionError:
            denied["process"] += 1
        except (ProcessLookupError, FileNotFoundError):
            continue  # Exited between two procfs reads.
    return processes, denied


def children_cpu():
    stats = resource.getrusage(resource.RUSAGE_CHILDREN)
    return stats.ru_utime + stats.ru_stime


def monitor(command):
    """Run a caller-provided simulation command without a shell. Never save its arguments."""
    cpu_before = children_cpu()
    t0 = time.monotonic_ns()
    rows = []
    with subprocess.Popen(command) as child:
        while True:
            processes, denied = sample_tree(child.pid)
            rows.append(dict(elapsed_s=(time.monotonic_ns()-t0)/1e9, processes=processes,
                             denied=denied,
                             rss_bytes=sum(p["rss_bytes"] for p in processes),
                             fds=sum(p["fds"] for p in processes if p["fds"] is not None)))
            try:
                child.wait(timeout=1)
                break
            except subprocess.TimeoutExpired:
                continue
    elapsed = (time.monotonic_ns()-t0)/1e9
    cpu = children_cpu()-cpu_before
    # rchar/wchar include files, pipes and terminals. They are not network traffic counters.
    seen = {(p["pid"], p["born_ticks"]) for r in rows for p in r["processes"]}
    latest = {(p["pid"], p["born_ticks"]): p for r in rows for p in r["processes"] if p["rchar"] is not None}
    return dict(exit_code=child.returncode, wall_s=elapsed, cpu_s=cpu, average_cores=cpu/elapsed,
                peak_sampled_rss_bytes=max(r["rss_bytes"] for r in rows), tick_hz=os.sysconf("SC_CLK_TCK"),
                peak_sampled_fds=max(r["fds"] for r in rows), observed_processes=len(seen),
                denied_reads=sum((r["denied"] for r in rows), Counter()), io_processes=len(latest),
                sampled_rchar=sum(p["rchar"] for p in latest.values()),
                sampled_wchar=sum(p["wchar"] for p in latest.values()), samples=rows)


def timing(intervals):
    import numpy as np
    if not intervals or any(type(v) is not int or v <= 0 for v in intervals):
        raise ValueError("expected positive nanosecond intervals")
    array = np.asarray(intervals, dtype=float)/1e6
    values = np.percentile(array, [0, 50, 95, 99, 100]).tolist()
    return dict(count=len(intervals), mean_ms=float(array.mean()),
                **dict(zip(("min_ms", "p50_ms", "p95_ms", "p99_ms", "max_ms"), values)))


def traffic(bus):
    """Count bytes actually recorded on each modeled link, including startup and stop frames."""
    sizes, frames = Counter(), Counter()

    def add(link, payload, length):
        if not isinstance(payload, str) or len(payload) != 2*length or len(bytes.fromhex(payload)) != length:
            raise ValueError(f"malformed {link} payload")
        sizes[link] += length
        frames[link] += 1

    for line in bus:
        record = json.loads(line)
        op = record["op"]
        for frame in record.get("if12", []):
            add("if12_to_host" if op == "report" else "if12_to_mcu", frame, 64)
        for frame in record.get("tx", {}).values():
            add("go_commands", frame, 17)
        if op == "reply":
            add("go_replies", record["args"][-1], 16)
    if not frames:
        raise ValueError("no recorded IF-12 or GO payloads")
    return dict(payload_bytes=dict(sizes), frames=dict(frames))


def trial(folder):
    """Read timings and wire payloads. Acceptance still requires the independent replay."""
    import numpy as np
    intervals, moving, gaps = [], [], []
    previous, applied = None, None
    with (folder/"ticks.jsonl").open() as ticks:
        for index, line in enumerate(ticks, 1):
            row = json.loads(line)
            ns = row["window_ns"]
            if type(row["step"]) is not int or row["step"] != index or type(ns) is not int or ns <= 0:
                raise ValueError("invalid step or host clock")
            if previous is not None:
                if previous >= ns:
                    raise ValueError("host clock did not advance")
                delta = ns-previous
                intervals.append(delta)
                if applied:
                    moving.append(delta)
                if delta >= 40_000_000:
                    gaps.append(dict(step=index, gap_ms=delta/1e6, previous_motion_command=applied))
            previous = ns
            applied = any(row["applied"]) if "applied" in row else None
    with gzip.open(folder/"bus.jsonl.gz") as stream:
        wire = traffic(stream)
    physics = None
    if (folder/"physics.npz").is_file():
        with np.load(folder/"physics.npz", allow_pickle=False) as archive:
            clock = archive["us"]
            if clock.ndim != 1 or clock.dtype.kind != "i" or not len(clock) or np.any(clock[1:] <= clock[:-1]):
                raise ValueError("invalid simulated physics clock")
            physics = dict(first_us=int(clock[0]), last_us=int(clock[-1]), samples=len(clock),
                           deliveries=len(archive["deliveries"]))
    return dict(nominal_period_ms=20, physics=physics,
                host_interval=dict(timing(intervals), at_least_two_periods=len(gaps), gaps=gaps),
                after_nonzero_command=timing(moving) if moving else None,
                **wire)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--trial", type=Path, help="read one completed trial instead of launching a SIM command")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if bool(command) == bool(args.trial):
        parser.error("specify either --trial PATH or -- COMMAND...")
    if args.out.exists() or not args.out.parent.is_dir():
        parser.error("provide a new output file in an existing folder")
    report = trial(args.trial) if args.trial else monitor(command)
    with args.out.open("x") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    code = report.get("exit_code", 0)
    return code if code >= 0 else 128-code


if __name__ == "__main__":
    sys.exit(main())

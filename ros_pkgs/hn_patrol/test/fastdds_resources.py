# SPDX-License-Identifier: Apache-2.0
"""M18 Linux SIM process accounting. No ROS callbacks or recursive child totals.

The host includes this sampler. Measurements within one sweep are sequential.
User + kernel time excludes waited-for children. One mean CPU core means 100%
of one logical CPU. RSS may double-count shared pages. PSS apportions them.
"""
import os
from pathlib import Path
import threading
from time import monotonic_ns


SECOND = 1_000_000_000


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _stat(raw, pid):
    # comm may contain spaces, newlines and ')'. The first field after it is 3.
    head, _, tail = raw.rpartition(b") ")
    f = tail.split()
    _require(head.startswith(f"{pid} (".encode()) and len(f) >= 22 and f[0] not in (b"Z", b"X", b"x"),
             f"invalid or exited process {pid}")
    return dict(pid=pid, ppid=int(f[1]), user_ticks=int(f[11]), system_ticks=int(f[12]),
                threads=int(f[17]), start_ticks=int(f[19]), rss_pages=int(f[21]))


def _read(pid):
    base = Path("/proc") / str(pid)
    before = _stat((base / "stat").read_bytes(), pid)
    try:
        lines = (base / "smaps_rollup").read_bytes().splitlines()
    except (PermissionError, FileNotFoundError):
        # Some kernels disable smaps. Always recheck identity even in that case.
        pss = None
    else:
        fields = [line.split() for line in lines if line.startswith(b"Pss:")]
        _require(len(fields) == 1 and fields[0][2:] == [b"kB"], "invalid smaps_rollup PSS")
        pss = int(fields[0][1])  # Linux /proc kB is 1024 bytes.
    after = _stat((base / "stat").read_bytes(), pid)
    _require(before["start_ticks"] == after["start_ticks"], f"PID {pid} reused during read")
    return dict(after, at_ns=monotonic_ns(), pss_kib=pss)


class Monitor:
    """Single-use sampler. Both boundary sweeps run with the same worker alive."""

    def __init__(self, processes):
        self._children = dict(processes)
        pids = dict(host=os.getpid())
        pids.update({name: proc.pid for name, proc in processes.items()})
        _require("host" not in processes and len(set(pids.values())) == len(pids), "duplicate process")
        self._data = dict(pids=pids, ticks_per_second=os.sysconf("SC_CLK_TCK"),
                          page_bytes=os.sysconf("SC_PAGE_SIZE"), samples=[])
        self._ready, self._done = threading.Event(), threading.Event()
        self._thread = threading.Thread(name="m18-proc", target=self._run, daemon=True)
        self._error = None

    def _sweep(self, phase):
        begin, rows = monotonic_ns(), {}
        for name, pid in self._data["pids"].items():
            if name != "host" and self._children[name].poll() is not None:
                raise RuntimeError(f"{name} exited before {phase} sample")
            rows[name] = _read(pid)
        self._data["samples"].append(dict(phase=phase, begin_ns=begin, end_ns=monotonic_ns(), processes=rows))
        return begin

    def _run(self):
        try:
            due = self._sweep("start") + SECOND
            self._ready.set()
            while not self._done.wait(max(0, due-monotonic_ns()) / SECOND):
                self._sweep("periodic")
                due += SECOND
            self._sweep("stop")
        except Exception as exc:
            self._error = exc
            self._ready.set()

    def _check(self):
        if self._error is not None:
            self._thread.join()
            raise RuntimeError("incomplete SIM process sample") from self._error

    def start(self):
        self._thread.start()
        self._ready.wait()
        self._check()
        self._data["started_ns"] = monotonic_ns()

    def stop(self):
        if "started_ns" not in self._data or self._done.is_set():
            raise RuntimeError("expected one active monitor")
        self._data["stopped_ns"] = monotonic_ns()
        self._done.set()
        self._thread.join()
        self._check()
        summarize(self._data)
        return self._data


def summarize(evidence):
    """Verify the saved samples without access to the original /proc or clock."""
    def integer(value, minimum=1):
        return type(value) is int and value >= minimum

    data = evidence
    hz, page = data["ticks_per_second"], data["page_bytes"]
    start, stop = data["started_ns"], data["stopped_ns"]
    samples, pids = data["samples"], data["pids"]
    _require(integer(hz) and integer(page) and page & (page-1) == 0 and page >= 1024
             and integer(start) and integer(stop) and stop > start, "invalid units or mission interval")
    _require("host" in pids and all(name and integer(pid) for name, pid in pids.items())
             and len(set(pids.values())) == len(pids), "invalid PID manifest")
    _require(len(samples) >= 2 and samples[0]["end_ns"] <= start and samples[-1]["begin_ns"] >= stop,
             "missing mission boundary")
    prior, by_name = None, {name: [] for name in sorted(pids)}
    for i, sample in enumerate(samples):
        begin, end, rows = sample["begin_ns"], sample["end_ns"], sample["processes"]
        phase = "start" if not i else "stop" if i == len(samples)-1 else "periodic"
        _require(sample["phase"] == phase and rows.keys() == pids.keys(), "incomplete process sweep")
        _require(integer(begin) and integer(end) and begin <= end and
                 (prior is None or (prior["end_ns"] <= begin and begin-prior["begin_ns"] < 2*SECOND)),
                 "unordered or missing sweep")
        due = samples[0]["begin_ns"] + i*SECOND
        _require((phase != "periodic" or due <= begin < due+SECOND)
                 and (phase != "stop" or stop <= due+SECOND//2), "missing or off-schedule sweep")
        for name, pid in pids.items():
            row, series = rows[name], by_name[name]
            _require(row["pid"] == pid and (name == "host" or row["ppid"] == pids["host"])
                     and integer(row["start_ticks"], 0) and integer(row["threads"])
                     and integer(row["at_ns"]) and begin <= row["at_ns"] <= end
                     and all(integer(row[k], 0) for k in ("user_ticks", "system_ticks", "rss_pages"))
                     and (row["pss_kib"] is None or integer(row["pss_kib"], 0)), f"invalid sample for {name}")
            if series:
                old = series[-1]
                _require(row["start_ticks"] == old["start_ticks"] and row["at_ns"] > old["at_ns"]
                         and all(row[k] >= old[k] for k in ("user_ticks", "system_ticks")),
                         f"PID reuse or regressing counters for {name}")
            series.append(row)
        prior = sample

    def stats(group):
        seconds = cores = 0.
        for series in group:
            first, last = series[0], series[-1]
            cpu = sum(last[k]-first[k] for k in ("user_ticks", "system_ticks")) / hz
            seconds += cpu
            cores += cpu * SECOND / (last["at_ns"]-first["at_ns"])

        def peak(key):
            return max(sum(r[key] for r in rows) for rows in zip(*group))

        pss = all(r["pss_kib"] is not None for series in group for r in series)
        return dict(cpu_seconds=seconds, mean_cpu_cores=cores, peak_threads=peak("threads"),
                    peak_rss_mib=peak("rss_pages") * page / 2**20,
                    peak_pss_mib=peak("pss_kib") / 1024 if pss else None)

    return dict(duration_s=(stop-start)/SECOND, samples=len(samples),
                processes={name: stats([series]) for name, series in by_name.items()},
                total=stats(list(by_name.values())))

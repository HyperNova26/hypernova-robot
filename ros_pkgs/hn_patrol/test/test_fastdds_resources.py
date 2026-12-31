# SPDX-License-Identifier: Apache-2.0
"""Linux process accounting and offline evidence checks. No ROS graph."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading

import pytest

from fastdds_resources import Monitor, SECOND, _read, _stat, summarize


def evidence():
    scans = []
    for i, phase in enumerate(("start", "periodic", "stop")):
        begin = (i+1) * SECOND
        host = dict(pid=15, ppid=1, start_ticks=221, at_ns=begin+1, user_ticks=100+i*110,
                    system_ticks=42+i*10, threads=2+i, rss_pages=512-i*128, pss_kib=1024-i*128)
        guard = dict(pid=45, ppid=15, start_ticks=243, at_ns=begin+3, user_ticks=i*20,
                     system_ticks=i*5, threads=4-i, rss_pages=256+i*128, pss_kib=512+i*128)
        scans.append(dict(phase=phase, begin_ns=begin, end_ns=begin+10, processes=dict(host=host, guard_nav=guard)))
    return dict(ticks_per_second=100, page_bytes=4096, pids=dict(host=15, guard_nav=45),
                started_ns=SECOND+30, stopped_ns=3*SECOND-10, samples=scans)


def test_units_user_plus_kernel_and_simultaneous_memory_peaks():
    record = evidence()
    stats = summarize(record)
    assert stats == summarize(json.loads(json.dumps(record, sort_keys=True)))
    assert stats["samples"] == 3 and stats["duration_s"] == pytest.approx(2.)
    assert stats["processes"]["host"]["mean_cpu_cores"] == 1.2
    assert stats["processes"]["guard_nav"]["cpu_seconds"] == .5
    assert stats["total"] == dict(cpu_seconds=2.9, mean_cpu_cores=1.45, peak_rss_mib=3.,
                                  peak_pss_mib=1.5, peak_threads=6)
    record["samples"][1]["processes"]["host"]["pss_kib"] = None
    partial = summarize(record)
    assert partial["total"]["peak_pss_mib"] is None
    assert partial["processes"]["guard_nav"]["peak_pss_mib"] == .75


@pytest.mark.parametrize("error", ["missing", "reused", "exited", "counter", "swapped", "reparented", "duplicate",
                                   "early", "end", "first", "clock", "units", "threads", "rss", "pss", "pid"])
def test_invalid_accounting_never_yields_a_summary(error):
    data = evidence()
    frames = data["samples"]
    rows = frames[1]["processes"]
    if error == "missing":
        frames.pop(1)
    elif error == "reused":
        rows["guard_nav"]["start_ticks"] += 1
    elif error == "exited":
        del rows["guard_nav"]
    elif error == "counter":
        rows["host"]["system_ticks"] = 0
    elif error == "swapped":
        rows["guard_nav"], rows["host"] = rows["host"], rows["guard_nav"]
    elif error == "reparented":
        rows["guard_nav"]["ppid"] = 1
    elif error == "duplicate":
        data["pids"]["guard_nav"] = 15
    elif error == "early":
        data["started_ns"] = SECOND
    elif error == "end":
        frames.pop()
    elif error == "first":
        frames.pop(0)
    elif error == "clock":
        rows["host"]["at_ns"] = 1
    elif error == "units":
        data["page_bytes"] = 4000
    else:
        key = dict(threads="threads", rss="rss_pages", pss="pss_kib", pid="pid")[error]
        rows["host"][key] = -1
    with pytest.raises(ValueError):
        summarize(data)


def test_proc_fields_exclude_children_and_handle_unusual_comm():
    raw = b"13 (node ) name\n worker) R " + b" ".join(str(i).encode() for i in range(4, 30))
    assert _stat(raw, 13) == dict(pid=13, ppid=4, user_ticks=14, system_ticks=15,
                                  threads=20, start_ticks=22, rss_pages=24)
    with pytest.raises(ValueError):
        _stat(raw.replace(b") R ", b") Z "), 13)


def test_smaps_permissions_do_not_hide_missing_process(monkeypatch):
    original = Path.read_bytes

    def restricted(path):
        if path.name == "smaps_rollup":
            raise PermissionError
        return original(path)

    monkeypatch.setattr(Path, "read_bytes", restricted)
    assert _read(os.getpid())["pss_kib"] is None
    with pytest.raises(FileNotFoundError):
        _read(999_999_999)


def test_live_boundaries_and_worker_cleanup():
    with subprocess.Popen([sys.executable, "-B", "-c", "input()"], stdin=subprocess.PIPE) as child:
        monitor = Monitor({"child": child})
        monitor.start()
        assert monitor._thread.is_alive() and monitor._thread.daemon
        record = monitor.stop()
        assert not monitor._thread.is_alive()
        child.communicate(b"done\n", timeout=3)
    assert record["pids"] == dict(host=os.getpid(), child=child.pid)
    assert summarize(record)["total"]["peak_threads"] >= 3
    with pytest.raises(RuntimeError):
        monitor.stop()


def test_child_exit_is_propagated_from_daemon():
    with subprocess.Popen([sys.executable, "-B", "-c", "input()"], stdin=subprocess.PIPE) as child:
        monitor = Monitor({"child": child})
        monitor.start()
        child.communicate(b"done\n", timeout=3)
        with pytest.raises(RuntimeError, match="incomplete SIM"):
            monitor.stop()
        assert monitor._thread not in threading.enumerate()

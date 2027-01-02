# SPDX-License-Identifier: Apache-2.0
"""Fast DDS scheduling evidence, deployment checks and Linux process accounting."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
from types import SimpleNamespace as Fields

import numpy as np
import pytest

import fastdds_audit as audit
from fastdds_resources import Monitor, SECOND, _read, _stat, summarize
import fastdds_trial as trial
import refine_audit
from test_contact_replay import MS, trial as refined_recording
from test_stand_evidence import save


def deployment(mode="sync", domain=30):
    env = dict(RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_FASTRTPS_PUBLICATION_MODE="SYNCHRONOUS" if mode == "sync" else "ASYNCHRONOUS",
               RMW_FASTRTPS_USE_QOS_FROM_XML="0", SKIP_DEFAULT_XML="1")
    return dict(mode=mode, domain=domain, rmw="rmw_fastrtps_cpp", environment=env, affinity=[0, 2],
                publishers={t: dict(owner=p, reliability="RELIABLE", durability="VOLATILE")
                            for t, p in trial.TOPICS.items()},
                libraries={p: ["libfastrtps.so.2.14.0", "librmw_fastrtps_cpp.so"] for p in trial.PROCESSES})


@pytest.mark.parametrize("key", [*trial.OVERRIDES, *deployment()["environment"], "ROS_DOMAIN_ID"])
def test_no_external_configuration_or_inherited_discovery(key):
    env = dict(deployment()["environment"], ROS_DOMAIN_ID="30")
    assert trial.check_environment("sync", env) == deployment()["environment"]
    env[key] = "0" if key == "ROS_DOMAIN_ID" else "changed"
    with pytest.raises(ValueError):
        trial.check_environment("sync", env)


@pytest.mark.parametrize("fault", ["mode", "domain", "rmw", "xml", "owner", "reliability", "durability",
                                   "missing", "process", "mixed", "affinity", "duplicate", "empty"])
def test_runtime_requires_original_graph_and_middleware(fault):
    info = deployment("async")
    assert audit.runtime(info)["mode"] == "async"
    if fault in ("mode", "rmw"):
        info[fault] = "unknown"
    elif fault == "domain":
        info["domain"] = True
    elif fault == "xml":
        info["environment"]["SKIP_DEFAULT_XML"] = "0"
    elif fault in ("owner", "reliability", "durability"):
        info["publishers"]["/sim/m5/decision"][fault] = "other"
    elif fault == "missing":
        del info["publishers"]["/sim/guard/diagnostics"]
    elif fault == "process":
        del info["libraries"]["controller_server"]
    elif fault == "mixed":
        info["libraries"]["guard_nav"][0] = "libfastrtps.so.2.13"
    else:
        info["affinity"] = {"empty": [], "duplicate": [1, 1], "affinity": [-1]}[fault]
    with pytest.raises(ValueError):
        audit.runtime(info)


@pytest.mark.parametrize("fault", [None, "namespace", "two_writers", "rmw", "missing_library", "missing_node",
                                   "mixed_build", "qos"])
def test_capture_with_synthetic_endpoints_only(monkeypatch, fault):
    info = deployment()
    env = dict(info["environment"], ROS_DOMAIN_ID="30")
    monkeypatch.setattr(trial, "os", Fields(environ=env, getpid=lambda: 1, sched_getaffinity=lambda _: {2, 0}))
    rmw = "other" if fault == "rmw" else info["rmw"]
    monkeypatch.setitem(sys.modules, "rclpy.utilities", Fields(get_rmw_implementation_identifier=lambda: rmw))
    libs = info["libraries"]["host"]
    if fault == "missing_library":
        libs = libs[:1]
    def maps(path):
        text = "\n".join("/lib/"+name for name in libs)
        return text.replace("2.14.0", "2.14.1") if fault == "mixed_build" and path.parent.name == "2" else text

    monkeypatch.setattr(Path, "read_text", maps)

    def writers(topic):
        qos = Fields(reliability=Fields(name="RELIABLE"), durability=Fields(name="VOLATILE"))
        if fault == "qos":
            qos.durability.name = "TRANSIENT_LOCAL"
        return [Fields(node_name=trial.TOPICS[topic], node_namespace="/bad" if fault == "namespace" else "/",
                       qos_profile=qos)] * (2 if fault == "two_writers" else 1)

    children = {k: Fields(pid=i) for i, k in enumerate(sorted(trial.PROCESSES-{"host"}), 2)}
    if fault == "missing_node":
        children.pop("guard_nav")
    world = Fields(node=Fields(get_publishers_info_by_topic=writers), procs=children)
    if fault:
        with pytest.raises(RuntimeError):
            trial.capture("sync", world)
    else:
        assert trial.capture("sync", world) == info


@pytest.mark.parametrize("bad", [None, "inactive", "before_issue", "before_receipt", "work", "poll", "tick", "nan"])
def test_receive_and_post_queue_ages_are_distinct(bad):
    now = np.arange(1, 4) * 20*MS
    a = dict(tick_ns=now, entered_ns=now+MS, done_ns=now+4*MS,
             service_start_ns=now+20*MS, service_end_ns=now+20*MS+250_000)
    packets = [dict(active=True, issued_ms=20, received_ns=20*MS+ns, delivery_ns=40*MS+ns)
               for ns in (200_000, 600_000)]
    if bad == "before_issue":
        packets[0]["received_ns"] = 20*MS-1
    elif bad == "before_receipt":
        packets[0]["delivery_ns"] = 20*MS
    elif bad == "inactive":
        packets = []
    elif bad == "work":
        a["done_ns"][1] = a["entered_ns"][1]-1
    elif bad == "poll":
        a["service_end_ns"][1] = a["service_start_ns"][1]-1
    elif bad == "tick":
        a["tick_ns"][1] = a["tick_ns"][0]-1
    elif bad == "nan":
        packets[1]["delivery_ns"] = float("nan")
    result = dict(robustness=dict(decisions=[dict(active=False), *packets]))
    if bad:
        with pytest.raises(ValueError):
            audit.timing(result, a)
        return
    t = audit.timing(result, a)
    assert t["active_decisions"] == 2
    assert t["receive_age_ms"] == pytest.approx(dict(p50=.4, p99=.596, max=.6))
    assert t["delivery_age_ms"]["p50"] == pytest.approx(20.4)
    assert (t["control_work_ms"]["max"], t["service_ms"]["p99"], t["tick_ms"]["max"]) == (3., .25, 20.)


def ledger(start):
    pids = {k: n for n, k in enumerate(sorted(trial.PROCESSES), 10)}
    scans = []
    for k in range(6):
        edge = start+k*SECOND
        rows = {name: dict(pid=pid, ppid=pids["host"] if name != "host" else 1, start_ticks=10,
                           at_ns=edge+pid, user_ticks=4*k, system_ticks=k, threads=2, rss_pages=256, pss_kib=512)
                for name, pid in pids.items()}
        scans.append(dict(phase="start" if not k else "stop" if k == 5 else "periodic",
                          begin_ns=edge, end_ns=edge+100, processes=rows))
    return dict(ticks_per_second=100, page_bytes=4096, started_ns=start+MS, stopped_ns=start+5*SECOND-MS,
                pids=pids, samples=scans)


def recording(root, index):
    path, r, a, mission = refined_recording(root / str(index), str(index), .01*(index+1))
    r["fastdds"] = deployment(("sync", "async", "async", "sync")[index], 30+index)
    # Move every host timestamp together. Simulation times are local to each run.
    delta = index * 6000
    for key in ("tick_ns", "entered_ns", "done_ns", "service_start_ns", "service_end_ns"):
        a[key] += delta * MS
    a["source_ms"] += delta
    a["lease_ms"] += delta
    r["robustness"]["start_ns"] += delta * MS
    for d in r["robustness"]["decisions"]:
        for key in ("issued_ms", "expires_ms"):
            d[key] += delta
        for key in ("received_ns", "due_ns", "delivery_ns"):
            d[key] += delta * MS
    save(path, r, a, mission)
    data = ledger((delta+900)*MS)
    (path/"resources.json").write_text(json.dumps(data))
    return path, r, a, mission, data


def test_full_audit_requires_fastdds_pairs_and_rechecks_m17(tmp_path):
    paths = [recording(tmp_path, i)[0] for i in range(4)]
    report = audit.summarize(paths, "delay20")
    assert report["passed"] and report["repeat_passed"] and report["comparable"], report["runs"]
    assert report["counts"] == {"succeeded": 4} and not report["overlap"]
    assert not report["hardware_approved"] and not report["policy_approved"]
    assert report["median_by_mode"]["sync"]["cpu_cores"] == pytest.approx(.55)
    assert report["median_by_mode"]["async"]["peak_threads"] == 22
    assert report["median_by_mode"]["sync"]["receive_p99_ms"] == 0
    assert all(r["latency"]["delivery_age_ms"]["max"] == 20 for r in report["runs"])
    assert not refine_audit.summarize(paths[:2], "delay20")["passed"]
    assert audit.summarize([paths[0], paths[0]], "delay20")["counts"]["duplicate"] == 1
    assert not audit.summarize([paths[0], tmp_path/"missing"], "delay20")["passed"]


@pytest.mark.parametrize("issue", ["old", "qos", "pid", "role", "late", "early", "resources", "failed",
                                   "yaw", "service", "expired"])
def test_altered_or_failed_recording_cannot_pass_as_a_pair(tmp_path, issue):
    first = recording(tmp_path, 0)[0]
    path, r, a, mission, data = recording(tmp_path, 1)
    if issue == "old":
        del r["fastdds"]
    elif issue == "qos":
        r["fastdds"]["publishers"]["/cmd_vel"]["reliability"] = "BEST_EFFORT"
    elif issue == "pid":
        data["samples"][2]["processes"]["guard_nav"]["start_ticks"] += 1
    elif issue == "role":
        del data["pids"]["guard_monitor"]
    elif issue == "late":
        data["started_ns"] = int(a["tick_ns"][0])+1
    elif issue == "early":
        data["stopped_ns"] = int(a["service_end_ns"][-1])-1
    elif issue == "failed":
        r.update(passed=False, last_reason="STATE_STALE")
    elif issue == "yaw":
        a["quat"][:] = [1., 0., 0., 0.]
    elif issue == "service":
        a["service_polls"][1] = 0
    elif issue == "expired":
        r["robustness"]["decisions"][-1]["expires_ms"] += 1
    save(path, r, a, mission)
    if issue == "resources":
        (path/"resources.json").unlink()
    else:
        (path/"resources.json").write_text(json.dumps(data))
    batch = audit.summarize([first, path], "delay20")
    assert not batch["passed"] and not batch["repeat_passed"] and not batch["comparable"]
    assert "median_by_mode" not in batch and batch["runs"][0]["passed"]
    row = batch["runs"][1]
    if issue in ("failed", "yaw"):
        assert row["status"] == "failed" and "resources" in row
    else:
        assert row["status"] == "invalid"


def batch(n=4):
    rows = []
    for i, value in enumerate((2., 40., 80., 8., 13., 150., 1., 23., 7., 8.)[:n]):
        info = audit.runtime(deployment(("sync", "async", "async", "sync")[i % 4], 10+i))
        latency = {key: dict(p99=value) for key in ("receive_age_ms", "tick_ms", "control_work_ms", "service_ms")}
        latency.update(first_ns=(2*i+1)*SECOND, last_ns=(2*i+2)*SECOND)
        total = dict(mean_cpu_cores=value/100, peak_rss_mib=value+10, peak_pss_mib=value, peak_threads=12)
        samples = dict(total=total, begin_ns=latency["first_ns"]-MS, end_ns=latency["last_ns"]+MS)
        rows.append(dict(passed=True, status="succeeded", fastdds=info, latency=latency, resources=samples))
    return dict(runs=rows, errors=[])


@pytest.mark.parametrize("n", [0, 1, 2, 3, 4, 6, 8, 10])
def test_one_pair_is_functional_and_only_two_to_four_pairs_establish_repeatability(n):
    result = audit.verdict(batch(n))
    assert result["passed"] is (n in (2, 4, 6, 8))
    assert result["repeat_passed"] is result["comparable"] is (n in (4, 6, 8))
    assert ("median_by_mode" in result) is result["comparable"]


@pytest.mark.parametrize("issue", ["order", "domain", "build", "workload", "failed", "overlap", "cpu"])
def test_performance_requires_serial_runs_on_matching_cpus_and_the_same_build(issue):
    record = batch()
    rows = record["runs"]
    if issue == "order":
        rows[2]["fastdds"]["mode"] = "sync"
    elif issue == "domain":
        rows[-1]["fastdds"]["domain"] = rows[0]["fastdds"]["domain"]
    elif issue == "build":
        rows[2]["fastdds"]["libraries"][0] = "libfastrtps.so.2.13"
    elif issue == "workload":
        record["errors"].append("mixed conditions")
    elif issue == "failed":
        rows[2].update(status="held", passed=False)
    elif issue == "overlap":
        rows[1]["latency"]["first_ns"] = rows[0]["latency"]["last_ns"]-1
    else:
        rows[-1]["fastdds"]["affinity"] = [0, 1]
    result = audit.verdict(record)
    assert result["passed"] is result["repeat_passed"] is (issue in ("overlap", "cpu"))
    assert result["overlap"] is (issue == "overlap") and result["same_cpu_set"] is (issue != "cpu")
    assert not result["comparable"] and "median_by_mode" not in result


def test_resource_sweeps_must_be_disjoint_even_when_missions_are_sequential():
    record = batch()
    record["runs"][0]["resources"]["end_ns"] = record["runs"][1]["latency"]["first_ns"]
    result = audit.verdict(record)
    assert result["overlap"] and not result["comparable"] and "median_by_mode" not in result


def test_medians_are_per_mode_and_missing_pss_never_becomes_zero():
    pairwise = audit.verdict(batch(4))["median_by_mode"]
    assert pairwise["sync"]["receive_p99_ms"] == 5 and pairwise["async"]["receive_p99_ms"] == 60
    record = batch(6)
    record["runs"][1]["resources"]["total"]["peak_pss_mib"] = None
    medians = audit.verdict(record)["median_by_mode"]
    # sync [2, 8, 13] and async [40, 80, 150] expose pooling and mean/median mistakes.
    assert medians["sync"]["cpu_cores"] == .08 and medians["async"]["cpu_cores"] == .8
    assert medians["sync"]["peak_pss_mib"] == 8 and medians["async"]["peak_pss_mib"] is None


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

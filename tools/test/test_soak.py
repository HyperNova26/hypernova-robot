# SPDX-License-Identifier: Apache-2.0
"""Replay and measurement tests. No daemon, socket, simulator assets or board required."""
import gzip
import json
import subprocess
import sys

import numpy as np
import pytest

from hn_sim.scenarios import device, soak, soak_monitor
from hn_sim.scenarios.soak_audit import assess


def test_sample_cadence_restarts_with_first_observation():
    sensor = device.Sensors()
    for start in (1_000_000, 3_040_000):
        sensor.reset()
        scans = [sensor.read(start+i*20_000).scans for i in range(50)]
        assert scans[:6] == [1, 0, 0, 1, 0, 1]
        assert sum(scans) == 20


@pytest.mark.parametrize("seconds, paced", [(0, False), (True, True), (1, 1), (86401, False)])
def test_bad_duration_fails_before_starting_process(seconds, paced):
    with pytest.raises(RuntimeError, match="duration"):
        soak.verify(None, seconds, paced, None)


def test_monitored_child_preserves_exit_code_and_does_not_log_arguments(tmp_path):
    out = tmp_path/"measure.json"
    command = [sys.executable, "-B", soak_monitor.__file__, "--out", out, "--", sys.executable, "-B", "-c",
               "import time; time.sleep(.05); raise SystemExit(7)", "never-include-this-argument"]
    assert subprocess.run(command).returncode == 7
    assert "never-include-this-argument" not in out.read_text()
    report = json.loads(out.read_text())
    assert report["exit_code"] == 7 and report["wall_s"] > 0
    assert report["average_cores"] >= 0 and report["samples"]


@pytest.mark.parametrize("leaf", ["io", "fd", "children"])
def test_denied_proc_counter_is_reported_without_losing_child_status(monkeypatch, leaf):
    def restrict(reader):
        def read(path, *args, **kwargs):
            if getattr(path, "name", None) == leaf:
                raise PermissionError("simulated procfs denial")
            return reader(path, *args, **kwargs)
        return read

    monkeypatch.setattr(soak_monitor.Path, "read_text", restrict(soak_monitor.Path.read_text))
    monkeypatch.setattr(soak_monitor.os, "listdir", restrict(soak_monitor.os.listdir))
    report = soak_monitor.monitor([sys.executable, "-B", "-c", "import time; time.sleep(.05); exit(7)"])
    assert report["exit_code"] == 7 and report["denied_reads"][leaf] > 0
    proc = report["samples"][0]["processes"][0]
    assert proc["born_ticks"] > 0
    if leaf == "io":
        assert proc["rchar"] is proc["wchar"] is None and report["io_processes"] == 0
    if leaf == "fd":
        assert proc["fds"] is None


def test_recorded_control_period_and_bidirectional_frame_sizes(tmp_path):
    ticks = tmp_path/"ticks.jsonl"
    rows = [dict(step=i+1, window_ns=(v+1)*1_000_000) for i, v in enumerate((0, 20, 60))]
    rows[0]["applied"], rows[1]["applied"] = [.1, 0., 0.], [0., 0., 0.]
    np.savez(tmp_path/"physics.npz", us=[1, 2, 3], deliveries=[0])
    ticks.write_text("".join(json.dumps(r)+"\n" for r in rows))
    with gzip.open(tmp_path/"bus.jsonl.gz", "wt") as stream:
        for event in (dict(op="begin", if12=["00"*64]*4), dict(op="report", if12=["aa"*64]*5),
                      dict(op="send", tx={"0": "ee"*17}), dict(op="reply", args=[0, "00"*16])):
            stream.write(json.dumps(event)+"\n")
    result = soak_monitor.trial(tmp_path)
    assert result["payload_bytes"] == dict(if12_to_mcu=256, if12_to_host=320, go_commands=17, go_replies=16)
    assert result["host_interval"]["p50_ms"] == 30 and result["host_interval"]["at_least_two_periods"] == 1
    assert result["after_nonzero_command"]["max_ms"] == 20 and result["physics"]["deliveries"] == 1
    assert result["host_interval"]["gaps"] == [dict(step=3, gap_ms=40., previous_motion_command=False)]
    np.savez(tmp_path/"physics.npz", us=[1, 3, 2], deliveries=[0])
    with pytest.raises(ValueError, match="physics clock"):
        soak_monitor.trial(tmp_path)
    ticks.write_text(json.dumps(rows[0])+"\n"+json.dumps(dict(rows[0], step=2)))
    with pytest.raises(ValueError, match="did not advance"):
        soak_monitor.trial(tmp_path)


@pytest.mark.parametrize("event", [dict(op="send", tx={"0": "00"*16}), dict(op="reply", args=[0, "xx"*16]),
                                    dict(op="report", if12=["00"*63]), dict(op="tick")])
def test_no_credit_for_empty_or_malformed_traffic(event):
    with pytest.raises(ValueError):
        soak_monitor.traffic([json.dumps(event)])


@pytest.fixture
def run():
    measurement = dict(min=.2, p50=.3, p95=.4, p99=.5, max=.6)
    process = dict(host=dict(cpu_cores=.5, rss_bytes=4096, fds=5), mcu=dict(cpu_cores=.5, rss_bytes=4096, fds=3))
    window = dict(end_round=50, count=50, wall_s=1., missed_budgets=0, processes=process, work_ms=measurement,
                  interval_ms=dict(min=19., p50=20., p95=21., p99=21., max=22.))
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, checks_passed=True,
                restart_allowed=False, expired=True, stale_accepted=0, unapproved_tx=0, bridge_sha256="test",
                paced=True, rounds=50, period_us=20000, walking_rounds=37, confirmed_axes=600,
                simulation_s=1, wall_s=1., windows=[window], within_wall_budget=True,
                missed_budgets=0, max_work_ms=.6, process_average=process,
                initial={key: dict(p, cpu_s=0.) for key, p in process.items()},
                final={key: dict(p, cpu_s=.5) for key, p in process.items()},
                payload_bytes=dict(if12_commands=12800, if12_feedback=16000, go_commands=10200, go_replies=9600))


@pytest.mark.parametrize("damage", [dict(windows=[]), dict(expired=1), dict(unapproved_tx=False), dict(rounds=49),
                                   dict(paced=False), dict(bridge_sha256="other"), dict(hardware_approved=True),
                                   dict(missed_budgets=1), dict(wall_s=.1)])
def test_measurement_totals_do_not_hide_missing_coverage(run, damage):
    assert assess(run, True, "test")["payload_bytes"] == 48600
    run.update(damage)
    with pytest.raises(ValueError):
        assess(run, True, "test")


def test_preserve_late_round_even_when_all_axis_replies_match(run):
    run["windows"][0]["work_ms"]["max"] = run["max_work_ms"] = 21.
    with pytest.raises(ValueError, match="missed budget"):
        assess(run, True, "test")
    run["windows"][0]["missed_budgets"] = run["missed_budgets"] = 1
    run["within_wall_budget"] = False
    assert assess(run, True, "test")["missed_budgets"] == 1

# SPDX-License-Identifier: Apache-2.0
"""M19. Validate saved Fast DDS observations without importing ROS or sleeping."""
import json
import sys

import pytest

import decision_probe as probe
from decision_probe import MS


def recording(mode="sync"):
    env = dict(RMW_IMPLEMENTATION=probe.RMW, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_FASTRTPS_PUBLICATION_MODE=probe.MODES[mode], RMW_FASTRTPS_USE_QOS_FROM_XML="0",
               SKIP_DEFAULT_XML="1")
    report = dict(domain=51, mode=mode, rmw=probe.RMW, topic=probe.TOPIC, environment=env, isolated=True,
                  hardware_approved=False, depths=dict(history=10, latest=1), phases={})
    now = 1000*MS
    current, saved = {}, []
    for phase, sent in probe.PLAN.items():
        rows, packets = {}, []
        for run, seq in sent:
            packets.append(dict(run=run, seq=seq, issued_ms=now//MS, sent_ns=now, inactive_zero=True))
            now += 20*MS if phase == "burst" else MS
        if phase == "silent":
            now += 130*MS
        if phase == "burst":
            saved = packets[1:]
        for name in ("history", "latest"):
            begin = now
            events = packets
            if phase == "burst":
                events = [packets[0] if name == "history" else packets[-1]]
            elif phase == "drain" and name == "history":
                events = saved
            callbacks = []
            for packet in events:
                if phase in ("warmup", "burst", "drain", "recovery"):
                    current[name] = dict(received_ns=now+100, issued_ms=packet["issued_ms"], seq=packet["seq"])
                callbacks.append(dict(begin_ns=now, end_ns=now+200, packet=packet.copy(),
                                      received_ns=current[name]["received_ns"]))
                now += 1000
            now += MS
            safe = not (phase == "silent" or (phase == "burst" and name == "history"))
            rows[name] = dict(start_ns=begin, at_ns=now, polls=max(1, len(events)), callbacks=callbacks,
                              robot_ms=now//MS, diagnostics_ms=now//MS, accepted=current[name].copy(),
                              inactive_zero=True, stopped=safe, safe=safe, fault="" if safe else "STATE_STALE")
            now += MS
        report["phases"][phase] = dict(sent=packets, readers=rows)
    return report


@pytest.mark.parametrize("mode", ["sync", "async"])
def test_cli_verifies_each_reader_and_original_stamps(tmp_path, monkeypatch, capsys, mode):
    report = recording(mode)
    summary = probe.verify(report)
    assert summary["history"]["first_seq"] == 2 and summary["history"]["first_age_ms"] >= 120
    assert summary["latest"]["first_seq"] == 8 and summary["latest"]["first_age_ms"] < 120
    assert all(row["silent_age_ms"] >= 120 and row["recovered_seq"] == 9 for row in summary.values())
    report.update(summary=summary, passed=True)
    path = tmp_path / "evidence.json"
    path.write_text(json.dumps(report))
    monkeypatch.setattr(sys, "argv", ["probe", "--verify", str(path)])
    assert probe.main() == 0 and json.loads(capsys.readouterr().out) == summary
    report["summary"]["latest"]["first_seq"] = 7
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="verdict"):
        probe.main()


@pytest.mark.parametrize("fault", [
    "domain", "rmw", "mode", "active", "depth", "isolated", "gap", "send_time", "miss", "poll", "age",
    "reader", "begin", "receipt", "drain", "foreign", "duplicate", "older", "robot", "diag", "silence",
    "renew", "stopped", "unsafe", "no_recovery",
])
def test_refuses_unsubstantiated_queue_or_expiry(fault):
    r = recording()
    phases = r["phases"]
    burst = phases["burst"]
    row = burst["readers"]["latest"]
    silent = phases["silent"]["readers"]["history"]
    if fault == "domain":
        r["domain"] = 0
    elif fault == "rmw":
        r["rmw"] = "other"
    elif fault == "mode":
        r["mode"] = "async"
    elif fault == "active":
        burst["sent"][4]["inactive_zero"] = False
    elif fault == "depth":
        r["depths"]["latest"] = 10
    elif fault == "isolated":
        r["isolated"] = False
    elif fault == "gap":
        burst["sent"][1]["sent_ns"] -= 1
        burst["sent"][1]["issued_ms"] -= 1
    elif fault == "send_time":
        burst["sent"][0]["issued_ms"] += 1
    elif fault == "miss":
        row["callbacks"].clear()
    elif fault == "poll":
        row["polls"] += 1
    elif fault == "age":
        row["accepted"]["issued_ms"] -= 1
    elif fault == "reader":
        row["callbacks"][0]["packet"] = burst["sent"][0]
    elif fault == "begin":
        row["callbacks"][0]["begin_ns"] = row["start_ns"] - 1
    elif fault == "receipt":
        row["callbacks"][0]["received_ns"] = row["at_ns"]
    elif fault == "drain":
        phases["drain"]["readers"]["history"]["callbacks"].pop()
    elif fault in ("foreign", "duplicate", "older"):
        wrong = phases[fault]["readers"]["latest"]
        wrong["callbacks"][0]["received_ns"] = wrong["start_ns"]
    elif fault in ("robot", "diag"):
        silent["robot_ms" if fault == "robot" else "diagnostics_ms"] -= 120
    elif fault == "silence":
        silent["start_ns"] -= 20*MS
    elif fault == "renew":
        silent["accepted"]["received_ns"] = silent["at_ns"]
    elif fault == "stopped":
        silent["stopped"] = True
    elif fault == "unsafe":
        row["inactive_zero"] = False
    else:
        del phases["recovery"]
    with pytest.raises(ValueError):
        probe.verify(r)

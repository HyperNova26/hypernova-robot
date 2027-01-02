# SPDX-License-Identifier: Apache-2.0
"""Recheck state service and decision timing on synthetic Fast DDS traces."""
import json
import sys

import pytest

import decision_probe
from state_service_probe import MS, TICKS, TOPICS
import state_service_probe


def service_trace():
    out = dict(topics=TOPICS, profile=state_service_probe.PROFILE, hardware_approved=False, domain=87, discovery="LOCALHOST")
    previous, seq = 1000*MS, 0
    for mode in ("m16", "m17"):
        rows, stamps = [], {}
        for k in range(TICKS+2 + int(mode == "m17")):
            row = dict(callbacks=[], inactive_zero=True)
            tx = previous+MS
            if k <= TICKS:
                seq += 1
                issued_ms = tx//MS
                row["tx"] = dict(seq=seq, generated_ns=tx, **dict.fromkeys(TOPICS, tx+500))
                active = list(TOPICS)
            else:
                active = ["robot", "motion"] if mode == "m16" else []
            begin = previous + MS
            if 1 <= k <= TICKS:
                begin = tx + 20*MS
                if mode == "m16":
                    active = ["diagnostics"]
                row["service"] = dict(prior=0, polls=1 if mode == "m16" else 6, budget_hit=False,
                                      start_ns=begin, end_ns=begin+500_000)
            if k == TICKS+2:
                begin += 130*MS
            for i, source in enumerate(active):
                rx = begin + (i+1)*10_000
                stamps[source] = rx//MS if source == "robot" else issued_ms
                row["callbacks"].append(dict(source=source, seq=seq, received_ns=rx, end_ns=rx+100,
                                             stamp_ms=stamps[source]))
            previous = begin+600_000
            ages = {s: previous//MS-t for s, t in stamps.items()}
            fresh = max(ages.values()) < 120
            row.update(at_ns=previous, ages_ms=ages, safe=fresh, stopped=fresh, fault="" if fresh else "STATE_STALE")
            rows.append(row)
        out[mode] = dict(warmup=rows[0], ticks=rows[1:TICKS+1], drained=rows[TICKS+1])
    out["m17"]["silent"] = rows[-1]
    return out


def test_offline_verdict_and_m16_reference(tmp_path, monkeypatch, capsys):
    data = service_trace()
    summary = state_service_probe.verify(data)
    assert summary["m16"]["stale_ticks"] and not summary["m17"]["stale_ticks"]
    assert summary["m17"]["callbacks"] == dict.fromkeys(TOPICS, TICKS)
    data.update(summary=summary, passed=True)
    path = tmp_path / "state_service_probe.json"
    path.write_text(json.dumps(data))
    monkeypatch.setattr(sys, "argv", ["state_service_probe", "--verify", str(path)])
    assert state_service_probe.main() == 0 and json.loads(capsys.readouterr().out) == summary
    data["summary"]["m17"]["stale_ticks"] = [1]
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="verdict"):
        state_service_probe.main()


@pytest.mark.parametrize("bad", ["sequence", "receipt", "sender", "window", "poll", "ages",
                                 "active", "stopped", "missing", "silence", "stale"])
def test_reject_unsubstantiated_observations(bad):
    data = service_trace()
    rows = data["m17"]
    row = rows["ticks"][2]
    if bad == "sequence":
        row["callbacks"][0]["seq"] -= 1
    elif bad == "receipt":
        row["callbacks"][1]["stamp_ms"] -= 20
    elif bad == "sender":
        row["callbacks"][2]["stamp_ms"] += 1
    elif bad == "window":
        row["service"]["start_ns"] -= MS
    elif bad == "poll":
        row["service"]["polls"] = 4
    elif bad == "ages":
        row["ages_ms"]["diagnostics"] += 1
    elif bad == "active":
        row["inactive_zero"] = False
    elif bad == "stopped":
        row["stopped"] = False
    elif bad == "missing":
        rows["ticks"].pop()
    elif bad == "silence":
        rows["silent"]["at_ns"] -= 20*MS
    else:
        rows["silent"].update(safe=True, fault="")
    with pytest.raises(ValueError):
        state_service_probe.verify(data)


def decision_trace(mode="sync"):
    env = dict(RMW_IMPLEMENTATION=decision_probe.RMW, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_FASTRTPS_PUBLICATION_MODE=decision_probe.MODES[mode], RMW_FASTRTPS_USE_QOS_FROM_XML="0",
               SKIP_DEFAULT_XML="1")
    report = dict(domain=51, mode=mode, rmw=decision_probe.RMW, topic=decision_probe.TOPIC, environment=env, isolated=True,
                  hardware_approved=False, depths=dict(history=10, latest=1), phases={})
    now = 1000*decision_probe.MS
    current, saved = {}, []
    for phase, sent in decision_probe.PLAN.items():
        rows, packets = {}, []
        for run, seq in sent:
            packets.append(dict(run=run, seq=seq, issued_ms=now//decision_probe.MS, sent_ns=now, inactive_zero=True))
            now += 20*decision_probe.MS if phase == "burst" else decision_probe.MS
        if phase == "silent":
            now += 130*decision_probe.MS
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
            now += decision_probe.MS
            safe = not (phase == "silent" or (phase == "burst" and name == "history"))
            rows[name] = dict(start_ns=begin, at_ns=now, polls=max(1, len(events)), callbacks=callbacks,
                              robot_ms=now//decision_probe.MS, diagnostics_ms=now//decision_probe.MS, accepted=current[name].copy(),
                              inactive_zero=True, stopped=safe, safe=safe, fault="" if safe else "STATE_STALE")
            now += decision_probe.MS
        report["phases"][phase] = dict(sent=packets, readers=rows)
    return report


@pytest.mark.parametrize("mode", ["sync", "async"])
def test_cli_verifies_each_reader_and_original_stamps(tmp_path, monkeypatch, capsys, mode):
    report = decision_trace(mode)
    summary = decision_probe.verify(report)
    assert summary["history"]["first_seq"] == 2 and summary["history"]["first_age_ms"] >= 120
    assert summary["latest"]["first_seq"] == 8 and summary["latest"]["first_age_ms"] < 120
    assert all(row["silent_age_ms"] >= 120 and row["recovered_seq"] == 9 for row in summary.values())
    report.update(summary=summary, passed=True)
    path = tmp_path / "evidence.json"
    path.write_text(json.dumps(report))
    monkeypatch.setattr(sys, "argv", ["decision_probe", "--verify", str(path)])
    assert decision_probe.main() == 0 and json.loads(capsys.readouterr().out) == summary
    report["summary"]["latest"]["first_seq"] = 7
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="verdict"):
        decision_probe.main()


@pytest.mark.parametrize("fault", [
    "domain", "rmw", "mode", "active", "depth", "isolated", "gap", "send_time", "miss", "poll", "age",
    "reader", "begin", "receipt", "drain", "foreign", "duplicate", "older", "robot", "diag", "silence",
    "renew", "stopped", "unsafe", "no_recovery",
])
def test_refuses_unsubstantiated_queue_or_expiry(fault):
    r = decision_trace()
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
        silent["start_ns"] -= 20*decision_probe.MS
    elif fault == "renew":
        silent["accepted"]["received_ns"] = silent["at_ns"]
    elif fault == "stopped":
        silent["stopped"] = True
    elif fault == "unsafe":
        row["inactive_zero"] = False
    else:
        del phases["recovery"]
    with pytest.raises(ValueError):
        decision_probe.verify(r)

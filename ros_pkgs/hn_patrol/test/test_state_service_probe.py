# SPDX-License-Identifier: Apache-2.0
"""Recheck a synthetic clock trace without ROS, threads or wall-clock sleeps."""
import json
import sys

import pytest

import state_service_probe as probe
from state_service_probe import MS, TICKS, TOPICS


def recording():
    out = dict(topics=TOPICS, profile=probe.PROFILE, hardware_approved=False, domain=87, discovery="LOCALHOST")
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
    data = recording()
    summary = probe.verify(data)
    assert summary["m16"]["stale_ticks"] and not summary["m17"]["stale_ticks"]
    assert summary["m17"]["callbacks"] == dict.fromkeys(TOPICS, TICKS)
    data.update(summary=summary, passed=True)
    path = tmp_path / "probe.json"
    path.write_text(json.dumps(data))
    monkeypatch.setattr(sys, "argv", ["probe", "--verify", str(path)])
    assert probe.main() == 0 and json.loads(capsys.readouterr().out) == summary
    data["summary"]["m17"]["stale_ticks"] = [1]
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="verdict"):
        probe.main()


@pytest.mark.parametrize("bad", ["sequence", "receipt", "sender", "window", "poll", "ages",
                                 "active", "stopped", "missing", "silence", "stale"])
def test_reject_unsubstantiated_observations(bad):
    data = recording()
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
        probe.verify(data)

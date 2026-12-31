#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Independently reconstruct the M30 local trajectory and delivered GO frames."""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np

from m23_trial import BOARDS, load, sha
from m23_wire_audit import _command, _crc_ok, _feedback, _nearest, _targets, audit
from m23_world import PERIOD, require
from m30_power import check_power


def targets(anchor, velocity, rate, n, position):
    """Recompute from the last verified IF-12 group and raw motor speeds."""
    nominal = (100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500)
    lower = (-20, 55, -140, 20, 55, -140)

    def ramp(change, tick, duration):
        tick = min(duration, max(tick, 0))
        return _nearest(change * tick**2 * (3*duration - 2*tick) / duration**3)

    result = []
    for i, q in enumerate(anchor):
        rate[i] = int((rate[i]+velocity[i])/2)
        damping = int(max(-1000, min(1000, rate[i]))/25) if n and abs(rate[i]) > 55 else 0
        relief = min(120, max(0, 2*(position[i]-1110))) if n and i in (1, 4) else 0
        result.append(q + ramp(nominal[i]-q, n, 6) + ramp(lower[i%6], n-18, 45) - damping - relief)
    return result


def verify_local(rows, board, fault, trace):
    """Check local commands independently of the C implementation and policy."""
    hit, = (i for i, r in enumerate(rows) if r["op"] == "bus_off")
    trip = rows[hit]["us"]
    event = trip - 60
    supply = [r for r in rows if r["op"] == "supply"]
    require(len(supply) == 1 and supply[0]["ok"] and supply[0]["us"] == event, "missing power sample")
    host = [r for r in rows[:hit+1] if r["op"] != "supply"]
    prior = audit(host, board, "bus_off")
    command = [r for r in host if r["op"] == "begin"][-2]
    report = [r for r in host if r["op"] == "report"][-1]
    accepted = host[-1]["accepted"]
    require(command["args"][0] == report["confirmed"] == accepted-1 == prior["completed"]
            and command["us"] == event-PERIOD and report["valid"], "invalid support anchor")
    anchor = _targets(command, board)
    rate, velocity = [0]*12, [_nearest(v*1000) for v in report["dq"]]
    position = [_nearest(v*1000) for v in report["q"]]
    wire = trace["deliveries"]
    wire = iter(wire[wire["us"] >= trip])
    tail = rows[hit+1:]
    require(all(a["us"] <= b["us"] for a, b in zip(rows, rows[1:])), "clock reversal")
    for r in tail:
        require(r["stop"] == 13 and r["confirmed"] == accepted-1 and r["accepted"] == accepted
                and r["sent"] == 0x249 and not r["answered"] and not r.get("if12")
                and r["failed_slot"] == 255, "host state modified by local action")
        if r["op"] in ("send", "begin", "report"):
            require(not r["ok"] and not r.get("tx") and not r.get("valid"), "host authority recovered")
    traffic = iter(r for r in tail if r.get("tx") or r["op"] == "reply")
    count = 0

    def wave(op, t, axis, q, n=0, failure=""):
        row = next(traffic, {})
        require(row.get("op") == op and row["us"] == t and row["ok"] and
                set(row["tx"]) == {str(i) for i in range(axis, 12, 3)}, "unexpected dispatch")
        if op == "support":
            require(row["phase"] == (1 if n < 18 else 2 if n < 63 else 3) and row["local_active"]
                    and row["local_seq"] == accepted+n+1 and row["completed"] == n and
                    row["local_sent"] == (585, 1755, 4095)[axis] and
                    row["local_answered"] == (0, 585, 1755)[axis], "local round or phase")
        for i in range(axis, 12, 3):
            p = next(wire, None)
            tx = row["tx"][str(i)]
            _command(tx, i, op == "brake", q)
            require(p is not None and p["slot"] == i and p["us"] == t+43 and
                    p["tx"].decode() == tx, "simulated motor delivery")
            raw = bytes.fromhex(p["rx"].decode())
            require(_crc_ok(raw), "bad motor-side CRC")
            angle, speed, *_ = _feedback(raw, i, op == "brake")
            position[i], velocity[i] = _nearest(angle), _nearest(speed)
            if failure == "local_rail":
                continue
            reply = next(traffic, {})
            bad = failure == "local_crc" and i == 11
            if bad:
                raw = raw[:7] + bytes([raw[7]^1]) + raw[8:]
            require(reply.get("op") == "reply" and reply["us"] == t+100 and
                    reply["args"] == [i, raw.hex()] and bool(reply["ok"]) != bad, "local feedback")

    for n in range(250 if fault == "support" else 31):
        q = targets(anchor, velocity, rate, n, position)
        failure = fault if n == 30 else ""
        for axis in range(1 if failure == "local_rail" else 3):
            wave("support", trip+250+n*PERIOD+110*axis, axis, q, n, failure)
            count += 4
    final = tail[-4]
    require(final["op"] == "support" and final["us"] == event+5000000 and not final["tx"]
            and final["completed"] == (250 if fault == "support" else 30)
            and bool(final["local_active"]) == (fault == "support")
            and bool(final["inhibited"]) == (fault == "local_rail"), "terminal posture")
    if fault == "local_crc":
        require(final["local_detail"] == 4 and final["local_slot"] == 11 and
                final["brake_answered"] == 4095 and not final["brake_failed"], "lost CRC evidence")
        for axis in range(3):
            wave("brake", trip+250+30*PERIOD+320+250+110*axis, axis, None)
    elif fault == "local_rail":
        off = trip + 250 + 30*PERIOD + 60
        require([r["us"] for r in tail if r["op"] == "rail_down"] == [off], "missing hard stop")
        check_power(trace, off, off)
    require(next(traffic, None) is None and next(wire, None) is None, "extra local traffic")
    return count


def verify(root):
    summary = load(root/"summary.json")
    count = groups = 0
    for board in BOARDS:
        cases = summary["boards"][board]
        require(len(cases) == 44, "incomplete M30 matrix")
        for name, meta in cases.items():
            folder = root/board/name
            for spec in ("session.json", "bus.jsonl.gz", "physics.npz"):
                require(sha(folder/spec) == meta["sha256"][spec], "record hash")
            require(load(folder/"session.json") == {k: v for k, v in meta.items() if k != "sha256"},
                    "session metadata")
            if meta["fault"] not in ("support", "local_crc", "local_rail"):
                continue
            with gzip.open(folder/"bus.jsonl.gz", "rt") as log:
                rows = [json.loads(line) for line in log]
            with np.load(folder/"physics.npz", allow_pickle=False) as trace:
                count += verify_local(rows, board, meta["fault"], trace)
            groups += 1
    require(groups == 24 and count == 50944, "local trial count")
    print(f"M30 audited 88 recordings and reconstructed {count} local FOC deliveries across {groups} trials")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    verify(parser.parse_args().root)

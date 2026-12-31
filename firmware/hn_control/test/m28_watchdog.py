#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Freeze the simulated MCU foreground while walking. Keep motor time independent."""
import argparse
from itertools import product
from pathlib import Path

import mujoco
import numpy as np

from hn_policy.session import NOMINAL
from m23_audit import metrics
from m23_loop import bridge
from m23_motor import FOC, UNKNOWN
from m23_trial import BOARDS, dump, load
from m23_wire_audit import audit
from m23_world import PERIOD, START, require
from m231_stop import Scenario, observer_input
from m231_trial import compare_or_record
from m26_loop import Drive, ZERO
from m271_support import Catch, audit_catch
from policy_physics import check_reference


def freeze(call, now, confirmed):
    # Last command at now - 20 ms. The simulated foreground stops just after
    # its next 1 ms service and before accepting a new 50 Hz group.
    t = now + 2000
    frozen = call("freeze", now)
    require(frozen["ok"] and frozen["serviced_us"] == now and not frozen["watchdog"], "bad freeze")
    require(not call("report", now+1000)["ok"], "foreground emitted a frozen heartbeat")
    early = call("tick", t-1)
    require(not early["stop"] and not early["watchdog"], "early watchdog")
    trip = call("tick", t)
    require(trip["watchdog"] and trip["tripped_us"] == t and trip["stop"] == 2, "late watchdog")
    require(not call("report", t)["ok"], "frozen loop emitted diagnostic frames")
    # Diagnostic access resumes 10 ms late, inside the old IF-12 lease.
    wake = t + 10000
    require(call("wake", wake)["ok"], "missing diagnostic recovery")
    report = call("report", wake)
    require(report["ok"] and len(report["if12"]) == 5 and not report["valid"] and report["faults"]
            and report["accepted"] == report["confirmed"] == confirmed,
            "stale report or sequence after wake")
    require(not call("begin", wake, confirmed+1, wake, wake+40000, *NOMINAL)["ok"],
            "fresh request bypassed inhibit")
    for op in ("send", "brake"):
        require(not call(op, wake)["tx"], "dispatch after inhibited wake")
    return t


def expiry(trace, event):
    # A sample records the torque applied DURING the interval ending at us.
    # Every virtual drive keeps its old FOC request for 40 ms from receipt.
    sent = trace["deliveries"]
    require(len(sent) and int(sent["us"][-1]) < event, "wire traffic after freeze")
    start = np.r_[START, trace["us"][:-1]]
    remaining = []
    for axis in range(12):
        last = sent[sent["slot"] == axis][-1]
        until = int(last["us"]) + 40000
        active = (start >= event) & (start < until)
        off = start >= until
        require(active.any() and (start == until).any() and
                (trace["mode"][active, axis] == FOC).all() and
                (trace["mode"][off, axis] == UNKNOWN).all() and not trace["tau"][off, axis].any(),
                "incorrect per-drive watchdog")
        remaining.append(until-event)
    require(np.any(trace["tau"][start >= event+2000]), "motor torque ended at MCU fault")
    return remaining


def walking(root, call, load_kg, phase, catch=None, *, scene=None):
    drive = Drive(root, scene, (0., 0.), call, load=load_kg, catch=catch)
    # A payload can change the time needed for the initial 401-sample dwell.
    while not drive.still:
        require(not drive.fault and drive.now < START + 10000000, "initial stance timeout")
        drive.step(ZERO, 0, False, 40, 1.)
    ready = drive.now
    for _ in range(60 + phase):
        drive.step((.15, 0., 0.), 1, False, 40, 1.)
    event = drive.now
    require(event == ready + (60+phase)*PERIOD and drive.first == ready
            and not drive.fault and drive.report["valid"], "failed precondition")
    return drive, ready


def trial(root, binary, board, load_kg, phase, support):
    rows = []
    catch = Catch() if support else None
    with bridge(binary, board, rows) as call:
        drive, ready = walking(root, call, load_kg, phase, catch)
        event = drive.now
        prefix = len(rows)
        wire = audit(rows, board, "nominal")
        require(wire["completed"] == (event-START)//PERIOD and not wire["go_brake"], "missing rounds")
        trip = freeze(call, event, wire["completed"])
        drive.session.revoke()
        world = drive.world
        if catch:
            world.trip(trip)
        end = event + 5000000
        world.advance(end)
        final = call("tick", end)
        require(final["watchdog"] and final["tripped_us"] == trip and not drive.session.bound and
                all(r["serviced_us"] == event and not r.get("tx") and not r["brake_sent"] and
                    r["accepted"] == r["confirmed"] == wire["completed"] and
                    r["stop"] == (2 if r["us"] >= trip else 0) for r in rows[prefix:]),
                "unexpected progress while inhibited")
        trace = world.trace()
        residual = expiry(trace, event)
        stats = metrics(trace, event, world.targets)
        passive = audit_catch(trace, trip, catch) if catch else None
        observer = call("assess", end, observer_input(trace, event, dict(us=trip), Scenario()))
        rows.pop()  # Derived from the full recorded physical trace.
        require(observer["ok"] and observer["fault_latched"] and
                not any(observer[k] for k in ("early", "old", "eligible", "automatic", "repeat", "rebound"))
                and observer["state"] == ("SUPPORTED" if support else "UNSAFE") and
                stats["supported_stop"] == support and stats["trunk_contact"] != support and
                (not support or observer["samples"] == 4001), "unexpected physical outcome")
    return dict(ready_us=ready, event_us=event, tripped_us=trip, motor_remaining_us=residual, wire=wire, metrics=stats,
                observer=observer, catch=passive, payload_kg=load_kg, phase_ms=phase*20), rows, trace


def run(args):
    assets = check_reference(args.root)
    results = {}
    if not args.replay:
        args.out.mkdir()
    for board in BOARDS:
        results[board] = {}
        for kg, phase, support in product((0, 1), (0, 4, 8, 12), (False, True)):
            name = f"{'catch' if support else 'base'}_{kg}kg_{phase*20}ms"
            meta, rows, trace = trial(args.root, args.bridge, board, kg, phase, support)
            hashes = compare_or_record(args.out/board/name, meta, rows, trace, args.replay)
            if board == "R7":
                other = results["PCBA"][name]
                require(other["sha256"]["physics.npz"] == hashes["physics.npz"] and
                        other["observer"] == meta["observer"], "different board dynamics")
            if support:
                baseline = results[board][name.replace("catch", "base")]
                require(baseline["sha256"]["bus.jsonl.gz"] == hashes["bus.jsonl.gz"], "changed bus traffic")
            results[board][name] = dict(sha256=hashes, **meta)
            print(board, name, meta["observer"]["state"], "watchdog latched")
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   physical_stop_approved=False, robots=1, assets=assets, mujoco=mujoco.__version__,
                   numpy=np.__version__, boards=results)
    path = args.out/"summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "watchdog evidence changed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--replay", action="store_true")
    run(parser.parse_args())

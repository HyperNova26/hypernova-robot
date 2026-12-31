#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M29 SIM. Fail a virtual peripheral between motor delivery and MCU reception."""
import argparse
from itertools import product
from pathlib import Path

import mujoco
import numpy as np

from hn_policy.session import NOMINAL
from m23_audit import metrics
from m23_loop import ALL, bridge, exchange
from m23_motor import BRAKE
from m23_trial import BOARDS, dump, load
from m23_wire_audit import audit
from m23_world import PERIOD, START, require
from m231_stop import Scenario, observer_input
from m231_trial import compare_or_record
from m28_watchdog import walking
from policy_physics import check_reference


def interrupt(drive, fault):
    world, call, event = drive.world, drive.call, drive.now
    drive.begin_round(40, 1.)
    tx = call("send", event)["tx"]
    require(set(map(int, tx)) == {0, 3, 6, 9}, "expected all four hip commands")
    world.advance(event+43)
    for key, frame in tx.items():
        world.exchange(int(key), frame)  # Delivered, but the MCU has no complete reply.
    trip = event + 60
    world.advance(trip)
    stopped = call(fault, trip)
    require(stopped["ok"] and stopped["sent"] == 0x249 and not stopped["answered"]
            and stopped["accepted"] == drive.seq and stopped["confirmed"] == drive.seq-1,
            "lost in-flight evidence")
    drive.session.revoke()
    require(not call("send", trip)["tx"] and not call("brake", trip+249)["tx"], "premature dispatch")
    # The in-memory transport completed its purge. These two faults leave
    # independent local braking available, including the recovered RX lane.
    _, braking = exchange(world, call, trip+250, brake=True)
    require(braking["brake_sent"] == braking["brake_answered"] == ALL and not braking["brake_failed"],
            "brake sweep")
    report = call("report", trip+2000)
    require(not report["valid"] and report["applied"] == drive.seq-1 and
            (not report["ok"] and not report["if12"] if fault == "bus_off" else
             report["ok"] and report["faults"] and len(report["if12"]) == 5), "stale report")
    return trip, stopped


def trial(root, binary, board, kg, phase, fault, *, powered=False):
    rows = []
    with bridge(binary, board, rows) as call:
        drive, ready = walking(root, call, kg, phase)
        world, event = drive.world, drive.now
        if powered:
            require(call("supply", event)["ok"], "missing rail sample")
        trip, stopped = interrupt(drive, fault)
        end = event + 5000000
        world.advance(end)
        final = call("tick", end)
        require(final["stop"] == 13 and not drive.session.bound and not call("send", end)["tx"],
                "motion after peripheral failure")
        wire = audit([r for r in rows if r["op"] != "supply"], board, fault)
        require(wire["completed"] == (event-START)//PERIOD and wire["go_brake"] == 12
                and wire["go_active"] == wire["completed"]*12+4, "incorrect physical dispatch count")
        # A rejected retry and the independent observer are probes, separate
        # from the IF-12 / GO transaction log reconstructed above.
        retry = call("begin", end, drive.seq+1, end, end+40000, *NOMINAL)
        require(not retry["ok"] and not retry["if12"] and retry["stop"] == 13, "restart")
        rejected = rows.pop()
        trace = world.trace()
        sent = trace["deliveries"]
        after = sent[sent["us"] >= trip]
        require(len(after) == 12 and sorted(after["slot"]) == list(range(12))
                and all(bytes.fromhex(frame.decode())[2] >> 4 == BRAKE for frame in after["tx"])
                and (trace["mode"][trace["us"] > after["us"][-1]] == BRAKE).all(),
                "unexpected drive state after braking")
        stats = metrics(trace, event, world.targets)
        observer = call("assess", end, observer_input(trace, event, dict(us=trip), Scenario()))
        rows.pop()
        require(observer["ok"] and observer["fault_latched"] and observer["state"] == "UNSAFE"
                and not any(observer[k] for k in ("early", "old", "eligible", "automatic", "repeat", "rebound"))
                and not stats["supported_stop"] and stats["trunk_contact"], "physical stop outcome")
    return dict(fault=fault, ready_us=ready, event_us=event, tripped_us=trip, stopped=stopped,
                last_brake_us=int(after["us"][-1]), wire=wire, metrics=stats, observer=observer, retry=rejected,
                payload_kg=kg, phase_ms=phase*20), rows, trace


def run(args):
    assets = check_reference(args.root)
    results = {}
    if not args.replay:
        args.out.mkdir()
    for board in BOARDS:
        results[board] = {}
        for kg, phase, fault in product((0, 1), (0, 4, 8, 12), ("bus_off", "dma_error")):
            name = f"{fault}_{kg}kg_{phase*20}ms"
            meta, rows, trace = trial(args.root, args.bridge, board, kg, phase, fault)
            hashes = compare_or_record(args.out/board/name, meta, rows, trace, args.replay)
            if board == "R7":
                reference = results["PCBA"][name]
                require(reference["sha256"]["physics.npz"] == hashes["physics.npz"] and
                        reference["observer"] == meta["observer"], "different board response")
            if fault == "dma_error":
                # The local brake sweep is identical. Fault location and
                # diagnostic availability intentionally differ on the wire.
                reference = results[board][name.replace("dma_error", "bus_off")]
                require(reference["sha256"]["physics.npz"] == hashes["physics.npz"],
                        "different motor response")
            results[board][name] = dict(sha256=hashes, **meta)
            print(board, name, meta["observer"]["state"], "peripheral fault latched")
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   physical_stop_approved=False, robots=1, assets=assets, mujoco=mujoco.__version__,
                   numpy=np.__version__, boards=results)
    path = args.out/"summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "peripheral evidence changed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--replay", action="store_true")
    run(parser.parse_args())

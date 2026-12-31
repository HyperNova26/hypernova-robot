#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M30 SIM. The board owns the local stop targets. MuJoCo receives GO bytes only."""
import argparse
from itertools import product
from pathlib import Path

import mujoco
import numpy as np

from hn_policy.session import NOMINAL
from m23_audit import metrics
from m23_loop import ALL, bridge, exchange
from m23_trial import BOARDS, dump, load
from m23_wire_audit import audit
from m23_world import PERIOD, START, require
from m231_stop import Scenario, observer_input
from m231_trial import compare_or_record
from m28_watchdog import walking
from m29_faults import trial as brake_trial
from m30_power import trial as power_trial
from policy_physics import check_reference


def local_round(world, call, start, number, seq, secondary):
    """Dispatch the C controller's three waves. Never synthesize a motor command."""
    for axis in range(3):
        t = start + 110*axis
        sent = call("support", t)
        require(sent["ok"] and sent["local_active"] and sent["completed"] == number
                and sent["local_seq"] == seq + number + 1 and sent["phase"] ==
                (1 if number < 18 else 2 if number < 63 else 3)
                and set(map(int, sent["tx"])) == set(range(axis, 12, 3)), f"local round {number}/{axis}")
        world.advance(t+43)
        replies = {int(i): world.exchange(int(i), tx) for i, tx in sent["tx"].items()}
        if secondary == "local_rail":
            world.disconnect_power(t+60)
            require(call("rail_down", t+60)["ok"], "power cutoff")
            return t+60
        for i, rx in replies.items():
            corrupt = secondary == "local_crc" and i == 11
            if corrupt:
                damaged = bytearray.fromhex(rx)
                damaged[7] ^= 1
                rx = damaged.hex()
            reply = call("reply", t+100, i, rx)
            require(reply["ok"] != corrupt, "unexpected local feedback verdict")
            if corrupt:
                return t+100
    return None


def trial(root, binary, board, kg, phase, fault, *, scene=None, terrain=None):
    require(fault in ("support", "local_crc", "local_rail"), "unknown secondary fault")
    rows = []
    with bridge(binary, board, rows) as call:
        drive, ready = walking(root, call, kg, phase, scene=scene)
        w, event = drive.world, drive.now
        if terrain is not None:
            from m31_terrain import audit_terrain
            ground = audit_terrain(w, terrain)
        require(call("supply", event)["ok"], "local supply observation")
        drive.begin_round(40, 1.)
        tx = call("send", event)["tx"]
        require(set(map(int, tx)) == {0, 3, 6, 9}, "expected hip wave")
        w.advance(event+43)
        for key, frame in tx.items():
            w.exchange(int(key), frame)
        trip = event + 60
        w.advance(trip)
        stopped = call("bus_off", trip)
        drive.session.revoke()
        require(stopped["ok"] and not drive.session.bound, "failed revocation")
        prefix = len(rows)
        wire = audit([r for r in rows if r["op"] != "supply"], board, "bus_off")
        require(wire["completed"] == (event-START)//PERIOD == drive.seq-1, "bad host history")
        require(not call("send", trip)["tx"] and not call("support", trip+249)["tx"]
                and not call("brake", trip+250)["tx"], "conflicting stop ownership")
        end = event+5000000
        second = None
        for n in range(250):
            second = local_round(w, call, trip+250+n*PERIOD, n, drive.seq,
                                 fault if n == 30 and fault != "support" else "")
            if second:
                require(not call("support", second)["tx"] and not call("send", second)["tx"],
                        "fallback after secondary fault")
                if fault == "local_crc":
                    require(not call("brake", second+249)["tx"], "brake before purge")
                    _, result = exchange(w, call, second+250, brake=True)
                    require(result["brake_answered"] == ALL and not result["brake_failed"], "brake fallback")
                else:
                    require(not call("brake", second+250)["tx"], "brake on dead rail")
                break
        w.advance(end)
        final = call("support", end)
        require(not final["tx"] and final["completed"] == (30 if second else 250)
                and final["phase"] == {"support": 3, "local_crc": 4, "local_rail": 5}[fault]
                and bool(final["local_active"]) == (fault == "support"), "local phase")
        require(not call("report", end)["if12"] and not call("send", end)["tx"], "traffic after bus-off")
        retry = call("begin", end, drive.seq+1, end, end+40000, *NOMINAL)
        require(not retry["ok"] and not retry["if12"], "host rebound")
        require(all(r["stop"] == 13 and r["confirmed"] == drive.seq-1 and r["accepted"] == drive.seq
                    and r["sent"] == 0x249 and not r["answered"] for r in rows[prefix:]),
                "local action changed interrupted host state")
        trace = w.trace()
        stats = metrics(trace, event, w.targets)
        observer = call("assess", end, observer_input(trace, event, dict(us=trip), Scenario()))
        rows.pop()
        expected = fault == "support"
        require(observer["ok"] and observer["fault_latched"] and
                not any(observer[k] for k in ("early", "old", "automatic", "eligible", "repeat", "rebound"))
                and stats["supported_stop"] == expected and stats["trunk_contact"] != expected and
                observer["state"] == ("SUPPORTED" if expected else "UNSAFE"), f"physical outcome {stats}")
    return dict(fault=fault, ready_us=ready, event_us=event, tripped_us=trip, stopped=stopped,
                secondary_us=second, final=final, host_wire=wire, metrics=stats, observer=observer,
                final_height_m=float(trace["pose"][-1, 2]), payload_kg=kg, phase_ms=phase*20,
                **(dict(terrain=ground) if terrain is not None else {})), rows, trace


def cases():
    for kg, phase in product((0, 1), (0, 4, 8, 12)):
        for fault in ("bus_off", "dma_error", "support"):
            yield kg, phase, fault
        if phase in (0, 12):
            for fault in ("rail", "rail_catch", "estop", "estop_catch"):
                yield kg, phase, fault
        if phase == 12*kg:
            yield kg, phase, "local_crc"
            yield kg, phase, "local_rail"


def run(args):
    assets = check_reference(args.root)
    if not args.replay:
        args.out.mkdir()
    results = {}
    for board in BOARDS:
        results[board] = {}
        for kg, phase, fault in cases():
            name = f"{fault}_{kg}kg_{phase*20}ms"
            params = (args.root, args.bridge, board, kg, phase, fault)
            if fault in ("bus_off", "dma_error"):
                # The control case without an independent supply observation
                # preserves M29 behavior. A good rail cannot rescue RX failure.
                meta, rows, trace = brake_trial(*params, powered=fault == "dma_error")
            elif fault.startswith(("rail", "estop")):
                meta, rows, trace = power_trial(*params)
            else:
                meta, rows, trace = trial(*params)
            hashes = compare_or_record(args.out/board/name, meta, rows, trace, args.replay)
            if board == "R7":
                ref = results["PCBA"][name]
                require(ref["sha256"]["physics.npz"] == hashes["physics.npz"]
                        and ref["observer"] == meta["observer"], "board-dependent response")
            if fault.endswith("_catch"):
                ref = results[board][name.replace("_catch", "")]
                require(ref["sha256"]["bus.jsonl.gz"] == hashes["bus.jsonl.gz"], "catch changed firmware")
            if fault == "dma_error":
                ref = results[board][name.replace("dma_error", "bus_off")]
                require(ref["sha256"]["physics.npz"] == hashes["physics.npz"], "different brake behavior")
            results[board][name] = dict(sha256=hashes, **meta)
            print(board, name, meta["observer"]["state"], "restart denied")
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   physical_stop_approved=False, robots=1, assets=assets, mujoco=mujoco.__version__,
                   numpy=np.__version__, boards=results)
    path = args.out/"summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "fault stop evidence changed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--replay", action="store_true")
    run(parser.parse_args())

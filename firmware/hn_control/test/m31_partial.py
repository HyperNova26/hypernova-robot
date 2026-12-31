#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M31 offline. Observe the board's response to motor errors and disconnected links."""
import argparse
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np

from hn_policy.session import NOMINAL
from m23_audit import metrics
from m23_loop import ALL, bridge
from m23_motor import BRAKE, FOC, UNKNOWN
from m23_trial import BOARDS, dump, load
from m23_world import START, require
from m231_stop import Scenario, observer_input
from m231_trial import compare_or_record
from m271_support import Catch, audit_catch
from m28_watchdog import walking
from m30_stop import trial as powered_trial
from m31_terrain import STRESS_TERRAIN, TERRAINS, audit_terrain, terrain_scene
from policy_physics import check_reference


def interrupt(drive, call, slot, missing):
    """A persistent motor error is a real GO reply. A broken link drops both directions."""
    world, event = drive.world, drive.now
    require(call("supply", event)["ok"], "local supply observation")
    drive.begin_round(40, 1.)
    for axis in range(slot % 3 + 1):
        t = event + 110*axis
        tx = call("send", t)["tx"]
        require(set(map(int, tx)) == set(range(axis, 12, 3)), "missing motion wave")
        world.advance(t+43)
        replies = {int(k): world.exchange(int(k), frame, error=int(int(k) == slot))
                   for k, frame in tx.items() if not missing & (1 << int(k))}
        for i in sorted(replies, key=lambda i: i == slot):
            reply = call("reply", t+100, i, replies[i])
            require(bool(reply["ok"]) == (i != slot), "unexpected motion reply")
    if missing:
        require(not call("tick", t+249)["stop"], "early timeout")
        call("tick", t+250)
    trip = t + (250 if missing else 100)
    world.advance(trip)
    drive.session.revoke()
    first = call("partial", trip)
    require(first["stop"] == (7 if missing else 12) and first["detail"] == (0 if missing else 8)
            and first["failed_slot"] == slot and first["affected"] == 1 << slot
            and first["catch_requested"] and first["requested_us"] == trip
            and not first["silent_legs"] and not first["complete"], f"primary evidence {first}")
    require(not call("send", trip)["tx"] and not call("support", trip)["tx"]
            and not call("protect", trip+249)["tx"], "unsafe change of owner")
    return trip, first


def sweep(world, call, trip, missing, errors):
    """Poll all four ports. Check independent schedules, including purge after failure."""
    events = defaultdict(list)
    for leg in range(4):
        t = trip+250
        for i in range(3*leg, 3*leg+3):
            events[t, "issue"].append(i)
            if missing & (1 << i):
                events[t+250, "timeout"].append(i)
                t += 500
            else:
                events[t+43, "deliver"].append(i)
                events[t+100, "reply"].append(i)
                t += 350 if errors & (1 << i) else 110
    tx, rx = {}, {}
    for (t, op), slots in sorted(events.items()):
        world.advance(t)
        if op == "issue":
            result = call("protect", t)
            require(set(map(int, result["tx"])) == set(slots), f"brake dispatch {slots} {result}")
            tx.update(result["tx"])
        elif op == "deliver":
            for i in slots:
                rx[i] = world.exchange(i, tx[str(i)], error=int(bool(errors & (1 << i))))
        elif op == "reply":
            for i in slots:
                reply = call("reply", t, i, rx[i])
                require(bool(reply["ok"]) != bool(errors & (1 << i)), "incorrect brake verdict")
        else:
            call("tick", t)
    final = call("partial", t)
    failed = missing | errors
    require(final["complete"] and final["brake_sent"] == ALL
            and final["affected"] == final["brake_failed"] == failed
            and final["brake_timeout"] == missing and final["motor_errors"] == errors
            and final["brake_valid"] == final["brake_answered"] == ALL ^ failed
            and final["silent_legs"] == sum(1 << j for j in range(4) if missing == 7 << (3*j))
            and final["requested_us"] == trip, f"wrong partial classification {final}")
    return t, final


def verify_modes(trace, event, missing, errors):
    times, mode, tau = trace["us"], trace["mode"], trace["tau"]
    require(times.ndim == 1 and times.dtype.kind in "iu" and event in times
            and (times[1:] > times[:-1]).all() and mode.shape == tau.shape == (len(times), 12)
            and np.isfinite(tau).all(), "missing drive observations")
    start = np.r_[START, times[:-1]]
    sent = trace["deliveries"]
    residual = []
    for i in range(12):
        received = sent[sent["slot"] == i]
        require(len(received), "missing motor history")
        lost, fault = missing & (1 << i), errors & (1 << i)
        if lost:
            last = int(received["us"][-1])
            until = last + 40000
            active = (start >= event) & (start < until)
            require(last < event < until and active.any() and (mode[active, i] == FOC).all(),
                    "silent drive did not keep last FOC")
            residual.append(until-event)
        else:
            current = received[received["us"] >= event]
            require(len(current), "no response from connected motor")
            until = int(current["us"][0 if fault else -1])
        off = start >= until
        require(until in start and (mode[off, i] == (UNKNOWN if lost or fault else BRAKE)).all(),
                "wrong drive fallback or timing")
        if lost or fault:
            require(not tau[off, i].any(), "unavailable axis supplied torque")
    return residual


def trial(root, binary, board, kg, phase, terrain, scene, fault, slot, catch):
    require(fault in ("motor", "slot", "leg") and 0 <= slot < 12 and
            (fault != "leg" or slot % 3 == 0), "partial fault specification")
    missing = {"slot": 1 << slot, "leg": 7 << slot, "motor": 0}[fault]
    errors = 0 if missing else 1 << slot
    rows = []
    with bridge(binary, board, rows) as call:
        drive, ready = walking(root, call, kg, phase, catch, scene=scene)
        w, event = drive.world, drive.now
        ground = audit_terrain(w, terrain)
        trip, first = interrupt(drive, call, slot, missing)
        if catch:
            w.trip(first["requested_us"])
        done, final = sweep(w, call, trip, missing, errors)
        report = call("report", trip+2000)
        require(report["ok"] and not report["valid"] and report["faults"] and
                report["applied"] == drive.seq-1, "false valid host telemetry")
        end = event+5000000
        w.advance(end)
        require(call("partial", end) == final and not call("protect", end)["tx"]
                and not call("support", end)["tx"] and not call("send", end)["tx"], "late dispatch")
        retry = call("begin", end, drive.seq+1, end, end+40000, *NOMINAL)
        require(not retry["ok"] and not retry["if12"] and not drive.session.bound, "host rebound")
        sent = (585, 1755, ALL)[slot % 3]
        require(all(r["stop"] == first["stop"] and r["detail"] == first["detail"] and
                    r["failed_slot"] == slot and r["accepted"] == drive.seq and r["confirmed"] == drive.seq-1
                    and r["sent"] == sent and r["answered"] == sent ^ (1 << slot)
                    for r in rows if r["us"] >= trip and r["stop"]), "host fault history changed")
        trace = w.trace()
        residual = verify_modes(trace, event, missing, errors)
        passive = audit_catch(trace, trip, catch) if catch else None
        stats = metrics(trace, event, w.targets)
        observer = call("assess", end, observer_input(trace, event, dict(us=trip), Scenario()))
        rows.pop()
        unsafe = stats["outside_command_steps"] or stats["self_contact"] or stats["trunk_contact"]
        expected = "UNSAFE" if unsafe else "SUPPORTED" if stats["supported_stop"] else "TIMEOUT"
        require(observer["ok"] and observer["fault_latched"] and
                not any(observer[k] for k in ("early", "old", "automatic", "eligible", "repeat", "rebound"))
                and observer["state"] == expected,
                f"observer disagreement {stats}")
    return dict(fault=fault, slot=slot, ready_us=ready, event_us=event, tripped_us=trip, first=first,
                final=final, brake_done_us=done, residual_us=residual, passive=passive, terrain=ground,
                metrics=stats, observer=observer, payload_kg=kg, phase_ms=phase*20), rows, trace


def cases():
    for leg, terrain in enumerate(TERRAINS):
        for kg in (0, 1):
            yield terrain, kg, 12*kg, "support", None, False
        # Rotate the affected leg with the terrain. Use each motor once and
        # pair every fault with the same simulated gait with a passive catch.
        injections = [("motor", i) for i in range(3)] + [("slot", leg % 3), ("leg", 0)]
        for j, (fault, axis) in enumerate(injections):
            slot = 3*leg + axis
            for passive in (False, True):
                yield terrain, (leg+j) % 2, 12*((leg+j//2) % 2), fault, slot, passive
    for kg in (0, 1):
        for phase in (0, 4, 8, 12):
            yield STRESS_TERRAIN, kg, phase, "support", None, False


def case_name(terrain, kg, phase, fault, slot, passive):
    index = "" if slot is None else f"_{slot}"
    return f"{terrain}_{fault}{index}_{kg}kg_{phase*20}ms" + ("_catch" if passive else "")


def run(args):
    assets = check_reference(args.root)
    if not args.replay:
        args.out.mkdir()
    scenes = {t: terrain_scene(args.root, args.out.parent/"terrain", t) for t in (*TERRAINS, STRESS_TERRAIN)}
    results = {}
    for board in BOARDS:
        results[board] = {}
        for case in cases():
            terrain, kg, phase, fault, slot, passive = case
            name = case_name(*case)
            params = (args.root, args.bridge, board, kg, phase)
            if fault == "support":
                meta, rows, trace = powered_trial(*params, fault, scene=scenes[terrain], terrain=terrain)
            else:
                meta, rows, trace = trial(*params, terrain, scenes[terrain], fault, slot, Catch() if passive else None)
            hashes = compare_or_record(args.out/board/name, meta, rows, trace, args.replay)
            if board == "R7":
                ref = results["PCBA"][name]
                require(ref["sha256"]["physics.npz"] == hashes["physics.npz"]
                        and ref["observer"] == meta["observer"], "board-dependent response")
            if passive:
                ref = results[board][name.removesuffix("_catch")]
                require(ref["sha256"]["bus.jsonl.gz"] == hashes["bus.jsonl.gz"], "catch changed firmware")
            results[board][name] = dict(sha256=hashes, **meta)
            print(board, name, meta["observer"]["state"], "restart denied")
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   physical_stop_approved=False, robots=1, assets=assets, mujoco=mujoco.__version__,
                   numpy=np.__version__, boards=results)
    path = args.out/"summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "partial stop evidence changed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--replay", action="store_true")
    run(parser.parse_args())

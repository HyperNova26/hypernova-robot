#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Reconstruct M31 traffic, diagnosis and support from recorded SIM evidence."""
import argparse
from collections import Counter
import gzip
import json
from pathlib import Path

import numpy as np

from m23_audit import observations, outside_limits
from m23_loop import ALL
from m23_trial import BOARDS, load, sha
from m23_world import PERIOD, require
from m271_support import Catch, audit_catch
from m30_audit import verify_local
from m31_audit import verify_partial
from m31_partial import cases, case_name, verify_modes
from m31_terrain import terrain_info


def outcome(meta, trace):
    event, stats, observer = meta["event_us"], meta["metrics"], meta["observer"]
    mask, us, begin, pose, v, dq, speed = observations(trace, event)
    require(us[-1] == event+5000000 and len(us)-begin == 4001, "stop window")
    contact = bool(trace["trunk_contact"].any())
    internal = bool(trace["internal"].any())
    outside = int(outside_limits(trace).sum())
    hazard = contact or internal or outside
    settled = ((trace["feet"][mask] == 15) & (speed < .02) & (np.abs(v[:, 2]) < .02)
               & (np.abs(v[:, 3:]).max(axis=1) < .05) & (np.abs(dq).max(axis=1) <= .02))
    supported = bool(not hazard and settled[-401:].all())
    state = "UNSAFE" if hazard else "SUPPORTED" if supported else "TIMEOUT"
    excursion = np.linalg.norm(pose[begin:, :2]-pose[begin, :2], axis=1)
    require(contact == stats["trunk_contact"] and internal == stats["self_contact"]
            and outside == stats["outside_command_steps"] and supported == stats["supported_stop"]
            and stats["max_excursion_m"] == excursion.max(), "incorrect physical summary")
    require(observer["ok"] and observer["state"] == state and observer["fault_latched"]
            and not any(observer[k] for k in ("early", "old", "automatic", "eligible", "repeat", "rebound")),
            "incorrect stop verdict or restart")
    if supported:
        moving = np.flatnonzero(~settled[begin:])
        first = begin + (int(moving[-1])+1 if moving.size else 0)
        require(observer["samples"] == 4001 and observer["confirmed_us"] == us[first+400],
                "incorrect support confirmation time")


def check_fault(rows, board, trace, meta, fault, slot, passive):
    audit = verify_partial(rows, board, trace, fault, slot)
    failed = (7 if fault == "leg" else 1) << slot
    silent = 1 << (slot//3) if fault == "leg" else 0
    errors = failed if fault == "motor" else 0
    lost = failed ^ errors
    trip = meta["event_us"] + 110*(slot % 3) + (250 if lost else 100)
    first, done, last = [r for r in rows if r["op"] == "partial"]
    require(first["us"] == trip == meta["tripped_us"] and first["affected"] == 1 << slot
            and not first["silent_legs"] and not first["complete"], "premature diagnosis")
    require(done["us"] == meta["brake_done_us"] and last["us"] == meta["event_us"]+5000000
            and rows[-1]["op"] == "begin" and not rows[-1]["ok"], "missing shutdown probes")
    for row, key in ((first, "first"), (done, "final"), (last, "final")):
        require(row == dict(meta[key], op="partial", args=[], us=row["us"])
                and row["requested_us"] == trip and row["catch_requested"], "missing catch request")
    require(done["complete"] and done["brake_sent"] == ALL
            and done["affected"] == done["brake_failed"] == failed
            and done["silent_legs"] == silent and done["motor_errors"] == errors
            and done["brake_timeout"] == lost and done["brake_valid"] == done["brake_answered"] == ALL ^ failed,
            "partial evidence does not match the physical fault")
    require(meta["residual_us"] == verify_modes(trace, meta["event_us"], lost, errors), "drive watchdog")
    if passive:
        require(meta["passive"] == audit_catch(trace, trip, Catch()), "catch work or engagement changed")
    else:
        require(not meta["passive"] and "catch_nm" not in trace, "undeclared mechanical catch")
    return audit


def verify(root):
    summary = load(root/"summary.json")
    require(summary["simulation_only"] and summary["robots"] == 1 and not summary["hardware_approved"]
            and not summary["physical_stop_approved"] and not summary["policy_approved"]
            and set(summary["boards"]) == set(BOARDS), "invalid scope")
    expected = {case_name(*c): c for c in cases()}
    require(len(expected) == 56, "incomplete trial specification")
    totals = Counter()
    for board, results in summary["boards"].items():
        require(set(results) == set(expected), "missing trials")
        for name, case in expected.items():
            terrain, kg, phase, fault, slot, passive = case
            folder = root/board/name
            meta = load(folder/"session.json")
            hashes = {n: sha(folder/n) for n in ("session.json", "bus.jsonl.gz", "physics.npz")}
            require(results[name] == dict(meta, sha256=hashes), "changed recording")
            require(meta["payload_kg"] == kg and meta["phase_ms"] == phase*20
                    and meta["event_us"] == meta["ready_us"]+(60+phase)*PERIOD
                    and meta["fault"] == fault and meta.get("slot") == slot
                    and terrain_info(terrain).items() <= meta["terrain"].items(), "incorrect case")
            ref = summary["boards"]["PCBA"][name]
            require(hashes["physics.npz"] == ref["sha256"]["physics.npz"] and meta["observer"] == ref["observer"],
                    "physics mismatch across boards")
            if passive:
                twin = results[name.removesuffix("_catch")]
                require(hashes["bus.jsonl.gz"] == twin["sha256"]["bus.jsonl.gz"], "different firmware traffic")
            with gzip.open(folder/"bus.jsonl.gz", "rt") as stream:
                rows = [json.loads(line) for line in stream]
            with np.load(folder/"physics.npz", allow_pickle=False) as data:
                trace = dict(data)
            outcome(meta, trace)
            if fault == "support":
                require(meta["observer"]["state"] == "SUPPORTED", "local support regression")
                totals["local"] += verify_local(rows, board, fault, trace)
            else:
                audit = check_fault(rows, board, trace, meta, fault, slot, passive)
                totals.update({k: audit[k] for k in ("go_brake", "go_lost", "motor_errors")})
            totals["cases"] += 1
    require(totals == dict(cases=112, local=96000, go_brake=960, go_lost=96, motor_errors=96),
            f"unexpected matrix counts {totals}")
    print(f"M31 audited {totals['cases']} recordings, {totals['local']} local FOC deliveries,"
          f" {totals['go_brake']} brake attempts, {totals['go_lost']} dropped TX and"
          f" {totals['motor_errors']} explicit motor errors")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    verify(parser.parse_args().root)

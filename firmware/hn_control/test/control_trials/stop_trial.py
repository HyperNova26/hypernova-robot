#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Record M23.1, then rebuild and compare every command, response and physical sample."""
import argparse
from dataclasses import asdict
import gzip
import json
from pathlib import Path

import mujoco
import numpy as np

from motor_loop import END_TICK, STOP_TICK, episode
from control_trials.motor_trial import BOARDS, dump, load, sha
from wire_audit import audit
from robot_world import PERIOD, START, require
from stop_scenario import SCENARIOS, StopTest
from policy_physics import check_reference


def check(board, spec, meta, rows, evidence):
    wire = audit(rows, board, meta["case"])
    halt, grants = meta["halt"], meta["grants"]
    cause = spec.action
    when = START + spec.tick * PERIOD
    require(meta["end_us"] == meta["stop_request_us"] + 5000000 == rows[-1]["us"], "stop window")
    require(wire["completed"] == (spec.tick if cause else END_TICK), "incorrect completed count")
    require(len(grants) == wire["completed"] + int(cause == "disconnect"), "unexpected grant")
    require(all(g["command"] == 0. for g in grants[STOP_TICK:]), "motion resumed during hold")
    require(all(g["seq"] == i + 1 and g["issued_ms"] == (START + i * PERIOD) // 1000
                and g["expires_ms"] == g["issued_ms"] + 40 for i, g in enumerate(grants)),
            "permit timeline")
    if spec.teleop:
        require(evidence["returning_input_rejected_us"] == when + 60000, "input loss not exercised")
    if cause:
        reason = {"rail": 2, "estop": 2, "cut": 1, "stale": 1, "stall": 3, "disconnect": 7}[cause]
        if cause == "stale":
            require(halt["refusal"] == "HOLD_OBSERVATION" and
                    halt["stale_ms"] == grants[-1]["observed_ms"], "stale feedback was accepted")
        expected = when + {"stall": 18000, "disconnect": 470}.get(cause, 0)
        require(halt["reason"] == cause and halt["stop"] == reason and halt["us"] == expected,
                "wrong fault or deadline")
        last = rows[-1]
        mask = 0 if reason == 2 else 0x7ff if cause == "disconnect" else 0xfff
        require(last["brake_answered"] == mask and wire["go_brake"] == (0 if not mask else 12),
                "incorrect brake response or transmission")
        require(not evidence["observer"]["eligible"] and last["stop"] == reason and
                last["confirmed"] == spec.tick, "restarted after halt")
    else:
        require(not halt and not rows[-1]["stop"], "failed controlled hold")
    return wire


def compare_or_record(folder, meta, rows, trace, replay):
    session, bus, physics = (folder / n for n in ("session.json", "bus.jsonl.gz", "physics.npz"))
    if not replay:
        folder.mkdir(parents=True)
        dump(session, meta)
        with gzip.GzipFile(bus, "wb", compresslevel=3, mtime=0) as stream:
            for row in rows:
                stream.write((json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n").encode())
        np.savez_compressed(physics, **trace)
    require(load(session) == json.loads(json.dumps(meta, allow_nan=False)), "session changed")
    with gzip.open(bus, "rt") as stream:
        for row, saved in zip(rows, stream, strict=True):
            require(row == json.loads(saved), "bus replay changed")
    with np.load(physics, allow_pickle=False) as saved:
        require(set(saved.files) == set(trace), "physics keys changed")
        for name, value in trace.items():
            actual = saved[name]
            require(actual.dtype == value.dtype and np.array_equal(value, actual), f"replay changed {name}")
    return {p.name: sha(p) for p in (session, bus, physics)}


def run(args):
    require(mujoco.__version__ == "3.12.0", "expected MuJoCo 3.12.0")
    source = dict(assets=check_reference(args.root), mujoco=mujoco.__version__, numpy=np.__version__,
                  scenarios={key: asdict(spec) for key, spec in SCENARIOS.items()})
    if not args.replay:
        args.out.mkdir(parents=True)
        dump(args.out / "source.json", dict(source, bridge_sha256=sha(args.bridge)))
    recorded = load(args.out / "source.json")
    recorded.pop("bridge_sha256")
    require(source == recorded, "different simulation inputs")
    results = {}
    for board in BOARDS:
        results[board] = {}
        for name, spec in SCENARIOS.items():
            trial = StopTest(spec)
            meta, rows, trace = episode(args.bridge, args.root, board, name, stop_test=trial)
            wire = check(board, spec, meta, rows, trial.evidence)
            meta.update(mode=trial.mode, spec=asdict(spec), evidence=trial.evidence)
            hashes = compare_or_record(args.out / board / name, meta, rows, trace, args.replay)
            result = dict(wire=wire, halt=meta["halt"], sha256=hashes, **trial.evidence)
            if board == "R7":
                other = results["PCBA"][name]
                require(hashes["physics.npz"] == other["sha256"]["physics.npz"]
                        and result["observer"] == other["observer"], "board disagreement")
            results[board][name] = result
            print("verified", board, name, result["observer"]["state"],
                  "eligible", result["observer"]["eligible"], flush=True)
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   physical_stop_approved=False, verified=len(BOARDS)*len(SCENARIOS), boards=results)
    path = args.out / "summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "summary mismatch")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for param in ("root", "out", "bridge"):
        cli.add_argument("--" + param, type=Path, required=True)
    cli.add_argument("--replay", action="store_true")
    run(cli.parse_args())
